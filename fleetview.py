# FleetView
# Copyright (c) 2025-2026 Kieran Wood and The University of Manchester (Aerospace Systems Lab)
# Licensed under the PolyForm Noncommercial License 1.0.0. See LICENSE.
"""FleetView: a live map of every vehicle on a MAVLink stream. Run: python fleetview.py"""
import base64
import functools
import io
import json
import logging
import math
import os
import re
import socket
import sys
import threading
import time
import webbrowser

# Who's out there comes from ArduFleet's roster (ardufleet/roster.py, which stands alone). FleetView runs its
# own copy on its own connection. FLEETVIEW_ARDUFLEET can point at another ArduFleet folder (for development).
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.environ.get('FLEETVIEW_ARDUFLEET') or os.path.join(HERE, 'external', 'ardufleet'))
from ardufleet.roster import Link, Roster                                    # noqa: E402

import dash                                                                 # noqa: E402
import dash_leaflet as dl                                                   # noqa: E402
from dash import ctx, dcc, html                                             # noqa: E402
from dash.dependencies import ALL, Input, Output, State                     # noqa: E402
from flask import Response, send_from_directory                             # noqa: E402
from werkzeug.exceptions import NotFound                                    # noqa: E402
from pymavlink import mavutil                                               # noqa: E402

mav = mavutil.mavlink

# Heights in metres above home. The minimum takeoff heights are ArduFleet's: always at least this high.
TAKEOFF_ALT_DEFAULT = 10
GOTO_ALT_DEFAULT = 20
ALT_MIN, ALT_MAX = 2, 120
TAKEOFF_MIN = {'copter': 10, 'vtol': 10, 'plane': 20}
FLYING = ('copter', 'vtol', 'plane')

# The board's commands, and which vehicles have them. On a sub, Land means surface.
COMMANDS = ('arm', 'takeoff', 'goto', 'hold', 'land', 'rtl')
ACTIONS = {'copter': set(COMMANDS), 'vtol': set(COMMANDS), 'plane': set(COMMANDS),
           'rover': {'arm', 'goto', 'hold', 'rtl'}, 'boat': {'arm', 'goto', 'hold', 'rtl'},
           'sub': {'arm', 'hold', 'land', 'rtl'}}
LANDING = {'LAND', 'RTL', 'QLAND', 'QRTL', 'AUTOLAND', 'SMART_RTL'}    # modes a vehicle may refuse to arm in
MODE_WAIT_S = 3.0
ACK_WAIT_S = 3.0

# Command results shown in each vehicle's status column
ACK_SHOW_SECONDS = 15           # how long the last result stays on the board
ACK_CMD_NAMES = {               # short names for the commands FleetView sends
    mav.MAV_CMD_COMPONENT_ARM_DISARM: 'ARM',
    mav.MAV_CMD_NAV_TAKEOFF: 'TAKEOFF',
    mav.MAV_CMD_DO_SET_MODE: 'MODE',
    mav.MAVLINK_MSG_ID_SET_MODE: 'MODE',        # ArduPilot ACKs SET_MODE with the message's id, 11
    mav.MAV_CMD_DO_REPOSITION: 'GOTO',
    mav.MAV_CMD_DO_LAND_START: 'LAND',
}
ACK_RESULT_NAMES = {            # MAV_RESULT -> (short text, success?)
    mav.MAV_RESULT_ACCEPTED: ('OK', True),
    mav.MAV_RESULT_IN_PROGRESS: ('...', True),
    mav.MAV_RESULT_TEMPORARILY_REJECTED: ('BUSY', False),
    mav.MAV_RESULT_DENIED: ('DENIED', False),
    mav.MAV_RESULT_UNSUPPORTED: ('UNSUPP', False),
    mav.MAV_RESULT_FAILED: ('FAILED', False),
}

RETURNING = {'RTL', 'LAND', 'QRTL', 'QLAND', 'SMART_RTL', 'AUTO_RTL', 'AUTOLAND'}  # shown as "RTL ON"
PRINTED = {'link', 'joined', 'identified', 'dormant', 'awake', 'forgotten', 'warning'}   # roster events printed


class CommandError(Exception):
    """A command that can't be carried out: a short label for the board, and the reason in full"""
    def __init__(self, short, detail=None):
        super().__init__(detail or short)
        self.short, self.detail = short, detail or short


class _Superseded(Exception):
    """A newer command for the same vehicle took over"""


# -----------------------------
# MAVLink Receiver
# -----------------------------
class MAVLinkReceiver:
    """
    FleetView's connection. Which vehicles are there, and their position, mode, battery and so on, come
    from the roster (`self.roster`, one Contact per system ID). This adds what only FleetView needs: its
    commands and their results, and the goto targets shown on the map.
    """
    def __init__(self, connection_string='tcp:127.0.0.1:16000', system_id=253, forget_s=None, status_s=10,
                 events_to=None):
        self.connection_string = connection_string
        self.system_id = system_id
        self.running = True
        self.lock = threading.Lock()

        self.targets = {}           # sysid -> (lat, lon, alt) of its last goto, shown while it's in GUIDED
        self.last_ack = {}          # sysid -> (label, success, time.time()) for the board
        self.acks = {}              # (sysid, command) -> (MAV_RESULT, time.monotonic())
        self.params = {}            # sysid -> {name: value}, the few FleetView reads
        self._job = {}              # sysid -> number of its newest command; older ones stop
        self._current = threading.local()   # the command running on this thread

        # The roster first, so it's there for the first message. The link connects in the background,
        # so the web page starts even with no stream.
        self.roster = Roster(own_ids={system_id}, forget_s=forget_s, on_event=self.on_event, events_to=events_to)
        self.link = Link(connection_string, system_id, self.handle_message, self.on_link_event, must_connect=False)
        self.mav = self.link.mav    # self.mav.command_long_send(...) etc.: one at a time, dropped if not connected
        self.roster.link = self.link
        self.roster.start()
        if status_s:
            threading.Thread(target=self.status_loop, args=(status_s,), daemon=True).start()

    # --- who's there ---------------------------------------------------------------------------
    def on_display(self, live=False):
        """System IDs for the board and map: everything heard, ground stations too (hide those in
        fleet_meta.json). live=True leaves out the dormant."""
        return [c.sysid for c in self.roster.contacts()
                if not (live and self.roster.state_of(c.sysid) == 'dormant')]

    def commandable(self):
        """Vehicles that can be sent a command: identified, and heard in the last few seconds"""
        return self.roster.ids()

    def on_event(self, kind, sysid, text):
        if kind in PRINTED:
            print(f"{time.strftime('%H:%M:%S')} [{sysid if sysid is not None else '--'}] {kind:<10} {text}", flush=True)
        if kind in ('joined', 'forgotten') and sysid is not None:
            with self.lock:
                self.remove_agent(sysid)        # a new arrival starts clean
        c = self.roster.get(sysid) if kind in ('joined', 'identified') else None
        if c is not None and c.kind in FLYING:
            threading.Thread(target=self._want_landed_state, args=(c,), daemon=True).start()
        if c is not None and c.kind in ('plane', 'vtol'):
            # Most quadplanes call themselves plain planes: ask, as ArduFleet does. Q_GUIDED_MODE says
            # whether a hovering quadplane can hold its position in GUIDED.
            for name in ('Q_ENABLE', 'Q_GUIDED_MODE'):
                self.mav.param_request_read_send(sysid, c.compid or 1, name.encode(), -1)

    def _want_landed_state(self, c, wait=3.0):
        """Hold and goto need to know whether it's in the air, and a quadplane whether it's hovering: both come
        in EXTENDED_SYS_STATE. If the stream doesn't carry it, ask for it at 2 Hz, as ArduFleet does."""
        time.sleep(wait)
        if self.roster.get(c.sysid) is c and c.age('landed') == float('inf'):
            self.mav.command_long_send(c.sysid, c.compid or 1, mav.MAV_CMD_SET_MESSAGE_INTERVAL, 0,
                                       mav.MAVLINK_MSG_ID_EXTENDED_SYS_STATE, 500000, 0, 0, 0, 0, 0)

    def on_link_event(self, kind, text):
        self.roster.record(kind, None, text)        # into the events file, like the roster's own
        self.on_event(kind, None, text)

    def status_loop(self, every):
        while self.running:
            time.sleep(every)
            title = (f"{time.strftime('%H:%M:%S')}  {self.connection_string} {getattr(self.link, 'status', None) or ('up' if self.link.up else 'DOWN')}   "
                     f"{self.roster.summary()}")
            print('\n' + self.roster.table(title), flush=True)

    # --- hearing -------------------------------------------------------------------------------
    def handle_message(self, msg):
        c = self.roster.feed(msg)
        if c is None or not c.is_vehicle or not c.is_main(msg.get_srcComponent()):
            return
        sysid, t = c.sysid, msg.get_type()
        with self.lock:
            if t == 'COMMAND_ACK':
                # Only answers to FleetView's own commands (ArduFleet's go to 254)
                if getattr(msg, 'target_system', 0) in (0, self.system_id):
                    self.acks[(sysid, msg.command)] = (msg.result, time.monotonic())
                    if msg.command not in ACK_CMD_NAMES:
                        return          # an answer to a data request, not to a button
                    cmd_name = ACK_CMD_NAMES.get(msg.command, f'CMD {msg.command}')
                    res_name, ok = ACK_RESULT_NAMES.get(msg.result, (f'RES {msg.result}', False))
                    self.last_ack[sysid] = (f'{cmd_name} {res_name}', ok, time.time(), None)
            elif t == 'PARAM_VALUE':
                name = msg.param_id.strip('\x00')
                self.params.setdefault(sysid, {})[name] = msg.param_value
                if name == 'Q_ENABLE' and msg.param_value >= 1 and c.kind == 'plane':
                    self.roster.identify(sysid, 'vtol', 'Q_ENABLE is set')

    def remove_agent(self, sysid):
        """Forget FleetView's own notes on a vehicle (call with self.lock held), when the roster drops it or
        it comes back as something new"""
        for d in (self.targets, self.last_ack, self.params):
            d.pop(sysid, None)
        for key in [k for k in self.acks if k[0] == sysid]:
            del self.acks[key]

    # --- commands ------------------------------------------------------------------------------
    # Each does what ArduFleet does for that vehicle type, with as few steps as possible between the button
    # and the vehicle's own ArduPilot behaviour, but once: no retries or confirmation loops. The result
    # shows in the vehicle's status column. ArduFleet sees a mode change it didn't make as a pilot taking
    # over, so pressing these while it flies a mission makes it hold every vehicle.
    def command(self, sysid, action, takeoff_alt=None, goto=None, goto_alt=None):
        """Start one command on one vehicle. Returns at once, with a line for the page."""
        c = self.roster.get(sysid)
        if c is None or sysid not in self.commandable():
            return f'{sysid}: not heard in the last few seconds, nothing sent'
        if action not in ACTIONS.get(c.kind, ()):
            return f"{c.kind or '?'} {sysid}: no {action}"
        with self.lock:
            job = self._job[sysid] = self._job.get(sysid, 0) + 1
        args = {'takeoff': (takeoff_alt,), 'goto': (goto, goto_alt)}.get(action, ())
        threading.Thread(target=self._run, args=(c, job, action, args), name=f'cmd-{sysid}', daemon=True).start()
        return f'{action} sent to {c.kind} {sysid}'

    def _run(self, c, job, action, args):
        self._current.job = job
        try:
            result = getattr(self, '_' + action)(c, *args)
            if result:
                short, detail = result if isinstance(result, tuple) else (result, result)
                self.note(c, short, True, detail)
        except _Superseded:
            pass
        except CommandError as e:
            self.note(c, e.short, False, e.detail)
        except Exception as e:      # a command must not take FleetView down
            self.note(c, 'ERROR', False, f'{action}: {e!r}')

    def note(self, c, short, ok, detail=None):
        """The result of a command: `short` (14 characters at most) on the board, `detail` in the console
        and the board's tooltip"""
        with self.lock:
            self.last_ack[c.sysid] = (short, ok, time.time(), detail or short)
        print(f"{time.strftime('%H:%M:%S')} [{c.sysid}] {'command' if ok else 'refused':<10} {detail or short}",
              flush=True)

    def _still_mine(self, c):
        if self._job.get(c.sysid) != self._current.job:
            raise _Superseded()

    def _mode_number(self, c, name):
        number = {n: m for m, n in c.mode_names.items()}.get(name)
        if number is None:
            raise CommandError(f'NO {name}', f'{c.kind} {c.sysid} has no {name} mode')
        return number

    def _mode(self, c, name):
        """Change mode and wait until the heartbeat shows it"""
        number = self._mode_number(c, name)
        if c.mode == name:
            return
        end = time.monotonic() + MODE_WAIT_S
        for n in range(2):
            self._still_mine(c)
            if n == 0:
                self.mav.command_long_send(c.sysid, c.compid or 1, mav.MAV_CMD_DO_SET_MODE, 0,
                                           mav.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, number, 0, 0, 0, 0, 0)
            else:       # the older way of asking, as ArduFleet alternates
                self.mav.set_mode_send(c.sysid, mav.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, number)
            until = time.monotonic() + MODE_WAIT_S / 2 if n == 0 else end
            while time.monotonic() < until:
                if c.mode == name:
                    return
                time.sleep(0.1)
        raise CommandError(f'{name} REFUSED', f'{name} refused (still {c.mode})')

    def _command(self, c, command, params=(), place=None):
        """Send a command (COMMAND_INT at a place, if given) and wait for its answer. Returns the MAV_RESULT,
        or None if there was none."""
        self._still_mine(c)
        p = (list(params) + [0] * 7)[:7]
        t = time.monotonic()
        if place:
            self.mav.command_int_send(c.sysid, c.compid or 1, mav.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT, command, 0, 0,
                                      *p[:4], int(place[0] * 1e7), int(place[1] * 1e7), place[2])
        else:
            self.mav.command_long_send(c.sysid, c.compid or 1, command, 0, *p)
        while time.monotonic() < t + ACK_WAIT_S:
            ack = self.acks.get((c.sysid, command))
            if ack and ack[1] >= t:
                return ack[0]
            time.sleep(0.05)
        return None

    def _target(self, c, lat, lon, alt):
        """A position target (copter, rover, boat, and a hovering quadplane's hold). These get no answer, so
        it's sent three times."""
        mask = (mav.POSITION_TARGET_TYPEMASK_VX_IGNORE | mav.POSITION_TARGET_TYPEMASK_VY_IGNORE |
                mav.POSITION_TARGET_TYPEMASK_VZ_IGNORE | mav.POSITION_TARGET_TYPEMASK_AX_IGNORE |
                mav.POSITION_TARGET_TYPEMASK_AY_IGNORE | mav.POSITION_TARGET_TYPEMASK_AZ_IGNORE |
                mav.POSITION_TARGET_TYPEMASK_YAW_IGNORE | mav.POSITION_TARGET_TYPEMASK_YAW_RATE_IGNORE)
        for _ in range(3):
            self._still_mine(c)
            self.mav.set_position_target_global_int_send(
                0, c.sysid, c.compid or 1, mav.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT, mask,
                int(lat * 1e7), int(lon * 1e7), alt, 0, 0, 0, 0, 0, 0, 0, 0)
            time.sleep(0.3)

    def _expect(self, result, what):
        """Stop with the reason unless the command was accepted"""
        if result not in (mav.MAV_RESULT_ACCEPTED, mav.MAV_RESULT_IN_PROGRESS):
            why = 'NO REPLY' if result is None else ACK_RESULT_NAMES.get(result, (str(result),))[0]
            raise CommandError(f'{what} {why}', f"{what} {'got no answer' if result is None else why}")

    def _reposition(self, c, lat, lon, alt):
        """Planes and quadplanes ignore position targets and take DO_REPOSITION (in GUIDED)"""
        self._expect(self._command(c, mav.MAV_CMD_DO_REPOSITION, [-1, 0, 0, 0], place=(lat, lon, alt)), 'GOTO')

    @staticmethod
    def _on_ground(c):
        """Not flying. Its own word, unless it's still at ground level and not moving: a quadplane armed in
        GUIDED on the ground reports itself in the air."""
        return not c.airborne or (c.alt is not None and c.alt < 1.0 and (c.speed or 0) < 1.0)

    def _param(self, c, name):
        if name not in self.params.get(c.sysid, {}):
            self.mav.param_request_read_send(c.sysid, c.compid or 1, name.encode(), -1)
            end = time.monotonic() + 1.5
            while time.monotonic() < end and name not in self.params.get(c.sysid, {}):
                time.sleep(0.1)
        return self.params.get(c.sysid, {}).get(name)

    def _arm(self, c):
        """Arm. The mode is left alone, unless the vehicle refuses because it's still in the mode it
        landed in: then GUIDED, and once more (as ArduFleet)."""
        if c.armed:
            return 'ARMED', 'already armed'
        result = self._command(c, mav.MAV_CMD_COMPONENT_ARM_DISARM, [1])
        if result != mav.MAV_RESULT_ACCEPTED and c.mode in LANDING and 'GUIDED' in c.mode_names.values():
            self._mode(c, 'GUIDED')
            result = self._command(c, mav.MAV_CMD_COMPONENT_ARM_DISARM, [1])
        self._expect(result, 'ARM')
        return 'ARM OK'

    def _takeoff(self, c, alt):
        """Copter and quadplane: GUIDED, then climb straight up. Plane: TAKEOFF mode, which climbs out to the
        plane's own TKOFF_ALT and circles there. Must be armed. Never lower than ArduFleet's minimum."""
        if alt is None or not ALT_MIN <= alt <= ALT_MAX:
            raise CommandError('BAD ALT', f'takeoff height must be {ALT_MIN}-{ALT_MAX} m')
        if not self._on_ground(c):
            raise CommandError('FLYING', 'already flying')
        if not c.armed:
            raise CommandError('NOT ARMED', 'arm first')
        if c.kind == 'plane':
            self._mode(c, 'TAKEOFF')
            return 'TKOFF MODE', 'TAKEOFF mode (climbs to its TKOFF_ALT)'
        alt = max(alt, TAKEOFF_MIN[c.kind])
        self._mode(c, 'GUIDED')
        self._expect(self._command(c, mav.MAV_CMD_NAV_TAKEOFF, [0, 0, 0, 0, 0, 0, alt]), 'TAKEOFF')
        return f'TKOFF {alt:g}m', f'TAKEOFF to {alt:g} m'

    def _goto(self, c, point, alt):
        """Fly or drive to the double-clicked point, at the GOTO height (things that fly)"""
        if not point:
            raise CommandError('NO POINT', 'pick a goto point first: double-click the map, or type it in')
        lat, lon = point
        if c.kind in FLYING:
            if alt is None or not ALT_MIN <= alt <= ALT_MAX:
                raise CommandError('BAD ALT', f'goto height must be {ALT_MIN}-{ALT_MAX} m')
            if self._on_ground(c):
                raise CommandError('NOT FLYING', 'take off first')
        else:
            alt = 0
            if not c.armed:
                raise CommandError('NOT ARMED', 'arm first')
        self._mode(c, 'GUIDED')
        with self.lock:
            self.targets[c.sysid] = (lat, lon, alt)
        if c.kind in ('plane', 'vtol'):
            self._reposition(c, lat, lon, alt)
        else:
            self._target(c, lat, lon, alt)
        return 'GOTO OK', f'GOTO {lat:.6f}, {lon:.6f}' + (f' at {alt:g} m' if c.kind in FLYING else '')

    def _hold(self, c):
        """
        Stay here, as ArduFleet: a copter gets its current position as a GUIDED target (LAND if it has no
        position, since LOITER obeys a throttle stick FleetView can't see). A plane circles in LOITER. A
        quadplane circles if flying as a plane, and if hovering holds in GUIDED when Q_GUIDED_MODE is 1,
        otherwise lands (QLAND). A rover stops in HOLD, a boat keeps station in LOITER, a sub ALT_HOLDs.
        Not armed: nothing to do. Armed on the ground: disarm, and if that's refused, change nothing.
        A plane still climbing out in TAKEOFF goes straight ahead to 20 m before it turns.
        """
        end = time.monotonic() + 2         # an arm command may have gone out just before this
        while not c.armed and time.monotonic() < end:
            time.sleep(0.1)
        if not c.armed:
            return 'NOT ARMED', 'not armed: nothing to hold'
        if c.kind in FLYING and self._on_ground(c):
            self._still_mine(c)
            self.mav.command_long_send(c.sysid, c.compid or 1, mav.MAV_CMD_COMPONENT_ARM_DISARM, 0, 0, 0, 0, 0, 0, 0, 0)
            end = time.monotonic() + 1.5
            while c.armed and time.monotonic() < end:
                time.sleep(0.1)
            if not c.armed:
                return 'DISARMED', 'on the ground: disarmed'
            # Refused, so ArduPilot thinks it's flying, but it's at ground level. A new mode could start a
            # plane's motor, so leave it as it is.
            return 'ON GROUND', f'on the ground and still armed: left in {c.mode}'
        if c.kind == 'plane' and c.mode == 'TAKEOFF' and (c.alt or 0) < TAKEOFF_MIN['plane']:
            best, t_best = c.alt or 0, time.monotonic()
            while (c.alt or 0) < TAKEOFF_MIN['plane'] and time.monotonic() - t_best < 10:
                self._still_mine(c)
                if (c.alt or 0) > best + 0.5:
                    best, t_best = c.alt, time.monotonic()
                time.sleep(0.2)
        if c.kind == 'copter':
            if c.lat is None or not c.fresh('position'):
                self._mode(c, 'LAND')
                return 'HOLD LAND', 'no position: LAND'
            here = (c.lat, c.lon, c.alt if c.alt is not None else 0)    # read once, or the point would drift
            if c.mode == 'GUIDED':
                self._target(c, *here)                                  # stop first
            self._mode(c, 'GUIDED')
            self._target(c, *here)
            return 'HOLD GUIDED', 'HOLD here (GUIDED)'
        if c.kind == 'vtol' and c.age('landed') == float('inf'):
            self._want_landed_state(c, wait=0)  # not known yet whether it's hovering: ask, and give it a moment
            time.sleep(1)
        if c.kind == 'vtol' and c.vtol_state == mav.MAV_VTOL_STATE_MC:
            if (self._param(c, 'Q_GUIDED_MODE') or 0) >= 1 and c.lat is not None and c.fresh('position'):
                here = (c.lat, c.lon, c.alt or 0)          # this height, so a hold never climbs
                self._mode(c, 'GUIDED')
                self._reposition(c, *here)
                return 'HOLD GUIDED', 'HOLD here (GUIDED, hovering)'
            self._mode(c, 'QLAND')
            return 'HOLD QLAND', 'hovering, and Q_GUIDED_MODE is not 1: QLAND'
        mode = {'plane': 'LOITER', 'vtol': 'LOITER', 'rover': 'HOLD', 'boat': 'LOITER', 'sub': 'ALT_HOLD'}[c.kind]
        self._mode(c, mode)
        return f'HOLD {mode}', f'HOLD ({mode})'

    def _land(self, c):
        """Copter LAND, quadplane QLAND, sub SURFACE. A plane uses its own landing plan if it has one,
        otherwise AUTOLAND."""
        if c.kind == 'plane':
            if self._command(c, mav.MAV_CMD_DO_LAND_START) == mav.MAV_RESULT_ACCEPTED:
                return 'LAND PLAN', 'LAND (its landing plan)'
            self._mode(c, 'AUTOLAND')
            return 'AUTOLAND', 'LAND (AUTOLAND)'
        mode = {'copter': 'LAND', 'vtol': 'QLAND', 'sub': 'SURFACE'}[c.kind]
        self._mode(c, mode)
        return mode

    def _rtl(self, c):
        """RTL, and the vehicle does the rest (a quadplane may switch itself to QRTL). A sub surfaces."""
        mode = 'SURFACE' if c.kind == 'sub' else 'RTL'
        self._mode(c, mode)
        return mode


# -----------------------------
# Shared styles
# -----------------------------
BTN_STYLE = {
    'height': '40px',
    'padding': '0 16px',
    'fontWeight': 'bold',
    'borderRadius': '8px',          # rounded corners
    'border': '1px solid #ccc',     # soft border
    'backgroundColor': '#f7f7f7',   # light modern background
    'fontFamily': "'Segoe UI', Tahoma, Geneva, Verdana, sans-serif",  # modern font
    'cursor': 'pointer',            # pointer on hover
    'transition': 'all 0.2s ease',  # smooth hover transition
}
DISABLED_BTN_STYLE = {'opacity': 0.35, 'cursor': 'not-allowed'}


# -----------------------------
# Settings, and the MAVLink receiver
# -----------------------------
# Where the MAVLink stream is: the router, like ArduFleet. FleetView is system ID 253 (ArduFleet is 254).
CONN = os.environ.get('FLEETVIEW_CONN', 'tcp:127.0.0.1:16000')
# Offline map tiles: FLEETVIEW_TILES names one tile set (a folder of {z}/{x}/{y}.jpg or .png) or a folder of
# tile sets, one per subfolder; empty means the tiles folder next to this file. Online OpenStreetMap is always
# underneath (blank where it can't be loaded or isn't in the browser's cache); the Map button on the page picks
# which offline set, if any, is drawn over it.
TILES = os.environ.get('FLEETVIEW_TILES', '').strip() or os.path.join(HERE, 'tiles')
# Seconds of silence before a vehicle is dropped from the board. Empty: keep it, tagged dormant.
FORGET = os.environ.get('FLEETVIEW_FORGET', '').strip()
# Seconds between status tables on the console. 0: none.
STATUS = os.environ.get('FLEETVIEW_STATUS', '10').strip() or '0'
# The roster's events file: who joined, went quiet or was forgotten. Empty: a new one in logs/ each run.
# 'off': none. Anything else: the file to add to.
EVENTS = os.environ.get('FLEETVIEW_EVENTS', '').strip()
# Optional names, groups, colours, expected types and hidden IDs, by system ID (see fleet_meta.example.json)
import fleet_meta                                                           # noqa: E402
META = fleet_meta.FleetMeta(os.environ.get('FLEETVIEW_META', '').strip() or os.path.join(HERE, 'fleet_meta.json'))
if EVENTS.lower() == 'off':
    EVENTS = None
elif not EVENTS:
    EVENTS = os.path.join('logs', time.strftime('%Y-%m-%d_%H%M%S') + '_roster_events.txt')
receiver = MAVLinkReceiver(connection_string=CONN, system_id=253, forget_s=float(FORGET) if FORGET else None,
                           status_s=float(STATUS), events_to=EVENTS)
if receiver.roster.events_path:
    print(f'Roster events: {receiver.roster.events_path}', flush=True)

# Where the map opens, and the starting heights in the boxes
with open(os.path.join(HERE, 'assets', 'defaults.json')) as f:
    defaults_data = json.load(f)
MAP_START = [defaults_data.get('lat', 0), defaults_data.get('lon', 0)]
MAP_ZOOM = defaults_data.get('zoom', 16)
TAKEOFF_ALT_START = defaults_data.get('takeoffalt', TAKEOFF_ALT_DEFAULT)
GOTO_ALT_START = defaults_data.get('gotoalt', GOTO_ALT_DEFAULT)

# -----------------------------
# Dash App
# -----------------------------
import markers                  # noqa: E402
markers.ensure(os.path.join(HERE, 'assets'))
app = dash.Dash(__name__)
app.index_string = '''
<!DOCTYPE html>
<html>
    <head>
        {%metas%}
        <title>{%title%}</title>
        {%favicon%}
        {%css%}
        <style>
            /* Global button hover effect */
            button:hover:enabled {
                background-color: #e0e0e0;
                transform: scale(1.03);
                transition: all 0.2s ease;
            }

            /* Scrollbar styling */
            ::-webkit-scrollbar {
                width: 8px;
                height: 8px;
            }
            ::-webkit-scrollbar-thumb {
                background: rgba(0,0,0,0.2);
                border-radius: 4px;
            }
            ::-webkit-scrollbar-track {
                background: rgba(0,0,0,0.05);
                border-radius: 4px;
            }

            body {
                font-family: 'Segoe UI', Tahoma, Geneva, Verdana, sans-serif;
                margin: 0;
            }
        </style>
    </head>
    <body>
        {%app_entry%}
        <footer>
            {%config%}
            {%scripts%}
            {%renderer%}
        </footer>
    </body>
</html>
'''

def find_tile_sets(folder):
    """Offline tile sets in `folder`: {name: {'path', 'ext', 'max_z'}}. The folder is one set if it holds zoom
    folders (14, 15, ...), otherwise each subfolder that does is a set."""
    def zooms(path):
        try:
            return [int(d) for d in os.listdir(path) if d.isdigit() and os.path.isdir(os.path.join(path, d))]
        except OSError:
            return []

    def ext(path):
        for _, _, files in os.walk(path):           # the first tile found says jpg or png
            for f in files:
                e = os.path.splitext(f)[1].lower().lstrip('.')
                if e in ('jpg', 'jpeg', 'png', 'webp'):
                    return e
        return None

    if not folder or not os.path.isdir(folder):
        return {}
    candidates = ([(os.path.basename(os.path.normpath(folder)), folder)] if zooms(folder) else
                  [(name, os.path.join(folder, name)) for name in sorted(os.listdir(folder))])
    sets = {}
    for name, path in candidates:
        z, e = zooms(path), ext(path) if zooms(path) else None
        if z and e:
            sets[name] = {'path': path, 'ext': e, 'max_z': max(z)}
    return sets


TILE_SETS = find_tile_sets(TILES)
print(f'Offline maps in {TILES}: ' + (', '.join(TILE_SETS) if TILE_SETS else 'none, so online only'), flush=True)
# The Map button's choices, in order: each offline set over the online map (the first is used from the start),
# then the online map alone
ONLINE_ONLY = 'online only'
MAPS = list(TILE_SETS) + [ONLINE_ONLY]


def online_layer():
    """OpenStreetMap, always the bottom layer"""
    return dl.TileLayer(url="https://tile.openstreetmap.org/{z}/{x}/{y}.png",
                        attribution='&copy; OpenStreetMap contributors',
                        noWrap=True, minZoom=1, maxZoom=22, maxNativeZoom=19, zIndex=1)


def offline_layer(name):
    """The offline tile set drawn over the online map: [] for none. Zoomed in past its most detailed tiles,
    those are enlarged. Where it has no tile, the online map shows through."""
    if name not in TILE_SETS:
        return []
    t = TILE_SETS[name]
    # Its own id per set, so switching sets makes a new layer: an existing one keeps its first maxNativeZoom
    return [dl.TileLayer(id=f'offline-tiles-{list(TILE_SETS).index(name)}',
                         url=f"/tiles/{name}/{{z}}/{{x}}/{{y}}.{t['ext']}", attribution=f'Offline map: {name}',
                         noWrap=True, minZoom=1, maxZoom=22, maxNativeZoom=t['max_z'], zIndex=2)]


def map_label(name):
    return f'Map: online + {name}' if name in TILE_SETS else 'Map: online only'


# A transparent tile, for places an offline set doesn't cover, so the online map underneath shows
BLANK_TILE = base64.b64decode('iVBORw0KGgoAAAANSUhEUgAAAAEAAAABCAYAAAAfFcSJAAAADUlEQVR4nGNgYGBgAAAABQABpfZFQAAAAABJRU5ErkJggg==')


server = app.server  # Dash's underlying Flask app
@server.route("/tiles/<name>/<path:path>")
def serve_tiles(name, path):
    if name not in TILE_SETS:
        return 'No such tile set', 404
    try:
        return send_from_directory(TILE_SETS[name]['path'], path)
    except NotFound:
        return Response(BLANK_TILE, mimetype='image/png')


# Map pins and heading arrows in each vehicle's colour, drawn when first asked for
@functools.lru_cache(maxsize=4096)
def _png(kind, colour, n):
    rgb = tuple(int(colour[i:i + 2], 16) for i in (0, 2, 4))
    if kind == 'pin':
        im = markers.pin(n, rgb)
    else:   # the arrow a little lighter than the pin, turned clockwise like a compass heading
        im = _arrow(tuple(round(c + (255 - c) * 0.35) for c in rgb)).rotate(-n, resample=markers.Image.BICUBIC)
    out = io.BytesIO()
    im.save(out, 'PNG')
    return out.getvalue()


@functools.lru_cache(maxsize=64)
def _arrow(rgb):
    return markers.arrow(rgb)


@server.route("/icon/<kind>/<colour>/<int:n>.png")
def serve_icon(kind, colour, n):
    if kind not in ('pin', 'arrow') or not re.fullmatch(r'[0-9a-f]{6}', colour) or not 0 <= n <= 359:
        return 'No such icon', 404
    return Response(_png(kind, colour, n), mimetype='image/png', headers={'Cache-Control': 'max-age=86400'})


def pin_url(colour, sysid):
    return f"/icon/pin/{colour.lstrip('#')}/{sysid}.png"


def arrow_url(colour, heading):
    return f"/icon/arrow/{colour.lstrip('#')}/{int(round(heading or 0)) % 360}.png"


#To use SAS, tiles must be downloaded before an export to get all levels wanted when using the OSM export?
#use SAS -> area select -> export -> KML for Google Earth -> Tile format=OSmAnd+Tiles

def height_box(label, box_id, value):
    return html.Div([
        html.Div(label, style={'fontSize': '11px', 'lineHeight': '12px'}),
        dcc.Input(id=box_id, type='number', value=value, min=ALT_MIN, max=ALT_MAX, step=1,
                  style={'width': '70px', 'height': '24px', 'fontSize': '14px', 'boxSizing': 'border-box'}),
    ], style={'display': 'flex', 'flexDirection': 'column', 'justifyContent': 'center', 'marginRight': '6px'})


app.layout = html.Div([
    # -----------------------------
    # Title
    # -----------------------------
    html.H1(
        "FleetView",
        style={
            'fontFamily': "'Segoe UI', Tahoma, Geneva, Verdana, sans-serif",
            'fontWeight': '600',
            'margin': '10px 0 10px 0'
        }
    ),

    # -----------------------------
    # Full-width button-output display
    # -----------------------------
    html.Div(
        id="button-output",
        style={
            'width': '100%',
            'boxSizing': 'border-box',
            'minHeight': '42px',
            'padding': '12px',
            'fontWeight': 'normal',
            'backgroundColor': '#f9f9f9',
            'border': '1px solid #ddd',
            'marginBottom': '12px',
            'textAlign': 'left',
            'fontSize': '14px',
            'borderRadius': '8px',
            'fontFamily': "'Segoe UI', Tahoma, Geneva, Verdana, sans-serif"
        }
    ),

    # -----------------------------
    # Buttons for every vehicle at once. Goto is one vehicle at a time, from its own row.
    # -----------------------------
    html.Div(
        [
            html.Button("ARM ALL", id="arm-all", n_clicks=0, style={**BTN_STYLE, 'marginRight': '6px'}),
            html.Button("TAKEOFF ALL", id="takeoff-all", n_clicks=0, style={**BTN_STYLE, 'marginRight': '6px'}),
            height_box("Takeoff alt (m)", 'takeoff-alt', TAKEOFF_ALT_START),
            html.Button("HOLD ALL", id="hold-all", n_clicks=0, style={**BTN_STYLE, 'marginRight': '6px'}),
            html.Button("LAND ALL", id="land-all", n_clicks=0, style={**BTN_STYLE, 'marginRight': '6px'}),
            html.Button("RTL ALL", id="rtl-all", n_clicks=0, style=BTN_STYLE),

            # Confirm dialogs for ALL buttons (not HOLD: that one should be quick)
            dcc.ConfirmDialog(id='confirm-arm-all', message='Are you sure you want to ARM ALL vehicles?'),
            dcc.ConfirmDialog(id='confirm-takeoff-all'),
            dcc.ConfirmDialog(id='confirm-land-all', message='Are you sure you want to LAND ALL vehicles?'),
            dcc.ConfirmDialog(id='confirm-rtl-all', message='Are you sure you want to RTL ALL vehicles?'),
        ],
        style={'marginBottom': '12px', 'display': 'flex', 'alignItems': 'stretch', 'flexWrap': 'wrap', 'rowGap': '6px'}
    ),

    # -----------------------------
    # Main content: map + agents panel
    # -----------------------------
    html.Div([
        html.Div(
            children=[
                dl.Map(
                    id='agent-map',
                    center=MAP_START,
                    zoom=MAP_ZOOM,
                    minZoom=1,
                    maxZoom=22,
                    doubleClickZoom=False,      # double-click picks the goto point
                    children=[
                        online_layer(),
                        dl.LayerGroup(id='map-tiles', children=offline_layer(MAPS[0])),  # the Map button swaps it
                        dl.LayerGroup(id='map-markers'),     # vehicles and their goto targets
                        dl.LayerGroup(id='layer-custom'),    # the double-clicked point, topmost
                    ],
                    style={'width': '100%', 'height': '100%'}
                ),

                # Floating panel (top-right)
                html.Div(
                    children=[
                        html.Button("Centre view", id="map-center", n_clicks=0,
                                    style={**BTN_STYLE, 'width': '100%', 'marginBottom': '8px', 'padding': '0 8px'}),
                        # The goto point: a double-click fills in Lat and Lon, and typing in them moves the cross
                        *[html.Div([
                            html.Div(label, style={'fontSize': '12px', 'marginBottom': '2px'}),
                            dcc.Input(id=box_id, type='number', value=value, step='any', debounce=True,
                                      style={'width': '100%', 'height': '30px', 'fontSize': '13px',
                                             'boxSizing': 'border-box'}, **limits),
                        ], style={'marginBottom': '4px'}) for label, box_id, value, limits in (
                            ('GOTO lat', 'goto-lat', None, {'min': -90, 'max': 90}),
                            ('GOTO lon', 'goto-lon', None, {'min': -180, 'max': 180}),
                            ('GOTO alt (m)', 'goto-alt', GOTO_ALT_START, {'min': ALT_MIN, 'max': ALT_MAX}),
                        )],
                        html.Div(id='goto-text', children='Double-click the map, or type a point',
                                 style={'fontSize': '11px', 'marginTop': '2px', 'color': '#555'}),
                    ],
                    style={
                        'position': 'absolute',   # float above map
                        'top': '10px',
                        'right': '10px',
                        'width': '130px',
                        'backgroundColor': 'rgba(255, 255, 255, 0.95)',
                        'padding': '8px',
                        'borderRadius': '8px',
                        'boxShadow': '0 2px 6px rgba(0,0,0,0.2)',
                        'zIndex': 1000,
                        'display': 'flex',
                        'flexDirection': 'column',
                        'alignItems': 'stretch',
                    }
                ),

                # Small options along the bottom (right, above the map credits)
                html.Div([
                    html.Button(map_label(MAPS[0]), id='map-choice', n_clicks=0,
                                title='Click for the next offline map over the online one' if len(MAPS) > 1 else
                                      f'No offline maps: put tile sets ({{z}}/{{x}}/{{y}}.jpg) in {TILES}',
                                style={'fontSize': '12px', 'padding': '1px 8px', 'borderRadius': '4px',
                                       'border': '1px solid #bbb', 'backgroundColor': '#fff', 'cursor': 'pointer',
                                       'maxWidth': '220px', 'overflow': 'hidden', 'textOverflow': 'ellipsis',
                                       'whiteSpace': 'nowrap'}),
                    dcc.Checklist(
                        id='auto-centre',
                        options=[{'label': ' Centre on first vehicle', 'value': 'on'}],
                        value=['on'],
                    ),
                ], style={'position': 'absolute', 'bottom': '22px', 'right': '10px', 'zIndex': 1000,
                          'fontSize': '12px', 'backgroundColor': 'rgba(255, 255, 255, 0.85)',
                          'padding': '3px 6px', 'borderRadius': '4px', 'display': 'flex', 'alignItems': 'center',
                          'gap': '10px'}),
            ],
            id='map-container',
            style={'position': 'relative', 'width': '100%', 'height': '100%'}
        ),

        # AGENTS BAR overlay
        html.Div(
            [
                html.Div([
                    html.Span('FlightBoard', className='board-title'),
                    html.Button('Show hidden', id='show-hidden-btn', n_clicks=0, className='board-small-btn'),
                ], className='board-head'),
                html.Button("⯈⯈⯈", id="toggle-agents", className="toggle-btn", title='More or fewer columns'),
                html.Div(id='agent-container', children=[])    # one row per vehicle, rebuilt twice a second
            ],
            id='agents-bar',
            className='collapsed'  # start collapsed
        )
    ], style={
        'position': 'relative',
        'flex': '1 1 auto',     # the rest of the screen below the buttons, so the page never scrolls
        'minHeight': 0,
        'width': '100%',
        'display': 'flex',
        'flexDirection': 'row'
    }),

    dcc.Interval(id='interval-agents', interval=500, n_intervals=0),  # agent bars
    dcc.Interval(id='interval-map', interval=250, n_intervals=0),     # map markers
    dcc.Store(id='goto-point'),                 # [lat, lon] of the last double-click
    dcc.Store(id='auto-centred', data=False),   # the once-off "centre on first vehicle" has happened
    dcc.Store(id='show-hidden', data=False),    # show the IDs fleet_meta.json hides
], style={'height': '100vh', 'display': 'flex', 'flexDirection': 'column', 'boxSizing': 'border-box',
          'padding': '0 8px 8px 8px'})

# -----------------------------
# Utility functions
# -----------------------------
def hb_color(last_hb):
    if last_hb < 3.5:
        return '#d4f4dd'  # green
    elif last_hb < 9.5:
        return '#fff4c2'  # amber
    else:
        return '#f4d4d4'  # red

# ---------------------------
# Command buttons in each row (the grid is in assets/agents_bar.css)
# ---------------------------

button_style = {
    'width': '100%',
    'height': '100%',
    'fontSize': '13px',
    'padding': '0 2px',
    'borderRadius': '4px'
}




def kind_label(c):
    """What it is, with Q or P for a quadplane hovering or flying as a plane"""
    if c.kind != 'vtol':
        return c.kind or '?'
    state = c.vtol_state
    if state in (mav.MAV_VTOL_STATE_MC, mav.MAV_VTOL_STATE_TRANSITION_TO_MC):
        return 'vtol,Q'
    if state in (mav.MAV_VTOL_STATE_FW, mav.MAV_VTOL_STATE_TRANSITION_TO_FW):
        return 'vtol,P'
    return 'vtol'


# Vehicle type symbols (assets/ardupilot_vehicle_icons/mono: drawn in the text's colour), by roster kind
KIND_ICONS = {k: f'/assets/ardupilot_vehicle_icons/mono/{k}.svg' for k in ('copter', 'plane', 'vtol', 'rover', 'boat', 'sub')
              if os.path.exists(os.path.join(HERE, 'assets', 'ardupilot_vehicle_icons', 'mono', f'{k}.svg'))}


def kind_icon(kind):
    """The type's symbol, or an empty space the same size (ground stations, others, not heard yet)"""
    if kind in KIND_ICONS:
        return html.Img(src=KIND_ICONS[kind], className='kind-icon', alt=kind)
    return html.Span(className='kind-icon')


def _shown(value, fmt, missing='-'):
    return missing if value is None else format(value, fmt)


def command_button(sysid, action, kind):
    label = 'Surface' if (action == 'land' and kind == 'sub') else action.upper() if action == 'rtl' else action.capitalize()
    usable = action in ACTIONS.get(kind, ())
    return html.Button(label, id={'type': 'agent-btn', 'index': f'{sysid}-{action}'}, n_clicks=0, disabled=not usable,
                       style=button_style if usable else {**button_style, **DISABLED_BTN_STYLE})


def create_agent_bar(sysid, last_hb, gps, batt, msgs, armed, airborne, mode, rtlactive, ack=None,
                     kind=None, state=None, label=None, colour=None, name=None, hidden=False, wrong=None, notes=None):
    """
    One vehicle's row: four columns (name, status, position, commands), each with a class. The widths, and
    which columns show when the side bar is collapsed, are in assets/agents_bar.css, by screen size.
    Values not heard yet are None (gps is lat, lon, alt). colour is the tab down its left edge (the same as
    its map pin), name and notes its name and notes from fleet_meta.json (the notes only in the tooltip of its
    SYSID, so they don't pop up as the mouse crosses the board), wrong a line saying it isn't the type the
    file expects.
    """
    dormant = state == 'dormant'
    hb = 'never' if last_hb == float('inf') else f'{last_hb:.1f}s'
    title = f"{'! ' if wrong else ''}SYSID {sysid} {label or kind or '?'}"
    tooltip = '\n'.join(t for t in (f"SYSID {sysid} {name or ''} {label or kind or '?'}".replace('  ', ' '), wrong,
                                    'dormant: not heard for a while' if dormant else None,
                                    'hidden in fleet_meta.json' if hidden else None, notes) if t)
    if name:        # four lines either way: the name takes the second, heartbeat and rate share the third
        middle = [html.Div(name, title=name, className='line line-name'),
                  html.Div(f"HB: {hb} {msgs:.1f}/s", className='line line-hb')]
    else:
        middle = [html.Div(f"HB: {hb}" + (' dormant' if dormant else ''), className='line line-hb'),
                  html.Div(f"Msgs/s: {msgs:.1f}", className='line line-rate')]
    classes = 'agent-row' + (' dormant' if dormant else '') + (' hidden' if hidden else '') + (' wrong' if wrong else '')
    style = {'backgroundColor': '#e4e4e4' if dormant or hidden else hb_color(last_hb)}
    if colour:
        style['borderLeft'] = f'8px solid {colour}'
    return html.Div(
        id=f"agent-bar-{sysid}",
        className=classes,
        style=style,
        children=[
            html.Div([
                html.Div([kind_icon(kind), title], title=tooltip, className='line name-title'),
                *middle,
                html.Div(f"Mode: {mode or '?'}", className='line'),
            ], className='agent-col col-name'),
            html.Div([
                status_indicator(armed, "Armed"),
                status_indicator(airborne, "Airborne"),
                status_indicator(rtlactive, "RTL ON"),
                ack_indicator(ack),         # result of the last command sent from FleetView
            ], className='agent-col col-status'),
            html.Div([
                html.Div(f"Lat: {_shown(gps[0], '.6f')}", className='line'),
                html.Div(f"Lon: {_shown(gps[1], '.6f')}", className='line'),
                html.Div(f"Alt: {_shown(gps[2], '.1f')}", className='line'),
                html.Div(f"Batt: {'?' if batt is None else f'{batt:.0f}%'}", className='line'),
            ], className='agent-col col-pos'),
            html.Div(
                [command_button(sysid, action, kind) for action in COMMANDS],     # unique IDs for the callback
                className='agent-col col-cmds'),
        ],
    )


def status_square(is_on, label):
    return html.Div(
        title=label,
        style={
            'width': '11px',
            'height': '11px',
            'flex': '0 0 auto',
            'marginBottom': '0',  # remove margin from the circle itself
            'backgroundColor': '#BDBDBD' if is_on is None else ('#4CAF50' if is_on else '#F44336'),
            'border': '1px solid #333',
            'borderRadius': '50%',
            'boxShadow': '0 1px 2px rgba(0,0,0,0.2)',
        }
    )

def ack_indicator(ack):
    """The last command's result, as a little console line so it doesn't read as a status light: white for
    done, red for refused, an empty prompt when nothing recent. The full text is the tooltip."""
    recent = ack is not None and (time.time() - ack[2]) <= ACK_SHOW_SECONDS
    text = f'> {ack[0]}' if recent else '>'
    tooltip = (ack[3] if len(ack) > 3 and ack[3] else ack[0]) if recent else 'Last command from FleetView'
    return html.Div(text, title=tooltip, className='cmd-box', style={
        'fontFamily': "'Courier New', Courier, monospace", 'fontSize': '12px', 'fontWeight': 'bold',
        'color': '#ffffff' if not recent or ack[1] else '#ff7b7b', 'backgroundColor': '#2b2b2b',
        'borderRadius': '3px', 'padding': '1px 4px', 'boxSizing': 'border-box', 'width': '100%',
        'whiteSpace': 'nowrap', 'overflow': 'hidden', 'textOverflow': 'ellipsis', 'marginTop': '0.2vh',
    })

def status_indicator(is_on, label, tooltip=None):
    return html.Div(
        [
            status_square(is_on, tooltip or label),
            html.Span(
                label,
                title=tooltip or label,
                style={
                    'fontSize': '13px',
                    'marginLeft': '5px',
                    'whiteSpace': 'nowrap',
                }
            )
        ],
        style={
            'display': 'flex',
            'alignItems': 'center',
            'marginBottom': '1px'
        }
    )


# -----------------------------
# Callbacks: one vehicle's buttons
# -----------------------------
@app.callback(
    Output('button-output', 'children', allow_duplicate=True),
    Input({'type': 'agent-btn', 'index': ALL}, 'n_clicks'),
    State('takeoff-alt', 'value'),
    State('goto-point', 'data'),
    State('goto-alt', 'value'),
    prevent_initial_call=True
)
def vehicle_button(n_clicks, takeoff_alt, goto_point, goto_alt):
    # The agent bars are rebuilt every 500 ms, which also fires this callback with fresh
    # buttons (n_clicks = 0). Only act on the button that was actually clicked.
    btn_id = ctx.triggered_id
    if not btn_id or not ctx.triggered or not ctx.triggered[0]['value']:
        return dash.no_update
    sysid, action = btn_id['index'].split('-')
    if not sysid.isdigit() or action not in COMMANDS:
        return dash.no_update
    return receiver.command(int(sysid), action, takeoff_alt=takeoff_alt, goto=goto_point, goto_alt=goto_alt)


# -----------------------------
# Callbacks: the map's view
# -----------------------------
def fleet_view():
    """A viewport showing every vehicle with a position, or None if none has one"""
    placed = [receiver.roster.get(sysid) for sysid in shown_on_map(False)]
    lats = [c.lat for c in placed if c is not None and c.lat is not None]
    lons = [c.lon for c in placed if c is not None and c.lat is not None]
    if not lats:
        return None
    centre = [sum(lats) / len(lats), sum(lons) / len(lons)]
    if len(lats) == 1:
        return {'center': centre}                       # one vehicle: keep the zoom
    span = max(max(lats) - min(lats), max(lons) - min(lons))
    zoom = next((z for limit, z in ((0.0005, 19), (0.001, 18), (0.005, 17), (0.01, 16), (0.02, 15),
                                    (0.05, 14), (0.1, 13)) if span < limit), 11)
    return {'center': centre, 'zoom': zoom}


@app.callback(
    Output('map-tiles', 'children'),
    Output('map-choice', 'children'),
    Input('map-choice', 'n_clicks'),
    prevent_initial_call=True
)
def next_map(n_clicks):
    """Each click: the next offline tile set over the online map, then the online map alone"""
    if len(MAPS) < 2:
        return dash.no_update, dash.no_update
    name = MAPS[(n_clicks or 0) % len(MAPS)]
    return offline_layer(name), map_label(name)


@app.callback(
    Output('agent-map', 'viewport'),
    Input('map-center', 'n_clicks'),
    prevent_initial_call=True
)
def center_map_on_agents(n_clicks):
    return fleet_view() or dash.no_update


@app.callback(
    Output('agent-map', 'viewport', allow_duplicate=True),
    Output('auto-centred', 'data'),
    Input('interval-agents', 'n_intervals'),
    State('auto-centre', 'value'),
    State('auto-centred', 'data'),
    prevent_initial_call=True
)
def centre_on_first_vehicle(n, on, done):
    """Once, when the page opens: move from the default place to the first vehicles heard"""
    if done or not on:
        return dash.no_update, dash.no_update
    view = fleet_view()
    if view is None:
        return dash.no_update, dash.no_update
    return view, True


# -----------------------------
# Callbacks: the board
# -----------------------------
@app.callback(
    Output('show-hidden', 'data'),
    Input('show-hidden-btn', 'n_clicks'),
    prevent_initial_call=True
)
def toggle_hidden(n):
    return bool(n and n % 2 == 1)


def board_sections(show_hidden):
    """The board's vehicles, as lists of system IDs: one per group in fleet_meta.json (in its order), then those
    in none, then the dormant, then the hidden if they're shown. Empty lists left out. Also the number hidden."""
    META.refresh()
    named = {g: [] for g in META.groups}
    rest, dormant, hidden = [], [], []
    for sysid in receiver.on_display():         # ascending SYSID order
        if META.is_hidden(sysid):
            hidden.append(sysid)
        elif receiver.roster.state_of(sysid) == 'dormant':
            dormant.append(sysid)
        else:
            named.get(META.group(sysid), rest).append(sysid)
    sections = [ids for ids in (*named.values(), rest, dormant, hidden if show_hidden else []) if ids]
    return sections, len(hidden)


def shown_on_map(show_hidden):
    return [sysid for sysid in receiver.on_display() if show_hidden or not META.is_hidden(sysid)]


@app.callback(
    Output('agent-container', 'children'),
    Output('show-hidden-btn', 'children'),
    Output('show-hidden-btn', 'title'),
    Input('interval-agents', 'n_intervals'),
    Input('show-hidden', 'data'),
)
def update_dashboard(n, show_hidden):
    sections, n_hidden = board_sections(show_hidden)
    bars = []
    for i, ids in enumerate(sections):
        if i:
            bars.append(html.Div(className='group-gap'))     # a thicker line between groups
        bars += [bar for bar in (vehicle_bar(sysid) for sysid in ids) if bar is not None]
    button = f"{'Hide' if show_hidden else 'Show'} hidden ({n_hidden})"
    tip = (f'IDs hidden in {META.path}: {", ".join(map(str, sorted(META.hidden))) or "none"}' if META.loaded else
           f'Nothing is hidden: list IDs under "hide" in {META.path} (see fleet_meta.example.json)')
    return bars, button, tip


def vehicle_bar(sysid):
    c = receiver.roster.get(sysid)
    if c is None:
        return None
    with receiver.lock:
        ack = receiver.last_ack.get(sysid)
    v = c.is_vehicle            # a ground station or the like: no mode or status lights (grey)
    return create_agent_bar(
        sysid=sysid,
        last_hb=c.age('heartbeat'),
        gps=(c.lat, c.lon, c.alt if c.alt is not None else c.alt_msl),
        batt=c.battery,
        msgs=c.rate,
        armed=bool(c.armed) if v else None,
        airborne=c.airborne if v else None,
        mode=c.mode if v else '-',
        rtlactive=c.mode in RETURNING if v else None,
        ack=ack,
        kind=c.kind,
        label=kind_label(c),
        state=receiver.roster.state_of(sysid),
        colour=META.colour(sysid),
        name=META.name(sysid),
        notes=META.notes(sysid),
        hidden=META.is_hidden(sysid),
        wrong=META.wrong_type(sysid, c.kind),
    )

@app.callback(
    Output("agents-bar", "className"),
    Output("toggle-agents", "children"),
    Input("toggle-agents", "n_clicks")
)
def toggle_agents_bar(n):
    if n and n % 2 == 1:
        return "expanded", "⯇⯇⯇"
    return "collapsed", "⯈⯈⯈"


# -----------------------------
# Callbacks: map markers
# -----------------------------
@app.callback(
    Output('map-markers', 'children'),
    Input('interval-map', 'n_intervals'),
    State('show-hidden', 'data'),
)
def update_map_markers(n, show_hidden):
    markers = []
    for sysid in shown_on_map(show_hidden):
        c = receiver.roster.get(sysid)
        if c is None or c.lat is None:
            continue
        lat, lon = c.lat, c.lon
        _alt = c.alt if c.alt is not None else c.alt_msl
        heading = c.heading or 0
        dormant = receiver.roster.state_of(sysid) == 'dormant'
        colour = META.colour(sysid)             # the same as the tab on its bar
        name = META.name(sysid)
        opacity = 0.45 if dormant else 1.0
        markers.append(
            dl.Marker(
                position=[lat, lon],
                children=dl.Tooltip(f"SYSID: {sysid}{' ' + name if name else ''} {c.kind or '?'}"
                                    f"{' (dormant)' if dormant else ''}, Alt: {_shown(_alt, '.1f')}"),
                icon={
                    "iconUrl": pin_url(colour, sysid),
                    "iconSize": [48, 48],
                    "iconAnchor": [24, 48],
                },
                opacity=opacity,
                zIndexOffset=1000
            )
        )

        # Arrow pointing along its heading, a lighter shade of its colour
        size = 120
        anchor_x, anchor_y = compute_arrow_anchor((size, size), heading)
        markers.append(
            dl.Marker(
                position=[lat, lon],
                icon={
                    "iconUrl": arrow_url(colour, heading),
                    "iconSize": [size, size],
                    "iconAnchor": [anchor_x, anchor_y]
                },
                opacity=opacity,
                zIndexOffset=999  # below drone marker
            )
        )

        # Where its last goto from FleetView is taking it, while it's still in GUIDED
        with receiver.lock:
            target = receiver.targets.get(sysid)
        if target and c.mode == 'GUIDED':
            t_lat, t_lon, t_alt = target
            markers.append(
                dl.Marker(
                    position=[t_lat, t_lon],
                    children=dl.Tooltip(f"SYSID {sysid} goto" + (f", Alt {t_alt:g}" if c.kind in FLYING else '')),
                    icon={"iconUrl": f"/assets/redNumberMarkers/number_{sysid}.png",
                          "iconSize": [40, 40], "iconAnchor": [20, 40]},
                    zIndexOffset=500
                )
            )
    return markers


def compute_arrow_anchor(image_size_px, rotation_deg):
    """
    Compute the anchor for a rotated arrow image so the base of the arrow
    stays at the marker position.

    :param image_size_px: tuple (width, height) of the image in pixels
    :param rotation_deg: rotation angle in degrees, clockwise
    :return: [anchor_x, anchor_y] in pixels (top-left origin)
    """
    w, h = image_size_px
    cx, cy = w / 2, h / 2  # image center

    # Original base position: bottom-center
    base_x, base_y = cx, h

    # Translate base to origin
    rel_x, rel_y = base_x - cx, base_y - cy     #first is always 0

    # Rotate clockwise
    theta = math.radians(-rotation_deg)
    new_y = rel_y * math.cos(theta)
    new_x = rel_y * math.sin(theta)

    # Translate back to image coordinates
    new_base_x = cx + new_x
    new_base_y = cy + new_y

    return [round(new_base_x, 1), round(new_base_y, 1)]



@app.callback(
    Output('goto-lat', 'value'),
    Output('goto-lon', 'value'),
    Input('agent-map', 'n_dblclicks'),
    State('agent-map', 'dblclickData'),
    prevent_initial_call=True
)
def pick_goto_point(n_dblclicks, dblclickData):
    """A double-click fills in the boxes; the boxes then place the cross (below)"""
    if n_dblclicks is None or dblclickData is None:
        return dash.no_update, dash.no_update
    return round(dblclickData['latlng']['lat'], 7), round(dblclickData['latlng']['lng'], 7)


@app.callback(
    Output('layer-custom', 'children'),
    Output('goto-point', 'data'),
    Output('goto-text', 'children'),
    Input('goto-lat', 'value'),
    Input('goto-lon', 'value'),
    prevent_initial_call=True
)
def place_goto_point(lat, lon):
    """The goto point is whatever the Lat and Lon boxes say"""
    if lat is None or lon is None:
        return [], None, 'Double-click the map, or type a point'
    if not (-90 <= lat <= 90 and -180 <= lon <= 180):
        return [], None, 'Not a place on Earth'
    marker = dl.Marker(
        position=[lat, lon],
        icon={"iconUrl": "/assets/cross.png", "iconSize": [48, 48], "iconAnchor": [24, 24]},
        children=dl.Tooltip(f"Goto point {lat:.6f}, {lon:.6f}")
    )
    return [marker], [lat, lon], 'Goto point set'


# -----------------------------
# Callbacks: ALL buttons, the risky ones after a confirmation
# -----------------------------
@app.callback(
    Output('confirm-arm-all', 'displayed'),
    Input('arm-all', 'n_clicks'),
    prevent_initial_call=True
)
def show_arm_all_confirm(n):
    return True

@app.callback(
    Output('confirm-takeoff-all', 'displayed'),
    Output('confirm-takeoff-all', 'message'),
    Input('takeoff-all', 'n_clicks'),
    State('takeoff-alt', 'value'),
    prevent_initial_call=True
)
def show_takeoff_all_confirm(n, takeoff_alt):
    #Show the altitude in the dialog so it can be checked before confirming
    return True, (f'Are you sure you want to TAKEOFF ALL vehicles to {takeoff_alt} m above take-off? '
                  f'(Copters and VTOLs climb at least {TAKEOFF_MIN["copter"]} m. Planes climb to their own TKOFF_ALT.)')

@app.callback(
    Output('confirm-land-all', 'displayed'),
    Input('land-all', 'n_clicks'),
    prevent_initial_call=True
)
def show_land_all_confirm(n):
    return True

@app.callback(
    Output('confirm-rtl-all', 'displayed'),
    Input('rtl-all', 'n_clicks'),
    prevent_initial_call=True
)
def show_rtl_all_confirm(n):
    return True


@app.callback(
    Output('button-output', 'children'),
    Input('confirm-arm-all', 'submit_n_clicks'),
    Input('confirm-takeoff-all', 'submit_n_clicks'),
    Input('hold-all', 'n_clicks'),
    Input('confirm-land-all', 'submit_n_clicks'),
    Input('confirm-rtl-all', 'submit_n_clicks'),
    State('takeoff-alt', 'value'),
    prevent_initial_call=True
)
def handle_all_buttons(n_arm, n_takeoff, n_hold, n_land, n_rtl, takeoff_alt):
    action = {'confirm-arm-all': 'arm', 'confirm-takeoff-all': 'takeoff', 'hold-all': 'hold',
              'confirm-land-all': 'land', 'confirm-rtl-all': 'rtl'}.get(ctx.triggered_id)
    if action is None or not ctx.triggered[0]['value']:
        return dash.no_update
    return send_command_all(action, takeoff_alt)


def send_command_all(action, takeoff_alt=None):
    """One command to every vehicle that has it. Returns a line for the page."""
    sent, skipped, hidden = [], [], []
    for sysid in receiver.commandable():
        c = receiver.roster.get(sysid)
        if c is None:
            continue
        if META.is_hidden(sysid):           # not on the board, so not in ALL
            hidden.append(f'{c.kind} {sysid}')
        elif action in ACTIONS.get(c.kind, ()):
            receiver.command(sysid, action, takeoff_alt=takeoff_alt)
            sent.append(f'{c.kind} {sysid}')
        else:
            skipped.append(f'{c.kind} {sysid}')
    if not sent and not skipped and not hidden:
        return f'{action.upper()} ALL: no vehicles heard in the last few seconds'
    return (f"{action.upper()} ALL sent to {', '.join(sent) or 'none'}"
            + (f" (not for {', '.join(skipped)})" if skipped else '')
            + (f" (hidden, not sent: {', '.join(hidden)})" if hidden else ''))


werkzeug_logger = logging.getLogger('werkzeug')
werkzeug_logger.setLevel(logging.ERROR)  # Only show errors

# Optionally, suppress Dash internal callback logs too
dash_logger = logging.getLogger('dash')
dash_logger.setLevel(logging.ERROR)

# -----------------------------
# Run server
# -----------------------------
def open_browser(url, wait_s=30):
    """Once the page answers, open it in the default browser"""
    host, port = url.split('//')[1].rstrip('/').split(':')
    end = time.monotonic() + wait_s
    while time.monotonic() < end:
        try:
            socket.create_connection((host, int(port)), timeout=1).close()
            break
        except OSError:
            time.sleep(0.3)
    try:
        if not webbrowser.open(url):
            print(f'Could not open a browser: open {url} yourself', flush=True)
    except Exception as e:                  # no browser on this machine, or none it can start
        print(f'Could not open a browser ({e}): open {url} yourself', flush=True)


if __name__ == "__main__":
    # Only this computer by default. FLEETVIEW_HOST=0.0.0.0 shows it to the network (no password).
    HOST = os.environ.get('FLEETVIEW_HOST', '127.0.0.1')
    PORT = 8050
    url = f'http://127.0.0.1:{PORT}/'
    print(f'\nFleetView is at {url}', flush=True)
    if HOST == '0.0.0.0':
        try:
            mine = sorted({a for a in socket.gethostbyname_ex(socket.gethostname())[2] if not a.startswith('127.')})
        except OSError:
            mine = []
        for a in mine:
            print(f'  and, from other computers on the network, http://{a}:{PORT}/', flush=True)
    # FLEETVIEW_BROWSER=off: only print the address
    if os.environ.get('FLEETVIEW_BROWSER', '').strip().lower() not in ('off', '0', 'no'):
        print('Opening it in your browser.', flush=True)
        threading.Thread(target=open_browser, args=(url,), daemon=True).start()
    print(flush=True)
    app.run(debug=False, host=HOST, port=PORT)
