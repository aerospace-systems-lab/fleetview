# FleetView
# Copyright (c) 2025-2026 Kieran Wood and The University of Manchester (Aerospace Systems Lab)
# Licensed under the PolyForm Noncommercial License 1.0.0. See LICENSE.
"""
FleetView's MAVLink connection: who's there (ArduFleet's roster), and the six commands its buttons send.
"""
import math
import os
import sys
import threading
import time

# Who's out there comes from ArduFleet's roster (ardufleet/roster.py, which stands alone). FleetView runs its
# own copy on its own connection. FLEETVIEW_ARDUFLEET can point at another ArduFleet folder (for development).
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.environ.get('FLEETVIEW_ARDUFLEET') or os.path.join(HERE, 'external', 'ardufleet'))
from ardufleet.roster import Link, Roster                                    # noqa: E402
from pymavlink import mavutil                                               # noqa: E402

mav = mavutil.mavlink

# Heights in metres above home. The minimum takeoff heights are ArduFleet's: always at least this high.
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
        self.listeners = []         # add-ons' on_message(msg, contact): every message, after the roster
        self._listener_errors = set()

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
        for listener in self.listeners:
            try:
                listener(msg, c)
            except Exception as e:      # an add-on's mistake must not stop the stream; said once per kind
                said = (listener, msg.get_type())
                if said not in self._listener_errors:
                    self._listener_errors.add(said)
                    print(f"{time.strftime('%H:%M:%S')} [--] warning    add-on could not handle {msg.get_type()}: "
                          f"{e!r}", flush=True)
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
    def command(self, sysid, action, takeoff_alt=None, goto=None, goto_alt=None, yaw=None):
        """Start one command on one vehicle. Returns at once, with a line for the page. yaw (degrees, goto
        only): the way a copter faces once it's there; other types ignore it."""
        c = self.roster.get(sysid)
        if c is None or sysid not in self.commandable():
            return f'{sysid}: not heard in the last few seconds, nothing sent'
        if action not in ACTIONS.get(c.kind, ()):
            return f"{c.kind or '?'} {sysid}: no {action}"
        with self.lock:
            job = self._job[sysid] = self._job.get(sysid, 0) + 1
        args = {'takeoff': (takeoff_alt,), 'goto': (goto, goto_alt, yaw)}.get(action, ())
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

    def _target(self, c, lat, lon, alt, yaw=None):
        """A position target (copter, rover, boat, and a hovering quadplane's hold), facing `yaw` degrees if
        given. These get no answer, so it's sent three times."""
        mask = (mav.POSITION_TARGET_TYPEMASK_VX_IGNORE | mav.POSITION_TARGET_TYPEMASK_VY_IGNORE |
                mav.POSITION_TARGET_TYPEMASK_VZ_IGNORE | mav.POSITION_TARGET_TYPEMASK_AX_IGNORE |
                mav.POSITION_TARGET_TYPEMASK_AY_IGNORE | mav.POSITION_TARGET_TYPEMASK_AZ_IGNORE |
                mav.POSITION_TARGET_TYPEMASK_YAW_RATE_IGNORE)
        if yaw is None:
            mask |= mav.POSITION_TARGET_TYPEMASK_YAW_IGNORE
        for _ in range(3):
            self._still_mine(c)
            self.mav.set_position_target_global_int_send(
                0, c.sysid, c.compid or 1, mav.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT, mask,
                int(lat * 1e7), int(lon * 1e7), alt, 0, 0, 0, 0, 0, 0, math.radians(yaw or 0), 0)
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

    def _goto(self, c, point, alt, yaw=None):
        """Fly or drive to the double-clicked point (or an add-on's), at the GOTO height (things that fly).
        A copter given `yaw` turns to face that way."""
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
            self._target(c, lat, lon, alt, yaw if c.kind == 'copter' else None)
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
