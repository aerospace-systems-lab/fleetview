# FleetView
# Copyright (c) 2025-2026 Kieran Wood and The University of Manchester (Aerospace Systems Lab)
# Licensed under the PolyForm Noncommercial License 1.0.0. See LICENSE.
"""FleetView: a live map of every vehicle on a MAVLink stream. Run: python fleetview.py"""
import base64
import json
import logging
import math
import os
import sys
import threading
import time
from io import BytesIO

# Who's out there comes from ArduFleet's roster (ardufleet/roster.py, which stands alone). FleetView runs its
# own copy on its own connection. FLEETVIEW_ARDUFLEET can point at another ArduFleet folder (for development).
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.environ.get('FLEETVIEW_ARDUFLEET') or os.path.join(HERE, 'external', 'ardufleet'))
from ardufleet.roster import Link, Roster                                    # noqa: E402

import cv2  # noqa: E402
import dash
import dash_leaflet as dl
import numpy as np
import requests
from dash import ctx, dcc, html
from dash.dependencies import ALL, Input, Output, State
from flask import Response, send_from_directory
from PIL import Image
from pymavlink import mavutil

class MJPEGCamera:
    """
    Connects to an MJPEG HTTP stream and keeps the latest frame ready for display.
    Optimized for minimal latency.
    """

    def __init__(self, url, fps=25):
        self.url = url
        self.fps = fps
        self.frame = None
        self.lock = threading.Lock()
        self.running = True

        self._first_frame_logged = False

        # Start the background thread
        threading.Thread(target=self._reader_loop, daemon=True).start()
        print(f"[CAMERA] MJPEGCamera thread started for URL: {self.url}")

    def _reader_loop(self):
        """
        Continuously reads MJPEG stream from the HTTP server and updates the latest frame.
        """
        frame_count = 0
        while self.running:
            try:
                with requests.get(self.url, stream=True, timeout=10) as r:
                    if r.status_code != 200:
                        print(f"[CAMERA] HTTP {r.status_code} from {self.url}, retrying...")
                        continue

                    bytes_buffer = b""
                    for chunk in r.iter_content(chunk_size=4096):
                        if not self.running:
                            break
                        if chunk:
                            bytes_buffer += chunk

                            # Look for JPEG frame boundaries
                            while True:
                                start = bytes_buffer.find(b'\xff\xd8')
                                end = bytes_buffer.find(b'\xff\xd9')
                                if start != -1 and end != -1 and end > start:
                                    jpg = bytes_buffer[start:end+2]
                                    bytes_buffer = bytes_buffer[end+2:]

                                    frame = cv2.imdecode(np.frombuffer(jpg, np.uint8), cv2.IMREAD_COLOR)
                                    if frame is not None:
                                        with self.lock:
                                            self.frame = frame
                                            frame_count += 1
                                        if not self._first_frame_logged:
                                            print(f"[CAMERA] First frame received from {self.url}")
                                            self._first_frame_logged = True
                                        # Log every 30 frames (approx 1s at 30fps)
                                        if frame_count % 30 == 0:
                                            print(f"[CAMERA] Frame #{frame_count} received from {self.url}")
                                    else:
                                        print("[CAMERA] Failed to decode JPEG frame")
                                else:
                                    break
            except requests.RequestException as e:
                # print(f"[CAMERA] Connection error: {e}, retrying in 10s...")
                print(f"[CAMERA] Connection error, retrying in 10s...")
                bytes_buffer = b""  # reset buffer to avoid partial frames
                time.sleep(2)

    def get_latest_frame(self):
        with self.lock:
            return None if self.frame is None else self.frame.copy()

    def get_frame_base64(self):
        """
        Returns the latest frame as a base64 JPEG for embedding in HTML <img> tags.
        """
        frame = self.get_latest_frame()
        if frame is None:
            return None
        img = Image.fromarray(cv2.cvtColor(frame, cv2.COLOR_BGR2RGB))
        buffer = BytesIO()
        img.save(buffer, format="JPEG", quality=80)
        return base64.b64encode(buffer.getvalue()).decode()

    def stop(self):
        self.running = False
        print(f"[CAMERA] MJPEGCamera for {self.url} stopped")


# Takeoff altitude (m above the take-off point), set from the UI box next to TAKEOFF ALL
TAKEOFF_ALT_DEFAULT = 5
TAKEOFF_ALT_MIN = 1
TAKEOFF_ALT_MAX = 120

# Command acknowledgements shown in each drone's status column
ACK_SHOW_SECONDS = 15           # how long the last result stays on the board
ACK_CMD_NAMES = {               # short names for the commands FleetView sends
    mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM: 'ARM',
    mavutil.mavlink.MAV_CMD_NAV_TAKEOFF: 'TAKEOFF',
    mavutil.mavlink.MAV_CMD_NAV_LAND: 'LAND',
    mavutil.mavlink.MAV_CMD_NAV_RETURN_TO_LAUNCH: 'RTL',
    mavutil.mavlink.MAV_CMD_DO_SET_MODE: 'MODE',
    mavutil.mavlink.MAVLINK_MSG_ID_SET_MODE: 'MODE',     # ArduPilot ACKs SET_MODE (Guided/Hold buttons) with id 11
    mavutil.mavlink.MAV_CMD_DO_MOUNT_CONTROL: 'GIMBAL',
    mavutil.mavlink.MAV_CMD_IMAGE_START_CAPTURE: 'CAPTURE',
    mavutil.mavlink.MAV_CMD_IMAGE_STOP_CAPTURE: 'CAP STOP',
    mavutil.mavlink.MAV_CMD_SET_CAMERA_MODE: 'CAM MODE',
    mavutil.mavlink.MAV_CMD_DO_SET_CAM_TRIGG_INTERVAL: 'INTERVAL',
}
ACK_RESULT_NAMES = {            # MAV_RESULT -> (short text, success?)
    mavutil.mavlink.MAV_RESULT_ACCEPTED: ('OK', True),
    mavutil.mavlink.MAV_RESULT_IN_PROGRESS: ('...', True),
    mavutil.mavlink.MAV_RESULT_TEMPORARILY_REJECTED: ('BUSY', False),
    mavutil.mavlink.MAV_RESULT_DENIED: ('DENIED', False),
    mavutil.mavlink.MAV_RESULT_UNSUPPORTED: ('UNSUPP', False),
    mavutil.mavlink.MAV_RESULT_FAILED: ('FAILED', False),
}

RETURNING = {'RTL', 'LAND', 'QRTL', 'QLAND', 'SMART_RTL', 'AUTO_RTL', 'AUTOLAND'}  # shown as "RTL ON"
PRINTED = {'link', 'joined', 'identified', 'dormant', 'awake', 'forgotten', 'warning'}   # roster events printed

# -----------------------------
# MAVLink Receiver
# -----------------------------
class MAVLinkReceiver:
    """
    FleetView's connection. Which vehicles are there, and their position, mode, battery and so on, come
    from the roster (`self.roster`, one Contact per system ID). This adds what only FleetView needs: the
    results of its own commands, the cameras, and the targets set on the map.
    """
    def __init__(self, connection_string='tcp:127.0.0.1:16000', system_id=253, forget_s=None, status_s=10,
                 events_to=None):
        self.connection_string = connection_string
        self.system_id = system_id
        self.running = True
        self.lock = threading.Lock()

        self.camera_port = {}       # sysid -> int
        self.reinit = {}
        self.video_streams = {}     # sysid -> MJPEGCamera
        self.video_ips = {}         # sysid -> IP of drone for video stream
        self.video_ip_parts = {}
        self.video_ports = {}       # sysid -> port of drone for video stream
        self.is_capturing = {}
        self.targets = {}
        self.rtltargets = {}
        self.last_ack = {}          # sysid -> (label, success, time received)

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
        """System IDs for the board and map: vehicles, and anything not identified yet (not ground
        stations or routers). live=True leaves out the dormant."""
        return [c.sysid for c in self.roster.contacts()
                if (c.is_vehicle or not c.identified) and not (live and self.roster.state_of(c.sysid) == 'dormant')]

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
        if c is not None and c.kind == 'plane':
            # Most quadplanes call themselves plain planes: ask, as ArduFleet does
            self.mav.param_request_read_send(sysid, c.compid or 1, b'Q_ENABLE', -1)

    def on_link_event(self, kind, text):
        self.roster.record(kind, None, text)        # into the events file, like the roster's own
        self.on_event(kind, None, text)

    def status_loop(self, every):
        while self.running:
            time.sleep(every)
            title = (f"{time.strftime('%H:%M:%S')}  {self.connection_string} {'up' if self.link.up else 'DOWN'}   "
                     f"{self.roster.summary()}")
            print('\n' + self.roster.table(title), flush=True)

    # --- hearing -------------------------------------------------------------------------------
    def handle_message(self, msg):
        c = self.roster.feed(msg)
        if c is None or not c.is_vehicle or not c.is_main(msg.get_srcComponent()):
            return
        sysid, t = c.sysid, msg.get_type()

        with self.lock:
            if t == "HEARTBEAT":
                self.reinit.setdefault(sysid, False)
                if (sysid not in self.video_ips):
                    self.request_camera_ip(sysid)
                elif (sysid not in self.camera_port):
                    self.request_camera_port(sysid)
                elif self.reinit[sysid]:
                    self.reinit[sysid] = False
                    self.request_camera_ip(sysid)
                    self.request_camera_port(sysid)

                self.startCamClient(sysid)

            elif t == "COMMAND_ACK":
                #Only ACKs for FleetView's own commands (ArduFleet's ACKs are addressed to 254)
                if getattr(msg, 'target_system', 0) in (0, self.system_id):
                    cmd_name = ACK_CMD_NAMES.get(msg.command, f'CMD {msg.command}')
                    res_name, ok = ACK_RESULT_NAMES.get(msg.result, (f'RES {msg.result}', False))
                    self.last_ack[sysid] = (f'{cmd_name} {res_name}', ok, time.time())
                    print(f"[MAVLINK] SYSID {sysid} ACK: {cmd_name} -> {res_name}")

            elif t == 'PARAM_VALUE':
                param_id = msg.param_id.strip('\x00')
                if param_id == 'Q_ENABLE' and msg.param_value >= 1 and c.kind == 'plane':
                    self.roster.identify(sysid, 'vtol', 'Q_ENABLE is set')
                if param_id == 'DJIL_CAM_PORT':
                    port = int(msg.param_value)

                    # Store only
                    self.video_ports[sysid] = port
                    self.camera_port[sysid] = port

                    print(f"[MAVLINK] SYSID {sysid} cam port = {port}")

                if param_id.startswith("DJIL_CAM_IP_"):
                    part = int(param_id[-1])  # 1..4
                    value = int(msg.param_value) & 0xFF  # each octet is 0..255

                    if sysid not in self.video_ip_parts:
                        self.video_ip_parts[sysid] = [0, 0, 0, 0]

                    # Store the octet
                    self.video_ip_parts[sysid][part - 1] = value
                    print(f"[MAVLINK] SYSID={sysid} | Received CAM_IP part {part} = {value}")

                    # Request next part if not done
                    if part < 4:
                        self.request_camera_ip(sysid, part + 1)
                    else:
                        # All parts received, construct string
                        octets = self.video_ip_parts[sysid]
                        ip_str = ".".join(str(o) for o in octets)
                        self.video_ips[sysid] = ip_str
                        print(f"[MAVLINK] SYSID={sysid} | Camera IP fully received: {ip_str}")

    def startCamClient(self, sysid):
        # Must have IP
        ip = self.video_ips.get(sysid)
        if not ip:
            # None, empty string, or missing
            return

        # Must have port
        port = self.camera_port.get(sysid)
        if not port or port <= 0:
            return
        # Ensure dict exists

        if not hasattr(self, 'video_streams'):
            self.video_streams = {}

        # Already running?
        if self.video_streams.get(sysid) is not None:
            #print(f"[CAMERA] MJPEGCamera already running for SYSID {sysid}")
            pass
            return

        # Need both IP and port
        if sysid not in self.video_ips or sysid not in self.camera_port:
            print(f"[CAMERA] Cannot start SYSID {sysid}: missing IP or port")
            return

        ip = self.video_ips[sysid]
        port = self.camera_port[sysid]

        mjpeg_url = f"http://{ip}:{port}"

        # Start camera (outside locks)
        cam = MJPEGCamera(mjpeg_url)
        self.video_streams[sysid] = cam

        print(f"[CAMERA] Started MJPEGCamera for SYSID {sysid} at {mjpeg_url}")

    def remove_agent(self, sysid):
        """Forget FleetView's own notes on a vehicle (call with self.lock held), when the roster drops it or
        it comes back as something new: its camera IP/port are asked for again. Soft RTL and target points
        are kept so they still apply on return."""
        self.stop_video_stream(sysid)
        for d in (self.camera_port, self.reinit, self.video_ips, self.video_ip_parts, self.video_ports,
                  self.is_capturing, self.last_ack):
            d.pop(sysid, None)

    def stop_video_stream(self, sysid):
        """Stop camera stream for sysid, but keep state."""
        if hasattr(self, 'video_streams') and sysid in self.video_streams:
            cam = self.video_streams.pop(sysid)
            try:
                cam.stop()
            except Exception as e:
                print(f"[CAMERA] Error stopping MJPEGCamera for SYSID {sysid}: {e}")

    # -----------------------------
    # Individual drone commands
    # -----------------------------
    def send_arm(self, sysid):
        print(f"[MAVLINK] Arming SYSID {sysid}")
        self.mav.command_long_send(
            sysid, 0,
            mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
            0,      # confirmation
            1, 0, 0, 0, 0, 0, 0
        )

    def send_takeoff(self, sysid, altitude=TAKEOFF_ALT_DEFAULT):
        print(f"[MAVLINK] Takeoff SYSID {sysid} to {altitude}m")
        self.mav.command_long_send(
            sysid, 0,
            mavutil.mavlink.MAV_CMD_NAV_TAKEOFF,
            0,
            0, 0, 0, 0, 0, 0,
            altitude
        )

    def send_goto(self, sysid, lat, lon, alt, yaw=0.0, component=0):
        # Clamp lat/lon
        lat = max(min(lat, 90), -90)
        lon = max(min(lon, 180), -180)

        lat_int = int(lat * 1e7)
        lon_int = int(lon * 1e7)
        yaw_rad = math.radians(yaw)

        # type_mask: ignore velocity/acceleration
        type_mask = (
            mavutil.mavlink.POSITION_TARGET_TYPEMASK_VX_IGNORE |
            mavutil.mavlink.POSITION_TARGET_TYPEMASK_VY_IGNORE |
            mavutil.mavlink.POSITION_TARGET_TYPEMASK_VZ_IGNORE |
            mavutil.mavlink.POSITION_TARGET_TYPEMASK_AX_IGNORE |
            mavutil.mavlink.POSITION_TARGET_TYPEMASK_AY_IGNORE |
            mavutil.mavlink.POSITION_TARGET_TYPEMASK_AZ_IGNORE |
            mavutil.mavlink.POSITION_TARGET_TYPEMASK_YAW_RATE_IGNORE
        )

        # time_boot_ms set to 0 (safe)
        self.mav.set_position_target_global_int_send(
            0,                   # time_boot_ms
            sysid,
            component,
            mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT,
            type_mask,
            lat_int, lon_int, alt,
            0, 0, 0,
            0, 0, 0,
            yaw_rad,
            0
        )

        print(f"[MAVLINK] GOTO SYSID {sysid}: lat={lat:.6f}, lon={lon:.6f}, alt={alt}, yaw={yaw:.1f}°")

    def send_hold(self, sysid):
        print(f"[MAVLINK] Hold/Loiter SYSID {sysid}")
        # Switch to LOITER mode
        self.mav.set_mode_send(
            sysid,
            mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
            5  # PX4: 5=LOITER, ArduPilot may differ
        )
    
    def send_guided(self, sysid):
        print(f"[MAVLINK] Guided SYSID {sysid}")
        # Switch to GUIDED mode (ArduPilot)
        self.mav.set_mode_send(
            sysid,
            mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
            4  # ArduPilot: 4 = GUIDED
        )

    def send_land(self, sysid):
        print(f"[MAVLINK] Land SYSID {sysid}")
        self.mav.command_long_send(
            sysid, 0,
            mavutil.mavlink.MAV_CMD_NAV_LAND,
            0,
            0, 0, 0, 0, 0, 0, 0
        )

    def send_rtl(self, sysid):
        print(f"[MAVLINK] Return to Launch SYSID {sysid}")
        self.mav.command_long_send(
            sysid, 0,
            mavutil.mavlink.MAV_CMD_NAV_RETURN_TO_LAUNCH,
            0,
            0, 0, 0, 0, 0, 0, 0
        )

    def calculate_bearing(self, lat1, lon1, lat2, lon2):
        """
        Calculate the bearing in degrees from point (lat1, lon1) to (lat2, lon2)
        """
        lat1_rad = math.radians(lat1)
        lat2_rad = math.radians(lat2)
        delta_lon = math.radians(lon2 - lon1)

        x = math.sin(delta_lon) * math.cos(lat2_rad)
        y = math.cos(lat1_rad) * math.sin(lat2_rad) - \
            math.sin(lat1_rad) * math.cos(lat2_rad) * math.cos(delta_lon)

        bearing_rad = math.atan2(x, y)
        bearing_deg = math.degrees(bearing_rad)
        # normalize to 0-360
        return (bearing_deg + 360) % 360

    def send_softrtl(self, sysid):
        with self.lock:
            t = self.rtltargets.get(sysid)
            c = self.roster.get(sysid)
            current = (c.lat, c.lon) if c is not None and c.lat is not None else None
            if t is None:
                print(f"[WARN] Soft RTL for SYSID {sysid}: no soft RTL point set yet")
                return
            #override the target to the be softrtl one
            self.targets[sysid] = t

        yaw_to_target = 0.0
        if current and current[0] != 0 and current[1] != 0:
            yaw_to_target = self.calculate_bearing(current[0], current[1], t['lat'], t['lon'])

        #ArduPilot ignores position targets unless already in GUIDED, so switch mode first
        self.send_guided(sysid)
        time.sleep(0.2)     #let the mode change land before the position target
        self.send_goto(
            sysid,
            lat=t['lat'],
            lon=t['lon'],
            alt=t['alt'],
            yaw=yaw_to_target
        )


    def send_capture(self, sysid):
        print(f"[MAVLINK] Capture image SYSID {sysid}")
        self.mav.command_long_send(
            sysid, 0,
            mavutil.mavlink.MAV_CMD_IMAGE_START_CAPTURE,  # <--- changed command
            0,
            0, 0, 0, 0, 0, 0, 0
        )
        self.is_capturing[sysid]=True

    def send_gpitch(self, sysid, gpitch, yaw=0.0, roll=0.0, component=0):
        """
        Send gimbal pitch command using MAV_CMD_DO_MOUNT_CONTROL
        Pitch is in degrees (positive = down)
        """

        print(f"[MAVLINK] Set gimbal pitch SYSID {sysid}: pitch={gpitch:.1f}°")

        self.mav.command_long_send(
            sysid,                         # target_system
            component,                     # target_component (0 = autopilot)
            mavutil.mavlink.MAV_CMD_DO_MOUNT_CONTROL,  # 205
            0,                             # confirmation
            gpitch,                        # param1: pitch (deg, +down)
            roll,                          # param2: roll (deg)
            yaw,                           # param3: yaw (deg)
            0,                             # param4: altitude (unused)
            0,                             # param5: latitude (unused)
            0,                             # param6: longitude (unused)
            mavutil.mavlink.MAV_MOUNT_MODE_MAVLINK_TARGETING  # param7
        )

    def send_trigger_interval(self, sysid, interval_ms=4000):
        print(f"[MAVLINK] Set camera trigger interval SYSID {sysid} interval={interval_ms}ms")

        self.mav.command_long_send(
            sysid,                         # target_system
            0,                             # target_component (autopilot)
            mavutil.mavlink.MAV_CMD_DO_SET_CAM_TRIGG_INTERVAL,  # 214
            0,                             # confirmation
            interval_ms,                   # param1: trigger cycle time (ms)
            0,                             # param2: shutter integration time (ms) (ignored)
            0,                             # param3: target camera ID (0 = all)
            0,                             # param4: unused
            0,                             # param5: unused
            0,                             # param6: unused
            0                              # param7: unused
        )
        self.is_capturing[sysid]=False

    def set_camera_photo(self, sysid):
        print(f"[MAVLINK] Set camera SYSID {sysid} to PHOTO mode")
        self.mav.command_long_send(
            sysid,                       # target_system
            0,                           # target_component (autopilot)
            mavutil.mavlink.MAV_CMD_SET_CAMERA_MODE,  # 179
            0,                           # confirmation
            0,                           # param1: 0=PHOTO
            0, 0, 0, 0, 0, 0             # unused params
        )

    def set_camera_video(self, sysid):
        print(f"[MAVLINK] Set camera SYSID {sysid} to VIDEO mode")
        self.mav.command_long_send(
            sysid,
            0,
            mavutil.mavlink.MAV_CMD_SET_CAMERA_MODE,
            0,
            1,                           # param1: 1=VIDEO
            0, 0, 0, 0, 0, 0
        )

    def set_camera_interval(self, sysid, interval_ms=2000):
        self.send_trigger_interval(sysid,interval_ms)

        print(f"[MAVLINK] Set camera SYSID {sysid} to INTERVAL mode with interval={interval_ms}ms")
        # Switch to IMAGE/INTERVAL mode first
        self.mav.command_long_send( 
            sysid,
            0,
            mavutil.mavlink.MAV_CMD_SET_CAMERA_MODE,
            0,
            2,   # param1: 2 = IMAGE_SURVEY / interval mode
            0, 0, 0, 0, 0, 0
        )
    
    def send_stop_capture(self, sysid, camera_id=0):
        print(f"[MAVLINK] Stop image capture SYSID {sysid} camera_id={camera_id}")

        self.mav.command_long_send(
            sysid,                         # target_system
            0,                             # target_component (autopilot)
            mavutil.mavlink.MAV_CMD_IMAGE_STOP_CAPTURE,  # 2001
            0,                             # confirmation
            camera_id,                     # param1: target camera ID (0 = all)
            0,                             # param2: unused
            0,                             # param3: unused
            0,                             # param4: unused
            0,                             # param5: unused
            0,                             # param6: unused
            0                              # param7: unused
        )
        self.is_capturing[sysid]=False

    def request_camera_port(self, sysid):
        self.mav.param_request_read_send(
            sysid,
            mavutil.mavlink.MAV_COMP_ID_AUTOPILOT1,
            b'DJIL_CAM_PORT',
            -1
        )

    def request_camera_ip(self, sysid, part: int=1):
        #Request a specific part (1–4) of the camera server IP from the drone.
        param_name = f'DJIL_CAM_IP_{part}'.encode('ascii')
        self.mav.param_request_read_send(
            sysid,
            mavutil.mavlink.MAV_COMP_ID_AUTOPILOT1,
            param_name,
            -1
        )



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

# Camera controls (Cap Start/Stop, Image, Video, Interval) temporarily disabled.
# Set True to re-enable both the per-drone and the ALL buttons.
CAMERA_BUTTONS_ENABLED = False
CAMERA_ACTIONS = ('capture', 'capturestop', 'image', 'video', 'interval')
DISABLED_BTN_STYLE = {'opacity': 0.4, 'cursor': 'not-allowed', 'pointerEvents': 'none'}

def cam_btn_style(style):
    """Grey out a camera button when camera controls are disabled"""
    return style if CAMERA_BUTTONS_ENABLED else {**style, **DISABLED_BTN_STYLE}



# -----------------------------
# Initialize MAVLink receiver
# -----------------------------
# Where the MAVLink stream is: the router, like ArduFleet. FleetView is system ID 253 (ArduFleet is 254).
CONN = os.environ.get('FLEETVIEW_CONN', 'tcp:127.0.0.1:16000')
# Map tiles: online (OpenStreetMap) unless FLEETVIEW_TILES names a folder of {z}/{x}/{y}.jpg tiles.
TILES = os.environ.get('FLEETVIEW_TILES', '')
# Seconds of silence before a vehicle is dropped from the board. Empty: keep it, tagged dormant.
FORGET = os.environ.get('FLEETVIEW_FORGET', '').strip()
# Seconds between status tables on the console. 0: none.
STATUS = os.environ.get('FLEETVIEW_STATUS', '10').strip() or '0'
# The roster's events file: who joined, went quiet or was forgotten. Empty: a new one in logs/ each run.
# 'off': none. Anything else: the file to add to.
EVENTS = os.environ.get('FLEETVIEW_EVENTS', '').strip()
if EVENTS.lower() == 'off':
    EVENTS = None
elif not EVENTS:
    EVENTS = os.path.join('logs', time.strftime('%Y-%m-%d_%H%M%S') + '_roster_events.txt')
receiver = MAVLinkReceiver(connection_string=CONN, system_id=253, forget_s=float(FORGET) if FORGET else None,
                           status_s=float(STATUS), events_to=EVENTS)
if receiver.roster.events_path:
    print(f'Roster events: {receiver.roster.events_path}', flush=True)

# Load default values from JSON
with open("assets/defaults.json", "r") as f:
    defaults_data = json.load(f)

default_values = [
    defaults_data.get("lat", 0),
    defaults_data.get("lon", 0),
    defaults_data.get("alt", 0),
    defaults_data.get("radius", 0),
    defaults_data.get("offset", 0),
    defaults_data.get("tgtalt", 0),
    defaults_data.get("rtlalt", 0)
]

# Vertical stack mission defaults (optional keys in defaults.json)
stack_defaults = {
    'alts':    defaults_data.get("stackalts", "2,4,8,15,73"),
    'spacing': defaults_data.get("stackspacing", 10),
    'heading': defaults_data.get("stackheading", 0),
}
STACK_ALT_MIN = 1       # m above home, sanity limits for the stack altitude list
STACK_ALT_MAX = 120

# -----------------------------
# Dash App
# -----------------------------
import markers                  # noqa: E402
markers.ensure(os.path.join(os.path.dirname(os.path.abspath(__file__)), 'assets'))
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
            button:hover {
                background-color: #e0e0e0;
                transform: scale(1.03);
                transition: all 0.2s ease;
            }

            /* Agent mini & hover effects */
            .agent-mini:hover {
                box-shadow: 0 3px 8px rgba(0,0,0,0.15);
                background-color: rgba(230,230,255,0.3);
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

server = app.server  # Dash's underlying Flask app
@server.route("/tiles/<path:path>")
def serve_tiles(path):
    return send_from_directory(TILES, path)


#To use SAS, tiles must be downloaded before an export to get all levels wanted when using the OSM export?
#use SAS -> area select -> export -> KML for Google Earth -> Tile format=OSmAnd+Tiles

app.layout = html.Div([
    # -----------------------------
    # Title
    # -----------------------------
    html.H1(
        "FleetView",
        style={
            'fontFamily': "'Segoe UI', Tahoma, Geneva, Verdana, sans-serif",
            'fontWeight': '600',
            'marginBottom': '20px'
        }
    ),

    # -----------------------------
    # Full-width button-output display
    # -----------------------------
    html.Div(
        id="button-output",
        style={
            'width': '100%',
            'padding': '12px',
            'fontWeight': 'normal',
            'backgroundColor': '#f9f9f9',
            'border': '1px solid #ddd',
            'marginBottom': '20px',
            'textAlign': 'left',
            'fontSize': '14px',
            'borderRadius': '8px',
            'fontFamily': "'Segoe UI', Tahoma, Geneva, Verdana, sans-serif"
        }
    ),

    # -----------------------------
    # Global buttons
    # -----------------------------
    html.Div(
        [
            html.Button("ARM ALL", id="arm-all", n_clicks=0,
                        style={**BTN_STYLE, 'marginRight': '6px'}),
            html.Button("GUIDED ALL", id="guided-all", n_clicks=0,
                        style={**BTN_STYLE, 'marginRight': '6px'}),
            html.Button("TAKEOFF ALL", id="takeoff-all", n_clicks=0,
                        style={**BTN_STYLE, 'marginRight': '6px'}),
            html.Div([
                html.Div("Takeoff alt (m)", style={'fontSize': '11px', 'lineHeight': '12px'}),
                dcc.Input(id='takeoff-alt', type='number', value=TAKEOFF_ALT_DEFAULT,
                          min=TAKEOFF_ALT_MIN, max=TAKEOFF_ALT_MAX, step=1,
                          style={'width': '70px', 'height': '24px', 'fontSize': '14px', 'boxSizing': 'border-box'}),
            ], style={'display': 'flex', 'flexDirection': 'column', 'justifyContent': 'center',
                      'marginRight': '6px'}),
            html.Button("HOLD ALL", id="hold-all", n_clicks=0,
                        style={**BTN_STYLE, 'marginRight': '6px'}),
            html.Button("LAND ALL", id="land-all", n_clicks=0,
                        style={**BTN_STYLE, 'marginRight': '6px'}),
            html.Button("RTL ALL", id="rtl-all", n_clicks=0,
                        style={**BTN_STYLE, 'marginRight': '6px'}),
            html.Button("CAP ALL", id="cap-all", n_clicks=0, disabled=not CAMERA_BUTTONS_ENABLED,
                        style=cam_btn_style({**BTN_STYLE, 'marginRight': '6px'})),
            html.Button("CAP STOP", id="cap-all-stop", n_clicks=0, disabled=not CAMERA_BUTTONS_ENABLED,
                        style=cam_btn_style(BTN_STYLE)),

            # Confirm dialogs for ALL buttons
            dcc.ConfirmDialog(id='confirm-arm-all',
                              message='Are you sure you want to ARM ALL drones?'),
            dcc.ConfirmDialog(id='confirm-takeoff-all',
                              message='Are you sure you want to TAKEOFF ALL drones?'),
            dcc.ConfirmDialog(id='confirm-land-all',
                              message='Are you sure you want to LAND ALL drones?'),
            dcc.ConfirmDialog(id='confirm-rtl-all',
                              message='Are you sure you want to RTL ALL drones?'),
        ],
        style={'marginBottom': '20px', 'display': 'flex', 'alignItems': 'stretch'}
    ),

    # -----------------------------
    # Main content: map + agents panel
    # -----------------------------
    html.Div([
        # MAP container (full screen) with full-width floating controls
        html.Div(
            children=[
                # The map itself
                dl.Map(
                    id='agent-map',
                    center=[defaults_data.get('lat', 0), defaults_data.get('lon', 0)],
                    zoom=17,
                    minZoom=1,
                    maxZoom=22,
                    doubleClickZoom=False,
                    children=[
                        dl.TileLayer(
                            url="/tiles/{z}/{x}/{y}.jpg" if TILES else "https://tile.openstreetmap.org/{z}/{x}/{y}.png",
                            attribution='' if TILES else '&copy; OpenStreetMap contributors',
                            tms=False,
                            noWrap=True,
                            minZoom=1,
                            maxZoom=22,
                        ),
                        dl.LayerGroup(id='layer-rtl-targets'),   # draw first → below
                        dl.LayerGroup(id='layer-targets'),   # draw first → below
                        dl.LayerGroup(id='map-markers'),     # agents → draw on top
                        dl.LayerGroup(id='layer-custom'),    # double-click markers → topmost
                    ],
                    style={'width': '100%', 'height': '100%'}
                ),

                # Floating panel (top-right)
                html.Div(
                    children=[
                        # Map buttons (full-width)
                        html.Button("Set Targets", id="set-targets", n_clicks=0,
                                    style={**BTN_STYLE, 'width': '100%', 'marginBottom': '4px'}),
                        html.Button("Set Stack", id="set-stack", n_clicks=0,
                                    style={**BTN_STYLE, 'width': '100%', 'marginBottom': '4px'}),
                        html.Button("Set Soft Home", id="set-soft-rtl", n_clicks=0,
                                    style={**BTN_STYLE, 'width': '100%', 'marginBottom': '4px'}),
                        html.Button("Center Map", id="map-center", n_clicks=0,
                                    style={**BTN_STYLE, 'width': '100%', 'marginBottom': '8px'}),

                        # Numeric inputs with labels (full-width)
                        *[  # numeric inputs
                            html.Div([
                                html.Div(label, style={'fontSize': '12px', 'marginBottom': '2px', 'textAlign': 'left'}),
                                dcc.Input(
                                    id=f'num{i+1}',
                                    type='number',
                                    placeholder='0',
                                    value=default_values[i],  # <-- loaded from file
                                    style={'width': '100%', 'height': '36px', 'fontSize': '14px', 'boxSizing': 'border-box'}
                                )
                            ], style={'display': 'flex', 'flexDirection': 'column',
                                    'alignItems': 'stretch', 'marginBottom': '6px'})
                            for i, label in enumerate(["Lat", "Lon", "Alt", "Radius","Offset","Target Alt","Soft RTL Alt"])
                        ],

                        # Vertical stack mission inputs (base point = Lat/Lon above)
                        *[
                            html.Div([
                                html.Div(label, style={'fontSize': '12px', 'marginBottom': '2px', 'textAlign': 'left'}),
                                dcc.Input(
                                    id=input_id,
                                    type=input_type,
                                    value=value,
                                    style={'width': '100%', 'height': '36px', 'fontSize': '14px', 'boxSizing': 'border-box'}
                                )
                            ], style={'display': 'flex', 'flexDirection': 'column',
                                    'alignItems': 'stretch', 'marginBottom': '6px'})
                            for label, input_id, input_type, value in [
                                ("Stack Alts (m)",    'stack-alts',    'text',   stack_defaults['alts']),
                                ("Stack Spacing (m)", 'stack-spacing', 'number', stack_defaults['spacing']),
                                ("Stack Heading (deg)", 'stack-heading', 'number', stack_defaults['heading']),
                            ]
                        ]
                    ],
                    style={
                        'position': 'absolute',   # float above map
                        'top': '10px',
                        'right': '10px',
                        'width': '140px',          # fixed panel width
                        'backgroundColor': 'rgba(255, 255, 255, 0.95)',
                        'padding': '8px',
                        'borderRadius': '8px',
                        'boxShadow': '0 2px 6px rgba(0,0,0,0.2)',
                        'zIndex': 1000,
                        'display': 'flex',
                        'flexDirection': 'column',
                        'alignItems': 'stretch',
                        'maxHeight': 'calc(100% - 20px)',   # scroll rather than run off the map
                        'overflowY': 'auto'
                    }
                )
            ],
            id='map-container',
            style={'position': 'relative', 'width': '100%', 'height': '100%'}
        ),

        # AGENTS BAR overlay
        html.Div(
            [
                html.Button("⯈", id="toggle-agents", className="toggle-btn"),
                html.Div(
                    id='agent-container',
                    children=[
                        # Agent bars are injected here dynamically
                        # You can add mini and full view CSS if desired
                    ]
                )
            ],
            id='agents-bar',
            className='collapsed'  # start collapsed
        )
    ], style={
        'position': 'relative',
        'height': '100vh',   # full viewport height
        'width': '100%',
        'display': 'flex',
        'flexDirection': 'row'  # allows agents bar to sit next to map if expanded
    }),

    # -----------------------------
    # Hidden/debug
    # -----------------------------
    dcc.Interval(id='interval-agents', interval=500, n_intervals=0),  # slower, agent bars
    dcc.Interval(id='interval-map', interval=250, n_intervals=0),     # faster, only markers (2 Hz)
    dcc.Store(id='viewport-width', storage_type='session'),
    dcc.Store(id="resize-trigger"),
    
    html.Div(id='debug-output', style={'display':'none'}),
    html.Div(id='map-click-left-output', style={'display': 'none'}),
    html.Div(id='map-click-right-output', style={'display': 'none'}),
    html.Div(id='map-click-dleft-output', style={'display': 'none'}),
])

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
# Buttons constants / style
# ---------------------------
BUTTON_MIN_WIDTH = 50   # minimal width per button
NUM_COLS = 6
COLUMN_MIN_WIDTH = BUTTON_MIN_WIDTH * NUM_COLS  # ensures top row fits

button_style = {
    'width': '100%',
    'height': '100%',
    'fontSize': 'clamp(10px,1vw,14px)',
    'borderRadius': '4px'
}
    
def _shown(value, fmt, missing='-'):
    return missing if value is None else format(value, fmt)


def create_agent_bar(sysid, last_hb, gps, batt, msgs, armed, airborne, camera_port, mode, rtlactive, ack=None,
                     kind=None, state=None):
    """One vehicle's row. Values not heard yet are None (gps is lat, lon, alt)."""
    bar_height = '8vh'  # relative height instead of fixed 120px
    divider_height = '6vh'
    hb_text = 'never' if last_hb == float('inf') else f'{last_hb:.2f}s'
    title = f"SYSID: {sysid} {kind or '?'}" + (' (dormant)' if state == 'dormant' else '')

    return html.Div(
        id=f"agent-bar-{sysid}",
        children=[
            # SYSID + info
            html.Div([
                html.Div(title,
                         style={'fontWeight': 'bold','fontSize': 'clamp(12px, 1.5vw, 18px)','lineHeight':'1.1','fontFamily':'monospace'}),
                html.Div(f"HB: {hb_text}", style={'fontSize': 'clamp(10px, 1vw, 14px)'}),
                html.Div(f"Msgs/s: {msgs:.1f}", style={'fontSize': 'clamp(10px, 1vw, 14px)'}),
                html.Div(f"Mode: {mode or '?'}", style={'fontSize': 'clamp(10px, 1vw, 14px)'})
            ], style={
                'display': 'flex','flexDirection':'column','justifyContent':'center',
                #'width':'12vw',
                'minWidth':'100px','maxWidth':'180px','flex':'0 0 auto'
            }),

            vertical_divider(divider_height),

            # Status indicators column
            html.Div([
                status_indicator(armed, "Armed"),
                status_indicator(airborne, "Airborne"),
                status_indicator(rtlactive, "RTL ON"),
                ack_indicator(ack)           # result of the last command sent from FleetView
            ], style={
                'display':'flex',
                'flexDirection':'column',
                'justifyContent':'center',
                'alignItems':'flex-start',
                #'marginLeft':'1vw',

                # responsive width like first column
                #'width':'8vw',        # scales with viewport
                'minWidth':'60px',    # never too small
                'maxWidth':'120px',   # cap on large screens
                'flex':'0 0 auto'
            }),

            vertical_divider(divider_height),

            # GPS / Alt / Volt column
            html.Div([
                html.Div(f"Lat: {_shown(gps[0], '.6f')}", style={'fontSize':'clamp(10px,1vw,14px)'}),
                html.Div(f"Lon: {_shown(gps[1], '.6f')}", style={'fontSize':'clamp(10px,1vw,14px)'}),
                html.Div(f"Alt: {_shown(gps[2], '.1f')}", style={'fontSize':'clamp(10px,1vw,14px)'}),
                html.Div(f"Batt: {'?' if batt is None else f'{batt:.0f}%'}", style={'fontSize':'clamp(10px,1vw,14px)'})
            ], style={
                'display':'flex',
                'flexDirection':'column',
                'justifyContent':'center',
                #'marginLeft':'1vw',

                # responsive width like cols 1 & 2
                #'width':'12vw',        # scales with viewport
                'minWidth':'100px',    # never too small
                'maxWidth':'180px',    # cap on large screens
                'flex':'0 0 auto'
            }),

            vertical_divider(divider_height),

            # Buttons grid with unique IDs for dynamic callbacks
            html.Div(
                html.Div(
                    [
                        html.Button("Arm", id={'type':'agent-btn','index':f'{sysid}-arm'}, n_clicks=0, style=button_style),
                        html.Button("Takeoff", id={'type':'agent-btn','index':f'{sysid}-takeoff'}, n_clicks=0, style=button_style),
                        html.Button("Guided", id={'type':'agent-btn','index':f'{sysid}-guided'}, n_clicks=0, style=button_style),
                        html.Button("Hold", id={'type':'agent-btn','index':f'{sysid}-hold'}, n_clicks=0, style=button_style),
                        html.Button("Land", id={'type':'agent-btn','index':f'{sysid}-land'}, n_clicks=0, style=button_style),
                        html.Button("RTL", id={'type':'agent-btn','index':f'{sysid}-rtl'}, n_clicks=0, style=button_style),
                        html.Button("Cap Start", id={'type':'agent-btn','index':f'{sysid}-capture'}, n_clicks=0, disabled=not CAMERA_BUTTONS_ENABLED, style=cam_btn_style(button_style)),
                        html.Button("Cap Stop", id={'type':'agent-btn','index':f'{sysid}-capturestop'}, n_clicks=0, disabled=not CAMERA_BUTTONS_ENABLED, style=cam_btn_style(button_style)),
                        html.Button("Image", id={'type':'agent-btn','index':f'{sysid}-image'}, n_clicks=0, disabled=not CAMERA_BUTTONS_ENABLED, style=cam_btn_style(button_style)),
                        html.Button("Video", id={'type':'agent-btn','index':f'{sysid}-video'}, n_clicks=0, disabled=not CAMERA_BUTTONS_ENABLED, style=cam_btn_style(button_style)),
                        html.Button("Interval", id={'type':'agent-btn','index':f'{sysid}-interval'}, n_clicks=0, disabled=not CAMERA_BUTTONS_ENABLED, style=cam_btn_style(button_style)),
                        html.Button(
                            "Soft RTL",
                            id={'type':'agent-btn','index':f'{sysid}-softrtl'},
                            n_clicks=0,
                            style={**button_style, "backgroundColor": "#ffcc00"}  # optional highlight color
                        ),
                    ],
                    style={
                        'display': 'grid',
                        'gridTemplateColumns': f'repeat({NUM_COLS}, 1fr)',
                        'gridTemplateRows': 'repeat(2, 1fr)',
                        'gap': '4px',
                        'flex': '1',  # fill parent height
                    }
                ),
                style={
                    'display': 'flex',
                    'flexDirection': 'column',
                    'flex': '0 0 auto',      # width controlled separately
                    'minWidth': f'{COLUMN_MIN_WIDTH}px',
                    'maxWidth': '600px',
                    'height': '100%'          # fill agent bar height
                }
            ),

            vertical_divider(divider_height),
            camera_port_display(camera_port, sysid=sysid)
        ],
        style={
            'display': 'flex',
            'alignItems': 'stretch',     # children fill vertically
            'height': 'calc(4 * clamp(12px,1vw,14px) + 2 * 0.5vh + 2 * 4px + 2 * 4px)', 
            # 4 status lines + padding + button gaps
            'border': '1px solid #ddd',
            'borderRadius': '12px',
            'padding': '0.5vh',
            'margin': '0.5vh 0',
            'backgroundColor': hb_color(last_hb),
            'boxShadow': '0 2px 5px rgba(0,0,0,0.1)',
            'transition': 'all 0.2s ease'
        }
    )

def vertical_divider(height='6vh'):
    return html.Div(
        style={
            'width': '1px',
            'height': height,  # relative to viewport height
            'backgroundColor': '#999',
            'margin': '0 5px',  # relative horizontal spacing
            'flexShrink': 0
        }
    )

def camera_port_display(cam_base64=None, sysid=None):
    """
    Full-height camera column that aligns with other agent columns, no border, left-justified.
    """
    return html.Div(
        html.Img(
            id={'type': 'camera-img', 'index': sysid},
            src=f"data:image/jpeg;base64,{cam_base64}" if cam_base64 else "",
            style={
                'objectFit': 'contain',   # show full image
                'width': '100%',
                'height': '100%',
                'display': 'block'        # removes extra inline spacing
            }
        ),
        style={
            'display': 'flex',
            'flexDirection': 'column',
            'justifyContent': 'center',
            'alignItems': 'flex-start',  # left-align to match other columns
            #'width': '12vw',             # match first column scaling
            'minWidth': '100px',
            'maxWidth': '180px',
            'flex': '0 0 auto',          # don't stretch horizontally
            'padding': '0.25vh'          # tiny vertical padding
        }
    )


def status_square(is_on, label):
    return html.Div(
        title=label,
        style={
            # slightly smaller responsive circle
            'width': 'clamp(8px, 1vw, 14px)',
            'height': 'clamp(8px, 1vw, 14px)',
            'marginBottom': '0',  # remove margin from the circle itself
            'backgroundColor': '#BDBDBD' if is_on is None else ('#4CAF50' if is_on else '#F44336'),
            'border': '1px solid #333',
            'borderRadius': '50%',
            'boxShadow': '0 1px 2px rgba(0,0,0,0.2)',
        }
    )

def ack_indicator(ack):
    """Last command result: green OK / red rejected, grey when nothing recent"""
    if ack is None or (time.time() - ack[2]) > ACK_SHOW_SECONDS:
        return status_indicator(None, "Last cmd")
    return status_indicator(ack[1], ack[0])

def status_indicator(is_on, label):
    return html.Div(
        [
            status_square(is_on, label),
            html.Span(
                label,
                style={
                    'fontSize': 'clamp(10px, 1vw, 12px)',  # scales like first column
                    'marginLeft': '5px',                 # horizontal spacing
                    'whiteSpace': 'nowrap'
                }
            )
        ],
        style={
            'display': 'flex',
            'alignItems': 'center',
            'marginBottom': '0.3vh'   # smaller vertical spacing between indicators
        }
    )

@app.callback(
    Output('debug-output', 'children'),
    Input({'type':'agent-btn', 'index': ALL}, 'n_clicks'),
    State('takeoff-alt', 'value'),
    prevent_initial_call=True
)
def debug_buttons(n_clicks, takeoff_alt):
    # The agent bars are rebuilt every 500 ms, which also fires this callback with fresh
    # buttons (n_clicks = 0). Only act on the button that was actually clicked.
    btn_id = ctx.triggered_id
    if not btn_id or not ctx.triggered or not ctx.triggered[0]['value']:
        return dash.no_update
    sysid, action = btn_id['index'].split('-')

    #print(f"[DEBUG] Button pressed - SYSID: {sysid}, Action: {action}")

    # Send MAVLink command for this drone
    if sysid.isdigit():  # make sure sysid is a number
        sysid_int = int(sysid)
        send_command(sysid_int, action, takeoff_alt)

    return f"Last button pressed: SYSID {sysid}, Action {action}"

# -----------------------------
# Callbacks
# -----------------------------
@app.callback(
    Output('agent-map', 'center'),
    Output('agent-map', 'zoom'),
    Input('map-center', 'n_clicks'),
    prevent_initial_call=True
)
def center_map_on_agents(n_clicks):
    if n_clicks is None:
        return dash.no_update, dash.no_update

    # collect positions
    placed = [receiver.roster.get(sysid) for sysid in receiver.on_display()]
    lats = [c.lat for c in placed if c is not None and c.lat is not None]
    lons = [c.lon for c in placed if c is not None and c.lat is not None]

    if not lats or not lons:
        return dash.no_update, dash.no_update

    # compute mean
    mean_lat = sum(lats)/len(lats)
    mean_lon = sum(lons)/len(lons)

    # simple zoom estimation based on span
    lat_span = max(lats) - min(lats)
    lon_span = max(lons) - min(lons)
    max_span = max(lat_span, lon_span)

    if max_span < 0.0005:
        zoom = 20
    elif max_span < 0.001:
        zoom = 19
    elif max_span < 0.005:
        zoom = 18
    elif max_span < 0.01:
        zoom = 17
    elif max_span < 0.02:
        zoom = 16
    elif max_span < 0.05:
        zoom = 15
    elif max_span < 0.1:
        zoom = 14
    else:
        zoom = 12

    return [mean_lat, mean_lon], zoom

@app.callback(
    Output('agent-container', 'children'),
    Input('interval-agents', 'n_intervals')
)
def update_dashboard(n):
    bars = []
    for sysid in receiver.on_display():         # ascending SYSID order
        c = receiver.roster.get(sysid)
        if c is None:
            continue
        with receiver.lock:
            cam = receiver.video_streams.get(sysid)
            ack = receiver.last_ack.get(sysid)
        bars.append(create_agent_bar(
            sysid=sysid,
            last_hb=c.age('heartbeat'),
            gps=(c.lat, c.lon, c.alt if c.alt is not None else c.alt_msl),
            batt=c.battery,
            msgs=c.rate,
            armed=bool(c.armed),
            airborne=c.airborne,
            camera_port=cam.get_frame_base64() if cam is not None else None,
            mode=c.mode,
            rtlactive=c.mode in RETURNING,
            ack=ack,
            kind=c.kind,
            state=receiver.roster.state_of(sysid),
        ))
    return bars

# -----------------------------
# Callbacks to maximise/minimise map
# ----------------------------- 
# Clientside callback to store window width
@app.callback(
    Output("agents-bar", "className"),
    Output("toggle-agents", "children"),
    Input("toggle-agents", "n_clicks")
)
def toggle_agents_bar(n):
    if n and n % 2 == 1:
        return "expanded", "⯇"
    return "collapsed", "⯈"

# -----------------------------
# Callback for map markers
# -----------------------------
@app.callback(
    Output('map-markers', 'children'),
    Input('interval-map', 'n_intervals')
)
def update_map_markers(n):
    markers = []
    for sysid in receiver.on_display():
        c = receiver.roster.get(sysid)
        if c is not None and c.lat is not None:
            lat, lon = c.lat, c.lon
            _alt = c.alt if c.alt is not None else c.alt_msl
            heading = c.heading or 0
            dormant = ' (dormant)' if receiver.roster.state_of(sysid) == 'dormant' else ''
            icon_url = f"/assets/blueNumberMarkers/number_{sysid}.png"  # blue version
            markers.append(
                dl.Marker(
                    position=[lat, lon],
                    children=dl.Tooltip(f"SYSID: {sysid} {c.kind or '?'}{dormant}, Alt: {_shown(_alt, '.1f')}"),
                    icon={
                        "iconUrl": icon_url,
                        "iconSize": [48,48],
                        "iconAnchor": [24, 48],
                    },
                    zIndexOffset=1000
                )
            )

            # Arrow icon pointing toward current heading (blue)
            size = 120
            blue_arrow_icon_url = get_blue_arrow_icon_url(heading)
            anchor_x, anchor_y = compute_arrow_anchor((size, size), heading)
            markers.append(
                dl.Marker(
                    position=[lat,lon],  # same position as the target marker
                    icon={
                        "iconUrl": blue_arrow_icon_url,
                        "iconSize": [size, size],
                        "iconAnchor": [anchor_x, anchor_y]
                    },
                    zIndexOffset=999  # below drone marker
                )
            )
    return markers

# --- Soft RTL targets on a separate layer ---
@app.callback(
    Output('layer-rtl-targets', 'children'),
    Input('set-soft-rtl', 'n_clicks'),
    State('num1', 'value'),  # Lat
    State('num2', 'value'),  # Lon
    State('num7', 'value'),  # Alt
    prevent_initial_call=True
)
def set_soft_rtl(n_clicks, lat, lon, alt):
    if n_clicks is None:
        return dash.no_update

    with receiver.lock:
        agents = receiver.commandable()
        if not agents:
            return dash.no_update
        num_drones = len(agents)

    alt_centre = alt        

    # --- generate soft RTL targets around clicked point ---
    targets = generate_grouped_targets(lat, lon, alt_centre, num_drones=num_drones, offset_m=10)

    with receiver.lock:
        receiver.rtltargets = {sysid: t for sysid, t in zip(agents, targets)}

    # --- generate markers ---
    markers = []
    with receiver.lock:
        for sysid in agents:
            t = receiver.rtltargets.get(sysid)
            if t is None:
                continue

            # receiver.send_goto(sysid, lat=t['lat'], lon=t['lon'], alt=t['alt'], yaw=t['head'])

            icon_url = f"/assets/greenNumberMarkers/number_{sysid}.png"
            markers.append(
                dl.Marker(
                    position=[t['lat'], t['lon']],
                    children=dl.Tooltip(f"ALT{t['alt']:.1f}"),
                    icon={"iconUrl": icon_url, "iconSize": [62, 62], "iconAnchor": [31, 62]},
                    zIndexOffset=300
                )
            )

            # # Arrow icon
            # size = 120
            # arrow_icon_url = get_arrow_icon_url(t['head'])
            # anchor_x, anchor_y = compute_arrow_anchor((size, size), t['head'])
            # markers.append(
            #     dl.Marker(
            #         position=[t['lat'], t['lon']],
            #         icon={"iconUrl": arrow_icon_url, "iconSize": [size, size], "iconAnchor": [anchor_x, anchor_y]},
            #         zIndexOffset=0
            #     )
            # )

    return markers

@app.callback(
    Output('layer-targets', 'children'),
    Input('set-targets', 'n_clicks'),
    State('num1', 'value'),  # Lat
    State('num2', 'value'),  # Lon
    State('num3', 'value'),  # Alt
    State('num4', 'value'),  # Radius
    State('num5', 'value'),  # Offset
    State('num6', 'value'),  # TGTalt
    prevent_initial_call=True
)
def set_targets(n_clicks, lat, lon, alt, radius, offset, tgtalt):
    if n_clicks is None:
        return dash.no_update

    # --- 1. Sanity check inputs ---
    if None in (lat, lon, alt, radius, offset):
        print("[WARN] One of the target inputs is None")
        return dash.no_update

    # --- 2. Perform calculations ---
    with receiver.lock:
        agents = receiver.commandable()
        if not agents:
            return dash.no_update
        num_targets = len(agents)
    targets = generate_circular_targets(lat, lon, alt, radius, offset, tgtalt, num_targets=num_targets)

    with receiver.lock:
        receiver.targets = {sysid: t for sysid, t in zip(agents, targets)}

    #send on MAVLink
    with receiver.lock:
        markers = []
        for sysid in agents:
            t = receiver.targets.get(sysid)
            if t is None:
                continue

            # --- Placeholder: send MAVLink command to this drone ---
            receiver.send_goto(
                sysid,
                lat=t['lat'],
                lon=t['lon'],
                alt=t['alt'],
                yaw=t['head']  # point toward heading
            )

            receiver.send_gpitch(
                sysid,
                gpitch=t['gpitch']
            )

            icon_url = f"/assets/redNumberMarkers/number_{sysid}.png"

            markers.append(
                dl.Marker(
                    position=[t['lat'], t['lon']],  # read from receiver.targets
                    children=dl.Tooltip(f"ALT{t['alt']:.1f},HEAD{t['head']:.1f}°"),
                    icon={
                        "iconUrl": icon_url,
                        "iconSize": [62, 62],
                        "iconAnchor": [31, 62]
                    },
                    zIndexOffset=500  # ensures targets below agents
                )
            )
            
            # Arrow icon pointing toward heading
            size = 120
            arrow_icon_url = get_red_arrow_icon_url(t['head'])
            anchor_x, anchor_y = compute_arrow_anchor((size, size), t['head'])
        
            markers.append(
                dl.Marker(
                    position=[t['lat'], t['lon']],
                    icon={
                        "iconUrl": arrow_icon_url,
                        "iconSize": [size,size],
                        "iconAnchor": [anchor_x, anchor_y]
                    },
                    zIndexOffset=0  # below agent markers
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

def get_red_arrow_icon_url(heading_deg: float) -> str:
    """
    Pick the closest pre-rotated arrow image based on heading (0-359 deg).
    """
    angle = int(round(heading_deg)) % 360  # ensure 0-359
    return f"/assets/redarrow_rotated/redarrow_{angle:03d}.png"

def get_blue_arrow_icon_url(heading_deg: float) -> str:
    """
    Pick the closest pre-rotated arrow image based on heading (0-359 deg).
    """
    angle = int(round(heading_deg)) % 360  # ensure 0-359
    return f"/assets/bluearrow_rotated/bluearrow_{angle:03d}.png"

def generate_circular_targets(center_lat, center_lon, alt, radius_m, offset_deg, tgt_alt, num_targets):
    """
    Generate target positions equally spaced around a circle with proper heading toward center.
    Adds gimbal pitch angle (`gpitch`) toward target altitude `tgt_alt`.
    """
    targets = []

    meters_per_deg_lat = 111_320  # meters per degree latitude
    meters_per_deg_lon = 40075_000 * math.cos(math.radians(center_lat)) / 360  # meters per degree longitude

    for i in range(num_targets):
        angle = 2 * math.pi * i / num_targets + math.radians(offset_deg)

        # Circular placement in lat/lon
        dlat = (radius_m * math.cos(angle)) / meters_per_deg_lat
        dlon = (radius_m * math.sin(angle)) / meters_per_deg_lon

        target_lat = center_lat + dlat
        target_lon = center_lon + dlon

        # Heading toward center (in meters)
        delta_north = (center_lat - target_lat) * meters_per_deg_lat
        delta_east  = (center_lon - target_lon) * meters_per_deg_lon
        heading_deg = (math.degrees(math.atan2(delta_east, delta_north)) + 360) % 360

        # Gimbal pitch angle toward target altitude
        delta_alt = tgt_alt - alt
        horizontal_dist = math.sqrt(delta_north**2 + delta_east**2)
        gpitch = math.degrees(math.atan2(delta_alt, horizontal_dist))

        targets.append({
            "lat": round(target_lat, 6),
            "lon": round(target_lon, 6),
            "alt": alt,
            "head": round(heading_deg, 1),
            "gpitch": round(gpitch, 1)
        })

    return targets

def parse_stack_alts(text):
    """'2, 4,8 15' -> [2.0, 4.0, 8.0, 15.0]. Raises ValueError on bad or out-of-range entries."""
    alts = [float(a) for a in str(text).replace(',', ' ').split()]
    if not alts:
        raise ValueError("no altitudes given")
    for a in alts:
        if not (STACK_ALT_MIN <= a <= STACK_ALT_MAX):
            raise ValueError(f"altitude {a:g} outside {STACK_ALT_MIN}-{STACK_ALT_MAX} m")
    return alts

def generate_stack_targets(base_lat, base_lon, alts, spacing_m, heading_deg):
    """
    Vertical stack: drone i sits i*spacing_m from the base point along heading_deg,
    at altitude alts[i] (m above home). Drones face along the line heading.
    """
    meters_per_deg_lat = 111_320
    meters_per_deg_lon = 40075_000 * math.cos(math.radians(base_lat)) / 360
    hdg = math.radians(heading_deg)

    targets = []
    for i, alt in enumerate(alts):
        dist = i * spacing_m
        targets.append({
            "lat": round(base_lat + dist * math.cos(hdg) / meters_per_deg_lat, 7),
            "lon": round(base_lon + dist * math.sin(hdg) / meters_per_deg_lon, 7),
            "alt": alt,
            "head": round(heading_deg % 360, 1),
        })
    return targets

@app.callback(
    Output('layer-targets', 'children', allow_duplicate=True),
    Output('button-output', 'children', allow_duplicate=True),
    Input('set-stack', 'n_clicks'),
    State('num1', 'value'),             # base Lat (double-clicked point)
    State('num2', 'value'),             # base Lon
    State('stack-alts', 'value'),
    State('stack-spacing', 'value'),
    State('stack-heading', 'value'),
    prevent_initial_call=True
)
def set_stack(n_clicks, lat, lon, alts_text, spacing, heading):
    if not n_clicks:
        return dash.no_update, dash.no_update

    # --- 1. Sanity check inputs ---
    if None in (lat, lon, spacing, heading):
        return dash.no_update, "STACK: fill in Lat, Lon, spacing and heading"
    try:
        alts = parse_stack_alts(alts_text)
    except ValueError as e:
        return dash.no_update, f"STACK: bad altitude list ({e})"

    with receiver.lock:
        agents = receiver.commandable()             # lowest SYSID gets the first altitude
    if not agents:
        return dash.no_update, "STACK: no drones connected"
    if len(alts) < len(agents):
        # Refuse rather than double drones up on an altitude
        return dash.no_update, f"STACK: {len(agents)} drones but only {len(alts)} altitudes"

    # --- 2. Assign positions in SYSID order ---
    targets = generate_stack_targets(lat, lon, alts[:len(agents)], spacing, heading)
    with receiver.lock:
        receiver.targets = {sysid: t for sysid, t in zip(agents, targets)}

    # --- 3. Send and draw (same as Set Targets) ---
    markers = []
    for sysid, t in zip(agents, targets):
        receiver.send_goto(sysid, lat=t['lat'], lon=t['lon'], alt=t['alt'], yaw=t['head'])

        markers.append(
            dl.Marker(
                position=[t['lat'], t['lon']],
                children=dl.Tooltip(f"SYSID {sysid}: ALT{t['alt']:.1f},HEAD{t['head']:.1f}°"),
                icon={
                    "iconUrl": f"/assets/redNumberMarkers/number_{sysid}.png",
                    "iconSize": [62, 62],
                    "iconAnchor": [31, 62]
                },
                zIndexOffset=500
            )
        )
        size = 120
        anchor_x, anchor_y = compute_arrow_anchor((size, size), t['head'])
        markers.append(
            dl.Marker(
                position=[t['lat'], t['lon']],
                icon={
                    "iconUrl": get_red_arrow_icon_url(t['head']),
                    "iconSize": [size, size],
                    "iconAnchor": [anchor_x, anchor_y]
                },
                zIndexOffset=0
            )
        )

    summary = ", ".join(f"{sysid}@{t['alt']:g}m" for sysid, t in zip(agents, targets))
    print(f"[STACK] base {lat:.6f},{lon:.6f} spacing {spacing} m heading {heading} deg: {summary}")
    return markers, f"STACK sent: {summary}"

def generate_grouped_targets(centre_lat, centre_lon, alt_centre, num_drones=3, offset_m=4):
    targets = []
    for i in range(num_drones):
        # simple pattern: -offset, 0, +offset for lat/lon
        step = i
        delta_lat = (-offset_m + step * offset_m) / 111320  # meters -> deg
        delta_lon = (-offset_m + step * offset_m) / (111320 * math.cos(math.radians(centre_lat)))
        delta_alt = step * offset_m  # altitude goes up

        targets.append({
            'lat': centre_lat + delta_lat,
            'lon': centre_lon + delta_lon,
            'alt': alt_centre + delta_alt,
            'head': 0  # you can set heading if needed
        })
    return targets


@app.callback(
    Output('map-click-left-output', 'children'),  # Div to display click info
    Input('agent-map', 'n_clicks'),         # count of clicks
    State('agent-map', 'clickData')         # details about the last click
)
def on_map_click(n_clicks, clickData):
    if n_clicks is None or clickData is None:
        return dash.no_update

    lat = clickData['latlng']['lat']
    lng = clickData['latlng']['lng']
    print(f"Map clicked at: {lat:.6f}, {lng:.6f}")
    
    # Here, you could send coordinates to the drone
    return f"Clicked at lat: {lat:.6f}, lon: {lng:.6f}"

@app.callback(
    Output('map-click-dleft-output', 'children'),
    Output('layer-custom', 'children'),
    Output('num1', 'value'),  # Lat
    Output('num2', 'value'),  # Lon
    Input('agent-map', 'n_dblclicks'),
    State('agent-map', 'dblclickData'),
    State('layer-custom', 'children'),
    prevent_initial_call=True
)
def add_custom_marker(n_dblclicks, dblclickData, existing_markers):
    if n_dblclicks is None or dblclickData is None:
        return dash.no_update

    lat = round(dblclickData['latlng']['lat'], 6)
    lon = round(dblclickData['latlng']['lng'], 6)

    print(f"Adding custom marker at: {lat:.6f}, {lon:.6f}")

    new_marker = dl.Marker(
        position=[lat, lon],
        icon={
            "iconUrl": "/assets/cross.png",  # relative to assets folder
            "iconSize": [48, 48],             # width, height in pixels
            "iconAnchor": [24, 24],           # anchor at center
        },
        children=dl.Tooltip(f"Target at {lat:.6f}, {lon:.6f}")
    )

    markers = existing_markers or []
    markers.clear()
    markers.append(new_marker)

    # Return a message for the output div AND the updated markers list
    return f"Double-clicked at lat: {lat:.6f}, lon: {lon:.6f}", markers,lat,lon


# -----------------------------
# Callbacks to show confirm dialogs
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
    return True, f'Are you sure you want to TAKEOFF ALL drones to {takeoff_alt} m above take-off?'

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


# -----------------------------
# Handle ALL buttons, but LAND/RTL only after confirmation
# -----------------------------
@app.callback(
    Output('button-output', 'children'),  # optional visual feedback
    Input('confirm-arm-all', 'submit_n_clicks'),
    Input('guided-all', 'n_clicks'),
    Input('confirm-takeoff-all', 'submit_n_clicks'),
    Input('hold-all', 'n_clicks'),
    Input('confirm-land-all', 'submit_n_clicks'),
    Input('confirm-rtl-all', 'submit_n_clicks'),
    Input('cap-all', 'n_clicks'),
    Input('cap-all-stop', 'n_clicks'),
    State('takeoff-alt', 'value'),
    prevent_initial_call=True
)
def handle_all_buttons(n_arm_confirm, n_guided, n_takeoff_confirm, n_hold, n_land_confirm, n_rtl_confirm,n_capture,n_stopcap,takeoff_alt):
    triggered_id = ctx.triggered_id
    if triggered_id is None:
        return dash.no_update

    # Map inputs to actions
    if triggered_id == "confirm-arm-all" and n_arm_confirm:
        action = "ARM"
    elif triggered_id == "guided-all":
        action = "GUIDED"
    elif triggered_id == "confirm-takeoff-all" and n_takeoff_confirm:
        action = "TAKEOFF"
    elif triggered_id == "hold-all":
        action = "HOLD"
    elif triggered_id == "cap-all":
        action = "CAPTURE"
    elif triggered_id == "cap-all-stop":
        action = "CAPTURESTOP"
    elif triggered_id == "confirm-land-all" and n_land_confirm:
        action = "LAND"
    elif triggered_id == "confirm-rtl-all" and n_rtl_confirm:
        action = "RTL"
    else:
        return dash.no_update

    print(f"[DEBUG] ALL button action confirmed: {action}")
    send_command_all(action, takeoff_alt)
    return f"ALL action executed: {action}"


def send_command(sysid: int, action: str, takeoff_alt=TAKEOFF_ALT_DEFAULT):
    """Send a MAVLink command to a single drone."""
    action = action.lower()
    if action in CAMERA_ACTIONS and not CAMERA_BUTTONS_ENABLED:
        print(f"[INFO] Camera controls disabled, ignoring '{action}' for SYSID {sysid}")
        return
    if action == 'arm':
        receiver.send_arm(sysid)
    elif action == 'guided':
        receiver.send_guided(sysid)
    elif action == 'takeoff':
        #Refuse rather than guess if the box is empty or out of range
        if takeoff_alt is None or not (TAKEOFF_ALT_MIN <= takeoff_alt <= TAKEOFF_ALT_MAX):
            print(f"[WARNING] Takeoff SYSID {sysid} refused: altitude '{takeoff_alt}' not in {TAKEOFF_ALT_MIN}-{TAKEOFF_ALT_MAX} m")
            return
        receiver.send_takeoff(sysid, altitude=takeoff_alt)
    elif action == 'hold':
        receiver.send_hold(sysid)
    elif action == 'land':
        receiver.send_land(sysid)
    elif action == 'rtl':
        receiver.send_rtl(sysid)
    elif action == 'softrtl':
        receiver.send_softrtl(sysid)
    elif action == 'capture':
        receiver.send_capture(sysid)
    elif action == 'capturestop':
        receiver.send_stop_capture(sysid)
    elif action == 'image':
        receiver.set_camera_photo(sysid)
    elif action == 'video':
        receiver.set_camera_video(sysid)
    elif action == 'interval':
        receiver.set_camera_interval(sysid)
        
    else:
        print(f"[WARNING] Unknown action for SYSID {sysid}: {action}")


def send_command_all(action: str, takeoff_alt=TAKEOFF_ALT_DEFAULT):
    """Send a MAVLink command to all known drones."""
    with receiver.lock:
        sysids = receiver.commandable()
    for sysid in sysids:
        send_command(sysid, action, takeoff_alt)

werkzeug_logger = logging.getLogger('werkzeug')
werkzeug_logger.setLevel(logging.ERROR)  # Only show errors

# Optionally, suppress Dash internal callback logs too
dash_logger = logging.getLogger('dash')
dash_logger.setLevel(logging.ERROR)

# -----------------------------
# Run server
# -----------------------------
if __name__ == "__main__":
    # Only this computer by default. FLEETVIEW_HOST=0.0.0.0 shows it to the network (no password).
    app.run(debug=False, host=os.environ.get('FLEETVIEW_HOST', '127.0.0.1'), port=8050)
    
