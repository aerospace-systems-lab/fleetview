# FleetView
# Copyright (c) 2025-2026 Kieran Wood and The University of Manchester (Aerospace Systems Lab)
# Licensed under the PolyForm Noncommercial License 1.0.0. See LICENSE.
"""
FleetView's settings, all in one place: the FLEETVIEW_* environment variables (FleetView.bat sets them from the
lines at its top), and assets/defaults.json for where the map opens and the heights in the boxes.
"""
import json
import os
import time

HERE = os.path.dirname(os.path.abspath(__file__))

# Where the MAVLink stream is: the router, like ArduFleet. FleetView is system ID 253 (ArduFleet is 254).
CONN = os.environ.get('FLEETVIEW_CONN', 'tcp:127.0.0.1:16000')
SYSTEM_ID = 253
# Offline map tiles: FLEETVIEW_TILES names one tile set (a folder of {z}/{x}/{y}.jpg or .png) or a folder of
# tile sets, one per subfolder; empty means the tiles folder next to this file. Online OpenStreetMap is always
# underneath (blank where it can't be loaded or isn't in the browser's cache); the Map button on the page picks
# which offline set, if any, is drawn over it.
TILES = os.environ.get('FLEETVIEW_TILES', '').strip() or os.path.join(HERE, 'tiles')
# Seconds of silence before a vehicle is dropped from the board. None: keep it, tagged dormant.
_forget = os.environ.get('FLEETVIEW_FORGET', '').strip()
FORGET = float(_forget) if _forget else None
# Seconds between status tables on the console. 0: none.
STATUS = float(os.environ.get('FLEETVIEW_STATUS', '10').strip() or '0')
# The roster's events file: who joined, went quiet or was forgotten. Empty: a new one in logs/ each run.
# 'off': none (None here). Anything else: the file to add to.
EVENTS = os.environ.get('FLEETVIEW_EVENTS', '').strip()
if EVENTS.lower() == 'off':
    EVENTS = None
elif not EVENTS:
    EVENTS = os.path.join('logs', time.strftime('%Y-%m-%d_%H%M%S') + '_roster_events.txt')
# Optional names, groups, colours, notes, expected types and hidden IDs, by system ID (fleet_meta.example.json)
META = os.environ.get('FLEETVIEW_META', '').strip() or os.path.join(HERE, 'fleet_meta.json')
# Who can open the page: only this computer, or 0.0.0.0 for the network too (there's no password)
HOST = os.environ.get('FLEETVIEW_HOST', '127.0.0.1')
PORT = 8050
# Open the page in the browser once it's ready. 'off': only print its address.
BROWSER = os.environ.get('FLEETVIEW_BROWSER', '').strip().lower() not in ('off', '0', 'no')
# Add-ons (addons.py): their names, and folders to look in besides addons/ (separated by ;, or : on Linux)
ADDONS = [n for n in os.environ.get('FLEETVIEW_ADDONS', '').replace(',', ' ').split() if n]
ADDON_PATH = [f for f in os.environ.get('FLEETVIEW_ADDON_PATH', '').replace(';', os.pathsep).split(os.pathsep) if f.strip()]

# Where the map opens, and the starting heights in the boxes
with open(os.path.join(HERE, 'assets', 'defaults.json')) as f:
    _defaults = json.load(f)
MAP_START = [_defaults.get('lat', 0), _defaults.get('lon', 0)]
MAP_ZOOM = _defaults.get('zoom', 16)
TAKEOFF_ALT_START = _defaults.get('takeoffalt', 10)
GOTO_ALT_START = _defaults.get('gotoalt', 20)
