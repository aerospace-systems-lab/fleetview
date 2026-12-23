# FleetView
# Copyright (c) 2025-2026 Kieran Wood and The University of Manchester (Aerospace Systems Lab)
# Licensed under the PolyForm Noncommercial License 1.0.0. See LICENSE.
"""
The two things every part of the page reads: the MAVLink receiver (and through it the roster), and the fleet
details from fleet_meta.json. Made once, when FleetView starts.
"""
import fleet_meta
import settings
from receiver import MAVLinkReceiver

META = fleet_meta.FleetMeta(settings.META)
receiver = MAVLinkReceiver(connection_string=settings.CONN, system_id=settings.SYSTEM_ID, forget_s=settings.FORGET,
                           status_s=settings.STATUS, events_to=settings.EVENTS)
if receiver.roster.events_path:
    print(f'Roster events: {receiver.roster.events_path}', flush=True)
