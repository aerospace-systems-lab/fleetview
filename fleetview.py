# FleetView
# Copyright (c) 2025-2026 Kieran Wood and The University of Manchester (Aerospace Systems Lab)
# Licensed under the PolyForm Noncommercial License 1.0.0. See LICENSE.
"""FleetView: a live map of every vehicle on a MAVLink stream. Run: python fleetview.py

The parts: settings (FLEETVIEW_* and assets/defaults.json), receiver (the MAVLink connection and the commands),
shared (the one receiver and the fleet details), tiles and icons (and their web routes), layout (the page),
board (the FlightBoard), buttons (what the command buttons do) and map_view (the map's callbacks). Add-ons
(addons.py) are optional extras, each one file, that use only addon.py.
"""
import logging
import os
import socket
import threading
import time
import webbrowser

import dash

import settings
import shared                   # noqa: F401  (connects, and starts the roster)
import icons
import tiles
import layout
# These three register the page's callbacks when imported
import board                    # noqa: F401
import buttons                  # noqa: F401
import map_view                 # noqa: F401
import addons

addons.load()                   # FLEETVIEW_ADDONS, if any: before the page is made, as they add to it

receiver, META = shared.receiver, shared.META      # for anything that imports fleetview

icons.ensure(os.path.join(settings.HERE, 'assets'))
app = dash.Dash(__name__)
app.index_string = layout.INDEX_STRING
if addons.css():
    app.index_string = app.index_string.replace('</head>', f'<style>\n{addons.css()}\n</style>\n</head>', 1)
app.layout = layout.page()
tiles.add_routes(app.server)
icons.add_routes(app.server)

logging.getLogger('werkzeug').setLevel(logging.ERROR)   # only errors from the web server
logging.getLogger('dash').setLevel(logging.ERROR)       # and from Dash's own callback logging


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
    HOST, PORT = settings.HOST, settings.PORT
    url = f'http://127.0.0.1:{PORT}/'
    print(f'\nFleetView is at {url}', flush=True)
    if HOST == '0.0.0.0':
        try:
            mine = sorted({a for a in socket.gethostbyname_ex(socket.gethostname())[2] if not a.startswith('127.')})
        except OSError:
            mine = []
        for a in mine:
            print(f'  and, from other computers on the network, http://{a}:{PORT}/', flush=True)
    if settings.BROWSER:
        print('Opening it in your browser.', flush=True)
        threading.Thread(target=open_browser, args=(url,), daemon=True).start()
    print(flush=True)
    app.run(debug=False, host=HOST, port=PORT)
