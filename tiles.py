# FleetView
# Copyright (c) 2025-2026 Kieran Wood and The University of Manchester (Aerospace Systems Lab)
# Licensed under the PolyForm Noncommercial License 1.0.0. See LICENSE.
"""Offline map tile sets: finding them, serving them, and the map layers that show them over the online map"""
import base64
import os

import dash_leaflet as dl
from flask import Response, send_from_directory
from werkzeug.exceptions import NotFound

import settings

#To use SAS, tiles must be downloaded before an export to get all levels wanted when using the OSM export?
#use SAS -> area select -> export -> KML for Google Earth -> Tile format=OSmAnd+Tiles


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


TILE_SETS = find_tile_sets(settings.TILES)
print(f'Offline maps in {settings.TILES}: ' + (', '.join(TILE_SETS) if TILE_SETS else 'none, so online only'), flush=True)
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


def serve_tiles(name, path):
    if name not in TILE_SETS:
        return 'No such tile set', 404
    try:
        return send_from_directory(TILE_SETS[name]['path'], path)
    except NotFound:
        return Response(BLANK_TILE, mimetype='image/png')


def add_routes(server):
    """/tiles/<set>/<z>/<x>/<y>.<ext> on the page's web server"""
    server.add_url_rule('/tiles/<name>/<path:path>', 'serve_tiles', serve_tiles)
