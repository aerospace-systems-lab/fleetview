# FleetView
# Copyright (c) 2025-2026 Kieran Wood and The University of Manchester (Aerospace Systems Lab)
# Licensed under the PolyForm Noncommercial License 1.0.0. See LICENSE.
"""
Add-ons: small, optional extras for a mission or a look at the fleet, each one file, so FleetView itself never
needs changing for them. FLEETVIEW_ADDONS names the ones to load (radius,proximity); they're looked for in
FLEETVIEW_ADDON_PATH first, then in addons/ next to fleetview.py. With none named, nothing here adds anything.

An add-on is a Python file that imports `addon` (addon.py: everything it may use from FleetView) and defines
any of these. All are optional:

    TITLE                   its heading in the map's panel (default: the file's name)
    panel()                 Dash components for the map's panel, below a line under the goto boxes
    buttons()               components after the ALL buttons along the top
    column(sysid, contact)  components for its column in each vehicle's FlightBoard row (between position and
                            commands; a ground station's stays empty)
    COLUMN_WIDTH            that column's width in pixels (default 110)
    COLUMN_COLLAPSED        True: show the column while the board is collapsed too (default: expanded only)
    values(sysid, contact)  what changes in its column, twice a second: {key: text} or {key: {'text', 'title',
                            'on'}}, written into the elements addon.value() made. Cheap: rows aren't rebuilt
    shape(sysid, contact)   anything whose change needs the row rebuilt (such as a button turning on)
    map_layer(show_hidden)  map things (addon.target_pin, addon.line, addon.circle), redrawn twice a second
    on_message(msg, contact)  every MAVLink message, after the roster has taken it in
    CSS                     a string of CSS for its own classes

Its callbacks are ordinary Dash callbacks (from dash import callback). Start every id and key it makes with its
own name, so two add-ons never clash. They're loaded once, when FleetView starts: restart to change them.
"""
import importlib.util
import os
import sys
import traceback

from dash import html

import settings
from shared import receiver

LOADED = []             # the add-on modules, in the order named
_said = set()           # (add-on, hook) errors already printed


def load():
    folders = settings.ADDON_PATH + [os.path.join(settings.HERE, 'addons')]
    for name in settings.ADDONS:
        path = next((os.path.join(f, name + '.py') for f in folders if os.path.isfile(os.path.join(f, name + '.py'))),
                    None)
        if path is None:
            print(f'Add-on {name}: no {name}.py in {" or ".join(folders)}', flush=True)
            continue
        try:
            spec = importlib.util.spec_from_file_location(f'fleetview_addon_{name}', path)
            module = importlib.util.module_from_spec(spec)
            sys.modules[spec.name] = module
            spec.loader.exec_module(module)
        except Exception:
            print(f'Add-on {name} could not be loaded, so FleetView runs without it:', flush=True)
            traceback.print_exc()
            continue
        module.NAME = name
        LOADED.append(module)
        if hasattr(module, 'on_message'):
            receiver.listeners.append(module.on_message)
        print(f'Add-on: {title(module)} ({path})', flush=True)


def title(module):
    return getattr(module, 'TITLE', module.NAME)


def _safe(module, hook, *args, default=None):
    """An add-on's hook, which must not take the page down: a mistake is printed once and skipped"""
    try:
        return getattr(module, hook)(*args)
    except Exception as e:
        if (module.NAME, hook) not in _said:
            _said.add((module.NAME, hook))
            print(f'Add-on {module.NAME}: {hook}() failed, skipped: {e!r}', flush=True)
        return default


def _with(hook):
    return [m for m in LOADED if hasattr(m, hook)]


# --- the page's slots ------------------------------------------------------------------------------
def panels():
    """For the map's panel: each add-on's heading and controls, below a line"""
    out = []
    for m in _with('panel'):
        out += [html.Div(className='addon-divider'), html.Div(title(m), className='addon-title'),
                html.Div(_safe(m, 'panel', default=[]), className=f'addon-panel addon-{m.NAME}')]
    return out


def buttons():
    return [b for m in _with('buttons') for b in (_safe(m, 'buttons', default=[]) or [])]


def css():
    return '\n'.join(getattr(m, 'CSS', '') for m in LOADED)


# --- the FlightBoard ------------------------------------------------------------------------------
def row_shape(sysid, c):
    return tuple(_safe(m, 'shape', sysid, c) for m in _with('shape'))


def row_values(sysid, c):
    out = {}
    if c is None or not c.is_vehicle:       # ground stations and the like: add-on columns stay empty
        return out
    for m in _with('values'):
        out.update(_safe(m, 'values', sysid, c, default={}) or {})
    return out


def columns(sysid, c):
    vehicle = c is not None and c.is_vehicle
    return [html.Div((_safe(m, 'column', sysid, c, default=[]) or []) if vehicle else [],
                     className='agent-col col-addon' + (' show-collapsed' if getattr(m, 'COLUMN_COLLAPSED', False)
                                                        else ''),
                     style={'width': f"{getattr(m, 'COLUMN_WIDTH', 110)}px"})
            for m in _with('column')]


# --- the map ---------------------------------------------------------------------------------------
def map_layers(show_hidden):
    return [x for m in _with('map_layer') for x in (_safe(m, 'map_layer', show_hidden, default=[]) or [])]
