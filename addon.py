# FleetView
# Copyright (c) 2025-2026 Kieran Wood and The University of Manchester (Aerospace Systems Lab)
# Licensed under the PolyForm Noncommercial License 1.0.0. See LICENSE.
"""
Everything an add-on may use from FleetView (addons.py says what an add-on is). Add-ons import only this, so
FleetView's insides can change without breaking them.

    import addon
    addon.vehicles()                    the vehicles commands can go to now (heard lately, not hidden)
    addon.goto(sysid, lat, lon, alt, yaw)   and addon.command(sysid, 'hold'), etc.: as the board's buttons
    addon.say(sysid, 'PHOTO')           a few words in the vehicle's console line on the board
    addon.value(sysid, key)             a place in its board column for values() to write into
    addon.row_button(sysid, key, label) a button in its board column; addon.row_buttons(key) is the Input for
                                        those, and addon.clicked() says which vehicle's was pressed
    addon.target_pin / label / line / circle    things for map_layer()
    addon.distance / offset / north_east    metres between places, and the place so many metres away
"""
from html import escape as html_escape

import dash_leaflet as dl
from dash import ALL, Input, Output, State, ctx, html

from receiver import ALT_MAX, ALT_MIN, FLYING                       # noqa: F401  (receiver puts ardufleet on the path)
from ardufleet.geo import distance, north_east, offset              # noqa: F401,E402
from icons import target_url                                        # noqa: E402
from shared import META, receiver                                   # noqa: E402

# Things on the page an add-on's callbacks can use
MESSAGE = Output('button-output', 'children', allow_duplicate=True)    # the line across the top of the page
GOTO_POINT = State('goto-point', 'data')    # [lat, lon] of the double-clicked (or typed) point, or None
GOTO_ALT = State('goto-alt', 'value')       # the GOTO alt box, metres above home
TAKEOFF_ALT = State('takeoff-alt', 'value')


# --- the fleet --------------------------------------------------------------------------------------
def contact(sysid):
    """The roster's Contact (kind, mode, armed, airborne, lat, lon, alt, heading, speed, battery...), or None"""
    return receiver.roster.get(sysid)


def vehicles():
    """Vehicles a command can go to now, by system ID: heard in the last few seconds, not ground stations, not
    hidden in fleet_meta.json (the same ones the ALL buttons reach)"""
    out = []
    for sysid in receiver.commandable():
        c = receiver.roster.get(sysid)
        if c is not None and c.is_vehicle and not META.is_hidden(sysid):
            out.append(c)
    return out


def colour(sysid):
    """Its colour on the board and map, #rrggbb"""
    return META.colour(sysid)


def name(sysid):
    return META.name(sysid)


def hidden(sysid):
    return META.is_hidden(sysid)


def dormant(sysid):
    return receiver.roster.state_of(sysid) == 'dormant'


# --- commands: each returns at once with a line for the page; the result shows on the board -------------
def goto(sysid, lat, lon, alt=None, yaw=None):
    """As the board's Goto, to this point. alt: metres above home (things that fly). yaw: degrees a copter faces
    once there (others ignore it)."""
    return receiver.command(sysid, 'goto', goto=[lat, lon], goto_alt=alt, yaw=yaw)


def command(sysid, action, takeoff_alt=None):
    """'arm', 'takeoff' (with takeoff_alt), 'hold', 'land' or 'rtl': as the board's buttons"""
    return receiver.command(sysid, action, takeoff_alt=takeoff_alt)


def say(sysid, short, ok=True, detail=None):
    """A few words (14 characters at most) in the vehicle's console line, white or red, and in the console"""
    c = contact(sysid)
    if c is not None:
        receiver.note(c, short[:14], ok, detail)


def mav():
    """pymavlink's sender, for anything else: addon.mav().command_long_send(...). Dropped if not connected."""
    return receiver.mav


# --- the add-on's column on the board ---------------------------------------------------------------------
def value(sysid, key, text='', className=''):
    """A place in the row for values() to write into, under the same key"""
    return html.Span(text, id=f'r{sysid}-x-{key}', className=('addon-value ' + className).strip())


def row_button(sysid, key, label, disabled=False, title=None):
    return html.Button(label, id={'type': f'addon-{key}', 'index': sysid}, n_clicks=0, disabled=disabled,
                       title=title, className='cmd-btn addon-btn')


def row_buttons(key):
    """The Input for every row's button made with this key"""
    return Input({'type': f'addon-{key}', 'index': ALL}, 'n_clicks')


def clicked():
    """In a row_buttons() callback: the system ID whose button was pressed, or None. The rows are rebuilt now and
    then, which fires the callback too, with no click."""
    if not ctx.triggered_id or not ctx.triggered or not ctx.triggered[0]['value']:
        return None
    return ctx.triggered_id['index']


# --- the map: each needs a key, unique within the add-on, so it's moved rather than drawn again ---------
def target_pin(key, lat, lon, sysid, tooltip=None, opacity=1.0):
    """A ring in the vehicle's colour with its number, centred on the spot"""
    pin = dl.Marker(id=f'addon-pin-{key}', position=[lat, lon], opacity=opacity, zIndexOffset=400,
                    icon={'iconUrl': target_url(colour(sysid), sysid), 'iconSize': [30, 30], 'iconAnchor': [15, 15]})
    if tooltip:
        pin.children = dl.Tooltip(tooltip)
    return pin


def line(key, points, colour='#555', weight=2, dashed=True, opacity=0.7, tooltip=None):
    """A line through [[lat, lon], ...]. With a tooltip it takes the mouse; without, clicks go through it."""
    return dl.Polyline(id=f'addon-line-{key}', positions=points, interactive=bool(tooltip),
                       pathOptions={'color': colour, 'weight': weight, 'opacity': opacity,
                                    'dashArray': '6 6' if dashed else None},
                       children=dl.Tooltip(tooltip, sticky=True) if tooltip else None)


def label(key, lat, lon, text, below=17):
    """A little text label, centred `below` pixels under the spot (0: on it). Clicks go through it."""
    return dl.DivMarker(id=f'addon-label-{key}', position=[lat, lon], interactive=False, zIndexOffset=390,
                        iconOptions={'html': f'<span class="addon-label">{html_escape(text)}</span>',
                                     'className': 'addon-label-icon', 'iconSize': [60, 14],
                                     'iconAnchor': [30, -below + 7]})


def circle(key, centre, radius, colour='#555', weight=2, dashed=True, opacity=0.7):
    """A circle `radius` metres round [lat, lon]. Clicks go through it."""
    return dl.Circle(id=f'addon-circle-{key}', center=centre, radius=radius, interactive=False,
                     pathOptions={'color': colour, 'weight': weight, 'opacity': opacity, 'fill': False,
                                  'dashArray': '6 6' if dashed else None})
