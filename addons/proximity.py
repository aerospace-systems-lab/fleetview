# FleetView
# Copyright (c) 2025-2026 Kieran Wood and The University of Manchester (Aerospace Systems Lab)
# Licensed under the PolyForm Noncommercial License 1.0.0. See LICENSE.
"""
Proximity: a red line on the map between any two vehicles closer than the distance in the panel, and each
vehicle's nearest neighbour on the board. Distances include the height difference. Pairs that are both on the
ground are left out, so a fleet waiting side by side isn't all warnings. An example add-on (addons.py), only
for looking: it sends nothing.
"""
import math

from dash import Input, Output, callback, dcc, html

import addon

TITLE = 'Proximity'
COLUMN_WIDTH = 120
CSS = '''
.proximity-near[data-on="on"] { color: #c62828; font-weight: bold; }
'''

limit = 10.0            # metres


def placed():
    """Vehicles on the map with a position: not dormant, not hidden"""
    out = []
    for c in addon.vehicles():
        if c.lat is not None and not addon.dormant(c.sysid):
            out.append(c)
    return out


def apart(a, b):
    north, east = addon.north_east(a.lat, a.lon, b.lat, b.lon)
    up = (a.alt or 0) - (b.alt or 0)
    return math.sqrt(north * north + east * east + up * up)


def counts(a, b):
    return a.airborne or b.airborne


# --- the map's panel -------------------------------------------------------------------------------
def panel():
    return [
        html.Div('Warn within (m)'),
        dcc.Input(id='proximity-m', type='number', value=limit, min=0.5, max=1000, step='any', debounce=True),
        html.Div(id='proximity-text', children=f'Red lines join vehicles under {limit:g} m apart',
                 style={'fontSize': '11px', 'color': '#555'}),
    ]


@callback(
    Output('proximity-text', 'children'),
    Input('proximity-m', 'value'),
    prevent_initial_call=True
)
def set_limit(m):
    global limit
    if m and m > 0:
        limit = float(m)
    return f'Red lines join vehicles under {limit:g} m apart'


# --- its column on the board ---------------------------------------------------------------------------
def column(sysid, c):
    return [addon.value(sysid, 'proximity-near', className='proximity-near')]


def values(sysid, c):
    if c is None or c.lat is None:
        return {'proximity-near': {'text': 'Near: -', 'title': 'Its position is unknown', 'on': 'off'}}
    others = [(apart(c, o), o.sysid) for o in placed() if o.sysid != sysid]
    if not others:
        return {'proximity-near': {'text': 'Near: -', 'title': 'No other vehicle with a position', 'on': 'off'}}
    d, other = min(others)
    close = d < limit and counts(c, addon.contact(other))
    return {'proximity-near': {'text': f'{other}: {d:.1f} m', 'on': 'on' if close else 'off',
                               'title': f'Nearest is {other}, {d:.1f} m away' + (' (too close)' if close else '')}}


# --- the map ---------------------------------------------------------------------------------------------
def map_layer(show_hidden):
    vs, out = placed(), []
    for i, a in enumerate(vs):
        for b in vs[i + 1:]:
            d = apart(a, b)
            if d < limit and counts(a, b):
                out.append(addon.line(f'proximity-{a.sysid}-{b.sysid}', [[a.lat, a.lon], [b.lat, b.lon]],
                                      colour='#e53935', weight=4, dashed=False, opacity=0.9,
                                      tooltip=f'{a.sysid} and {b.sysid}: {d:.1f} m apart'))
    return out
