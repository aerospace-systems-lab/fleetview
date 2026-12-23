# FleetView
# Copyright (c) 2025-2026 Kieran Wood and The University of Manchester (Aerospace Systems Lab)
# Licensed under the PolyForm Noncommercial License 1.0.0. See LICENSE.
"""
Radius: spread the fleet evenly round a circle, each facing the middle. An example add-on (addons.py).

Double-click the map for the middle, set the radius, and press Set targets: every vehicle a command can reach
gets its own spot on the circle, in system ID order clockwise from north, shown as a ring with its number.
Nothing moves until Go all, or a vehicle's own Go on the board, sends it there (for things that
fly, at the height in the GOTO alt box when Set targets was pressed: each ring has it written underneath). Copters
turn to face the middle; planes circle their spot, and rovers and boats stop at it. The board shows
how far each still has to go, and a green dot once it's within ARRIVED_M.
"""
import math

import dash
from dash import Input, Output, State, callback, dcc, html

import addon

TITLE = 'Radius'
COLUMN_WIDTH = 120
ARRIVED_M = 3.0
CSS = '''
.radius-line { display: flex; align-items: center; gap: 5px; font-size: 13px; }
.radius-arr[data-on="off"] { background: #fff; }      /* not there yet: a blank dot */
'''

centre = None           # [lat, lon] of the middle
radius = None           # metres
targets = {}            # sysid -> (lat, lon, yaw in degrees facing the middle, alt above home or None)


def spots(middle, r, vehicles, alt):
    """Evenly round the circle, clockwise from north, each with the heading that faces the middle, and the
    height for things that fly (None for the rest)"""
    out = {}
    for i, c in enumerate(vehicles):
        bearing = 360 * i / len(vehicles)
        lat, lon = addon.offset(*middle, north=r * math.cos(math.radians(bearing)),
                                east=r * math.sin(math.radians(bearing)))
        out[c.sysid] = (lat, lon, (bearing + 180) % 360, alt if c.kind in addon.FLYING else None)
    return out


# --- the map's panel -------------------------------------------------------------------------------
def panel():
    return [
        html.Div('Radius (m)'),
        dcc.Input(id='radius-r', type='number', value=20, min=2, max=2000, step='any', debounce=True),
        html.Button('Set targets', id='radius-set', n_clicks=0,
                    title='A spot on the circle round the goto point for every vehicle, facing the middle'),
        html.Button('Go all', id='radius-go', n_clicks=0, title='Send every vehicle to its spot (asks first)'),
        html.Button('Clear', id='radius-clear', n_clicks=0),
        html.Div(id='radius-text', children='Double-click the middle, then Set targets',
                 style={'fontSize': '11px', 'color': '#555'}),
        dcc.ConfirmDialog(id='radius-confirm'),
    ]


@callback(
    Output('radius-text', 'children'),
    addon.MESSAGE,
    Input('radius-set', 'n_clicks'),
    Input('radius-clear', 'n_clicks'),
    State('radius-r', 'value'),
    addon.GOTO_POINT,
    addon.GOTO_ALT,
    prevent_initial_call=True
)
def set_targets(n_set, n_clear, r, point, alt):
    global centre, radius, targets
    if dash.ctx.triggered_id == 'radius-clear':
        centre, radius, targets = None, None, {}
        return 'Cleared', 'Radius: targets cleared'
    if not point:
        return 'Double-click the middle first', dash.no_update
    if not r or r <= 0:
        return 'Set a radius', dash.no_update
    vehicles = sorted((c for c in addon.vehicles() if c.lat is not None), key=lambda c: c.sysid)    # a sub has no position
    if not vehicles:
        return 'No vehicles to place', 'Radius: no vehicles with a position heard in the last few seconds'
    flyers = any(c.kind in addon.FLYING for c in vehicles)
    if flyers and (alt is None or not addon.ALT_MIN <= alt <= addon.ALT_MAX):
        return f'Set GOTO alt ({addon.ALT_MIN}-{addon.ALT_MAX} m) first', dash.no_update
    centre, radius, targets = list(point), r, spots(point, r, vehicles, alt)
    ids, up = ', '.join(str(c.sysid) for c in vehicles), f', things that fly at {alt:g} m' if flyers else ''
    return (f'{len(vehicles)} targets, {r:g} m round the point{up}',
            f"Radius: targets for {ids}, {r:g} m round {point[0]:.6f}, {point[1]:.6f}{up}. "
            f"Go all, or each vehicle's Go, sends them.")


@callback(
    Output('radius-confirm', 'displayed'),
    Output('radius-confirm', 'message'),
    Input('radius-go', 'n_clicks'),
    prevent_initial_call=True
)
def ask_go_all(n):
    if not targets:
        return False, ''
    heights = sorted({t[3] for t in targets.values() if t[3] is not None})
    return True, (f"Send {len(targets)} vehicles ({', '.join(map(str, sorted(targets)))}) to their spots on the "
                  f"{radius:g} m circle?" + (f" Things that fly go at {heights[0]:g} m." if heights else ''))


@callback(
    addon.MESSAGE,
    Input('radius-confirm', 'submit_n_clicks'),
    prevent_initial_call=True
)
def go_all(n):
    if not n or not targets:
        return dash.no_update
    return 'Radius: ' + '; '.join(addon.goto(sysid, lat, lon, alt, yaw)
                                  for sysid, (lat, lon, yaw, alt) in sorted(targets.items()))


@callback(
    addon.MESSAGE,
    addon.row_buttons('radius-go'),
    prevent_initial_call=True
)
def go_one(clicks):
    sysid = addon.clicked()
    if sysid is None or sysid not in targets:
        return dash.no_update
    lat, lon, yaw, alt = targets[sysid]
    return 'Radius: ' + addon.goto(sysid, lat, lon, alt, yaw)


# --- its column on the board ---------------------------------------------------------------------------
def shape(sysid, c):
    return targets.get(sysid)       # its Go button turns on and off, and its tooltip gives the height


def go_title(sysid):
    t = targets.get(sysid)
    if t is None:
        return 'No target: Set targets first'
    return 'To its spot on the circle' + (f', {t[3]:g} m above home' if t[3] is not None else '')


def column(sysid, c):
    return [
        addon.row_button(sysid, 'radius-go', 'Go', disabled=sysid not in targets,
                         title=go_title(sysid)),
        addon.value(sysid, 'radius-dist'),
        html.Div([addon.value(sysid, 'radius-arr', className='light radius-arr'), html.Span('Arrived')],
                 className='radius-line'),
    ]


def values(sysid, c):
    t = targets.get(sysid)
    if t is None:
        return {'radius-dist': {'text': 'No target', 'title': ''},
                'radius-arr': {'on': 'unknown', 'title': 'No target'}}
    if c is None or c.lat is None:
        return {'radius-dist': {'text': 'Tgt ? m', 'title': 'Its position is unknown'},
                'radius-arr': {'on': 'unknown', 'title': 'Its position is unknown'}}
    d = addon.distance(c.lat, c.lon, t[0], t[1])
    there = d < ARRIVED_M
    return {'radius-dist': {'text': f'Tgt {d:.1f} m', 'title': f'{d:.1f} m (across the ground) to its spot'},
            'radius-arr': {'on': 'on' if there else 'off',
                           'title': f'Within {ARRIVED_M:g} m of its spot' if there else 'Not there yet'}}


# --- the map ---------------------------------------------------------------------------------------------
def map_layer(show_hidden):
    if not targets:
        return []
    out = [addon.circle('radius', centre, radius, colour='#666')]
    for sysid, (lat, lon, yaw, alt) in sorted(targets.items()):
        c = addon.contact(sysid)
        kind = c.kind if c is not None else 'vehicle'
        if alt is not None:
            tip = f'{kind} {sysid} target: HEIGHT {alt:g} m above home' + (f', facing {yaw:.0f} deg' if kind == 'copter' else '')
            out.append(addon.label(f'radius-{sysid}', lat, lon, f'{alt:g} m'))
        else:
            tip = f'{kind} {sysid} target: on the {"water" if kind == "boat" else "ground"}'
        out.append(addon.target_pin(f'radius-{sysid}', lat, lon, sysid, tooltip=tip))
        if c is not None and c.lat is not None and addon.distance(c.lat, c.lon, lat, lon) >= ARRIVED_M:
            out.append(addon.line(f'radius-{sysid}', [[c.lat, c.lon], [lat, lon]], colour=addon.colour(sysid)))
    return out
