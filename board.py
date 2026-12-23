# FleetView
# Copyright (c) 2025-2026 Kieran Wood and The University of Manchester (Aerospace Systems Lab)
# Licensed under the PolyForm Noncommercial License 1.0.0. See LICENSE.
"""
The FlightBoard: one row per vehicle, in groups (fleet_meta.json), then the dormant, then the hidden if shown.

Twice a second the server sends only what changes in each row (heartbeat age, mode, lights, position and so
on: a few hundred bytes a vehicle), and assets/board.js writes those into the rows already on the page. The rows
themselves are sent again only when the board's shape changes: a vehicle joins, leaves, goes dormant, is
identified, or its group, name or hidden state changes. Widths, colours, and which columns show when collapsed,
are in assets/agents_bar.css.
"""
import os
import time

import dash
from dash import ClientsideFunction, Input, Output, State, callback, clientside_callback, html

import addons
from receiver import ACK_SHOW_SECONDS, ACTIONS, COMMANDS, RETURNING, mav
from settings import HERE
from shared import META, receiver

# Vehicle type symbols (assets/ardupilot_vehicle_icons/mono: drawn in the text's colour), by roster kind
KIND_ICONS = {k: f'/assets/ardupilot_vehicle_icons/mono/{k}.svg' for k in ('copter', 'plane', 'vtol', 'rover', 'boat', 'sub', 'gcs')
              if os.path.exists(os.path.join(HERE, 'assets', 'ardupilot_vehicle_icons', 'mono', f'{k}.svg'))}
LIGHTS = (('a', 'Armed'), ('f', 'Airborne'), ('q', 'RTL ON'))      # value key, label


def kind_label(c):
    """What it is, with Q or P for a quadplane hovering or flying as a plane"""
    if c.kind != 'vtol':
        return c.kind or '?'
    state = c.vtol_state
    if state in (mav.MAV_VTOL_STATE_MC, mav.MAV_VTOL_STATE_TRANSITION_TO_MC):
        return 'vtol,Q'
    if state in (mav.MAV_VTOL_STATE_FW, mav.MAV_VTOL_STATE_TRANSITION_TO_FW):
        return 'vtol,P'
    return 'vtol'


def kind_icon(kind):
    """The type's symbol (ground stations too), or an empty space the same size (others, not heard yet)"""
    if kind in KIND_ICONS:
        return html.Img(src=KIND_ICONS[kind], className='kind-icon', alt=kind)
    return html.Span(className='kind-icon')


def _shown(value, fmt, missing='-'):
    return missing if value is None else format(value, fmt)


def _light(value):
    return 'unknown' if value is None else ('on' if value else 'off')


# -----------------------------
# A row's two parts: its shape (rebuilt rarely) and its values (sent twice a second)
# -----------------------------
def row_shape(sysid, c):
    """What decides how the row is built. When any of this changes, the board is sent again."""
    dormant = receiver.roster.state_of(sysid) == 'dormant'
    return (sysid, c.kind, META.name(sysid), META.colour(sysid), META.is_hidden(sysid), dormant,
            bool(META.wrong_type(sysid, c.kind)), addons.row_shape(sysid, c))


def row_values(sysid, c):
    """Everything in the row that changes, as the text and states board.js writes into it"""
    with receiver.lock:
        ack = receiver.last_ack.get(sysid)
    v = c.is_vehicle            # a ground station or the like: no mode, and grey lights
    name, wrong = META.name(sysid), META.wrong_type(sysid, c.kind)
    dormant = receiver.roster.state_of(sysid) == 'dormant'
    label = kind_label(c)
    last_hb = c.age('heartbeat')
    hb = 'never' if last_hb == float('inf') else f'{last_hb:.1f}s'
    recent = ack is not None and (time.time() - ack[2]) <= ACK_SHOW_SECONDS
    alt = c.alt if c.alt is not None else c.alt_msl
    tooltip = '\n'.join(t for t in (f"SYSID {sysid} {name or ''} {label}".replace('  ', ' '), wrong,
                                    'dormant: not heard for a while' if dormant else None,
                                    'hidden in fleet_meta.json' if META.is_hidden(sysid) else None,
                                    META.notes(sysid)) if t)
    values = {
        't': f"{'! ' if wrong else ''}SYSID {sysid} {label}",
        'tt': tooltip,
        # Four lines either way: with a name, it takes the second line and heartbeat and rate share the third
        'h': f'HB: {hb} {c.rate:.1f}/s' if name else f'HB: {hb}' + (' dormant' if dormant else ''),
        'r': None if name else f'Msgs/s: {c.rate:.1f}',
        'm': f"Mode: {(c.mode or '?') if v else '-'}",
        'a': _light(bool(c.armed) if v else None),
        'f': _light(c.airborne if v else None),
        'q': _light(c.mode in RETURNING if v else None),
        # The last command's result, as a little console line: white for done, red for refused
        'c': [f'> {ack[0]}' if recent else '>', bool(not recent or ack[1]),
              (ack[3] if len(ack) > 3 and ack[3] else ack[0]) if recent else 'Last command from FleetView'],
        'la': f"Lat: {_shown(c.lat, '.6f')}",
        'lo': f"Lon: {_shown(c.lon, '.6f')}",
        'al': f"Alt: {_shown(alt, '.1f')}",
        'b': f"Batt: {'?' if c.battery is None else f'{c.battery:.0f}%'}",
        'hb': 'ok' if last_hb < 3.5 else 'late' if last_hb < 9.5 else 'lost',     # the row's colour
    }
    if addons.LOADED:
        values['x'] = addons.row_values(sysid, c)       # the add-ons' columns
    return values


def command_button(sysid, action, kind):
    label = 'Surface' if (action == 'land' and kind == 'sub') else action.upper() if action == 'rtl' else action.capitalize()
    return html.Button(label, id={'type': 'agent-btn', 'index': f'{sysid}-{action}'}, n_clicks=0,
                       disabled=action not in ACTIONS.get(kind, ()), className='cmd-btn')


def build_row(shape, v):
    """
    One vehicle's row: four columns (name, status, position, commands), each with a class, and any add-ons'
    columns before the commands. Each value's element
    has an id, r<sysid>-<key>, so board.js can find it. The colour tab down its left edge is the same as its map
    pin. The notes from fleet_meta.json are only in the SYSID line's tooltip, so they don't pop up as the mouse
    crosses the board.
    """
    sysid, kind, name, colour, hidden, dormant, wrong, _ = shape
    r = f'r{sysid}-'
    if name:
        middle = [html.Div(name, title=name, className='line line-name'),
                  html.Div(v['h'], id=r + 'h', className='line line-hb')]
    else:
        middle = [html.Div(v['h'], id=r + 'h', className='line line-hb'),
                  html.Div(v['r'], id=r + 'r', className='line line-rate')]
    classes = 'agent-row' + (' dormant' if dormant else '') + (' hidden' if hidden else '') + (' wrong' if wrong else '')
    return html.Div(
        id=f'agent-bar-{sysid}',
        className=classes,
        style={'borderLeftColor': colour} if colour else None,
        **{'data-hb': v['hb']},
        children=[
            html.Div([
                html.Div([kind_icon(kind), html.Span(v['t'], id=r + 't')], id=r + 'tt', title=v['tt'],
                         className='line name-title'),
                *middle,
                html.Div(v['m'], id=r + 'm', className='line'),
            ], className='agent-col col-name'),
            html.Div([
                *[html.Div([html.Span(id=r + key, className='light light-' + key, title=label, **{'data-on': v[key]}),
                            html.Span(label, title=label, className='light-label')], className='status-line')
                  for key, label in LIGHTS],
                html.Div(v['c'][0], id=r + 'c', title=v['c'][2], className='cmd-box' + ('' if v['c'][1] else ' bad')),
            ], className='agent-col col-status'),
            html.Div([html.Div(v[key], id=r + key, className='line') for key in ('la', 'lo', 'al', 'b')],
                     className='agent-col col-pos'),
            *(addons.columns(sysid, receiver.roster.get(sysid)) if addons.LOADED else []),
            html.Div([command_button(sysid, action, kind) for action in COMMANDS], className='agent-col col-cmds'),
        ],
    )


def board_sections(show_hidden):
    """The board's vehicles, as lists of system IDs: one per group in fleet_meta.json (in its order), then those
    in none, then the dormant, then the hidden if they're shown. Empty lists left out. Also the number hidden."""
    META.refresh()
    named = {g: [] for g in META.groups}
    rest, dormant, hidden = [], [], []
    for sysid in receiver.on_display():         # ascending SYSID order
        if META.is_hidden(sysid):
            hidden.append(sysid)
        elif receiver.roster.state_of(sysid) == 'dormant':
            dormant.append(sysid)
        else:
            named.get(META.group(sysid), rest).append(sysid)
    sections = [ids for ids in (*named.values(), rest, dormant, hidden if show_hidden else []) if ids]
    return sections, len(hidden)


META_EXAMPLE = """{
  "groups": {
    "Copters": {"colour": "#2e7dd7"},
    "Planes":  {"colour": "orange"}
  },
  "vehicles": {
    "1": {"name": "Hex A",
          "group": "Copters",
          "type": "copter",
          "notes": "Pilot: JS"},
    "2": {"name": "Hex B",
          "group": "Copters"},
    "3": {"name": "Wing",
          "group": "Planes",
          "type": "plane"},
    "10-19": {"group": "Planes"}
  },
  "hide": [254, 255]
}"""


def meta_help():
    """The (i) panel: which file is in use, and how to write one"""
    where = META.path
    if META.loaded:
        status = (f'In use: {where} (details for {len(META.vehicles)} IDs, {len(META.groups)} groups, '
                  f'{len(META.hidden)} IDs hidden).')
    elif os.path.exists(where):
        status = f"{where} is there but couldn't be read: the console says why."
    else:
        status = f'No file in use. FleetView looks for {where}.'
    item = lambda key, text: html.Li([html.Code(key), ' ' + text])
    return [
        html.P(status, className='meta-help-status'),
        html.P(['Copy ', html.Code('fleet_meta.example.json'), ' to ', html.Code('fleet_meta.json'),
                ' next to fleetview.py and edit it. Every part is optional. FleetView reads it again whenever it '
                'changes, so you can edit it while FleetView runs.']),
        html.Pre(META_EXAMPLE),
        html.Ul([
            item('vehicles', 'by system ID, or a range like "10-19" (an ID\'s own entry wins over a range). Each can '
                             'have name, group, colour, type and notes.'),
            item('groups', 'listed on the board in this order, with a line between them; a group\'s colour is '
                           'used by its vehicles that have none of their own.'),
            item('colour', 'the tab on the row and the pin and arrow on the map. A CSS colour name or #rrggbb.'),
            item('type', 'copter, plane, vtol, rover, boat, sub, gcs or other. A vehicle that says it\'s something '
                         'else gets a red edge and a !'),
            item('notes', 'shown when the mouse is over the SYSID line of its row.'),
            item('hide', 'IDs or ranges kept off the board and map, and out of the ALL buttons, until Show hidden '
                         'is pressed.'),
        ]),
        html.P(['Keys starting with ', html.Code('_'), ' are ignored, for your own notes. ',
                html.Code('FLEETVIEW_META'), ' names a different file. More in the README.']),
    ]


# -----------------------------
# Callbacks
# -----------------------------
@callback(
    Output('meta-help-body', 'children'),
    Output('meta-help', 'hidden'),
    Input('meta-help-btn', 'n_clicks'),
    Input('meta-help-close', 'n_clicks'),
    State('meta-help', 'hidden'),
    prevent_initial_call=True
)
def show_meta_help(n_open, n_close, hidden):
    """The (i) by the title opens and closes it; its x closes it. Built when opened, so it says what's in use now."""
    if dash.ctx.triggered_id == 'meta-help-close' or not hidden:
        return dash.no_update, True
    return meta_help(), False


@callback(
    Output('show-hidden', 'data'),
    Input('show-hidden-btn', 'n_clicks'),
    prevent_initial_call=True
)
def toggle_hidden(n):
    return bool(n and n % 2 == 1)


@callback(
    Output('agent-container', 'children'),
    Output('board-shape', 'data'),
    Output('board-values', 'data'),
    Output('show-hidden-btn', 'children'),
    Output('show-hidden-btn', 'title'),
    Input('interval-agents', 'n_intervals'),
    Input('show-hidden', 'data'),
    State('board-shape', 'data'),
)
def update_board(n, show_hidden, shape_on_page):
    """The values every time; the rows too if this page's board has a different shape (or none yet). Each
    page says which shape it has, so several browsers on one FleetView each get what they need."""
    sections, n_hidden = board_sections(show_hidden)
    built = []                  # per section: [(shape, values)]
    for ids in sections:
        rows = []
        for sysid in ids:
            c = receiver.roster.get(sysid)
            if c is not None:
                rows.append((row_shape(sysid, c), row_values(sysid, c)))
        if rows:
            built.append(rows)
    shape = str(hash(repr([bool(show_hidden)] + [[s for s, _ in rows] for rows in built])))
    values = {str(s[0]): v for rows in built for s, v in rows}
    if shape == shape_on_page:
        children = dash.no_update
    else:
        children = []
        for i, rows in enumerate(built):
            if i:
                children.append(html.Div(className='group-gap'))     # a thicker line between groups
            children += [build_row(s, v) for s, v in rows]
    button = f"{'Hide' if show_hidden else 'Show'} hidden ({n_hidden})"
    tip = (f'IDs hidden in {META.path}: {", ".join(map(str, sorted(META.hidden))) or "none"}' if META.loaded else
           f'Nothing is hidden: list IDs under "hide" in {META.path} (see fleet_meta.example.json)')
    return children, shape, values, button, tip


# The values go into the rows in the browser (assets/board.js), with no round trip and no rebuild
clientside_callback(
    ClientsideFunction(namespace='fleetview', function_name='board'),
    Output('board-applied', 'data'),
    Input('board-values', 'data'),
)


@callback(
    Output("agents-bar", "className"),
    Output("toggle-agents", "children"),
    Input("toggle-agents", "n_clicks")
)
def toggle_agents_bar(n):
    if n and n % 2 == 1:
        return "expanded", "⯇⯇⯇"
    return "collapsed", "⯈⯈⯈"
