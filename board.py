# FleetView
# Copyright (c) 2025-2026 Kieran Wood and The University of Manchester (Aerospace Systems Lab)
# Licensed under the PolyForm Noncommercial License 1.0.0. See LICENSE.
"""
The FlightBoard: one row per vehicle, in groups (fleet_meta.json), then the dormant, then the hidden if shown.
Rebuilt twice a second. Its widths, and which columns show when collapsed, are in assets/agents_bar.css.
"""
import os
import time

from dash import Input, Output, callback, html

from layout import DISABLED_BTN_STYLE
from receiver import ACK_SHOW_SECONDS, ACTIONS, COMMANDS, RETURNING, mav
from settings import HERE
from shared import META, receiver


def hb_color(last_hb):
    if last_hb < 3.5:
        return '#d4f4dd'  # green
    elif last_hb < 9.5:
        return '#fff4c2'  # amber
    else:
        return '#f4d4d4'  # red

# Command buttons in each row (the grid is in assets/agents_bar.css)

button_style = {
    'width': '100%',
    'height': '100%',
    'fontSize': '13px',
    'padding': '0 2px',
    'borderRadius': '4px'
}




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


# Vehicle type symbols (assets/ardupilot_vehicle_icons/mono: drawn in the text's colour), by roster kind
KIND_ICONS = {k: f'/assets/ardupilot_vehicle_icons/mono/{k}.svg' for k in ('copter', 'plane', 'vtol', 'rover', 'boat', 'sub', 'gcs')
              if os.path.exists(os.path.join(HERE, 'assets', 'ardupilot_vehicle_icons', 'mono', f'{k}.svg'))}


def kind_icon(kind):
    """The type's symbol (ground stations too), or an empty space the same size (others, not heard yet)"""
    if kind in KIND_ICONS:
        return html.Img(src=KIND_ICONS[kind], className='kind-icon', alt=kind)
    return html.Span(className='kind-icon')


def _shown(value, fmt, missing='-'):
    return missing if value is None else format(value, fmt)


def command_button(sysid, action, kind):
    label = 'Surface' if (action == 'land' and kind == 'sub') else action.upper() if action == 'rtl' else action.capitalize()
    usable = action in ACTIONS.get(kind, ())
    return html.Button(label, id={'type': 'agent-btn', 'index': f'{sysid}-{action}'}, n_clicks=0, disabled=not usable,
                       style=button_style if usable else {**button_style, **DISABLED_BTN_STYLE})


def create_agent_bar(sysid, last_hb, gps, batt, msgs, armed, airborne, mode, rtlactive, ack=None,
                     kind=None, state=None, label=None, colour=None, name=None, hidden=False, wrong=None, notes=None):
    """
    One vehicle's row: four columns (name, status, position, commands), each with a class. The widths, and
    which columns show when the side bar is collapsed, are in assets/agents_bar.css, by screen size.
    Values not heard yet are None (gps is lat, lon, alt). colour is the tab down its left edge (the same as
    its map pin), name and notes its name and notes from fleet_meta.json (the notes only in the tooltip of its
    SYSID, so they don't pop up as the mouse crosses the board), wrong a line saying it isn't the type the
    file expects.
    """
    dormant = state == 'dormant'
    hb = 'never' if last_hb == float('inf') else f'{last_hb:.1f}s'
    title = f"{'! ' if wrong else ''}SYSID {sysid} {label or kind or '?'}"
    tooltip = '\n'.join(t for t in (f"SYSID {sysid} {name or ''} {label or kind or '?'}".replace('  ', ' '), wrong,
                                    'dormant: not heard for a while' if dormant else None,
                                    'hidden in fleet_meta.json' if hidden else None, notes) if t)
    if name:        # four lines either way: the name takes the second, heartbeat and rate share the third
        middle = [html.Div(name, title=name, className='line line-name'),
                  html.Div(f"HB: {hb} {msgs:.1f}/s", className='line line-hb')]
    else:
        middle = [html.Div(f"HB: {hb}" + (' dormant' if dormant else ''), className='line line-hb'),
                  html.Div(f"Msgs/s: {msgs:.1f}", className='line line-rate')]
    classes = 'agent-row' + (' dormant' if dormant else '') + (' hidden' if hidden else '') + (' wrong' if wrong else '')
    style = {'backgroundColor': '#e4e4e4' if dormant or hidden else hb_color(last_hb)}
    if colour:
        style['borderLeft'] = f'8px solid {colour}'
    return html.Div(
        id=f"agent-bar-{sysid}",
        className=classes,
        style=style,
        children=[
            html.Div([
                html.Div([kind_icon(kind), title], title=tooltip, className='line name-title'),
                *middle,
                html.Div(f"Mode: {mode or '?'}", className='line'),
            ], className='agent-col col-name'),
            html.Div([
                status_indicator(armed, "Armed"),
                status_indicator(airborne, "Airborne"),
                status_indicator(rtlactive, "RTL ON"),
                ack_indicator(ack),         # result of the last command sent from FleetView
            ], className='agent-col col-status'),
            html.Div([
                html.Div(f"Lat: {_shown(gps[0], '.6f')}", className='line'),
                html.Div(f"Lon: {_shown(gps[1], '.6f')}", className='line'),
                html.Div(f"Alt: {_shown(gps[2], '.1f')}", className='line'),
                html.Div(f"Batt: {'?' if batt is None else f'{batt:.0f}%'}", className='line'),
            ], className='agent-col col-pos'),
            html.Div(
                [command_button(sysid, action, kind) for action in COMMANDS],     # unique IDs for the callback
                className='agent-col col-cmds'),
        ],
    )


def status_square(is_on, label):
    return html.Div(
        title=label,
        style={
            'width': '11px',
            'height': '11px',
            'flex': '0 0 auto',
            'marginBottom': '0',  # remove margin from the circle itself
            'backgroundColor': '#BDBDBD' if is_on is None else ('#4CAF50' if is_on else '#F44336'),
            'border': '1px solid #333',
            'borderRadius': '50%',
            'boxShadow': '0 1px 2px rgba(0,0,0,0.2)',
        }
    )

def ack_indicator(ack):
    """The last command's result, as a little console line so it doesn't read as a status light: white for
    done, red for refused, an empty prompt when nothing recent. The full text is the tooltip."""
    recent = ack is not None and (time.time() - ack[2]) <= ACK_SHOW_SECONDS
    text = f'> {ack[0]}' if recent else '>'
    tooltip = (ack[3] if len(ack) > 3 and ack[3] else ack[0]) if recent else 'Last command from FleetView'
    return html.Div(text, title=tooltip, className='cmd-box', style={
        'fontFamily': "'Courier New', Courier, monospace", 'fontSize': '12px', 'fontWeight': 'bold',
        'color': '#ffffff' if not recent or ack[1] else '#ff7b7b', 'backgroundColor': '#2b2b2b',
        'borderRadius': '3px', 'padding': '1px 4px', 'boxSizing': 'border-box', 'width': '100%',
        'whiteSpace': 'nowrap', 'overflow': 'hidden', 'textOverflow': 'ellipsis', 'marginTop': '0.2vh',
    })

def status_indicator(is_on, label, tooltip=None):
    return html.Div(
        [
            status_square(is_on, tooltip or label),
            html.Span(
                label,
                title=tooltip or label,
                style={
                    'fontSize': '13px',
                    'marginLeft': '5px',
                    'whiteSpace': 'nowrap',
                }
            )
        ],
        style={
            'display': 'flex',
            'alignItems': 'center',
            'marginBottom': '1px'
        }
    )


# -----------------------------
# Callbacks
# -----------------------------
@callback(
    Output('show-hidden', 'data'),
    Input('show-hidden-btn', 'n_clicks'),
    prevent_initial_call=True
)
def toggle_hidden(n):
    return bool(n and n % 2 == 1)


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


@callback(
    Output('agent-container', 'children'),
    Output('show-hidden-btn', 'children'),
    Output('show-hidden-btn', 'title'),
    Input('interval-agents', 'n_intervals'),
    Input('show-hidden', 'data'),
)
def update_dashboard(n, show_hidden):
    sections, n_hidden = board_sections(show_hidden)
    bars = []
    for i, ids in enumerate(sections):
        if i:
            bars.append(html.Div(className='group-gap'))     # a thicker line between groups
        bars += [bar for bar in (vehicle_bar(sysid) for sysid in ids) if bar is not None]
    button = f"{'Hide' if show_hidden else 'Show'} hidden ({n_hidden})"
    tip = (f'IDs hidden in {META.path}: {", ".join(map(str, sorted(META.hidden))) or "none"}' if META.loaded else
           f'Nothing is hidden: list IDs under "hide" in {META.path} (see fleet_meta.example.json)')
    return bars, button, tip


def vehicle_bar(sysid):
    c = receiver.roster.get(sysid)
    if c is None:
        return None
    with receiver.lock:
        ack = receiver.last_ack.get(sysid)
    v = c.is_vehicle            # a ground station or the like: no mode or status lights (grey)
    return create_agent_bar(
        sysid=sysid,
        last_hb=c.age('heartbeat'),
        gps=(c.lat, c.lon, c.alt if c.alt is not None else c.alt_msl),
        batt=c.battery,
        msgs=c.rate,
        armed=bool(c.armed) if v else None,
        airborne=c.airborne if v else None,
        mode=c.mode if v else '-',
        rtlactive=c.mode in RETURNING if v else None,
        ack=ack,
        kind=c.kind,
        label=kind_label(c),
        state=receiver.roster.state_of(sysid),
        colour=META.colour(sysid),
        name=META.name(sysid),
        notes=META.notes(sysid),
        hidden=META.is_hidden(sysid),
        wrong=META.wrong_type(sysid, c.kind),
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
