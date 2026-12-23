# FleetView
# Copyright (c) 2025-2026 Kieran Wood and The University of Manchester (Aerospace Systems Lab)
# Licensed under the PolyForm Noncommercial License 1.0.0. See LICENSE.
"""What the command buttons do: each row's own, and the ALL buttons along the top (most ask first)"""
import dash
from dash import ALL, Input, Output, State, callback, ctx

from receiver import ACTIONS, COMMANDS, TAKEOFF_MIN
from shared import META, receiver

# -----------------------------
# One vehicle's buttons
# -----------------------------
@callback(
    Output('button-output', 'children', allow_duplicate=True),
    Input({'type': 'agent-btn', 'index': ALL}, 'n_clicks'),
    State('takeoff-alt', 'value'),
    State('goto-point', 'data'),
    State('goto-alt', 'value'),
    prevent_initial_call=True
)
def vehicle_button(n_clicks, takeoff_alt, goto_point, goto_alt):
    # The board's rows are rebuilt when a vehicle joins, leaves or changes, which also fires this callback with
    # fresh buttons (n_clicks = 0). Only act on the button that was actually clicked.
    btn_id = ctx.triggered_id
    if not btn_id or not ctx.triggered or not ctx.triggered[0]['value']:
        return dash.no_update
    sysid, action = btn_id['index'].split('-')
    if not sysid.isdigit() or action not in COMMANDS:
        return dash.no_update
    return receiver.command(int(sysid), action, takeoff_alt=takeoff_alt, goto=goto_point, goto_alt=goto_alt)


# -----------------------------
# ALL buttons, the risky ones after a confirmation
# -----------------------------
@callback(
    Output('confirm-arm-all', 'displayed'),
    Input('arm-all', 'n_clicks'),
    prevent_initial_call=True
)
def show_arm_all_confirm(n):
    return True

@callback(
    Output('confirm-takeoff-all', 'displayed'),
    Output('confirm-takeoff-all', 'message'),
    Input('takeoff-all', 'n_clicks'),
    State('takeoff-alt', 'value'),
    prevent_initial_call=True
)
def show_takeoff_all_confirm(n, takeoff_alt):
    #Show the altitude in the dialog so it can be checked before confirming
    return True, (f'Are you sure you want to TAKEOFF ALL vehicles to {takeoff_alt} m above take-off? '
                  f'(Copters and VTOLs climb at least {TAKEOFF_MIN["copter"]} m. Planes climb to their own TKOFF_ALT.)')

@callback(
    Output('confirm-land-all', 'displayed'),
    Input('land-all', 'n_clicks'),
    prevent_initial_call=True
)
def show_land_all_confirm(n):
    return True

@callback(
    Output('confirm-rtl-all', 'displayed'),
    Input('rtl-all', 'n_clicks'),
    prevent_initial_call=True
)
def show_rtl_all_confirm(n):
    return True


@callback(
    Output('button-output', 'children'),
    Input('confirm-arm-all', 'submit_n_clicks'),
    Input('confirm-takeoff-all', 'submit_n_clicks'),
    Input('hold-all', 'n_clicks'),
    Input('confirm-land-all', 'submit_n_clicks'),
    Input('confirm-rtl-all', 'submit_n_clicks'),
    State('takeoff-alt', 'value'),
    prevent_initial_call=True
)
def handle_all_buttons(n_arm, n_takeoff, n_hold, n_land, n_rtl, takeoff_alt):
    action = {'confirm-arm-all': 'arm', 'confirm-takeoff-all': 'takeoff', 'hold-all': 'hold',
              'confirm-land-all': 'land', 'confirm-rtl-all': 'rtl'}.get(ctx.triggered_id)
    if action is None or not ctx.triggered[0]['value']:
        return dash.no_update
    return send_command_all(action, takeoff_alt)


def send_command_all(action, takeoff_alt=None):
    """One command to every vehicle that has it. Returns a line for the page."""
    sent, skipped, hidden = [], [], []
    for sysid in receiver.commandable():
        c = receiver.roster.get(sysid)
        if c is None:
            continue
        if META.is_hidden(sysid):           # not on the board, so not in ALL
            hidden.append(f'{c.kind} {sysid}')
        elif action in ACTIONS.get(c.kind, ()):
            receiver.command(sysid, action, takeoff_alt=takeoff_alt)
            sent.append(f'{c.kind} {sysid}')
        else:
            skipped.append(f'{c.kind} {sysid}')
    if not sent and not skipped and not hidden:
        return f'{action.upper()} ALL: no vehicles heard in the last few seconds'
    return (f"{action.upper()} ALL sent to {', '.join(sent) or 'none'}"
            + (f" (not for {', '.join(skipped)})" if skipped else '')
            + (f" (hidden, not sent: {', '.join(hidden)})" if hidden else ''))
