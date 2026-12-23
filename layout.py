# FleetView
# Copyright (c) 2025-2026 Kieran Wood and The University of Manchester (Aerospace Systems Lab)
# Licensed under the PolyForm Noncommercial License 1.0.0. See LICENSE.
"""The page: the ALL buttons along the top, the map with its panels, and the FlightBoard over its left side"""
import dash_leaflet as dl
from dash import dcc, html

import addons
import settings
from receiver import ALT_MAX, ALT_MIN
from tiles import MAPS, map_label, offline_layer, online_layer

# -----------------------------
# Shared styles
# -----------------------------
BTN_STYLE = {
    'height': '40px',
    'padding': '0 16px',
    'fontWeight': 'bold',
    'borderRadius': '8px',          # rounded corners
    'border': '1px solid #ccc',     # soft border
    'backgroundColor': '#f7f7f7',   # light modern background
    'fontFamily': "'Segoe UI', Tahoma, Geneva, Verdana, sans-serif",  # modern font
    'cursor': 'pointer',            # pointer on hover
    'transition': 'all 0.2s ease',  # smooth hover transition
}

INDEX_STRING = '''
<!DOCTYPE html>
<html>
    <head>
        {%metas%}
        <title>{%title%}</title>
        {%favicon%}
        {%css%}
        <style>
            /* Global button hover effect */
            button:hover:enabled {
                background-color: #e0e0e0;
                transform: scale(1.03);
                transition: all 0.2s ease;
            }

            /* Scrollbar styling */
            ::-webkit-scrollbar {
                width: 8px;
                height: 8px;
            }
            ::-webkit-scrollbar-thumb {
                background: rgba(0,0,0,0.2);
                border-radius: 4px;
            }
            ::-webkit-scrollbar-track {
                background: rgba(0,0,0,0.05);
                border-radius: 4px;
            }

            body {
                font-family: 'Segoe UI', Tahoma, Geneva, Verdana, sans-serif;
                margin: 0;
            }
        </style>
    </head>
    <body>
        {%app_entry%}
        <footer>
            {%config%}
            {%scripts%}
            {%renderer%}
        </footer>
    </body>
</html>
'''


def height_box(label, box_id, value):
    return html.Div([
        html.Div(label, style={'fontSize': '11px', 'lineHeight': '12px'}),
        dcc.Input(id=box_id, type='number', value=value, min=ALT_MIN, max=ALT_MAX, step=1,
                  style={'width': '70px', 'height': '24px', 'fontSize': '14px', 'boxSizing': 'border-box'}),
    ], style={'display': 'flex', 'flexDirection': 'column', 'justifyContent': 'center', 'marginRight': '6px'})


def page():
    """The whole page. Rows on the board and markers on the map are filled in by the callbacks."""
    return html.Div([
        # -----------------------------
        # Title, and the lab's logo on the right of the same line
        # -----------------------------
        html.Div([
            html.H1(
                "FleetView",
                style={
                    'fontFamily': "'Segoe UI', Tahoma, Geneva, Verdana, sans-serif",
                    'fontWeight': '600',
                    'margin': '10px 0 10px 0'
                }
            ),
            html.Div([
                html.Img(src='/assets/asl_logo.png', alt='Aerospace Systems Laboratory',
                         title='FleetView: Kieran Wood, Aerospace Systems Lab\nkieran.wood@manchester.ac.uk',
                         style={'height': '40px', 'display': 'block'}),
                html.Div('The University of Manchester',
                         style={'fontSize': '11px', 'color': '#444', 'marginTop': '2px', 'whiteSpace': 'nowrap'}),
            ], style={'display': 'flex', 'flexDirection': 'column', 'alignItems': 'flex-end', 'margin': '6px 0',
                      'marginLeft': 'auto'}),
        ], style={'display': 'flex', 'justifyContent': 'space-between', 'alignItems': 'center', 'flexWrap': 'wrap',
                  'columnGap': '16px'}),

        # -----------------------------
        # Full-width button-output display
        # -----------------------------
        html.Div(
            id="button-output",
            style={
                'width': '100%',
                'boxSizing': 'border-box',
                'minHeight': '42px',
                'padding': '12px',
                'fontWeight': 'normal',
                'backgroundColor': '#f9f9f9',
                'border': '1px solid #ddd',
                'marginBottom': '12px',
                'textAlign': 'left',
                'fontSize': '14px',
                'borderRadius': '8px',
                'fontFamily': "'Segoe UI', Tahoma, Geneva, Verdana, sans-serif"
            }
        ),

        # -----------------------------
        # Buttons for every vehicle at once. Goto is one vehicle at a time, from its own row.
        # -----------------------------
        html.Div(
            [
                html.Button("ARM ALL", id="arm-all", n_clicks=0, style={**BTN_STYLE, 'marginRight': '6px'}),
                html.Button("TAKEOFF ALL", id="takeoff-all", n_clicks=0, style={**BTN_STYLE, 'marginRight': '6px'}),
                height_box("Takeoff alt (m)", 'takeoff-alt', settings.TAKEOFF_ALT_START),
                html.Button("HOLD ALL", id="hold-all", n_clicks=0, style={**BTN_STYLE, 'marginRight': '6px'}),
                html.Button("LAND ALL", id="land-all", n_clicks=0, style={**BTN_STYLE, 'marginRight': '6px'}),
                html.Button("RTL ALL", id="rtl-all", n_clicks=0, style=BTN_STYLE),
                *addons.buttons(),                  # add-ons' own (addons.py), if any

                # Confirm dialogs for ALL buttons (not HOLD: that one should be quick)
                dcc.ConfirmDialog(id='confirm-arm-all', message='Are you sure you want to ARM ALL vehicles?'),
                dcc.ConfirmDialog(id='confirm-takeoff-all'),
                dcc.ConfirmDialog(id='confirm-land-all', message='Are you sure you want to LAND ALL vehicles?'),
                dcc.ConfirmDialog(id='confirm-rtl-all', message='Are you sure you want to RTL ALL vehicles?'),
            ],
            style={'marginBottom': '12px', 'display': 'flex', 'alignItems': 'stretch', 'flexWrap': 'wrap', 'rowGap': '6px'}
        ),

        # -----------------------------
        # Main content: map + agents panel
        # -----------------------------
        html.Div([
            html.Div(
                children=[
                    dl.Map(
                        id='agent-map',
                        center=settings.MAP_START,
                        zoom=settings.MAP_ZOOM,
                        minZoom=1,
                        maxZoom=22,
                        doubleClickZoom=False,      # double-click picks the goto point
                        children=[
                            online_layer(),
                            dl.LayerGroup(id='map-tiles', children=offline_layer(MAPS[0])),  # the Map button swaps it
                            dl.LayerGroup(id='map-markers'),     # vehicles and their goto targets
                            dl.LayerGroup(id='layer-custom'),    # the double-clicked point, topmost
                        ],
                        style={'width': '100%', 'height': '100%'}
                    ),

                    # Floating panel (top-right)
                    html.Div(
                        children=[
                            html.Button("Centre view", id="map-center", n_clicks=0,
                                        style={**BTN_STYLE, 'width': '100%', 'marginBottom': '8px', 'padding': '0 8px'}),
                            # The goto point: a double-click fills in Lat and Lon, and typing in them moves the cross
                            *[html.Div([
                                html.Div(label, style={'fontSize': '12px', 'marginBottom': '2px'}),
                                dcc.Input(id=box_id, type='number', value=value, step='any', debounce=True,
                                          style={'width': '100%', 'height': '30px', 'fontSize': '13px',
                                                 'boxSizing': 'border-box'}, **limits),
                            ], style={'marginBottom': '4px'}) for label, box_id, value, limits in (
                                ('GOTO lat', 'goto-lat', None, {'min': -90, 'max': 90}),
                                ('GOTO lon', 'goto-lon', None, {'min': -180, 'max': 180}),
                                ('GOTO alt (m)', 'goto-alt', settings.GOTO_ALT_START, {'min': ALT_MIN, 'max': ALT_MAX}),
                            )],
                            html.Div(id='goto-text', children='Double-click the map, or type a point',
                                     style={'fontSize': '11px', 'marginTop': '2px', 'color': '#555'}),
                            # Below a line: the add-ons' own controls (addons.py), if any
                            *addons.panels(),
                        ],
                        style={
                            'position': 'absolute',   # float above map
                            'top': '10px',
                            'right': '10px',
                            'width': '130px',
                            'backgroundColor': 'rgba(255, 255, 255, 0.95)',
                            'padding': '8px',
                            'borderRadius': '8px',
                            'boxShadow': '0 2px 6px rgba(0,0,0,0.2)',
                            'zIndex': 1000,
                            'display': 'flex',
                            'flexDirection': 'column',
                            'alignItems': 'stretch',
                        }
                    ),

                    # Small options along the bottom (right, above the map credits)
                    html.Div([
                        html.Button(map_label(MAPS[0]), id='map-choice', n_clicks=0,
                                    title='Click for the next offline map over the online one' if len(MAPS) > 1 else
                                          f'No offline maps: put tile sets ({{z}}/{{x}}/{{y}}.jpg) in {settings.TILES}',
                                    style={'fontSize': '12px', 'padding': '1px 8px', 'borderRadius': '4px',
                                           'border': '1px solid #bbb', 'backgroundColor': '#fff', 'cursor': 'pointer',
                                           'maxWidth': '220px', 'overflow': 'hidden', 'textOverflow': 'ellipsis',
                                           'whiteSpace': 'nowrap'}),
                        dcc.Checklist(
                            id='auto-centre',
                            options=[{'label': ' Centre on first vehicle', 'value': 'on'}],
                            value=['on'],
                        ),
                    ], style={'position': 'absolute', 'bottom': '22px', 'right': '10px', 'zIndex': 1000,
                              'fontSize': '12px', 'backgroundColor': 'rgba(255, 255, 255, 0.85)',
                              'padding': '3px 6px', 'borderRadius': '4px', 'display': 'flex', 'alignItems': 'center',
                              'gap': '10px'}),
                ],
                id='map-container',
                style={'position': 'relative', 'width': '100%', 'height': '100%'}
            ),

            # AGENTS BAR overlay
            html.Div(
                [
                    html.Div([
                        html.Span([
                            html.Span('FlightBoard', className='board-title'),
                            html.Button('i', id='meta-help-btn', n_clicks=0, className='info-btn',
                                        title='Naming, grouping, colouring and hiding vehicles (fleet_meta.json)'),
                        ], className='board-title-group'),
                        html.Button('Show hidden', id='show-hidden-btn', n_clicks=0, className='board-small-btn'),
                    ], className='board-head'),
                    html.Div([                          # opened by the (i): board.py, show_meta_help
                        html.Div([html.B('Fleet details'),
                                  html.Button('×', id='meta-help-close', n_clicks=0, className='info-close',
                                              title='Close')], className='meta-help-head'),
                        html.Div(id='meta-help-body'),
                    ], id='meta-help', className='meta-help', hidden=True),
                    html.Button("⯈⯈⯈", id="toggle-agents", className="toggle-btn", title='More or fewer columns'),
                    html.Div(id='agent-container', children=[])    # one row per vehicle, rebuilt twice a second
                ],
                id='agents-bar',
                className='collapsed'  # start collapsed
            )
        ], style={
            'position': 'relative',
            'flex': '1 1 auto',     # the rest of the screen below the buttons, so the page never scrolls
            'minHeight': 0,
            'width': '100%',
            'display': 'flex',
            'flexDirection': 'row'
        }),

        dcc.Interval(id='interval-agents', interval=500, n_intervals=0),  # the board's values (and rows, if changed)
        dcc.Interval(id='interval-map', interval=500, n_intervals=0),     # map markers
        dcc.Interval(id='interval-centre', interval=500, n_intervals=0),  # until the once-off centring is done
        dcc.Store(id='board-shape'),                # which board this page has (board.py)
        dcc.Store(id='board-values'),               # the board's values, written into its rows by board.js
        dcc.Store(id='board-applied'),              # board.js's (unused) output
        dcc.Store(id='map-data'),                   # the map's markers and headings, for map.js
        dcc.Store(id='goto-point'),                 # [lat, lon] of the last double-click
        dcc.Store(id='auto-centred', data=False),   # the once-off "centre on first vehicle" has happened
        dcc.Store(id='show-hidden', data=False),    # show the IDs fleet_meta.json hides
    ], style={'height': '100vh', 'display': 'flex', 'flexDirection': 'column', 'boxSizing': 'border-box',
              'padding': '0 8px 8px 8px'})
