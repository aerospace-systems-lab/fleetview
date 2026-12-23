# FleetView
# Copyright (c) 2025-2026 Kieran Wood and The University of Manchester (Aerospace Systems Lab)
# Licensed under the PolyForm Noncommercial License 1.0.0. See LICENSE.
"""
The map: each vehicle's pin and heading arrow in its colour, goto targets, the goto point picked by double-click
or typed in, centring, and the Map button that picks the offline tile set
"""
import dash
import dash_leaflet as dl
from dash import ClientsideFunction, Input, Output, State, callback, clientside_callback

import addons
from board import _shown
from icons import ARROW_SIZE, arrow_url, pin_url
from receiver import FLYING
from shared import META, receiver
from tiles import MAPS, map_label, offline_layer


def shown_on_map(show_hidden):
    return [sysid for sysid in receiver.on_display() if show_hidden or not META.is_hidden(sysid)]


def fleet_view():
    """A viewport showing every vehicle with a position, or None if none has one"""
    placed = [receiver.roster.get(sysid) for sysid in shown_on_map(False)]
    lats = [c.lat for c in placed if c is not None and c.lat is not None]
    lons = [c.lon for c in placed if c is not None and c.lat is not None]
    if not lats:
        return None
    centre = [sum(lats) / len(lats), sum(lons) / len(lons)]
    if len(lats) == 1:
        return {'center': centre}                       # one vehicle: keep the zoom
    span = max(max(lats) - min(lats), max(lons) - min(lons))
    zoom = next((z for limit, z in ((0.0005, 19), (0.001, 18), (0.005, 17), (0.01, 16), (0.02, 15),
                                    (0.05, 14), (0.1, 13)) if span < limit), 11)
    return {'center': centre, 'zoom': zoom}


@callback(
    Output('map-tiles', 'children'),
    Output('map-choice', 'children'),
    Input('map-choice', 'n_clicks'),
    prevent_initial_call=True
)
def next_map(n_clicks):
    """Each click: the next offline tile set over the online map, then the online map alone"""
    if len(MAPS) < 2:
        return dash.no_update, dash.no_update
    name = MAPS[(n_clicks or 0) % len(MAPS)]
    return offline_layer(name), map_label(name)


@callback(
    Output('agent-map', 'viewport'),
    Input('map-center', 'n_clicks'),
    prevent_initial_call=True
)
def center_map_on_agents(n_clicks):
    return fleet_view() or dash.no_update


@callback(
    Output('agent-map', 'viewport', allow_duplicate=True),
    Output('auto-centred', 'data'),
    Output('interval-centre', 'disabled'),
    Input('interval-centre', 'n_intervals'),
    Input('auto-centre', 'value'),
    State('auto-centred', 'data'),
    prevent_initial_call=True
)
def centre_on_first_vehicle(n, on, done):
    """Once, when the page opens: move from the default place to the first vehicles heard. Its timer stops once
    that's done, or while the box is unticked (ticking it again starts it, if it hasn't happened yet)."""
    if done or not on:
        return dash.no_update, dash.no_update, True
    view = fleet_view()
    if view is None:
        return dash.no_update, dash.no_update, False
    return view, True, True


# -----------------------------
# Vehicles and goto targets on the map
# -----------------------------
@callback(
    Output('map-data', 'data'),
    Input('interval-map', 'n_intervals'),
    State('show-hidden', 'data'),
)
def update_map_markers(n, show_hidden):
    """Each vehicle's pin and arrow (in a fixed order, each with its own id, so a marker is moved rather than
    made again), then the goto targets. And the headings, which map.js turns the arrows to as they move."""
    markers, targets, headings = [], [], {}
    for sysid in shown_on_map(show_hidden):
        c = receiver.roster.get(sysid)
        if c is None or c.lat is None:
            continue
        lat, lon = c.lat, c.lon
        _alt = c.alt if c.alt is not None else c.alt_msl
        heading = c.heading or 0
        dormant = receiver.roster.state_of(sysid) == 'dormant'
        colour = META.colour(sysid)             # the same as the tab on its bar
        name = META.name(sysid)
        opacity = 0.45 if dormant else 1.0
        markers.append(
            dl.Marker(
                id=f'pin-{sysid}',
                position=[lat, lon],
                children=dl.Tooltip(f"SYSID: {sysid}{' ' + name if name else ''} {c.kind or '?'}"
                                    f"{' (dormant)' if dormant else ''}, Alt: {_shown(_alt, '.1f')}"),
                icon={
                    "iconUrl": pin_url(colour, sysid),
                    "iconSize": [48, 48],
                    "iconAnchor": [24, 48],
                },
                opacity=opacity,
                zIndexOffset=1000
            )
        )

        # Arrow along its heading, a lighter shade of its colour. The marker's picture never changes (an arrow
        # pointing north, its base at the centre): map.js turns it to the heading, which comes with the
        # positions, so it turns as it moves with nothing to load. It ignores the mouse, so a double-click near
        # a vehicle still reaches the map.
        headings[sysid] = round(heading, 1)
        markers.append(
            dl.DivMarker(
                id=f'arrow-{sysid}',
                position=[lat, lon],
                iconOptions={
                    'html': f'<img id="hdg-{sysid}" class="hdg-arrow" src="{arrow_url(colour)}" alt="">',
                    'className': 'hdg-icon',
                    'iconSize': [ARROW_SIZE, ARROW_SIZE],
                    'iconAnchor': [ARROW_SIZE / 2, ARROW_SIZE / 2],
                },
                opacity=opacity,
                interactive=False,
                zIndexOffset=999  # below drone marker
            )
        )

        # Where its last goto from FleetView is taking it, while it's still in GUIDED
        with receiver.lock:
            target = receiver.targets.get(sysid)
        if target and c.mode == 'GUIDED':
            t_lat, t_lon, t_alt = target
            targets.append(
                dl.Marker(
                    id=f'target-{sysid}',
                    position=[t_lat, t_lon],
                    children=dl.Tooltip(f"SYSID {sysid} goto" + (f", Alt {t_alt:g}" if c.kind in FLYING else '')),
                    icon={"iconUrl": f"/assets/redNumberMarkers/number_{sysid}.png",
                          "iconSize": [40, 40], "iconAnchor": [20, 40]},
                    zIndexOffset=500
                )
            )
    return {'markers': markers + targets + addons.map_layers(show_hidden), 'headings': headings}


# The markers go to the map through the browser (assets/map.js), which keeps the headings and turns each
# arrow in the same frame that Leaflet moves it
clientside_callback(
    ClientsideFunction(namespace='fleetview', function_name='markers'),
    Output('map-markers', 'children'),
    Input('map-data', 'data'),
)


@callback(
    Output('goto-lat', 'value'),
    Output('goto-lon', 'value'),
    Input('agent-map', 'n_dblclicks'),
    State('agent-map', 'dblclickData'),
    prevent_initial_call=True
)
def pick_goto_point(n_dblclicks, dblclickData):
    """A double-click fills in the boxes; the boxes then place the cross (below)"""
    if n_dblclicks is None or dblclickData is None:
        return dash.no_update, dash.no_update
    return round(dblclickData['latlng']['lat'], 7), round(dblclickData['latlng']['lng'], 7)


@callback(
    Output('layer-custom', 'children'),
    Output('goto-point', 'data'),
    Output('goto-text', 'children'),
    Input('goto-lat', 'value'),
    Input('goto-lon', 'value'),
    prevent_initial_call=True
)
def place_goto_point(lat, lon):
    """The goto point is whatever the Lat and Lon boxes say"""
    if lat is None or lon is None:
        return [], None, 'Double-click the map, or type a point'
    if not (-90 <= lat <= 90 and -180 <= lon <= 180):
        return [], None, 'Not a place on Earth'
    marker = dl.Marker(
        position=[lat, lon],
        icon={"iconUrl": "/assets/cross.png", "iconSize": [48, 48], "iconAnchor": [24, 24]},
        children=dl.Tooltip(f"Goto point {lat:.6f}, {lon:.6f}")
    )
    return [marker], [lat, lon], 'Goto point set'
