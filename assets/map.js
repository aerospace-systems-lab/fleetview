/* FleetView
   Copyright (c) 2025-2026 Kieran Wood and The University of Manchester (Aerospace Systems Lab)
   Licensed under the PolyForm Noncommercial License 1.0.0. See LICENSE.

   Turns each vehicle's heading arrow. An arrow is one picture per colour, pointing north with its base at the
   centre (map_view.py), turned here with CSS, so there's never a new picture to wait for. The headings come
   with the markers (map_view.py, update_map_markers); they're kept here, and each arrow is turned the moment
   Leaflet moves it (a MutationObserver runs before the browser paints), so the move and the turn show in the
   same frame. An arrow that turns without moving is turned just after. Dash loads this file itself. */
(function () {
    let headings = {};
    let watching = null;

    function turn(img) {
        const deg = headings[img.id.slice(4)];            // id is hdg-<sysid>
        if (deg === undefined) {
            return;
        }
        const t = 'rotate(' + deg + 'deg)';
        if (img.style.transform !== t) {
            img.style.transform = t;
        }
    }

    function turnAll() {
        document.querySelectorAll('img.hdg-arrow').forEach(turn);
    }

    function watch() {
        const pane = document.querySelector('#agent-map .leaflet-marker-pane');
        if (!pane || pane === watching) {
            return;
        }
        watching = pane;
        new MutationObserver(function (changes) {
            for (const c of changes) {
                if (c.type === 'attributes') {
                    if (c.target.classList.contains('hdg-icon') && c.target.firstElementChild) {
                        turn(c.target.firstElementChild);       // moved: turn it now, before the paint
                    }
                } else {
                    c.addedNodes.forEach(function (n) {
                        if (n.querySelectorAll) {
                            n.querySelectorAll('img.hdg-arrow').forEach(turn);    // a new arrow
                        }
                    });
                }
            }
        }).observe(pane, {subtree: true, childList: true, attributes: true, attributeFilter: ['style']});
    }

    window.dash_clientside = window.dash_clientside || {};
    window.dash_clientside.fleetview = Object.assign({}, window.dash_clientside.fleetview, {
        markers: function (data) {
            if (!data) {
                return window.dash_clientside.no_update;
            }
            headings = data.headings || {};
            watch();
            setTimeout(turnAll, 50);
            return data.markers;
        }
    });
})();
