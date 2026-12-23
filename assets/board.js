/* FleetView
   Copyright (c) 2025-2026 Kieran Wood and The University of Manchester (Aerospace Systems Lab)
   Licensed under the PolyForm Noncommercial License 1.0.0. See LICENSE.

   Writes the FlightBoard's values (board.py, row_values) into the rows already on the page, twice a second,
   so the rows don't have to be sent and rebuilt each time. A row that isn't on the page yet is skipped: it
   arrives built with the same values. Dash loads this file itself (everything in assets/ is loaded). */
window.dash_clientside = Object.assign({}, window.dash_clientside, {
    fleetview: {
        board: function (values) {
            if (!values) {
                return window.dash_clientside.no_update;
            }
            const text = ['t', 'h', 'r', 'm', 'la', 'lo', 'al', 'b'];
            const lights = ['a', 'f', 'q'];
            for (const [id, v] of Object.entries(values)) {
                const row = document.getElementById('agent-bar-' + id);
                if (!row) {
                    continue;
                }
                const el = (key) => document.getElementById('r' + id + '-' + key);
                if (row.dataset.hb !== v.hb) {
                    row.dataset.hb = v.hb;
                }
                for (const key of text) {
                    const e = el(key);
                    if (e && v[key] !== null && e.textContent !== v[key]) {
                        e.textContent = v[key];
                    }
                }
                const tt = el('tt');
                if (tt && tt.title !== v.tt) {
                    tt.title = v.tt;
                }
                for (const key of lights) {
                    const e = el(key);
                    if (e && e.dataset.on !== v[key]) {
                        e.dataset.on = v[key];
                    }
                }
                const c = el('c');
                if (c) {
                    if (c.textContent !== v.c[0]) {
                        c.textContent = v.c[0];
                    }
                    c.title = v.c[2];
                    c.classList.toggle('bad', !v.c[1]);
                }
            }
            return window.dash_clientside.no_update;
        }
    }
});
