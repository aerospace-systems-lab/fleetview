# Offline map tiles

Each subfolder here is one tile set, which the **Map** button on the page can lay over the online map. Restart FleetView after adding one.

A set uses the standard web map ("slippy map", XYZ) layout, the same as OpenStreetMap: `<set>/{z}/{x}/{y}.png` (or `.jpg`).

* `z`: zoom level, 0 to 22. At zoom z the world is 2^z by 2^z tiles.
* `x`: column, counted from 0 at 180° west, going east.
* `y`: row, counted from 0 at the top (about 85° north), going south. TMS sets count y from the bottom instead and show in the wrong place: flip them with y = 2^z - 1 - y.
* Each tile is a 256 x 256 pixel image. Tiles that aren't there show the online map through.

`Example_HoughEnd` is a small example: Hough End playing fields, Manchester, zoom 1 to 18, from OpenStreetMap data (© OpenStreetMap contributors, ODbL). For example, `Example_HoughEnd/18/129428/84858.png` is zoom 18, column 129428, row 84858.

Every other set you put here is git-ignored.
