# FleetView
By Kieran Wood <kieran.wood@manchester.ac.uk>, Aerospace Systems Lab, The University of Manchester.

A live map of every ArduPilot vehicle on a MAVLink stream, in your web browser. It's the companion to [ArduFleet](https://github.com/aerospace-systems-lab/ardufleet): ArduFleet flies the fleet, FleetView shows it. FleetView doesn't need ArduFleet to be running. It is not an official ArduPilot project.

## Running it
**On Windows, double-click `FleetView.bat`.** The first time, it fetches ArduFleet and makes its own Python environment in `.venv`, which needs the internet. Then it opens the map at http://127.0.0.1:8050. The first start also takes about 10 s to draw the map icons. Edit the `CONN`, `TILES`, `FORGET` and `STATUS` lines at the top of the bat to change where the stream comes from and which maps to use.

**From any terminal**, with Python 3.10 or newer (tested on 3.14):

```
git clone --recurse-submodules https://github.com/aerospace-systems-lab/fleetview.git
cd fleetview
pip install -r requirements.txt
python fleetview.py
```

If you cloned without `--recurse-submodules`, run `git submodule update --init` to fetch ArduFleet into `external/ardufleet`.

## Connecting
FleetView reads one MAVLink stream, in any form pymavlink can open. Set it with `FLEETVIEW_CONN` (or `CONN` in the bat):

| Where the stream comes from | Setting |
|---|---|
| A system sending UDP to this computer (many swarm systems and ground stations) | `udpin:0.0.0.0:14550` |
| A TCP server: SITL, a router, the simulator | `tcp:192.168.1.10:5760` |
| A telemetry radio | `COM3,57600` (Linux: `/dev/ttyUSB0,57600`) |

### Sharing one stream with other programs
If FleetView is the only program using the stream, connect it straight there. If ArduFleet or Mission Planner need the same stream, and the source only offers one connection, put [mavp2p](https://github.com/bluenviron/mavp2p) in between. It gives every program its own copy. (Only one program can listen on a UDP port, and many sources accept only one TCP client.)

1. Download mavp2p for your system from the [releases page](https://github.com/bluenviron/mavp2p/releases) (tested with v1.3.4) and unpack it.
2. Start it with the source in and TCP ports out. For a source sending UDP to port 14550 on this computer:
   ```
   mavp2p udps:0.0.0.0:14550 tcps:127.0.0.1:16000 tcps:0.0.0.0:14554
   ```
   For a radio, put `serial:COM3:57600` in place of `udps:0.0.0.0:14550`. For a TCP source, use `tcpc:192.168.1.10:5760`. To merge several streams, list each one.
3. Connect each program to a TCP port mavp2p offers. Several programs can share one TCP port. Here FleetView (`tcp:127.0.0.1:16000`, the default) and ArduFleet (also its default) share 16000, and Mission Planner on another computer uses 14554.

Run only one router per set of vehicles. Two routers that both reach the same vehicles pass messages back and forth in a loop.

The [ardupilot-multi-sim](https://github.com/aerospace-systems-lab/ardupilot-multi-sim) simulator already has a router with TCP ports 14553, 14554 and 14555, so mavp2p isn't needed there. FleetView uses 14553, Mission Planner 14554 and ArduFleet 14555.

## Settings
| Environment variable | Default | What it does |
|---|---|---|
| `FLEETVIEW_CONN` | `tcp:127.0.0.1:16000` | Where the MAVLink stream is: the router, like ArduFleet. For the [ardupilot-multi-sim](https://github.com/aerospace-systems-lab/ardupilot-multi-sim) simulator use `tcp:127.0.0.1:14553` (14554 is for Mission Planner, 14555 for ArduFleet). |
| `FLEETVIEW_TILES` | `tiles` (next to fleetview.py) | A folder of offline tile sets to lay over the online map, one per subfolder, each laid out as `{z}/{x}/{y}.jpg` (or `.png`); or a single set. The **Map** button picks between them. The `tiles` folder is git-ignored: tiles never go in the repo. |
| `FLEETVIEW_HOST` | `127.0.0.1` | Who can open the map. `0.0.0.0` lets other computers on the network see it. There's no password. |
| `FLEETVIEW_FORGET` | empty (keep) | Seconds of silence before a vehicle is dropped from the board. Empty keeps it, tagged dormant. A vehicle that was armed when last heard is never dropped. |
| `FLEETVIEW_STATUS` | `10` | Seconds between status tables in the console window. `0` turns them off. |
| `FLEETVIEW_EVENTS` | empty (new file) | The roster's events file. Empty writes a new `logs/<date>_<time>_roster_events.txt` each run, `off` writes none, and anything else is the file to add to. |
| `FLEETVIEW_ARDUFLEET` | `external/ardufleet` | The ArduFleet folder to take the roster from, for trying a newer ArduFleet. |

FleetView uses MAVLink system ID 253. ArduFleet uses 254, so both can share one router.

## Who's on the board
FleetView keeps its own copy of [ArduFleet's roster](https://github.com/aerospace-systems-lab/ardufleet#using-the-roster-in-your-own-program), on its own connection, so with both running you have two independent views of the fleet. A vehicle appears on the board with its first message of any kind, marked `?` until its heartbeat says what it is; its position, battery and mode fill in as they arrive (shown as `-` until then). After 10 s of silence it's marked dormant and its row turns red, and it stays at its last position on the map unless `FLEETVIEW_FORGET` is set. Ground stations and routers aren't shown on the board, but they're listed in the console's status table. Commands and map targets only go to vehicles heard in the last 10 s.

Each run also leaves a small text file in `logs/`, `<date>_<time>_roster_events.txt`: one line for each vehicle joining, being identified, going dormant, waking or being forgotten, and for the connection going up or down. It's usually a few hundred bytes to a few KB, isn't a telemetry log, and can be ignored or deleted; it's there in case something odd needs explaining. ArduFleet writes the same file, in the same format, in its own log folder, so the two views can be compared line by line.

## The map
The map opens where `assets/defaults.json` says (`lat`, `lon`, `zoom`), and moves once to the first vehicles heard. Untick **Centre on first vehicle**, at the bottom right of the map, to stop that. **Centre view** brings every vehicle back into view at any time.

The map is drawn in layers. At the bottom is the online map from OpenStreetMap; with no internet, only the tiles your browser has already cached show, and the rest is blank. On top goes the offline tile set picked with the **Map** button, at the bottom right. The sets are the subfolders of `tiles/` next to fleetview.py (make it; for example `tiles/Manchester/16/32350/21140.jpg`), or of the folder `FLEETVIEW_TILES` names, and the console lists the ones it found when FleetView starts. Restart FleetView after adding a set. Each press moves to the next set, and then to `online only`. Where the set has no tile, for instance past its edge or beyond its deepest zoom, the online map shows through. The set's tiles are stretched past its deepest zoom, so zooming in further still shows it, only blurred.

Online maps come from OpenStreetMap. Keep the page open only while you need it, and follow their [tile usage policy](https://operations.osmfoundation.org/policies/tiles/).

## The side bar
The side bar on the left lists every vehicle. Press the arrow at its top to expand it with every column, including the command buttons, at the width they need. Collapsed, it shows what fits the screen: on anything 10 % or more wider than HD (2112 px, so QHD and 4K screens), everything but the commands; on an HD screen held landscape, the name and the Armed, Airborne and RTL lights; held portrait, or on a phone or tablet held upright, just the name and mode. On a phone, the expanded rows wrap onto two lines.

## Commands
Each vehicle's row has **Arm**, **Takeoff**, **Goto**, **Hold**, **Land** and **RTL**. The buttons along the top send arm, takeoff, hold, land or RTL to every vehicle heard in the last 10 s, and all but HOLD ALL ask first. Goto is one vehicle at a time. Double-click the map to pick the point, or type it into **GOTO lat** and **GOTO lon** in the panel at the top right (the cross moves when you press Enter or click away). Set **GOTO alt** (metres above home), then press that vehicle's Goto. Its target shows on the map while it's in GUIDED.

Below the status lights, a small dark console line shows the last command's result in a few words, such as `> TKOFF 10m`, `> HOLD GUIDED` or, in red, `> NOT ARMED`. Hover over it for the full text, which the console also prints. A quadplane is shown as `vtol,Q` while hovering and `vtol,P` while flying as a plane.

Each command does what [ArduFleet](https://github.com/aerospace-systems-lab/ardufleet) does for that type of vehicle, with as little as possible between the button and the vehicle's own ArduPilot behaviour, but it's sent once, with no retries. The result shows in the row's status column for 15 s, and in the console.

| | Copter | Quadplane | Plane | Rover, boat | Sub |
|---|---|---|---|---|---|
| Takeoff | GUIDED, then up to the takeoff height (at least 10 m) | as a copter | TAKEOFF mode: climbs out to its own `TKOFF_ALT` and circles | - | - |
| Goto | GUIDED and a position target | GUIDED and DO_REPOSITION | as a quadplane | GUIDED and a position target | - |
| Hold | GUIDED at its current position (LAND if it has no position) | hovering: GUIDED here if `Q_GUIDED_MODE` is 1, else QLAND. Flying as a plane: LOITER | LOITER | rover HOLD, boat LOITER | ALT_HOLD |
| Land | LAND | QLAND | its landing plan, else AUTOLAND | - | SURFACE (the button says Surface) |
| RTL | RTL | RTL (it may switch itself to QRTL) | RTL | RTL | SURFACE |

Arm is a plain arm, in whatever mode the vehicle is in (GUIDED if it refuses because it's still in the mode it landed in). Takeoff needs the vehicle armed, and Goto needs it flying (or, for a rover or boat, armed). Hold does nothing to a vehicle that isn't armed, and on the ground it disarms; if that's refused, it changes nothing.

ArduFleet treats a mode change it didn't make as a pilot taking over. So pressing these while ArduFleet is flying a mission makes it hold every vehicle and stop the mission. That's meant: FleetView's buttons are a way to step in.

FleetView has no camera or gimbal controls. The old FlightBoard ones are in this repository's history, up to commit `cd5db92`.

## Planned
* A settings file, including connection strings for streams that aren't combined by a router.
* Telling quadplanes from planes with no request at all. A quadplane's heartbeat says FIXED_WING unless its `Q_MAV_TYPE` is set (for example 20, VTOL_QUADROTOR), and `EXTENDED_SYS_STATE`, whose VTOL state also tells, isn't streamed unless asked for. So FleetView asks: for that message, and for `Q_ENABLE`, once each and never waiting for the answer. On a stream that can't carry requests back, set `Q_MAV_TYPE` on the quadplanes (and in the simulator's quadplane parameters) so the heartbeat says VTOL; check first that your ground station copes with it.

## Citing
If you use FleetView in research, please cite it: see [CITATION.cff](CITATION.cff), or the "Cite this repository" button on GitHub.

## Licence
Copyright (c) 2025-2026 Kieran Wood <kieran.wood@manchester.ac.uk> and The University of Manchester (Aerospace Systems Lab).

Free for non-commercial use, such as research, teaching and personal projects, under the [PolyForm Noncommercial License 1.0.0](LICENSE). Companies need a separate commercial licence: ask the copyright holders.

FleetView draws its own map icons (`markers.py`). It uses [Dash](https://dash.plotly.com/), [dash-leaflet](https://github.com/emilhe/dash-leaflet) and [pymavlink](https://github.com/ArduPilot/pymavlink), installed separately by pip. Online maps are © OpenStreetMap contributors.
