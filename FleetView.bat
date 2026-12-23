@echo off
rem Copyright (c) 2025-2026 Kieran Wood and The University of Manchester (Aerospace Systems Lab)
rem Licensed under the PolyForm Noncommercial License 1.0.0. See LICENSE.
rem FleetView: double-click to open the live map.
rem Where the MAVLink stream is. In the ardupilot-multi-sim simulator FleetView uses 14553
rem (14554 is Mission Planner's, 14555 ArduFleet's).
set CONN=tcp:127.0.0.1:14553
rem Offline map tiles, laid over the online map: one {z}/{x}/{y}.jpg set, or a folder of such sets
rem (the Map button on the page picks one). Empty: the tiles folder next to FleetView.bat.
set TILES=
rem Seconds of silence before a vehicle is dropped from the board. Empty: keep it, tagged dormant.
set FORGET=
rem Seconds between status tables in this window. 0: none.
set STATUS=10
rem The roster's small events file (joined, dormant, forgotten...). Empty: a new one in logs\ each run. off: none.
set EVENTS=
rem Add-ons to load from the addons folder, such as radius,proximity. Empty: none, FleetView as it is.
set ADDONS=

cd /d "%~dp0"
title FleetView
if not exist "external\ardufleet\ardufleet" git submodule update --init
".venv\Scripts\python.exe" -c "import dash_leaflet, pymavlink" 2>nul
if errorlevel 1 (
  echo First run: making a Python environment in .venv and installing the requirements. This needs the internet.
  py -3 -m venv .venv 2>nul || python -m venv .venv
  ".venv\Scripts\python.exe" -m pip install --disable-pip-version-check -r requirements.txt
  if errorlevel 1 (
    echo.
    echo Could not install the requirements. Check the internet connection, then try again.
    pause
    exit /b 1
  )
)
set FLEETVIEW_CONN=%CONN%
set FLEETVIEW_TILES=%TILES%
set FLEETVIEW_FORGET=%FORGET%
set FLEETVIEW_STATUS=%STATUS%
set FLEETVIEW_EVENTS=%EVENTS%
set FLEETVIEW_ADDONS=%ADDONS%
".venv\Scripts\python.exe" fleetview.py
pause
