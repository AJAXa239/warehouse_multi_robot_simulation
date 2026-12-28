#!/usr/bin/env bash
set -e
source /opt/ros/jazzy/setup.bash
cd ~/warehouse_ws/scripts
python3 go_to_station.py load
python3 dock.py
python3 load_shoebox.py
python3 go_to_station.py unload
python3 dock.py unload
python3 unload_shoebox.py
