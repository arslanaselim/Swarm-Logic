#!/bin/bash

# Kill previous processes
pkill -f arducopter
pkill -f mavproxy

echo "Starting Swarm (Passthrough Control Mode)..."

# Canberra SITL Location
LAT=-35.363261
LON=149.165230
ALT=584
HDG=353

# Calculate offsets
LON2=$(python3 -c "print(f'{149.165230 + 0.000055:.6f}')")
LON3=$(python3 -c "print(f'{149.165230 + 0.000110:.6f}')")

# Drone 1 (Leader)
gnome-terminal --title="Drone 1 (Leader)" -- bash -c "sim_vehicle.py -v ArduCopter -I 0 --sysid 1 -N --out=udp:127.0.0.1:14540 --console --map; bash" &
sleep 2

# Drone 2 (Follower)
gnome-terminal --title="Drone 2 (Follower)" -- bash -c "sim_vehicle.py -v ArduCopter -I 1 --sysid 2 -N -A \"--home=${LAT},${LON2},${ALT},${HDG}\" --out=udp:127.0.0.1:14541 --console --map; bash" &
sleep 2

# Drone 3 (Spare)
gnome-terminal --title="Drone 3 (Spare)" -- bash -c "sim_vehicle.py -v ArduCopter -I 2 --sysid 3 -N -A \"--home=${LAT},${LON3},${ALT},${HDG}\" --out=udp:127.0.0.1:14542 --console --map; bash" &
