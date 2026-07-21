# 3D Room Mapping — RoboSense Helios 32 (H32F70)

ROS 2 Jazzy workspace that reads the Helios 32 over Ethernet and builds a dense
3D point-cloud map of the room from a stationary sensor.

## Packages

| Package | Purpose |
|---|---|
| `rslidar_sdk` + `rslidar_msg` | Official RoboSense driver (vendored, built with `DISABLE_PCAP_PARSE` since libpcap-dev is not installed) |
| `room_mapper` | Accumulates scans into a voxel-averaged map, publishes `/room_map`, save/reset services |

## Network setup

The LiDAR is at `192.168.1.200`, streaming MSOP on UDP 6699 and DIFOP on 7788.
The wired NIC (`enp130s0`, NetworkManager connection "Wired connection 1") is
configured with static IP `192.168.1.102/24`. If it ever reverts to DHCP:

```bash
nmcli con mod "Wired connection 1" ipv4.method manual ipv4.addresses 192.168.1.102/24
nmcli con up "Wired connection 1"
```

## Build

```bash
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --cmake-args -DDISABLE_PCAP_PARSE=ON \
  -DCMAKE_BUILD_TYPE=Release "-DCMAKE_CXX_FLAGS=-DDISABLE_PCAP_PARSE"
```

## Run

```bash
source install/setup.bash
ros2 launch room_mapper mapping.launch.py            # driver + accumulator + RViz
ros2 launch room_mapper mapping.launch.py use_rviz:=false
ros2 launch room_mapper mapping.launch.py leaf_size:=0.01 max_range:=15.0
```

Topics:
- `/rslidar_points` — live scans (~44k pts/frame @ 10 Hz, XYZI, frame `rslidar`)
- `/room_map` — accumulated voxel map, republished every 2 s (transient local)

## Save / reset the map

```bash
ros2 service call /save_map  std_srvs/srv/Trigger   # writes maps/room_map_<stamp>.pcd + .ply
ros2 service call /reset_map std_srvs/srv/Trigger   # clears accumulation
```

Maps are written to `maps/` in this workspace. View a saved map with
`pcl_viewer <file>.pcd`, CloudCompare, or MeshLab (`.ply`).

## Foxglove (optional)

`ros-jazzy-foxglove-bridge` is not installed yet. Once installed
(`sudo apt install ros-jazzy-foxglove-bridge`):

```bash
ros2 launch foxglove_bridge foxglove_bridge_launch.xml
```

then connect Foxglove Studio to `ws://localhost:8765` and add a 3D panel for
`/room_map` (set its durability to transient local) and `/rslidar_points`.

## Tuning (`cloud_accumulator` parameters)

| Param | Default | Meaning |
|---|---|---|
| `leaf_size` | 0.02 | Voxel size in m; points in a voxel are averaged (denoises over time) |
| `min_range` / `max_range` | 0.3 / 30.0 | Radial crop around the sensor |
| `publish_period` | 2.0 | `/room_map` republish interval (s) |
| `save_dir` | `~/Robotics/3d_mapping_ws/maps` | Output directory for saved maps |
