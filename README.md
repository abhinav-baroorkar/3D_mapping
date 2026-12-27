# 3D Room Mapping — RoboSense Helios 32 (H32F70)

Build a 3D point-cloud map of a room with a stationary RoboSense Helios 32 (H32F70) LiDAR. This ROS 2 Jazzy workspace receives scans over Ethernet, accumulates them into a voxel-averaged map, and exports PCD and PLY files with XYZ and intensity data.

## Overview

The RoboSense driver streams LiDAR scans to the room mapper, which publishes an accumulated map on `/room_map` for visualization in RViz or Foxglove. The mapper can save point clouds to disk or reset the map. Voxel size and range are configurable; the default voxel size is 2 cm.

The workflow assumes a stationary sensor. For fuller coverage, capture from multiple positions and register the saved clouds. See [Known limitations](#known-limitations).

## Getting started

Follow the hardware and network setup below, then clone and build the workspace, run the mapping launch file, and save the map. Configuration and troubleshooting notes follow the setup guide.

## Packages

| Package | Purpose |
|---|---|
| `rslidar_sdk` + `rslidar_msg` | Official RoboSense driver (git submodules) |
| `room_mapper` | Accumulates scans into a voxel-averaged map, publishes `/room_map`, save/reset services |

## Prerequisites

- Ubuntu 24.04 with ROS 2 Jazzy (`ros-jazzy-desktop`, includes RViz)
- Build deps:

```bash
sudo apt install libyaml-cpp-dev libpcl-dev ros-jazzy-pcl-conversions libpcap-dev
```

> `libpcap-dev` is only needed for .pcap replay. If you can't install it,
> build with the `DISABLE_PCAP_PARSE` flags shown below (live capture is
> unaffected).

## 1. Hardware setup

```
LiDAR sensor ──waterproof cable──> RoboSense interface box
                                      ├── DC barrel jack <── 12 V, ≥2 A supply
                                      └── RJ45 Ethernet  <── laptop/host NIC
```

Power the interface box (12 V, ≥2 A — an 18 W adapter is borderline for motor
spin-up). You should hear/feel the sensor motor spinning steadily.

Factory network defaults: LiDAR at `192.168.1.200`, sends UDP to
`192.168.1.102` — MSOP (points) on port **6699**, DIFOP (device info) on
port **7788**.

## 2. Network setup

Give the wired NIC the static IP `192.168.1.102/24`. With NetworkManager
(replace the connection name with yours from `nmcli con show` — it's often
"Wired connection 1"):

```bash
nmcli con show                       # find your wired connection name
nmcli con mod "Wired connection 1" ipv4.method manual ipv4.addresses 192.168.1.102/24
nmcli con up "Wired connection 1"
```

Verify the sensor is reachable and streaming:

```bash
ping -c 3 192.168.1.200              # should answer in <1 ms
timeout 5 python3 - <<'EOF'
import socket
s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
s.settimeout(3); s.bind(('', 6699))
print('OK -', len(s.recvfrom(2048)[0]), 'byte MSOP packet received')
EOF
```

Expect `OK - 1248 byte MSOP packet received`. If not, check the cable, power,
and that no firewall blocks UDP 6699/7788 (`sudo ufw allow 6699/udp 7788/udp`).

## 3. Clone & build

```bash
git clone --recurse-submodules https://github.com/abhinav-baroorkar/3D_mapping.git
cd 3D_mapping
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release
```

(Cloned without `--recurse-submodules`? Run `git submodule update --init --recursive`.)

Without `libpcap-dev`, build instead with:

```bash
colcon build --symlink-install --cmake-args -DDISABLE_PCAP_PARSE=ON \
  -DCMAKE_BUILD_TYPE=Release "-DCMAKE_CXX_FLAGS=-DDISABLE_PCAP_PARSE"
```

## 4. Run

Source the workspace and launch the driver, accumulator, and RViz with default settings:

```bash
source install/setup.bash
ros2 launch room_mapper mapping.launch.py
```

For a headless run, use this launch command instead:

```bash
ros2 launch room_mapper mapping.launch.py use_rviz:=false
```

To change the voxel size and maximum range, for example:

```bash
ros2 launch room_mapper mapping.launch.py leaf_size:=0.01 max_range:=15.0
```

RViz opens with two displays (fixed frame `rslidar`):
- **LiveScan** — `/rslidar_points`, raw scans (~44k pts/frame @ 10 Hz, XYZI)
- **RoomMap** — `/room_map`, accumulated map, republished every 2 s

The accumulator logs progress every 50 frames. The map typically saturates
(voxel count stops growing) within 30–60 s for a stationary sensor.

## 5. Save the map

In a sourced terminal, save the accumulated map. The service writes `room_map_<stamp>.pcd` and `room_map_<stamp>.ply` to the configured `save_dir`:

```bash
ros2 service call /save_map std_srvs/srv/Trigger
```

To clear the accumulated map and start over, call the reset service:

```bash
ros2 service call /reset_map std_srvs/srv/Trigger
```

View saved maps with `pcl_viewer <file>.pcd`, CloudCompare, or MeshLab.

## Configuration

Driver config (ports, lidar type, range limits) lives in
[`src/room_mapper/config/helios32.yaml`](src/room_mapper/config/helios32.yaml)
— the launch file passes it to the driver node.

`cloud_accumulator` parameters (settable as launch args or node params):

| Param | Default | Meaning |
|---|---|---|
| `leaf_size` | 0.02 | Voxel size in m; points in a voxel are averaged (denoises over time) |
| `min_range` / `max_range` | 0.3 / 30.0 | Radial crop around the sensor (m) |
| `publish_period` | 2.0 | `/room_map` republish interval (s) |
| `save_dir` | `~/Robotics/3d_mapping_ws/maps` | Output directory for saved maps |

## Foxglove (optional)

```bash
sudo apt install ros-jazzy-foxglove-bridge
ros2 launch foxglove_bridge foxglove_bridge_launch.xml
```

Connect Foxglove Studio to `ws://localhost:8765`; add a 3D panel for
`/room_map` (set durability to *transient local*) and `/rslidar_points`.

## Troubleshooting

| Symptom | Fix |
|---|---|
| No points in RViz, driver silent | Re-check §2: ping the sensor, confirm UDP packets arrive, firewall open |
| `ros2 topic hz /rslidar_points` shows ~1 Hz instead of 10 Hz | Your subscriber is best-effort. These ~700 KB messages are fragmented by DDS and best-effort drops most of them — subscribe **reliable** (RViz: set Reliability Policy to Reliable) |
| Driver prints packet-type errors | Wrong `lidar_type` — must be `RSHELIOS` for the Helios 32 |
| Map looks noisy/sparse far away | Lower `max_range`, or let it accumulate longer (voxels average over time) |
| Build fails on `pcap.h` | Install `libpcap-dev` or use the `DISABLE_PCAP_PARSE` build line in §3 |

## Known limitations

- Single fixed viewpoint: occlusion shadows behind furniture; ~2.2° vertical
  beam spacing shows as striping on surfaces beyond ~4 m.
- For fuller coverage, capture from 2–3 sensor positions and register the
  saved clouds (e.g. ICP in CloudCompare).
