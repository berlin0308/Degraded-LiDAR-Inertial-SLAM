## Dropped LiDAR Frames Experiment

To test how reduced LiDAR frame rate affects the final output, use the relay script at `/root/ros2_ws/src/SuperOdom/script/drop_lidar_frames.py`.

It subscribes to `/velodyne_points`, drops some frames, and republishes the survivors to `/velodyne_points_dropped`.

Use the alternate config file `/root/ros2_ws/src/SuperOdom/super_odometry/config/vlp_16_dropped.yaml`, which points `super_odometry` at `/velodyne_points_dropped`.

Run SuperOdometry using the following command:

```bash
docker exec --privileged -it superodom-ros2 /bin/bash
source /opt/ros/humble/setup.bash
source /root/ros2_ws/install/setup.bash
ros2 launch super_odometry vlp_16.launch.py config_file:=/root/ros2_ws/src/SuperOdom/super_odometry/config/vlp_16_dropped.yaml
```

Start the LiDAR frame-drop relay in a new bash window:

```bash
docker exec --privileged -it superodom-ros2 /bin/bash
source /opt/ros/humble/setup.bash
source /root/ros2_ws/install/setup.bash
export LIDAR_KEEP_EVERY_N=1
export LIDAR_DROP_PROBABILITY=0.7
python3 /root/ros2_ws/src/SuperOdom/script/drop_lidar_frames.py
```

Interpretation:
- `LIDAR_KEEP_EVERY_N=2` keeps 1 of every 2 scans
- `LIDAR_KEEP_EVERY_N=5` keeps 1 of every 5 scans
- `LIDAR_DROP_PROBABILITY=0.3` adds 30% random dropping on top of the stride rule

Play your ROS2 dataset:

```bash
# launch this in a new bash window
docker exec --privileged -it superodom-ros2 /bin/bash
source /opt/ros/humble/setup.bash
source /root/ros2_ws/install/setup.bash
ros2 bag play /root/data/SuperOdom_demo_datasets/ros2/VLP-16/cave
```

## Run visualization on local machine
### 4. Start The Rerun gRPC Server

Open a new shell on the server:

```bash
docker exec --privileged -it superodom-ros2 /bin/bash
source /opt/ros/humble/setup.bash
source /root/ros2_ws/install/setup.bash
python3 - <<'PY'
import typing, time
if not hasattr(typing, "Self"):
    from typing_extensions import Self as _Self
    typing.Self = _Self

import rerun as rr
print(rr.__file__)
print(getattr(rr, "__version__", "unknown"))

rr.init("semantic_mapping_vis", spawn=False)
addr = rr.serve_grpc(grpc_port=9876)
print("Rerun gRPC server:", addr)

time.sleep(10**9)
PY
```

Keep this shell open.

### 5. Start The Rerun Visualizer

Open another shell on the server:

```bash
docker exec --privileged -it superodom-ros2 /bin/bash
source /opt/ros/humble/setup.bash
source /root/ros2_ws/install/setup.bash
export RERUN_GRPC_URL=rerun+http://127.0.0.1:9876/proxy
export RERUN_SAVE_PATH=/root/data/rerun_runs/vlp16_demo.rrd
cd /root/ros2_ws/src/SuperOdom/script/visualizers
python3 rerun_visualizer.py
```

If it starts correctly, you should see log lines similar to:

- `ROS2 ReRun Visualizer initialized`
- `PointCloud topic: /registered_scan`
- `Odometry topic: /laser_odometry`

## Local Machine

### 6. Install Rerun Viewer

If `rerun` is not installed locally:

```bash
pip install rerun-sdk
```

### 7. Create The SSH Tunnel

On your local machine:

```bash
ssh -L 9877:localhost:9876 nathalie@bacon
```

Keep this SSH session open.

### 8. Start The Local Viewer

On your local machine:

```bash
rerun rerun+http://localhost:9877/proxy
```

Do not use `Add Server Space` for this workflow. That UI expects a Rerun HTTP server/catalog endpoint, not the SDK gRPC log stream exposed by `rr.serve_grpc`.

