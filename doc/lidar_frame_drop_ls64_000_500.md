# Dropped LiDAR Frames On `ls64_000_500`

This note is for:

- host bag path: `/data/nathalie/lidardustx_bags/ls64_000_500`
- bag topics: `/ouster/points` and `/ouster/imu`
- repo path on host: `/home/nathalie/ros2_ws/src/superodom`

The bag metadata shows 500 point cloud messages and 120500 IMU messages over 50.5 seconds, so this is an Ouster LiDAR+IMU run.

## 0. Install Codex in container
```bash
curl -o- https://raw.githubusercontent.com/nvm-sh/nvm/v0.39.7/install.sh | bash
source ~/.bashrc
nvm install --lts
nvm use --lts
npm install -g openai
```

## 1. Mount the bag into the container
Build docker image:

```bash
cd ros2_humble_docker
docker build -t superodom-ros2:latest .
```

If you are using `ros2_humble_docker/container_run.sh`, set:

```bash
PROJECT_DIR="/home/nathalie/ros2_ws/src"
DATASET_DIR="/data/nathalie/lidardustx_bags"
```

Inside the container, the bag will then be available at:

```bash
/root/data/ls64_000_500
```

Start Container:

```bash
# Grant access
cd ros2_humble_docker
chmod -R 777 container_run.sh

# Start container
./container_run.sh superodom-ros2 superodom-ros2:latest

# Source ROS2
source /opt/ros/humble/setup.bash
```

Before the launch commands below will work, the container must have a built ROS 2 workspace. If `source /root/ros2_ws/install/setup.bash` fails, do this first inside the container:

```bash
docker exec --privileged -it superodom-ros2 /bin/bash
source /opt/ros/humble/setup.bash

cd /root/ros2_ws/src/livox_ros_driver2
./build.sh humble

cd /root/ros2_ws
colcon build

source /root/ros2_ws/install/setup.bash
```

After that, every new shell you use for running SuperOdometry, the dust-aware relay, or bag playback should start with:

```bash
docker exec --privileged -it superodom-ros2 /bin/bash
source /opt/ros/humble/setup.bash
source /root/ros2_ws/install/setup.bash
```

## 2. Create a dropped-frame config for this bag

This repo does not currently ship an Ouster dropped-frame config, so create one from `super_odometry/config/os1_128.yaml`:

```bash
docker exec --privileged -it superodom-ros2 /bin/bash
source /opt/ros/humble/setup.bash
source /root/ros2_ws/install/setup.bash
cd /root/ros2_ws/src/superodom

cp super_odometry/config/os1_128.yaml super_odometry/config/os1_ls64_dropped.yaml
sed -i 's|laser_topic: "/ouster/points"|laser_topic: "/ouster/points_dropped"|' super_odometry/config/os1_ls64_dropped.yaml
sed -i 's/scan_line: 128/scan_line: 64/' super_odometry/config/os1_ls64_dropped.yaml
```

`scan_line: 64` is important here because the target bag is `ls64_000_500`.

## 3. Launch SuperOdometry against the dropped topic

Open a new shell:

```bash
docker exec --privileged -it superodom-ros2 /bin/bash
source /opt/ros/humble/setup.bash
source /root/ros2_ws/install/setup.bash

ros2 launch super_odometry os1_128.launch.py \
  config_file:=/root/ros2_ws/src/superodom/super_odometry/config/os1_ls64_dropped.yaml
```

The launch file is still `os1_128.launch.py`; the config override changes the subscribed topic and scan count.

## 4. Start the dust-aware LiDAR relay

Open another shell:

```bash
docker exec --privileged -it superodom-ros2 /bin/bash
source /opt/ros/humble/setup.bash
source /root/ros2_ws/install/setup.bash

export LIDAR_INPUT_TOPIC=/ouster/points
export LIDAR_OUTPUT_TOPIC=/ouster/points_dropped
export DUST_STATS_CSV=/root/data/ls64_000_500_dusk_stats.csv
export DUST_DROP_METRIC=dust_ratio
export DUST_DROP_THRESHOLD=0.3
export DUST_DROP_COMPARISON=gt
export DUST_FRAME_OFFSET=0
export DUST_MISSING_POLICY=forward

python3 /root/ros2_ws/src/superodom/script/drop_lidar_frames_by_dust.py
```

Useful settings:

- `DUST_DROP_METRIC=dust_ratio` drops by dust-to-all-points ratio
- `DUST_DROP_METRIC=dust_points` drops by absolute dust-point count instead
- `DUST_DROP_THRESHOLD=0.3` drops frames with `dust_ratio > 0.3`
- `DUST_DROP_THRESHOLD=5000` with `DUST_DROP_METRIC=dust_points` drops frames with more than 5000 dust points
- `DUST_FRAME_OFFSET` shifts the CSV lookup if playback starts mid-sequence
- `DUST_MISSING_POLICY=drop` drops frames that have no matching CSV row

For this dataset, `/root/data/ls64_000_500_dusk_stats.csv` has 500 rows, one per LiDAR frame. With `DUST_DROP_METRIC=dust_ratio` and `DUST_DROP_THRESHOLD=0.3`, the relay will drop 179 of the 500 scans if playback order matches the CSV `frame_index`.

## 5. Play the bag

Open a third shell:

```bash
docker exec --privileged -it superodom-ros2 /bin/bash
source /opt/ros/humble/setup.bash
source /root/ros2_ws/install/setup.bash

ros2 bag play /root/data/ls64_000_500
```

## 6. Sanity checks

You can confirm the bag metadata first:

```bash
docker exec --privileged -it superodom-ros2 /bin/bash
source /opt/ros/humble/setup.bash
source /root/ros2_ws/install/setup.bash

ros2 bag info /root/data/ls64_000_500
```

Expected topics:

- `/ouster/points`
- `/ouster/imu`

During the run:

- SuperOdometry should subscribe to `/ouster/imu` and `/ouster/points_dropped`
- the relay should report `received`, `forwarded`, `dropped`, and `threshold_dropped` counts

## 7. Baseline run

For a baseline run with no frame dropping:

```bash
ros2 launch super_odometry os1_128.launch.py \
  config_file:=/root/ros2_ws/src/superodom/super_odometry/config/os1_128.yaml
```

In that case, do not run the relay, and play the same bag directly on `/ouster/points`.

## 8. Run visualization on local machine

### Start the Rerun gRPC server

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

### Start the Rerun visualizer

Open another shell on the server:

```bash
docker exec --privileged -it superodom-ros2 /bin/bash
source /opt/ros/humble/setup.bash
source /root/ros2_ws/install/setup.bash
export RERUN_GRPC_URL=rerun+http://127.0.0.1:9876/proxy
export RERUN_SAVE_PATH=/root/data/rerun_runs/ls64_000_500.rrd
cd /root/ros2_ws/src/superodom/script/visualizers
python3 rerun_visualizer.py
```

If it starts correctly, you should see log lines similar to:

- `ROS2 ReRun Visualizer initialized`
- `PointCloud topic: /registered_scan`
- `Odometry topic: /laser_odometry`

## 9. Local machine

### Install Rerun viewer

If `rerun` is not installed locally:

```bash
pip install rerun-sdk
```

### Create the SSH tunnel

On your local machine:

```bash
ssh -N -L 9877:127.0.0.1:9876 nathalie@bacon
```

Keep this SSH session open.

### Start the local viewer

On your local machine:

```bash
rerun rerun+http://localhost:9877/proxy
```

Do not use `Add Server Space` for this workflow. That UI expects a Rerun HTTP server/catalog endpoint, not the SDK gRPC log stream exposed by `rr.serve_grpc`.

## 10. Save the run to MP4

If you want a video file directly from the SuperOdometry outputs, use the headless exporter script. It subscribes to `/registered_scan` and `/laser_odometry` and writes an MP4 without needing the interactive Rerun viewer.

Open a new shell in the container before you start bag playback:

```bash
docker exec --privileged -it superodom-ros2 /bin/bash
source /opt/ros/humble/setup.bash
source /root/ros2_ws/install/setup.bash

cd /root/ros2_ws/src/superodom/script
python3 export_superodom_video.py \
  --pointcloud-topic /registered_scan \
  --odom-topic /laser_odometry \
  --output /root/data/videos/ls64_000_500_drop0.3.mp4 \
  --fps 5 \
  --downsample 0.05 \
  --max-points 250000
```

Then run the same three steps as above:

- launch `super_odometry`
- start `drop_lidar_frames_by_dust.py`
- play `ros2 bag play /root/data/ls64_000_500`

The exporter will keep writing frames while point clouds arrive, then close the MP4 automatically when `rosbag2_player` exits after playback finishes. The idle-timeout fallback is disabled by default now, so sparse dropped-frame periods should not stop the export early.
