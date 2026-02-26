# OM1 ROS2 SDK

## Commands

### Allow Docker to access display

```bash
xhost +local:docker
```

### Build Docker image

```bash
docker compose build
```

### Run Docker container

```bash
sudo docker run -it --rm \
  --net=host \
  --runtime nvidia \
  --privileged \
  --entrypoint /bin/bash \
  -e DISPLAY=$DISPLAY \
  -v /tmp/.X11-unix:/tmp/.X11-unix \
  -e CYCLONEDDS_INTERFACE=eth0 \
  -v $(pwd):/app/om1_ros2_sdk \
  openmindagi/om1_ros2_sdk:latest
```

### Launch SLAM with RViz

```bash
ros2 launch g1_sdk slam_launch.py rviz:=true
```

### Launch Nav2 and RViz

```bash
ros2 launch g1_sdk nav2_launch.py
rviz2 -d config/rviz.rviz
```
