#!/usr/bin/env bash
# Start the DQ-MPCC container. Extra terminals: docker exec -it dqmpcc bash
xhost +local: >/dev/null
docker run -it --rm --name dqmpcc \
  --gpus all \
  --network host --ipc host \
  -e DISPLAY -e QT_X11_NO_MITSHM=1 -e NVIDIA_DRIVER_CAPABILITIES=all \
  -e ROS_DOMAIN_ID=42 \
  -v /tmp/.X11-unix:/tmp/.X11-unix:rw \
  -v "$HOME/dqmpcc_ws":/ws \
  dqmpcc:humble "${@:-bash}"
