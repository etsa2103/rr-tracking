#!/bin/bash

docker run --rm -it --gpus all \
    --privileged    \
    --network=host \
    -v "/dev:/dev"  \
    -u $UID \
    -e "TERM=xterm-256color" \
    -e DISPLAY=$DISPLAY \
    -e QT_X11_NO_MITSHM=1 \
    -e XAUTHORITY=$XAUTH \
    -v /tmp/.X11-unix:/tmp/.X11-unix:rw \
    --name dtc-jackal-deimos-rr-tracking \
    dtc-jackal-deimos:rr_tracking \
    bash