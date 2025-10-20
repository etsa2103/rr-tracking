# Boson Thermal Camera ROS Workspace

This repository contains a complete ROS Noetic workspace for working with the Boson 640+ thermal camera to monitor resperation rate (rr).

## Workspace Structure

```
catkin_ws/
├── boson_camera/        # C++ driver and ROS node for interfacing with the Boson camera
├── catkin_simple/       # Catkin Simple build system (was needed for boson_camera)
├── rr_tracker/         # Custom scripts for respiration rate tracking
├── CMakeLists.txt       # Top-level symlink to ROS toplevel.cmake
└── readme.md            # You are here
```

## Launch Files

| Launch File                                       | Description                                                                                                                                 |
| ------------------------------------------------- | ------------------------------------------------------------------------------------------------------------------------------------------- |
| `boson_camera/launch/boson_with_display.launch` | Starts Boson camera driver to broadcast the video on /boson640/image_raw and launches display                                               |
| `boson_camera/launch/boson640.launch`           | Starts Boson camera driver to broadcast the video on /boson640/image_raw                                                                    |
| `rr_tracker/launch/full_system_live.launch`     | Has boson stream live video, runs blazePose on raw video to get pixels under the nose, analyzes these pixels to get resperation rate        |
| `rr_tracker/launch/full_system_loop.launch`     | Run ros bag of old boson recording, runs blazePose on raw video to get pixels under the nose, analyzes these pixels to get resperation rate |

## Setup Notes

Ensure you’ve built the workspace and sourced it:

```bash
cd ~/catkin_ws
catkin_make
source devel/setup.bash
```

## Packages Overview

### `boson_camera`

- Nodes:
  - `boson_ros_node.cpp`
    - Publishes `mono16` video on `/boson640/image_raw`.
- Config options:
  - Edit `boson640_config.yaml` to config camera settings

### `Catkin_simple`

- Needed for boson_camera and used for CMakeList files
- No need to touch

### `rr_tracker`

- Nodes:
  - `facial_tracking_node.cpp`
    - Looks at raw video on `/boson640/image_raw` topic and converts from `mono16` to `rgb8` so it can be used in facial tracking models.
    - Runs blazePose to determine head pose (left, front, right)
    - Based on pose either run blazePose or faceMesh to determine facial landmarks
    - Create annotated image with landmarks drawn and a box around nose region. Update state variable with this image
    - Grabs pixels around nose region on raw `mono16` image and update state variable with this image
    - Publish the tracking state variable on /facial_tracking/trackingState
  - `gui_node.cpp`
    - Shows current and average bpm readings
    - Streams images from the state variable found on /facial_tracking/trackingState topic.
    - Shows graph of raw signal and puts marks on peaks and stable segments using the state variable found on `/facial_tracking/trackingState` topic.
    - Shows ground truth on graph if you specify a csv file.
  - `signal_processing_node.cpp`
    - Looks at `mono16` video from the state variable found on `/facial_tracking/trackingState`
    - Takes average of pixels to get raw signal (with an option to mask background pixels)
    - Filters signal
    - Looks at stable sections of signal and extracts resperation rate

## TODO

- [X] Record thermal images
- [X] Track face, then nose
- [X] Get preliminary rr results
- [ ] Improve facial tracking
- [ ] Improve signal filtering
- [X] Test in different environments on different people

## BUGS

---

roslaunch rr_tracker full_system_live.launch enable_gui:=True old_bagged_data:=False recording_time:=20
roslaunch rr_tracker full_system_loop.launch enable_gui:=True old_bagged_data:=False recording_time:=20

## blazepose landmark guide

0 - nose
1 - left eye (inner)
2 - left eye
3 - left eye (outer)
4 - right eye (inner)
5 - right eye
6 - right eye (outer)
7 - left ear
8 - right ear
9 - mouth (left)
10 - mouth (right)
11 - left shoulder
12 - right shoulder
13 - left elbow
14 - right elbow
15 - left wrist
16 - right wrist
17 - left pinky
18 - right pinky
19 - left index
20 - right index
21 - left thumb
22 - right thumb
23 - left hip
24 - right hip
25 - left knee
26 - right knee
27 - left ankle
28 - right ankle
29 - left heel
30 - right heel
31 - left foot index
32 - right foot index
