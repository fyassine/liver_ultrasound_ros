# Liver Ultrasound ROS: Multi-Sensor Dataset Generation with a KUKA iiwa

**ROS 1 pipeline that records time-synchronized robotic liver ultrasound data (dual Azure Kinect RGB-D, Clarius B-mode, iiwa joint states, audio) into a single MCAP dataset.**

📘 **Setup, calibration and recording details: [TECHNICAL.md](TECHNICAL.md)**

![Hardware setup](https://github.com/user-attachments/assets/4164b704-0fe6-403d-9a33-67aeb9fcf62e)

<!-- TODO: replace/add a GIF of RViz (both Kinect streams + B-mode + robot) during a scan -->

## Key facts

| | |
|---|---|
| Robot | KUKA LBR iiwa (ROS via `iiwa_stack`, MoveIt) |
| Cameras | 2× Azure Kinect: eye-on-base + eye-in-hand, hand-eye calibrated |
| Ultrasound | Clarius wireless probe, B-mode stream at 10 fps |
| Recorded streams | RGB + depth (×2 cameras), B-mode, iiwa joint positions, optional microphone |
| Dataset format | MCAP (one file per scan session) |
| Stack | ROS 1 Noetic, Ubuntu 20.04, MoveIt, `easy_handeye`, Python/C++ |

<!-- TODO: add measured results with baselines, e.g. calibration reprojection error, sync offset between streams (ms), #scans / #hours recorded, dataset size -->

## Architecture

![Software architecture](https://github.com/user-attachments/assets/2ff8f2dc-5a09-45c2-89f9-8d7009fb3d8f)

| Package | Role |
|---|---|
| `iiwa_*` | iiwa driver, description, MoveIt config, trajectory record/replay |
| `azure_kinect_ros_driver` | RGB-D streams from both cameras |
| `easy_handeye` | Hand-eye calibration (eye-on-base and eye-in-hand) |
| `capture_clarius_ultrasound` | Clarius Cast driver node and probe-tip TF |
| `rear_mic_recorder` | Audio capture |
| `mcap_dataset_recorder` | Synchronized recording of all topics to MCAP |

## Quickstart

Tested on Ubuntu 20.04 with ROS Noetic. Requires the physical setup (iiwa, 2 Kinects, Clarius probe); see [TECHNICAL.md](TECHNICAL.md) for hardware and network configuration.

```bash
# 1. Build
cd catkin_ws && catkin_make && source devel/setup.bash

# 2. Bring up robot, calibrated cameras and probe (separate terminals)
roscore
roslaunch easy_handeye publish_dual_inside_moveit.launch enable_eob:=true eih_serial_no:=<EIH_SN> eob_serial_no:=<EOB_SN>
roslaunch capture_clarius_ultrasound publish_probe_tip_tf.launch
rosrun capture_clarius_ultrasound clarius_driver_node.py --ip <PROBE_IP> --port 5828

# 3. Record
rostopic pub -r 10 /clarius/request_image std_msgs/Empty '{}'
roslaunch mcap_dataset_recorder record_mcap_dataset.launch
```

## Design decisions and trade-offs

- **MCAP as the dataset container:** one self-describing, indexed file holds all streams with their timestamps, so a scan can be replayed or converted to other formats later.
- **Two cameras (eye-on-base + eye-in-hand):** the fixed view gives global patient/robot context; the hand-mounted view gives close-up probe-skin contact. Cost: two hand-eye calibrations and USB bandwidth limits (each Kinect needs its own USB bus).
- **Hand-eye calibration with `easy_handeye` inside MoveIt:** reuses the robot model and planning scene instead of a custom calibration stack.
- **Wireless Clarius probe in research mode:** raw B-mode frames over the network, no cable on the end-effector; trade-off is a driver dependent on the vendor's Cast library.
- **Software-triggered ultrasound frames:** frames are requested at a fixed 10 fps, which keeps the dataset rate predictable.

## Limitations and future work

- Ultrasound image → robot pose transformation (probe calibration) is not yet implemented.
- Offset between end-effector and ArUco marker center is not yet measured.
- Tested only on Ubuntu 20.04 / ROS Noetic; no Docker image yet.
- Some launch files and docs still contain lab-specific paths and serial numbers.
- Planned: autonomous scanning, Docker setup, dataset conversion tools.

## My role and context

<!-- TODO: fill in -->
- **Context:** [chair / lab, university, e.g. master's thesis or research project], [time frame]
- **Team:** [solo / team of N]
- **What I built:** [e.g. multi-sensor integration, Clarius driver node, MCAP recorder, calibration workflow, dataset recording protocol]

## Acknowledgements

Builds on [iiwa_stack](https://github.com/IFL-CAMP/iiwa_stack), [easy_handeye](https://github.com/IFL-CAMP/easy_handeye), [Azure_Kinect_ROS_Driver](https://github.com/microsoft/Azure_Kinect_ROS_Driver) and [IFL_calibration](https://github.com/Chiararipiemon/IFL_calibration). Third-party packages keep their original licenses.
