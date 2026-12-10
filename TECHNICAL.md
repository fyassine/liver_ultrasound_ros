# Technical Guide

← Back to [README](README.md)

Detailed setup, calibration and recording instructions. Tested only on Ubuntu 20.04.

## Build

```bash
cd catkin_ws
catkin_make
source devel/setup.bash
```

---

## iiwa robot setup

Connecting the robot to the PC and the PC to the internet:

- top port → robot ethernet cable
- bottom port → ethernet (see settings below)

![Network Settings](https://github.com/user-attachments/assets/2c043130-ce78-4c95-8d98-d15a85aa4081)

**Record a trajectory with joint positions (`iiwa_msgs` format):**

```bash
roslaunch iiwa_trajectory record_joint_positions.launch
```

**Replay the trajectory:**

```bash
roslaunch iiwa_trajectory replay_joint_positions.launch bag:=<path/to/recorded_joint_positions_iiwa.bag>
```

---

## Camera calibration

### 1. Drivers and settings

- **Install the K4a driver for the Kinect.**
- **Update the GRUB usbfs limit** (reference: [Azure Kinect ROS Driver issue #97](https://github.com/microsoft/Azure_Kinect_ROS_Driver/issues/97)). By default Linux limits image capturing to 16 MB. To increase it:
  1. Open `/etc/default/grub`.
  2. Change `GRUB_CMDLINE_LINUX_DEFAULT="quiet splash"` to:
     ```bash
     GRUB_CMDLINE_LINUX_DEFAULT="quiet splash usbcore.usbfs_memory_mb=1000"
     ```
  3. Update GRUB: `sudo update-grub`
  4. Reboot: `sudo reboot`
  5. Verify: `cat /sys/module/usbcore/parameters/usbfs_memory_mb` (should return `1000`).

> **Note:** Mind bandwidth limits when running two Kinect cameras at once. Connect the two cables of each camera to separate USB buses (e.g. 2 at the top PCIe and 2 at the bottom).

### 2. Calibrate cameras separately

More details: [IFL_calibration](https://github.com/Chiararipiemon/IFL_calibration).

- **Find serial numbers** for **EOB** (eye-on-base) or **EIH** (eye-in-hand) with the `k4aviewer` GUI or:
  ```bash
  k4arecorder --list
  ```
- **Launch calibration** with the serial number:
  ```bash
  roslaunch easy_handeye publish_eob_inside_moveit.launch sensor_sn:=000187504512
  ```
- **File locations:**
  - Default storage: `~/.ros/easy_handeye/`
  - Current setup files: `catkin_ws/src/easy_handeye/easy_handeye/launch/calib_files`

### 3. Test calibration in MoveIt

Verify the dual-camera setup:

```bash
roslaunch easy_handeye publish_dual_inside_moveit.launch enable_eob:=true eih_serial_no:=000188401612 eob_serial_no:=000187504512
```

---

## Microphone

Record audio from the default microphone set in your system settings:

```bash
roslaunch rear_mic_recorder record_rear_mic.launch
```

---

## Clarius ultrasound probe

- **Network setup:** enable "Prefer Wireless LAN" and, under "Clarius Cast", select "Research (5828)".
- **Credentials:** use the probe password from your lab's internal notes.

Before launching the Clarius probe node, export:

```bash
export LD_PRELOAD=/usr/lib/x86_64-linux-gnu/libffi.so.7
```

**Stream the probe video at 10 fps:**

```bash
rostopic pub -r 10 /clarius/request_image std_msgs/Empty '{}'
```

---

## Recording the MCAP dataset

In separate terminals, run in order:

```bash
roscore
roslaunch easy_handeye publish_dual_inside_moveit.launch enable_eob:=true eih_serial_no:=000188401612 eob_serial_no:=000187504512
roslaunch capture_clarius_ultrasound publish_probe_tip_tf.launch
rosrun capture_clarius_ultrasound clarius_driver_node.py --ip 10.23.0.73 --port 5828
rostopic pub -r 10 /clarius/request_image std_msgs/Empty '{}'
```

Check in RViz that these topics are publishing:

- `/base_camera/rgb/image_raw`
- `/hand_camera/rgb/image_raw`
- `/clarius/bmode`

Then start the recording:

```bash
roslaunch mcap_dataset_recorder record_mcap_dataset.launch
```

**The MCAP file contains:**

- `/base_camera/rgb/image_raw`
- `/base_camera/depth_to_rgb/image_raw`
- `/hand_camera/rgb/image_raw`
- `/hand_camera/depth_to_rgb/image_raw`
- `/clarius/bmode`
- `/iiwa/state/JointPosition`
- `/iiwa/state/JointPosition_standard`

Audio from the default microphone is recorded to a separate file (in another terminal):

```bash
roslaunch rear_mic_recorder record_rear_mic.launch
```

---

## Known gaps

- Transformation from the ultrasound image to the robot pose
- Distance between the end-effector and the center of the ArUco marker
