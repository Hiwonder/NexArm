# NexArm

English | [中文](README_cn.md)

## Product Overview

### About NexArm

NexArm is a ROS 2 robotic arm development platform built for visual manipulation, structured task execution, and intelligent robot applications. This repository combines low-level arm and servo interfaces with calibration, depth-camera perception, object tracking, sorting, stacking, simulation, and large-model examples.

The focus is not only moving a gripper between coordinates. We provide the software foundation for repeatable manipulation: detect an object, estimate its position, plan a calibrated grasp, place it according to a scene policy, and expose the workflow through reusable ROS 2 nodes and launch files.

### A Clear Path from Arm Control to Task Automation

**Coordinate-based control**: The SDK and application packages provide Cartesian arm commands, forward/inverse-kinematics examples, servo connectivity checks, gripper actions, and teach-position workflows.

**Vision-guided manipulation**: RGB-D and USB camera launch files work with OpenCV, MediaPipe, AprilTag, YOLO, shape recognition, color tracking, object tracking, and depth-based positioning.

**Scene-driven execution**: `src/app/config/plays` describes reusable scenes such as idle, calibration, color-tag sorting, waste classification, and slide-rail sorting. The scene registry selects the corresponding launch and placement policies.

**Advanced experiments**: The repository includes dual-arm and conveyor-belt examples, transport workflows, voice control, OpenClaw task controllers, and large-model integrations.

### What You Can Build

- Bus-servo, LED, buzzer, forward-kinematics, and inverse-kinematics control
- Arm calibration, teach positions, gripper control, and servo connection diagnostics
- Color detection, color tracking, color sorting, object tracking, and object placement
- AprilTag tracking, MediaPipe hand/face/pose applications, and gesture-driven control
- YOLO object detection, waste classification, mask classification, and shape recognition
- RGB-D depth processing, point clouds, distance measurement, and depth-assisted grasping
- Tag stacking, scene sorting, slide-rail sorting, conveyor-belt workflows, and dual-arm tasks
- Voice control, text-to-speech, OpenClaw controllers, and large-model applications

## Architecture and Capabilities

### Hardware and Control Layer

- ROS 2 packages for the robot controller, servo controller, peripherals, SDK, and custom messages
- Cartesian arm command interfaces, servo state control, buzzer and LED examples
- Configurable profiles for `NexArm`, `NexArm_Mecanum`, and `NexArm_Track`
- Depth and USB camera profiles with configurable topics and calibration parameters
- URDF/Xacro robot description, meshes, RViz launch files, and Gazebo-oriented transmission files

### Perception and Scene Layer

- OpenCV pipelines for color spaces, thresholds, coordinates, calibration, tracking, and sorting
- RGB-D tools for depth images, point clouds, object distance, and 3D target positioning
- YOLO/OpenVINO detection and classification nodes and models
- Reusable grasp, placement, calibrated-pose, and scene-play modules
- OpenClaw controllers for sorting, placement, voice interaction, and object transport

## Official Resources

### Official Hiwonder

- **Official Website**: [https://www.hiwonder.com/](https://www.hiwonder.com/)
- **Product Page**: [https://www.hiwonder.com/products/nexarm](https://www.hiwonder.com/products/nexarm)
- **Official Documentation**: [https://docs.hiwonder.com/projects/NexArm/en/latest/](https://docs.hiwonder.com/projects/NexArm/en/latest/)
- **Technical Support**: support@hiwonder.com

## Getting Started

### Prerequisites

- NexArm robot, controller, gripper, and hardware required by the selected example
- Ubuntu with ROS 2 installed and sourced
- A configured ROS 2 workspace, typically `~/ros2_ws`
- Optional dependencies for OpenCV, MediaPipe, YOLO/OpenVINO, voice, or large-model applications

### Build the Workspace

```bash
cd ~/ros2_ws
colcon build --symlink-install
source install/setup.bash
```

Set the NexArm profile before launching:

```bash
export need_compile=True
export MACHINE_TYPE=NexArm
export CAMERA_TYPE=aurora
export CHASSIS_TYPE=None
export ASR_LANGUAGE=English
```

The repository also includes `.typerc`, which records the current runtime profile used by the software tools.

### Start the Robot Stack

```bash
ros2 launch bringup bringup.launch.py
```

For focused development:

```bash
ros2 launch sdk nexarm.launch.py
ros2 launch app object_tracking.launch.py
ros2 launch app object_sorting.launch.py
ros2 launch app waste_classification.launch.py
ros2 launch example color_sorting_node.launch.py
```

For visual simulation and model inspection:

```bash
ros2 launch nexarm_description display.launch.py
ros2 launch nexarm_description rviz.launch.py
```

Launch arguments and scene behavior are defined under `src/*/launch`, `src/app/config`, and `src/simulations/nexarm_description`. Hardware-dependent tasks require matching camera, controller, calibration, and scene configuration.

## Repository Structure

```text
NexArm/
├── src/
│   ├── driver/                  # Robot controller, servo controller, and SDK
│   ├── peripherals/             # Depth/USB cameras and peripherals
│   ├── app/                     # Calibration, tracking, sorting, and scene applications
│   ├── example/                 # Arm, OpenCV, RGB-D, MediaPipe, voice, and YOLO
│   ├── openclaw_controller/     # OpenClaw task and interaction controllers
│   ├── large_models_examples/   # Large-model and function-calling applications
│   ├── yolov8_detect/           # YOLO/OpenVINO detection nodes and models
│   ├── simulations/             # NexArm URDF/Xacro, meshes, and RViz assets
│   ├── bringup/                 # Startup and scene orchestration
│   └── interfaces/              # Shared ROS 2 interfaces and message mappings
├── software/                    # Calibration, lab, servo, picture, and test tools
├── wifi_manager/                # Wi-Fi setup and device discovery utilities
└── .typerc                      # Runtime machine, camera, chassis, and language profile
```

## Community & Support

- **GitHub Issues**: Report bugs and request features
- **Email Support**: support@hiwonder.com
- **Documentation**: Follow the official guides for assembly, calibration, and application setup

## License

This project is open-source and available for educational and research purposes.

---

**Hiwonder** - Empowering Innovation in Robotics Education
