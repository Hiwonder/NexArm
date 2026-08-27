# NexArm

English | [中文](README_cn.md)

## Product Overview

### About NexArm

NexArm is an intelligent robotic arm product based on ROS 2, created for vision-guided manipulation and robotics development. It combines arm motion, gripper control, camera perception, spatial positioning, and task execution in one hands-on learning and development system.

From the first servo movement to a completed pick-and-place task, NexArm helps users build practical robotics skills step by step. Our software includes arm control, calibration, visual recognition, RGB-D positioning, sorting, stacking, transport, voice interaction, and AI application examples.

Whether you are a student, maker, educator, or robotics developer, NexArm provides a complete path for building real-world visual manipulation projects.

### The Core: Vision-Guided Robotic Manipulation

NexArm connects what the camera sees with what the robotic arm does.

**Precise Arm Control**: ROS 2 nodes and services support control of the robotic arm, gripper, LEDs, and buzzer. Ready-to-run examples cover servo operation, pose teaching, forward kinematics, inverse kinematics, coordinate transformation, and trajectory planning.

**Camera-to-Arm Calibration**: Camera calibration and pose-calibration tools establish a shared workspace coordinate system. Image and depth information can then be used to guide the arm toward a target position.

**Task-Oriented Workflows**: NexArm supports complete visual manipulation workflows such as recognition, positioning, grasping, sorting, stacking, and transfer. Users can develop and extend their own task logic with reusable ROS 2 packages and launch files.

### The Software Stack: From Perception to Intelligent Tasks

NexArm includes a full software ecosystem for robotic arm development and computer-vision applications.

**Visual Recognition Tools**: OpenCV, MediaPipe, AprilTag, YOLO, and OpenVINO examples support color, shape, tag, face, hand, and general-object recognition.

**RGB-D Spatial Perception**: Depth images, point clouds, distance measurements, and 3D positioning provide the spatial information required for visual grasping and placement tasks.

**AI Interaction and Scene Extensions**: WonderEcho Pro voice interaction, OpenClaw task controllers, multimodal AI, function calling, mobile manipulation, conveyor workflows, and slide-rail warehouse applications extend NexArm into richer robotics projects.

### What You Can Build

**Arm Fundamentals** — Servo control, gripper control, LED and buzzer control, pose teaching, forward kinematics, inverse kinematics, coordinate transformation, and trajectory planning.

**Vision Applications** — Color recognition and sorting, object tracking, AprilTag recognition, face and hand tracking, shape recognition, YOLO detection, OpenVINO classification, RGB-D positioning, and depth-assisted grasping.

**Integrated Robotics Tasks** — Visual sorting, tag stacking, waste sorting, cargo transfer, slide-rail sorting, conveyor workflows, mobile manipulation, voice-controlled tasks, and OpenClaw task control.

## Official Resources

### Official Hiwonder

- **Official Website**: [https://www.hiwonder.com/](https://www.hiwonder.com/)
- **Product Page**: [https://www.hiwonder.com/products/nexarm](https://www.hiwonder.com/products/nexarm)
- **Official Documentation**: [https://docs.hiwonder.com/projects/NexArm/en/latest/](https://docs.hiwonder.com/projects/NexArm/en/latest/)
- **Technical Support**: support@hiwonder.com

## Getting Started

### Hardware Requirements

- NexArm robotic arm and controller
- Gripper, camera, and task accessories supplied with the selected product configuration
- Stable work surface and the supplied clamp or mounting hardware

### Software Setup

1. Follow the [official documentation](https://docs.hiwonder.com/projects/NexArm/en/latest/) to complete product assembly, network configuration, camera installation, and calibration
2. Open the ROS 2 workspace on the NexArm controller
3. Build and source the workspace

```bash
cd ~/ros2_ws
colcon build --symlink-install
source install/setup.bash
```

4. Use the runtime configuration supplied for the connected camera, accessories, language, and application scene
5. Launch the arm driver and an inverse-kinematics example

```bash
ros2 launch sdk nexarm.launch.py
ros2 launch example ik.launch.py
```

After camera calibration, start a visual color-sorting task:

```bash
ros2 launch example color_sorting_node.launch.py
```

For model visualization without driving the physical arm:

```bash
ros2 launch nexarm_description display.launch.py
ros2 launch nexarm_description rviz.launch.py
```

Refer to the [official documentation](https://docs.hiwonder.com/projects/NexArm/en/latest/) for detailed setup instructions and application tutorials.

## Repository Structure

```
NexArm/
├── src/
│   ├── driver/                  # Controller, servo control, and robotic arm SDK
│   ├── interfaces/              # Shared ROS 2 messages and mappings
│   ├── peripherals/             # Camera drivers and peripheral input
│   ├── app/                     # Calibration, positioning, tracking, and task applications
│   ├── example/                 # Arm, vision, voice, AI, and scene examples
│   ├── openclaw_controller/     # OpenClaw task-control examples
│   ├── large_models_examples/   # Multimodal AI and function-calling examples
│   ├── yolov8_detect/           # YOLO and OpenVINO detection nodes
│   ├── simulations/             # Robot model and RViz resources
│   └── bringup/                 # Launch and application orchestration
├── software/                    # Calibration, image collection, annotation, and desktop tools
├── wifi_manager/                # Wi-Fi configuration and device discovery
└── .typerc                      # Runtime configuration
```

## Community & Support

- **GitHub Issues**: Report bugs and request features
- **Email Support**: support@hiwonder.com
- **Documentation**: Comprehensive guides and tutorials

## License

This project is open-source and available for educational and research purposes.

---

**Hiwonder** - Empowering Innovation in Robotics Education
