# NexArm

[English](README.md) | 中文

## 产品概览

### 关于 NexArm

NexArm 是一套面向视觉操作、结构化任务执行和智能机器人应用的 ROS 2 机械臂开发平台。本仓库将机械臂与舵机底层接口、标定、深度相机感知、目标跟踪、分拣、码垛、仿真和大模型示例整合在一起。

NexArm 关注的不只是让夹爪在坐标之间移动。我们提供了将感知结果转化为可重复操作任务的软件基础：识别目标、估计位置、执行标定后的抓取、根据场景策略完成放置，并通过可复用的 ROS 2 节点和启动文件组织整个流程。

### 从机械臂控制走向任务自动化

**基于坐标的控制**：SDK 和应用软件包提供笛卡尔坐标控制接口，并包含正/逆运动学示例、舵机连接检测、夹爪动作和示教位姿流程。

**视觉引导操作**：RGB-D 与 USB 摄像头启动文件可配合 OpenCV、MediaPipe、AprilTag、YOLO、形状识别、颜色跟踪、目标跟踪和基于深度的定位示例使用。

**场景驱动执行**：`src/app/config/plays` 描述了空闲、标定、颜色标签分拣、垃圾分类和滑轨分拣等可复用场景。场景注册器负责选择对应的启动流程与放置策略。

**面向进阶实验**：仓库包含双臂与传送带示例、运输流程、语音控制、OpenClaw 任务控制器，以及大模型集成。

### 你可以构建什么

- 总线舵机、LED、蜂鸣器、正运动学和逆运动学等基础控制
- 机械臂标定、示教位姿、夹爪控制和舵机连接诊断
- 颜色检测、颜色跟踪、颜色分拣、目标跟踪和目标放置
- AprilTag 跟踪、MediaPipe 手部/人脸/姿态应用，以及手势控制
- YOLO 目标检测、垃圾分类、口罩分类和形状识别
- RGB-D 深度处理、点云、距离测量和深度辅助抓取
- 标签码垛、场景分拣、滑轨分拣、传送带流程和双臂任务
- 语音控制、语音合成、OpenClaw 控制器和大模型应用示例

## 架构与能力

### 硬件与控制层

- 面向机器人控制器、舵机控制器、外设、SDK 和自定义消息的 ROS 2 软件包
- 笛卡尔坐标机械臂指令接口、舵机状态控制，以及蜂鸣器和 LED 示例
- 支持 `NexArm`、`NexArm_Mecanum` 和 `NexArm_Track` 的机器配置
- 支持深度和 USB 摄像头配置，并可配置相机话题和标定参数
- 提供 URDF/Xacro 机器人描述、模型、RViz 启动文件和面向 Gazebo 的传动配置

### 感知与场景层

- 用于颜色空间、阈值、坐标、标定、跟踪和分拣的 OpenCV 流程
- 用于深度图、点云、目标距离和三维目标定位的 RGB-D 工具
- YOLO/OpenVINO 检测节点、分类节点和模型
- 可复用的抓取、放置、标定位姿和场景执行模块
- OpenClaw 目标分拣、目标放置、语音交互和目标运输控制器

## 官方资源

### 幻尔科技官方

- **官方网站**: [https://www.hiwonder.com/](https://www.hiwonder.com/)
- **产品页面**: [https://www.hiwonder.com/products/nexarm](https://www.hiwonder.com/products/nexarm)
- **官方文档**: [https://docs.hiwonder.com/projects/NexArm/en/latest/](https://docs.hiwonder.com/projects/NexArm/en/latest/)
- **技术支持**: support@hiwonder.com

## 快速开始

### 环境准备

- NexArm 机械臂、控制器、夹爪，以及所选示例需要的硬件
- 已安装并完成环境配置的 Ubuntu 与 ROS 2
- ROS 2 工作空间，默认示例路径为 `~/ros2_ws`
- 根据 OpenCV、MediaPipe、YOLO/OpenVINO、语音或大模型应用按需安装依赖

### 编译工作空间

```bash
cd ~/ros2_ws
colcon build --symlink-install
source install/setup.bash
```

启动前设置 NexArm 配置：

```bash
export need_compile=True
export MACHINE_TYPE=NexArm
export CAMERA_TYPE=aurora
export CHASSIS_TYPE=None
export ASR_LANGUAGE=Chinese
```

仓库中的 `.typerc` 文件记录了软件工具使用的当前运行配置。

### 启动机器人软件栈

```bash
ros2 launch bringup bringup.launch.py
```

进行针对性开发时，可以直接启动 SDK、感知任务或场景应用：

```bash
ros2 launch sdk nexarm.launch.py
ros2 launch app object_tracking.launch.py
ros2 launch app object_sorting.launch.py
ros2 launch app waste_classification.launch.py
ros2 launch example color_sorting_node.launch.py
```

进行视觉仿真和模型检查时，可以启动：

```bash
ros2 launch nexarm_description display.launch.py
ros2 launch nexarm_description rviz.launch.py
```

具体启动参数和场景行为以 `src/*/launch`、`src/app/config` 和 `src/simulations/nexarm_description` 中的文件为准。依赖硬件的任务需要匹配的摄像头、控制器、标定结果和场景配置。

## 仓库结构

```text
NexArm/
├── src/
│   ├── driver/                  # 机器人控制器、舵机控制器和 SDK
│   ├── peripherals/             # 深度/USB 摄像头和外设
│   ├── app/                     # 标定、跟踪、分拣和场景应用
│   ├── example/                 # 机械臂、OpenCV、RGB-D、MediaPipe、语音和 YOLO
│   ├── openclaw_controller/     # OpenClaw 任务与交互控制器
│   ├── large_models_examples/   # 大模型和函数调用应用
│   ├── yolov8_detect/           # YOLO/OpenVINO 检测节点和模型
│   ├── simulations/             # NexArm URDF/Xacro、模型和 RViz 资源
│   ├── bringup/                 # 启动和场景编排
│   └── interfaces/              # 共享 ROS 2 接口和消息映射
├── software/                    # 标定、实验室、舵机、图片采集和测试工具
├── wifi_manager/                # Wi-Fi 配置和设备发现工具
└── .typerc                      # 运行时机器、摄像头、底盘和语言配置
```

## 社区与支持

- **GitHub Issues**：提交问题反馈和功能建议
- **邮件支持**：support@hiwonder.com
- **文档资料**：通过官方文档完成装配、标定和应用配置

## 许可证

本项目开源，可用于教育和研究目的。

---

**幻尔科技** - 赋能机器人教育创新
