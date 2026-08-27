# NexArm

[English](README.md) | 中文

## 产品概述

### 关于 NexArm

NexArm 是一款基于 ROS 2 的智能机械臂产品，面向视觉引导抓取和机器人应用开发。产品将机械臂运动、夹爪控制、相机感知、空间定位和任务执行整合为一套可动手实践的学习与开发系统。

从第一次舵机运动到完成抓取与放置任务，NexArm 帮助用户循序渐进地掌握机器人应用开发。我们提供机械臂控制、标定、视觉识别、RGB-D 定位、分拣、码垛、搬运、语音交互和 AI 应用示例。

无论是学生、创客、教育工作者还是机器人开发者，都可以使用 NexArm 构建真实的视觉引导操作项目。

### 核心能力：视觉引导机械臂操作

NexArm 将相机看到的目标与机械臂执行的动作连接起来。

**精准机械臂控制**：通过 ROS 2 节点和服务控制机械臂、夹爪、LED 和蜂鸣器。即用型示例覆盖舵机控制、示教位置、正逆运动学、坐标变换和轨迹规划。

**相机与机械臂标定**：相机标定与位姿标定工具建立统一的工作空间坐标系，使图像与深度信息能够引导机械臂到达目标位置。

**面向任务的流程**：NexArm 支持识别、定位、抓取、分拣、码垛和搬运等完整的视觉操作流程。用户可以基于可复用的 ROS 2 软件包和启动文件开发、拓展自己的任务逻辑。

### 软件生态：从视觉感知到智能任务

NexArm 提供覆盖机械臂开发和计算机视觉应用的软件生态。

**视觉识别工具**：OpenCV、MediaPipe、AprilTag、YOLO 和 OpenVINO 示例支持颜色、形状、标签、人脸、手部和通用目标识别。

**RGB-D 空间感知**：深度图、点云、距离测量和三维定位提供视觉抓取、放置任务所需的空间信息。

**AI 交互与场景拓展**：WonderEcho Pro 语音交互、OpenClaw 任务控制器、多模态 AI、函数调用、移动操作、传送带流程和滑轨货仓应用，为 NexArm 带来更丰富的机器人项目体验。

### 你可以构建什么

**机械臂基础** —— 舵机控制、夹爪控制、LED 和蜂鸣器控制、示教位置、正逆运动学、坐标变换和轨迹规划。

**视觉应用** —— 颜色识别与分拣、目标跟踪、AprilTag 识别、人脸与手部跟踪、形状识别、YOLO 检测、OpenVINO 分类、RGB-D 定位和深度辅助抓取。

**综合机器人任务** —— 视觉分拣、标签码垛、垃圾分拣、货物搬运、滑轨分拣、传送带流程、移动操作、语音控制任务和 OpenClaw 任务控制。

## 官方资源

### 幻尔科技官方

- **官方网站**: [https://www.hiwonder.com/](https://www.hiwonder.com/)
- **产品页面**: [https://www.hiwonder.com/products/nexarm](https://www.hiwonder.com/products/nexarm)
- **官方文档**: [https://docs.hiwonder.com/projects/NexArm/en/latest/](https://docs.hiwonder.com/projects/NexArm/en/latest/)
- **技术支持**: support@hiwonder.com

## 快速开始

### 硬件准备

- NexArm 机械臂和控制器
- 所选产品配置配套的夹爪、相机和任务配件
- 稳定工作台面，以及配套 G 字夹或安装结构

### 软件环境搭建

1. 按照[官方文档](https://docs.hiwonder.com/projects/NexArm/en/latest/)完成产品组装、网络配置、相机安装和标定
2. 在 NexArm 主控软件中打开 ROS 2 工作空间
3. 编译并加载工作空间

```bash
cd ~/ros2_ws
colcon build --symlink-install
source install/setup.bash
```

4. 使用与已连接相机、配件、语言和应用场景匹配的运行配置
5. 启动机械臂驱动和逆运动学示例

```bash
ros2 launch sdk nexarm.launch.py
ros2 launch example ik.launch.py
```

完成相机标定后，可启动视觉颜色分拣任务：

```bash
ros2 launch example color_sorting_node.launch.py
```

如需在不驱动物理机械臂的情况下查看模型，可启动：

```bash
ros2 launch nexarm_description display.launch.py
ros2 launch nexarm_description rviz.launch.py
```

详细搭建步骤和应用教程请参考[官方文档](https://docs.hiwonder.com/projects/NexArm/en/latest/)。

## 仓库结构

```
NexArm/
├── src/
│   ├── driver/                  # 控制器、舵机控制和机械臂 SDK
│   ├── interfaces/              # 共享 ROS 2 消息和映射
│   ├── peripherals/             # 相机驱动和外设输入
│   ├── app/                     # 标定、定位、跟踪和任务应用
│   ├── example/                 # 机械臂、视觉、语音、AI 和场景示例
│   ├── openclaw_controller/     # OpenClaw 任务控制示例
│   ├── large_models_examples/   # 多模态 AI 和函数调用示例
│   ├── yolov8_detect/           # YOLO 和 OpenVINO 检测节点
│   ├── simulations/             # 机械臂模型和 RViz 资源
│   └── bringup/                 # 启动和应用编排
├── software/                    # 标定、图像采集、标注和桌面工具
├── wifi_manager/                # Wi-Fi 配置和设备发现
└── .typerc                      # 运行配置
```

## 社区与支持

- **GitHub Issues**: 提交问题反馈和功能建议
- **邮件支持**: support@hiwonder.com
- **文档资料**: 完整的教程指南

## 许可证

本项目开源，可用于教育和研究目的。

---

**幻尔科技** - 赋能机器人教育创新
