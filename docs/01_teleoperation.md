# 01 · Teleoperation and recording

[Home](../README.md) · [中文](#中文) · [Recordings](recordings.md) · [Next · Data pipeline](02_data_pipeline.md)

![Mobile FR3 Duo demonstration, dataset and policy workflow](../replay/media/system.png)

## How the arms moved

An operator demonstrated key motions with two VR controllers. ROS 2 relayed a target pose for each hand. Each arm had its own RMPflow controller. Separate commands drove the grippers, the mobile base and the lift. A coding agent helped translate reference motions into task programs. We checked the resulting replays and varied starting poses for collection.

At 60 physics steps per second, the recorder sampled every second step. Each 30 Hz record paired the camera and tactile observations with 53 state values and 20 command values. The state describes what the robot measured. The command describes the two target tool poses, both gripper targets, base motion and lift height.

## Three moments to inspect

| Demonstration | Frame | What to watch |
| --- | ---: | --- |
| [Door](../replay/media/door-sensors.mp4) | 242 | Follow the right fingertips on the handle. Then watch the left hand take over the push. |
| [Bin](../replay/media/warehouse-sensors.mp4) | 758 | Compare both grippers as they close. Track the rim against the shelf during extraction. |
| [Dishwasher](../replay/media/kitchen-sensors.mp4) | 1,260 | Watch the left fingertips and the rack together. Does the rack move with the hand? |

These frame numbers apply to the sensor videos. The [multi-view recordings](recordings.md) have separate timelines. The browser shows recorded outputs. The [live demonstration branch](06_interactive_scene.md) uses the local USD pack and accepts [VR targets](09_vr.md).

## 中文

操作员先用两只 VR 手柄示范关键动作。ROS 2 将左右手的目标位姿分别送到两套 RMPflow 控制器，各自控制一条机械臂。夹爪、移动底盘和升降柱有独立指令。随后，编程智能体协助将参考动作写成任务程序，经人工回看和调整，再改变初始位姿采集示教。

物理仿真每秒推进 60 步，每两步记录一次。每条记录将七路图像、53 维状态和 20 维指令配到同一个采样时刻。状态反映测量值，指令包含双臂末端目标位姿、两只夹爪目标、底盘速度与升降柱高度。

在[离线回放](04_environment_setup.md#中文)里，开门看第 242 帧右手压把手，再看左手如何接替推门。搬箱从第 758 帧观察两手夹住箱沿，再看箱体何时离架。取盘从第 1260 帧对照左手指垫和上篮的移动。编号只对应传感器回放。

这里介绍的是当时的采集流程。已有本地资产时，从[场景与程序导读](06_interactive_scene.md)进入实时仿真，再按[手柄接入说明](09_vr.md)连接输入。

[下一篇 · 数据处理](02_data_pipeline.md#中文)
