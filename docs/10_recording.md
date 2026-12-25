# 10 · 采集一次演示并读回

[启动脚本](06_interactive_scene.md) · [GelSight](07_gelsight.md) · [VR](09_vr.md) · [验证](11_validation.md)

## 最小记录

激活带 h5py 的 Isaac Lab 环境。先用关节 Demo 录制两秒，不需要相机或头显。文件采用排他创建，重复运行时换一个文件名即可。

```bash
bash run.sh demo warehouse --headless --steps 120 --record outputs/bin.h5
python scripts/verify_episode.py outputs/bin.h5
```

## 七路画面

激活[光学触觉依赖](07_gelsight.md)。这条命令将右臂左指与运动学测试球短暂接触，验证同一帧的图像变化与接触力。探针只用于验证，常规采集改用 `--tactile`。在没有接触时，四路画面都显示标定背景是正常现象。

```bash
bash run.sh demo door --headless --steps 12 --probe right_left --rgb --record outputs/contact.h5
python scripts/verify_episode.py outputs/contact.h5 --seven --probe right_left
bash run.sh demo kitchen --control rmpflow --tactile --rgb --headless --steps 240 --record outputs/kitchen.h5
python scripts/verify_episode.py outputs/kitchen.h5 --seven
```

录制手柄动作时先看 [VR 双进程说明](09_vr.md)。下面的例子从洗碗机预开门起点采集 600 个物理步，预计产生 300 帧。要让手柄从第一帧就能发送数据，先启动发送端。录制时长按仿真时间计算，实际耗时取决于渲染速度。

```bash
bash run.sh demo kitchen --start ready --control vr --rgb --tactile --steps 600 --record outputs/manual.h5
```

## 顺着一帧读代码

1. [传感器配置](../isaaclab_fr3_duo/recording.py#L18)选择头部、左腕和右腕相机，厨房使用 `head_Camera_square`。四个接触传感器注册在凝胶刚体上，记录力时无需加载光学模型。
2. [主循环](../isaaclab_fr3_duo/runtime.py#L176)先执行动作和物理步进，再读状态。物理频率 60 Hz，仅在第 2、4、6…步采样。每条记录的时间是已完成步数除以 60，首帧为 1/30 秒。
3. [三路 RGB](../isaaclab_fr3_duo/recording.py#L28)在外壳正常可见时读取。[触觉采样](../isaaclab_fr3_duo/tactile/gelsight.py#L87)临时隐藏遮挡深度相机的外观网格，单独渲染后还原。额外渲染不增加物理步。
4. [Sampler.save](../isaaclab_fr3_duo/recording.py#L95)把机器人实测反馈和命令装入两个向量。[Episode.append](../isaaclab_fr3_duo/episode.py#L47)验证后按时间追加，正常结束才写 `complete=True`。发生异常的文件不应直接拿去训练。
5. [独立校验](../scripts/verify_episode.py)检查字段名、关节表、尺寸、有限数、四元数、时间和图像；加 `--probe` 后还检查第 4 步目标指的光学响应与接触力。校验不需要启动 Isaac Sim。

## HDF5 格式 fr3-duo/1

[自动任务](12_automatic.md)会将 `control` 设为 `auto`，记录 `task_success` 和初始化底盘位姿 `initial_base_xy_yaw`。自动任务中的位置和速度目标从 PhysX 读取。速度控制段的目标位置只表示关节参考值。底盘相对位移的两个分量沿世界坐标轴，偏航取相对初始角度。记录在物理步进后采样，动作是这一物理步使用的参考指令。旧采集若采用下一步动作配对，比较时需要另行对齐。

每行对应一个采样时刻，切片范围沿用 Python，右端不包含在内。位置单位为 m，角度为 rad，力为 N，力矩为 N·m。TCP 为末端工具中心点，世界坐标位置后接 `qx,qy,qz,qw`。左右臂依次排列。报告中任务物体位姿单独使用 `x,y,z,qw,qx,qy,qz`。

| 数据集 | 每帧形状 | 来源 |
|---|---|---|
| `state` | 53 | 两臂实测关节 0:14，升降 14，两侧 TCP 15:29，夹爪 29:31，底盘相对位置与偏航 31:34、车体速度 34:37，腕部力与力矩 37:49，指垫接触力 49:53 |
| `action` | 20 | TCP 目标 0:14、夹爪角目标 14:16、底盘速度 16:19、升降高度目标 19 |
| `position_target`、`velocity_target` | 各 36 | 机器人位置与速度目标缓冲，顺序见文件属性 `joint_names`。含被动关节槽位 |
| `step`、`time_s` | 标量 | 已完成物理步及仿真时间 |
| `rgb/{head,left,right}` | 256 × 256 × 3 | 头部及两路腕部 RGB8 |
| `tactile/{left_left,left_right,right_left,right_right}` | 120 × 160 × 3 | 四路 TaximTorch 光学触觉 RGB8 |

腕部反馈来自 link7 所受上游关节反力，包含重力和惯性。指垫读数为每块凝胶与全部物体的合接触力模长，探针报告另算只针对测试球的过滤接触力。关节模式下按命令关节角和实测肩部位姿做[正运动学](../isaaclab_fr3_duo/recording.py#L69)，得到等效 TCP 目标。RMPflow 和 VR 模式直接记录控制器的目标。这里保留了原项目的 53/20 字段顺序，文件容器使用 HDF5。旧版离线网站的导出器需要 LeRobot 数据，不能直接把 HDF5 交给它。

```python
import h5py
import json
with h5py.File("outputs/contact.h5", "r") as episode:
    names = json.loads(episode.attrs["state_names"])
    i = names.index("right_gripper.left_finger_force")
    print(episode["time_s"][1], episode["state"][1, i])
    image = episode["tactile/right_left"][1]
```

## English

Add `--record outputs/new.h5` to a demo to capture numeric state and targets at 30 Hz. Add `--rgb --tactile` for seven image streams. Run the offline verifier above before using a file. Episode attributes contain field and joint names. Position and velocity targets are stored alongside the 53 state and 20 action values. This is a compact HDF5 format for inspection, separate from the historical LeRobot export.
