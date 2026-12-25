# 双臂 RMPflow · 从末端目标到 14 个关节

双臂各用一套 Isaac Sim 原生 `RmpFlow`。两套策略读取同一个 `scene["robot"]`，各自根据七个关节的实测位置和速度求解。运行前先[安装资产包](05_assets.md)，进入项目目录并激活 Isaac Lab 2.3 与 Isaac Sim 5.1 的 Python 环境。

## 先跑一个周期

```bash
bash run.sh demo door --control rmpflow
bash run.sh demo warehouse --control rmpflow --headless --steps 240 --report outputs/warehouse-rmp.json
bash run.sh demo kitchen --control rmpflow --headless --steps 240 --report outputs/kitchen-rmp.json
```

每次执行一条。第一条打开窗口，后两条适合无头验证。报告路径必须还不存在。物理频率为 60 Hz，前 120 步让两侧工具中心点（TCP）的目标沿世界 Z 轴上升 3 cm，后 120 步回到起点。实际运动由求解器和 PhysX 决定，可能有跟踪误差。

在 JSON 的 `rmpflow` 中，`solves` 是左右臂求解总次数，240 步应为 480 次。`peak_target_displacement_m` 是目标相对起点的最大位移，`peak_fk_displacement_m` 是各步求解前由实测关节做正向运动学得到的最大位移。两者均为先左后右，单位米。`clamped_joint_targets` 统计越过硬限位而被截断的单关节目标数量。VR 停止期间只增加 `hold_steps`。

## 按运行顺序读源码

| 步骤 | 文件与函数 | 具体设置 |
| --- | --- | --- |
| 1 | [launch.py 的 main](../isaaclab_fr3_duo/launch.py) | 选择 `--control rmpflow` 或 `--control vr` 时启用 `isaacsim.robot_motion.motion_generation` 及其 Lula 依赖。 |
| 2 | [scenes/robot.py](../isaaclab_fr3_duo/scenes/robot.py) 和 [runtime.py 的 build](../isaaclab_fr3_duo/runtime.py) | `ArticulationCfg` 绑定已有机器人，继承 USD 的驱动参数。`sim.reset()` 后才能从 PhysX 取得关节序号和初始状态。 |
| 3 | [rmpflow.py 的 _model_files](../isaaclab_fr3_duo/controllers/rmpflow.py#L36) | 调用 Isaac Sim 配置加载器查找本机 FR3 的 URDF 和 YAML。在临时目录构建两条独立七轴运动链，采用当前机器人的关节名、位置限位和起始姿态。 |
| 4 | [DualArmRmpFlow 初始化](../isaaclab_fr3_duo/controllers/rmpflow.py#L120) | 初始化两个策略，检查 `left_fr3v2_joint1…7` 和 `right_fr3v2_joint1…7` 顺序，把起始关节角设为冗余姿态参考，按初始 TCP 建立目标。 |
| 5 | [step](../isaaclab_fr3_duo/controllers/rmpflow.py#L181) | 读实测关节和肩部坐标，设置 TCP 目标，调用 `compute_joint_targets`。内部最大子步 0.0034 s，单次 1/60 s 的物理步用五个子步。 |
| 6 | [runtime.py 的 run](../isaaclab_fr3_duo/runtime.py) | 两侧都求解成功后写入 14 轴的位置和速度目标。主循环执行 `scene.write_data_to_sim()`、`sim.step()`、`scene.update(dt)`，再读取下一帧。夹爪、底盘和升降柱保留独立的控制入口。 |

配置文件仅用于初始化策略，退出初始化后自动清理。磁盘上的原始 USD、Isaac Sim 安装文件不变。除 Isaac Lab 自带环境外，控制器使用 NumPy、SciPy 和 PyYAML。若无法加载 FR3 配置，请检查 Isaac Sim 的 `isaacsim.robot_motion.motion_generation` 和 `isaacsim.robot_motion.lula` 扩展是否完整。

[重力补偿](../isaaclab_fr3_duo/controllers/rmpflow.py#L160)使用 PhysX 的广义重力向量。浮动底盘占前 6 项，后 36 项才对应机器人关节。按名字查到 14 个臂关节索引，再写入力矩前馈。环境、升降柱、手指、道具均保留原本的重力与接触物理。测试脚本会比较三维 TCP 指令和实际位置，避免把受重力下沉也算作成功抬升。

## 自己改末端目标

在 [runtime.py](../isaaclab_fr3_duo/runtime.py) 中创建控制器的地方保留 `controller = DualArmRmpFlow(robot, dt)`。在每次物理步进前，下面的调用可以代替 `controller.step(count + 1)`。同一个字典重复发送时，目标保持在同一个偏移量，不会每帧再移动 2 cm。

```python
command = {
    "left":  {"delta_m": [0, 0, 0.02], "rotvec": [0, 0, 0]},
    "right": {"delta_m": [0, 0, 0],    "rotvec": [0, 0, 0.05]},
}
controller.step(count + 1, command)
```

这个字典只供直接调用控制器。网络端的完整 VR 输入还包括夹爪、底盘和升降命令，详见 [receiver.py](../isaaclab_fr3_duo/teleop/receiver.py)。`command=None` 专供周期演示。VR 接收端无新鲜数据或收到停止包时应调用 [hold()](../isaaclab_fr3_duo/controllers/rmpflow.py#L171)，锁定失联时实测臂关节并清零速度前馈。

### 坐标系与记录

- `delta_m` 的单位是米，`rotvec` 是旋转向量，方向为旋转轴，长度为弧度。两者沿复位时的世界轴定义，朝向以左乘方式叠加到初始姿态。
- [随动变换](../isaaclab_fr3_duo/controllers/rmpflow.py#L100)使用每只手臂 `fr3v2_link0` 从复位到当前的实测位姿变化。VR 模式下，底盘转动或升降柱移动会带着目标一起变化。周期演示的目标保持在世界坐标系。
- 该项目采用 Robotiq 夹爪的 TCP，从各自 `fr3v2_link8` 沿局部 +Z 平移 0.15 m，方向不变。URDF 已包含 `link7` 到 `link8` 的 0.107 m，勿重复叠加。
- `controller.targets` 给出指令目标，[tcp_poses(robot)](../isaaclab_fr3_duo/controllers/rmpflow.py#L91) 从实际刚体读取末端。两者均为 `(2, 7)`，先左后右，世界坐标顺序为 `x y z qx qy qz qw`。Isaac Lab 的刚体属性及传入 RMPflow 的四元数顺序为 `qw qx qy qz`。

## 使用范围

这是局部末端跟踪演示，只给两套策略注册各自的七轴手臂。当前没有为 Lula 添加跨臂、门框、货架、洗碗机或负载避障模型。场景中的 PhysX 碰撞保持生效。[完整自动实验](12_automatic.md)各自使用原来的接触策略和任务顺序。

## English quick start

Run one of the commands above from an installed checkout. The native Isaac Sim FR3 configuration is adapted at startup to the two Robotiq TCP frames. Each arm reads measured joints, uses the current shoulder pose and writes seven joint position and velocity targets plus arm gravity compensation. The 240-step example requests a 3 cm vertical round trip. Explicit VR offsets are relative to reset and travel with the chassis and lift. The controller does not register task obstacles or provide inter-arm collision avoidance.
