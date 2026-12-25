# 从一份 USD 到一条会动的手臂

[资产准备](05_assets.md) · [四指垫](07_gelsight.md) · [双臂 RMPflow](08_rmpflow.md) · [VR](09_vr.md) · [录制](10_recording.md) · [复测](11_validation.md)

第一次读，建议只跟开门场景的右夹爪。运行下面第一条命令看关节动作，然后打开 [door.py](../isaaclab_fr3_duo/scenes/door.py#L11) 看场景里有哪些对象。读完第 4 节，再换仓储和厨房。

```bash
bash run.sh demo door
bash run.sh demo warehouse
bash run.sh demo kitchen
```

在本地完整包或已装好 2.1 资产的仓库根目录执行，一次运行一个。环境为 Python 3.11、Isaac Sim 5.1、Isaac Lab 2.3。没有显示器时在命令末尾加 `--headless --steps 120`。原来的 `bash run.sh door` 仍然只检查 USD 加载与物理步进。加上 `demo` 运行教学动作。加上 [`auto`](12_automatic.md) 则进入同一套 InteractiveScene 中的完整实验。

## 1 · 场景里有什么

三个配置都直接继承 `InteractiveSceneCfg`。以仓储为例，先读[完整定义](../isaaclab_fr3_duo/scenes/warehouse.py#L9)。

```python
@configclass
class WarehouseSceneCfg(InteractiveSceneCfg):
    robot = ROBOT_CFG.copy()
    left_shelf = AssetBaseCfg(prim_path="/World/HeavyDutySteelShelving_Left", spawn=None)
    right_shelf = AssetBaseCfg(prim_path="/World/HeavyDutySteelShelving_Right", spawn=None)
    box = RigidObjectCfg(prim_path="/World/LogisticBox_01", spawn=None)
```

- 左边的名字给 Python 用。写 `box = ...`，后面便能通过 `scene["box"]` 找到料箱。
- `prim_path` 是当前 USD Stage 里的节点路径。它跟硬盘上的文件路径是两件事。
- `spawn=None` 让 Isaac Lab 连接 Stage 里已经存在的节点。房间、地面、灯和机器人都来自 2.1 的组合 USD。
- `AssetBaseCfg` 给货架、门扇、把手等对象提供位姿访问。料箱和盘子是独立刚体，用 `RigidObjectCfg` 读取物理状态。机器人有相连的刚体和关节，使用 `ArticulationCfg`。
- `copy()` 让各个配置分别修改初始状态。按场景读取升降高度时，不会把仓储参数带进厨房。

你之前的木球示例在空 Stage 里用 `spawn=UsdFileCfg(usd_path=...)` 创建新对象。这三份 USD 根层里，`/World` 和 `/mobile_fr3_duo_v0_2` 是并列节点。若只引用默认的 `/World`，会漏掉机器人。这里先打开完整根层，再连接具体节点。要学习如何从空白位置创建新物体，直接看[接触探针的 SphereCfg 和 RigidObjectCfg](../isaaclab_fr3_duo/tactile/gelsight.py#L70)，里面设置了半径、初始位置、碰撞、材质和接触传感器。

## 2 · 启动顺序

| 步骤 | 源码入口 | 这一段设置了什么 |
|---|---|---|
| 1 | [run.sh](../run.sh#L12) → [开门入口](../isaaclab_fr3_duo/demos/door.py#L10) | 找到当前包或 `FR3_ASSETS_DIR`，以 Python 模块方式运行，传入任务名 `door`。 |
| 2 | [launch.options](../isaaclab_fr3_duo/launch.py#L11) | 选择 USD、控制模式、GUI、物理步数、传感器和输出位置。 |
| 3 | [launch.main](../isaaclab_fr3_duo/launch.py#L61) | 先创建 `AppLauncher`。需要图像时启用相机，需要末端控制时加载运动生成扩展。随后导入依赖 Kit 的模块。 |
| 4 | [runtime.build](../isaaclab_fr3_duo/runtime.py#L26) → [prepare_stage](../isaaclab_fr3_duo/view_stage.py#L32) | `open_stage` 打开组合 USD。在临时会话层停用旧 ROS 控制图、检查任务对象、恢复机器人外观。退出时不写回原文件。 |
| 5 | [SimulationContext](../isaaclab_fr3_duo/runtime.py#L46) | 物理步长 1/60 s，CPU PhysX。仓储复用 `/World/PhysicsScene`，开门和厨房复用 `/physicsScene`。关闭 Fabric 的独立位姿同步，保证视觉与刚体一致。渲染仍需要 GPU。 |
| 6 | [选择 SceneCfg](../isaaclab_fr3_duo/runtime.py#L56) → [配置关节初值](../isaaclab_fr3_duo/scenes/robot.py#L28) | 选场景类，创建一个环境。按 USD 读取升降、手臂和夹爪起点，再挂载可选传感器。 |
| 7 | [实例化与复位](../isaaclab_fr3_duo/runtime.py#L69) | `scene = InteractiveScene(cfg)` 创建运行对象。`sim.reset()` 初始化物理句柄，`scene.reset()` 重置内部缓冲，再显式设置第一帧保持目标。 |
| 8 | [运行入口](../isaaclab_fr3_duo/runtime.py#L117) → [控制循环](../isaaclab_fr3_duo/runtime.py#L155) | 用 `scene["robot"]` 取出机器人，计算动作、提交给仿真器、推进一个物理步、读取新状态。 |
| 9 | [采样](../isaaclab_fr3_duo/runtime.py#L188) → [HDF5](../isaaclab_fr3_duo/episode.py#L47) | 按需读取三路 RGB、四路触觉和关节反馈。每两个物理步写入一次记录。 |

配置里 `num_envs=1`、`env_spacing=3.0`、`replicate_physics=False`。现有路径指向同一台完整机器人。要扩展到并行训练，需先重构 USD 的命名空间、引用和物理场景。单独把 1 改成 128 不会得到 128 台独立机器人。

## 3 · 主动关节和从动关节在哪里设置

[robot.py](../isaaclab_fr3_duo/scenes/robot.py#L18) 指向机器人根节点，并用 `articulation_root_prim_path="/base_link"` 明确指定关节系统。隐式执行器的刚度、阻尼均设为 `None`，继续使用各自 USD 里的驱动参数。例如同一根升降柱在仓储任务和厨房任务中刚度不同。为所有关节注册执行器不会使每个关节都获得独立的驱动力。

| 部位 | 关节或约束 | 指令来源 |
|---|---|---|
| 两条手臂 | `left_fr3v2_joint1…7`、`right_fr3v2_joint1…7` | Demo 选定关节，或由两套 RMPflow 求出位置和速度目标 |
| 两个夹爪 | `left_right_finger_joint`、`right_right_finger_joint` | 每只夹爪只给一个主关节写闭合目标 |
| 夹爪从动部分 | 每侧五个关节 | USD 的 PhysX Mimic 约束定义 `referenceJoint` 和 `gearing`，[检查脚本](../scripts/scene_contract.py#L130)读取这些关系 |
| 升降柱 | `franka_spine_vertical_joint` | 以米为单位，范围 0–0.85 m。开门和仓储起点 0.40 m，厨房常规起点 0.08 m |
| 底盘 | `tmrv0_2_joint_0/2` 为转向，`1/3` 为滚轮 | [速度分解](../isaaclab_fr3_duo/controllers/mobile.py#L29)写转向角与滚轮角速度 |

**为何要处理零位**　开门、仓储和厨房手动起点中，模型对整条手臂写入全零初值。FR3 的 J4 上限约 −6.7°，J6 下限约 25.2°。这时改用闭门厨房的准备姿态 `[0, -0.4, 0, -1.55, 0, 1.35, 0]` rad，更新临时层里的状态与驱动目标。预开门取盘入口保留自己的非零姿态。角度在 USD 中使用度，在 Isaac Lab 的张量里使用弧度。

## 4 · 追踪右夹爪的第一条命令

打开[开门 Demo](../isaaclab_fr3_duo/demos/door.py#L5)，找到 `right_right_finger_joint`。第一个 right 指右臂，第二个 right 是该夹爪的主指。第 60 步时，`phase` 达到 1，夹爪目标相对起点增加 15°，即约 0.262 rad。第 120 步回到起点。

1. [JointDemo 初始化](../isaaclab_fr3_duo/runtime.py#L96)根据名字找关节索引，保存场景起点。
2. [JointDemo.step](../isaaclab_fr3_duo/runtime.py#L104)按仿真时钟计算平滑往返曲线，将增量加到起点，再用 `set_joint_position_target` 写入目标缓冲。
3. [物理步进](../isaaclab_fr3_duo/runtime.py#L176)按下面三行的次序执行。物理引擎在这一步处理电机、碰撞、重力和 Mimic 联动。
4. [录制采样](../isaaclab_fr3_duo/recording.py#L95)分别读取实测关节位置和目标位置。回放时可比较同一帧的 `state[30]` 与 `action[15]`，两者都表示右夹爪角，单位 rad，索引从零开始。

```python
scene.write_data_to_sim()                  # 把缓存中的动作交给物理引擎
sim.step(render=not args.headless)         # 示意简写，开启传感器时无窗口也需要渲染
scene.update(dt)                           # 刷新机器人、刚体与传感器状态
```

## 5 · 换场景时改哪里

| 场景 | 场景与任务物体 | 动作函数 | 一个周期内的目标变化 |
|---|---|---|---|
| 开门 | [DoorSceneCfg](../isaaclab_fr3_duo/scenes/door.py#L12) · 门扇、把手 | [door.targets](../isaaclab_fr3_duo/demos/door.py#L5) | 右腕 J7 转 −0.24 rad，右夹爪闭合 15° |
| 仓储 | [WarehouseSceneCfg](../isaaclab_fr3_duo/scenes/warehouse.py#L10) · 双货架、料箱 | [warehouse.targets](../isaaclab_fr3_duo/demos/warehouse.py#L5) | 两只夹爪各闭合 12°，升降柱抬高 4 cm |
| 厨房 | [KitchenSceneCfg](../isaaclab_fr3_duo/scenes/kitchen.py#L12) · 洗碗机门、上篮、盘子 | [kitchen.targets](../isaaclab_fr3_duo/demos/kitchen.py#L5) | 左腕 J7 转 0.20 rad，左夹爪闭合 10° |

```bash
bash run.sh demo kitchen --start closed
bash run.sh demo kitchen --start manual
bash run.sh demo kitchen --start ready --control hold
```

三个起点分别打开 `kitchen.usda`、`kitchen_vr.usda`、`kitchen_plate_vr_ready.usda`。文件名里的 VR 表示初始场景。真正接收手柄输入要显式使用 `--control vr`。进入预开门状态后建议先用 hold 观察，再开始操作。

## 6 · 从零搭一个新实验

从仓储例子开始。先给新任务准备一个组合 USD，在 Isaac Sim 的 Stage 树核对机器人、独立刚体、灯光和 PhysicsScene 路径。复制 [warehouse.py 场景定义](../isaaclab_fr3_duo/scenes/warehouse.py)，改对象名和 Prim 路径。新增物体可用 `spawn=UsdFileCfg(usd_path=...)` 加载，已有物体用 `spawn=None`。复制[仓储动作函数](../isaaclab_fr3_duo/demos/warehouse.py)，只更改需要移动的关节和增量。

随后更新 [TASKS 映射](../isaaclab_fr3_duo/runtime.py#L19)、[命令分发](../run.sh#L12)、[视角和任务检查](../isaaclab_fr3_duo/view_stage.py#L19)及 [PhysicsScene 选择](../isaaclab_fr3_duo/runtime.py#L46)。若要纳入资产校验和分包，同步维护 [ROOTS](../scripts/check_assets.py) 与 [检查规则](../scripts/scene_contract.py)。先运行 `--control hold`，再试一个关节，最后接传感器和末端控制。三个 Demo 用来验证场景和控制链路。下一步见[完整自动实验](12_automatic.md)，其中沿用相同的场景配置。

## English quick start

Follow [asset setup](05_assets.md). From the project root run `bash run.sh demo door`, replacing `door` with `warehouse` or `kitchen` as needed. Choose `--control hold` for the initial pose, `--control demo` for a two-second joint exercise, `--control rmpflow` for a dual-arm TCP exercise, or `--control vr` for live targets. Use `--headless --steps 120` for a finite run. For the three kitchen poses choose `--start closed|manual|ready`. These single-environment exercises verify the control path. Use [auto](12_automatic.md) for the full tasks.
