# 三个完整自动实验 · Automatic experiments

在已安装 [USD 资产](05_assets.md) 的仓库或完整解压包中使用 Python 3.11、Isaac Lab 2.3、Isaac Sim 5.1。需要可用的 NVIDIA 驱动，以及 NumPy、SciPy、PyYAML。录制和批量验证另需 h5py。只用于仿真。每条命令从初始条件开始，完成或失败后退出。

```bash
bash run.sh auto door
bash run.sh auto warehouse
bash run.sh auto kitchen
```

下方命令依次在无窗口模式运行三个任务，并保存各自的报告、日志和记录。请选择一个尚不存在的目录。

```bash
python scripts/validate_automatic.py --output outputs/three_tasks
```

加 `--strict` 还会逐帧核对历史记录的摘要和全部阶段的起始步。三个任务都比较 30 Hz 的 17 个实测量，顺序是左臂七轴、右臂七轴、升降柱、左夹爪、右夹爪。按时间顺序拼接小端 float32 后计算 SHA-256。厨房另核对 60 Hz 的 9 个物体位姿，含初始帧，按 xyz、xyzw 小端 float64 计算。不同版本的求解器、不同硬件或设置可能使严格检查失败。默认检查会分别给出物理结果与历史偏差。

| 历史记录 | 控制阶段 | 验收项 | 30 Hz 帧数 | 用来对照的关键数值 |
|---|---:|---:|---:|---|
| Door_Compact_Bilateral_30Hz | 13 | 7 | 663 | 门扇峰值 95.21°，越框余量 1.4341 m |
| warehouse_040_local_002 | 24 | 10 | 3,665 | 抬升 58.25 mm，抽出 483.77 mm，第二层稳定支撑 |
| kitchen_full_plate_cycle_30hz | 15 | 9 | 3,231 | 上篮拉出 284.98 mm，台面支撑 101.50 s，松爪 101.70 s |

只验证一个场景时，可以单独保存结果和 30 Hz 数值轨迹。重复运行请换文件名。用 `--steps` 设置上限，提前截断会判为失败。厨房从门关闭、上篮收回、盘子在第 5 槽开始。自动模式无须 VR、ROS 2、策略权重或 TacEx 光学渲染。四个物理指垫一直参与碰撞。

```bash
bash run.sh auto door --headless --report outputs/door.json --record outputs/door.h5
python scripts/verify_episode.py outputs/door.h5
```

## 从启动脚本读到物理步进

| 顺序 | 读这里 | 关键操作 |
|---|---|---|
| 1 | [run.sh](../run.sh) → [launch.py](../isaaclab_fr3_duo/launch.py) | 选任务和本地 USD，传入 `--control auto`，启动 Kit。开门额外加载提供 Lula 的扩展。 |
| 2 | [runtime.build](../isaaclab_fr3_duo/runtime.py#L26) → [prepare_stage](../isaaclab_fr3_duo/view_stage.py) | 打开已经组合好的场景，在临时会话层禁用会抢写关节的 ROS 图，按任务准备初始位姿和接触报告。重新打开 USD 时这些改动消失。 |
| 3 | [DoorSceneCfg](../isaaclab_fr3_duo/scenes/door.py) · [WarehouseSceneCfg](../isaaclab_fr3_duo/scenes/warehouse.py) · [KitchenSceneCfg](../isaaclab_fr3_duo/scenes/kitchen.py) | 继承 `InteractiveSceneCfg`，绑定 USD 中已有机器人和物体。每次单环境，`spawn=None` 避免重复创建。门叶、把手和碗篮保留原铰链与滑轨，箱子与盘子分别作为独立刚体。 |
| 4 | [robot.py](../isaaclab_fr3_duo/scenes/robot.py) → [InteractiveScene(cfg)](../isaaclab_fr3_duo/runtime.py#L69) | 注册 36 个自由度。隐式执行器继承 USD 增益，手臂、升降柱、驱动轮及主夹爪由控制器给目标，夹爪联动和被动关节沿用资产中的物理约束。保留原实验起始状态，跳过教学姿态写入。 |
| 5 | [runtime.run](../isaaclab_fr3_duo/runtime.py#L117) → [控制器选择](../isaaclab_fr3_duo/automatic/__init__.py) | 在复位后构造 Task。每步先发指令，再推进一次 60 Hz CPU PhysX，最后更新场景读数和任务反馈。自动控制器沿用原始 Dynamic Control 或 USD Drive 接口，因此不会再调用 `scene.write_data_to_sim()` 覆盖指令。 |
| 6 | [Sampler.save](../isaaclab_fr3_duo/recording.py#L95) → [Episode](../isaaclab_fr3_duo/episode.py) | 每两个物理步采一次实测关节、末端、腰高、底盘、腕力和四垫合力。自动模式直接读取 PhysX 当前驱动目标。动作里的末端位姿由目标关节角做正运动学得到。失败的 HDF5 保留为未完成。 |
| 7 | [validate_automatic.py](../scripts/validate_automatic.py) | 每个场景启用独立进程，检查退出码、日志、任务结果、阶段顺序和 HDF5 时间轴。任一任务出错即停止。每项历史指标的差值保存在 `automatic.reference.delta`，方向为新值减原值。 |

[基础教程](06_interactive_scene.md)里的 `demo` 继续演示单关节。这里的 `auto` 使用原来的任务程序。[RMPflow](08_rmpflow.md) 可独立用于末端跟踪与遥操作。自动实验中的 Lula 逆解、关节路点与反馈控制各有自己的用途，不能把三条流程都理解成 RMPflow 在规划。

### 两个容易忽略的初始化细节

- [pads.py](../isaaclab_fr3_duo/automatic/pads.py) 在会话层恢复四个外壳与胶垫的顺序。原资产包按拟合矩阵计算网格，顶点和初始网格相差最多约 0.93 纳米，足以改变接触求解。随附的 `pad_precision.npz` 只保存单精度网格的整数修正量及校验值。匹配旧网格时跳过，遇到未知网格则停止，避免误改新模型。
- [厨房初始化](../isaaclab_fr3_duo/automatic/kitchen/task.py) 沿用原始录制的 Kit 参数、渲染配置与离屏视口刷新设置。即使无需保存图像，厨房无窗口运行时也会开启相机支持，让复位时的更新与历史实验一致。手动移除这部分设置可能使初始篮筐接触发生微小变化，导致后续夹取失败。

## 1 · 开门通行

从 [task.py](../isaaclab_fr3_duo/automatic/door/task.py) 跟到 [DoorOpenTask.step](../isaaclab_fr3_duo/automatic/door/door_open_task.py#L189)。使用 0.40 m 腰高、双指夹持和紧凑收臂。先等机器人站稳，再由[右臂](../isaaclab_fr3_duo/automatic/door/door_compact_right.py#L96)结合 [Lula 运动学](../isaaclab_fr3_duo/automatic/kinematics.py)接近、对齐、夹住把手、压下并推门。[左臂与底盘](../isaaclab_fr3_duo/automatic/door/door_compact_passage.py#L55)接力推门，右臂松开并收回，整车越过门框并停车。接触回调检查阻挡，报告把手转角、接力角、门扇峰值和车体越框余量。[原始对照](../isaaclab_fr3_duo/automatic/door/reference.json)

## 2 · 搬箱上架

[任务准备](../isaaclab_fr3_duo/automatic/warehouse/task.py)叠加左臂镜像层和[原起始偏移](../isaaclab_fr3_duo/automatic/warehouse/spawn.json)。[轨迹重定向](../isaaclab_fr3_duo/automatic/warehouse/retarget.py)把原始抓取路点对准当前箱体。[取箱](../isaaclab_fr3_duo/automatic/warehouse/source_pick.py)要求双手同时闭合、抬升时四垫同时接触、抽出时无箱体或夹爪擦架。随后[底盘](../isaaclab_fr3_duo/automatic/warehouse/drive.py)后退并转向对面货架，[双臂](../isaaclab_fr3_duo/automatic/warehouse/place.py)对准第二层、插入、下放、松手及撤回。[终检](../isaaclab_fr3_duo/automatic/warehouse/transfer.py#L102)验证四角、指尖距离和至少 1 秒稳定支撑。[原始对照](../isaaclab_fr3_duo/automatic/warehouse/reference.json)

## 3 · 洗碗机取盘

[任务准备](../isaaclab_fr3_duo/automatic/kitchen/task.py)检查闭门与第 5 槽位置。[FullPlateCycle](../isaaclab_fr3_duo/automatic/kitchen/full_cycle.py#L60)在同一次仿真里串起[开门与拉篮](../isaaclab_fr3_duo/automatic/kitchen/door_skill.py)、[间隙检查](../isaaclab_fr3_duo/automatic/kitchen/rack_clearance.py)、[取盘与搬运](../isaaclab_fr3_duo/automatic/kitchen/plate_transfer.py)。右夹爪夹盘端平后，机器人关门回篮，升腰转向灶台，盘子受到台面支撑后才松爪。[九项判据](../isaaclab_fr3_duo/automatic/kitchen/monitor.py)包括搬运期间是否持稳、松手顺序和最后两秒漂移。[原始对照](../isaaclab_fr3_duo/automatic/kitchen/reference.json)

## 怎样读报告

`steps` 是实际推进的物理步数，`automatic.steps` 是任务内部计数。搬箱在下一次发指令之前检查支撑是否稳定，可能比物理步多 1 次检查。厨房在步进后判定完成，奇数步结束时最后一条 30 Hz 记录比终值早 1/60 秒。`automatic.checks` 逐项记录是否完成，`same_phase_order` 比对阶段名称和顺序。批量汇总中的 `max_phase_shift_steps` 是阶段起点的最大偏移。判断复现程度时请同时查看数值差异。

原始参考 JSON 仅用于对照。控制输入是程序、几何模型、起始偏移及关节运动计划。门、箱子和盘子的实测轨迹由运行时的碰撞、关节约束与重力产生。这里覆盖的是三个指定初态。其他初态、VR 操作、七路图像和实机表现需分别评估。

## English quick start

Use an unpacked local bundle or install the [assets](05_assets.md) first. Run the three `auto` commands above to watch each experiment. Use `python scripts/validate_automatic.py --output outputs/three_tasks` to run them sequentially in separate headless processes. Each produces a log, JSON report and 30 Hz numerical HDF5 episode. Add `--strict` to require matching phase timing, 17 measured joints per sample, and all nine tracked kitchen poses at 60 Hz. The controllers use the original fixed initial conditions, reference motor plans and live physics. Reference outcome files are consulted for reporting only. Inspect individual checks, phase timing and numerical differences together. Simulation only.
