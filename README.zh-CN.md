<h1 align="center">移动双臂操作中的力觉与触觉反馈</h1>
<p align="center"><strong>Rui Xue</strong> &nbsp; · &nbsp; Mobile FR3 Duo &nbsp; · &nbsp; Isaac Sim &amp; Isaac Lab</p>
<p align="center">
  <a href="README.md">English</a> &nbsp; · &nbsp; <a href="README.zh-CN.md">中文</a> &nbsp; · &nbsp; <a href="code_structure.md">文件索引</a> &nbsp; · &nbsp; <a href="https://github.com/rui325666/Mobile-Bimanual-Manipulation/archive/refs/heads/main.zip">源码与回放 ZIP</a> &nbsp; · &nbsp; <a href="https://github.com/rui325666/Mobile-Bimanual-Manipulation/releases/download/v2.1.0/FR3-Duo-Runtime-v2.1.zip"><strong>完整运行包 v2.1</strong></a><br><br>
  <a href="docs/04_environment_setup.md#中文"><img src="img/readme/replay-zh.svg" height="33" alt="同步回放"></a>
  <a href="#实验结果"><img src="img/readme/results-zh.svg" height="33" alt="实验结果"></a>
  <a href="docs/recordings.md"><img src="img/readme/videos-zh.svg" height="33" alt="录像索引"></a>
  <a href="#系统架构"><img src="img/readme/system-zh.svg" height="33" alt="系统架构"></a>
</p>

<p align="center">
  <a href="docs/recordings.md"><img width="1064" src="img/readme/overview.gif" alt="仿真中的移动双臂机器人依次演示开门通行、跨架搬箱和洗碗机取盘"></a><br>
  <em>三项任务的加速示教 · 验收 320 条 · 873,391 帧 · 3 种 VLA 策略</em><br>
  <a href="replay/media/door.mp4">开门通行</a> &nbsp; · &nbsp; <a href="replay/media/warehouse.mp4">跨架搬箱</a> &nbsp; · &nbsp; <a href="replay/media/kitchen.mp4">洗碗机取盘</a>
</p>

**两只夹爪都合上了，箱子的重量究竟在机器人手里，还是仍由货架承担？**

腕部相机能看到两根手指夹住了箱沿。四块触觉指垫能显示接触发生在哪里。等机械臂开始上抬，再看箱子有没有跟着动。即使两只夹爪始终闭合，只要一侧打滑，箱子就可能倾斜。

我们在仿真中研究了三种双手配合方式。过门时，左手接替右手支撑门板。搬箱时，两只手一起接住箱子的重量。取盘时，右手要一直握住盘子，让左手腾出来关上洗碗机门。

[运行 Isaac Lab](#isaac-lab-仿真) · [同步回放](#同步回放) · [系统架构](#系统架构) · [实验结果](#实验结果) · [自主策略录像](#自主策略录像)

## Isaac Lab 仿真

**[下载完整运行包 · v2.1 · 842 MiB](https://github.com/rui325666/Mobile-Bimanual-Manipulation/releases/download/v2.1.0/FR3-Duo-Runtime-v2.1.zip)** · [SHA-256 校验文件](https://github.com/rui325666/Mobile-Bimanual-Manipulation/releases/download/v2.1.0/FR3-Duo-Runtime-v2.1.zip.sha256) · [发布说明](https://github.com/rui325666/Mobile-Bimanual-Manipulation/releases/tag/v2.1.0) · [第三方组件说明](THIRD_PARTY_NOTICES.txt)

要在仿真里跑机器人，请选 `FR3-Duo-Runtime-v2.1.zip`。包内含 Mobile FR3 Duo、三个 USD 场景、任务控制器，以及可选的 TacEx 代码和 GelSight 标定文件。GitHub 自动生成的 **Source code** 和 **Code → Download ZIP** 不含场景资产及标定。只想看录像和传感器曲线，可以直接用[同步回放](#同步回放)。

**1. 准备环境并检查资产。** 验证环境为 Ubuntu 24.04、NVIDIA 驱动、Python 3.11、Isaac Sim 5.1 和 Isaac Lab 2.3。仿真环境需自行安装。激活装有 NumPy、SciPy、PyYAML 的 Isaac Lab 环境，把 ZIP 和[校验文件](https://github.com/rui325666/Mobile-Bimanual-Manipulation/releases/download/v2.1.0/FR3-Duo-Runtime-v2.1.zip.sha256)保存在同一目录，然后在该目录执行以下命令。

```bash
sha256sum -c FR3-Duo-Runtime-v2.1.zip.sha256
unzip -q FR3-Duo-Runtime-v2.1.zip
cd FR3-Duo-Runtime-v2.1
bash run.sh check
```

**2. 选择一个自动实验。** 每条命令都会从指定初态启动仿真，流程结束后自动退出。四个指垫参与物理碰撞，无需头显、ROS 2、光学触觉渲染或策略权重。

| 自动实验 | 启动命令 | 观察重点 |
| --- | --- | --- |
| 开门通行 | `bash run.sh auto door` | 左手接替右手推门，底盘通过门框。 |
| 搬箱上架 | `bash run.sh auto warehouse` | 双臂抬箱，搬到对面货架的第二层，箱子放稳后松爪。 |
| 洗碗机取盘 | `bash run.sh auto kitchen` | 开门、拉出上篮、取盘、回篮关门，最后把盘子放到台面上。 |

无窗口运行时在命令末尾加 `--headless`。设置过短的步数上限会提前中断实验。只看关节教学动作可用 `bash run.sh demo door`。

**3. 依次复测三个实验（可选）。** 另需安装 `h5py`。每次请选择一个新目录。[验证脚本](scripts/validate_automatic.py)会依次在无窗口模式下运行，保存日志、JSON 报告和 30 Hz HDF5 轨迹。

```bash
python scripts/validate_automatic.py --output outputs/three_tasks
```

在命令末尾加 `--strict` 可进一步核对原始实验的阶段时序和实测轨迹。硬件或求解器版本差异可能影响严格比对结果。[验收记录](docs/automatic_checks.json) · [三个实验的控制流程](docs/12_automatic.md) · [在源码仓库中使用运行包](docs/05_assets.md#source-checkout)

[场景导读](docs/06_interactive_scene.md) · [GelSight](docs/07_gelsight.md) · [RMPflow](docs/08_rmpflow.md) · [VR](docs/09_vr.md) · [采集](docs/10_recording.md) · [复测](docs/11_validation.md)

## 同步回放

**[下载源码与回放 ZIP](https://github.com/rui325666/Mobile-Bimanual-Manipulation/archive/refs/heads/main.zip)，完整解压后用浏览器打开 `replay/zh.html`。** 页面直接读取随包提供的录像和信号，只需要浏览器支持 JavaScript 和 H.264 视频。离线查看无需安装 Isaac Sim、ROS 2，也无需连接头显。

建议先看一次搬箱。

1. 选择「货架搬箱」，点击「夹住箱沿」，对照左右两手的四块指垫。
2. 选择「夹爪关节角」，把时间轴从第 24 秒拖到第 30 秒。停在同一帧，切换到「腕部合力」，观察两只手的读数。
3. 跳到「松开」，观察夹爪张开后，料箱是否稳稳留在目标货架上。

上述时间点对应传感器回放。首页的多视角录像来自独立导出，时间轴可能不同。

| 任务 | 验收入库的示教 | 记录帧数 | 七路图像样例 | 场景与轨迹 |
| --- | ---: | ---: | --- | --- |
| 开门通行 | 100 | 91,936 | [22.1 秒](replay/media/door-sensors.mp4) | [换手与通行](img/scenes/task-1.png) |
| 跨架搬箱 | 120 | 458,355 | [122.2 秒](replay/media/warehouse-sensors.mp4) | [货架与运输路径](img/scenes/task-2.png) |
| 洗碗机取盘 | 100 | 323,100 | [107.7 秒](replay/media/kitchen-sensors.mp4) | [上篮与餐盘](img/scenes/task-3.png) |
| **合计** | **320** | **873,391** | **30 Hz** | [示教统计 CSV](replay/data/dataset.csv) |

每条回放都同步展示头部和双腕相机、四路仿真 GelSight 图像、两腕力觉读数、夹爪开合、双臂关节角和升降柱高度。腕部曲线表示关节反力或力矩的模长，包含重力和惯性影响。四块指垫的接触力来自 PhysX 单独读数。

## 系统架构

[![从 VR 遥操作、示教采集到三个模型微调与闭环仿真](replay/media/system.png)](replay/media/system.png)

**示教生成。** 操作员先用 VR 手柄示范关键动作。ROS 2 把左右手目标传给两套 RMPflow 控制器，夹爪、移动底盘和升降柱各自接收指令。随后，编程智能体协助把参考动作写成任务程序，经人工回看和调整，再改变初始条件批量采集示教。

**同步记录。** 仿真每秒推进 60 步，每两步记录一次图像、53 维状态与 20 维控制指令。指令包含左右末端目标位姿、两只夹爪目标、底盘速度和升降柱高度。同一条轨迹中的任务指令保持不变。

**闭环执行。** 三种视觉语言动作策略分别在每项任务上微调。机器人先执行预测动作序列的前几步，再根据新的图像和状态继续预测。图中用搬箱说明输入配置。开门时，LingBot-VLA + Touch 使用右手的指尖触觉历史。

## 实验结果

门已经推开，机器人仍有可能卡在门框里。论文中 ForceVLA 和 LingBot-VLA + Touch 各有 16 次完成换手。左手接替右手之后，前者有 8 次顺利通过，后者有 12 次。

| 策略 | 开门通行 | 跨架搬箱 | 洗碗机取盘 |
| --- | ---: | ---: | ---: |
| π₀.₅ | 4/20（20%） | 3/20（15%） | 1/20（5%） |
| ForceVLA | 8/20（40%） | 5/20（25%） | **2/20（10%）** |
| LingBot-VLA + Touch | **12/20（60%）** | **6/20（30%）** | **2/20（10%）** |

*数字摘自硕士论文 v17 第七章。录像按动作现象从不同历史批次选取，无法用这些片段逐条复算上表。 [数据来源与限制](docs/03_evaluation.md#evidence) · [完成率 CSV](replay/data/trials.csv) · [分阶段 CSV](replay/data/stages.csv)*

三个策略都接收双腕力和力矩。预训练、状态表示和动作解码也存在差异，因此这些结果可用于比较完整策略，无法单独量化某个传感器带来的提升。

## 自主策略录像

点击表内链接可查看或下载 MP4。模型训练步数和部分初始条件不同。厨房三段均截取放盘动作，片段第 3 秒对应餐盘首次接触台面。

| 任务 | π₀.₅ | ForceVLA | LingBot-VLA + Touch |
| --- | --- | --- | --- |
| 过门 | [超时](replay/media/policies/door-pi05.mp4) | [穿过门框](replay/media/passage.mp4) | [穿过门框](replay/media/policies/door-touch.mp4) |
| 搬箱 | [没夹到箱沿](replay/media/policies/warehouse-pi05.mp4) | [放稳料箱](replay/media/policies/warehouse-force.mp4) | [运输中掉箱](replay/media/policies/warehouse-touch.mp4) |
| 放盘 | [松爪 · 40k](replay/media/policies/kitchen-pi05.mp4) | [松爪 · 40k](replay/media/policies/kitchen-force.mp4) | [松爪 · 60k](replay/media/policies/kitchen-touch.mp4) |

**机器人又试了一次，物体跟着动了吗？** 在[搬箱对照](replay/media/retry.mp4)中，机器人抓空后重新张爪，又合拢了一次，箱子仍留在架上。在[拉篮对照](replay/media/rack.mp4)中，同一策略在一次试验中让上篮最多移动 22 毫米，另一次则拉出超过 240 毫米。重新尝试、恢复有效接触和完成任务是三个不同的观察结果。

[录像索引](docs/recordings.md) · [离线回放指南](docs/04_environment_setup.md#中文)

## 文档与发布范围

| 想了解什么 | 从哪里看 |
| --- | --- |
| 双手目标怎样传给机械臂，怎样采集示教 | [01 · 遥操作与记录](docs/01_teleoperation.md#中文) |
| 触觉图像怎样与腕力、关节角对齐 | [02 · 数据处理](docs/02_data_pipeline.md#中文) |
| 怎样读阶段计数，哪些录像可以比较 | [03 · 评测方法](docs/03_evaluation.md#中文) |
| 怎样离线查看、检查下载是否完整 | [04 · 回放环境](docs/04_environment_setup.md#中文) |

`docs/` 收录指南与录像索引，`img/` 存放动图和任务图，`replay/` 包含完整的离线网页、20 段录像、3 条同步示教和汇总表。[文件索引](code_structure.md)列出了各模块的入口。

完整示教集共 320 条。离线回放每个任务提供一条同步样例，完整训练数据与模型权重另行保存。
