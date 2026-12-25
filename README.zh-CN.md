<h1 align="center">移动双臂操作中的力觉与触觉反馈</h1>
<p align="center"><strong>Rui Xue</strong> &nbsp; · &nbsp; Mobile FR3 Duo &nbsp; · &nbsp; Isaac Sim &amp; Isaac Lab</p>
<p align="center">
  <a href="README.md">English</a> &nbsp; · &nbsp; <a href="README.zh-CN.md">中文</a> &nbsp; · &nbsp; <a href="code_structure.md">文件索引</a> &nbsp; · &nbsp; <a href="https://github.com/rui325666/Mobile-Bimanual-Manipulation/archive/refs/heads/main.zip">展示版 ZIP</a><br><br>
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

[运行 Isaac Lab](docs/06_interactive_scene.md) · [同步回放](#同步回放) · [系统架构](#系统架构) · [实验结果](#实验结果) · [自主策略录像](#自主策略录像)

## 同步回放

**[下载 ZIP](https://github.com/rui325666/Mobile-Bimanual-Manipulation/archive/refs/heads/main.zip)，完整解压后用浏览器打开 `replay/zh.html`。** 页面直接读取随包提供的录像和信号，只需要浏览器支持 JavaScript 和 H.264 视频。离线查看无需安装 Isaac Sim、ROS 2，也无需连接头显。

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

## Isaac Lab 仿真

此分支包括三个 InteractiveScene 关节 Demo、四指垫光学触觉、双臂 RMPflow、Quest 与 ROS 2 输入，以及 30 Hz HDF5 采集。**原始 USD 资产和第三方标定文件单独提供。** 需要先准备相应的本地资产。[三个完整自动实验](docs/12_automatic.md)沿用同一套场景和各自的原控制器。

[运行代码 ZIP](https://github.com/rui325666/Mobile-Bimanual-Manipulation/archive/refs/heads/codex/isaaclab-runtime.zip) · [安装资产](docs/05_assets.md) · [逐步导读](docs/06_interactive_scene.md) · [触觉](docs/07_gelsight.md) · [RMPflow](docs/08_rmpflow.md) · [VR](docs/09_vr.md) · [采集](docs/10_recording.md) · [复测](docs/11_validation.md)

```bash
# 使用 Isaac Lab 2.3 和 Isaac Sim 5.1 环境，首次安装时指定已解压的资产目录
python scripts/prepare_assets.py --source /path/to/FR3-Duo-Assets-v1.0
bash run.sh check
bash run.sh auto door
bash run.sh auto warehouse
bash run.sh auto kitchen
# Short joint exercise
bash run.sh demo door
```
