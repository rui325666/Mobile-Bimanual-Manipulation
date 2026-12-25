# 11 · Reproducing the runtime checks / 复现检查

[Scene guide](06_interactive_scene.md) · [GelSight](07_gelsight.md) · [Controller](08_rmpflow.md) · [VR](09_vr.md) · [Recording](10_recording.md)

## Three automatic experiments

See [automatic experiments](12_automatic.md) for the separate physical checks and reference trajectories.

```bash
python scripts/validate_automatic.py --strict --output outputs/three_tasks
```

## Local setup

These are single-robot simulation checks. Use Python 3.11 with Isaac Lab 2.3.0 and Isaac Sim 5.1 on a machine with an NVIDIA RTX GPU. Start with the [local pack instructions](05_assets.md). The source checkout excludes the original USD, textures, calibration data and headset app. The live runtime needs access to those inputs for the corresponding features. Kit manages its own license prompt.

Activate the Isaac Lab Python environment. Check that NumPy, SciPy, PyYAML and h5py import. Full validation also needs the [TacEx optical dependencies](07_gelsight.md). Run from the installation root with a fresh output path. No physical robot, ROS graph or headset is used in this suite.

```bash
python -c 'import numpy, scipy, yaml, h5py'
bash run.sh check
python scripts/validate_runtime.py --output outputs/basic
python scripts/validate_runtime.py --full --all-pads --output outputs/full
```

The [runner](../scripts/validate_runtime.py) checks for a completed JSON result as well as process exit status. It saves logs separately from `results.json`. Verify numeric and seven-view recordings with [verify_episode.py](../scripts/verify_episode.py). `--full` launches 12 processes for simulation, `--all-pads` adds three. If a check fails, inspect its log, then rerun with a new output directory.

## 逐项复测

| 项目 | 检查内容 | 通过标准 |
|---|---|---|
| OpenUSD | 资产完整性、依赖、结构、主从关节与任务刚体 | `bash run.sh check` 检查包内所有入口 |
| 5 个关节 Demo | 三个默认入口和厨房另外两个起点，各 120 步 | 每次均取得 36 个机器人自由度，状态有限，指定关节确实产生位移 |
| 3 个末端控制测试 | 每个场景 240 步，左右手各 240 次求解 | 每臂三维位置误差均值不超过 15 mm，目标抬升 30 mm，第 120 步实际抬升至少 15 mm |
| 1 个 VR 回环 | 仓储场景，模拟手柄目标、底盘速度和升降输入，60 个物理步 | 接收新鲜数据包，双臂完成求解，录制 30 帧七路图像并读回 |
| 6 个触觉测试 | 三个场景逐一测右臂左指，开门场景加测其余三指，每次 12 步 | 第 4 步同时有目标指接触力、光学压入量和像素变化，HDF5 同帧复核通过 |

末端控制检查适用于本项目的短距离空载运动。阈值是这套回归测试的判据。测试不测量完整开门、搬箱、取盘的成功率，也不评估抓力精度。VR 发送端使用本机单调时钟，渲染较慢时可能有过期数据被拒绝，请检查报告中 `accepted`、`rejected`、`timeouts` 与 `hold_steps`。

## 本机结果

[逐项结果 JSON](runtime_checks.json) 记录了 2026 年 12 月 25 日的测试。15 次仿真共运行 1,452 个物理步，10 个 HDF5 文件共存入 426 帧，逐一读回通过。另有 14 个单元测试通过。仓储的联合测试同时启用 RMPflow、模拟手柄、三路 RGB 和四路 GelSight。共收到 314 个命令包，接收 304 个、拒绝 10 个，并记录 2 次超时。该测试验证输入到采集的通路，不代表手柄实时性或真实头显的端到端时延。

## 参考运行

本机在 Ubuntu 24.04、RTX 5060 Laptop、CPU PhysX 60 Hz 环境中，把资产与运行程序装到另一个带空格的路径，清除外部资产、TacEx 和 PYTHONPATH 覆盖，再从该目录启动。下表为一次 240 步运行的实测结果，位置误差是 120 个采样时刻中，实测末端与本帧 TCP 目标间欧氏距离的平均值。测量使用 [tracking](../scripts/validate_runtime.py) 和 HDF5 中记录的量。左右顺序固定。

| 场景 | 左 / 右平均位置误差 mm | 左 / 右第 120 步抬升 mm |
|---|---:|---:|
| 开门 | 5.50 / 5.90 | 25.07 / 24.65 |
| 仓储 | 5.46 / 5.90 | 26.59 / 25.27 |
| 厨房 | 5.14 / 5.93 | 26.21 / 25.14 |

预开门厨房仍可能出现上篮滑动关节初始坐标系警告，厨房微波炉和预开门状态下的洗碗机门有刚体缩放警告。仍需在实际拉篮、取盘时复核。旧 ROS 图在本流程中停用。Kit 载入期间可能仍显示旧节点类型、渲染分辨率或扩展警告。VR 仅做软件回环和适配器检查，真实头显与其他电脑的表现待确认。

## 重新打包

在已有可信本地资产的源码仓库中运行以下命令。若希望包内自带本机的光学代码和 Mini 标定，额外传入 `--tacex /path/to/TacEx`。不要把生成的整包加入 Git。先核对第三方组件的再分发范围。

```bash
python scripts/pack_runtime.py --assets isaaclab_fr3_duo/assets --output ../FR3-Duo-Local --zip
cd ../FR3-Duo-Local
sha256sum --quiet -c SHA256SUMS
bash run.sh demo door --headless --steps 120
```

在有 OpenUSD Python 绑定与本机回环网络的环境中，可以用 `python -m unittest discover -s tests -v` 复查打包、VR 和 HDF5 读写。Isaac Sim 的 pip 安装若未单独暴露 `pxr`，请在对应的 USD Python 环境运行资产测试。
