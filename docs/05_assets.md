# Mobile FR3 Duo · 便携 USD 资产包

**使用[完整运行包 v2.1](https://github.com/rui325666/Mobile-Bimanual-Manipulation/releases/tag/v2.1.0) 时无需另外安装资产。** 解压后可直接运行[三个自动实验](12_automatic.md)。本页介绍如何单独加载模型、检查关节和推进物理仿真。 它保留了四个 GelSight Mini 的外壳、指垫、固定连接和内部相机。安装资产后的下一步见[三个 InteractiveScene Demo](06_interactive_scene.md)。光学触觉、VR、RMPflow 和录制均有独立选项。

## 在 Isaac Lab 中打开

已验证环境为 Ubuntu 24.04、Python 3.11、Isaac Sim 5.1、Isaac Lab 2.3。请先激活已有的 Isaac Lab Python 环境，在完整解压后的目录里运行以下命令。无需连接头显、ROS 设备或原始数据盘。

```bash
bash run.sh check
bash run.sh robot
bash run.sh door
bash run.sh warehouse
bash run.sh kitchen
```

每次打开一个窗口，停止当前仿真后再选择下一项。也可以在 Isaac Sim 里用 **File → Open** 打开下面任一根文件。只复制单个 USDA 会丢失子层。若需要放到自己的 USD 场景里，引用 `robot.usda` 中的 `/mobile_fr3_duo_v0_2`，避免将地面等同层环境一起引入。

| 入口 | 对应命令 | 初始状态 |
| --- | --- | --- |
| `robot.usda` | `bash run.sh robot` | 双臂、底盘、升降柱、两只 Robotiq 夹爪和四个指垫 |
| `door.usda` | `bash run.sh door` | 加宽至 1.4 倍的门，门把手使用 SDF 碰撞 |
| `warehouse.usda` | `bash run.sh warehouse` | 对置货架与 2 kg 料箱，38 个箱体碰撞块 |
| `kitchen.usda` | `bash run.sh kitchen` | 机门关闭，盘子位于上篮第 5 槽 |
| `kitchen_vr.usda` | `bash run.sh kitchen_vr` | 原通用厨房手动操作起点 |
| `kitchen_plate_vr_ready.usda` | `bash run.sh kitchen_plate_vr_ready` | 预开门、已拉篮的取盘起点 |

后两个入口名称中的 VR 指起始场景。查看器只做物理步进，并在临时会话层停用控制图、同步整机外观。这些操作不会回写源资产。物理步长为 1/60 秒，空载时关节会在重力和驱动作用下调整。

## 迁移和检查

把**整个解压目录**移动到新位置，或者提取某一场景的完整依赖。检查器会核对 manifest.json 内的 SHA-256、USD 子层与引用、MDL 材质与贴图、机器人主从关节、四块指垫和任务物体。Isaac Sim 自带的 OmniPBR、OmniPBR_Opacity 和 OmniGlass 由 Kit 提供。验证脚本不访问网络。

```bash
bash run.sh check --report checks.json
bash run.sh all --headless --steps 120
python scripts/prepare_assets.py --source . --scene warehouse --portable --output ../warehouse_only
```

`all` 用于含有六个入口的完整包，逐一启动独立进程。提取单场景时始终保留机器人，用 `bash run.sh warehouse --headless --steps 120` 测试上例。输出目录必须是新目录。需要指定解释器时设置 `FR3_PYTHON`，需要选择其他包时设置 `FR3_ASSETS_DIR`。没有这些变量时默认使用当前环境的 `python` 和解压目录。

## Using the asset pack

Activate the Isaac Lab 2.3 / Isaac Sim 5.1 Python environment. Extract the entire folder, then run `bash run.sh check` followed by `bash run.sh door`, `warehouse`, `kitchen` or `robot` with the same launcher. For each scene you can also open the corresponding root USD in Isaac Sim. The commands on this page test scene loading and physics. See [automatic experiments](12_automatic.md#english-quick-start) for complete tasks. The hardware models include four GelSight Mini pads and cameras. Optical synthesis, teleoperation and task control are separate components.

The launcher uses the current Python environment. It never installs software or sets license acceptance flags. Check your Isaac Sim installation if startup asks you to review NVIDIA terms. No external scene database is needed.

### Source checkout

To run the source checkout with the [full runtime](https://github.com/rui325666/Mobile-Bimanual-Manipulation/releases/tag/v2.1.0), point the launcher at the extracted asset directory. Replace the example path with the actual location. This avoids a second copy of the USD files.

在源码仓库中运行时，把下方路径换成已解压的运行包位置。直接在运行包内启动时无需设置这个变量。

```bash
export FR3_ASSETS_DIR="/path/to/FR3-Duo-Runtime-v2.1/isaaclab_fr3_duo/assets"
bash run.sh check
bash run.sh auto door
```

To rebuild from the original files, edit a local copy of `isaaclab_fr3_duo/asset_sources/sources.example.json` named `sources.local.json`. Point the entries to the matching local source folders. The `glass_templates` folder supplies GlassWithVolume.mdl and GlassUtils.mdl. The source checkout contains the input hashes and layer overrides. The portable package only needs its own local files and Kit’s bundled shader library.

```bash
python scripts/prepare_assets.py --inputs sources.local.json --audit
python scripts/prepare_assets.py --inputs sources.local.json --portable --output ../fr3_assets
```

The original models and materials retain their respective terms. See the [third-party notices](../THIRD_PARTY_NOTICES.txt). Third-party redistribution permissions have not been verified.
