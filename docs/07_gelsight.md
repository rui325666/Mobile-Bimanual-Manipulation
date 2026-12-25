# 07 · GelSight Mini 四指垫成像

[场景资产](05_assets.md) · [传感器与探针](../isaaclab_fr3_duo/tactile/gelsight.py) · [Taxim 光学计算](../isaaclab_fr3_duo/tactile/optics.py) · [English](#english)

`--tactile` 打开四颗已有的指垫相机，读取仿真深度，再用 TacEx 的 TaximTorch 和 GelSight Mini 标定生成彩色触觉图。普通 Demo 不需要安装这项可选依赖。这里使用刚体接触和光学模型，没有启用软体有限元、标记点跟踪或真实硬件。

## 1. 准备可选依赖

本地整包若有 `optional/TacEx`，将自动从中加载光学模型和标定，仍需安装匹配的 PyTorch、torchvision、torch-scatter。显式设置的 `TACEX_ROOT` 优先级最高。

源码安装时先按 [资产说明](05_assets.md) 放好场景包，激活 Isaac Lab 的 Python 环境。若已有可用的 `tacex` 和 `tacex_assets` 源码安装，可直接做下一节的 CPU 测试。若需独立获取，请从可信来源取得 [TacEx](https://github.com/DH-Ng/TacEx)。下例使用原实验迁移时的上游基线，需安装 Git LFS。在本仓库根目录执行。

```bash
git clone https://github.com/DH-Ng/TacEx.git ../TacEx
git -C ../TacEx checkout f2051944e469a961241271fbf6fb60e272fc336b
git -C ../TacEx lfs pull
export TACEX_ROOT="$(cd ../TacEx && pwd)"
python -c 'import torch, torchvision; print(torch.__version__, torch.version.cuda, torchvision.__version__)'
```

`TACEX_ROOT` 应指向包含 `source/` 的 TacEx 根目录。指定后优先使用该目录，不需要安装整个 TacEx 扩展。只使用可信代码及标定文件，模型会加载包含 Python 对象的 NumPy 数据。

本机组合为 Python 3.11、PyTorch 2.7.0+cu128、torchvision 0.22.0、torch-scatter 2.1.2+pt27cu128。若前两项 PyTorch 组件与此匹配且还缺 torch-scatter，可运行以下命令。其他版本请匹配当前环境的 PyTorch 与 CUDA，不要替换 Isaac Lab 依赖。

```bash
python -m pip install --no-deps --only-binary=:all: torch-scatter==2.1.2+pt27cu128 \
  -f https://data.pyg.org/whl/torch-2.7.0+cu128.html
```

## 2. 分开验证标定、相机和接触

```bash
python -m isaaclab_fr3_duo.tactile.optics
bash run.sh demo door --probe --headless --steps 12
bash run.sh demo warehouse --tactile --headless --steps 120
bash run.sh demo kitchen --tactile --rgb --record outputs/kitchen.h5 --headless --steps 120
```

1. 第一条仅在 CPU 上输入合成深度，核对标定文件、图像尺寸和 0、0.5、1.5、2.5 mm 的压入量。它不启动 Isaac Sim。
2. 第二条自动打开相机并保持机器人姿态，至少需要 8 个物理步。先采集空载基线，再把半径 4 mm 的运动学球移到右臂左指的相机前方，短暂接触后移走。如果第 3 步手指在复位后仍有移动，探针尚未产生接触响应，就将球沿光轴向指垫再推进 1 mm。第 4 步对应 30 Hz 录制的第二个样本，这一步要同时满足三个条件。探针与目标指垫之间的接触力大于零，光学压入量大于零，且触觉图像相对基线有像素变化。球体是专门的验证道具，测得的峰值力不能作为抓取力标定。
3. 后两条可替换成任一场景。录制路径需要使用新文件。未接触时四路可能呈现相同的标定背景，判断传感器是否响应请使用探针测试。无窗口运行仍需要支持 RTX 的渲染设备。

默认探针位置是 `right_left`。例如，下列命令改测左臂右指，同时打印前 9 次读数中探针相对相机的坐标、接触力、四路深度最小值和有效像素数。空载时无回波会显示 `inf`。判定报告里的 `contact_frames` 是同时满足物理和光学条件的帧数，`changed_pixels` 是相对基线变化的最大像素数。

```bash
FR3_PROBE_DEBUG=1 bash run.sh demo door --probe left_right --headless --steps 10
```

## 3. 对着代码看每一步

| 顺序 | 代码入口 | 作用 |
|---|---|---|
| 1 | [launch.py](../isaaclab_fr3_duo/launch.py) | 在启动 Kit 前选择 `enable_cameras=True`，之后才导入依赖仿真环境的模块。 |
| 2 | [runtime.py](../isaaclab_fr3_duo/runtime.py) | 打开完整 USD，创建单环境配置。在 `InteractiveScene(cfg)` 前调用 `add_gelsight(cfg)`。 |
| 3 | [gelsight.py](../isaaclab_fr3_duo/tactile/gelsight.py) | 给每个 `gelsight_mini_case_…/Camera` 注册一个 `TiledCameraCfg(spawn=None)`。仅在会话层设置镜头参数和 24–34 mm 裁剪范围，保留 USD 中的相机位姿。 |
| 4 | [gelsight.py](../isaaclab_fr3_duo/tactile/gelsight.py) | 物理步进和 `scene.update(dt)` 后调用 `read_gelsight`。暂时隐藏会遮挡内部相机的外壳、背板和指节外观，渲染深度，再恢复可见性。碰撞体一直保留，额外渲染不会推进物理时钟。 |
| 5 | [optics.py](../isaaclab_fr3_duo/tactile/optics.py) | 把光轴深度从米转成毫米。有效像素的压入量为 `clip(28.5 - depth_mm, 0, 4.5)`，无回波视为空载。四幅负高度图一起送入 TaximTorch。 |

每次返回四张 `uint8` RGB 图，单张形状为 `(120, 160, 3)`。键名的第一部分为机械臂，第二部分为夹爪内的手指。`left_left`、`left_right`、`right_left`、`right_right` 的顺序固定。需要压入量时，在同一次读取后调用 `indentation_mm(scene)`。光学压入量的单位为 mm，接触力的单位为 N，两者不能直接换算。

## English

From an Isaac Lab 2.3 environment with Isaac Sim 5.1, point `TACEX_ROOT` at a trusted TacEx checkout with Git LFS assets, or use editable installations of `tacex` and `tacex_assets`. Match torch-scatter to the installed PyTorch and CUDA build. The commands above first check the optical model on synthetic depths, then run a short physical probe and two live demos. The optional probe defaults to the left finger of the right gripper. It requires both a positive target contact force and an optical response at physics step 4, the second recorded sample at 30 Hz. Each sample yields four calibrated RGB8 images at 160 × 120 pixels. Headless camera capture still requires an RTX renderer.
