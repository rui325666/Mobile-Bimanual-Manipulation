# 04 · Offline replay

[Home](../README.md) · [中文](#中文) · [Recordings](recordings.md) · [File index](../code_structure.md)

1. [Download the complete ZIP](https://github.com/rui325666/Mobile-Bimanual-Manipulation/archive/refs/heads/main.zip) and extract it. Keep the contents of `replay/` together.
2. Open **`replay/index.html`** in a browser with JavaScript and H.264 playback. The files work offline without Python, Isaac Sim, ROS 2 or a headset.
3. In **Sensor replay**, choose **Bin transfer → Rim contact**. At frame 758, switch between **Gripper angle** and **Wrist force**. Use **−1** and **+1** to step one frame at a time.
4. In **Case studies**, choose **Dishwasher** and select **Play all from start**. Compare how the grippers release the plate after it touches the counter at 3.0 s.

![Offline project page with the Mobile FR3 Duo demonstration](../img/preview/overview-en.png)

If GitHub displays HTML source, open the extracted file on your computer. If the charts load but the videos do not, check that `replay/media/` is present and that the browser can play [this H.264 file](../replay/media/door-sensors.mp4).

## Optional integrity checks

Run the first command from the extracted repository root with Python 3.9 or newer. The second command also requires ffprobe on PATH and inspects the video streams.

```bash
python3 test_dataset.py
python3 test_dataset.py --ffprobe
```

The [test](../test_dataset.py) checks the statistics, channel lengths, 20 video files and nine posters. The ffprobe option also checks that each sensor video matches its trace at 30 Hz.

## 中文

1. [下载整个仓库的 ZIP](https://github.com/rui325666/Mobile-Bimanual-Manipulation/archive/refs/heads/main.zip)，完整解压。保留 `replay/` 目录内的全部文件。
2. 双击 **`replay/zh.html`**。只需浏览器支持 JavaScript 和 H.264 视频。离线查看无需 Python、Isaac Sim、ROS 2 或头显。
3. 在「数据回放」选择「货架搬箱 → 夹住箱沿」。第 758 帧对应约 25.27 秒。切换「夹爪关节角」和「腕部合力」，用 −1 和 +1 逐帧对照指垫与箱沿。
4. 在「案例」选择「洗碗机取盘」，点击「三段从头播放」。三段录像在第 3 秒首次触台，留意之后松爪的时机。

![中文传感器回放与力觉曲线](../img/preview/replay-zh.png)

![同一任务的三种策略录像对照](../img/preview/policies-zh.png)

如果在 GitHub 看到 HTML 源码，请改为打开本地解压后的网页。若曲线正常而录像无法播放，请检查 `replay/media/` 文件是否齐全，再用浏览器单独打开一段 MP4。

如需校验，可在仓库根目录运行上面的命令。第一条只用 Python 3.9 或更高版本的标准库，第二条额外调用 ffprobe，核对编码、帧率和帧数。

[返回中文首页](../README.zh-CN.md) · [查看录像索引](recordings.md)
