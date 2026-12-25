# Mobile FR3 Duo · Isaac Lab

[中文逐步导读](docs/06_interactive_scene.md) · [Asset setup](docs/05_assets.md) · [GelSight](docs/07_gelsight.md) · [RMPflow](docs/08_rmpflow.md) · [VR](docs/09_vr.md) · [Recording](docs/10_recording.md) · [Validation](docs/11_validation.md)

完整解压后，激活 Python 3.11、Isaac Sim 5.1、Isaac Lab 2.3 的环境，在本文件所在目录运行。一次打开一个场景。三个程序分别演示右腕与夹爪、双夹爪与升降柱、左腕与夹爪。需要 Ubuntu 与可用的 NVIDIA 驱动。仅在仿真中使用。

```bash
sha256sum -c SHA256SUMS
bash run.sh check
bash run.sh demo door
bash run.sh demo warehouse
bash run.sh demo kitchen
```

`--headless --steps 120` 用于无窗口测试。HDF5 记录需要 h5py，四路光学触觉需要 TacEx、torchvision 和匹配 PyTorch 的 torch-scatter。如果本包中有 `optional/TacEx`，程序会自动使用这份光学代码和标定。否则按触觉说明设置 `TACEX_ROOT`。只加载可信的本地文件。

```bash
bash run.sh demo door --probe --rgb --headless --steps 12 --record outputs/probe.h5
python scripts/verify_episode.py outputs/probe.h5 --seven --probe right_left
bash run.sh demo warehouse --control rmpflow --headless --steps 240
bash run.sh demo kitchen --start ready --control hold
```

This local bundle contains scene assets. Activate a working Isaac Lab 2.3 environment with Isaac Sim 5.1 and Python 3.11, then run the commands above from the extracted root. The demos exercise joints and sensors in simulation. They do not implement autonomous completion of the manipulation tasks. Headset input needs a compatible external sender. The original assets and third-party components retain their own terms. Check permissions before sharing.
