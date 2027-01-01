# Habitat 仿真

Habitat-Sim 提供室内场景、RGB-D 图像和可行走区域。仿真和真机共用[搜索算法](algorithm.md)。
两种任务都用 Hot62 R6 同时检测物体和判断场景。找物体在停靠后结束，找场景在确认看到目标并停止后结束。

## 安装与场景

在项目根目录操作。下面的命令适用于 Arch Linux on WSL2。

```bash
micromamba env create -f deployment/habitat/environment.yml
micromamba activate robot-nav-habitat
python -m pip install -e .
python -m habitat_sim.utils.datasets_download \
  --uids habitat_test_scenes --data-path data/habitat --no-replace
```

已有环境时，用下列命令替换第一步。日常运行只需激活 `robot-nav-habitat` 环境。

```bash
micromamba env update -n robot-nav-habitat -f deployment/habitat/environment.yml --prune
```

[仿真配置](../configs/habitat.json)默认使用 `data/habitat/versioned_data/habitat_test_scenes/apartment_1.glb`
和种子 `1`。换场景时用 `--scene` 指定带可用导航网格（navmesh）的场景。
常用路径可以写入 `configs/habitat.local.json` 的 `habitat.scene`，详见[统一运行配置](../README.md#统一运行配置)。

## 运行导航

`--seed` 固定场景内的随机起点。启动脚本默认先检查 GPU 渲染环境，检查失败时改用 CPU。需要强制指定时，在命令前加
`HABITAT_RENDERER=gpu` 或 `HABITAT_RENDERER=cpu`。

### 搜索物体或场景

另按[视觉推理环境](hermes.md#视觉推理环境)准备模型依赖和 `data/models/hot62_r6.pth`。移动和扫描共用视频窗口。等待新结果时仿真逐帧渲染，静态画面可能相同。
下面的示例使用同级的 `robot-nav` 环境运行推理，其他位置请修改 `--object-python`。
`--object-device` 默认 `cuda`，由推理进程单独使用。仿真回退到 CPU 渲染不会自动改变推理设备。

```bash
micromamba activate robot-nav-habitat
deployment/habitat/run.sh python -m robot_nav habitat \
  --search-mode object --target "沙发" --max-cycles 100 \
  --object-python "$CONDA_PREFIX/../robot-nav/bin/python"
```

搜索洗手间时，将 `--search-mode object --target "沙发"` 换成
`--search-mode scene --target "洗手间"`。可用名称、编号和关联物体见[类别表](../src/robot_nav/perception/models/targets.json)。

## 查看结果

默认只写 JSONL。需要实时画面时，在导航命令末尾加 `--rerun --rerun-viewer web`，在浏览器打开 [Rerun Web Viewer](http://127.0.0.1:9090/?url=ws://127.0.0.1:9877)。
在 World 查看地图、前沿和轨迹，在 Hot62 detections 查看检测结果。在 Debug → Perception 查看窗口结果和场景命中图。

- `data/run_logs/habitat-*.jsonl` 保存决策和执行反馈，开启 Rerun 后 `rerun-*.rrd` 保存回放。可用 `--run-log`、`--rerun-save` 分别指定路径，RRD 需要新文件。
- `--rerun --rerun-viewer record` 只录制，`--no-rerun` 关闭显示和 RRD，仍保存 JSONL。按 Ctrl+C 停止，等待程序收尾后用 Rerun 0.22.1 回放。

## 仿真限制

地图逐步公开机器人近处和视野中无遮挡的区域。机器人沿导航网格分步移动，实际轨迹可能偏离规划折线。
对有探索范围限制的移动，出发前和途中每一步都按选点时的地图检查剩余路径。未知段累计超过 2.0 米时停止本次移动并重新决策。
用 `--max-unknown-path-m` 调整上限。

仿真按步生成 320×240 图像。真机使用连续视频和激光，探索轨迹、处理速度和避障效果都需在真机上另行确认。
