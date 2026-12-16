# Habitat 仿真

Habitat-Sim 提供室内场景、RGB-D 图像和可行走区域。仿真和真机共用[搜索算法](algorithm.md)。
两种任务均使用 YOLOE。只有场景任务在停靠环视后需要视觉大模型。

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

1. 按[模型安装说明](hermes.md#准备环境和模型)准备 YOLOE 环境，将 `yoloe-26s-seg.pt` 和 `mobileclip2_b.ts` 放到 `data/models/yoloe/`。
   示例使用同级的 `robot-nav` 环境，其他位置请修改 `--object-python`。YOLOE 的计算设备由 `--object-device` 单独指定，默认 `cuda`。
2. 仅场景搜索需准备确认服务，默认使用本机 Ollama 的 `qwen3.5:4b`。若模型运行在随车笔记本，另开终端保持 [11434 端口转发](hermes.md#随车本地-qwen35-4b)。
   使用云端服务时，配置接口、模型、协议和 `ROBOT_NAV_VLM_API_KEY`。

```bash
micromamba activate robot-nav-habitat
deployment/habitat/run.sh python -m robot_nav habitat \
  --target "沙发" --object-class sofa --max-cycles 100 \
  --object-python "$CONDA_PREFIX/../robot-nav/bin/python"
```

搜索洗手间时，将 `--target "沙发" --object-class sofa` 换成
`--search-mode scene --target "洗手间"`。场景名称需匹配[本地预设](../src/robot_nav/perception/models/yoloe_targets.json)。

## 查看结果

默认使用 Web 模式，在浏览器打开 [Rerun Web Viewer](http://127.0.0.1:9090/?url=ws://127.0.0.1:9877)。
在 World 查看地图、前沿和轨迹，在 YOLOE detections 查看检测结果。场景任务在 Scene confirmation 对照环视合图和模型回答。

- `data/run_logs/habitat-*.jsonl` 保存决策和执行反馈，`rerun-*.rrd` 保存回放。可用 `--run-log`、`--rerun-save` 分别指定路径，RRD 需要新文件。
- `--rerun --rerun-viewer record` 只录制，`--no-rerun` 关闭显示和 RRD，仍保存 JSONL。按 Ctrl+C 停止，等待程序收尾后用 Rerun 0.22.1 回放。

## 仿真限制

地图逐步公开机器人近处和视野中无遮挡的区域。机器人沿导航网格分步移动，实际轨迹可能偏离规划折线。
对有探索范围限制的移动，出发前和途中每一步都按选点时的地图检查剩余路径。未知段累计超过 1.5 米时停止本次移动并重新决策。
用 `--max-unknown-path-m` 调整上限。

仿真按步生成 320×240 图像。真机使用连续视频和激光，探索轨迹、处理速度和避障效果都需在真机上另行确认。
