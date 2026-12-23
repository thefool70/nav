# Habitat 仿真排错

[安装与运行](../habitat.md) · [底盘接口](../chassis-interface.md) · [导航排错](navigation.md) · [感知排错](perception.md) · [可视化排错](visualization.md)

以下源码路径相对 `src/robot_nav/`。未获测试授权时只读代码、配置和已有日志。

## 已打印渲染后端，卡在哪一步？

`deployment/habitat/run.sh` 打印后端后才执行传入命令。正式导航按 `pipeline/launch.py::_assemble_and_run` 的顺序定位。

| 最后可见的输出 | 下一步检查 |
| --- | --- |
| 只有渲染后端 | `pipeline/cli.py` 合并参数，`pipeline/launch.py::_build_run_logger` 创建 JSONL。先看终端异常和日志路径。 |
| 有“详细运行日志” | 查 `data/run_logs/habitat-*.jsonl` 中 `run_start.configuration` 的 `config_files`、`target`、`search_mode`、`no_rerun`、`rerun_viewer`。`resolve_goal` 在创建 Viewer 前解析物体和场景。只有启用 Web 时才应看到 Viewer 地址。 |
| 有 Viewer 地址 | `recording/visualization/rerun_view.py` 仍要发送布局，随后 `_build_perception` 加载本次任务所需权重，成功后可查 `vision_model_selected`。 |
| 感知已就绪 | `platforms/setup.py::create_chassis` 才创建 Habitat、加载场景和 navmesh。仿真跳过真机启动前移，进入公共 `pipeline/navigation_loop.py`。 |

## WSL2 为什么回退 CPU 或 EGL 初始化失败？

- `deployment/habitat/run.sh` 要求 `CONDA_DEFAULT_ENV=robot-nav-habitat` 和有效的 `CONDA_PREFIX`，保留调用者的工作目录。
  `deployment/habitat/environment.yml` 固定 Python 3.9、Habitat-Sim 0.3.3、NumPy 1.26.4、Pillow 10.4.0、Rerun 0.22.1。
- `HABITAT_RENDERER=auto` 先查 `gpu_ready` 的 `GPU_DEPS`，再查 `gpu_egl_ready`。任一失败转 llvmpipe，强制 `gpu` 时直接退出。
- 文件缺失时核对 `/dev/dxg`、`/usr/bin/eglinfo`、`/usr/lib/dri/d3d12_dri.so`、`/usr/lib/wsl/lib/` 的 D3D12 与 DXCore、脚本同级 `egl-wsl-gpu.json`。沙箱可能隐藏 `/dev/dxg`，宿主 CUDA 可用性需另行判断。
- 文件齐全时有两关。系统 `eglinfo -B -p surfaceless` 成功后，conda Python 还须能调用 `eglGetDisplay(None)` 和 `eglInitialize`。检查 WSLg、Windows 驱动和 `GPU_PRELOAD` 预载的 Arch Mesa/GLVND/DRM，避免 conda RPATH 引入旧库。
- `cpu` 路径依赖 `$CONDA_PREFIX/lib/libLLVM.so.22.1`、`lib/dri/` 和 `share/glvnd/egl_vendor.d/50_mesa.json`。后两项也在同一环境内。
- `--gpu-device-id` 只传给 Habitat-Sim，WSL Mesa 默认 `-1`。启动脚本用 `HABITAT_RENDERER` 选 EGL 后端，视觉模型用 `--object-device` 选计算设备，默认 `cuda`。

## 仿真能启动，正式搜索为何失败？

- 两种模式都需要 [视觉推理环境](../hermes.md#视觉推理环境)。从 `run_start.configuration.vision_model_dir` 确认权重目录，读帧和动作步通过 `_publish_camera_sample` 发布同一次观测。等待同向窗口时由主线程调用 `advance_video` 原地渲染，详见[感知排错](perception.md)。
- 从 `run_start.configuration.object_python` 核实推理解释器。`pipeline/cli.py::_default_object_python` 依次查同级 `robot-nav/bin/python`、`~/micromamba/envs/robot-nav/bin/python`，都不存在才用当前解释器。建议用 `--object-python` 指向 Python 3.11 推理环境，避免与 Habitat 的 Python 3.9 依赖混用。
- `perception/models/vision_process.py::_start_process` 移除 `LD_PRELOAD`、`LD_LIBRARY_PATH`、`PYTHONHOME`，将 `PYTHONPATH` 指向源码目录。导入失败看 `data/run_logs/semantic-*/models/vision.log`。
- 切回 Hermes 时，基础环境使用 Python 3.11，RealSense 二进制扩展须匹配解释器。`deployment/hermes/run.sh` 只准备 USB 和库路径。

## 场景加载失败或相同种子无法复现

- 核对 `run_start.configuration.scene` 和 `seed`。默认依次读取 `configs/navigation.json`、`configs/habitat.json`、可选的 `configs/habitat.local.json`。文件内 `habitat.scene` 相对所在目录，命令行 `--scene` 相对工作目录。
- `platforms/habitat/adapter.py::HabitatChassisAdapter` 要求场景文件存在、`pathfinder.is_loaded` 成立、随机点坐标有限且可生成非空二维图。缺少 `.scn` 或 `info_semantic.json` 的语义标注告警本身不影响 RGB-D 和 navmesh。
- `--seed` 传给 pathfinder 选择起点。初始朝向固定为 Habitat 的 −Z。新前沿采用几何排序，异步线索的交付时刻仍可能影响后续轨迹。
- Habitat 不支持 `--preflight-only`。仅在获准读取一帧时，可用下列命令绕过导航装配、Rerun 和模型。脚本要求显式传入场景，输出应含 `pose`、非空 `map_shape`，`rgb_shape` 和 `depth_shape` 均为 `(240, 320)`。

```bash
deployment/habitat/run.sh python deployment/habitat/adapter_demo.py \
  --scene data/habitat/versioned_data/habitat_test_scenes/apartment_1.glb
```

## 地图翻转、前沿或投影与真机不同

定位 `platforms/habitat/adapter.py`，先比对实际交给上层的 `NavigationFrame.obstacle_map`。

- `_initialize_obstacle_map` 只在初始化时按起点高度生成 navmesh 切片。内部坐标为 `(x, -z)`，默认航向为 π/2。行序翻转一次，原点为 `(min_x, -last_sample_z)`，默认分辨率 0.10 m。
- `read_frame` 和 `_step_action` 都更新可见范围。距机器人不超过 `max(0.30 m, 2 × 分辨率)` 的格子直接公开，其他格子须在 5 m、水平 90° 视野内且有 navmesh 视线。终点障碍可见，后方受遮挡。
- `_observed` 只在仿真内部累计可见性。`_build_obstacle_map` 生成一份 `habitat_world` 占用图，未知为 `None`、可行走为 `0.0`、障碍为 `1.0`。Hermes 只累积相机水平视场内 5 m 的激光栅格，没有仿真的近处圆形区域。
- `_camera_sensor_spec` 与 `_build_navigation_frame` 共用 `sensor_height_m`（默认 1 m）。RGB-D 和位姿来自同一步，时间戳用 `time.monotonic()`。运动中回调交付帧给感知和可视化，不额外推进搜索。

## 目标点偏移、动作失败或途中因未知区域停止

- `pipeline/navigation_loop.py::_send` 只对 `REQUIRE_KNOWN_PATH` 动作用决策帧的位姿还原目标、用同帧的地图检查路径。普通扫描转向走 `send_relative_pose`。
- `_plan_relative_target` 将相对目标投影到 navmesh。水平投影偏差超过 `max(0.25 m, 2 × 分辨率)`、投影无效、无路径或出现 `GreedyFollowerError` 时，按 `RecoverableMotionError` 交给核心处理。
- `_follow_path` 在生成动作前先调用 `_check_known_space_path`。首步沿用该结果，后续每步执行前按当前位置重算到实际目标的 navmesh 折线。用固定的决策地图调用 `interfaces/geometry.py::measure_unknown_path_length`，累计未知和地图外长度。途中新公开的区域不能放宽本次约束。
- 超过 `navigation.max_unknown_path_m`（默认 1.5 m，容差 1e-9 m）时，下一步尚未执行。`pipeline/navigation_loop.py::_execute_action` 把 `MotionPathUnknownError` 转成 `PATH_UNKNOWN`。恢复后对照 `cycle_result.details` 的 `unknown_path_length_m`、`unknown_path_limit_m` 和 `checked_path_length_m`。
- `_follow_path` 通过 GreedyGeodesicFollower 生成离散动作，实际轨迹可偏离折线。结束跟随后单独执行 `_turn_to_world_yaw`，容差为左右实际转向步长中较小值的一半，步长查 `agent_config.action_space`。

## 原生 Linux NVIDIA 服务器

- SSH 别名 `PKU-2-4090-48G` 使用 `zmj`。独立仿真环境为 `/data0/zmj/steepgs/downloads/nav-sim-20261115/env`，源码副本在同级 `repo/`。本地源码修改不会自动同步到该副本。
- 原生 NVIDIA 使用 Habitat-Sim 0.3.3 的 headless + withbullet 构建。直接运行环境内 Python，跳过依赖 Arch/WSL D3D12 的包装脚本。`CUDA_VISIBLE_DEVICES=1` 时 `--gpu-device-id 0` 指向所暴露的 GPU。
- 开启 Rerun 后若 llvmlite 报系统 `libstdc++.so.6` 缺少 `GLIBCXX_3.4.29`，在该次命令设置 `LD_PRELOAD=<仿真环境>/lib/libstdc++.so.6`，保留系统库。
- [官方测试场景压缩包](https://dl.fbaipublicfiles.com/habitat/habitat-test-scenes.zip)内场景路径为 `data/scene_datasets/habitat-test-scenes/apartment_1.glb`。
