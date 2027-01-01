# Hermes 随车部署与排错

[运行步骤](../hermes.md) · [导航决策](navigation.md) · [感知](perception.md) · [Rerun](visualization.md)

下文的 `adapter.py`、`laser_map.py`、`remote/` 等位于 `src/robot_nav/platforms/hermes/`。
其余源码路径从 `src/robot_nav/` 起算。先读配置、源码和已有日志。下列预检或设备操作仅在用户授权对应范围后执行。

## 先确认检查的是哪一份代码

| 对象 | 位置和判断依据 |
| --- | --- |
| SSH | 开发机 Windows 使用 `slamtec-base`。用 `ssh -G slamtec-base` 核对实际主机和用户，隧道脚本另查 `ROBOT_NAV_ONBOARD_HOST` |
| 运行副本 | `/home/hri/nav`，按文件部署，无 `.git`。从开发机运行 `python deployment/hermes/sync_onboard.py --check`，核对工作区、实时 `origin/main` 和笔记本上的实际文件 |
| 部署记录 | `deployment-hashes.json` 仅记录 Git 版本中每个文件的 SHA-256。提交号、源码清单摘要、本机配置和权重的校验值另见 `deployment-revision.txt`。核对时重新读取实际文件 |
| 版本恢复 | 随车端只保留当前版本，无本机回退包。恢复时按 `deployment-revision.txt` 的提交号取源码，从模型服务器取对应权重并核对 SHA-256，保留随车标定和虚拟环境 |
| 导航解释器 | `/home/hri/nav/.venv/bin/python`。`.venv/pyvenv.cfg` 指向 `/home/hri/miniconda3/envs/robot-nav/bin`，`.venv/lib/python3.11/site-packages/__editable__.robot_nav-0.1.0.pth` 指向 `/home/hri/nav/src` |
| D435i 发布器 | `/home/hri/data_publisher/rgbd_pose_publisher.py`，可用解释器 `/home/hri/miniconda3/envs/map1/bin/python`。需要 pyrealsense2、numpy、pyzmq、msgpack、scipy。导航环境与发布器环境分别排查 |
| 模型与设备数据 | 部署时保留 `data/`、`configs/*.local.json` 和独立发布器。另核对 `perception.vision_model_dir` 下的[任务所需权重](../hermes.md#视觉推理环境)，默认 `data/models/`。推理排错见 [perception.md](perception.md) |

按[同步随车版本](../hermes.md#同步随车版本)操作。开发端从 Git 对象取原始字节和执行位，避免 Windows 换行转换。
接收端 `deployment/hermes/onboard_files.py` 重新计算实际文件摘要。旧清单与部署记录不符、随车源码有独立修改或导航正在运行时，先定位问题，不直接覆盖。
只删除上次清单记录、内容未变且新版本已移除的源码。传输过程中校验失败时不切换，替换期间发生异常时用本次暂存文件恢复。
根目录的 `AGENTS.md` 和 `启动命令指引.txt` 由各机器独立维护，不部署。随车 `data/` 只同步模型声明的权重。
重建环境时查当前 `pyproject.toml` 和[推理环境](../hermes.md#视觉推理环境)。

## 配置不生效或两台机器行为不同

1. 查 `pipeline/cli.py::parse_arguments` 解析出的 `--config` 路径。`pipeline/config.py::load_config` 从同一目录加载公共文件、`hermes.json` 和可选的 `hermes.local.json`。按组内字段覆盖，最后应用显式 CLI 选项。
2. 公共分组为 `navigation / perception / logging`，平台分组为 `hermes / camera`。仅本机文件允许部分字段，范围见 `pipeline/config.py::LOCAL_FIELDS`。文件路径相对配置目录解析，裸解释器名保留给 PATH。
3. 随车配置与[示例](../../configs/hermes.onboard.example.json)核对下表，另有六项固定外参。移植旧单文件配置时逐项比较合并结果，忽略 `_comments`，保留数字、布尔和 null 的类型。不要用示例覆盖现有标定。

| 参数 | 仓库默认 | 随车设置 |
| --- | --- | --- |
| `camera.camera_source` | `local` | `remote` |
| `camera.camera_endpoint` | `ipc:///tmp/robot-nav-camera.sock` | `ipc:///tmp/rgbd_pose.ipc` |
| `perception.object_python` | `null`，由 CLI 选取 | `/home/hri/nav/.venv/bin/python` |

本机配置不能覆盖到位容差、检测阈值或 Rerun 模式。正式运行看 JSONL 的 `run_start.configuration.config_files` 和最终值。预检跳过导航日志，需结合调用命令和上述文件核对。`--enable-motion` 只能从命令行给出。

## 预检能证明什么

`pipeline/launch.py::run_entries` 先调用 `platforms/setup.py::validate_environment`，再按 `args.preflight_only` 进入 `run_preflight`。
`create_chassis` 传入 `reset_maps=False`，`_print_hermes_preflight` 通过 `HermesAdapter.read_preflight_status()` 读取设备、SLAM 和健康信息，再调用 `read_frame()`。
构造运动执行器时还会查询底盘支持的动作名称。预检不加载视觉模型，不运行启动前移，不清图，不创建运动动作。

在随车端 `/home/hri/nav` 分开定位，前一步不需要相机。

```bash
.venv/bin/python -m robot_nav hermes --preflight-only --base-only
.venv/bin/python -m robot_nav hermes --preflight-only
```

| 现象 | 优先核对 |
| --- | --- |
| 两种都失败 | `.venv` 基础解释器和可编辑安装路径，`configs/`，`hermes.base_url`，`rest_client.py` 的出错接口。底盘预检仍依赖格网、激光和可用动作类型 |
| 仅完整预检失败 | 外参六项、发布器进程、IPC 实际绑定、topic、同步拒绝计数和协议。预检不代启外部发布器 |
| 预检成功但地图大小变化 | `--base-only` 只返回底盘格网，格值全未知。完整预检可用视场内的激光历史扩图。`map=宽×高` 只报告尺寸，不证明非空占用、几何精度或坐标完全正确 |
| 预检成功但运动会被拒绝 | 健康和模式在预检中只打印。实际发送前 `_require_motion_ready` 拒绝 error/fatal 和 odometry。mapping 时允许 quality=0，纯定位模式要求达到 `min_localization_quality`，默认 1 |
| 预检成功但正式启动失败 | 正式入口另需非空目标、运动授权、模型和日志资源。检查 `resolve_goal` 是否能匹配类别，再按 `_assemble_and_run` 的顺序查[可视化](visualization.md)和[感知](perception.md)。目标解析或模型初始化失败时尚未创建底盘 |

## 相机协议与时序

### 发布器和导航使用不同解释器

先查看 `pgrep -af '[r]gbd_pose_publisher.py'` 与 `ss -xlpn | grep -F /tmp/rgbd_pose.ipc`。
残留的 socket 文件不能证明进程存活。若已有发布器，复用它。确实需要临时启动时，在独立终端执行

```bash
cd /home/hri/data_publisher
/home/hri/miniconda3/envs/map1/bin/python -u rgbd_pose_publisher.py
```

`deployment/hermes/run_camera.sh` 默认调用 PATH 中的 `python3`，通过 `ROBOT_NAV_CAMERA_PYTHON` 指定上述解释器。
启动后等 `[pub]` 显示 `pose_ok=True`。只结束本次自行启动的发布器，优先用 Ctrl+C，核对 `publisher_stopped` 及 IPC 解绑。关闭导航只关闭订阅端。

### 先查谁没发出数据

发布器每次启动在 `/home/hri/data_publisher/logs/rgbd-publisher-*.jsonl` 写诊断。按事件时间看 `stage`、累计值和 `interval_counts`。
同一份日志中 `captured` 和 `published` 是发布器计数。导航端对照 `vision_frame` 的 `received`、`replaced` 和 `frame_count` 区分收到、被覆盖、实际推理的视频帧。
移动和扫描共用 `HermesAdapter._observe_camera_capture`。等待窗口时 `advance_video` 只检查后台采集错误，方向超时与断流排查见[感知排错](perception.md)。

| 症状 | 检查字段与入口 |
| --- | --- |
| `captured` 停止增长 | `stage` 停在 `camera_warmup` 或 `wait_for_frames` 时查相机占用、USB、序列号和设备日志 |
| 采集增长但发布停滞 | `skipped_unsynced`、`skip_reasons`、`last_rejection`、`pose_api_err` 与 `pose_last_error`。发布器默认不发送无效同步帧 |
| 持续发布但接收端超时 | 先区分 IPC 本机或 SSH 转发，再查 `camera_topic`、`zmq_drop`、`remote/camera_client.py::_receive_loop` 的具体异常 |
| 异常退出 | 看最后一行 `event=publisher_stopped` 和 `exit_error`，检查诊断是否中断。整机调度停顿也会推迟心跳 |

发布器用 Hermes `GET /api/core/slam/v1/localization/pose` 的请求与响应墙钟中点估计位姿时刻，对 RGB 采集时间插值。
本套发布器默认前后两侧时间差各 ≤100 ms，位姿 RTT 各 ≤40 ms，等待后侧位姿最长 120 ms。查 `sync.dt_before_ms`、`dt_after_ms` 与两侧 RTT。
彩色与深度的像素对齐不保证硬件同时曝光。默认 848×480、30 FPS，每秒约 61 MB 原始载荷。

### 协议、时间戳与安装外参

- `remote/protocol.py::decode_capture` 要求 `rgbd_pose` v2。四段依次为主题、msgpack、RGB8、小端 uint16 深度。接收线程精确匹配主题，默认 `rgbd.pose`。整包上限 32 MiB，元数据上限 64 KiB。
- `pose_valid` 与 `sync.valid` 必须都为真。`depth_aligned_to=color`、`depth_frame=color_optical` 且深度与 RGB 同尺寸。使用 `color_intr` 投影，深度乘 `depth_scale_m` 转米。
- `T_map_base` 提取 x、y、yaw 作为该帧位姿。`timestamp_ns` 转 Unix 秒。发布器 `frame_id` 是帧号，地图坐标系为 `slamtec_map`。USB 直连另读 REST 位姿，不采用远程插值链路。
- `remote/camera_client.py` 的接收线程只保留最新完整包。重复或倒序时间戳不刷新活性，持续无新采集时刻会报错。`RCVHWM` 启用逐包回调时为 32，其他情况为 1。`camera_timeout_s` 默认 3 秒，覆盖首次等待、动作后等新包和断流。`after_s` 用本机单调接收时刻筛选，不能证明曝光发生在动作结束后。不要把跨机 Unix 时钟与本机单调时间相减。
- `deployment/hermes/fetch_camera_extrinsics.py` 才使用 `T_map_camera`，要求 `T_map_camera_frame=color_optical`，用完整矩阵求 `inverse(T_map_base) @ T_map_camera`。脚本读合并后的端点和主题，把六项外参写到公共配置同目录的 `hermes.local.json`。自定义目录用相同的 `--config`。运行中不会重新计算安装外参。
- 六项为 `camera_{forward,left,height}_m` 和 `camera_{yaw,pitch_down,roll}_deg`。共享值为 `null`。远程相机在 `platforms/setup.py::validate_environment` 检查合并后的六项，缺项时在加载模型和创建设备前报错。仅底盘预检跳过此检查。USB 缺项才读取存在的 `camera_calibration`，显式非空字段覆盖文件值。若无文件且只给高度，未提供的分量取零，不能据此认定已完成标定。

## 统一地图与路径约束

### 地图不更新、朝向偏移或脚下出现未知格

1. `adapter.py::_capture_frame` 在等待首张地图前，经 `_map_condition` 发布左右半视角正切。图宽、fx、cx 由 `interfaces/geometry.py::horizontal_camera_slopes` 转换，和扫描使用同一像素边界。`_map_loop` 等待首个视场时不持有组帧锁。预检未启用感知回调也能取得视场。
2. `rest_client.py::get_explore_map` 读取 `/api/core/slam/v1/maps/explore` 的格网几何。`get_laser_scan` 读取 `/api/core/system/v1/laserscan` 中的有效测距、相对前向角和扫描位姿。底盘概率值、RGB-D 深度都不直接写入占用。
3. `laser_map.py::HermesLaserMap._integrate_scan` 以 `scan.pose` 为射线起点，旋转安装偏移得到光心，再叠加安装 yaw。按格心投影到水平视场，限制光心半径 5 m，不用相机深度额外检查遮挡。不能用 RGB-D 帧位姿替换扫描位姿，也不能仅按激光角度整条丢弃射线。
4. `_ray_cells` 末格留给命中。格心和真实命中点都在范围内才写障碍，同帧命中优先于其他射线的自由证据。截断处不制造障碍。无效点、未覆盖格和视场外保留旧值。分辨率改变清空历史，扩图以首格中心为锚点。
5. `virtual_walls.py::VirtualWalls.apply` 在组帧锁内平移墙格索引，只复制墙所在行。车身净空半径 0.36 m，`interfaces/clearance.py` 按需计算。`from_laser_scan` 仅标识来源，控制前沿小孔洞过滤。

按同一 `cycle` 对照 `cycle_decision.obstacle_map` 的 `origin`、`resolution_m`、`robot_cell_state`、`unknown_cells`、`virtual_wall_cells` 和 `cycle_decision.camera.origin_in_obstacle_map`。
光心与车身中心可能分属两格。起点无自由圆豁免。若脚下未知，`navigation/frontiers.py::reachable_free_distances` 从最近自由格起算，实际路径仍从车体位置起算。
`--startup-forward-m 0` 和 `--max-unknown-path-m 0` 同用时，前置相机留下的短未知段可能触发取消。

### 相邻激光补全

- Hermes 默认开启相邻激光补全，`--no-fill-laser-gaps` 关闭，`--fill-laser-gaps` 显式开启。查 `run_start.configuration.fill_laser_gaps`。每帧 `obstacle_map.inferred_free_cells` 是 `free_cells` 的子集。Rerun 保存占用图和相机深度，未保存原始激光角度。
- `rest_client.py::parse_laser_scan` 只让有效点进入 `scan.points`。显式无效角度阻断插值，任一无效点缺少可用角度时整帧跳过补全。
- `laser_map.py::_gap_rays` 按相机朝向展开角度并排序。缝两侧各需两束射线，测距均不小于 5 m 加光心偏移长度与一格余量，同侧角差不超过 0.5°。缺角不超过 6°，宽度上限 0.20 m，补到两束间距达到上限为止。
- 实测历史更新后，插值只标记视场内的未知格，每条插值射线遇实测占用即止。快照按当前原点换算 `inferred_free`，人工墙优先。推断不进历史，下帧重算。已冻结的选点图和出发图仍保留各自的快照。

### 世界目标偏移或路径被拒绝

- 目标命中时检查 `stop_requested`。正常轮询可被唤醒，`HermesStopRequested` 退出整条运动命令，`adapter.py::_send_relative_pose` 调用 `stop()`。终态等待和 `_wait_for_stopped_pose` 必须完成，失败向上传播。不要把指令终态当成已确认停稳。
- `pipeline/navigation_loop.py::_send` 按 `ActionConstraint.REQUIRE_KNOWN_PATH` 传递决策地图和 `reference_pose=frame.pose`。`HermesAdapter._dispatch_pose` 用参考位姿还原世界目标与 yaw，最新位姿用于判断剩余位移。对照 `cycle_decision.result.command.target_world_xy`、`hermes_action.message` 中的 `target` 和 `final_pose`。启动前移、扫描转向走普通接口。
- `motion_executor.py::_monitor_action` 先读位姿和实时剩余路径。执行中的 MoveTo（`status=1`）再按原规划检查激光，最后判断稳定到位和停滞。日志节流不影响检查。路径在 Action 创建后才可用，取消前可能已经移动。读取异常走取消流程。
- `_check_known_space_path` 将当前位置接在底盘返回路径前，先查人工墙净空，再对受约束动作调用 `interfaces/geometry.py::measure_unknown_path_length`。只按选点快照，`None` 和地图外都算未知，补全格按自由计。每次轮询重新累加所有未知段，超过 `max_unknown_path_m + 1e-9` 才拒绝，默认上限 2.0 m。
- `grid_intervals` 按格边交点切分路径。沿边时任一侧未知就计一次，仅触格角无长度。忽略不超过 1e-10 格的浮点伪区间，避免误选首个未知入口。墙穿越检查用同一切分规则和初始格网索引，包含负行列号。路径碰到已有墙时取消并报告 `MotionBlockedError`，不新增墙。

## 人工墙的状态与日志

- `adapter.py::_dispatch_pose` 首次下发平移前固定 `departure_map`，用于判断新增障碍和墙的延伸边界。检查未知路径用选点时的 `known_space_map`。启动前移也有出发图，但没有选点图。
- `motion_executor.py::move_to` 为每次下发创建独立的 `motion_blockage.py::TranslationMonitor`。`observe_path` 只在执行中记录第一条有长度的世界折线，跳过零长段，保存各段的单位方向和起止里程。首次有效路径返回前不触发新增障碍停车。后续空路径、暂停和改道都不覆盖记录。

### 普通停滞与停止确认

- 仅执行中用 REST 位姿和本机单调时间算窗口首尾净平移，暂停清空窗口。默认满 3 s 且小于 0.25 m 时抛出 `_ActionStalledError`。已进入到位保持时优先交接。
- `TranslationMonitor.observe_initial_turn` 只在 MoveTo 创建后前 5 s、有路径、正在执行且尚无有效平移时生效。首个距当前位置至少 0.30 m 的路径点用于定向，短路径用末点，末点不足 0.05 m 时等待可用路径。锁定后不跟随重规划。此方向只用于判断起步转向进展。
- 起始角差 ≥ 45° 时，每比上次计入的误差再缩小 ≥ 5° 就清空窗口，从当前帧重新采样。角差 ≤ 15° 即退出。达到 `action_stall_translation_m`（默认 0.02 m）也会退出，暂停不重开 5 s 期限。无有效转向时照常计时，最后一次重计后仍需完整的 3 s 窗口。
- 进度日志里的 `align_error` 是采样时的对准误差，`window` 是平移窗口时长。转向不更新 MoveTo 的 `last_motion_s`，因此 `still` 可能长于 `window`，也不会因为转向就允许到位交接。
- `cancel_active_action` 等待原 ID 进入终态（`status=4`）。新增障碍和普通平移停滞还需 `_wait_for_stopped_pose` 确认相隔一次轮询的位移、转角都低于进展阈值（默认 0.2 s、0.02 m、1°）。等待受 `request_timeout_s` 限制。

### 新增障碍与停车复核

1. `_motion_scan` 独立请求原始激光，不裁相机视场。`TranslationMonitor.new_path_obstacle` 用 `scan.pose` 把车身中心投影到首条规划，取投影里程之后最多 `LOOKAHEAD_M`（0.8 m）的路段，截止于路径终点。到折线的距离须不超过 `clearance_m`（0.36 m）。用路径长度截取，激光斜距可能超过 0.8 m。
2. `_PathWindow.is_new_hit` 查首次出发图的自由格和上述范围。不同角度分别计数，5 cm 内含自身至少 3 点，取离车最近的成组命中。`_NewObstacle` 立即触发取消，`PathObstacle` 保留世界位置、命中段方向和检测范围。
3. 停稳后 `_confirm_obstacle` 使用新请求复核固定位置。`obstacle_state` 要求半径 10 cm 内且仍在触发范围的成组命中才算 `PRESENT`。按本机单调接收时刻累计 3 s，采样间隔超过 1 s 或证据不明就重计。`HermesLaserScan` 没有物理帧序号。
4. `CLEAR` 要求圆内无命中、中央无遮挡。至少 3 束测到圆后方，经过距圆心 5 cm 内的两侧，其中至少一束距圆心不超过 2.5 cm。再用同帧激光从停稳位置沿原规划重新取 0.8 m 检查。发现其他新增障碍则换点重计。证据不足为 `UNKNOWN`，不允许重发。总复核时限为 3 s 加 `request_timeout_s`，换点不延长时限。

| 条件 | 取消后的反馈 |
| --- | --- |
| 新增障碍持续 3 s，参考点出发时实测自由 | `PathObstacle.wall_at` 沿命中段确定墙法向，朝向受阻一侧。反馈 `MotionBlockedError`（`PATH_BLOCKED`），不重发 |
| 新增障碍持续 3 s，参考点出发时为补全格 | `PathObstacle.was_measured_free` 返回假，反馈 `RecoverableMotionError`（`INTERRUPTED`），不建墙、不重发 |
| 确认消失 / 普通停滞 | 分别报 `ObstacleCleared` / `MotionStalledError`，共用一次重发机会 |
| 未知路径超限 | 确认终态后按超限规划的 `first_unknown_entry` 建墙，保留 `MotionPathUnknownError` |
| 取消、终态确认、停稳确认或采集失败，整帧无有效测距，复核超时 | 中止运行，不写墙、不重发 |

`_dispatch_pose` 仅在首次 `move_to` 捕获两种可重发反馈。重查健康、定位和当前位姿。已在位置容差内则跳过平移，仍复核最终朝向。重发前检查激光时效，保留原世界目标、选点图和首次出发图，重建位移窗口和首条规划路径。

对照 `hermes_action.message` 中的 Action ID、`原路径新增障碍`、`已取消并确认终态`、`停车复核` 和 `重发一次原目标`。日志中的“沿路径前方”是相对车身投影点的里程差，“距路径”是到命中路段的距离。换点时以最后一次开始计时的坐标核对建墙参考点。

### 人工墙落图

`_commit_wall` 记录停止位置、建墙参考点、墙法向和新增格数。`adapter.py::_add_wall` 在组帧锁内叠加已有墙并写入。
`VirtualWalls.add_permanent_wall` 从参考点沿法向后退 0.15 m，沿法向至少与停稳车身中心相隔 0.60 m，并满足车身净空加两格的下限。墙心在当前图外时返回 `None`，记录跳过原因并保留原动作反馈。已在图内但膨胀后覆盖机器人则报错中止。
两种墙均从墙心向两侧按半格采样。将当前图原点格心映射到出发图，按行列偏移查 `departure_map.measured_free`，遇未知、补全格、占用、任一图外或已有人工墙就停。途中新增的激光占用和净空带不截断墙。写墙和膨胀仍用当前格网。
同一格网内扩图只换算墙的行列号，激光不能擦除人工墙。`VirtualWalls.apply` 在地图系、分辨率或原点朝向变化时清空墙和净空记录。

## 执行与退出定位

- 正式运行创建 HermesAdapter 时，`_reset_mapping` 先读激光，若有当前 Action 则取消并等其终态，再调用 `clear_maps_and_start_mapping` 清空底盘全部地图、启用建图并回读模式。之后才创建本地相机或 IPC 订阅器。外部发布器有独立生命周期。
- `platforms/setup.py::_move_hermes_forward_on_start` 在 `run_navigation` 前直接发命令，默认 1 m。下发前等首张激光快照，有相机时依赖首帧发布视场。捕获 `MotionStalledError` 或 `RecoverableMotionError` 后从实际位置继续，其余错误终止。
- `motion_executor.py::_check_stable_arrival` 仅对 `status=1` 生效。MoveTo 要先观测到有效平移，位置误差进入到位容差。RotateTo 要进入角度容差，默认 5°。稳定锚点后平移 <2 cm 且转角 <1°，保持 `action_arrival_hold_s`（默认 0.001 s，至少再轮询一次）才能提前交接。
- `position_tolerance_m` 默认 0.03 m，决定是否下发平移。`action_arrival_position_m` 是提前交接的位置容差，共享默认值为 0.50 m。`_check_translation_result` 还会核对实际净平移是否达到 `action_stall_translation_m`，`target_error` 作为日志输出。不能从 MoveTo 成功或交接推断位置误差为零。
- `action_stall_timeout_s` 默认 1 s，只控制转向无进展。取消成功后若复读角误差已在容差内，可按转向完成处理。`action_poll_interval_s` 默认 0.2 s，`motion_frame_interval_s` 默认 0.5 s。实际检测还受相机和 REST 延迟影响。
- `rest_client.py::wait_for_action` 在 `status=4` 先判断终态，正常完成要求 `result=0`。取消等待用 `require_success=False`。提前交接的 `action_pending` 由下一任务替换，或由 `stop()`、`close()` 收尾。交接后平移复核失败也先取消。创建请求失败没有 ID 时只能尝试取消当前任务，原异常仍终止运行。

## 随车网络与 USB

- 笔记本 Wi-Fi 用于 SSH 和联网，有线连接 `192.168.11.1:1448`。域名解析失败时检查 `resolvectl status`。有线 DHCP 下发的底盘地址不提供 DNS，原连接 `Wired connection 1` 的 IPv4/IPv6 均设为忽略自动 DNS。
- `deployment/hermes/tunnel.sh` 不带参数时仅转发底盘和相机。默认 SSH 使用 `-F /dev/null`，本机 SSH 别名不会自动生效。查 `ROBOT_NAV_SSH_CONFIG`、`ROBOT_NAV_SSH_IDENTITY`、`ROBOT_NAV_SSH_KNOWN_HOSTS` 与 `ROBOT_NAV_ONBOARD_HOST`。远端启动模式用 `ROBOT_NAV_ONBOARD_REPO` 指定项目根目录。
- 设备转发从开发机 `127.0.0.1:11448` 到随车可访问的底盘，从 `/tmp/robot-nav-camera.sock` 到 `/tmp/rgbd_pose.ipc`。SSH 服务端需要支持 StreamLocal。更改 `ROBOT_NAV_LOCAL_CAMERA_SOCKET` 或 `ROBOT_NAV_REMOTE_CAMERA_SOCKET` 时同步核对两端地址。确认旧隧道退出后才能处理残留 socket。视觉模型与导航在同一台机器运行。
- WSL USB 直连才使用 `deployment/hermes/run.sh`。`deployment/realsense/build_rsusb.sh` 默认构建 2.56.5，需 git、cmake、C++ 编译器。`setup_usb_permissions.sh` 设置权限。`run.sh` 注入 RSUSB 库路径，调用 `prepare_d435i.ps1` 转发并等待 `8086:0b3a` 枚举及读写权限。
- `ROBOT_NAV_SKIP_USB_PREPARE=1` 只跳过 Windows 转发，仍检查设备。升级库后重启相机进程。WSL 已显示 Attached 但反复开流失败时，核对加载的 SDK、固件和强制绑定。导航订阅 RGB-D 和位姿，不需要 IMU 消息。

## 手动面板与导航的差异

`platforms/hermes/chassis_gui.py` 默认连 `http://127.0.0.1:11448`，页面在 `chassis_gui.html`。`_require_ready` 检查健康、定位和已有任务，不与其他客户端形成互斥锁。
前后目标以当前朝向投到世界坐标，单次最多 0.5 m，转向最多 90°。实际规划不保证直线或倒车。停止操作可能取消其他客户端的任务。
若移动或转向按钮无响应，先查页面 `input.reportValidity()` 和 `validity.stepMismatch`。距离默认值 0.2 与 `min=0.01, step=0.05`、角度默认值 15 与 `min=1, step=5` 均不对齐，浏览器可能在发请求前拦截。回桩跳过这项校验。
再查在线与任务状态和 `enabled`。通信失败时核对底盘当前任务，不能据此认定请求未受理。
