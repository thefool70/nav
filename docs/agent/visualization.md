# Rerun 排错

优先对照同一次运行的 JSONL、终端输出和磁盘 RRD。重跑或验证设备、模型前，先确认用户授权范围。
本机有 `AGENTS.md` 时，同时遵守其中的测试规则。Python 路径相对 `src/robot_nav/`，
未注明目录的文件位于 `recording/visualization/`。以下说明对应 Rerun 0.22.1。

## 没有界面、录制或部分画面

先查 JSONL 的 `run_start.configuration`。普通启动默认关闭 Rerun，`--rerun` 单独使用时打开 Web。
随车脚本显式指定模式，`pipeline/launch.py::_build_visualization` 读取最终参数。

| 现象 | 先看哪里 | 判断依据 |
|---|---|---|
| 有 JSONL，无 RRD | `no_rerun`、`rerun_save`、启动异常 | `--no-rerun` 同时关闭实时与录制。`--rerun-viewer` 只选模式，启用需 `--rerun`。预检跳过两种日志 |
| 有 RRD，无窗口 | `rerun_viewer`、终端的“Rerun 自动录制文件” | `record` 仅写文件，`web` 不自动打开浏览器，`native` 才启动桌面 App。文件先于实时流创建，空文件无法证明启动完成 |
| 录制路径报错 | `rerun_view.py::RerunVisualizer.__init__` | 默认 `data/run_logs/rerun-*.rrd`。`--rerun-save` 独占创建新文件，已有路径会报错 |
| 周期仍输出，某一面板停更 | 终端的“已停用”及 `recording/run_log.py::optional_callback` | 包装后的回调遇到 `OSError / RuntimeError` 只停用该回调。类型、字段等程序错误仍向外传播 |
| 有 JSONL 事件却找不到对应 RRD 帧 | `pipeline/launch.py::_perception_event_callback` | `vision_frame` 更新 Perception 文本，不额外存图。单帧耗时、积压和覆盖计数查 [感知排错](perception.md) |

若已获运行授权，隔离启动故障时可保持其他参数不变，只加 `--no-rerun`。
Habitat 示例 `apartment_1.glb` 缺少 `.scn` 或 `info_semantic.json` 的警告若随后仍有导航周期，
无需据此判定导航启动失败。

## 随车远程显示或下载失败

入口在 `deployment/hermes/tunnel.sh`，先区分导航运行在哪台机器，以及 Viewer 在哪台机器。

- **网页打不开或只有空页**。`--run` 强制 Web 模式，网页走 9090，数据走 9877。
  两端分别用 `ss -ltnp '( sport = :9090 or sport = :9877 )'` 区分本机 SSH 转发与随车 Python 监听。
  本机端口冲突会使 SSH 在启动远端命令前退出。`--no-rerun` 可关闭随车服务，但 SSH 仍转发两端口。
  脚本在发起 SSH 前已打印 URL，等随车 Python 输出“Rerun Web Viewer 地址”才说明
  `serve_web` 已返回。浏览器应打开 <http://127.0.0.1:9090/?url=ws://127.0.0.1:9877>。
- **SSH 登录后桌面窗口未出现**。`--desktop` 调用随车 `run_desktop.sh`，末尾固定追加
  `--rerun --rerun-viewer native`。它从同一用户已登录桌面的 `systemctl --user show-environment`
  读取显示变量，检查 `DISPLAY / WAYLAND_DISPLAY` 与 Wayland 套接字，以项目 `.venv/bin`
  补充 `PATH`。不要复用旧的 `XAUTHORITY`。`rr.spawn` 用随车端 9878，窗口在随车屏幕。
  关闭窗口不会停止导航。
- **录制完未自动回放**。只有 `--record` 管理下载，直接指定 `--rerun --rerun-viewer record` 只录制。
  脚本排斥 `--no-rerun`、`--preflight-only`、`--rerun-save`、`--run-log`。
  启动前先查本机 `ROBOT_NAV_RERUN_BIN`、`PATH`、项目 `.venv/bin/rerun`、
  `~/micromamba/envs/robot-nav/bin/rerun`，找不到可执行文件时不会启动远端导航。
  回放需要本机图形环境。
- **日志不完整**。脚本把同一运行 ID 的 RRD 与 JSONL 保存到 `data/run_logs/onboard/run-*/`，
  随车原件保留。SSH 返回 255 时无法确认远端结束，脚本不会下载。传输失败保留 `.part`。
  先确认远端已退出并核对本次路径，再取回原件。正常回放结束后脚本返回导航退出码，
  Ctrl+C 收尾后的非零码也可能有完整录制。

## Web 初始化停住或回放缺早期画面

1. `RerunVisualizer.__init__` 先以独立 UUID 创建磁盘流并 `rr.save`，再创建实时流并
   `rr.spawn` 或 `rr.serve_web`。两者就绪后，`_send_default_blueprint` 向各流发送布局，
   然后逐流 `RecordingStream.flush(blocking=True)`。如果已打印 Viewer 地址，继续检查布局和刷新。
2. Rerun 0.22.1 的 `save`、`serve_web` 都会替换所指定流的 sink。双写依赖独立流，
   `_log` 与 `_set_frame_time` 要覆盖所有流。SDK 退出钩子刷新关闭，Python 顶层没有 `rr.flush`。
   此版 `serve_web` 调用 `set_sink` 时持有 GIL，转发已缓存的 Python Arrow 数据可能需要 GIL，
   所以先连接再写布局与图像。见 [Python 绑定](https://github.com/rerun-io/rerun/blob/0.22.1/rerun_py/src/python_bridge.rs)
   和 [记录流实现](https://github.com/rerun-io/rerun/blob/0.22.1/crates/top/re_sdk/src/recording_stream.rs)。
3. 服务端 `RERUN_SERVER_MEMORY_LIMIT` 为 25%，[Web Viewer](https://github.com/rerun-io/rerun/blob/0.22.1/crates/viewer/re_viewer/src/web.rs)
   的启动内存上限为 2,500,000,000 字节。两者独立，均可能淘汰早期数据，不限制磁盘录制大小。
   实时界面不会自动从磁盘补帧。复盘长任务优先用自动保存的 RRD，浏览器另存可能缺帧。

## 回放帧号与导航周期对不上

- 离线用 `rerun.dataframe.load_recording(path)` 读 `frame` 时间线。Arrow 转 Python 前可省略
  `log_time` 或先转为整数，避免无 pandas 时纳秒时间戳转换失败。
- `rerun_view.py::_begin_sample` 为决策、运动帧、底盘状态和感知事件分别推进
  `frame`。`log_motion_plan` 通常复用当前帧。`scene_found` 和同一次推理的 `vision_frame` 各有一帧。
- `perception_trace.py` 的 C 为决策回调次数，Video 编号为推理计数。跨 JSONL 与 RRD 用
  `frame_count`、拍摄时间、J、线索 ID 或动作 ID 关联。

## 按 Hot62 R6 检测任务和场景发现回放

| 要查的内容 | RRD 实体 | 读法 |
|---|---|---|
| 实时视频与最近记录 | `model/perception/summary` | 两种任务都在 Debug → Perception 顶部比较 Latest frame 与 Fused。Video 编号对应 `vision_frame.frame_count`。下方最近 8 个 J 显示来源、帧号、物体、场景和导航接收情况 |
| 视频线索与扫描覆盖 | `model/hot62/jobs/J000001` | 仅 `completed` 创建 J。`source=scan` 记录已检查的方向，显示 coverage，即使检出物体也不再次生成线索。`source=video` 是已接纳的命中，待接收时显示 pending，接收后显示周期 C 和是否生成线索 |
| 检测画面 | `world/observations/J000001/V1`、`observations/focus` | `V1/rgb` 保存 `completed.representative` 对应的原图。Hot62 detections 在该图上显示任务的 `detection`。视频线索使用接纳的物体框，可能与同帧最高分的已处理物体不同 |
| 定位用的框 | `model/hot62/localization` | Localization box 在拍摄原图上画出用于定位的检测框。对照 `object_localized` 的任务 ID、拍摄时间、`target_source` 和 `target_world_xy`，出现框不代表已得到坐标 |
| 首次发现场景 | `model/scene/found` | `scene_found` 只记录一次。点击 Perception 顶部的“查看命中帧”核对该窗口末帧、票数、地图系和时间。车身位置和相机朝向对应拍摄时刻，不能据此推断场景中心或最终停车位置 |

场景任务全程判断同一目标标签是否在最近至多 5 帧中命中至少 3 帧。核对 `scene_found`
与导航决策 `scene.found`。场景发现独立于物体 J 和停靠，后续实时帧不会覆盖命中摘要。
物体任务也显示场景分类，但不触发场景完成。对照 `scene_label` 与 `scene_votes / sample_count`。
`R03 厨房 (3/5)` 表示窗口内 5 帧中有 3 帧判为厨房。`U00 未知 (已知最高 2/5)` 表示得票最多的
已知场景仅获 2 票。单帧为 U00 时隐藏 `raw_scene_confidence`，该值属于被拒识的候选场景。
在 `vision_frame` 中，`raw_detection` 和 `raw_scene_label` 对应最新推理帧。外层 `found`、
`class_text`、`confidence` 对应融合结果，可能来自最近 5 帧中较早的重复命中。物体旁的分数来自
代表帧，括号内为命中帧数 `object_votes` 与窗口帧数 `sample_count`。核对定位时用代表图的拍摄时间和位姿。

决策的 `clue_admission_paused` 只表示暂停接纳新线索，视频仍继续推理。用 `vision_video_frames`
核对视频进度，用 `semantic_snapshot_count`、`semantic_clues_waiting` 核对快照和待处理线索。
对照 `semantic_received_jobs` 中的 `job_id` 与 `clue_ids` 判断哪次视频命中转成了线索。

`semantic_world.py::_render_job_markers` 在 `world/jobs/J000001` 用真实拍摄位置展示任务，
相距不足 0.45 m 的任务聚合。优先显示焦点和活动任务，普通结束任务只保留最近三个位置。
在 `observations/index` 找全部 J 和原图链接。`observations/focus` 自动选图，独立于 Viewer Selection。
World history 的 V1 点沿拍摄方向前移 0.30 m，箭头起点才是拍摄位置。
扫描与视频的箭头均指向相机水平视场中心。扫描覆盖和未产生线索的视频命中标记为
蓝色 `checked`。仅 `object.complete` 将对应的物体 J 标记为 `complete`。

`observation_card.py` 生成预览卡。节点只附加 `Image.buffer / Image.format`，
避免整张图铺在 World。点实例悬浮只显示部分字段，可双击选中整个实体查看卡片。
`perception_trace.py` 只记录感知给出的票数和结论，不在显示层重算。

## 地图和轨迹错位，或动作反馈看似重复

- **底图**。`world/occupancy` 与 `map/occupancy` 共用当前 `obstacle_map`。
  `_occupancy_to_rgb_numpy` 以灰、白、黑显示未知、实测自由、占用。浅青色标记 `inferred_free`，浅棕净空覆盖两种自由格，
  洋红为人工墙。Map details 再画绿色 Frontier 轮廓与黄色选点。画面是否已检查另查扫描覆盖。
- **坐标**。World 显示 `(x, -y)`。读取 `world/robot_view` 的平移量可还原机器人中心，
  `world/robot` 是朝向三角形。`_log_world_map` 上下翻图，同时处理原点 yaw、分辨率与半格偏移。
  像素投影查 `view_geometry.py::world_to_map_pixel`。
- **扩图后错位**。`_update_frontier_markers` 保存决策时的世界坐标，绘图时再落格。
  `_begin_frame` 在原点、分辨率或尺寸变化时重投影指令与路径，`frame_id` 变化时清除旧叠加。
  `navigation/frontiers` 和 `world/current_frontiers` 是同一次候选刷新，后者隐藏标签，
  表格实例索引须与点顺序一致。运动中不重算候选和距离。
- **命令与实际路径**。橙色 `world/command` 表示导航指令，红色 `world/motion_plan/target`
  与紫色 `world/motion_plan/path` 是底盘目标和剩余路径。
  `platforms/hermes/motion_executor.py::_check_known_space_path` 在非空路径前附加当前机器人位置。
  尚未发布路径时可以只显示目标，取消确认后清除路径。紫线会随底盘改道更新。
  回查新增障碍时，用同一 Action 执行中的首条有效路径核对日志的沿线距离与横向距离，详见[停车复核](hermes.md#新增障碍与停车复核)。
- **面板更新节奏**。`navigation/live` 和 `navigation/motion` 看运动阶段与位姿，
  `navigation/status_text` 看完整决策与异常。`object_localization_started`、`object_localized`
  会即时更新定位状态，普通运动帧不重复写整份决策。
- **重复告警**。`chassis/status` 分别保存最近的 `health` 和 `action`。
  用各自的 `received_at` 去重，动作更新可能再次带出旧健康告警。`baseError` 需看此实体，
  JSONL 未展开全部健康响应。任务状态 4 表示结束，再看 `result` 的 0、−1、−2 区分成功、失败、取消。
