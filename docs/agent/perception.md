# 感知排错

先读同一次 JSONL 的 `run_start.configuration`，核对任务、解释器、权重目录和阈值。
源码路径相对 `src/robot_nav/`，参数默认值见 [navigation.json](../../configs/navigation.json)。
JSONL 只保留结构化检测结果，原图、检测框和环视记录见 [Rerun 排错](visualization.md)。

## 目标和启动

1. `pipeline/launch.py::_assemble_and_run` 先解析目标，再创建可视化、感知与设备。Hermes 只读预检跳过感知，不能据此判断模型可用。
2. `perception/models/targets.py::resolve_goal` 查 [targets.json](../../src/robot_nav/perception/models/targets.json) 的编号、名称和别名，忽略大小写、下划线与空格写法的差异。匹配失败或关联物体清单为空时，启动中止。
   - 物体用 `--object-class` 或 `--target`。确认实际检测的规范类别，例如沙发是 `H01 sofa`，不同用途的桌子都归到 `H04 table`。
   - 场景查 `scene_objects_selected` 的 `scene_ids` 和 `object_classes`。泛指卫生间时 R05、R06 都算命中，指定公共卫生间时只认 R06。
3. `_build_perception` 启动一个视觉子进程。查 `vision_model_selected` 和 `data/run_logs/semantic-*/models/vision.log`。模型初始化失败时尚未创建底盘。

## 加载失败、推理卡住或类别错误

- 推理解释器看 `object_python`。`pipeline/cli.py::_default_object_python` 先找当前环境同级和 `~/micromamba/envs/` 下的 `robot-nav`，再用当前解释器。推理环境核对 Python 3.11、PyTorch 2.5.1、torchvision 0.20.1、NumPy 和 Pillow。`object_device` 与仿真渲染设备独立。
- `--vision-model-dir` 默认为 `data/models/`。`hot62_r3_at200_best_ema_23.pth` 来自七卡机 `runs/hot62_r3/at200/checkpoints/best.pth`，加载 `ema.module`，训练日志从 0 计数，epoch 22 对应第 23 轮。
- 场景任务额外加载 `hot62_r3_at200_scene14.pth`，对应七卡机 `runs/hot62_r3_scene14/`。启动前检查文件 SHA-256 和包内 `detector_sha256`，再加载 `head` 与 `calibration`。更换检测权重后需重新提取特征、训练场景头并校准。
- `vision/engine/deim/deim.py::DEIM.forward` 返回检测结果和当帧特征。场景头按顺序拼接归一化前的 CLS、主干后两层与编码器末层的空间均值，共 1056 维。物体任务不读取场景权重，视频和扫描不运行场景头。
- `perception/models/vision_process.py` 管理子进程和请求互斥。子进程重设 `PYTHONPATH` 并移除 `LD_PRELOAD`、`LD_LIBRARY_PATH`、`PYTHONHOME`。扫描、视频和环视共用一个进程。卡住时查 `vision_worker.py` 每 20 s 写入的栈，`object_timeout_s` 默认 120 s，涵盖等待请求锁、传图和推理。
- `perception/models/vision/model.py` 对 RGB 拉伸到 640×640，普通帧只做检测。环视帧同时请求检测和场景分类。类别下标 0–61 对应 H01–H62，定位用原图归一化 `xyxy` 框。查 `_target_boxes` 的同类 NMS（0.65）、H49/H50 与 H21/H35 定向 NMS（0.75）、任务类别和 `--detection-confidence`（默认 0.40）。非镜子物体框面积至少 95% 落在置信度 ≥ 0.75 的镜子框内时跳过。
- `SceneHead` 用温度校准后的最高类别概率作为 `scene_confidence`。视野不足、范围外或类别模糊都可能返回 U00，即使分数很高也按未知处理。

## 视频在刷新，扫描或线索没有前进

`recording/run_log.py` 写入 `event=semantic_queue`。按 `queue_event` 区分事件，用 `details.job_id` 对照 `cycle_decision.result.details.semantic_received_jobs`。队列入口在 `perception/session.py::SemanticPerception`。

| 症状 | 记录与解释 |
| --- | --- |
| 任务没有检测结果 | 从 `queued` 的 `source`、`views` 确认图像来源、位姿、时间和地图系。扫描有 `started`，视频先推理后入队，直接进入 `completed`。推理异常中止运行 |
| 有结果但无可用线索 | `completed.detection` 记录模型首选。接收时 `begin_cycle` 按分数降序跳过已否决实例，每个地图系和拍摄时刻只交付一条线索。实际选中的框和 `clue_ids` 见 `semantic_received_jobs`。按 `ready_monotonic_s` 判断就绪时间，交付早于日志写入 |
| 普通帧没有场景标签 | 视频和扫描调用 `detect`。仅环视调用 `scene_view` 并记录 `scene_label / scene_confidence` |
| 视频跳帧 | `_detection_loop` 优先从 FIFO 取停稳扫描，视频只留最新帧。`--detection-frequency-hz` 默认 10 Hz。查 `vision_frame` 的 `received / replaced / backlog / queue_wait_s / duration_s` |
| 视频命中却无新任务 | `_detect_video_frame` 按地图系、位置 0.5 m 和朝向 15° 取整分组，每组只接纳一次。检查暂停状态和 `vision_video_admission_skipped` |
| 扫描覆盖或等待异常 | `submit_scan` 冻结视角，`_enqueue_snapshot` 移交待接收表。`begin_cycle` 只登记同地图已完成的扫描，含未命中图。视频不登记覆盖。`pending_counts` 计入正在打包、在途、待接收和未消费的线索 |
| 普通检测暂停 | `pipeline/navigation_loop.py::_sync_perception_pause` 在排队线索、处理目标或终态时暂停扫描出队和结果接收。已发检测可完成，视频仍检测但不接纳新快照。只有 `fallback_clue` 时应恢复接收 |
| 快照满额 | 普通和环视共用 256 帧、2 GiB 上限，按 RGB 字节和实际冻结的 float32 深度计数。视频最多 64 帧，另限 32 个准备中的扫描。满额跳过新视频，扫描或环视报错 |

## 历史定位偏移或没有停靠点

1. `object_localization_started` 的 `timestamp_s / pose` 来自拍摄时刻，`map_timestamp_s / robot_pose` 来自当前导航帧。`perception/snapshots.py::clue_frame` 复用历史标定和对齐 RGB-D，搭配当前同坐标系地图。扩图可继续，地图系变化会使线索失效。缺深度时不借用新帧。
2. `perception/object_localizer.py` 先将检测框四边各内缩 15%，无有效深度再查全框。取有限正深度投影到机器人平面后的坐标中位数。没有背景过滤，遇到椅子等空心轮廓时，核对框内是否包含远处背景。查 `object_localized` 的 `target_source=hot62_bbox` 和 `sample_count`。
3. `target_source=bbox_obstacle`、`localization_method=obstacle_assumption`、`sample_count=0` 表示尝试沿框中心射线用首个占用格进入点估距，成功与否看 `target_world_xy`。未知格不提供距离，射线仍可命中超过 Hermes 单次写图距离的历史障碍。
4. `navigation/target_search.py::plan_object_standoff` 优先检查距目标 0.60–0.90 m 的当前位置，否则在 0.60–2.0 m 圆域选点。每条线索最多发出三次接近动作。物体任务 `completion_basis=standoff_command_completed` 表示停靠命令执行成功，无到达后复检。失败与保底路径见 [导航排错](navigation.md)。

## 场景确认

- `pipeline/navigation_loop.py::_confirm_scene_at_target` 先拍后转，转回初始朝向后停稳，整圈只计一次票。转向失败会放弃本轮。每张 `scene_view` 有 `view_id / heading_world_rad / scene_label / scene_confidence / objects`。
- `perception/scene_confirmation.py::vote_scene` 使用本轮各方向的单帧标签，不按置信度加权。查 `scene_vote` 的 `counts`（已去掉 U00）、`valid_votes` 和 `target_votes`。所有目标标签合计至少两票且占有效票严格过半，才有 `confirmed=true`。
- 只有另一个单一场景也满足至少两票且严格过半时，`rejected=true` 才触发 `scene_objects_rejected`。按同地图系、同类别、世界距离 ≤ 0.5 m 排除环视中可定位实例对应的已有和后续线索。`unlocalized_objects` 无法跨图排除。
- 全部未知、仅一票或平票都只放弃本条线索，继续搜索。推理进程异常会中止运行，不能记为 U00。
