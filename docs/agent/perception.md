# 感知排错

先读同一次 JSONL 的 `run_start.configuration`，核对配置路径、任务模式、解释器与阈值。
下文路径相对 `src/robot_nav/`，参数默认值见 [navigation.json](../../configs/navigation.json)。
JSONL 省略图像、帧和掩码，原图和合图见 [Rerun 排错](visualization.md)。

## 从启动到一个检测任务

1. `__main__.py` 只为需要外部凭据的场景任务读取密钥。Hermes 预检不装配感知，也不能证明推理可用。
2. `pipeline/launch.py::_assemble_and_run` 在创建可视化和设备前解析场景预设。
   `perception/models/yoloe_targets.json` 的 `scenes` 按完整别名匹配，忽略大小写和多余空格。
   无匹配或线索清单为空则中止，不会为生成类别请求模型。成功时看 `scene_objects_selected`。
3. `_build_perception` 为两种模式启动 YOLOE 进程，仅场景模式创建确认客户端。
   物体模式用 `--object-class` 或原目标。场景模式只用预设类别。核对 `yolo_model_selected` 的
   `model_path` 和 `class_mapping`。例如 `沙发`、`sofa` 固定映射为 `couch`，未收录的名称原样交给编码器。
4. 事件由 `recording/run_log.py` 写入 `event=semantic_queue`。以 `queue_event` 区分类型，
   用 `details.job_id` 对照决策中的 `semantic_received_jobs`。环视的 `interaction_id` 单独编号。

| 排查目标 | 记录与解释 |
| --- | --- |
| 识别的输入 | `queued` 的 `source` 为 `scan` 或 `video`。在 `views` 查拍摄时间、位姿和地图系。每个任务只含一帧 |
| 结果是否有效 | `completed.detection` 记录 `found / class_text / bbox_norm / yolo_confidence`。取模型通过门槛的最高分实例。未检出是有效结果，模型异常传回主线程并中止 |
| 何时产生线索 | `cycle_decision.result.details.semantic_received_jobs` 的 `clue_ids`。地图系不同、重复拍摄时间或命中已否决实例时不发线索。结果先交付再输出日志，时序看 `ready_monotonic_s` |
| 为什么没有 HTTP 请求 | 物体模式不需要模型服务。场景模式只在成功停靠、完成环视并停稳后发送一次合图。前沿使用几何排序，见 [导航排错](navigation.md) |

## YOLOE 启动与推理

- 缺包或 CUDA 不可用时查 `object_python`。`pipeline/cli.py::_default_object_python`
  依次找当前环境同级、`~/micromamba/envs/` 下的 `robot-nav`，最后用当前解释器。
  模型环境需要 `ultralytics>=8.4.0` 与 CLIP 分词器。`object_device` 只控制 YOLOE，CUDA 用 FP16。
  `perception/models/yoloe_process.py` 为子进程重设 `PYTHONPATH`，移除
  `LD_PRELOAD`、`LD_LIBRARY_PATH`、`PYTHONHOME`。
- 加载时尝试下载编码器，先查 `object_yolo_model` 指向的 `yoloe-26s-seg.pt`
  同目录是否有 `mobileclip2_b.ts`。两者取自 `ultralytics/assets` 的 `v8.4.0`。
  `-pf.pt` 不支持本项目的自定义文本类别。`yolo_model_selected` 的
  `details.model_path / class_mapping` 记录实际权重与每个类别的提示词。
- 加载或推理卡住时读 `data/run_logs/semantic-*/models/yoloe.log`。
  `yoloe_worker.py` 每 20 s 输出一次长调用栈，真正的等待上限看 `object_timeout_s`
  （默认 120 s）。扫描、视频和环视共用一个进程，等待请求锁的时间计入本次请求超时。
- `perception/models/yoloe.py::detect_boxes` 把 `--yolo-confidence`（默认 0.70）传入模型。
  框按置信度降序返回，`retina_masks` 应与原图同尺寸。`yoloe_worker.py` 按实例传输框、类别、分数和位压缩掩码。
  `yoloe_process.py::_decode_mask` 校验字节数，按原图尺寸还原只读掩码。
- 模型选择和初始化发生在创建设备前。YOLOE 初始化失败不会进入 Hermes 正式清图或运动。

## 视频在刷新，扫描或线索没有前进

定位 `perception/session.py::SemanticPerception`。按下表核查 `cycle_decision.result.details` 及感知事件。

| 症状 | 检查与解释 |
| --- | --- |
| 视频跳帧 | `_detection_loop` 优先从 FIFO 取停稳扫描。视频只留最新一帧，默认上限 10 Hz。看 `yolo_frame` 的 `received / replaced / backlog / queue_wait_s / duration_s` |
| 视频命中却无新任务 | `_detect_video_frame` 按地图系、位置 0.5 m 和朝向 15° 取整分组，每组只接纳一次。成功接纳才有 `queued → completed`，无 `started`。检查暂停和 `yolo_video_admission_skipped` |
| 方向漏查或重复 | `submit_scan` 冻结视角，`_enqueue_snapshot` 在同一把锁内从准备表移交到待接收表。扫描有 `started`。仅 `begin_cycle` 接收同地图的已完成扫描时登记覆盖，含未命中图。视频不登记 |
| 队列为空但仍停等 | `pending_counts` 计入正在打包、在途、待接收和未消费的线索。不能只看 `semantic_queued`。未命中立即释放图像，覆盖保留到接收 |
| 暂停接收 | `pipeline/navigation_loop.py::_sync_perception_pause` 在有排队线索、处理目标或终态时暂停扫描出队和结果接收。已发检测可完成，视频仍检测但不收新快照。只有 `fallback_clue` 时应恢复接收 |
| 图像预算 | 普通快照最多 256 帧、2 GiB，每像素按 RGB 3、深度 4、最佳掩码 1 字节预留。视频最多 64 帧，未打包扫描另限 32 帧。满额跳过新视频，扫描报错。环视保留所有实例，和普通快照共用预算 |

## 历史定位偏移或没有停靠点

1. `object_localization_started` 的 `timestamp_s / pose` 来自拍摄时刻，`map_timestamp_s / robot_pose`
   来自当前导航帧。`perception/snapshots.py::clue_frame` 复用历史标定和对齐 RGB-D，
   搭配当前同坐标系地图。扩图可继续，`frame_id` 变化会使线索失效。缺深度不借用新帧。
2. `localize_object` 从任务快照取出同一个 YOLOE 实例，直接使用其框和掩码。
   查 `object_localized` 的 `target_source`（`yoloe_mask / yoloe_bbox / bbox_obstacle`）、`mask_available` 和 `mask_used`。
3. `perception/object_localizer.py` 依次尝试掩码、框中央、全框和框中心射线。
   只要有可计算的有限正深度点即可定位，不设最少 8 点或背景过滤门槛。
   `target_source=bbox_obstacle`、`localization_method=obstacle_assumption`、`sample_count=0`
   表示尝试用首个占用格进入点估距，成功与否看 `target_world_xy`。未知格不提供距离。
   Hermes 的 5 m 截断只作用于激光写入，射线仍可命中更远的历史占用。
4. `navigation/target_search.py::plan_object_standoff` 先检查距目标 0.60–0.90 m 的当前位置，
   否则在 0.60–2.0 m 全圆域选点，优先靠近机器人一侧的 0.75 m 理想点，再比较路径。
   看 `standoff_candidate_count`、`standoff_clearance_m` 和 `standoff_*_cells`。
   `unreachable` 含净空排除，`excluded` 含距已试点不足 0.20 m 的位置。
5. 每条线索最多发出三次接近动作，失败后 `recover_object_motion` 清空目的地。
   `completion_basis=standoff_command_completed` 表示停靠命令执行成功，无到达后重新测距。
   `object.clue_failed` 后继续历史线索，排空后若曾定位则恢复探索，全部无法定位才保底返回。
   `STOPPED` 对应退出码 3，详见 [导航排错](navigation.md)。

## 场景确认

- `pipeline/navigation_loop.py::_confirm_scene_at_target` 逐向采集 `scene_view`，每张用 YOLOE 留下入镜实例。
  转向失败按线索失败恢复。停稳后 `session.py::confirm_scene` 发送编号合图和原场景名。
- `perception/scene_confirmation.py` 只解析布尔 `found` 和 0–1 的 `confidence`。
  `found=true` 且达到 `--scene-confidence`（默认 0.90）才成功。低分肯定继续搜索，不排除实例。
  无有效判断时 `found=None`，运行层报错中止。
- 仅明确否决触发 `scene_objects_rejected`。按同地图系、同类别、世界距离 ≤ 0.5 m
  过滤环视中已定位实例对应的已有和后续线索。`unlocalized_objects` 无法跨图排除。
  普通帧只保留最高分实例，若它已被排除，不会改用同帧次高分实例。

## 场景请求失败或等待时间长

- 随车 `hri` 用户的 `nav-vlm.service` 提供 Ollama，监听 `127.0.0.1:11434`。
  查看 `systemctl --user status nav-vlm.service` 和 `journalctl --user -u nav-vlm.service`。
  开发机使用随车服务需单独转发该端口。服务运行不等于模型已加载，首次加载计入 `vlm_timeout_s`（默认 90 s）。
- `perception/models/vlm_client.py::is_local_qwen` 匹配回环主机、`/v1/chat/completions`、
  `chat_completions` 和 `qwen3.5:4b` 时不发送云端密钥。其他场景配置先读
  `ROBOT_NAV_VLM_API_KEY`，再尝试 OpenCode 的 `opencode-go` 凭据，排错时不要输出密钥。
- 查 `_post_json` 的 HTTP 状态码和异常。OpenCode Go 的 `MissingSessionID` 对照
  `x-opencode-session`，同一次导航共用 UUID。Chat Completions 要求 `finish_reason=stop`。
  随车 Qwen 使用 JSON Schema、`temperature=0`、`reasoning_effort=none` 和最多 128 个输出 token。
