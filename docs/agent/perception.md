# 感知排错

先读同一次 JSONL 的 `run_start.configuration`，核对任务、解释器、权重目录和阈值。
源码路径相对 `src/robot_nav/`，参数默认值见 [navigation.json](../../configs/navigation.json)。
JSONL 只保留结构化检测结果，原图、检测框和场景命中记录见 [Rerun 排错](visualization.md)。

## 目标和启动

1. `pipeline/launch.py::_assemble_and_run` 先解析目标，再创建可视化、感知与设备。Hermes 只读预检跳过感知，不能据此判断模型可用。
2. `perception/models/targets.py::resolve_goal` 查 [targets.json](../../src/robot_nav/perception/models/targets.json) 的编号、名称和别名，忽略大小写、下划线与空格写法的差异。匹配失败或关联物体清单为空时，启动中止。
   - 物体用 `--object-class` 或 `--target`。确认实际检测的规范类别，例如沙发是 `H01 sofa`，不同用途的桌子都归到 `H04 table`。
   - 场景查 `scene_objects_selected` 的 `scene_ids` 和 `object_classes`。泛指卫生间时 R05、R06 都算命中，指定公共卫生间时只认 R06。
3. `_build_perception` 启动一个视觉子进程。查 `vision_model_selected` 和 `data/run_logs/semantic-*/models/vision.log`。模型初始化失败时尚未创建底盘。

## 加载失败、推理卡住或类别错误

- 推理解释器看 `object_python`。`pipeline/cli.py::_default_object_python` 先找当前环境同级和 `~/micromamba/envs/` 下的 `robot-nav`，再用当前解释器。推理环境核对 Python 3.11、PyTorch 2.5.1、torchvision 0.20.1、NumPy 和 Pillow。`object_device` 与仿真渲染设备独立。
- `--vision-model-dir` 默认为 `data/models/`。`vision/model.py::_weights` 校验 `hot62_r6.pth` 的 SHA-256、版本、类别顺序、输入尺寸和两套逐类阈值。物体和场景权重在同一文件内。开发机从模型服务器项目目录的 `current/models/` 获取权重，历史版本查 `models/releases/`。[随车同步](../hermes.md#同步随车版本)按提交中的文件名和 `SHA256` 核对两端。
- `VisionModel.score_frame` 处理 800×800 原视图和 960×960 水平翻转视图。`vision/engine/deim/deim.py::DEIM.forward` 返回框、CLS、特征金字塔、编码特征和图块。两个视图各走一次同一主干，合并后只占一个窗口位置。物体候选裁图复用同一主干的 DINO 权重，场景头直接复用整图特征。
- 每个送检帧只调用一次 `VisionProcess.infer`，扫描读取已有预测。场景全图分支将 CLS 和三层空间均值组成的 1056 维向量与 1536 维图块统计拼接，再结合 5×5 布局特征。
- `perception/models/vision_process.py` 管理子进程和通信管道。子进程重设 `PYTHONPATH` 并移除 `LD_PRELOAD`、`LD_LIBRARY_PATH`、`PYTHONHOME`。卡住时查 `vision_worker.py` 每 20 s 写入的栈，`object_timeout_s` 默认 120 s，涵盖传图和推理。
- 物体查 `vision/objects.py::_pair_proposals` 把翻转框还原到原图，合并同类且互为最佳匹配的框。排查漏检时依次看 `_proposals` 的去重和镜像排除、`regions.py` 的区域特征、`ObjectHead` 的重打分与框修正，再查 `VisionModel.select`。框坐标是原图归一化 `xyxy`。单视图初筛下限为 0.075，合并时为 0.091，重新打分后的保留下限为 0.028。`vision_model_selected.thresholds` 保存任务使用的阈值，`confidence` 为 `null` 时沿用模型逐类设置。
- 场景查 `vision/scene.py::SceneHead`。全图特征、5×5 布局和物体分布共同给出 14 类分数和视野、范围、混合三项判断。`raw_scene_confidence` 是温度校准后的最高类别概率。若未通过校准后的场景判定，或分数低于 `--scene-confidence`（默认 0.60），`raw_scene_label` 为 U00。这一帧占用窗口位置但不投票。

## 跨帧判断

- `perception/session.py::_detection_loop` 是唯一的视频推理入口。`observe_rgbd_frame` 只覆盖一个待取样本，默认上限 10 Hz。核对 `vision_frame` 的 `received / replaced / frame_count / queue_wait_s / duration_s` 区分相机帧、覆盖和推理耗时。
- `perception/temporal.py::VideoWindow` 最多保留 5 个已推理帧，漏检也占位。同地图源时间必须递增。换地图或相邻间隔超过 `max(1 秒, 2 个采样周期)` 时清空。只保留位置相距 ≤ 0.5 m、朝向差 ≤ 15° 的连续后缀。
- `_matched_indices` 按 IoU 降序做同类框一对一匹配。都有深度时要求 IoU ≥ 0.3 且世界位置差 ≤ 0.5 m。缺深度时要求 IoU ≥ 0.5。至少另一帧匹配才保留。
- `frame_count / window_end_s / raw_detection / raw_scene_label` 对应最新帧。融合后的物体取最近有重复命中的帧，可能早于末帧。核对 `window_start_s / sample_count / object_votes` 和 `completed.representative`。场景按标签计数，最高已知票 `scene_votes` 不足 3 时为 U00。

## 视频在刷新，扫描或线索没有前进

JSONL 在 `event=semantic_queue` 下用 `queue_event` 区分事件。`completed` 的 `details.job_id` 对应 Rerun 中的 J 编号。

| 现象 | 核对位置 |
| --- | --- |
| 视频有框但没有线索 | `_admit_video_clue` 只接纳当前帧仍命中的实例。按地图系、0.5 m 位置和 15° 朝向分组，组内按 `instance_overlap` 去重。处理目标时 `clue_admission_paused` 暂停接纳和领取，窗口继续更新，恢复前排入的图不能新建线索 |
| 有记录却未定位 | 只有 `completed.source=video` 生成物体线索。核对 `cycle_decision.result.details.semantic_received_jobs` 中的 `job_id / clue_ids`。跨地图失效。每帧只接纳首个新实例，其他框后续仍可接纳 |
| 同一方向反复扫描 | `pipeline/navigation_loop.py::_observe_direction` 要求同地图、同视角，末帧不早于导航帧。真实领取线索则转定位，否则满 5 帧才登记覆盖和 `completed.source=scan`。等待上限为 3 秒与 6 个采样周期中的较大值。超时扫描重选，设备和推理异常向上抛出 |
| 低频或断流 | 交叉看 `vision_frame` 的采集时间差和推理耗时。实际推理过慢可能让每帧间隔都超过窗口限制。Hermes 由设备连续推送，Habitat 等待时通过 `advance_video` 推进渲染 |
| 历史线索积压 | `pending_count` 只计尚持有定位快照的线索。上限 64 张、2 GiB。满额时跳过新线索并累加 `vision_video_admission_skipped`。滑动窗口独立保留最近 5 帧 |

## 历史定位偏移或没有停靠点

1. `object_localization_started` 的 `timestamp_s / pose` 来自拍摄时刻，`map_timestamp_s / robot_pose` 来自当前导航帧。`perception/snapshots.py::frame_from_view` 复用历史标定和对齐 RGB-D，搭配当前同坐标系地图。扩图可继续，地图系变化会使线索失效。缺深度时不借用新帧。
2. `perception/object_localizer.py` 先将检测框四边各内缩 15%，无有效深度再查全框。取有限正深度投影到机器人平面后的坐标中位数。没有背景过滤，遇到椅子等空心轮廓时，核对框内是否包含远处背景。查 `object_localized` 的 `target_source=hot62_bbox` 和 `sample_count`。
3. `target_source=bbox_obstacle`、`localization_method=obstacle_assumption`、`sample_count=0` 表示尝试沿框中心射线用首个占用格进入点估距，成功与否看 `target_world_xy`。未知格不提供距离，射线仍可命中超过 Hermes 单次写图距离的历史障碍。
4. `navigation/target_search.py::plan_object_standoff` 优先检查距目标 0.60–0.90 m 的当前位置，否则在 0.60–2.0 m 圆域选点。每条线索最多发出三次接近动作。物体任务 `completion_basis=standoff_command_completed` 表示停靠命令执行成功，无到达后复检。失败与保底路径见 [导航排错](navigation.md)。

## 目标命中与中断

- `pipeline/launch.py` 将 `SemanticPerception.target_detected` 以 `stop_requested` 传入适配器。命中先固定证据并置位，再写显示。感知不发动作，取消与停稳确认见[真机排错](hermes.md)。
- 物体任务只在接纳新实例时置位。确认停稳后 `acknowledge_object_stop` 等待同一快照交付，暂停新线索并清除信号。这使接近时不会因重复检测再次停车。`take_target_clue` 领取后，`localize_object` 消费历史快照。

## 场景确认

- `_detection_loop` 全程匹配 `goal.scene_ids`。同一已知标签在最近 5 个已推理帧达到 3 次立即保存首个命中窗口，唤醒执行器并结束本次检测。R05、R06 各自计数，U00 不触发。关联物体只引导接近。
- 运行层确认停车后才发布 `scene_found` 和 `scene.found`。查 `frame_count / window_start_s / window_end_s / scene_label / scene_votes / sample_count`。事件的 `pose / heading_world_rad` 是命中帧的车身位姿与相机朝向，停车位姿查决策帧。无法确认停车时按设备故障退出。
