# 搜索与恢复排错

[状态机与代码入口](../diagrams/navigation-state-machine.png) · [可编辑源图](../diagrams/navigation-state-machine.drawio) · [搜索主线](../algorithm.md)

源码路径相对 `src/robot_nav/`。主循环见 `pipeline/navigation_loop.py`，分派与执行反馈见
`navigation/navigator.py`。下文的 `frontiers.py`、`exploration.py`、`scan.py`、`scan_state.py`、`target_search.py` 均在 `navigation/` 下。

## 先还原出问题的周期

按 JSONL 的 `cycle` 对齐事件，字段定义在 `recording/run_log.py`。先看决策输入，再看动作反馈，最后核对下一帧。

| 事件 | 先查什么 |
| --- | --- |
| `cycle_decision` | `pose`、`obstacle_map`、`camera` 是决策输入。`result.stage`、`result.action.purpose`、`result.command.target_world_xy` 是即将执行的决定 |
| `hermes_action` | 查看实际目标、剩余路径、取消和终态。Habitat 没有此事件 |
| `cycle_result` | 同步执行后的 `stage`、`details`、`state` 在顶层。可恢复失败可能将原决定改为 `motion.*` 或目标恢复分支 |
| 下一轮 `cycle_decision` | 用实测位姿、更新后的地图与接收的线索解释下一次选择。成功反馈不会把机器人位姿改写成目标位姿 |

- 以下 `details` 和 `state` 在决策事件中均位于 `result` 下。枚举值写为小写。`stage` 仅供诊断，恢复由动作目的和 `ActionOutcome` 分派。
- `run_navigation_cycle` 在记录最终决策前就可能完成采图或定位，因此中间的 `NEEDS_*` 请求不一定落盘。
  环视在同一 `cycle` 内额外记录多次 `scene.turn`，每次转向各有一条 `cycle_decision`。
- 后台 `semantic_queue` 事件按 `details.job_id` 对照 `semantic_received_jobs`，不能仅按写入先后判断哪次决策已收到结果。详见 [感知排错](perception.md)。

## 看得到边界，为什么没有移动候选

从 `exploration.py::refresh_frontier_regions` 追到 `frontiers.py::extract_frontiers`。
`run_navigation_cycle` 取帧后创建 `DecisionContext`，其中 `frontiers()` 按排除点复用几何结果。
采图后若上一移动刚被标为已探索，排除点会改变，同一帧也要重算。区域屏蔽和 ID 关联始终在缓存外。

| 判定位置 | 输入与排除条件 |
| --- | --- |
| `reachable_free_distances` | 前沿与停靠共用四邻接 BFS。原始自由格还要通过车身净空。机器人所在格不可用时，取欧氏格距最近的可通行格作起点。没有自由格则返回空 |
| `_find_frontier_cells` | 可达格的八邻域内至少有一个图内未知格。地图外不产生前沿，但会计入路径未知长度 |
| `_filter_frontier_holes` | 仅 `from_laser_scan=True` 时检查前沿邻接的未知区。按原始占用八连通，封闭且面积 ≤ 0.05 m² 才忽略，触图边或超面积则保留。只影响本次边界与未知侧朝向，不填地图 |
| `_merge_frontier_fragments` | 先按八邻接成段，连续段不按长度拆开。断段沿四邻可达格距离在 `int(0.30 / resolution_m)` 步内且未知侧朝向夹角 ≤ 45° 才合并 |
| `_build_frontier_candidates` | 合并后的包围框对角跨度至少 0.50 m。代表点沿 BFS 路径至少 0.35 m，离历史尝试点须大于 `max(0.40 m, 2 格)`。每片只选一个，先比较周围障碍净空，再看与合格点质心的距离、路径步数和行列号 |
| `match_frontier_regions` | 先排除被屏蔽边界，再关联本轮区域，由 `refresh_frontier_regions` 提交新状态。采图时的覆盖计算只使用完整边界 |

- `state.frontier_hole_filter.applied=false` 表示未执行过滤，例如 Habitat 或本帧无可通行格。`ignored_hole_count` 数孔洞，`ignored_frontier_cell_count` 数被移除的边界格。
- `FrontierExtraction.boundary_cells` 在孔洞处理后、候选限制前保存。即使区域被屏蔽、太小或没有合格代表点，仍可供扫描。
  初次规划的 `frontier_scan_cell_count` 与 `frontier_move_candidate_count` 分别记录边界格数和最终移动候选数，仅在该次规划结果保留到回调时可见。
- Rerun 绿色轮廓画的是候选里的 `frontier_cells`。JSONL 的 `_compact_debug_details` 省去格子列表，保留 `frontier_candidates` 各项的 `frontier_cell_count`、`frontier_span_m` 和世界坐标。核对同一次刷新，勿把轮廓格数当作候选数。

## 镜头没有对准代表点，或同一位置反复拍摄

入口为 `scan.py::continue_scanning`。排查顺序为边界可见性、历史复用、朝向计划、采图与分析。

1. `frontier_observation_points` 从全部边界格心取距光心 **大于 0.10 m、至多 4 m** 的点。
   `_has_map_line_of_sight` 用原始 `occupancy` 查遮挡，途中只穿已知自由格，对角跨格检查两侧。Hermes 写图的 5 m 限制和扫描的 4 m 限制分别生效，见 [真机排错](hermes.md)。
2. `unobserved_observation_points` 同时扣除已检查和待处理覆盖。`world_point_key` 将米坐标取六位小数以抵消扩图尾差，视角与距离按原坐标计算。
   - 两次光心相距 ≤ 0.10 m 可复用 `map_visible_world_xy`。跨位置看 `visible_world_xy`，还要求方位变化 ≤ 30°，旧距离 ≤ `max(1.5 × 当前距离, 当前距离 + 0.5 m)`。
   - `_depth_supports_point` 在光心高度和上下 0.25 m 投影，每处查中心和四邻像素。越界、缺测或点比实测深度远超过 0.10 m，均不能登记该点的跨位置覆盖。
3. `build_unobserved_scan_headings` 按 2° 合并方位，优先少拍，再比较总转角。一个视场可能覆盖多个边界点。计划和观察点在本轮冻结，转角误差 ≤ 5° 才申请采图。无待查点也会按 `current_view` 拍一张。
4. `prepare_scan_capture` 合并冻结点和当前边界。`_local_coverage_points` 的 0.25 m 采样网格和首层未知格只用于记录覆盖。
   `submit_scan` 接纳后 `record_scanned_direction` 才推进。末张可在同周期选点并清空本轮计划，`state.scan_captured_count=0` 不能单独证明没拍图。
5. `perception/session.py::begin_cycle` 接收同一地图系内 Hot62 R3 已完成检测的扫描视角，`navigator.py::receive_perception` 按拍摄时间去重。
   扫描图没有检出目标也算已检查。视频帧可产生线索，但不登记扫描覆盖。

对照 `details.local_observation_point_count`（复用前）、`observation_point_count`（待查）、
`state.scan_views`（本轮采集）、`pending_observation_view_count`（待分析）和 `last_checked_view`（最近已检查）。
`motion.scan_recovered` 清空本轮计划，保留已检查和待处理记录，下帧按真实朝向重建。

## 为什么没有选中这个方向

- `frontier_selection_source` 为 `new` 时，`exploration.py::_rank_frontier_directions` 只在新方向间比较几何分。
  在 `details.frontier_candidates` 中核对 `score = frontier_span_m − 0.05 × path_distance_m`。高分优先，同分先比较路径短者，再比较区域 ID。
- `deferred` 表示回退或恢复暂存方向。即使当前几何分更高，也要等回到对应父节点才能恢复。
  `details` 中的新旧候选数是选择前的快照，`state.deferred_frontiers` 是提交后的暂存顺序。
- 检测置信度决定是否产生线索，不参与前沿排序。扫描最后一张图提交后即可选点，后到的线索等当前动作结束再处理。

## 返回顺序异常，或失败后又走向同一片区域

先按 `state.latest_node.node_id`、`state.latest_node.candidate_id` 和 `state.branch_node_ids` 区分一次移动、前沿区域与当前分支。
决策阶段 `explore.select`、`backtrack.resume` 对应的动作用途分别是 `explore.move`、`explore.resume`。以下入口均在 `exploration.py`。

- `commit_frontier_move` 只在真正提交探索或恢复移动时创建节点并压栈。`position_world_xy` 是出发点，`destination_world_xy` 才是目标。提交时已预置 `scanning`，最新节点仍为 `committed`。
  下一次 `select_exploration_target` 才调用 `mark_latest_committed_explored`。`tried_candidate_points` 排除所有非 `committed` 节点的目标位置。
- `defer_unselected_frontiers` 只给未选的新方向记下 `deferred_order=(历史节点下标, 本轮排名)`。
  `match_frontier_regions` 以世界边界精确重叠优先，再比自由区四邻一格的重叠。旧 ID 只能传给一个子区域，暂存顺序可传给多个。合并时优先较新的节点，同节点取较小排名。
- `begin_backtracking` 只返回栈顶出发点。`backtrack.return` 不添加节点，不消耗暂存方向。
  `pending_direction_count` 是出发前的数量。已在 0.25 m 内时直接检查，实际返回后由 `continue_backtracking` 在下一帧复核距离。
- 到达后 `resume_pending_direction` 优先恢复该节点仍有效的首个方向，用当前代表点提交 `backtrack.resume`。
  该节点没有暂存方向才出栈，若此时出现新候选则选点，否则继续退一层。完整历史仍保留。

| 动作用途与反馈 | 结果证据与后继行为 |
| --- | --- |
| 探索或恢复移动，普通失败 | `motion.frontier_rejected`，`rejection_scope=point`，节点变为 `invalidated`，从当前位置重查 |
| 探索或恢复移动，停滞（包括 Hermes 重发后仍停滞且未确认持续受阻，或已确认受阻但缺少有效规划路径） | `motion.stalled_continue`，节点为 `stalled`，不额外屏蔽整片 |
| 探索或恢复移动，拒绝路径非空或 `PATH_BLOCKED` | `rejection_scope=region`，保存整片世界边界。核对 `state.blocked_frontier_regions`、`rejected_path_world_xy` 与 `latest_node.execution_reason` |
| 返回节点失败，或下帧距父节点仍大于 0.25 m | `motion.backtrack_recovered`，跳过栈顶，释放该节点的暂存方向。查 `issue_kind`、`skipped_backtrack_node_id`、`released_frontier_ids`。未到达时另有 `distance_to_parent_m` |

- `filter_blocked_frontier_regions` 保留匹配过的完整边界，按自由区邻域过滤后续候选。换代表点、分裂或暂时消失不会清空本次运行的屏蔽记录。缺少要屏蔽的完整区域时，`recover_frontier_motion` 返回 `None`，运行层传播原异常。
- `interfaces/types.py::NavigationAction.constraint` 由 `kind` 决定。仅 `TURN_IN_PLACE` 走普通接口。
  `pipeline/navigation_loop.py::_send` 对探索、恢复、回退、目标接近和保底返回都传决策时的地图与位姿。
  `interfaces/geometry.py::measure_unknown_path_length` 按实际路径计未知格和地图外长度。`navigator.py::apply_execution_result` 给已恢复的 `PATH_UNKNOWN` 写入 `unknown_path_length_m`、`unknown_path_limit_m` 和 `checked_path_length_m`。
  真机人工墙与导航的区域屏蔽分属两层。设备取消或确认停止失败会中止运行，不进入上述恢复。

## 看见了目标却未完成

`navigator.py::navigate` 优先调用 `target_search.py::continue_target_search`。后台结果等当前动作结束后由 `_prepare_state` 接收，新线索不替换正在处理的线索。

- **没有接近命令。** 在 `semantic_queue` 中找 `queue_event=object_localized`，用 `details.job_id` 找到原图任务，用 `details.clue_id` 对照 `object.approach` 的 `clue_id` 或 `object.clue_failed` 的 `failed_clue_id`。
  定位使用历史图像和拍摄位姿，配当前地图。坐标系改变时直接放弃线索，可能没有定位事件。
  缺深度时 `bbox_obstacle` 是沿框中心找到的首个占用格假设，可能命中人工墙。框内深度定位、分类与检测失败见 [感知排错](perception.md)。
- **停靠只转向或不断换点。** `plan_object_standoff` 可复用距目标 0.60–0.90 m 的当前可达位置，否则搜 0.60–2.00 m 圆环，优先靠近机器人一侧的 0.75 m 理想点。
  `standoff_unreachable_cells` 包含净空不足或不连通的自由格。`recover_object_motion` 保留 `tried_positions`，清空 `destination`，下一帧排除距已尝试点不足 0.20 m 的位置。每条线索最多三次，候选耗尽可提前放弃。
- **线索用完后返回拍摄点。** `discard_object_clue` 保留本批 `fallback_clue` 和 `history_localized`。`continue_object_history` 在还有待处理任务时先进入 `object.wait_history`。
  有过成功定位则 `object.history_finished` 恢复探索。全批都未定位才尝试返回首条拍摄位姿。`_return_to_capture` 到点容差为 0.25 m，朝向容差为 5°，最多补转两次。保底结束或可恢复失败均为 `stopped`。
- **停靠成功后还在旋转。** 物体搜索下一周期直接 `object.complete`，无需重新识别。场景搜索由 `pipeline/navigation_loop.py::_confirm_scene_at_target` 先拍后转，转回初始朝向不重拍。每次转后检查地图系和 5° 容差，异常偏差放弃本条线索。
  仅 `scene_vote` 的 `confirmed=true` 才进入 `scene.complete`。核对各方向 `scene_view` 和 [投票规则](perception.md#场景确认)。本轮未确认时仍走 `object.clue_failed`。
- **环视否决后仍接近同类物体。** 仅 `scene_vote` 的 `rejected=true` 调用 `reject_scene_objects`。用 `scene_objects_rejected` 的 `objects`、`unlocalized_objects` 和 `clue_ids` 区分已排除实例、未定位检测和被移除的排队线索。关联要求同地图、同类且位置相距 ≤ 0.50 m。

## 长时间等待或提前退出

- `exploration.py::wait_for_semantics_or_finish` 在分支栈耗尽时检查 `pending_semantic_jobs`。有待处理工作则 `perception.wait`。
  `scan.py::continue_scanning` 在等待中仍重查移动候选和未覆盖的局部边界。`object.wait_history` 则优先处理剩余历史。
- `_sync_perception_pause` 在处理目标、还有排队线索或已到终态时暂停普通分析。查 `semantic_background_paused` 和 `semantic_clues_waiting`。
  只有保底线索 `fallback_clue` 时不会维持暂停，恢复后也可接纳新的视频候选。
- `pipeline/navigation_loop.py::run_navigation` 区分日志周期 `cycle` 与决策次数。`run_navigation_cycle` 返回的 `submitted_scan` 为真时，立即进入等待也会占用一次额度。
  `ok + waiting_for_semantics` 的纯等待不计数，每次 `wait_for_result` 最多等 1 秒。`pending_counts` 包含快照准备、在途、待接收结果和排队线索，不能只看 `semantic_queued`。
- `run_end.return_code` 为 0 表示搜索完成，3 表示保底停止，1 需区分 `explore.exhausted`、输入错误、`missing_data`、周期上限或 `run_error`。
  扫描和视频的 Hot62 R3 推理异常由后台传回主循环，环视异常由当前线程抛出，都会中止运行。
