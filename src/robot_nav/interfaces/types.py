"""导航算法内部数据契约，全部只依赖标准库。

约定：长度单位为米，角度单位为弧度（逆时针为正）。除显式标注外，
坐标系由使用处上下文（如 NavigationFrame.pose 的 map.frame_id）决定。"""

from __future__ import annotations

from dataclasses import dataclass, field
from enum import Enum
from functools import cached_property
from typing import Any, Mapping, Optional, Sequence, Tuple

from robot_nav.interfaces.clearance import clearance_mask as build_clearance_mask


# 栅格数据：外层为行（y），内层为列（x），None 表示该格未知/无效。
Grid = Sequence[Sequence[Optional[float]]]
# 深度图：单位为米，None 表示该像素无有效深度。
DepthImage = Sequence[Sequence[Optional[float]]]
# 单像素 RGB 三元组，取值 0-255。
RGB = Tuple[int, int, int]
# RGB 图像：外层为行（y），内层为列（x）。
RgbImage = Sequence[Sequence[RGB]]


@dataclass(frozen=True)
class Pose2D:
    """二维位姿。x_m、y_m 单位为米，yaw_rad 逆时针为正。坐标系由使用处声明。"""

    x_m: float
    y_m: float
    yaw_rad: float


@dataclass(frozen=True)
class ObstacleMap:
    """占用栅格。occupancy[row][col]，值 0.0 自由、1.0 占用、None 未知。

    resolution_m 为每格边长（米/格）；origin 为格 (row=0, col=0) 中心在世界
    坐标系中的位姿，列沿 origin 局部 +x 方向增长，行沿 origin 局部 +y 方向
    增长；frame_id 为地图所在坐标系。
    """

    occupancy: Grid
    resolution_m: float
    origin: Pose2D
    frame_id: str
    # 人工墙格已叠加到 occupancy；保留位置以区分传感器占用和不可清除的约束。
    virtual_walls: frozenset[Tuple[int, int]] = frozenset()
    clearance_m: float = 0.0
    # 离散激光射线之间可能留下封闭小孔，前沿提取按此来源决定是否过滤。
    from_laser_scan: bool = False
    # 仅本快照推断为空闲的格子，参与规划，不能用作出发前已测得空闲的证据。
    inferred_free: frozenset[Tuple[int, int]] = frozenset()

    def measured_free(self, row: int, col: int) -> bool:
        return self.occupancy[row][col] == 0.0 and (row, col) not in self.inferred_free

    @cached_property
    def clearance_mask(self) -> Tuple[bytes, ...]:
        """只在本帧首次需要通行判断时计算；新快照不继承旧障碍的净空。"""
        return build_clearance_mask(self.occupancy, self.resolution_m, self.clearance_m)

    def exploration_value(self, row: int, col: int) -> Optional[float]:
        """车身净空只影响已知格的通行，不填补未知格。"""
        value = self.occupancy[row][col]
        if value is not None and self.clearance_m and self.clearance_mask[row][col]:
            return 1.0
        return value


@dataclass(frozen=True)
class CameraIntrinsics:
    """针孔相机内参。fx、fy 单位为像素，cx、cy 为主点像素坐标。"""

    fx: float
    fy: float
    cx: float
    cy: float


@dataclass(frozen=True)
class CameraExtrinsics:
    """相机光心在机器人前/左/上坐标系中的安装外参。

    yaw_rad 向左为正，pitch_down_rad 向下为正；roll_rad 表示从相机后方向
    镜头看时图像顺时针倾斜为正。长度单位为米，角度单位为弧度。
    """

    forward_m: float = 0.0
    left_m: float = 0.0
    height_m: float = 0.0
    yaw_rad: float = 0.0
    pitch_down_rad: float = 0.0
    roll_rad: float = 0.0


@dataclass(frozen=True, eq=False)
class CameraSample:
    """同一次采集的只读 RGB-D 数组与拍摄位姿，不携带占用图。

    rgb 为 H×W×3 uint8，depth_m 为对齐的 H×W 米制浮点数。
    timestamp_s 使用相机源时钟，pose 属于 map_frame_id 指定的地图系。
    """

    rgb: Any = field(repr=False)
    depth_m: Any = field(repr=False)
    intrinsics: CameraIntrinsics
    pose: Pose2D
    timestamp_s: float
    extrinsics: CameraExtrinsics
    map_frame_id: str


@dataclass(frozen=True)
class NavigationFrame:
    """单周期感知快照。timestamp_s 为采集时刻（秒）；pose 为机器人位姿；
    obstacle_map 为障碍图；depth 与 rgb 可选，depth 单位米；
    camera_intrinsics 为可选相机内参；camera_extrinsics_in_robot 为相机在
    机器人局部前/左/上坐标系中的六自由度外参（无相机时保持默认零外参）。

    探索、目标定位、停靠与路径检查共用本周期的 obstacle_map 快照。
    契约：pose 在进入 core 前必须已转换到 obstacle_map.frame_id 坐标系，
    core 内部不再做坐标转换。
    """

    timestamp_s: float
    pose: Pose2D
    obstacle_map: ObstacleMap
    depth: Optional[DepthImage] = None
    rgb: Optional[RgbImage] = None
    camera_intrinsics: Optional[CameraIntrinsics] = None
    camera_extrinsics_in_robot: CameraExtrinsics = field(
        default_factory=CameraExtrinsics
    )
    # Adapter 的组帧诊断快照；仅供日志读取，不参与决策。
    acquisition_timings: Tuple[Mapping[str, Any], ...] = field(default=(), compare=False, repr=False)


class SearchMode(str, Enum):
    """搜索语义：寻找具体物体，或判断机器人是否进入目的场景。"""

    OBJECT = "object"
    SCENE = "scene"


@dataclass(frozen=True)
class TargetSearchGoal:
    """语义搜索目标；target_text 描述物体或目的场景。"""

    target_text: str
    search_mode: SearchMode = SearchMode.OBJECT
    # Hot62 R3 的规范类别名。物体任务为指定类别，场景任务为相关物体清单。
    object_classes: Tuple[str, ...] = ()
    # 一个场景目标可接受多个标签，例如卫生间对应 R05 和 R06。物体任务为空。
    scene_ids: Tuple[str, ...] = ()


@dataclass(frozen=True)
class TargetObservation:
    """Hot62 R3 检出的物体。归一化 xyxy 框对应拍摄时的原图。"""

    bbox_norm: Tuple[float, float, float, float]
    class_text: str
    confidence: float


@dataclass(frozen=True)
class ScenePrediction:
    """当前画面的场景预测。R01 至 R14 为已知场景，U00 表示无法判断。"""

    label: str
    confidence: float


@dataclass(frozen=True)
class TargetClue:
    """目标线索的拍摄位姿与快照编号；pose 是机器人位姿，不是物体位置。"""

    clue_id: str
    pose: Pose2D
    timestamp_s: float
    map_frame_id: str
    job_id: int
    class_text: str


@dataclass(frozen=True)
class ObjectLocalization:
    """地图系物体位置。source 区分检测框深度与占用图射线估计。"""

    target_world_xy: Optional[Tuple[float, float]] = None
    source: str = ""
    sample_count: int = 0
    reason: str = ""


@dataclass(frozen=True)
class ObjectApproachState:
    """当前线索的接近状态，以及处理整批历史线索时保留的返回保底位姿。"""

    target: Optional[ObjectLocalization] = None
    destination: Optional[Pose2D] = None
    tried_positions: Tuple[Tuple[float, float], ...] = ()
    fallback_clue: Optional[TargetClue] = None
    history_localized: bool = False
    capture_turns: int = 0


@dataclass(frozen=True)
class ObservationView:
    """实际采集的水平视角。进入 observed_views 后才代表 Hot62 R3 已完成检测。

    map_visible_world_xy 保存地图视线可见点，用于原地复用覆盖。
    visible_world_xy 再剔除无法用深度确认可见的点，用于跨位置复用。坐标单位米。
    """

    pose: Pose2D
    camera_heading_world_rad: float
    horizontal_fov_rad: float
    timestamp_s: float
    camera_world_xy: Optional[Tuple[float, float]] = None
    visible_world_xy: Tuple[Tuple[float, float], ...] = ()
    map_visible_world_xy: Tuple[Tuple[float, float], ...] = ()
    depth_coverage_available: bool = False


@dataclass(frozen=True)
class FrontierCandidate:
    """一片前沿及其移动代表点。格坐标为 (row, col)，世界坐标和跨度用米表示。

    score 用于新方向排序，deferred_order 记录暂存方向的父节点序号与原排名。
    """

    candidate_id: str
    row: int
    col: int
    world_xy: Tuple[float, float]
    heading_world_rad: float
    frontier_cells: Tuple[Tuple[int, int], ...]
    frontier_span_m: float
    path_distance_m: float
    score: float
    deferred_order: Optional[Tuple[int, int]] = None


@dataclass(frozen=True)
class FrontierRegion:
    """跨地图更新关联的 Frontier 区域，边界使用世界坐标。

    deferred_order 为暂存时的（观测节点序号，本轮排名）；None 表示可优先探索。
    暂存方向按节点从新到旧、同节点排名从小到大恢复。"""

    region_id: str
    boundary_world_xy: Tuple[Tuple[float, float], ...]
    deferred_order: Optional[Tuple[int, int]] = None


@dataclass(frozen=True)
class BlockedFrontierRegion:
    """因未知路径超限或路径受阻被屏蔽的整片边界，独立于当前候选及其编号保存。

    boundary_world_xy 保留已关联的区域边界；本次运行中不自动解除屏蔽。
    """

    region_id: str
    boundary_world_xy: Tuple[Tuple[float, float], ...]


@dataclass(frozen=True)
class RelativePoseCommand:
    """相对机器人当前位姿的移动量。forward_m 向前、left_m 向左、yaw_rad 逆时针为正。"""

    forward_m: float = 0.0
    left_m: float = 0.0
    yaw_rad: float = 0.0


class SearchPhase(Enum):
    """语义目标搜索的阶段。"""

    SCANNING = "scanning"
    BACKTRACKING = "backtracking"
    WAITING_FOR_SEMANTICS = "waiting_for_semantics"
    REVISITING_TARGET = "revisiting_target"
    LOCALIZING_OBJECT = "localizing_object"
    APPROACHING_OBJECT = "approaching_object"
    STOPPED = "stopped"
    COMPLETE = "complete"
    FAILED = "failed"


class SearchDirectionState(Enum):
    """一次实际探索移动的进度；尚未选择的方向由 FrontierRegion 暂存。"""

    COMMITTED = "committed"
    EXPLORED = "explored"
    INVALIDATED = "invalidated"
    STALLED = "stalled"


@dataclass(frozen=True)
class ObservationNode:
    """一次探索移动：出发位置、选中目标和执行结果。

    position_world_xy 也是本轮暂存方向的父节点位置；destination_world_xy
    就是选中的 Frontier 点和底盘命令目标，两者不再各存一份。坐标单位为米。
    heading_world_rad 为选点时的世界系朝向（弧度），用于历史显示。
    """

    node_id: str
    position_world_xy: Tuple[float, float]
    candidate_id: str
    destination_world_xy: Tuple[float, float]
    heading_world_rad: float
    state: SearchDirectionState = SearchDirectionState.COMMITTED
    execution_reason: str = ""


@dataclass(frozen=True)
class SearchState:
    """由搜索核心更新，运行层传给下一周期。帧内几何缓存和感知快照各自独立。"""

    phase: SearchPhase = SearchPhase.SCANNING

    # 本轮冻结的扫描计划。已采集视角的数量就是下一朝向的下标。
    scan_headings_world_rad: Tuple[float, ...] = ()
    scan_views: Tuple[ObservationView, ...] = ()
    scan_observation_points: Tuple[Tuple[float, float], ...] = ()
    scan_local_point_count: int = 0  # 扣除可复用覆盖之前的可见边界点数
    scan_skipped_point_count: int = 0  # 本轮因额外转角过大而跳过的小前沿点数

    # 完成视频判定的扫描才登记覆盖。持续输入的视频本身不算待处理线索。
    observed_views: Tuple[ObservationView, ...] = ()
    pending_semantic_jobs: int = 0  # 保留定位快照的待处理线索数

    # 跨帧维护区域编号与暂存顺序。因路径超限或受阻被屏蔽的区域保留到任务结束。
    frontier_regions: Tuple[FrontierRegion, ...] = ()
    next_frontier_region_id: int = 0
    active_frontier_id: Optional[str] = None
    blocked_frontier_regions: Tuple[BlockedFrontierRegion, ...] = ()

    # 最近一次提取的孔洞过滤统计，每次刷新覆盖。
    frontier_hole_filter_applied: bool = False
    ignored_frontier_hole_count: int = 0
    ignored_frontier_hole_area_m2: float = 0.0
    ignored_frontier_cell_count: int = 0

    # 历史保留所有探索移动。分支栈只存当前路径，回退时先返回栈顶的出发点。
    observation_history: Tuple[ObservationNode, ...] = ()
    branch_node_ids: Tuple[str, ...] = ()
    backtrack_node_id: Optional[str] = None

    # 线索标识拍摄时刻与位姿。定位结果、停靠重试和保底返回记录在接近状态中。
    active_target_clue: Optional[TargetClue] = None
    object_approach: ObjectApproachState = field(default_factory=ObjectApproachState)


class NavigationStatus(Enum):
    """导航单周期结果的总体状态。"""

    OK = "ok"
    INVALID_INPUT = "invalid_input"
    NO_SOLUTION = "no_solution"
    NEEDS_SCAN_CAPTURE = "needs_scan_capture"
    NEEDS_OBJECT_LOCALIZATION = "needs_object_localization"
    MISSING_DATA = "missing_data"


class ActionKind(Enum):
    """搜索核心要求执行的动作类型。运行层按类型执行，不解析字符串步骤名。

    MOVE_TO_POSE 指定世界系目标位姿，沿途检查未知路径长度。TURN_IN_PLACE 只请求原地转向。"""

    MOVE_TO_POSE = "move_to_pose"
    TURN_IN_PLACE = "turn_in_place"


class ActionConstraint(Enum):
    """动作的执行约束。REQUIRE_KNOWN_PATH 表示未知路径超限时按可恢复失败处理。"""

    NONE = "none"
    REQUIRE_KNOWN_PATH = "require_known_path"


class ActionPurpose(Enum):
    """动作的算法用途，供采样策略和失败恢复使用。"""

    SCAN_TURN = "scan.turn"
    EXPLORE = "explore.move"
    RESUME = "explore.resume"
    BACKTRACK = "backtrack.return"
    APPROACH = "object.approach"
    FALLBACK = "object.fallback_return"
    FALLBACK_TURN = "object.fallback_turn"


@dataclass(frozen=True)
class NavigationAction:
    """世界目标给 destination，原地转向给 command。purpose 决定失败恢复分支。"""

    kind: ActionKind
    purpose: ActionPurpose
    destination: Optional[Pose2D] = None
    command: Optional[RelativePoseCommand] = None
    candidate_id: Optional[str] = None
    node_id: Optional[str] = None

    @property
    def constraint(self) -> ActionConstraint:
        """所有世界目标都用决策地图检查路径，只有原地转向走普通接口。"""
        if self.kind is ActionKind.TURN_IN_PLACE:
            return ActionConstraint.NONE
        return ActionConstraint.REQUIRE_KNOWN_PATH


class ActionOutcome(Enum):
    """动作的执行结果类别；SUCCEEDED 以外的可恢复类别由核心决定后续。"""

    SUCCEEDED = "succeeded"
    STALLED = "stalled"
    INTERRUPTED = "interrupted"
    PATH_UNKNOWN = "path_unknown"
    PATH_BLOCKED = "path_blocked"


@dataclass(frozen=True)
class ActionExecutionResult:
    """运行层交付的同步执行反馈；设备离线等系统错误直接抛出异常。"""

    outcome: ActionOutcome
    reason: str = ""
    rejected_path_world_xy: tuple = ()
    unknown_length_m: Optional[float] = None
    limit_m: Optional[float] = None
    total_path_length_m: Optional[float] = None


@dataclass(frozen=True)
class NavigationDebug:
    """供排错使用的可读信息。stage 为当前算法步骤的说明性标签，
    message 为人类可读说明，details 为附加键值。

    本结构与动作执行无关：运行层按 NavigationAction 执行动作，
    不读取 stage 字符串来判断或改变行为。"""

    stage: str
    message: str = ""
    details: Mapping[str, Any] = field(default_factory=dict)


@dataclass(frozen=True)
class NavigationResult:
    """导航单周期输出。action 仅在 status 为 OK 时有意义，否则为 None；
    state 为周期结束后的显式搜索状态，调用方应将其作为下一周期的输入。"""

    status: NavigationStatus
    action: Optional[NavigationAction]
    debug: NavigationDebug
    state: SearchState


def result(
    status: NavigationStatus,
    state: SearchState,
    stage: str,
    message: str,
    action: Optional[NavigationAction] = None,
    details: Optional[Mapping[str, Any]] = None,
) -> NavigationResult:
    """集中构造单周期结果，使各行为只描述状态变化与请求的动作。

    ``stage`` 只用于日志说明；运行层按 ``action.kind`` 执行，不解析该字符串。
    """
    return NavigationResult(
        status=status,
        action=action,
        debug=NavigationDebug(stage=stage, message=message, details=details or {}),
        state=state,
    )
