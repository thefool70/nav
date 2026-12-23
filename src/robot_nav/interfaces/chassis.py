"""底盘输入输出协议与可恢复执行错误；厂商实现在 platforms。"""

from typing import Optional, Protocol, Tuple, runtime_checkable

from robot_nav.interfaces.types import NavigationFrame, ObstacleMap, Pose2D, RelativePoseCommand


class RecoverableMotionError(RuntimeError):
    """目标点被规划器拒绝或无法到达，算法可淘汰该候选后继续。"""


class MotionPathUnknownError(RecoverableMotionError):
    """未知路径长度超过允许值；确认停止后传递路径和测量值。"""

    def __init__(
        self,
        message: str,
        path_world_xy: Tuple[Tuple[float, float], ...],
        *,
        unknown_length_m: Optional[float] = None,
        limit_m: Optional[float] = None,
        total_path_length_m: Optional[float] = None,
    ) -> None:
        super().__init__(message)
        self.path_world_xy = tuple(path_world_xy)
        self.unknown_length_m = unknown_length_m
        self.limit_m = limit_m
        self.total_path_length_m = total_path_length_m


class MotionStalledError(RuntimeError):
    """移动已停止但当前位置仍可用，算法应从下一帧继续探索。"""


class MotionBlockedError(RecoverableMotionError):
    """路径将穿过已有人工墙，或停稳后确认原规划路径持续受阻。上报前确认动作终止。"""


class ChassisInterface(Protocol):
    """底盘最小接口：读取导航帧、推进视频采集、发送相对位姿控制命令。

    厂商原始协议、单位换算与坐标转换由具体实现负责。两个发送接口均在
    导航线程响应创建时传入的 stop_requested 事件。中断后正常返回表示
    已停稳，调用方先检查事件再判断到位。Hermes 到位后可由下一动作替换
    旧 Action，无下一动作时调用 stop，退出时由 close 收尾。
    """

    def read_frame(self) -> NavigationFrame:
        """读取一帧感知快照（深度、位姿、障碍图与可选图像）。"""
        ...

    def advance_video(self) -> None:
        """导航线程等待感知时调用。仿真补一帧视频，异步设备只检查采集故障。"""
        ...

    def send_relative_pose(self, command: RelativePoseCommand) -> None:
        """同步执行命令；可恢复的不可达或停滞使用对应显式异常。"""
        ...

    def stop(self) -> None:
        """结束残留任务并确认停止，确认失败必须报错。"""
        ...


@runtime_checkable
class KnownSpaceChassisInterface(Protocol):
    """可检查实际规划路径的底盘扩展，由 Hermes 与 Habitat 实现。"""

    def send_relative_pose_in_known_space(
        self, command: RelativePoseCommand, obstacle_map: ObstacleMap,
        *, reference_pose: Pose2D,
    ) -> None:
        """按选点地图检查路径未知长度；超出 Adapter 允许值后确认取消并抛异常。"""
        ...
