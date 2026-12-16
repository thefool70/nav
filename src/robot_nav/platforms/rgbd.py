"""将真机和仿真的传感器数组冻结为导航帧使用的只读像素行。"""

from robot_nav.interfaces.types import DepthImage, RgbImage


def rgb_rows(image) -> RgbImage:
    """输入为 RGB8 或 Habitat 的 RGBA8，丢弃透明度通道。"""
    return tuple(tuple(map(tuple, row)) for row in image[:, :, :3].tolist())


def depth_rows(image) -> DepthImage:
    """输入为米制深度，允许单通道 H×W×1。无效值统一为 None。"""
    import numpy as np

    if image.ndim == 3:
        image = image.squeeze(axis=2)
    values = image.astype(object)
    values[~(np.isfinite(image) & (image > 0.0))] = None
    return tuple(map(tuple, values.tolist()))
