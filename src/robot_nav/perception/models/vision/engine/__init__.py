"""Hot62 R3 和 Hot60 v1.1 共用的 DEIMv2 推理子集，原许可见同目录 LICENSE.md。

基于 vendor_deim60 的 DINOv3 适配器、HybridEncoder 和 DEIM 解码器。
本地改动包括移除训练注册与其他模型入口，固定 ViT-S/16，将最后一层
归一化前的 CLS 及多尺度特征直接返回，省去跨帧共享的特征钩子。
保留原权重键、部署融合及各文件中的版权声明。
DINOv3 许可见 backbone/dinov3/LICENSE.md。DEIM、D-FINE 和 DETR
相关部分所用的 Apache 2.0 许可见 deim/LICENSE。
"""
