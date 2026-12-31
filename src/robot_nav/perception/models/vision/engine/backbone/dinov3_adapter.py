"""
DEIMv2: Real-Time Object Detection Meets DINOv3
Copyright (c) 2025 The DEIMv2 Authors. All Rights Reserved.
---------------------------------------------------------------------------------
Modified from DINOv3 (https://github.com/facebookresearch/dinov3)

Copyright (c) Meta Platforms, Inc. and affiliates.

This software may be used and distributed in accordance with
the terms of the DINOv3 License Agreement.
"""


import torch
import torch.nn as nn
import torch.nn.functional as F

from .dinov3 import DinoVisionTransformer


class SpatialPriorModulev2(nn.Module):
    def __init__(self, inplanes=16):
        super().__init__()

        # 1/4
        self.stem = nn.Sequential(
            *[
                nn.Conv2d(3, inplanes, kernel_size=3, stride=2, padding=1, bias=False),
                nn.SyncBatchNorm(inplanes),
                nn.GELU(),
                nn.MaxPool2d(kernel_size=3, stride=2, padding=1),
            ]
        )
        # 1/8
        self.conv2 = nn.Sequential(
            *[
                nn.Conv2d(inplanes, 2 * inplanes, kernel_size=3, stride=2, padding=1, bias=False),
                nn.SyncBatchNorm(2 * inplanes),
            ]
        )
        # 1/16
        self.conv3 = nn.Sequential(
            *[
                nn.GELU(),
                nn.Conv2d(2 * inplanes, 4 * inplanes, kernel_size=3, stride=2, padding=1, bias=False),
                nn.SyncBatchNorm(4 * inplanes),
            ]
        )
        # 1/32
        self.conv4 = nn.Sequential(
            *[
                nn.GELU(),
                nn.Conv2d(4 * inplanes, 4 * inplanes, kernel_size=3, stride=2, padding=1, bias=False),
                nn.SyncBatchNorm(4 * inplanes),
            ]
        )

    def forward(self, x):
        c1 = self.stem(x)
        c2 = self.conv2(c1)     # 1/8
        c3 = self.conv3(c2)     # 1/16
        c4 = self.conv4(c3)     # 1/32

        return c2, c3, c4


class DINOv3STAs(nn.Module):
    """DINOv3 and the spatial-prior adapter shared by both visual tasks."""
    def __init__(self):
        super().__init__()
        self.dinov3 = DinoVisionTransformer()
        self.sta = SpatialPriorModulev2(inplanes=32)
        self.convs = nn.ModuleList(
            nn.Conv2d(384 + channels, 224, kernel_size=1, bias=False)
            for channels in (64, 128, 128)
        )
        self.norms = nn.ModuleList(nn.SyncBatchNorm(224) for _ in self.convs)

    def forward(self, x):
        patches, cls = self.dinov3(x, (5, 8, 11))
        features = []
        h, w = x.shape[-2] // 16, x.shape[-1] // 16
        for patch, detail, conv, norm in zip(patches, self.sta(x), self.convs, self.norms):
            feature = patch.transpose(1, 2).view(x.shape[0], -1, h, w).contiguous()
            feature = F.interpolate(feature, size=detail.shape[-2:], mode="bilinear", align_corners=False)
            features.append(norm(conv(torch.cat((feature, detail), dim=1))))
        return features, cls, patches
