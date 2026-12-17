"""
Copyright (c) 2024 The DEIM Authors. All Rights Reserved.
"""

import torch.nn as nn


__all__ = ['DEIM', ]


class DEIM(nn.Module):
    def __init__(self, \
        backbone: nn.Module,
        encoder: nn.Module,
        decoder: nn.Module,
    ):
        super().__init__()
        self.backbone = backbone
        self.decoder = decoder
        self.encoder = encoder

    def forward(self, x):
        pyramid, cls = self.backbone(x)
        encoded = self.encoder(pyramid)
        detections = self.decoder(encoded)
        # Same four features as the Hot60 v1.1 read-only hooks, scoped to this frame.
        return detections, (cls, pyramid[-2], pyramid[-1], encoded[-1])

    def deploy(self, ):
        self.eval()
        for m in self.modules():
            if hasattr(m, 'convert_to_deploy'):
                m.convert_to_deploy()
        return self
