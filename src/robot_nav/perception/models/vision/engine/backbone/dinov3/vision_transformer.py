# Copyright (c) Meta Platforms, Inc. and affiliates.
#
# This software may be used and distributed in accordance with
# the terms of the DINOv3 License Agreement.

import torch
from torch import nn

from .layers import PatchEmbed, RopePositionEmbedding, SelfAttentionBlock


class DinoVisionTransformer(nn.Module):
    """Frozen dinov3_vits16 subset. All state is supplied by the selected checkpoint."""

    def __init__(self):
        super().__init__()
        self.patch_embed = PatchEmbed(
            img_size=224, patch_size=16, in_chans=3, embed_dim=384, flatten_embedding=False,
        )
        self.cls_token = nn.Parameter(torch.empty(1, 1, 384))
        self.storage_tokens = nn.Parameter(torch.empty(1, 4, 384))
        self.mask_token = nn.Parameter(torch.empty(1, 384))
        self.rope_embed = RopePositionEmbedding(embed_dim=384, num_heads=6, dtype=torch.float32)
        self.blocks = nn.ModuleList(
            SelfAttentionBlock(
                dim=384, num_heads=6, ffn_ratio=4, qkv_bias=True,
                mask_k_bias=True, init_values=1e-5,
            ) for _ in range(12)
        )
        self.norm = nn.LayerNorm(384, eps=1e-5)

    def forward(self, x, layers):
        patches = self.patch_embed(x)
        batch, height, width, _ = patches.shape
        cls = self.cls_token + 0 * self.mask_token
        x = torch.cat((cls.expand(batch, -1, -1), self.storage_tokens.expand(batch, -1, -1),
                       patches.flatten(1, 2)), dim=1)
        rope = self.rope_embed(H=height, W=width)
        features = []
        for index, block in enumerate(self.blocks):
            x = block(x, rope)
            if index in layers:
                # Skip one CLS token and four storage tokens.
                features.append(self.norm(x)[:, 5:])
        # The scene head uses CLS before normalization.
        return features, x[:, 0]
