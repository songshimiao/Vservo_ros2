"""Weight-compatible JointNet architecture; only Watermelon .pt assets are consumed.

No imports of Watermelon capture/preview/runtime, no model download or training.
The four-channel input is RGB plus fruit-box mask (not depth).
"""
import copy
import torch
from torch import nn
from torch.nn import functional as F


class Block(nn.Sequential):
    def __init__(self, cin, cout):
        super().__init__(nn.Conv2d(cin, cout, 3, padding=1, bias=False), nn.BatchNorm2d(cout), nn.SiLU(),
                         nn.Conv2d(cout, cout, 3, padding=1, bias=False), nn.BatchNorm2d(cout), nn.SiLU())


class JointNet(nn.Module):
    def __init__(self):
        super().__init__()
        from ultralytics import YOLO
        original = YOLO('yolo11n.yaml', task='detect').model
        self.encoder = nn.ModuleList(copy.deepcopy(list(original.model)[:9]))
        self.d16 = Block(384, 96)
        self.d32 = Block(224, 64)
        self.d64 = Block(128, 48)
        self.d128 = Block(64, 32)
        self.full = Block(36, 16)
        self.range_head = nn.Conv2d(16, 1, 1)
        self.visible = nn.Linear(256, 1)
        self.root_head = nn.Conv2d(16, 1, 1)
        self.root_visible = nn.Linear(256, 1)

    def forward(self, x):
        original = x
        features = {}
        z = x[:, :3]
        for i, layer in enumerate(self.encoder):
            z = layer(z)
            if i in (0, 2, 4, 6, 8):
                features[i] = z
        def up(a, b):
            return F.interpolate(a, size=b.shape[-2:], mode='bilinear', align_corners=False)
        z = self.d16(torch.cat([up(z, features[6]), features[6]], 1))
        z = self.d32(torch.cat([up(z, features[4]), features[4]], 1))
        z = self.d64(torch.cat([up(z, features[2]), features[2]], 1))
        z = self.d128(torch.cat([up(z, features[0]), features[0]], 1))
        z = self.full(torch.cat([up(z, original), original], 1))
        pool = features[8].mean((2, 3))
        return self.range_head(z)[:, 0], self.visible(pool)[:, 0], self.root_head(z)[:, 0], self.root_visible(pool)[:, 0]
