"""Plays back action chunks at a steady rate with blending between chunks (no ROS imports)."""
from collections import deque

import numpy as np


class ChunkPlayer:
    def __init__(self, prefetch=4, blend=3):
        self.buf = deque()
        self.last = None
        self.prefetch = int(prefetch)
        self.blend = int(blend)

    def clear(self):
        self.buf.clear()
        self.last = None

    def need_request(self):
        return len(self.buf) <= self.prefetch

    def on_chunk(self, actions, skip=0):
        """Replace the queue with a fresh chunk; `skip` drops actions already out of date."""
        new = [np.asarray(a, dtype=np.float32) for a in list(actions)[max(0, int(skip)):]]
        if not new:
            return
        if self.last is not None and self.blend > 0:
            for i in range(min(self.blend, len(new))):
                w = (i + 1) / (self.blend + 1)
                new[i] = (1.0 - w) * self.last + w * new[i]
        self.buf = deque(new)

    def next_action(self):
        if not self.buf:
            return None
        self.last = self.buf.popleft()
        return self.last
