import numpy as np


class TerrainSampler:
    def __init__(self, A, B, C, areas):
        self.A = A
        self.B = B
        self.C = C
        self.areas = areas
        self.cdf = np.cumsum(areas)
        self.total_area = float(self.cdf[-1])

    def sample(self, n: int, oversample: float = 1.6) -> np.ndarray:
        N = int(max(n * oversample, n + 1))
        r = np.random.rand(N) * self.total_area
        tri_idx = np.searchsorted(self.cdf, r, side="right")
        tri_idx = np.clip(tri_idx, 0, len(self.cdf) - 1)

        r1 = np.random.rand(N)
        r2 = np.random.rand(N)
        s = np.sqrt(r1)
        u = 1.0 - s
        v = s * (1.0 - r2)
        w = s * r2

        A = self.A[tri_idx]
        B = self.B[tri_idx]
        C = self.C[tri_idx]
        P = (A * u[:, None]) + (B * v[:, None]) + (C * w[:, None])
        return P.astype(np.float32, copy=False)
