# The effects' 32^3 noise texture (DestructDust.cpp MakeNoise), ported to numpy for offline previews of the materials.
import numpy as np

M = np.uint64(0xFFFFFFFF)


def hash32(x):
    x = x.astype(np.uint64) & M
    x ^= x >> np.uint64(16)
    x = (x * np.uint64(0x7feb352d)) & M
    x ^= x >> np.uint64(15)
    x = (x * np.uint64(0x846ca68b)) & M
    x ^= x >> np.uint64(16)
    return x


def hash01(x, y, z, salt):
    u = lambda v: v.astype(np.int64).astype(np.uint64) & M
    h = (u(x) * np.uint64(73856093)) & M
    h ^= (u(y) * np.uint64(19349663)) & M
    h ^= (u(z) * np.uint64(83492791)) & M
    h ^= np.uint64(salt)
    return (hash32(h) & np.uint64(0xFFFFFF)).astype(np.float64) / float(0x1000000)


def worley(P, cells, salt):
    Q = P * cells
    X = np.floor(Q).astype(np.int64)
    best = np.full(P.shape[:-1], 10.0)
    for k in (-1, 0, 1):
        for j in (-1, 0, 1):
            for i in (-1, 0, 1):
                C = X + np.array([i, j, k])
                W = (C % cells + cells) % cells
                F = C + np.stack([hash01(W[..., 0], W[..., 1], W[..., 2], salt + s) for s in range(3)], -1)
                best = np.minimum(best, np.linalg.norm(F - Q, axis=-1))
    return np.clip(best, 0, 1)


def value(P, cells, salt):
    Q = P * cells
    X = np.floor(Q).astype(np.int64)
    f = Q - X
    f = f * f * (3 - 2 * f)
    at = lambda i, j, k: hash01((X[..., 0] + i) % cells, (X[..., 1] + j) % cells, (X[..., 2] + k) % cells, salt)
    lerp = lambda a, b, t: a + (b - a) * t
    A = lerp(lerp(at(0, 0, 0), at(1, 0, 0), f[..., 0]), lerp(at(0, 1, 0), at(1, 1, 0), f[..., 0]), f[..., 1])
    B = lerp(lerp(at(0, 0, 1), at(1, 0, 1), f[..., 0]), lerp(at(0, 1, 1), at(1, 1, 1), f[..., 0]), f[..., 1])
    return lerp(A, B, f[..., 2])


def texture(n=32):
    """RGBA in 0..1 as the shader reads it: x Billow, y Soft, z SoftB, w SoftA; indexed [z, y, x, c]."""
    g = (np.arange(n) + 0.5) / n
    Z, Y, X = np.meshgrid(g, g, g, indexing="ij")
    P = np.stack([X, Y, Z], -1)
    billow = 0.55 * (1 - worley(P, 4, 11)) + 0.3 * (1 - worley(P, 8, 23)) + 0.15 * (1 - worley(P, 16, 37))
    soft = 0.55 * value(P, 4, 51) + 0.3 * value(P, 8, 67) + 0.15 * value(P, 16, 83)
    softb = 0.6 * value(P, 4, 101) + 0.4 * value(P, 8, 131)
    softa = 0.6 * value(P, 4, 151) + 0.4 * value(P, 8, 181)
    t = np.stack([billow, soft, softb, softa], -1)
    return np.round(np.clip(t, 0, 1) * 255) / 255


def sample(tex, uvw):
    """Trilinear, wrapping; uvw [..., 3] in texture units (1 = one tile)."""
    n = tex.shape[0]
    q = uvw * n - 0.5
    i0 = np.floor(q).astype(np.int64)
    f = q - i0
    out = 0
    for dz in (0, 1):
        for dy in (0, 1):
            for dx in (0, 1):
                w = (f[..., 0] if dx else 1 - f[..., 0]) * (f[..., 1] if dy else 1 - f[..., 1]) * (f[..., 2] if dz else 1 - f[..., 2])
                out = out + w[..., None] * tex[(i0[..., 2] + dz) % n, (i0[..., 1] + dy) % n, (i0[..., 0] + dx) % n]
    return out
