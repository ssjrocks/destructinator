"""A CPU render of M_FlameVolume's march (tools/editor/make_effects.py, FLAME), for looking at a flame without the game:
a side view of a pool fire, by day over a sky and by night over black. Same noise (noise.py), same numbers.

    python3 tools/fx/flame_preview.py OUT.png [D L LEAN SEP]   (pool diameter m, flame length m, lean per m up, kW/m2)
"""
import math
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "editor"))
import noise  # noqa: E402


def blackbody_table():
    # make_effects.py's, without importing unreal.
    src = (Path(__file__).resolve().parents[1] / "editor" / "make_effects.py").read_text()
    i, j = src.index("def blackbody(kelvin):"), src.index("# A flame, ray marched")
    ns = {"math": math}
    exec(src[i:j], ns)
    lum, col = [], []
    for k in range(600, 2601, 100):
        l, c = ns["blackbody"](k)
        lum.append(math.log10(l))
        col.append(c)
    return np.array(lum), np.array(col)


def smoothstep(a, b, x):
    t = np.clip((x - a) / (b - a), 0, 1)
    return t * t * (3 - 2 * t)


def probit(p):
    p = min(max(p, 0.01), 0.99)
    return math.log(p / (1 - p)) / 1.702


def render(D=13.0, Lf=12.0, lean=0.8, sep=45.0, time=0.0, steps=40, width=400):
    tex = noise.texture()
    bl, bc = blackbody_table()
    a = c = 0.5 * D
    clear = min(max((sep - 20) / 120, 0.08), 1.0)
    kelvin = (max(sep, 140) * 1e3 / 5.670374419e-8) ** 0.25
    heat = (kelvin, probit(clear), 2.0, 1.5 / math.sqrt(D))
    R, top = 1.35 * a, 1.4 * Lf
    x0, x1, z0, z1 = -R + min(0, lean * top), R + max(0, lean * top), -0.05 * Lf, top
    px = (x1 - x0) / width
    xs = np.arange(x0, x1, px)
    zs = np.arange(z1, z0, -px)
    X, Z = np.meshgrid(xs, zs)
    ys = np.linspace(-R, R, steps + 1)
    dl = ys[1] - ys[0]
    rng = np.random.default_rng(3)
    jit = rng.random(X.shape)
    T = np.ones(X.shape)
    L = np.zeros(X.shape + (3,))
    rise = 1.3 * D * heat[3]
    for i in range(steps):
        Y = ys[0] + (i + jit) * dl
        h = Z / Lf
        ox, oy = X - lean * Z, Y
        r = np.sqrt((ox / a) ** 2 + (oy / c) ** 2)
        m = np.stack([X, Y, Z - rise * time], -1) / (0.9 * D) + 7.0
        w = noise.sample(tex, m * 0.45)[..., 1:4] - 0.5
        mm = m + 0.7 * w
        n1 = noise.sample(tex, mm)[..., 0]
        n2 = noise.sample(tex, mm * 2.7 + 0.31)[..., 1]
        z = np.clip((0.6 * n1 + 0.4 * n2 - 0.481) / 0.076, -3, 3)
        Rh = (1.0 + (0.3 - 1.0) * np.clip(h, 0, 1)) * (0.85 + 0.15 * np.clip(h * 8, 0, 1))
        keep = (h > 0) * smoothstep(-0.35, 0.35, z - (h - 1) / 0.33) * np.clip((Rh * (1 + 0.15 * z) - r) * 4, 0, 1)
        Ts = heat[0] * (1 + 0.11 * z) * (1 - 0.12 * np.clip(h - 0.3, 0, 1))
        zsm = (noise.sample(tex, mm * 0.6 + 0.7)[..., 2] - 0.535) / 0.12 + 0.8 * (np.clip(h, 0, 1) - 0.5)
        black = smoothstep(heat[1] - 0.3, heat[1] + 0.3, zsm)
        Ts = Ts + (775 + 50 * z - Ts) * black
        k = heat[2] * keep * (1 + 0.5 * black)
        al = 1 - np.exp(-k * dl)
        xk = np.clip((Ts - 600) / 100, 0, 19.999)
        ix = xk.astype(int)
        f = xk - ix
        lum = 10 ** (bl[ix] + (bl[ix + 1] - bl[ix]) * f)
        col = bc[ix] + (bc[ix + 1] - bc[ix]) * f[..., None]
        L += (T * al * lum)[..., None] * col
        T *= 1 - al
    return L, T, (x0, x1, z0, z1), dict(clear=clear, kelvin=kelvin, puff=heat[3])


def tonemap(L, exposure):
    v = L * exposure
    v = v / (1 + v)  # Reinhard per channel
    return np.where(v <= 0.0031308, 12.92 * v, 1.055 * np.power(np.clip(v, 0, None), 1 / 2.4) - 0.055)


if __name__ == "__main__":
    out = sys.argv[1]
    args = [float(v) for v in sys.argv[2:6]] if len(sys.argv) >= 6 else []
    L, T, box, info = render(*args) if args else render()
    sky = np.array([0.55, 0.7, 1.0]) * 5000  # a clear sky near the horizon, cd/m^2
    day = tonemap(L + T[..., None] * sky, 1 / 4000)
    lum = 0.2126 * L[..., 0] + 0.7152 * L[..., 1] + 0.0722 * L[..., 2]
    night = tonemap(L, 1.5 / max(np.quantile(lum[lum > 1], 0.9), 1) if (lum > 1).any() else 1)
    img = np.concatenate([day, np.ones((day.shape[0], 6, 3)), night], 1)
    from PIL import Image

    Image.fromarray((np.clip(img, 0, 1) * 255).astype(np.uint8)).save(out)
    print("box x %.1f..%.1f z %.1f..%.1f m; clear share %.2f, %.0f K, puffing %.2f Hz" % (*box, info["clear"], info["kelvin"], info["puff"]))
    print("drawn luminance: mean over the flame %.0f cd/m2, 99th percentile %.0f; flame covers %.0f %% of the box's view"
          % (lum[T < 0.9].mean() if (T < 0.9).any() else 0, np.quantile(lum, 0.99), 100 * (T < 0.5).mean()))
