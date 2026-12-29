#!/usr/bin/env python3
"""Generate matte white leading-edge ice textures: rime_le.png & rime_le_NML.png.

U repeats along the edge; V = 0 (bottom row) is the stagnation line, V = 1 is 0.38 m aft.
The ice is solid at the front and breaks into small clumps along the aft edge.
"""
from pathlib import Path
import numpy as np
from PIL import Image

W = 1024
H = 1024
SEED = 26400


def periodic_fbm_x(w, h, freqs_x, freqs_y, weights, rng):
    """Generates noise strictly periodic in X (s) and smooth in Y (t)."""
    yy = np.linspace(0.0, 1.0, h, endpoint=False)[:, None]
    xx = np.linspace(0.0, 1.0, w, endpoint=False)[None, :]
    out = np.zeros((h, w), dtype=np.float32)
    for fx, fy, wt in zip(freqs_x, freqs_y, weights):
        grid = rng.standard_normal((fy + 2, fx)).astype(np.float32)
        gy = yy * fy
        gx = xx * fx
        iy0 = np.floor(gy).astype(np.int32)
        ix0 = np.floor(gx).astype(np.int32) % fx
        ix1 = (ix0 + 1) % fx
        fy_f = gy - iy0
        fx_f = gx - np.floor(gx)
        uy = fy_f * fy_f * (3.0 - 2.0 * fy_f)
        ux = fx_f * fx_f * (3.0 - 2.0 * fx_f)
        c00 = grid[iy0, ix0]
        c10 = grid[iy0, ix1]
        c01 = grid[iy0 + 1, ix0]
        c11 = grid[iy0 + 1, ix1]
        v = (c00 * (1.0 - ux) + c10 * ux) * (1.0 - uy) + (c01 * (1.0 - ux) + c11 * ux) * uy
        out += v * wt
    lo, hi = np.percentile(out, [1.0, 99.0])
    out = np.clip((out - lo) / max(hi - lo, 1e-6), 0.0, 1.0)
    return out


def smoothstep(a, b, x):
    t = np.clip((x - a) / max(b - a, 1e-6), 0.0, 1.0)
    return t * t * (3.0 - 2.0 * t)


def main():
    rng = np.random.default_rng(SEED)
    out_dir = Path(__file__).resolve().parent / "textures"
    out_dir.mkdir(parents=True, exist_ok=True)

    # In OBJ8/OpenGL UV, V=0 maps to the bottom row (y = H - 1) of the PNG.
    t = np.linspace(1.0, 0.0, H, dtype=np.float32)[:, None]
    t_1d = t[:, 0]

    lumps = periodic_fbm_x(W, H, [24, 52], [20, 44], [0.60, 0.40], rng)
    edge_n = periodic_fbm_x(W, 1, [11, 23, 47], [1, 1, 1], [0.55, 0.30, 0.15], rng)

    # Solid ice near the stagnation line, then a feathered aft edge that breaks up into 2-4 cm
    # clumps (real rime ends in roughness, not in a painted line). d < -1: solid, d > 1: clear.
    edge = 0.40 + 0.26 * edge_n[:1, :]
    d = (t - edge) / 0.20
    grain = periodic_fbm_x(W, H, [80, 170], [30, 64], [0.65, 0.35], rng)
    alpha = np.clip(0.5 - 0.75 * d + 1.25 * (grain - 0.5) * np.clip(1.4 - np.abs(d), 0.0, 1.0),
                    0.0, 1.0).astype(np.float32)
    alpha[np.broadcast_to(d, (H, W)) < -0.9] = 1.0
    alpha[np.broadcast_to(d, (H, W)) > 1.2] = 0.0

    # Loose beads beyond the edge: ice does not stop on one line.
    beads = periodic_fbm_x(W, H, [56, 110], [22, 42], [0.6, 0.4], rng)
    spread = smoothstep(0.55, 1.0, t) - smoothstep(0.90, 0.99, t)
    halo = np.clip((beads - 0.66) * 8.0, 0.0, 1.0) * (1.0 - spread * 0.6)
    halo = halo * smoothstep(-0.2, 0.3, d) * (1.0 - smoothstep(1.2, 2.2, d))
    alpha = np.maximum(alpha, halo).astype(np.float32)
    alpha[t_1d > 0.985, :] = 0.0

    # Grain and pits give the thin ice some tone; flat white read as paint.
    tone = 0.11 * (lumps - 0.5) + 0.10 * (grain - 0.5)
    r = 0.87 + tone
    g = 0.895 + 0.92 * tone
    b = 0.935 + 0.75 * tone
    height = 0.5 + 0.35 * lumps

    rgba = np.stack([np.round(r * 255.0), np.round(g * 255.0), np.round(b * 255.0),
                     np.round(alpha * 255.0)], axis=-1).astype(np.uint8)
    Image.fromarray(rgba, mode="RGBA").save(out_dir / "rime_le.png", optimize=True)

    # Normal map + XP11 NORMAL_METALNESS encoding:
    # Low glossiness everywhere (matte chalky white ice, zero metallic sheen)
    dx = (np.roll(height, -1, axis=1) - np.roll(height, 1, axis=1)) * 0.5
    dy = np.zeros_like(height)
    dy[1:-1] = (height[2:] - height[:-2]) * 0.5
    bump_strength = 5.0
    nx = -dx * bump_strength
    ny = dy * bump_strength
    nz = np.ones_like(height)
    inv_len = 1.0 / np.sqrt(nx * nx + ny * ny + nz * nz)
    nx *= inv_len
    ny *= inv_len

    gloss = 0.10 + 0.08 * lumps
    nml = np.stack([
        np.round(np.clip(nx * 0.5 + 0.5, 0.0, 1.0) * 255.0),
        np.round(np.clip(ny * 0.5 + 0.5, 0.0, 1.0) * 255.0),
        np.full((H, W), 8, dtype=np.float32),
        np.round(np.clip(gloss, 0.0, 1.0) * 255.0),
    ], axis=-1).astype(np.uint8)
    Image.fromarray(nml, mode="RGBA").save(out_dir / "rime_le_NML.png", optimize=True)

    print("rime_le.png + rime_le_NML.png written")


if __name__ == "__main__":
    main()
