#!/usr/bin/env python3
"""Generate v2.6.4 matte milky-white leading-edge ice textures: rime_le.png & rime_le_NML.png.

Horizontal axis (s / U): repeats seamlessly every 1.0 m along the leading edge.
Vertical axis (t / V): non-repeating, V=0 (bottom row of PNG) at stagnation crest
up to V=1 (top row of PNG) at 0.30 m aft:
  - 0.00..0.12 (0-3.6 cm):  solid matte milky-white ice crest (no dark blue-gray gloss)
  - 0.12..0.32 (3.6-9.6 cm): dense matte bumpy white rime ice
  - 0.32..1.00 (9.6-30 cm): fading airflow-aligned white streaks
Alpha is equalized per t-row so mipmaps keep consistent coverage along each station.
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


def equalize_mip_rows(alpha_01, target_profile):
    """Adjusts each t-row's soft coverage toward target_profile without clipping to black/white."""
    out = alpha_01.copy()
    for y in range(out.shape[0]):
        row = out[y]
        tgt = float(target_profile[y])
        if tgt <= 0.01:
            out[y] = row * (tgt / max(float(row.mean()), 1e-4))
            continue
        mean_r = float(row.mean())
        if mean_r > 1e-4:
            ratio = np.clip(tgt / mean_r, 0.35, 2.2)
            out[y] = np.clip(row * ratio, 0.0, 1.0)
    return out


def main():
    rng = np.random.default_rng(SEED)
    out_dir = Path(__file__).resolve().parent / "textures"
    out_dir.mkdir(parents=True, exist_ok=True)

    # In OBJ8/OpenGL UV, V=0 maps to the bottom row (y = H - 1) of the PNG.
    t = np.linspace(1.0, 0.0, H, dtype=np.float32)[:, None]
    t_1d = t[:, 0]

    bumps_coarse = periodic_fbm_x(W, H, [12, 24, 48], [12, 24, 48], [0.55, 0.30, 0.15], rng)
    bumps_fine = periodic_fbm_x(W, H, [32, 64, 128], [32, 64, 128], [0.50, 0.32, 0.18], rng)
    streaks = periodic_fbm_x(W, H, [18, 36, 72, 144], [3, 5, 8, 12], [0.35, 0.30, 0.22, 0.13], rng)
    streak_break = periodic_fbm_x(W, H, [16, 32], [8, 16], [0.6, 0.4], rng)

    # Zone weights along t:
    # Solid milky crest: 0..0.12
    w_crest = 1.0 - smoothstep(0.08, 0.16, t)
    # Dense bumpy rime band: 0.12..0.32
    w_rime = smoothstep(0.08, 0.16, t) * (1.0 - smoothstep(0.26, 0.38, t))
    # Fading aft streaks: 0.32..1.00
    w_tail = smoothstep(0.24, 0.36, t)

    # Height field for normal map (subtle bumpy frost/rime relief)
    h_crest = 0.50 + 0.22 * bumps_coarse + 0.14 * bumps_fine
    h_rime = 0.58 + 0.30 * bumps_coarse + 0.22 * bumps_fine
    h_tail = 0.22 + 0.34 * streaks + 0.14 * bumps_fine
    height = w_crest * h_crest + w_rime * h_rime + w_tail * h_tail

    # Matte milky-white albedo across ALL zones (no dark blue-gray metallic slab)
    col_crest_r = 0.90 + 0.08 * bumps_coarse
    col_crest_g = 0.92 + 0.06 * bumps_coarse
    col_crest_b = 0.95 + 0.04 * bumps_coarse

    col_rime_r = 0.88 + 0.10 * bumps_fine
    col_rime_g = 0.91 + 0.08 * bumps_fine
    col_rime_b = 0.94 + 0.05 * bumps_fine

    col_tail_r = 0.86 + 0.10 * streaks
    col_tail_g = 0.89 + 0.09 * streaks
    col_tail_b = 0.93 + 0.06 * streaks

    r = np.clip(w_crest * col_crest_r + w_rime * col_rime_r + w_tail * col_tail_r, 0.0, 1.0)
    g = np.clip(w_crest * col_crest_g + w_rime * col_rime_g + w_tail * col_tail_g, 0.0, 1.0)
    b = np.clip(w_crest * col_crest_b + w_rime * col_rime_b + w_tail * col_tail_b, 0.0, 1.0)

    # Alpha profile
    a_crest = 0.92 + 0.08 * bumps_coarse
    a_rime = 0.86 + 0.14 * bumps_fine
    tail_fade = np.clip((1.0 - t) / 0.70, 0.0, 1.0) ** 1.15
    a_tail = np.clip((streaks * 0.78 + streak_break * 0.22) * (0.42 + 0.98 * tail_fade), 0.0, 1.0)
    alpha = np.clip(w_crest * a_crest + w_rime * a_rime + w_tail * a_tail, 0.0, 1.0)

    w_c1 = 1.0 - smoothstep(0.08, 0.16, t_1d)
    w_r1 = smoothstep(0.08, 0.16, t_1d) * (1.0 - smoothstep(0.26, 0.38, t_1d))
    w_t1 = smoothstep(0.24, 0.36, t_1d)
    target_cov = (
        w_c1 * 0.95
        + w_r1 * 0.93
        + w_t1 * (0.64 * np.clip((1.0 - t_1d) / 0.70, 0.0, 1.0) ** 1.25)
    )
    alpha = equalize_mip_rows(alpha, target_cov)

    rgba = np.stack([
        np.round(r * 255.0),
        np.round(g * 255.0),
        np.round(b * 255.0),
        np.round(alpha * 255.0),
    ], axis=-1).astype(np.uint8)
    Image.fromarray(rgba, mode="RGBA").save(out_dir / "rime_le.png", optimize=True)

    # Normal map + XP11 NORMAL_METALNESS encoding:
    # Low glossiness everywhere (matte chalky white ice, zero metallic sheen)
    dx = (np.roll(height, -1, axis=1) - np.roll(height, 1, axis=1)) * 0.5
    dy = np.zeros_like(height)
    dy[1:-1] = (height[2:] - height[:-2]) * 0.5
    bump_strength = w_crest * 2.8 + w_rime * 4.6 + w_tail * 2.4
    nx = -dx * bump_strength
    ny = dy * bump_strength
    nz = np.ones_like(height)
    inv_len = 1.0 / np.sqrt(nx * nx + ny * ny + nz * nz)
    nx *= inv_len
    ny *= inv_len

    # Matte glossiness: ~20-56 out of 255 across all zones
    gloss = (
        w_crest * (0.10 + 0.08 * bumps_coarse)
        + w_rime * (0.09 + 0.11 * bumps_fine)
        + w_tail * (0.12 + 0.10 * streaks)
    )
    nml = np.stack([
        np.round(np.clip(nx * 0.5 + 0.5, 0.0, 1.0) * 255.0),
        np.round(np.clip(ny * 0.5 + 0.5, 0.0, 1.0) * 255.0),
        np.full((H, W), 8, dtype=np.float32),
        np.round(np.clip(gloss, 0.0, 1.0) * 255.0),
    ], axis=-1).astype(np.uint8)
    Image.fromarray(nml, mode="RGBA").save(out_dir / "rime_le_NML.png", optimize=True)

    print(
        f"Generated matte v2.6.4 rime_le.png ({W}x{H}): "
        f"crest_rgb=({rgba[-20:, :, 0].mean():.1f},{rgba[-20:, :, 1].mean():.1f},{rgba[-20:, :, 2].mean():.1f}), "
        f"crest_alpha={alpha[-20:].mean():.3f}, "
        f"rime_alpha={alpha[int(H*0.72):int(H*0.88)].mean():.3f}, "
        f"tail_alpha={alpha[:int(H*0.15)].mean():.3f}, "
        f"crest_gloss={nml[-20:, :, 3].mean():.1f}, "
        f"rime_gloss={nml[int(H*0.72):int(H*0.88), :, 3].mean():.1f}"
    )


if __name__ == "__main__":
    main()
