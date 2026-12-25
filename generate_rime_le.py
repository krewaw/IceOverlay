#!/usr/bin/env python3
"""Generate Stage 2 leading-edge ice textures: rime_le.png & rime_le_NML.png.

Horizontal axis (s / U): repeats seamlessly every 1.0 m along the leading edge.
Vertical axis (t / V): non-repeating, V=0 (bottom row of PNG) at stagnation crest
up to V=1 (top row of PNG) at 0.30 m aft:
  - 0.00..0.10 (0-3 cm):  darker blue-gray glossy clear-ice imitation
  - 0.10..0.30 (3-9 cm):  dense white matte bumpy rime ice
  - 0.30..1.00 (9-30 cm): fading airflow-aligned streaks
Alpha is equalized per t-row so mipmaps keep consistent coverage along each station.
"""
from pathlib import Path
import numpy as np
from PIL import Image

W = 1024
H = 1024
SEED = 26300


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
        # smoothstep interpolation
        uy = fy_f * fy_f * (3.0 - 2.0 * fy_f)
        ux = fx_f * fx_f * (3.0 - 2.0 * fx_f)
        c00 = grid[iy0, ix0]
        c10 = grid[iy0, ix1]
        c01 = grid[iy0 + 1, ix0]
        c11 = grid[iy0 + 1, ix1]
        v = (c00 * (1.0 - ux) + c10 * ux) * (1.0 - uy) + (c01 * (1.0 - ux) + c11 * ux) * uy
        out += v * wt
    # normalize to roughly 0..1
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
            # Gentle gamma-like shift so binary alpha-test coverage stays consistent across mips
            ratio = np.clip(tgt / mean_r, 0.35, 2.2)
            out[y] = np.clip(row * ratio, 0.0, 1.0)
    return out


def main():
    rng = np.random.default_rng(SEED)
    out_dir = Path(__file__).resolve().parent / "textures"
    out_dir.mkdir(parents=True, exist_ok=True)

    # In OBJ8/OpenGL UV, V=0 maps to the bottom row (y = H - 1) of the PNG.
    t = np.linspace(1.0, 0.0, H, dtype=np.float32)[:, None]  # top=1.0 (30 cm), bottom=0.0 (0 cm crest)
    t_1d = t[:, 0]

    # Periodic noises: isotropic bumps + elongated airflow streaks along t
    bumps_coarse = periodic_fbm_x(W, H, [12, 24, 48], [12, 24, 48], [0.55, 0.30, 0.15], rng)
    bumps_fine = periodic_fbm_x(W, H, [32, 64, 128], [32, 64, 128], [0.50, 0.32, 0.18], rng)
    streaks = periodic_fbm_x(W, H, [20, 40, 80, 160], [3, 5, 8, 12], [0.35, 0.30, 0.22, 0.13], rng)
    streak_break = periodic_fbm_x(W, H, [16, 32], [8, 16], [0.6, 0.4], rng)

    # Zone weights along t:
    # Clear center: 0..0.10 (0-3 cm)
    w_clear = 1.0 - smoothstep(0.06, 0.14, t)
    # Dense matte rime band: 0.10..0.30 (3-9 cm)
    w_rime = smoothstep(0.06, 0.14, t) * (1.0 - smoothstep(0.24, 0.36, t))
    # Fading aft streaks: 0.30..1.00 (9-30 cm)
    w_tail = smoothstep(0.22, 0.34, t)

    # Height field for normal map
    h_clear = 0.25 + 0.18 * bumps_coarse + 0.06 * bumps_fine
    h_rime = 0.55 + 0.30 * bumps_coarse + 0.25 * bumps_fine
    h_tail = 0.20 + 0.35 * streaks + 0.15 * bumps_fine
    height = w_clear * h_clear + w_rime * h_rime + w_tail * h_tail

    # Albedo RGB:
    # Clear center: cooler darker blue-gray glaze
    col_clear_r = 0.50 + 0.10 * bumps_coarse
    col_clear_g = 0.57 + 0.10 * bumps_coarse
    col_clear_b = 0.66 + 0.09 * bumps_coarse
    # Rime band: bright milky matte white with subtle cool shadow crevices
    col_rime_r = 0.87 + 0.11 * bumps_fine
    col_rime_g = 0.90 + 0.09 * bumps_fine
    col_rime_b = 0.94 + 0.06 * bumps_fine
    # Streaks: pale frost white
    col_tail_r = 0.84 + 0.12 * streaks
    col_tail_g = 0.88 + 0.10 * streaks
    col_tail_b = 0.92 + 0.07 * streaks

    r = np.clip(w_clear * col_clear_r + w_rime * col_rime_r + w_tail * col_tail_r, 0.0, 1.0)
    g = np.clip(w_clear * col_clear_g + w_rime * col_rime_g + w_tail * col_tail_g, 0.0, 1.0)
    b = np.clip(w_clear * col_clear_b + w_rime * col_rime_b + w_tail * col_tail_b, 0.0, 1.0)

    # Alpha profile:
    # Clear center (0..0.10): nearly solid (~0.92)
    # Rime band (0.10..0.30): dense (~0.95)
    # Tail (0.30..1.00): smooth fade driven by streaks
    a_clear = 0.86 + 0.14 * bumps_coarse
    a_rime = 0.84 + 0.16 * bumps_fine
    tail_fade = np.clip((1.0 - t) / 0.72, 0.0, 1.0) ** 1.15
    a_tail = np.clip((streaks * 0.75 + streak_break * 0.25) * (0.45 + 0.95 * tail_fade), 0.0, 1.0)
    alpha = np.clip(w_clear * a_clear + w_rime * a_rime + w_tail * a_tail, 0.0, 1.0)

    # Mip-equalized coverage curve along t_1d (monotonic fade past rime band)
    w_c1 = 1.0 - smoothstep(0.06, 0.14, t_1d)
    w_r1 = smoothstep(0.06, 0.14, t_1d) * (1.0 - smoothstep(0.24, 0.36, t_1d))
    w_t1 = smoothstep(0.22, 0.34, t_1d)
    target_cov = (
        w_c1 * 0.92
        + w_r1 * 0.94
        + w_t1 * (0.68 * np.clip((1.0 - t_1d) / 0.72, 0.0, 1.0) ** 1.25)
    )
    alpha = equalize_mip_rows(alpha, target_cov)

    rgba = np.stack([
        np.round(r * 255.0),
        np.round(g * 255.0),
        np.round(b * 255.0),
        np.round(alpha * 255.0),
    ], axis=-1).astype(np.uint8)
    Image.fromarray(rgba, mode="RGBA").save(out_dir / "rime_le.png", optimize=True)

    # Normal map (periodic in X, clamped in Y) + XP11 NORMAL_METALNESS encoding:
    # R = Nx, G = Ny, B = metalness (0.04 -> ~10), A = glossiness (high on clear center, low on matte rime)
    dx = (np.roll(height, -1, axis=1) - np.roll(height, 1, axis=1)) * 0.5
    dy = np.zeros_like(height)
    dy[1:-1] = (height[2:] - height[:-2]) * 0.5
    bump_strength = w_clear * 1.4 + w_rime * 5.2 + w_tail * 2.8
    nx = -dx * bump_strength
    ny = dy * bump_strength
    nz = np.ones_like(height)
    inv_len = 1.0 / np.sqrt(nx * nx + ny * ny + nz * nz)
    nx *= inv_len
    ny *= inv_len

    # Glossiness: smooth glossy clear center (~200-235), matte rime (~28-72), fading streaks (~40-90)
    gloss = (
        w_clear * (0.76 + 0.16 * bumps_coarse)
        + w_rime * (0.11 + 0.14 * bumps_fine)
        + w_tail * (0.18 + 0.15 * streaks)
    )
    nml = np.stack([
        np.round(np.clip(nx * 0.5 + 0.5, 0.0, 1.0) * 255.0),
        np.round(np.clip(ny * 0.5 + 0.5, 0.0, 1.0) * 255.0),
        np.full((H, W), 10, dtype=np.float32),
        np.round(np.clip(gloss, 0.0, 1.0) * 255.0),
    ], axis=-1).astype(np.uint8)
    Image.fromarray(nml, mode="RGBA").save(out_dir / "rime_le_NML.png", optimize=True)

    print(
        f"Generated rime_le.png ({W}x{H}): "
        f"crest_alpha={alpha[-20:].mean():.3f}, "
        f"rime_alpha={alpha[int(H*0.72):int(H*0.88)].mean():.3f}, "
        f"tail_alpha={alpha[:int(H*0.15)].mean():.3f}, "
        f"clear_gloss={nml[-20:, :, 3].mean():.1f}, "
        f"rime_gloss={nml[int(H*0.72):int(H*0.88), :, 3].mean():.1f}"
    )


if __name__ == "__main__":
    main()
