#!/usr/bin/env python3
"""
IceOverlay v2.0 texture generator.

The plugin draws every zone with ONE texture and 16 OBJ files that differ only in the alpha-test
cutoff (ATTR_no_blend <cutoff>). So the alpha channel is a smooth "growth order" field:
a pixel appears once the cutoff drops below its alpha. Nothing is semi-transparent (no blue ghost).

  rime.png        leading edges.  V axis (t) = how close to the stagnation line, U = along the edge
  frost.png       parked frost, tileable in both directions
  frost_edge.png  the same frost fading out along V (border of the frosted area)
  glass.png       window rim.     V axis (t) = how close to the frame,  U = along the frame
  *_NML.png       normal map (RG), base reflectance (B), gloss (A)

Keep the cutoff ranges in sync with ice::stage_cutoff():
  rime 0.90..0.25   frost 0.90..0.52   glass 0.90..0.28
"""
import os
import numpy as np
from PIL import Image

OUT_DIR = "textures"
SIZE = 1024
T0, T1 = 0.03, 0.97          # growth axis used by the builder (kBandT0 / kBandT1)


# ---------------------------------------------------------------------------- periodic noise
def spectral(seed, wl_x, wl_y, angle_deg=0.0):
    """Tileable band-limited noise, zero mean / unit std. wl_x / wl_y = feature size in pixels."""
    rng = np.random.default_rng(seed)
    white = rng.standard_normal((SIZE, SIZE))
    fy = np.fft.fftfreq(SIZE)[:, None] * np.ones((1, SIZE))
    fx = np.ones((SIZE, 1)) * np.fft.fftfreq(SIZE)[None, :]
    a = np.deg2rad(angle_deg)
    u = fx * np.cos(a) + fy * np.sin(a)
    v = -fx * np.sin(a) + fy * np.cos(a)
    env = np.exp(-((u * wl_x) ** 2 + (v * wl_y) ** 2))      # low-pass
    env *= 1.0 - np.exp(-((u * wl_x * 4) ** 2 + (v * wl_y * 4) ** 2))  # remove very low frequencies
    out = np.real(np.fft.ifft2(np.fft.fft2(white) * env))
    return (out - out.mean()) / (out.std() + 1e-9)


def worley(seed, cell):
    """Tileable cellular noise: (distance to nearest, distance to 2nd nearest), in cell units."""
    n = SIZE // cell
    rng = np.random.default_rng(seed)
    pts = (rng.random((n, n, 2)) + np.stack(np.mgrid[0:n, 0:n], axis=-1)) * cell
    yy, xx = np.mgrid[0:SIZE, 0:SIZE].astype(np.float32)
    cy, cx = (yy // cell).astype(int), (xx // cell).astype(int)
    f1 = np.full((SIZE, SIZE), 1e9, np.float32)
    f2 = f1.copy()
    for dy in (-1, 0, 1):
        for dx in (-1, 0, 1):
            iy, ix = (cy + dy) % n, (cx + dx) % n
            p = pts[iy, ix]
            py = p[..., 0] + np.where(cy + dy < 0, -SIZE, 0) + np.where(cy + dy >= n, SIZE, 0)
            px = p[..., 1] + np.where(cx + dx < 0, -SIZE, 0) + np.where(cx + dx >= n, SIZE, 0)
            d = np.hypot(yy - py, xx - px).astype(np.float32)
            nearer = d < f1
            f2 = np.where(nearer, f1, np.minimum(f2, d))
            f1 = np.where(nearer, d, f1)
    return f1 / cell, f2 / cell


def equalize(x):
    """Monotonic remap to a uniform 0..1 distribution (coverage then equals 1 - cutoff)."""
    flat = x.ravel()
    ranks = np.empty(flat.size, np.float32)
    ranks[np.argsort(flat, kind="stable")] = np.linspace(0.0, 1.0, flat.size, dtype=np.float32)
    return ranks.reshape(x.shape)


def unit(x):
    x = x - x.min()
    return x / (x.max() + 1e-9)


# ---------------------------------------------------------------------------- writers
def ramp_colour(thickness, facet):
    """Thin ice is darker grey-blue, thick rime is cool light grey. Never paper white."""
    thin = np.array([168.0, 178.0, 190.0])
    thick = np.array([212.0, 218.0, 224.0])
    rgb = thin + (thick - thin) * np.clip(thickness, 0, 1)[..., None]
    rgb += (facet * 13.0)[..., None]
    return np.clip(rgb, 0, 232)


def save_rgba(name, rgb, alpha):
    """Arrays are indexed [t, s] with t = 0 first; OBJ8 V = 0 is the bottom image row."""
    rgba = np.dstack([rgb, np.clip(alpha, 0, 1) * 255.0])
    Image.fromarray(np.flipud(rgba).round().astype(np.uint8), "RGBA").save(
        os.path.join(OUT_DIR, name), optimize=True)


def save_nml(name, height, gloss_lo, gloss_hi, strength):
    gx = (np.roll(height, -1, 1) - np.roll(height, 1, 1)) * 0.5 * strength
    gy = (np.roll(height, -1, 0) - np.roll(height, 1, 0)) * 0.5 * strength
    nz = 1.0 / np.sqrt(gx * gx + gy * gy + 1.0)
    nx, ny = -gx * nz, -gy * nz
    refl = np.full_like(height, 10.0 / 255.0)                 # ice: ~2-4 % base reflectance
    gloss = gloss_lo + (gloss_hi - gloss_lo) * unit(height) ** 2
    rgba = np.dstack([nx * 0.5 + 0.5, ny * 0.5 + 0.5, refl, gloss]) * 255.0
    Image.fromarray(np.flipud(rgba).round().astype(np.uint8), "RGBA").save(
        os.path.join(OUT_DIR, name), optimize=True)


def growth_axis():
    t = np.linspace(0.0, 1.0, SIZE, dtype=np.float32)[:, None] * np.ones((1, SIZE), np.float32)
    return np.clip((t - T0) / (T1 - T0), 0.0, 1.0)


# ---------------------------------------------------------------------------- zones
def make_rime():
    # Tileable in BOTH U and V (isotropic rime clusters) for triplanar world-space UV.
    # Zero directional stretching, smooth 16-stage growth via equalized alpha.
    c1, c2 = worley(11, 10)
    s1, s2 = worley(12, 5)
    clusters = (1.0 - np.clip(c1, 0, 1)) * 0.55 + (1.0 - np.clip(s1, 0, 1)) * 0.45
    ridge = np.clip(c2 - c1, 0, 1) * 0.35 + np.clip(s2 - s1, 0, 1) * 0.25
    lumps = spectral(14, 28.0, 28.0)
    broad = spectral(15, 96.0, 96.0)
    grain = spectral(13, 2.2, 2.2)
    field = 1.15 * unit(clusters) + 0.40 * ridge + 0.38 * lumps + 0.20 * broad + 0.35 * grain
    alpha = equalize(field)
    height = unit(0.55 * clusters + 0.30 * lumps + 0.25 * grain)
    facet = np.clip(0.45 * grain + 0.45 * lumps + 0.35 * ridge, -2.0, 2.0) / 2.0 * 1.25
    save_rgba("rime.png", ramp_colour(0.22 + 0.72 * unit(clusters + 0.25 * lumps), facet), alpha)
    save_nml("rime_NML.png", height, 0.10, 0.34, 5.0)


def make_frost():
    f1, f2 = worley(21, 8)                      # ~25 mm clusters at 3.1 mm / px
    s1, s2 = worley(22, 4)                      # ~12 mm crystals
    seeds = (1.0 - np.clip(s1, 0, 1)) * 0.6 + np.clip(s2 - s1, 0, 1) * 0.4
    patch = spectral(23, 34.0, 34.0)            # ~10 cm density variation
    broad = spectral(24, 120.0, 120.0)          # weak large-scale variation
    grain = spectral(25, 1.4, 1.4)
    field = 1.1 * unit(seeds) * 2.2 + 0.30 * patch + 0.14 * broad + 0.55 * grain - 0.5 * f1
    a = equalize(field)
    height = unit(seeds + 0.12 * grain)
    facet = np.clip(0.7 * grain, -1.5, 1.5) / 1.5
    colour = ramp_colour(0.25 + 0.75 * unit(seeds), facet)
    save_rgba("frost.png", colour, a)
    # Isotropic tileable edge texture (triplanar UV; spatial edge comes from 3D fBm field)
    edge_field = equalize(0.85 * unit(seeds) * 2.0 + 0.40 * patch + 0.25 * broad + 0.45 * grain - 0.55 * f1)
    save_rgba("frost_edge.png", colour, edge_field * 0.88)
    save_nml("frost_NML.png", height, 0.08, 0.30, 3.5)


def make_glass():
    g = growth_axis()
    stems = spectral(31, 16.0, 120.0)           # fern stems pointing away from the frame
    left = spectral(32, 10.0, 70.0, 32.0)       # side branches
    right = spectral(33, 10.0, 70.0, -32.0)
    grain = spectral(34, 3.0, 12.0)
    fern = equalize(0.80 * stems + 0.55 * np.maximum(left, right) + 0.25 * grain)
    alpha = 0.68 * g + 0.27 * fern              # centre of a pane stays clear
    height = unit(0.6 * stems + 0.3 * (left + right) + 0.3 * grain)
    facet = np.clip(0.5 * grain + 0.6 * stems, -1.5, 1.5) / 1.5
    save_rgba("glass.png", ramp_colour(0.1 + 0.8 * g, facet), alpha)
    save_nml("glass_NML.png", height, 0.16, 0.38, 3.0)


if __name__ == "__main__":
    os.makedirs(OUT_DIR, exist_ok=True)
    make_rime()
    make_frost()
    make_glass()
    print("textures written to", OUT_DIR)
