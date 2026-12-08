// Artwork of the water drops in Windscreen, without Windows or Direct3D so it can be rendered and looked at offline (tests/ws_art_test.cpp).
//
// What a real drop on a car windscreen looks like (from video of light rain on a moving car; the first two versions looked like soap bubbles):
//  * A standing bead is a small dome, wider than tall, with a flat bottom. Not a round ball.
//  * The one hard feature is a thin dark crescent along its UPPER edge. The lower edge is only faintly lighter. There is no bright ring and no
//    big highlight dot: against the bright sky a bead is almost invisible apart from the crescent.
//  * The inside is the world seen upside down, and a drop looks UP into the sky: over the dark road it is a soft pale disc, over the sky it is
//    barely there. That comes from the refraction (see the draw code); the art only adds the edge.
//  * Tiny droplets are faint grey specks with a lighter centre, not sparkles.
//  * A drop that runs is a little longer than wide and rounded at both ends. It leaves a thin clear track; it does not carry a tail with it.
#pragma once
#include <algorithm>
#include <cmath>
#include <cstdint>

namespace ffx {
namespace cam {
namespace wsl {
namespace art {

struct Px { float c[3] = {0, 0, 0}; float a = 0; };                    // premultiplied accumulation, same as the plugin's WsPx
inline float cl01(float v) { return std::max(0.f, std::min(1.f, v)); }
inline float smooth(float a, float b, float x) { const float t = cl01((x - a) / (b - a)); return t * t * (3.f - 2.f * t); }
inline void over(Px& p, float r, float g, float b, float a) {
    a = cl01(a); const float col[3] = {r, g, b};
    for (int i = 0; i < 3; ++i) p.c[i] = col[i] * a + p.c[i] * (1.f - a);
    p.a = a + p.a * (1.f - a);
}
inline void scale(Px& p, float s) { p.a *= s; for (int i = 0; i < 3; ++i) p.c[i] *= s; }

// ---- height fields on a unit cell (u right, v down). Cell 0: a standing drop, cell 1: a drop that is running (head at the bottom).
inline float heightStanding(float u, float v) {                         // a dome: wide, tall above its middle, flat below
    const float dx = (u - 0.5f) / 0.47f, dy = v - 0.57f, ry = dy > 0.f ? 0.27f : 0.40f;
    const float d = std::sqrt(dx * dx + (dy / ry) * (dy / ry));
    return d < 1.f ? std::sqrt(1.f - d * d) : 0.f;
}
inline float heightRunning(float u, float v) {                          // egg: round at both ends, fuller at the bottom, about 1.5 times as long as wide
    const float dx = u - 0.5f, dy = (v - 0.5f) / 0.46f;                 // dy in -1 .. 1 along the drop
    if (std::fabs(dy) >= 1.f) return 0.f;
    const float full = 0.30f + 0.12f * smooth(-1.f, 1.f, dy);           // half width: narrower at the top, fuller at the bottom
    const float w = full * std::sqrt(1.f - dy * dy) * 1.0f + 0.0f;       // elliptical envelope
    const float s = std::fabs(dx) / std::max(w, 1e-4f);
    if (s >= 1.f) return 0.f;
    return std::sqrt(1.f - s * s) * std::sqrt(1.f - dy * dy * 0.8f);
}
inline float height(int cell, float u, float v) { return cell == 0 ? heightStanding(u, v) : heightRunning(u, v); }

// ---- refraction mask (alpha of the lens)
inline float mask(int cell, float u, float v) { return smooth(0.f, 0.20f, height(cell, u, v)) * 0.96f; }

// ---- shading laid over the refracted view: the dark crescent on top, a faint light lower edge, nothing else
inline void shade(int cell, float u, float v, Px& p) {
    const float h = height(cell, u, v); if (h <= 0.f) return;
    const float e = 1.f / 64.f, S = 0.30f / (2.f * e);
    const float hx = height(cell, u + e, v) - height(cell, u - e, v), hy = height(cell, u, v + e) - height(cell, u, v - e);
    float nx = -hx * S, ny = -hy * S, nz = 1.f; const float nl = std::sqrt(nx * nx + ny * ny + nz * nz); nx /= nl; ny /= nl; nz /= nl;
    const float rim = 1.f - nz;                                          // 0 in the middle, towards 1 at the edge
    const float up = std::max(0.f, -ny), down = std::max(0.f, ny);        // which side of the drop this part of the edge faces (v grows downwards)
    const float band = smooth(0.f, 0.05f, h) * (1.f - smooth(0.06f, 0.42f, h));                // a thin band right at the edge
    over(p, 0.05f, 0.06f, 0.07f, band * smooth(0.10f, 0.75f, up) * 0.85f);                      // the dark crescent, on the upper edge only
    over(p, 0.94f, 0.96f, 1.00f, std::pow(rim, 2.0f) * down * 0.14f);                          // the lower edge, only a little lighter
    over(p, 0.93f, 0.96f, 1.00f, (1.f - rim) * 0.04f);                                         // clear water, not a hole
    over(p, 0.97f, 0.98f, 1.00f, smooth(0.35f, 0.85f, v) * (1.f - rim) * 0.06f * smooth(0.f, 0.3f, h));   // the belly catches a little more sky
    scale(p, smooth(0.f, 0.07f, h));
}

// ---- small drops that are drawn as plain sprites (too small to refract)
inline void sprite(float u, float v, Px& p) {                           // u, v in -1 .. 1: the same dome as a plain sprite
    const float uu = u * 0.5f + 0.5f, vv = v * 0.5f + 0.5f;                // to the unit cell of the lens art
    const float h = heightStanding(uu, vv); if (h <= 0.f) return;
    const float dx = (uu - 0.5f) / 0.47f, dy = vv - 0.57f, ry = dy > 0.f ? 0.27f : 0.40f, d = std::sqrt(dx * dx + (dy / ry) * (dy / ry));
    over(p, 0.88f, 0.92f, 0.97f, 0.09f);                                  // faint body
    over(p, 0.95f, 0.97f, 1.00f, smooth(0.55f, 0.95f, d) * std::max(0.f, dy) * 0.5f * 0.20f);   // a little light along the lower edge
    over(p, 0.05f, 0.06f, 0.07f, smooth(0.60f, 0.90f, d) * smooth(0.10f, 0.75f, std::max(0.f, -dy / 0.40f)) * 0.70f);   // the dark crescent on top
    scale(p, smooth(1.0f, 0.90f, d));
}
inline void micro(float u, float v, Px& p) {                            // tiny droplet: a faint grey speck with a lighter centre
    const float d = std::sqrt(u * u + v * v); if (d >= 1.f) return;
    over(p, 0.28f, 0.31f, 0.35f, smooth(1.0f, 0.30f, d) * 0.38f * (0.50f + 0.50f * std::max(0.f, -v)));
    const float sx = u - 0.05f, sy = v - 0.20f;
    over(p, 0.97f, 0.98f, 1.f, std::exp(-(sx * sx + sy * sy) / 0.10f) * 0.30f);
}

}  // namespace art
}  // namespace wsl
}  // namespace cam
}  // namespace ffx
