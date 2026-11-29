// How a wiper moves dirt, mud and debris, without Windows or Direct3D so it can be unit-tested anywhere (tests/ws_debris_test.cpp).
//
// The rule: a wiper never deletes anything. It pushes it. What is on the glass exists in two forms and both are carried along:
//
//  * Lumps     clods, splats, clumps of spray and streaks, each with a position and a size. The size stands for an amount (its area), so two lumps that
//              are pushed together become one bigger lump with the same total area. A lump that is pushed gives up a little of its area to the glass
//              behind it as a thin smear, the rest rides ahead of the blade until the blade stops or turns. The glass edge stops it: it piles up there.
//  * Film      the dirty haze (dust, spray, fine mud), a grid of amounts. The blade lifts part of what it passes over and puts it down again a step
//              ahead of itself, so the film is dragged along, thins out behind the blade and gathers where the blade ends its stroke and at the edges.
//
// Amounts only change hands (lump <-> film <-> lump). The only thing that takes dirt off the glass is weathering: thin film and tiny lumps dry and
// flake off in the airflow (a thick pile does not).
#pragma once
#include <algorithm>
#include <cmath>
#include <vector>
#include "ws_logic.hpp"

namespace ffx {
namespace cam {
namespace wsl {

constexpr float kPi = 3.14159265f;

inline float clampF(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }

// ================================================================================================ where debris can lie
// The part of the viewport (fractions of its width and height) that debris can reach. Whatever is pushed against it stops there and piles up.
struct Glass { float x0 = 0.02f, x1 = 0.98f, y0 = 0.05f, y1 = 0.90f; };

// ================================================================================================ lumps
// A lump of radius r (a fraction of the viewport height) holds the amount pi * r^2, in units of viewport height squared.
inline float lumpArea(float r) { return kPi * r * r; }
inline float lumpRadius(float area) { return std::sqrt(std::max(0.f, area) / kPi); }

// Where a lump ends up when the blade moves it by (tx, ty) pixels. 'gain' a little above 1 keeps it just ahead of the rubber. It cannot leave the glass:
// each direction stops at the edge on its own, so a lump pushed into a corner slides along the edge it is pressed against.
inline void pushLump(float& x, float& y, float tx, float ty, float W, float H, float gain, const Glass& g) {
    x = clampF(x + tx * gain / std::max(1.f, W), g.x0, g.x1);
    y = clampF(y + ty * gain / std::max(1.f, H), g.y0, g.y1);
}

// The share of a lump's area that the rubber leaves behind after pushing it 'travelPx' pixels. 'leave' is that share for a push of 0.6 viewport
// heights (about once across the glass). It is spread over the distance, so it does not depend on the frame rate.
inline float leftBehind(float travelPx, float leave, float H) {
    leave = clampF(leave, 0.f, 0.95f);
    if (leave <= 0.f || travelPx <= 0.f || H <= 0.f) return 0.f;
    const float k = -std::log(1.f - leave) / (0.6f * H);
    return 1.f - std::exp(-k * travelPx);
}

// A lump that has been pushed 'travelPx' pixels: shrinks r by what it leaves behind and returns that area (it goes to the glass behind it, never away).
inline float shedFromLump(float& r, float travelPx, float leave, float H) {
    const float area = lumpArea(r), shed = area * leftBehind(travelPx, leave, H);
    r = lumpRadius(area - shed);
    return shed;
}

// Pushed lumps that touch run together. L needs x, y, r, fade, shade, tint, variant. A lump that is absorbed gets fade = 0 and is dropped by the
// caller; its area is now part of the other one. Lumps of a different tint (mud against dust) stay apart, and nothing grows past maxR (the rest
// stays as a second lump, so a big pile is lumpy, not one disc). aspect = viewport height / width. Returns how many were absorbed.
template <class L>
inline int mergeTouching(std::vector<L>& v, const std::vector<size_t>& idx, float aspect, float maxR) {
    int absorbed = 0;
    for (size_t a = 0; a < idx.size(); ++a) {
        L& pa = v[idx[a]];
        if (pa.fade <= 0.f) continue;
        for (size_t b = a + 1; b < idx.size(); ++b) {
            L& pb = v[idx[b]];
            if (pb.fade <= 0.f || pb.tint != pa.tint) continue;
            const float ex = (pb.x - pa.x) / std::max(1e-4f, aspect), ey = pb.y - pa.y;
            if (std::sqrt(ex * ex + ey * ey) >= (pa.r + pb.r) * 0.9f) continue;
            const float ma = lumpArea(pa.r), mb = lumpArea(pb.r), rn = lumpRadius(ma + mb);
            if (rn > maxR) continue;
            const float wa = ma / (ma + mb), wb = 1.f - wa;
            const bool aBigger = ma >= mb;
            pa.x = pa.x * wa + pb.x * wb; pa.y = pa.y * wa + pb.y * wb;
            pa.shade = pa.shade * wa + pb.shade * wb;
            if (!aBigger) pa.variant = pb.variant;
            pa.r = rn; pb.fade = 0.f; ++absorbed;
        }
    }
    return absorbed;
}

// Thin film and small lumps dry and flake off in the airflow, a thick lump does not: the factor on the weathering rate for a lump of radius r.
inline float weatherResist(float r) { const float k = r / 0.012f; return 1.f / (1.f + k * k); }

// ================================================================================================ film
// A grid of amounts over the viewport (GX x GY cells, row by row). A value of 1 is a cell that is fully dirty; piles are higher.
inline float fieldTotal(const float* g, int GX, int GY) { double s = 0.0; for (int i = 0; i < GX * GY; ++i) s += g[i]; return (float)s; }

// The cells whose centres lie on the glass (inclusive). Film is never moved outside them.
struct CellWin { int i0, i1, j0, j1; };
inline CellWin cellWindow(const Glass& gl, int GX, int GY) {
    CellWin w;
    w.i0 = std::max(0, (int)std::ceil(gl.x0 * (float)GX - 0.5f)); w.i1 = std::min(GX - 1, (int)std::floor(gl.x1 * (float)GX - 0.5f));
    w.j0 = std::max(0, (int)std::ceil(gl.y0 * (float)GY - 0.5f)); w.j1 = std::min(GY - 1, (int)std::floor(gl.y1 * (float)GY - 0.5f));
    if (w.i1 < w.i0) w.i1 = w.i0;
    if (w.j1 < w.j0) w.j1 = w.j0;
    return w;
}

// Dirt arriving (a splat landing, spray): a soft round patch around (x, y) in viewport fractions, rc cells wide, 'peak' high in the middle. Arrivals fill a cell
// only up to 'cap' (a glass that is already fully dirty does not get any dirtier), but never take away what a wiper piled up above it.
inline void fieldAddPeak(float* g, int GX, int GY, float x, float y, float rc, float peak, float cap) {
    const float cx = x * (float)GX - 0.5f, cy = y * (float)GY - 0.5f;
    const int x0 = std::max(0, (int)std::floor(cx - rc)), x1 = std::min(GX - 1, (int)std::ceil(cx + rc)), y0 = std::max(0, (int)std::floor(cy - rc)), y1 = std::min(GY - 1, (int)std::ceil(cy + rc));
    for (int j = y0; j <= y1; ++j) for (int i = x0; i <= x1; ++i) {
        const float dx = (float)i - cx, dy = (float)j - cy, dd = std::sqrt(dx * dx + dy * dy);
        if (dd >= rc) continue;
        const float w = 1.f - dd / rc; float& c = g[j * GX + i];
        if (c < cap) c = std::min(cap, c + peak * w * w * (3.f - 2.f * w));
    }
}

// Dirt that already exists being put on the glass (a lump giving up area, a lump dissolving): exactly 'amount' is added, spread softly over about rc cells
// around (x, y), with no cap, so nothing is lost. A position off the grid is put on the nearest cell.
inline void fieldAddTotal(float* g, int GX, int GY, float x, float y, float rc, float amount) {
    if (amount <= 0.f) return;
    const float cx = x * (float)GX - 0.5f, cy = y * (float)GY - 0.5f;
    rc = std::max(rc, 0.6f);
    const int x0 = std::max(0, (int)std::floor(cx - rc)), x1 = std::min(GX - 1, (int)std::ceil(cx + rc)), y0 = std::max(0, (int)std::floor(cy - rc)), y1 = std::min(GY - 1, (int)std::ceil(cy + rc));
    double wsum = 0.0;
    for (int j = y0; j <= y1; ++j) for (int i = x0; i <= x1; ++i) {
        const float dx = (float)i - cx, dy = (float)j - cy, dd = std::sqrt(dx * dx + dy * dy);
        if (dd < rc) { const float w = 1.f - dd / rc; wsum += (double)(w * w * (3.f - 2.f * w)); }
    }
    if (wsum <= 1e-9) {                                                // off the grid, or in a gap between cell centres: the nearest cell takes it all
        const int i = std::max(0, std::min(GX - 1, (int)std::lround(cx))), j = std::max(0, std::min(GY - 1, (int)std::lround(cy)));
        g[j * GX + i] += amount; return;
    }
    for (int j = y0; j <= y1; ++j) for (int i = x0; i <= x1; ++i) {
        const float dx = (float)i - cx, dy = (float)j - cy, dd = std::sqrt(dx * dx + dy * dy);
        if (dd < rc) { const float w = 1.f - dd / rc; g[j * GX + i] += (float)((double)amount * (double)(w * w * (3.f - 2.f * w)) / wsum); }
    }
}

// Puts 'amount' at the point (u, v) in cell coordinates (a cell centre is at i + 0.5), shared between the four cells around it. The point is held inside the
// window, so what is pushed against the edge of the glass lands on its last cells.
inline void fieldSplat(float* g, int GX, const CellWin& win, float u, float v, float amount) {
    u = clampF(u - 0.5f, (float)win.i0, (float)win.i1); v = clampF(v - 0.5f, (float)win.j0, (float)win.j1);
    int i = (int)std::floor(u), j = (int)std::floor(v);
    const float fx = u - (float)i, fy = v - (float)j;
    const int i1 = std::min(i + 1, win.i1), j1 = std::min(j + 1, win.j1);
    g[j * GX + i] += amount * (1.f - fx) * (1.f - fy); g[j * GX + i1] += amount * fx * (1.f - fy);
    g[j1 * GX + i] += amount * (1.f - fx) * fy;        g[j1 * GX + i1] += amount * fx * fy;
}

// The blade moved from 'prev' to 'cur' (two end points each, in pixels of a W x H viewport). Every cell under it gives part of its dirt to the cell about
// one step further along the blade's motion: the film is carried ahead of the rubber, not removed. 'leave' is the share of a cell that stays behind
// after the whole blade has gone over it (as a smear); the rest is carried, and the carried part leaves some more in every cell it passes, so a long
// stroke thins the film out and piles what is left where the stroke ends. 'scratch' is working space of GX*GY floats. Returns the amount moved.
inline float fieldPlow(float* g, float* scratch, int GX, int GY, const CellWin& win, const Seg& prev, const Seg& cur, float W, float H, float half, float leave) {
    const float cw = W / (float)GX, ch = H / (float)GY, cmax = std::max(cw, ch), cr = 0.75f * cmax;
    leave = clampF(leave, 0.02f, 0.98f);
    const float zone = 2.f * (cr + half) + cmax;                       // how far the blade travels while a cell is under it
    std::fill(scratch, scratch + (size_t)GX * (size_t)GY, 0.f);
    float moved = 0.f;
    for (int j = win.j0; j <= win.j1; ++j) for (int i = win.i0; i <= win.i1; ++i) {
        float& c = g[j * GX + i];
        if (c <= 1e-4f) continue;
        const float px = ((float)i + 0.5f) * cw, py = ((float)j + 0.5f) * ch;
        float tx, ty; if (!sweptBy(prev, cur, px, py, cr, half, tx, ty)) continue;
        const float len = std::sqrt(tx * tx + ty * ty);
        if (len < 0.01f) continue;
        const float q = clampF(1.f - std::pow(leave, len / zone), 0.f, 0.95f), take = c * q;
        const float hop = 0.9f * cmax / len;                           // one step ahead, along the way the blade moves there
        c -= take; moved += take;
        const float u = (px + tx * hop) / cw, v = (py + ty * hop) / ch;
        fieldSplat(scratch, GX, win, u, v, take);
    }
    for (int k = 0; k < GX * GY; ++k) g[k] += scratch[k];
    return moved;
}

// Weathering of the film: only the thin part (up to 1 per cell) dries and flakes off, 'keep' (0..1) is the share of it that stays this step.
inline void fieldWeather(float* g, int n, float keep) {
    keep = clampF(keep, 0.f, 1.f);
    for (int i = 0; i < n; ++i) { float& c = g[i]; if (c <= 0.f) continue; const float thin = std::min(c, 1.f); c -= thin * (1.f - keep); }
}

// ================================================================================================ between lumps and film
// What an amount of lump area is worth in film units: a cell of film at 1 is one cell's area of dirt.
inline float cellAreaH(float W, float H, int GX, int GY) { return (W / (float)GX) * (H / (float)GY) / std::max(1.f, H * H); }
inline float areaToFilm(float area, float W, float H, int GX, int GY) { return area / cellAreaH(W, H, GX, GY); }
inline float filmToArea(float film, float W, float H, int GX, int GY) { return film * cellAreaH(W, H, GX, GY); }


// ================================================================================================ one wiper step over the lumps
struct WipeParams {
    float half = 7.f;                  // half thickness of the rubber (px)
    float leave = 0.30f;               // share of a lump left behind as smear over a push of 0.6 viewport heights
    float slip = 0.06f;                // chance per frame that a lump slips under the rubber and stays where it is
    float push = 1.15f;                // how far a lump moves compared with the blade (a little over 1: it rides just ahead of the rubber)
    float maxR = 0.075f;               // the biggest a merged lump gets (viewport heights)
    float smearArea = 3.1e-4f;         // area of one smear streak (about a 0.010 radius)
    float smearStretch = 2.6f;         // how much longer than wide a smear streak is drawn
    int   smearVariant = 4;            // L::variant of a streak
    int   sprayFrom = 5;               // variants from here on are spray clumps and specks: they leave their share as film only
    bool  smear = true;                // draw what is left behind as streaks (otherwise it only goes into the film)
};

// The rubber went from 'prev' to 'cur' this frame. Every lump it touched is pushed along the way the blade moved, stopped by the glass edge. A lump gives up
// a little of itself behind the blade: as film (the haze) and, now and then, as a smear streak (appended to 'smearsOut', the caller adds them to the
// glass after its own loop). The pushed ones that touch run together. Nothing is deleted: the area that leaves a lump is the area that lands in the film
// or the smear, and a merge keeps the total. L needs x, y, r, fade, age, dur, stretch, shade, rot, tint, variant. rnd() gives 0..1.
// Returns how many lumps the blade touched.
template <class L, class Rnd>
inline int wipeLumps(std::vector<L>& v, const Seg& prev, const Seg& cur, float W, float H, const WipeParams& p, const Glass& gl,
                     float* film, int GX, int GY, Rnd&& rnd, std::vector<L>& smearsOut) {
    std::vector<size_t> pushed; int touched = 0;
    const float asp = H / std::max(1.f, W);
    for (size_t mi = 0; mi < v.size(); ++mi) {
        L& m = v[mi];
        if (m.age < 0.f || m.fade <= 0.f || (m.dur > 0.f && m.age < m.dur)) continue;            // not on the glass yet, gone, or still flying outwards from an impact
        float tx, ty; if (!sweptBy(prev, cur, m.x * W, m.y * H, m.r * H * m.stretch, p.half, tx, ty)) continue;
        ++touched;
        const float len = std::sqrt(tx * tx + ty * ty);
        if (len < 0.01f || rnd() < p.slip) continue;                                              // slipped under the rubber: it stays
        const float ox = m.x, oy = m.y;
        pushLump(m.x, m.y, tx, ty, W, H, p.push, gl);
        if (m.variant == p.smearVariant) m.rot = std::atan2(-tx, ty);                              // a streak lines up with the stroke
        const bool fine = m.variant >= p.sprayFrom || m.variant == p.smearVariant;
        float shed = shedFromLump(m.r, len, p.leave, H);
        if (!fine && p.smear && shed > 0.f) {
            const float toSmear = 0.5f * shed;                                                    // half as a streak (when its turn comes), half as haze
            shed -= toSmear;
            if (rnd() < toSmear / p.smearArea && lumpArea(m.r) > 3.f * p.smearArea) {
                m.r = lumpRadius(lumpArea(m.r) - p.smearArea);
                L s{}; s.x = ox; s.y = oy; s.r = lumpRadius(p.smearArea); s.variant = p.smearVariant; s.stretch = p.smearStretch; s.tint = m.tint;
                s.fade = 0.85f * m.fade; s.age = 0.f; s.shade = m.shade; s.rot = std::atan2(-tx, ty); s.dur = 0.f;
                smearsOut.push_back(s);
            } else shed += toSmear;                                                               // no streak this time: that part is haze too
        }
        if (shed > 0.f) fieldAddTotal(film, GX, GY, ox, oy, 2.0f, areaToFilm(shed, W, H, GX, GY));
        pushed.push_back(mi);
    }
    mergeTouching(v, pushed, asp, p.maxR);
    return touched;
}

}  // namespace wsl
}  // namespace cam
}  // namespace ffx
