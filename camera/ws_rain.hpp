// Rain on the windscreen, rewritten from scratch. No Windows, no Direct3D, so it is unit-tested (tests/ws_rain_test.cpp).
//
//  * Weather     sky type from the game (3 light rain, 4 heavy rain) -> a rain level; everything else is dry glass.
//  * Wiper       the game's own wiper object (CWiperData::Update @ 0x5F8720) keeps two blade angles, their sweep limits and a direction flag.
//                strokePhase() turns those raw numbers into 0 (parked) .. 1 (top of the stroke), the same way the game turns them into its
//                rotation signal, so no guessing from draw calls.
//  * Glass       beads that stick, grow by merging, break loose and run (leaving a thin wet track), a thin water film, and a wiper that
//                sweeps all of it into a ridge at the blade and leaves only a faint film behind.
//
// Glass space: x 0..1 across, y 0..1 down. Sizes are fractions of the glass height. 'aspect' = width / height, applied wherever a real distance matters.
#pragma once
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <vector>

namespace ffx {
namespace cam {
namespace wsr {

inline float clamp01(float v) { return !(v > 0.f) ? 0.f : (v > 1.f ? 1.f : v); }      // NaN becomes 0

// ================================================================================================ weather
// The game's sky types (see wsReadGameWeather): 3 light rain, 4 heavy rain. Anything else has no rain on the glass.
inline float rainLevelFromSky(int sky, float light = 0.45f, float heavy = 1.0f) { return sky == 3 ? light : (sky == 4 ? heavy : 0.f); }
// A wet road throws a little spray even when it is not raining (0 dry, 1 damp, 2 wet). Only used as a floor for the film.
inline float sprayFromWetness(int wet) { return wet == 2 ? 0.25f : (wet == 1 ? 0.08f : 0.f); }

// ================================================================================================ wiper
// What the game keeps on the wiper object (offsets from 'this' of CWiperData, read after Update ran).
//   +0x78 / +0x84  running value of blade A / B (a sawtooth between its limits)
//   +0x80 / +0x7c  A's low / high limit      +0x8c / +0x88  B's low / high limit
//   +0x30          direction flag: non-zero = the value is the stroke, zero = the stroke runs backwards (lo + hi - value)
struct WiperRaw { float value = 0.f, lo = 0.f, hi = 0.f; int forward = 1; bool ok = false; };

inline float strokeSpan(const WiperRaw& w) { return w.hi - w.lo; }     // radians the game sweeps (the rotation signal is value - lo)
// 0 at one end of the stroke .. 1 at the other, following the game's own up-and-back.
inline float strokePhase(const WiperRaw& w) {
    const float span = w.hi - w.lo;
    if (!w.ok || !std::isfinite(span) || span < 1e-4f) return 0.f;
    const float v = w.forward ? w.value : (w.lo + w.hi - w.value);
    return clamp01((v - w.lo) / span);
}
inline bool plausible(const WiperRaw& w) {
    return std::isfinite(w.value) && std::isfinite(w.lo) && std::isfinite(w.hi) && w.hi - w.lo > 0.05f && w.hi - w.lo < 7.0f
        && w.value >= w.lo - 0.5f && w.value <= w.hi + 0.5f;
}

// Where a blade is on the glass. The pose is pivot + direction (angle a0 at phase 0, a1 at phase 1, radians, 0 = right, +90 deg = up on screen).
struct Blade {
    float px = 0.3f, py = 1.0f;            // pivot (glass space)
    float len = 0.7f;                      // blade length as a fraction of the glass height
    float a0 = 0.087f, a1 = 1.745f;        // 5 .. 100 degrees
    float inner = 0.25f;                   // where the rubber starts, fraction of the arm
};
struct Seg { float ix, iy, ox, oy; };      // the rubber: inner end to outer end, in aspect-corrected glass space (x * aspect)
inline Seg bladeSeg(const Blade& b, float phase, float aspect) {
    const float a = b.a0 + (b.a1 - b.a0) * clamp01(phase), c = std::cos(a), s = -std::sin(a);   // up on screen = smaller y
    const float X = b.px * aspect, Y = b.py;
    return {X + c * b.len * b.inner, Y + s * b.len * b.inner, X + c * b.len, Y + s * b.len};
}
// Is the point (x, y) (already aspect-corrected) inside the area the rubber swept from 'a' to 'b', with a margin around it?
inline bool swept(const Seg& a, const Seg& b, float x, float y, float margin) {
    // Distance to the quad's four edges, plus a crossing-number inside test.
    const float qx[4] = {a.ix, a.ox, b.ox, b.ix}, qy[4] = {a.iy, a.oy, b.oy, b.iy};
    bool in = false;
    for (int i = 0, j = 3; i < 4; j = i++)
        if (((qy[i] > y) != (qy[j] > y)) && (x < (qx[j] - qx[i]) * (y - qy[i]) / (qy[j] - qy[i] + 1e-12f) + qx[i])) in = !in;
    if (in) return true;
    if (margin <= 0.f) return false;
    for (int i = 0, j = 3; i < 4; j = i++) {
        const float dx = qx[j] - qx[i], dy = qy[j] - qy[i], l2 = dx * dx + dy * dy;
        float t = l2 > 1e-12f ? ((x - qx[i]) * dx + (y - qy[i]) * dy) / l2 : 0.f; t = clamp01(t);
        const float ex = qx[i] + dx * t - x, ey = qy[i] + dy * t - y;
        if (ex * ex + ey * ey <= margin * margin) return true;
    }
    return false;
}

// ================================================================================================ glass
struct Rng {
    uint32_t s = 2463534242u;
    float next() { s ^= s << 13; s ^= s >> 17; s ^= s << 5; return (float)(s & 0xFFFFFF) / 16777216.f; }
    float range(float a, float b) { return a + (b - a) * next(); }
};

struct Drop {
    float x, y;            // centre (glass space)
    float r;               // radius, fraction of glass height
    float vx = 0.f, vy = 0.f;
    bool running = false;
};

struct Cfg {
    float rate = 40.f;             // impacts per second at rain level 1 and full speed
    float speedRefKmh = 120.f;     // airflow is "full" at this speed
    float rMin = 0.0025f, rMax = 0.011f;   // radius of a fresh drop at rain level 1 (smaller in light rain)
    float rStick = 0.0085f;        // a bead this big starts to feel gravity / wind more than the glass holds it
    float gravity = 0.9f;          // glass heights per second^2 at the bead's critical size; scales running speed
    float wind = 1.0f;             // how hard speed blows drops up the glass
    float trailWater = 0.020f;     // film left per glass height travelled by a running drop (scaled by its size)
    float filmDecay = 0.15f;       // per second
    float evaporate = 0.00020f;    // beads shrink by this much (glass heights) per second in still air ...
    float shear = 0.0016f;         // ... and by up to this much more at full speed, as the airflow shaves the small ones off
    float filmResidual = 0.10f;    // fraction of the film a wiper pass leaves behind
    int maxDrops = 450;
    float maxRidge = 1.0f;
};

struct Env {
    float rain = 0.f;              // 0..1
    float speedKmh = 0.f;
    float sway = 0.f, surge = 0.f; // lateral / longitudinal acceleration in g (sway + = to the right, surge + = speeding up)
    float spray = 0.f;             // 0..1 wet-road spray (floor for the film)
};

class Glass {
public:
    static constexpr int kGX = 96, kGY = 54;
    Cfg cfg;
    float aspect = 16.f / 9.f;
    std::vector<Drop> drops;
    float film[kGX * kGY] = {};
    float ridge[2] = {0.f, 0.f};           // water pushed along by each blade
    int dumped[2] = {0, 0};                // drops thrown off the end of the stroke since the last call to takeDumped
    Rng rng;

    void clear() { drops.clear(); std::fill(film, film + kGX * kGY, 0.f); ridge[0] = ridge[1] = 0.f; }
    float filmAt(float x, float y) const { const int i = (int)std::floor(x * kGX), j = (int)std::floor(y * kGY); return (i < 0 || j < 0 || i >= kGX || j >= kGY) ? 0.f : film[j * kGX + i]; }
    float filmMax() const { float m = 0.f; for (float f : film) m = std::max(m, f); return m; }
    int beads() const { int n = 0; for (const Drop& d : drops) n += d.running ? 0 : 1; return n; }
    int runners() const { return (int)drops.size() - beads(); }

    void addFilm(float x, float y, float r, float amount) {            // soft round stamp into the film grid
        const float cx = x * kGX - 0.5f, cy = y * kGY - 0.5f, rc = std::max(r * kGY, 0.75f);
        const int x0 = std::max(0, (int)std::floor(cx - rc)), x1 = std::min(kGX - 1, (int)std::ceil(cx + rc));
        const int y0 = std::max(0, (int)std::floor(cy - rc)), y1 = std::min(kGY - 1, (int)std::ceil(cy + rc));
        for (int j = y0; j <= y1; ++j) for (int i = x0; i <= x1; ++i) {
            const float dx = i - cx, dy = j - cy, dd = std::sqrt(dx * dx + dy * dy);
            if (dd >= rc) continue;
            const float w = 1.f - dd / rc; float& c = film[j * kGX + i]; c = std::min(1.f, c + amount * w * w * (3.f - 2.f * w));
        }
    }

    // Advance the water by dt seconds.
    void step(float dt, const Env& e) {
        dt = std::max(0.f, std::min(dt, 0.1f));
        if (dt <= 0.f) return;
        const float spd = clamp01(e.speedKmh / std::max(1.f, cfg.speedRefKmh));
        const float rain = clamp01(e.rain);
        // 1. new drops: more when fast (you drive into the rain), smaller in light rain
        if (rain > 0.f && (int)drops.size() < cfg.maxDrops) {
            const float lam = cfg.rate * rain * (0.25f + 0.75f * spd) * dt;
            int n = (int)lam; if (rng.next() < lam - (float)n) ++n;
            const float rMax = cfg.rMin + (cfg.rMax - cfg.rMin) * (0.35f + 0.65f * rain);
            for (int k = 0; k < n && (int)drops.size() < cfg.maxDrops; ++k) {
                const float u = rng.next();
                drops.push_back({rng.next(), rng.next(), cfg.rMin + (rMax - cfg.rMin) * u * u * u, 0.f, 0.f, false});   // many small, few large
            }
        }
        // 2. a fine film from the mist of tiny drops (and wet-road spray), more when fast
        const float mist = std::max(rain * (0.4f + 0.6f * spd), e.spray * spd);
        if (mist > 0.f) { const float k = mist * 0.9f * dt; for (int i = 0; i < kGX * kGY; ++i) film[i] = std::min(1.f, film[i] + k * (0.4f + 0.6f * rng.next()) * 0.25f); }
        // 3. forces: gravity (down), the airflow (up the glass, bending away from the middle), cornering pushes sideways
        // Gravity grows with the drop's volume, the airflow only with its size: so at town speed drops run down, on the motorway they are blown up,
        // and tiny beads hold on to the glass either way.
        const float windUp = cfg.wind * spd * spd * 3.6f;                  // glass heights per second^2 on a drop at the sticking size
        for (Drop& d : drops) {
            const float size = d.r / cfg.rStick;                           // 1 = at the sticking size
            const float fy = cfg.gravity * size * size * size * 1.6f - windUp * size;
            const float fx = (e.sway * 1.5f + (d.x - 0.5f) * windUp * 0.35f) * size * size;
            const float f = std::sqrt(fx * fx + fy * fy);
            if (!d.running) {
                if (f > 1.0f && d.r >= cfg.rStick * 0.9f) d.running = true;      // a big enough bead lets go
            }
            if (!d.running) d.r -= (cfg.evaporate + cfg.shear * spd * spd) * dt * (d.r < cfg.rStick ? 1.f : 0.f);
            if (d.running) {
                const float v = std::min(0.9f, 0.18f + 0.35f * std::sqrt(std::max(0.f, f)));   // jerky: a runner is faster the bigger it is
                const float tx = f > 1e-4f ? fx / f : 0.f, ty = f > 1e-4f ? fy / f : 1.f;
                d.vx += (tx * v - d.vx) * std::min(1.f, 8.f * dt); d.vy += (ty * v - d.vy) * std::min(1.f, 8.f * dt);
                const float mx = d.vx * dt / aspect, my = d.vy * dt;
                d.x += mx; d.y += my;
                const float dist = std::sqrt(d.vx * d.vx + d.vy * d.vy) * dt;
                addFilm(d.x, d.y, std::max(d.r * 0.5f, 0.002f), cfg.trailWater * dist * (d.r / cfg.rStick) * 12.f);   // the thin wet track
                const float lost = cfg.trailWater * dist * 0.04f;                                    // it shrinks as it leaves water behind
                d.r = std::sqrt(std::max(0.f, d.r * d.r - lost * 0.08f));
                if (d.r < cfg.rMin * 1.2f || (std::fabs(d.vx) + std::fabs(d.vy)) < 0.01f) { d.running = false; d.vx = d.vy = 0.f; }
            }
        }
        // 4. a runner swallows the beads it touches (area is kept)
        for (size_t i = 0; i < drops.size(); ++i) {
            if (!drops[i].running) continue;
            for (size_t j = 0; j < drops.size(); ++j) {
                if (i == j || drops[j].r <= 0.f) continue;
                const float dx = (drops[i].x - drops[j].x) * aspect, dy = drops[i].y - drops[j].y, rr = drops[i].r + drops[j].r;
                if (dx * dx + dy * dy < rr * rr * 0.6f) {
                    drops[i].r = std::min(0.03f, std::sqrt(drops[i].r * drops[i].r + drops[j].r * drops[j].r));
                    drops[j].r = 0.f;
                }
            }
        }
        // 5. beads close together merge too
        for (size_t i = 0; i < drops.size(); ++i) {
            if (drops[i].r <= 0.f || drops[i].running) continue;
            for (size_t j = i + 1; j < drops.size(); ++j) {
                if (drops[j].r <= 0.f || drops[j].running) continue;
                const float dx = (drops[i].x - drops[j].x) * aspect, dy = drops[i].y - drops[j].y, rr = drops[i].r + drops[j].r;
                if (dx * dx + dy * dy < rr * rr * 0.5f) {
                    const float a = drops[i].r * drops[i].r, b = drops[j].r * drops[j].r;
                    drops[i].x = (drops[i].x * a + drops[j].x * b) / (a + b); drops[i].y = (drops[i].y * a + drops[j].y * b) / (a + b);
                    drops[i].r = std::sqrt(a + b); drops[j].r = 0.f;
                }
            }
        }
        drops.erase(std::remove_if(drops.begin(), drops.end(), [](const Drop& d) { return d.r <= 0.f || d.y > 1.05f || d.x < -0.05f || d.x > 1.05f; }), drops.end());
        // 6. the film drains and dries
        const float dec = std::max(0.f, 1.f - cfg.filmDecay * dt);
        for (int i = 0; i < kGX * kGY; ++i) film[i] *= dec;
        for (float& r : ridge) r = std::max(0.f, r - 0.05f * dt);          // a ridge that is not being pushed slowly runs off
    }

    // The blade moved from segment 'a' to segment 'b' (aspect-corrected glass space): wipe what lies between.
    // Water goes into that blade's ridge; the film is cleared except for a thin residue.
    void wipe(int blade, const Seg& a, const Seg& b) {
        const int bi = blade ? 1 : 0;
        float pushed = 0.f;
        for (Drop& d : drops) {
            if (d.r <= 0.f) continue;
            if (swept(a, b, d.x * aspect, d.y, d.r)) { pushed += d.r * d.r / (cfg.rStick * cfg.rStick) * 0.12f; d.r = 0.f; }
        }
        const float cell = 1.f / kGY;
        for (int j = 0; j < kGY; ++j) for (int i = 0; i < kGX; ++i) {
            float& f = film[j * kGX + i];
            if (f <= 0.f) continue;
            if (swept(a, b, (((float)i + 0.5f) / kGX) * aspect, ((float)j + 0.5f) * cell, 0.f)) { pushed += (f * (1.f - cfg.filmResidual)) * 0.0012f; f *= cfg.filmResidual; }
        }
        ridge[bi] = std::min(cfg.maxRidge, ridge[bi] + pushed);
    }

    // The blade reached the end of its stroke and turned round: part of the ridge falls off as a few drops along the blade's end.
    void endOfStroke(int blade, const Seg& s) {
        const int bi = blade ? 1 : 0;
        const int n = (int)std::floor(ridge[bi] * 6.f + rng.next());
        for (int k = 0; k < n && (int)drops.size() < cfg.maxDrops; ++k) {
            const float t = 0.6f + 0.4f * rng.next();
            const float x = (s.ix + (s.ox - s.ix) * t) / aspect + rng.range(-0.01f, 0.01f), y = s.iy + (s.oy - s.iy) * t + rng.range(-0.01f, 0.01f);
            drops.push_back({x, y, cfg.rMin * 1.4f + cfg.rMax * 0.4f * rng.next(), 0.f, 0.f, false});
            ++dumped[bi];
        }
        ridge[bi] *= 0.4f;
    }
    int takeDumped(int blade) { const int bi = blade ? 1 : 0; const int n = dumped[bi]; dumped[bi] = 0; return n; }
};

// Follows one blade across frames: works out the wipe between this frame's pose and the last one, and notices when the stroke turns round.
struct BladeTracker {
    Blade blade; WiperRaw raw; float lastPhase = 0.f; Seg lastSeg{0, 0, 0, 0}; bool have = false; int dir = 0;
    void update(Glass& g, int index, const WiperRaw& w) {
        raw = w;
        if (!plausible(w)) { have = false; return; }
        const float ph = strokePhase(w);
        const Seg now = bladeSeg(blade, ph, g.aspect);
        if (!have) { have = true; lastPhase = ph; lastSeg = now; return; }
        if (std::fabs(ph - lastPhase) > 0.5f) { lastPhase = ph; lastSeg = now; return; }          // a jump (stage restart), not a stroke
        if (std::fabs(ph - lastPhase) > 1e-5f) {
            // The rubber moved: wipe the strip between the two poses. A fast wiper moves many degrees per frame, so split the move.
            const int steps = std::max(1, (int)std::ceil(std::fabs(ph - lastPhase) / 0.04f));
            Seg prev = lastSeg;
            for (int k = 1; k <= steps; ++k) {
                const Seg s = bladeSeg(blade, lastPhase + (ph - lastPhase) * (float)k / (float)steps, g.aspect);
                g.wipe(index, prev, s); prev = s;
            }
            const int nd = ph > lastPhase ? 1 : -1;
            if (dir != 0 && nd != dir) g.endOfStroke(index, lastSeg);
            dir = nd;
        }
        lastPhase = ph; lastSeg = now;
    }
};

}  // namespace wsr
}  // namespace cam
}  // namespace ffx
