// The windscreen as ONE layer: rain, snow, mud, grit and spray all land on the same glass, mix there, and move by the same physics. No Windows, no
// Direct3D, so it is unit-tested (tests/ws_glass_test.cpp). The renderer only draws what this model holds.
//
// What is on the glass
//   bodies   single blobs of matter: a bead of water, a clump of snow, a clod of mud, or a mixture (muddy water, slush). Each holds a volume of water,
//            of snow and of dirt, so a drop that runs through dirt picks it up and leaves it again where it stops or dries.
//   film     the thin water sheet (a grid), and
//   dirt     the thin dirt haze and smears (a grid, with a colour from pale dust to dark mud).
//   Everything is a VOLUME and volumes are conserved: water leaves only by running off the bottom edge or evaporating, snow only by melting (into water),
//   dirt only by drying and flaking off in the airflow. A wiper never deletes anything: it moves matter along, leaves a thin smear and piles the rest up
//   at the edges of the glass.
//
// What moves it (all from the car's telemetry, see Env)
//   gravity along the glass, the airflow up the glass (dynamic pressure, so speed squared), the car's own acceleration (a drop lags behind: it runs down
//   the glass when you accelerate, up when you brake, sideways in a corner) and shocks from the road (a bump shakes drops loose).
//   A bead sticks to the glass with a force that grows with its size (the length of its contact line); what pushes it grows faster (gravity with its
//   volume, the wind with its area), so small beads cling and bigger ones let go, and stick-slip comes from letting go taking less force than holding on.
//
// Glass space: x 0..1 across, y 0..1 down. Lengths are fractions of the glass height; 'aspect' (width / height) turns x into a length where it matters.
#pragma once
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <vector>
#include "ws_wiper.hpp"

namespace ffx {
namespace cam {
namespace wsg {

using wsr::clamp01;
using wsr::Rng;
using wsr::Seg;
using wsr::Sweep;

constexpr int kGX = 80, kGY = 45;                 // the two grids; the renderer uses the same size
constexpr float kFilmT = 0.0012f;                 // thickness of a full film cell (glass heights): converts film to a volume
constexpr float kSpeckleR = 0.0045f;                  // a dirt body smaller than this is a speck of spray, counted apart from the clods
constexpr float kDirtT = 0.0008f;                 // the same for dirt
constexpr float kSnowToWater = 0.35f;             // snow melts to this much water by volume

inline float cube(float x) { return x * x * x; }
inline float sat(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }
inline bool finite3(float a, float b, float c) { return std::isfinite(a) && std::isfinite(b) && std::isfinite(c); }

struct Body {
    float x = 0.5f, y = 0.5f;          // centre, glass space
    float w = 0.f, s = 0.f, d = 0.f;   // volumes of water, snow and dirt
    float s0 = 0.f;                    // the snow it landed with (how far it has melted)
    float tint = 0.f;                  // what the dirt in it is, as the renderer's class (0 mud, 1 slush, 2 dust, 3 spray, 4 grass); in a mixture the larger share wins
    float vx = 0.f, vy = 0.f;          // glass heights per second
    float age = 0.f, rot = 0.f, asp = 1.f;
    int var = 0;                       // which of the drawn shapes, fixed for life
    int look = -1;                     // dirt only: the mud picture it was thrown as (0-3 clod, 4 smear, 5 and 7 spray clump, 6 speckle), -1 = pick from var
    bool running = false;
    float vol() const { return w + s + d; }
    float r() const { return std::cbrt(std::max(0.f, w + s + d)); }
    float wetFrac() const { const float v = vol(); return v > 1e-20f ? w / v : 0.f; }
};

// What the car and the weather do to the glass this frame.
struct Env {
    float rain = 0.f, snow = 0.f;      // 0..1, from the game's sky
    float speedKmh = 0.f;
    float surge = 0.f;                 // g along the car, + = speeding up
    float sway = 0.f;                  // g across the car, + = the car accelerating to the right
    float shock = 0.f;                 // size of this frame's road shock, g (high-passed heave)
    bool airborne = false;
};

struct Cfg {
    // the glass
    float rStick = 0.0085f;            // radius at which a bead's weight (alone) just beats what holds it, in still air on a clean slope
    float aGrav = 8.2f;                // gravity along the glass, glass heights per second squared (4.9 m/s^2 on a 0.6 m slope)
    float vRef = 33.3f;                // airflow (m/s) = 120 km/h: the reference speed
    float cAir = 3.6f;                 // at the reference speed the wind on a bead of the sticking size is this many times its weight along the glass
    float kShake = 0.9f;               // how much a bump of 1 g loosens beads
    float rMicro = 0.0022f;            // below this radius a bead is a "micro droplet": it never runs
    float rMin = 0.0009f;              // a running bead smaller than this has run itself out
    float trail = 0.08f;               // thickness of the wet track a running bead leaves, as a share of a film
    float entrain = 0.30f;             // how much of the dirt it crosses a running bead picks up (per glass height travelled)
    float evap = 5e-5f;                // glass heights per second: a bead of radius r loses r*r*evap of volume per second in still air ...
    float shear = 6e-4f;               // ... and this much more at full speed (the airflow shaves it)
    float filmDry = 0.03f;             // film drying per second in still air, and up to 4x that at full speed
    float snowMelt = 60.f;             // seconds for a flake to melt (slower in a cold airflow)
    float grimeLife = 300.f;           // seconds at full speed for dry dirt to flake off; <= 1 = never
    float filmResidual = 0.12f;        // share of the film that stays in place when a blade passes (the rest is carried along)
    int   maxDirtBodies = 1800;        // most dirt bodies (clods and specks) the glass makes out of a full haze cell; past it the cell just holds more
    float dirtFade = 0.f;               // per second: the haze fades a little by itself (a clean stretch of glass stays clean)
    float bladeHalf = 0.006f;          // half the thickness of the rubber (glass heights): things this close to its path are under it too
    float rainWash = 0.008f;           // per second at full rain: how fast rain washes dirt off the glass
    float dirtCarry = 0.50f;           // share of the dirt haze a blade carries along (the rest is smeared where it was)
    float streakWet = 1.2f;            // dirt a dragged clod leaves in its track: share lost per glass height travelled, wet mud ...
    float streakDry = 3.4f;            // ... and dry crust (it crumbles and smears off much faster)
    int maxBodies = 900;
};

class Glass {
public:
    Cfg cfg;
    float aspect = 16.f / 9.f;
    std::vector<Body> bodies;
    float film[kGX * kGY] = {};
    float dirt[kGX * kGY] = {};
    float dirtTint[kGX * kGY] = {};    // the same class for the dirt haze, per cell (only meaningful where dirt > 0)
    Rng rng;
    double drained = 0.0;              // water that ran off the bottom edge (volume), for the tests and the log
    float moved = 0.f;                 // volume the wipers have moved since the renderer last took this (it draws the bow wave from it)
    uint8_t swept[kGX * kGY] = {};     // cells a blade has passed over since the glass was last cleaned (the log reports the share, so unwiped zones show up)
    uint32_t sweeps = 0, pushedN = 0, smearedN = 0;   // diagnostics: wipe() calls, bodies pushed ahead of the rubber, bodies the rubber only smeared (the log reports them)

    // ---------------------------------------------------------------- accounting (volumes)
    float cellArea() const { return (aspect / (float)kGX) * (1.f / (float)kGY); }
    double filmVolume() const { double t = 0; for (float f : film) t += f; return t * cellArea() * kFilmT; }
    double dirtGridVolume() const { double t = 0; for (float f : dirt) t += f; return t * cellArea() * kDirtT; }
    double waterVolume() const { double t = filmVolume(); for (const Body& b : bodies) t += b.w; return t; }
    double snowVolume() const { double t = 0; for (const Body& b : bodies) t += b.s; return t; }
    double dirtVolume() const { double t = dirtGridVolume(); for (const Body& b : bodies) t += b.d; return t; }
    float filmMax() const { float m = 0.f; for (float f : film) m = std::max(m, f); return m; }
    float dirtMax() const { float m = 0.f; for (float f : dirt) m = std::max(m, f); return m; }
    int runners() const { int n = 0; for (const Body& b : bodies) n += b.running ? 1 : 0; return n; }
    float sweptShare(float y0 = 0.f, float y1 = 1.f) const {          // share of the cells between two heights (0 top .. 1 bottom) that a blade has passed over
        const int j0 = std::max(0, (int)std::floor(y0 * kGY)), j1 = std::min(kGY, (int)std::ceil(y1 * kGY)); int n = 0, t = 0;
        for (int j = j0; j < j1; ++j) for (int i = 0; i < kGX; ++i) { ++t; n += swept[j * kGX + i] ? 1 : 0; }
        return t ? (float)n / (float)t : 0.f;
    }
    float filmAt(float x, float y) const { const int i = (int)std::floor(x * kGX), j = (int)std::floor(y * kGY); return (i < 0 || j < 0 || i >= kGX || j >= kGY) ? 0.f : film[j * kGX + i]; }
    float dirtAt(float x, float y) const { const int i = (int)std::floor(x * kGX), j = (int)std::floor(y * kGY); return (i < 0 || j < 0 || i >= kGX || j >= kGY) ? 0.f : dirt[j * kGX + i]; }

    // Takes all the dirt off (the mud part of the effect is switched off).
    void clearDirt() {
        idxValid_ = false;
        for (Body& b : bodies) b.d = 0.f;
        bodies.erase(std::remove_if(bodies.begin(), bodies.end(), [](const Body& b) { return b.vol() < 1e-13f; }), bodies.end());
        std::fill(dirt, dirt + kGX * kGY, 0.f);
    }
    void clear() { idxValid_ = false; fresh_.clear(); bodies.clear(); std::fill(film, film + kGX * kGY, 0.f); std::fill(dirt, dirt + kGX * kGY, 0.f); std::fill(dirtTint, dirtTint + kGX * kGY, 0.f); std::fill(swept, swept + kGX * kGY, (uint8_t)0); drained = 0.0; }
    // Next stage of the same rally: the water has dried and the snow gone, the dirt is still there.
    void clearWater() {
        idxValid_ = false;
        for (Body& b : bodies) { b.w = 0.f; b.s = 0.f; b.running = false; b.vx = b.vy = 0.f; }
        bodies.erase(std::remove_if(bodies.begin(), bodies.end(), [](const Body& b) { return b.d < 1e-13f; }), bodies.end());
        std::fill(film, film + kGX * kGY, 0.f);
    }

    // ---------------------------------------------------------------- grids
    // Add to the film or the dirt haze with a soft round stamp; 'amount' is in grid units (a cell holds 1). Returns what was stamped.
    void stamp(float* g, float x, float y, float radiusCells, float amount, float* tintGrid = nullptr, float tint = 0.f) {
        const float cx = x * kGX - 0.5f, cy = y * kGY - 0.5f, rc = std::max(radiusCells, 0.75f);
        const int x0 = std::max(0, (int)std::floor(cx - rc)), x1 = std::min(kGX - 1, (int)std::ceil(cx + rc));
        const int y0 = std::max(0, (int)std::floor(cy - rc)), y1 = std::min(kGY - 1, (int)std::ceil(cy + rc));
        float wsum = 0.f;
        for (int j = y0; j <= y1; ++j) for (int i = x0; i <= x1; ++i) { const float dd = std::hypot(i - cx, j - cy); if (dd < rc) { const float w = 1.f - dd / rc; wsum += w * w * (3.f - 2.f * w); } }
        if (wsum <= 0.f) { const int i = std::max(0, std::min(kGX - 1, (int)std::floor(x * kGX))), j = std::max(0, std::min(kGY - 1, (int)std::floor(y * kGY))); addCell(g, i, j, amount, tintGrid, tint); return; }
        for (int j = y0; j <= y1; ++j) for (int i = x0; i <= x1; ++i) {
            const float dd = std::hypot(i - cx, j - cy); if (dd >= rc) continue;
            const float w = 1.f - dd / rc; addCell(g, i, j, amount * (w * w * (3.f - 2.f * w)) / wsum, tintGrid, tint);
        }
    }
    void addCell(float* g, int i, int j, float amount, float* tintGrid = nullptr, float tint = 0.f) {
        if (!(amount > 0.f)) return;
        float& c = g[j * kGX + i];
        if (tintGrid) { float& t = tintGrid[j * kGX + i]; if (amount > c || c <= 0.f) t = tint; }          // the larger share decides what it is
        c += amount;                                                   // may go above 1: step() turns the excess into bodies, nothing is lost
    }
    // volumes <-> grid units
    float filmUnits(float volume) const { return volume / (cellArea() * kFilmT); }
    float dirtUnits(float volume) const { return volume / (cellArea() * kDirtT); }
    void addFilmVolume(float x, float y, float volume, float radiusCells = 2.f) { if (volume > 0.f) stamp(film, x, y, radiusCells, filmUnits(volume)); }
    void addDirtVolume(float x, float y, float volume, float tint, float radiusCells = 2.f) { if (volume > 0.f) stamp(dirt, x, y, radiusCells, dirtUnits(volume), dirtTint, tint); }

    // ---------------------------------------------------------------- landing (what the sources call)
    // A body lands. If it is next to a bead of water it joins it (muddy water, slush); if the body list is full its matter goes into the grids instead.
    void add(Body b) {
        if (!(b.vol() > 0.f) || !finite3(b.x, b.y, b.vol())) return;
        b.x = sat(b.x, 0.f, 1.f); b.y = sat(b.y, 0.f, 1.f);
        if (b.var == 0 && b.rot == 0.f) { b.rot = rng.range(0.f, 6.2832f); b.asp = rng.range(0.8f, 1.3f); b.var = (int)(rng.next() * 4.f) & 3; }
        const float rb = b.r();
        auto touches = [&](const Body& o) {                            // lands on something: they run together
            const float dx = (o.x - b.x) * aspect, dy = o.y - b.y, rr = (o.r() + rb) * 0.8f;
            return dx * dx + dy * dy < rr * rr && (o.w > 0.f || b.w > 0.f || o.s > 0.f || b.s > 0.f);
        };
        if (idxValid_) {                                               // the bodies as they were at the last step, through the grid (what moved since is found next time)
            const int cx = std::max(0, std::min(nx_ - 1, (int)(b.x * aspect / cell_))), cy = std::max(0, std::min(ny_ - 1, (int)(b.y / cell_)));
            for (int yy = std::max(0, cy - 1); yy <= std::min(ny_ - 1, cy + 1); ++yy) for (int xx = std::max(0, cx - 1); xx <= std::min(nx_ - 1, cx + 1); ++xx) {
                const size_t c = (size_t)yy * nx_ + xx;
                for (int q = cellStart_[c]; q < cellStart_[c + 1]; ++q) { const size_t j = (size_t)cellIdx_[(size_t)q]; if (j < bodies.size() && touches(bodies[j])) { merge(bodies[j], b); return; } }
            }
        } else { for (Body& o : bodies) if (touches(o)) { merge(o, b); return; } }
        for (int j : fresh_) if ((size_t)j < bodies.size() && touches(bodies[(size_t)j])) { merge(bodies[(size_t)j], b); return; }       // landed since the last step
        if ((int)bodies.size() >= cfg.maxBodies) { absorb(b); return; }
        bodies.push_back(b); fresh_.push_back((int)bodies.size() - 1);
    }
    void landWater(float x, float y, float r) { Body b; b.x = x; b.y = y; b.w = cube(r); add(b); }
    void landSnow(float x, float y, float r) { Body b; b.x = x; b.y = y; b.s = b.s0 = cube(r); add(b); }
    // 'wet' 0..1: how much water the clod holds (wet mud is a wet blob and spreads, dry dirt is a crust). speed 0..1: how hard it hit (spreads the haze).
    void landDirt(float x, float y, float r, float tint, float wet, float speed = 0.5f, int look = -1) {
        const float v = cube(r); Body b; b.x = x; b.y = y; b.d = v * (1.f - 0.5f * wet); b.w = v * 0.5f * wet; b.tint = tint; b.look = look;
        add(b);
        addDirtVolume(x, y, v * 0.25f * (0.4f + speed), tint, 2.f + r * 110.f);   // the haze around the impact (a share of the volume: the rest is the clod)
    }
    // Fine mist or spray: goes straight into the film (and the dirt haze, if dirty).
    void landMist(float x, float y, float volume, float dirtVolume = 0.f, float tint = 0.f) { addFilmVolume(x, y, volume, 3.f); addDirtVolume(x, y, dirtVolume, tint, 2.5f); }

    // ---------------------------------------------------------------- the step
    void step(float dt, const Env& e) {
        if (!(dt > 0.f)) return;
        dt = std::min(dt, 0.1f);
        t_.speedMs = std::max(0.f, e.speedKmh) / 3.6f; t_.vN = sat(t_.speedMs / cfg.vRef, 0.f, 1.6f);
        t_.ay = 1.f + 1.73f * sat(e.surge, -3.f, 3.f);                  // gravity plus the lag of the water behind the car (down = +)
        t_.ax = -1.73f * sat(e.sway, -3.f, 3.f);                        // a drop is left behind when the car accelerates to the right: it goes left
        t_.shock = sat(e.shock, 0.f, 4.f); t_.air = e.airborne; t_.rain = clamp01(e.rain);
        t_.wind = cfg.cAir * t_.vN * t_.vN;
        bodiesStep(dt);
        mergeStep();
        filmStep(dt, e);
        relieve();
        buildIndex();                                                      // for the landings of the next frame
    }

private:
    struct Terms { float speedMs = 0, vN = 0, ay = 1, ax = 0, shock = 0, wind = 0, rain = 0; bool air = false; } t_;
    uint32_t tick_ = 0;
    // scratch buffers, kept between calls so a frame does not allocate
    std::vector<float> rad_, filmAdd_, gridAdd_, gridAddT_; std::vector<char> dead_; std::vector<int> cellStart_, cellIdx_, cellFill_, fresh_;
    float cell_ = 0.05f; int nx_ = 1, ny_ = 1; bool idxValid_ = false;

    struct Push { float fx, fy, ratio; };
    // The push on a bead of 'size' (radius over the sticking radius) at horizontal position x, as a multiple of what holds it. Screen y grows downwards.
    Push pushOn(float size, float x, float pin) const {
        const float fy = size * size * t_.ay - size * t_.wind;
        const float fx = size * size * t_.ax + size * t_.wind * 0.35f * (x - 0.5f);
        const float m = std::sqrt(fx * fx + fy * fy);
        return {fx, fy, m / pin};
    }

    void merge(Body& a, const Body& b) {                                 // b joins a: volumes add, position by volume, the dirt colour by dirt
        const float va = a.vol(), vb = b.vol(), v = va + vb;
        if (!(v > 0.f)) return;
        const float da = a.d, db = b.d;
        a.x = (a.x * va + b.x * vb) / v; a.y = (a.y * va + b.y * vb) / v;
        a.vx = (a.vx * va + b.vx * vb) / v; a.vy = (a.vy * va + b.vy * vb) / v;
        if (db > da) { a.tint = b.tint; if (b.look >= 0) a.look = b.look; }
        else if (a.look < 0 && b.look >= 0) a.look = b.look;
        a.w += b.w; a.s += b.s; a.d += b.d; a.s0 += b.s0;
        a.running = a.running || b.running;
    }
    void absorb(const Body& b) {                                         // no room for a new body: its matter goes into the grids, nothing is lost
        addFilmVolume(b.x, b.y, b.w + b.s * kSnowToWater, 2.f);
        addDirtVolume(b.x, b.y, b.d, b.tint, 2.f);
    }

    void bodiesStep(float dt) {
        const float edgeY = 1.f;
        size_t kept = 0;
        for (size_t bi = 0; bi < bodies.size(); ++bi) {
            Body& b = bodies[bi];
            b.age += dt;
            // ---- snow melts into water, slower in a cold airflow
            if (b.s > 0.f) {
                const float ds = std::min(b.s, (b.s0 > 0.f ? b.s0 : b.s) / std::max(1.f, cfg.snowMelt) * dt / (1.f + 0.6f * t_.vN));
                b.s -= ds; b.w += ds * kSnowToWater;
                if (b.s < 1e-15f) b.s = 0.f;
            }
            // ---- water evaporates (a share of what it loses is the airflow shaving it); dry dirt flakes off in the airflow
            if (b.w > 0.f) { const float r = b.r(); b.w = std::max(0.f, b.w - (cfg.evap + cfg.shear * t_.vN * t_.vN) * r * r * dt); }
            if (b.d > 0.f && cfg.grimeLife > 1.f && b.wetFrac() < 0.3f) b.d = std::max(0.f, b.d * (1.f - (0.25f + 0.75f * t_.vN) / cfg.grimeLife * dt));
            if (b.d > 0.f && t_.rain > 0.f) b.d = std::max(0.f, b.d * (1.f - cfg.rainWash * 0.35f * t_.rain * dt));          // rain slowly washes a clod away
            const float v = b.vol();
            if (v < 1e-13f) { if (b.d > 1e-14f) addDirtVolume(b.x, b.y, b.d, b.tint, 1.5f); continue; }
            // ---- forces
            const float r = std::cbrt(v), size = r / cfg.rStick, vf = v > 0.f ? b.w / v : 0.f, sf = v > 0.f ? b.s / v : 0.f, df = v > 0.f ? b.d / v : 0.f;
            const float pin = 1.f + 1.2f * sf + 2.2f * df * (1.f - vf);          // snow and dry dirt hold on much harder than water
            const Push p = pushOn(size, b.x, pin);
            const float shaken = p.ratio * (1.f + cfg.kShake * t_.shock);          // a bump loosens it
            if (!b.running) {
                if (r >= cfg.rMicro && shaken > 1.f && b.age > 0.25f && (b.w > 0.f)) b.running = true;      // only something with water in it can run
            } else if (p.ratio < 0.55f || r < cfg.rMin) { b.running = false; b.vx = b.vy = 0.f; }
            if (t_.shock > 0.4f && !b.running && r < cfg.rMicro * 3.f) {          // a hard shock also nudges small beads a little
                if (rng.next() < 0.05f * t_.shock) { b.vx += rng.range(-0.03f, 0.03f); b.vy += rng.range(-0.01f, 0.03f); }
            }
            if (b.running) {
                const float tx = p.ratio > 1e-4f ? p.fx / (p.ratio * pin) : 0.f, ty = p.ratio > 1e-4f ? p.fy / (p.ratio * pin) : 1.f;     // unit direction of the push
                const float sp = std::min(0.9f, 0.16f + 0.34f * std::sqrt(std::max(0.f, p.ratio)));
                const float wob = std::sin(b.age * 3.2f + b.rot) * 0.9f * dt;                    // slow heading drift: a smooth meander
                const float k = std::min(1.f, 8.f * dt);
                b.vx += (tx * sp - b.vx) * k - b.vy * wob; b.vy += (ty * sp - b.vy) * k + b.vx * wob;
                const float dist = std::hypot(b.vx, b.vy) * dt;
                b.x += b.vx * dt / aspect; b.y += b.vy * dt;
                if (dist > 0.f) track(b, dist);
            } else if (b.vx != 0.f || b.vy != 0.f) {
                const float k = std::exp(-14.f * dt); b.vx *= k; b.vy *= k; b.x += b.vx * dt / aspect; b.y += b.vy * dt;
                if (std::fabs(b.vx) + std::fabs(b.vy) < 1e-4f) b.vx = b.vy = 0.f;
            }
            // ---- the edges of the glass: water drains off the bottom, everything else stops there
            if (b.y > edgeY) { drained += b.w; b.w = 0.f; b.y = edgeY; b.running = false; b.vx = b.vy = 0.f; }
            b.x = sat(b.x, 0.f, 1.f); b.y = sat(b.y, 0.f, 1.f);
            if (b.vol() < 1e-13f) { if (b.d > 1e-14f) addDirtVolume(b.x, b.y, b.d, b.tint, 1.5f); continue; }
            if (kept != bi) bodies[kept] = b;
            ++kept;
        }
        bodies.resize(kept);
    }

    // A running bead leaves a thin wet track (taking that much water out of itself), picks up the dirt it crosses and leaves its own dirt in the track.
    void track(Body& b, float dist) {
        const float r = b.r();
        float lose = std::min(b.w * 0.5f, r * dist * cfg.trail * kFilmT * 2.f);
        if (lose > 0.f) {
            const float share = b.w > 0.f ? lose / b.w : 0.f, dirtOut = b.d * share * 0.6f;      // some of its dirt goes into the track with the water
            b.w -= lose; b.d -= dirtOut;
            addFilmVolume(b.x, b.y, lose, 1.2f);
            if (dirtOut > 0.f) addDirtVolume(b.x, b.y, dirtOut, b.tint, 1.2f);
        }
        const int i = (int)std::floor(b.x * kGX), j = (int)std::floor(b.y * kGY);          // the dirt haze it crosses: it washes some of it into itself
        if (i >= 0 && j >= 0 && i < kGX && j < kGY && cfg.entrain > 0.f) {
            float& dc = dirt[j * kGX + i];
            if (dc > 0.f && b.wetFrac() > 0.4f) {
                const float take = dc * std::min(0.5f, cfg.entrain * dist * 8.f);
                const float vol = take * cellArea() * kDirtT;
                if (b.d + vol < 0.4f * (b.vol() + vol)) {
                    const float cellTint = dirtTint[j * kGX + i];
                    if (vol > b.d) b.tint = cellTint;
                    b.d += vol; dc -= take;
                }
            }
        }
    }

    // A runner swallows what it touches; beads that touch run together. Only runners and fresh bodies look for neighbours, and they look through a
    // spatial grid, not through everything: this used to cost most of the frame time in heavy rain.
    // Sort the bodies into a grid of cells (a neighbour is never further than one cell away), and remember each one's radius.
    void buildIndex() {
        const size_t n = bodies.size();
        rad_.resize(n); float rmax = 0.f; for (size_t i = 0; i < n; ++i) { rad_[i] = bodies[i].r(); rmax = std::max(rmax, rad_[i]); }
        cell_ = std::max(0.05f, rmax * 1.8f);
        nx_ = std::max(1, (int)std::ceil(aspect / cell_) + 1); ny_ = std::max(1, (int)std::ceil(1.f / cell_) + 1);
        cellStart_.assign((size_t)nx_ * ny_ + 1, 0); cellIdx_.resize(n);
        auto cellOf = [&](const Body& b) { const int cx = std::max(0, std::min(nx_ - 1, (int)(b.x * aspect / cell_))), cy = std::max(0, std::min(ny_ - 1, (int)(b.y / cell_))); return cy * nx_ + cx; };
        for (size_t i = 0; i < n; ++i) ++cellStart_[(size_t)cellOf(bodies[i]) + 1];
        for (size_t k = 1; k < cellStart_.size(); ++k) cellStart_[k] += cellStart_[k - 1];
        cellFill_.assign(cellStart_.begin(), cellStart_.end() - 1);
        for (size_t i = 0; i < n; ++i) cellIdx_[(size_t)cellFill_[(size_t)cellOf(bodies[i])]++] = (int)i;
        fresh_.clear(); idxValid_ = true;
    }
    void mergeStep() {
        const size_t n = bodies.size(); if (n < 2) return;
        buildIndex(); dead_.assign(n, 0);
        const float cell = cell_; const int nx = nx_, ny = ny_;
        bool any = false;
        for (size_t i = 0; i < n; ++i) {
            if (dead_[i]) continue;
            Body& a = bodies[i];
            if (!a.running && a.age > 0.05f) continue;
            const int cx = std::max(0, std::min(nx - 1, (int)(a.x * aspect / cell))), cy = std::max(0, std::min(ny - 1, (int)(a.y / cell)));
            for (int yy = std::max(0, cy - 1); yy <= std::min(ny - 1, cy + 1); ++yy) for (int xx = std::max(0, cx - 1); xx <= std::min(nx - 1, cx + 1); ++xx) {
                const size_t c = (size_t)yy * nx + xx;
                for (int q = cellStart_[c]; q < cellStart_[c + 1]; ++q) {
                    const size_t j = (size_t)cellIdx_[(size_t)q];
                    if (j == i || dead_[j]) continue;
                    Body& o = bodies[j];
                    if (!a.running && o.running) continue;
                    const float dx = (o.x - a.x) * aspect, dy = o.y - a.y, rr = (rad_[i] + rad_[j]) * (a.running ? 0.85f : 0.75f);
                    if (dx * dx + dy * dy < rr * rr && (a.w > 0.f || o.w > 0.f || (a.s > 0.f && o.s > 0.f))) { merge(a, o); dead_[j] = 1; rad_[i] = a.r(); any = true; }
                }
            }
        }
        if (!any) return;
        idxValid_ = false;                                                 // the list changes now: the grid no longer matches it
        size_t m = 0; for (size_t i = 0; i < n; ++i) if (!dead_[i]) { if (m != i) bodies[m] = bodies[i]; ++m; }
        bodies.resize(m);
    }

    //     // The film: it dries, a thick film sags and runs the way the push goes (and what reaches the bottom edge drains away), a very thick film breaks into
    // runners (rivulets), dirt in the haze dries and flakes off in the airflow.
    void filmStep(float dt, const Env& e) {
        ++tick_;
        const float dry = std::exp(-cfg.filmDry * (1.f + 3.f * t_.vN) * dt);
        for (int k = 0; k < kGX * kGY; ++k) film[k] *= dry;
        {   // the dirt haze: dries and flakes off in the airflow, and rain washes it away a little
            const float shed = (cfg.grimeLife > 1.f ? (0.25f + 0.75f * t_.vN) / cfg.grimeLife : 0.f) + cfg.dirtFade + cfg.rainWash * t_.rain, keepD = std::exp(-shed * dt);
            for (int k = 0; k < kGX * kGY; ++k) dirt[k] *= keepD;
        }
        // flow: a film cell above the threshold hands its excess on to the neighbour the push points at; it moves a few cells a second, faster when pushed harder
        const Push p = pushOn(1.2f, 0.5f, 1.f);
        const float mag = std::hypot(p.fx, p.fy);
        float ux = mag > 1e-4f ? p.fx / mag : 0.f, uy = mag > 1e-4f ? p.fy / mag : 1.f;
        if (mag < 0.15f) { ux = 0.f; uy = 1.f; }                          // hardly any push: it sags
        const float share = std::min(1.f, (5.f + 10.f * std::min(1.f, mag)) * dt);        // cells per second, as a share of the excess per step
        filmAdd_.assign((size_t)kGX * kGY, 0.f); std::vector<float>& add = filmAdd_;
        const int jb = uy >= 0.f ? kGY - 1 : 0, ja = uy >= 0.f ? -1 : kGY, js = uy >= 0.f ? -1 : 1;
        for (int j = jb; j != ja; j += js) for (int i = 0; i < kGX; ++i) {
            float& f = film[j * kGX + i];
            if (f < 0.40f) continue;
            const float give = (f - 0.40f) * share; f -= give;
            const unsigned h = (unsigned)i * 73856093u ^ (unsigned)(tick_ / 7u) * 19349663u ^ (unsigned)j * 83492791u;       // each column wanders a cell either way for a moment
            int ti = i + (int)std::lround(ux * 1.5f) + (int)(h % 3u) - 1, tj = j + (uy >= 0.f ? 1 : -1);
            ti = std::max(0, std::min(kGX - 1, ti));
            if (tj >= kGY) { drained += give * cellArea() * kFilmT; continue; }      // the bottom edge: it drains off
            if (tj < 0) tj = 0;
            add[(size_t)tj * kGX + ti] += give;
        }
        for (int k = 0; k < kGX * kGY; ++k) film[k] += add[(size_t)k];
        (void)e;
    }

    // Turn what no longer fits in a cell into bodies, so nothing is lost: film above 1 becomes runners (rivulets), dirt above 1 becomes a clod.
    void relieve() {
        int dirtN = -1;                                                  // dirt bodies on the glass, counted the first time a cell needs a new one
        for (int j = 0; j < kGY; ++j) for (int i = 0; i < kGX; ++i) {
            float& f = film[j * kGX + i];
            if (f > 1.f) {
                const float excess = f - 0.85f; f = 0.85f;
                Body b; b.x = ((float)i + rng.range(0.2f, 0.8f)) / kGX; b.y = ((float)j + rng.range(0.2f, 0.8f)) / kGY; b.w = excess * cellArea() * kFilmT;
                b.running = b.r() >= cfg.rMicro; b.age = 0.3f; b.vy = 0.05f;
                if ((int)bodies.size() < cfg.maxBodies) { b.rot = rng.range(0.f, 6.2832f); b.asp = rng.range(0.8f, 1.3f); b.var = (int)(rng.next() * 4.f) & 3; bodies.push_back(b); }
                else f = std::min(1.f, f + excess);                      // no room: it stays as film (capped, the rest drains)
            }
            float& dd = dirt[j * kGX + i];
            if (dd > 1.f) {
                const float excess = dd - 0.85f; dd = 0.85f;
                Body b; b.x = ((float)i + rng.range(0.2f, 0.8f)) / kGX; b.y = ((float)j + rng.range(0.2f, 0.8f)) / kGY; b.d = excess * cellArea() * kDirtT; b.tint = dirtTint[j * kGX + i];
                b.age = 1.f;
                if (dirtN < 0) { dirtN = 0; for (const Body& q : bodies) if (q.d >= 0.4f * q.vol()) ++dirtN; }
                if ((int)bodies.size() < cfg.maxBodies && dirtN < cfg.maxDirtBodies) { b.rot = rng.range(0.f, 6.2832f); b.asp = rng.range(0.8f, 1.3f); b.var = (int)(rng.next() * 4.f) & 3; bodies.push_back(b); ++dirtN; }
                else dd += excess;                                                  // no room for another clod: the cell just holds it (it draws as fully covered)
            }
        }
    }

public:
    // ---------------------------------------------------------------- the wiper
    // The rubber moved over 'sw' (aspect-corrected glass space). Nothing is deleted: matter in the way is moved ahead of the rubber (bodies, film and
    // dirt haze alike), some slips under and stays as a thin smear, and what reaches the edge of the glass piles up there. Water that reaches the bottom
    // edge runs off; dirt and snow stay where they are pushed to.
    void wipe(const Sweep& sw) {
        // ---- bodies
        const float bx0 = std::min(std::min(sw.a.ix, sw.a.ox), std::min(sw.b.ix, sw.b.ox)), bx1 = std::max(std::max(sw.a.ix, sw.a.ox), std::max(sw.b.ix, sw.b.ox));
        const float by0 = std::min(std::min(sw.a.iy, sw.a.oy), std::min(sw.b.iy, sw.b.oy)), by1 = std::max(std::max(sw.a.iy, sw.a.oy), std::max(sw.b.iy, sw.b.oy));
        const float reach = cfg.bladeHalf + std::max(0.05f, cell_);
        const bool box = std::isfinite(bx0) && std::isfinite(bx1) && std::isfinite(by0) && std::isfinite(by1);
        ++sweeps;
        for (Body& b : bodies) {
            if (box) { const float X = b.x * aspect; if (X < bx0 - reach || X > bx1 + reach || b.y < by0 - reach || b.y > by1 + reach) continue; }     // nowhere near the rubber
            float dx = 0.f, dy = 0.f;
            const float r = b.r();
            if (!sw.hit(b.x * aspect, b.y, r + cfg.bladeHalf, dx, dy)) continue;
            const float len = std::hypot(dx, dy), ux = dx / len, uy = dy / len;
            const float vf = b.wetFrac(), size = r / cfg.rStick;
            // How well the rubber takes it along. Nothing under the blade is ever skipped: water goes almost entirely with it (a big pool lets some slip under),
            // wet mud follows well, dry crust is dragged only part of the way and crumbles into a streak behind it.
            const float df = b.vol() > 0.f ? b.d / b.vol() : 0.f;
            float take = 0.97f - 0.20f * sat((size - 1.6f) / 2.f, 0.f, 1.f);
            if (df > 0.5f) take = 0.55f + 0.40f * vf;
            if (take < 0.9f) ++smearedN; else ++pushedN;
            const float len2 = std::hypot(dx, dy), step = take * (len2 + 1.15f * r);       // how far it is carried this step (glass heights)
            const float ox = b.x, oy = b.y;
            moved += b.vol() * take;
            b.x += take * (dx + ux * r * 1.15f) / aspect; b.y += take * (dy + uy * r * 1.15f);      // carried, and rides a little ahead of the rubber
            b.vx = b.vy = 0.f; b.running = false;
            if (b.w > 0.f && size > 0.5f) {                                // a little of the water is left behind as a thin film
                const float left = b.w * 0.015f; b.w -= left; addFilmVolume(b.x - ux * r * 1.5f / aspect, b.y - uy * r * 1.5f, left, 1.5f);
            }
            if (b.d > 0.f && df > 0.15f) {                                 // dirt it drags leaves a streak along the whole way, thinner the further it goes (it never runs out: the clod keeps the rest)
                const float k = cfg.streakWet + (cfg.streakDry - cfg.streakWet) * (1.f - vf);
                const float lose = b.d * (1.f - std::exp(-k * step));
                if (lose > 0.f) {
                    b.d -= lose;
                    const float pathLen = std::hypot((b.x - ox) * aspect, b.y - oy), cellLen = 0.7f * aspect / (float)kGX;
                    const int n = std::max(1, std::min(12, (int)std::ceil(pathLen / cellLen)));
                    for (int q = 0; q < n; ++q) {
                        const float f = ((float)q + 0.5f) / (float)n, px = ox + (b.x - ox) * f, py = oy + (b.y - oy) * f;
                        const int ci = std::max(0, std::min(kGX - 1, (int)(px * kGX))), cj = std::max(0, std::min(kGY - 1, (int)(py * kGY)));
                        if (dirt[cj * kGX + ci] > 0.6f) { b.d += lose / (float)n; continue; }                // the glass is already thick with it here: the clod keeps this share
                        addDirtVolume(px, py, lose / (float)n, b.tint, 1.3f);
                    }
                }
            }
        }
        // keep what was pushed outside the glass at the edge, and let water that reached the bottom edge run off
        for (Body& b : bodies) {
            if (b.y > 1.f) { drained += b.w; b.w = 0.f; b.y = 1.f; }
            b.x = sat(b.x, 0.f, 1.f); b.y = sat(b.y, 0.f, 1.f);
        }
        bodies.erase(std::remove_if(bodies.begin(), bodies.end(), [](const Body& b) { return b.vol() < 1e-13f && b.d < 1e-14f; }), bodies.end());
        idxValid_ = false;                                                 // the list changed: landings scan it directly until the next step rebuilds the grid
        // ---- the grids: matter in a swept cell moves with the blade, a share stays
        wipeGrid(film, nullptr, sw, cfg.filmResidual);
        wipeGrid(dirt, dirtTint, sw, 1.f - cfg.dirtCarry);
        relieve();
    }

private:
    void wipeGrid(float* g, float* tintGrid, const Sweep& sw, float stay) {
        const size_t cells = (size_t)kGX * kGY;
        gridAdd_.assign(cells, 0.f); gridAddT_.assign(tintGrid ? cells : 0, 0.f);
        const float cw = aspect / (float)kGX, ch = 1.f / (float)kGY, cr = 0.5f * std::max(cw, ch) + cfg.bladeHalf;
        // only the cells inside the box around the two blade positions can be under the rubber
        const float bx0 = std::min(std::min(sw.a.ix, sw.a.ox), std::min(sw.b.ix, sw.b.ox)) - cr, bx1 = std::max(std::max(sw.a.ix, sw.a.ox), std::max(sw.b.ix, sw.b.ox)) + cr;
        const float by0 = std::min(std::min(sw.a.iy, sw.a.oy), std::min(sw.b.iy, sw.b.oy)) - cr, by1 = std::max(std::max(sw.a.iy, sw.a.oy), std::max(sw.b.iy, sw.b.oy)) + cr;
        if (!(std::isfinite(bx0) && std::isfinite(bx1) && std::isfinite(by0) && std::isfinite(by1))) return;
        const int i0 = std::max(0, (int)std::floor(bx0 / cw)), i1 = std::min(kGX - 1, (int)std::floor(bx1 / cw)), j0 = std::max(0, (int)std::floor(by0 / ch)), j1 = std::min(kGY - 1, (int)std::floor(by1 / ch));
        for (int j = j0; j <= j1; ++j) for (int i = i0; i <= i1; ++i) {
            float& c = g[j * kGX + i];
            const bool full = c > 1e-6f;
            if (!full && (g != film || swept[j * kGX + i])) continue;       // empty cell: only the film pass still notes that a blade went over it
            float dx = 0.f, dy = 0.f;
            if (!sw.hit(((float)i + 0.5f) * cw, ((float)j + 0.5f) * ch, cr, dx, dy)) continue;
            if (g == film) swept[j * kGX + i] = 1;
            if (!full) continue;
            const float len = std::hypot(dx, dy), ux = dx / len, uy = dy / len;
            const float carry = c * (1.f - stay);
            if (carry <= 0.f) continue;
            // it moves the distance the blade moved plus a cell ahead, so it forms a ridge that travels with the rubber
            const int ti = std::max(0, std::min(kGX - 1, i + (int)std::lround((dx + ux * cw) / cw))), tj = std::max(0, std::min(kGY - 1, j + (int)std::lround((dy + uy * ch) / ch)));
            const float tint = tintGrid ? tintGrid[j * kGX + i] : 0.f;
            c -= carry; moved += carry * cellArea() * (g == film ? kFilmT : kDirtT);
            if (tj >= kGY - 1 && uy > 0.f && g == film) { drained += carry * cellArea() * kFilmT; continue; }       // pushed onto the bottom edge: the water runs off
            gridAdd_[(size_t)tj * kGX + ti] += carry; if (tintGrid) gridAddT_[(size_t)tj * kGX + ti] += carry * tint;
        }
        for (size_t k = 0; k < cells; ++k) {
            if (gridAdd_[k] <= 0.f) continue;
            if (tintGrid && gridAdd_[k] > g[k]) tintGrid[k] = gridAddT_[k] / gridAdd_[k];                     // the larger share decides the colour
            g[k] += gridAdd_[k];
        }
    }
};

// How a dirt body is drawn. Every clod used to come out as one of four round blobs of the same colour and opacity: the shape it was thrown as was
// thrown away on landing. Now the picture it was thrown as is kept (clods, loose clumps, speckle), its stretch comes from the body, wet mud is darker
// and glossier than dry crust, and small splashes are thinner than big clods.
struct MudLook { int variant; float shade, stretch, fade; };
inline MudLook mudLook(const Body& b) {
    const float v = b.vol(), r = std::cbrt(std::max(0.f, v)), wet = b.wetFrac();
    MudLook m;
    m.variant = (b.look >= 0 && b.look <= 7) ? b.look : (b.var & 3);
    const float per = 0.90f + 0.045f * (float)(b.var & 3) + 0.05f * std::fmod(std::fabs(b.rot), 1.f);     // a fixed difference from clod to clod
    m.shade = sat(per * (1.12f - 0.34f * wet), 0.6f, 1.2f);                                              // wet mud is darker, dry crust paler
    m.stretch = (m.variant == 4) ? 1.f : sat(b.asp, 0.8f, 1.3f);                                           // a smear keeps its own long shape
    m.fade = sat(0.62f + 0.38f * r / 0.02f, 0.62f, 1.f);                                                  // a small splash is thinner than a clod
    return m;
}

// Follows one blade across frames: the pose from the game's wiper stroke and the blade's geometry, turned into what it swept since the last frame.
struct BladeTracker {
    wsr::Blade blade; wsr::WiperRaw raw; float lastPhase = 0.f; Seg lastSeg{0, 0, 0, 0}; bool have = false;
    // 'phase' 0..1 along the stroke (from wsr::strokePhase), or use the overload with the raw numbers.
    void update(Glass& g, float phase) {
        const float ph = clamp01(phase);
        const Seg now = wsr::bladeSeg(blade, ph, g.aspect);
        if (!have) { have = true; lastPhase = ph; lastSeg = now; return; }
        if (std::fabs(ph - lastPhase) > 0.5f) { lastPhase = ph; lastSeg = now; return; }              // a jump (stage restart), not a stroke
        if (std::fabs(ph - lastPhase) > 1e-5f) {
            const int steps = std::max(1, (int)std::ceil(std::fabs(ph - lastPhase) / 0.04f));          // a fast wiper moves many degrees per frame: split the move
            Seg prev = lastSeg;
            for (int k = 1; k <= steps; ++k) { const Seg s = wsr::bladeSeg(blade, lastPhase + (ph - lastPhase) * (float)k / (float)steps, g.aspect); g.wipe(Sweep{prev, s}); prev = s; }
        }
        lastPhase = ph; lastSeg = now;
    }
    void update(Glass& g, const wsr::WiperRaw& w) { raw = w; if (!wsr::plausible(w)) { have = false; return; } update(g, wsr::strokePhase(w)); }
};

}  // namespace wsg
}  // namespace cam
}  // namespace ffx
