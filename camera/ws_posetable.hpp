// Where the rubber of a wiper blade is at every point of its stroke, learned while the real blade can be seen and played back when it cannot.
// No Windows, no Direct3D: unit-tested (tests/ws_posetable_test.cpp).
//
// Why: the glass is wiped by the area the rubber sweeps between two frames. That needs the blade's position every frame. The plugin gets it by finding the
// blade's mesh among the game's draw calls, which takes a while after every start (and fails for some cars). The game's own wiper object, though, gives the
// stroke phase (0 parked .. 1 top) from the first frame. rFactor 2 solves the same problem with arc masks and hand-set sync points that tie the wiper's
// animation to the mask; this learns those sync points itself. While the mesh is followed, each frame's rubber position is filed under the stroke phase
// (separately for the way out and the way back, they are not always the same). Afterwards the rubber's position for any phase comes from the table,
// so the glass is still wiped along the real arc when the blade is not found, was lost, or the plugin has just started (the table is kept per car in a file).
//
// Positions are stored as fractions of the viewport (x / W, y / H) so a table learned at one resolution is right at another with the same picture.
#pragma once
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>

namespace ffx {
namespace cam {
namespace wsr {

struct PoseSeg { float ix, iy, ox, oy; };                 // the rubber, inner end to outer end, as fractions of the viewport

class PoseTable {
public:
    static constexpr int kBins = 64;
    static constexpr float kReadyFill = 0.6f;              // share of the bins of each direction that must have been seen
    void reset() { *this = PoseTable(); }

    // The phase (0..1) of the stroke and which way it is going (0 out, 1 back). Bad numbers are ignored.
    void observe(int dir, float phase, const PoseSeg& s) {
        if (dir < 0 || dir > 1 || !std::isfinite(phase) || !finite(s)) return;
        const int b = bin(phase); const float ph = phase < 0.f ? 0.f : (phase > 1.f ? 1.f : phase);
        Bin& x = bins_[dir][b];
        if (x.n == 0) { x.s = s; x.ph = ph; x.n = 1; return; }
        const float a = 1.f / (float)std::min(x.n + 1, 6);  // the first few sightings average, then the newest ones count a little more
        x.ph += (ph - x.ph) * a;                             // a bin remembers the phase it was really seen at, not just its slot
        x.s = {x.s.ix + (s.ix - x.s.ix) * a, x.s.iy + (s.iy - x.s.iy) * a, x.s.ox + (s.ox - x.s.ox) * a, x.s.oy + (s.oy - x.s.oy) * a};
        if (x.n < 255) ++x.n;
    }
    float fill(int dir) const {
        if (dir < 0 || dir > 1) return 0.f;
        int n = 0; for (const Bin& b : bins_[dir]) n += b.n > 0 ? 1 : 0;
        return (float)n / (float)kBins;
    }
    bool ready() const { return fill(0) >= kReadyFill && fill(1) >= kReadyFill; }
    // The rubber at this phase, interpolated between the nearest bins that have been seen. False when that direction has nothing yet.
    bool at(int dir, float phase, PoseSeg& out) const {
        if (dir < 0 || dir > 1 || !std::isfinite(phase)) return false;
        const float p = phase < 0.f ? 0.f : (phase > 1.f ? 1.f : phase);
        const Bin* L = nullptr; const Bin* H = nullptr;      // the nearest sighting at or before this phase, and the nearest after it
        for (const Bin& b : bins_[dir]) {
            if (b.n == 0) continue;
            if (b.ph <= p) { if (!L || b.ph > L->ph) L = &b; }
            else if (!H || b.ph < H->ph) H = &b;
        }
        if (!L && !H) return false;
        if (!L) { out = H->s; return true; }
        if (!H) { out = L->s; return true; }
        const float t = H->ph > L->ph ? std::max(0.f, std::min(1.f, (p - L->ph) / (H->ph - L->ph))) : 0.f;
        out = {L->s.ix + (H->s.ix - L->s.ix) * t, L->s.iy + (H->s.iy - L->s.iy) * t, L->s.ox + (H->s.ox - L->s.ox) * t, L->s.oy + (H->s.oy - L->s.oy) * t};
        return true;
    }
    // Text for the file: one line per seen bin, "key|dir|bin|ix|iy|ox|oy". The key is the car (any '|' or line break in it is replaced).
    std::string save(const std::string& key, int blade) const {
        std::string out; const std::string k = clean(key); char b[160];
        for (int d = 0; d < 2; ++d) for (int i = 0; i < kBins; ++i) if (bins_[d][i].n > 0) {
            const PoseSeg& s = bins_[d][i].s;
            snprintf(b, sizeof(b), "%d|%d|%d|%d|%.5f|%.5f|%.5f|%.5f|%.5f\n", blade, d, i, (int)bins_[d][i].n, (double)bins_[d][i].ph, (double)s.ix, (double)s.iy, (double)s.ox, (double)s.oy);
            out += k; out += '|'; out += b;
        }
        return out;
    }
    // Reads the lines of `text` that belong to this car and blade. Returns how many bins it took. Anything that does not parse is skipped.
    int load(const std::string& text, const std::string& key, int blade) {
        const std::string k = clean(key) + "|"; int taken = 0; size_t p = 0;
        while (p < text.size()) {
            size_t q = text.find('\n', p); if (q == std::string::npos) q = text.size();
            const std::string line = text.substr(p, q - p); p = q + 1;
            if (line.compare(0, k.size(), k) != 0) continue;
            int bl, d, i, n; float ph, a, b, c, e;
            if (std::sscanf(line.c_str() + k.size(), "%d|%d|%d|%d|%f|%f|%f|%f|%f", &bl, &d, &i, &n, &ph, &a, &b, &c, &e) != 9) continue;
            if (bl != blade || d < 0 || d > 1 || i < 0 || i >= kBins || n < 1 || !(ph >= 0.f && ph <= 1.f) || !finite(PoseSeg{a, b, c, e})) continue;
            bins_[d][i].s = {a, b, c, e}; bins_[d][i].ph = ph; bins_[d][i].n = (unsigned char)std::min(n, 255); ++taken;
        }
        return taken;
    }
    // The same text with this car's lines removed (before the new ones are appended).
    static std::string without(const std::string& text, const std::string& key) {
        const std::string k = clean(key) + "|"; std::string out; size_t p = 0;
        while (p < text.size()) {
            size_t q = text.find('\n', p); const bool last = q == std::string::npos; if (last) q = text.size();
            const std::string line = text.substr(p, q - p); p = q + 1;
            if (line.empty() || line.compare(0, k.size(), k) == 0) continue;
            out += line; out += '\n';
        }
        return out;
    }
    static int phaseDir(float prev, float cur, int last) { return cur > prev + 1e-4f ? 0 : (cur < prev - 1e-4f ? 1 : last); }   // 0 = going out (phase rising)

private:
    struct Bin { PoseSeg s{0, 0, 0, 0}; float ph = 0.f; unsigned char n = 0; };
    Bin bins_[2][kBins];
    static int bin(float phase) { const float p = phase < 0.f ? 0.f : (phase > 1.f ? 1.f : phase); return std::min(kBins - 1, (int)(p * (float)kBins)); }
    static bool finite(const PoseSeg& s) { return std::isfinite(s.ix) && std::isfinite(s.iy) && std::isfinite(s.ox) && std::isfinite(s.oy); }
    static std::string clean(std::string k) { for (char& c : k) if (c == '|' || c == '\n' || c == '\r') c = '_'; return k; }
};

}  // namespace wsr
}  // namespace cam
}  // namespace ffx
