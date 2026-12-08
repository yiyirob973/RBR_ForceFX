// The inside of the car, as far as the plugin's own sounds go. Pure logic, no Windows or audio access, tested in audio/tests/cabin_test.cpp.
//
// Nothing here is a setting you switch: when the camera is inside the car the sounds are heard through the cabin (muffled, boomy, with
// short reflections); in a view outside the car that goes away, and in between the cabin changes continuously. The camera view is read from the game; a view the plugin cannot read counts
// as inside, because the cockpit is where this is mostly played.
#pragma once
#include <algorithm>
#include <cmath>

namespace ffx {
namespace cabin {

// How a cabin changes the plugin's own sounds (tyres, road, stones, impacts, water; the engine is the game's). The numbers come from the
// vibro-acoustics report on exterior-to-interior sound transmission; see cabin_dsp.hpp for how each one is used.
//   - Airborne path: tyre and road noise comes in through the panels and glass. The mass law takes about 6 dB per octave off it above
//     150 Hz (two one-pole low-passes approximate the slope), the glass and panel coincidence frequency lets a band through again (a
//     peak), and the cabin is narrower than the outside world (the side signal is reduced).
//   - Structure-borne path: the low end below about 250 Hz comes through the chassis and the cabin's own air modes (71, 118, 138 and
//     149 Hz for a cabin of 2.4 x 1.45 x 1.15 m) ring it up: boomy.
//   - Reflections: short early reflections (1 to 14 ms) and a small feedback delay network, whose decay time says how bare the cabin is.
//   - Debris: a stone hits the structure and rings it (a bank of high-Q resonances), with the bending-wave chirp (the bright click
//     arrives before the low thump), and sends more into the reflections than the airborne sound does.
struct Profile {
    double airLp1Hz, airLp2Hz;      // the two one-pole low-passes of the airborne path
    double coincidenceHz, coincidenceDb, coincidenceQ;
    double sideKeep;                // how much of the side (width) signal is kept inside: 1 = as wide as outside
    double modeDb, modeQ;           // the cabin air modes' boost and their sharpness
    double erDampHz;                // how bright the early reflections stay (glass: up to 8 kHz, upholstery: 1.5 to 2.5 kHz)
    double t60;                     // reverb decay, seconds
    double debrisQ;                 // how long a stone rings the structure (higher = a ringing ping, lower = a damped thud)
};
// A stripped motorsport shell (bare steel / carbon, Lexan, no carpet): the cabin of a rally car.
constexpr Profile Race() { return Profile{650.0, 2600.0, 3800.0, 8.0, 5.0, 0.5, 9.0, 8.0, 9000.0, 0.19, 70.0}; }

constexpr double kModeHz[4] = {71.0, 118.0, 138.0, 149.0};      // the cabin's air modes: (1,0,0), (0,1,0), (1,1,0), (0,0,1)
constexpr double kStructureLowpassHz = 230.0;                    // the structure-borne path: 24 dB per octave

// Stones and impacts. The structure's resonances that a stone rings (a few of the plate and panel modes of floorpan and wheel arch), the
// first-order all-pass stages whose group delay makes the bright click arrive before the low thump (1.5 to 3 ms apart), how strongly each
// resonance rings, and how much of that ring is added to the hit.
constexpr double kModalHz[12] = {310.0, 520.0, 760.0, 1130.0, 1480.0, 1960.0, 2450.0, 3100.0, 3800.0, 4700.0, 5900.0, 7400.0};
constexpr double kDispersionHz[6] = {800.0, 900.0, 1000.0, 1300.0, 1600.0, 2000.0};
constexpr double kModalKappa = 0.25;     // the level one resonance reaches on noise, against the noise itself
constexpr double kModalMix = 0.2;        // the ring added to the hit: about a quarter of the hit's own energy, so the hit stays what it is
constexpr double kDebrisSend = 2.0;      // what a stone sends into the reflections against the airborne sound: +6 dB
constexpr double kDirectGainDb = 1.0;                            // the hit itself, inside the car (the calibration is in cabin_test.cpp)
constexpr double kDirectShelfDb = 1.0;                           // the low end of a hit, on average (it varies from hit to hit)
constexpr double kDirectRoom = 0.5;                              // how much of the reflections a hit gets back

// Where on the car a stone lands. The place decides the tone of the hit, not only where it comes from: a wheel arch is a thin plastic and
// steel shell right beside the driver (a bright, short tick), the floor is thick, undersealed and heavy (a dull thud), a sill or door is a
// big thin panel (a mid ping that rings), the boot and rear bumper are far away and boxy (a muffled knock), and glass is hard and tiny
// (a sharp tink). The farther away, the longer the sound has travelled through the structure: duller, and with more of the bending-wave chirp.
enum class Place { Any, Arch, Floor, Sill, Rear, Glass };
struct Spot {
    Place place = Place::Any;    // Any: nothing is known, the hit is tuned at random as before
    float distance = 0.3f;       // 0 = at the driver's elbow, 1 = the far end of the car
};

// A stone thrown by tyre `wheel` (0 FL, 1 FR, 2 RL, 3 RR) lands somewhere on the car. r1 picks the place, r2 and r3 (all 0..1) jitter it.
// pan is -1 (left) .. 1 (right), gain a level scale for how far and how thick the thing it hit is, itdMs the extra delay of the far ear
// (positive: the right ear hears it later). Pure function, tested in cabin_test.cpp.
struct StonePick { Spot spot; float pan = 0.0f, gain = 1.0f, itdMs = 0.0f; };
// size (0..1, 0.5 = no preference): grit pings off the arch and the glass, a big stone thumps the floor and the sills.
inline StonePick PickStoneSpot(int wheel, double r1, double r2, double r3, double size = 0.5) {
    wheel = wheel < 0 ? 0 : (wheel > 3 ? 3 : wheel);
    const bool front = wheel < 2; const double side = (wheel % 2 == 0) ? -1.0 : 1.0;
    // the chance of each place, summing to 1: Arch, Floor, Sill, Rear, Glass
    double p[5] = {front ? 0.40 : 0.34, front ? 0.28 : 0.24, front ? 0.12 : 0.10, front ? 0.14 : 0.28, front ? 0.06 : 0.04};
    {
        const double s = (size < 0.0 ? 0.0 : (size > 1.0 ? 1.0 : size)) - 0.5;          // -0.5 .. 0.5
        p[0] *= 1.0 - 0.8 * s; p[1] *= 1.0 + 1.2 * s; p[2] *= 1.0 + 1.0 * s; p[4] *= std::max(0.0, 1.0 - 1.6 * s);
        const double sum = p[0] + p[1] + p[2] + p[3] + p[4];
        for (double& x : p) x /= sum;
    }
    int k = 0; double acc = p[0]; while (k < 4 && r1 > acc) acc += p[++k];
    StonePick o; const double j = r2 - 0.5;                                          // -0.5 .. 0.5
    switch (k) {
        case 0: o.spot = {Place::Arch, (float)(front ? 0.15 + 0.15 * r3 : 0.30 + 0.20 * r3)};  o.pan = (float)(side * (front ? 0.70 : 0.50) + 0.15 * j); o.gain = 1.00f; break;
        case 1: o.spot = {Place::Floor, (float)(0.30 + 0.30 * r3)};                              o.pan = (float)(side * 0.15 + 0.20 * j);                    o.gain = 0.90f; break;
        case 2: o.spot = {Place::Sill, (float)(0.35 + 0.20 * r3)};                               o.pan = (float)(side * 0.85 + 0.10 * j);                    o.gain = 0.80f; break;
        case 3: o.spot = {Place::Rear, (float)(0.70 + 0.25 * r3)};                               o.pan = (float)(side * 0.20 + 0.30 * j);                    o.gain = 0.65f; break;
        default: o.spot = {Place::Glass, (float)(0.35 + 0.20 * r3)};                             o.pan = (float)(0.25 * j);                                  o.gain = 0.60f; break;
    }
    o.pan = o.pan < -1.0f ? -1.0f : (o.pan > 1.0f ? 1.0f : o.pan);
    o.gain *= 1.0f - 0.35f * o.spot.distance;
    o.itdMs = -0.55f * o.pan;                                                         // a sound on the right reaches the left ear later: about 0.6 ms at the extreme, a head's width
    return o;
}

// The camera types the game reports (read from its memory) that are inside the car. The cockpit family is 3 to 6 (5 is the interior view).
constexpr int kTypeLo = 3, kTypeHi = 6;

// -1 = the camera type is not known, 0 = outside the car, 1 = inside.
inline int ViewOf(int cameraType, int lo, int hi) {
    if (cameraType < 0) return -1;
    return cameraType >= lo && cameraType <= hi ? 1 : 0;
}

namespace detail {
inline float c01(float v) { return !(v > 0.0f) ? 0.0f : (v > 1.0f ? 1.0f : v); }          // NaN comes out as 0
}  // namespace detail

// How inside the car the listener is, 0..1: it moves between the two over a fraction of a second, so a camera switch is a transition and
// not a click. A view that is not known counts as inside.
class Inside {
public:
    float Step(int view, double dt) {
        const float target = view == 0 ? 0.0f : 1.0f;
        const float d = (float)(std::isfinite(dt) && dt > 0.0 ? std::min(dt, 0.1) : 0.01);
        const float tau = target > a_ ? 0.25f : 0.35f;
        a_ += (target - a_) * (1.0f - std::exp(-d / tau));
        a_ = detail::c01(a_);
        return a_;
    }
    float Value() const { return a_; }
    void Set(float a) { a_ = detail::c01(a); }
private:
    float a_ = 1.0f;
};

}  // namespace cabin
}  // namespace ffx
