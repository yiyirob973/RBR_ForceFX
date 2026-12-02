// Dynamic audio: WAV loading, sound bank, mixer and the sink that connects the controller to it.
// Portable (no Windows APIs); the waveOut device lives in waveout.hpp.
#pragma once
#include <atomic>
#include <cctype>
#include <cmath>
#include <cstdint>
#include <algorithm>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <map>
#include <memory>
#include <mutex>
#include <random>
#include <string>
#include <vector>
#include "core.hpp"
#include "cabin.hpp"
#include "cabin_dsp.hpp"

namespace ffx {


// Loads a WAV (PCM 8/16/24/32-bit or float32, any channel count, any rate) as mono float at `rate`.
inline bool loadWav(const std::string& path, int rate, std::vector<float>& out, std::string& err) {
    std::ifstream f(path, std::ios::binary);
    if (!f) { err = "cannot open"; return false; }
    std::vector<uint8_t> d((std::istreambuf_iterator<char>(f)), std::istreambuf_iterator<char>());
    auto u16 = [&](size_t o) { return (uint32_t)(d[o] | (d[o + 1] << 8)); };
    auto u32 = [&](size_t o) { return (uint32_t)(d[o] | (d[o + 1] << 8) | (d[o + 2] << 16) | ((uint32_t)d[o + 3] << 24)); };
    if (d.size() < 44 || std::memcmp(d.data(), "RIFF", 4) || std::memcmp(d.data() + 8, "WAVE", 4)) { err = "not a RIFF/WAVE file"; return false; }

    uint32_t tag = 0, channels = 0, srate = 0, bits = 0;
    size_t dataOff = 0, dataLen = 0;
    size_t p = 12;
    while (p + 8 <= d.size()) {
        uint32_t sz = u32(p + 4);
        size_t body = p + 8;
        if (!std::memcmp(d.data() + p, "fmt ", 4) && body + 16 <= d.size()) {
            tag = u16(body); channels = u16(body + 2); srate = u32(body + 4); bits = u16(body + 14);
            if (tag == 0xFFFE && sz >= 26 && body + 26 <= d.size()) tag = u16(body + 24);
        } else if (!std::memcmp(d.data() + p, "data", 4)) {
            dataOff = body; dataLen = std::min<size_t>(sz, d.size() - body);
        }
        p = body + sz + (sz & 1);
    }
    if (!channels || !srate || !dataOff) { err = "missing fmt or data chunk"; return false; }
    bool isFloat = tag == 3;
    if (!(tag == 1 || tag == 3) || (isFloat && bits != 32) || (!isFloat && bits != 8 && bits != 16 && bits != 24 && bits != 32)) {
        err = "unsupported format (use PCM 8/16/24/32-bit or float32)"; return false;
    }
    size_t bps = bits / 8, frames = dataLen / (bps * channels);
    std::vector<float> mono(frames);
    for (size_t i = 0; i < frames; ++i) {
        double acc = 0;
        for (uint32_t c = 0; c < channels; ++c) {
            const uint8_t* s = d.data() + dataOff + (i * channels + c) * bps;
            double v;
            if (isFloat) { float x; std::memcpy(&x, s, 4); v = x; }
            else if (bits == 8) v = (s[0] - 128) / 128.0;
            else if (bits == 16) v = (int16_t)(s[0] | (s[1] << 8)) / 32768.0;
            else if (bits == 24) v = ((int32_t)((s[0] << 8) | (s[1] << 16) | ((uint32_t)s[2] << 24)) >> 8) / 8388608.0;
            else v = (int32_t)(s[0] | (s[1] << 8) | (s[2] << 16) | ((uint32_t)s[3] << 24)) / 2147483648.0;
            acc += v;
        }
        mono[i] = (float)(acc / channels);
    }
    if ((int)srate == rate || frames < 2) { out = std::move(mono); return true; }
    double step = (double)srate / rate;
    size_t n = (size_t)(frames / step);
    out.resize(n);
    for (size_t i = 0; i < n; ++i) {
        double pos = i * step; size_t i0 = (size_t)pos, i1 = std::min(i0 + 1, frames - 1);
        out[i] = (float)(mono[i0] + (mono[i1] - mono[i0]) * (pos - i0));
    }
    return true;
}

// Every .wav under a folder. "gravel_loop_3.wav" -> key "gravel_loop" (the _N suffix is optional).
// Makes a loop wrap without a click or dip: the last `fade` frames are blended into the start (equal power) and dropped.
inline void makeSeamless(std::vector<float>& d, double seconds = 0.12) {
    size_t k = (size_t)(seconds * kSampleRate);
    if (d.size() < 4 * k || k < 16) return;
    size_t n = d.size() - k;
    for (size_t i = 0; i < k; ++i) {
        double t = (double)i / (double)k;
        d[i] = (float)(d[i] * std::sqrt(t) + d[n + i] * std::sqrt(1.0 - t));
    }
    d.resize(n);
}
inline bool isLoopKey(const std::string& key) {
    auto ends = [&](const char* suf) { size_t l = std::strlen(suf); return key.size() >= l && key.compare(key.size() - l, l, suf) == 0; };
    return ends("_loop") || ends("_slide") || ends("_squeal") || ends("_rumble");
}

// Source files differ wildly in level (RBR's tarmac skid is several times louder than its gravel skid). Bring every file
// to a common loudness at load so the mix is decided by the telemetry, not by how each file happened to be mastered.
inline void normalizeLoudness(std::vector<float>& d, double targetRms, double maxPeak = 0.95) {
    if (d.empty()) return;
    double sum = 0, pk = 0;
    for (float x : d) { sum += (double)x * x; pk = std::max(pk, (double)std::fabs(x)); }
    double rms = std::sqrt(sum / (double)d.size());
    if (rms < 1e-6 || pk < 1e-6) return;
    double g = std::min(targetRms / rms, maxPeak / pk);
    for (float& x : d) x = (float)(x * g);
}
inline double targetRmsFor(const std::string& key) {
    auto ends = [&](const char* suf) { size_t l = std::strlen(suf); return key.size() >= l && key.compare(key.size() - l, l, suf) == 0; };
    return (ends("_squeal") || ends("_slide")) ? 0.24 : 0.30;
}

// The splash is a long, noisy burst: set by its peak it would carry many times the energy of a short stone or impact click, so splash sounds
// (made here or loaded from the sounds folder) are brought to a common RMS instead, with a peak limit.
inline bool isSplashKey(const std::string& key) { return key == "water_splash" || key == "debris_splash"; }
constexpr double kSplashRms = 0.085;
constexpr double kSplashPeak = 0.7;

// Character of a sound by its name: wet, muddy, watery, snowy or icy sounds are deep and dull; dry stones, gravel,
// rubble and dirt are bright and crisp; tarmac is neutral. Returns -1 .. +1.
inline float toneOfName(std::string n) {
    for (char& c : n) c = (char)std::tolower((unsigned char)c);
    auto has = [&](const char* k) { return n.find(k) != std::string::npos; };
    if (has("wet") || has("mud") || has("water") || has("puddle") || has("slush") || has("snow") || has("ice")) return -0.8f;
    if (has("gravel") || has("stone") || has("rubble") || has("rock") || has("pebble") || has("dirt") || has("sand") || has("rough")) return 0.7f;
    if (has("grass") || has("leaf") || has("forest")) return 0.15f;
    return 0.0f;
}

class SoundBank {
public:
    using Variants = std::vector<std::vector<float>>;
    std::vector<std::string> errors;
    int fileCount = 0;
    bool normalize = true;   // NormalizeSounds in the ini

    void load(const std::string& folder, int rate = kSampleRate) {
        namespace fs = std::filesystem;
        std::error_code ec;
        if (folder.empty() || !fs::is_directory(folder, ec)) { errors.push_back("Sounds folder not found: " + folder); return; }
        for (auto it = fs::recursive_directory_iterator(folder, ec); !ec && it != fs::recursive_directory_iterator(); it.increment(ec)) {
            if (!it->is_regular_file()) continue;
            std::string ext = it->path().extension().string();
            for (char& c : ext) c = (char)std::tolower((unsigned char)c);
            if (ext != ".wav") continue;
            std::vector<float> data; std::string err;
            if (!loadWav(it->path().string(), rate, data, err)) { errors.push_back(it->path().filename().string() + ": " + err); continue; }
            std::string key = keyFor(it->path().stem().string());
            if (isLoopKey(key)) makeSeamless(data);
            if (normalize) { if (isLoopKey(key)) normalizeLoudness(data, targetRmsFor(key)); else if (isSplashKey(key)) normalizeLoudness(data, kSplashRms, kSplashPeak); else normalizeLoudness(data, 1e9, 0.6); }   // loops to a common RMS, one-shots to a common peak
            map_[key].push_back(std::move(data));
            ++fileCount;
        }
    }
    const Variants* get(const std::string& key) const {
        auto it = map_.find(lower(key));
        return it == map_.end() ? nullptr : &it->second;
    }
    // Adds a sound made in code (see water_sounds.hpp) under the key a file of that name would have.
    void add(const std::string& key, std::vector<float> data) { map_[lower(key)].push_back(std::move(data)); }
    static std::string keyFor(const std::string& stem) {
        std::string s = lower(stem);
        size_t u = s.find_last_of('_');
        if (u != std::string::npos && u + 1 < s.size() && s.find_first_not_of("0123456789", u + 1) == std::string::npos) s.resize(u);
        return s;
    }
private:
    static std::string lower(std::string s) { for (char& c : s) c = (char)std::tolower((unsigned char)c); return s; }
    std::map<std::string, Variants> map_;
};

struct LoopVoice {
    const SoundBank::Variants* variants = nullptr;
    int variant = 0;
    double pos = 0;
    float curL = 0, curR = 0, rateCur = 1.0f, toneCur = 0.0f, lpState = 0.0f;
    std::atomic<float> toneSet{0.0f}, toneDyn{0.0f};   // the set's own character + the live telemetry tone
    std::atomic<float> tgtL{0}, tgtR{0}, rate{1.f};
};

// Real-time stereo mixer. Targets are written from the telemetry thread; the audio thread ramps
// toward them inside each buffer to avoid clicks. One-shots overlap freely.
class Mixer {
public:
    std::atomic<float> master{0.8f};   // drive into the soft limiter (changes the mix character when pushed)
    std::atomic<float> total{1.0f};    // final output gain after the limiter; the result is hard-clipped to +-1
    CabinFilter cabin;   // configure() before the audio thread starts

    LoopVoice* addVoice(const SoundBank::Variants* v) {
        voices_.emplace_back(new LoopVoice());
        voices_.back()->variants = v;
        return voices_.back().get();
    }
    // spot: where on the car the hit lands (cabin::Spot), which tunes how it rings; itdMs: the far ear hears it this much later (positive: the
    // right ear), the cue that puts the hit to one side, besides the level difference.
    // shape (optional): play a slice of the sample, shaped (see stones::ShotShape); null = the whole sample as it is.
    // airborne: the sound reaches the cabin through the air like the tyre noise (muffled by the cabin, see read()), not as a hit on the structure.
    void playOneShot(const std::vector<float>* data, float gl, float gr, float rate, const cabin::Spot& spot = cabin::Spot(), float itdMs = 0.0f, const stones::ShotShape* shape = nullptr, bool airborne = false) {
        if (!data || data->size() < 2) return;
        if (!std::isfinite(gl) || !std::isfinite(gr) || !std::isfinite(rate)) return;   // a NaN here would poison the cabin filters for good
        rate = std::min(8.0f, std::max(0.05f, rate));
        if (!std::isfinite(itdMs)) itdMs = 0.0f;
        itdMs = std::min(1.0f, std::max(-1.0f, itdMs));
        std::lock_guard<std::mutex> lock(mu_);
        if (shots_.size() >= 32) shots_.erase(shots_.begin());
        Shot sh{}; sh.airborne = airborne; sh.data = data; sh.pos = 0.0; sh.gl = gl; sh.gr = gr; sh.rate = rate; sh.spot = spot; sh.delayL = itdMs < 0.0f ? -itdMs * 0.001f * kSampleRate : 0.0f; sh.delayR = itdMs > 0.0f ? itdMs * 0.001f * kSampleRate : 0.0f;
        const double last = (double)data->size() - 1.0;
        sh.lo = 0.0; sh.hi = last;
        if (shape) {
            sh.lo = std::isfinite(shape->lo) ? std::min(last, std::max(0.0, shape->lo)) : 0.0;
            sh.hi = (std::isfinite(shape->hi) && shape->hi >= 0.0) ? std::min(last, shape->hi) : last;
            if (sh.hi <= sh.lo + 1.0) { sh.lo = 0.0; sh.hi = last; }
            sh.dir = shape->reverse ? -1 : 1;
            sh.fadeIn = std::isfinite(shape->fadeIn) ? std::max(0.0, shape->fadeIn) : 0.0; sh.fadeOut = std::isfinite(shape->fadeOut) ? std::max(0.0, shape->fadeOut) : 0.0;
            if (std::isfinite(shape->lpHz) && shape->lpHz > 200.0f && shape->lpHz < 0.45f * kSampleRate) sh.lpA = 1.0f - std::exp(-2.0f * 3.14159265f * shape->lpHz / kSampleRate);
        }
        sh.pos = sh.dir > 0 ? sh.lo : sh.hi;
        shots_.push_back(sh);
    }
    size_t activeShots() { std::lock_guard<std::mutex> lock(mu_); return shots_.size(); }

    // Diagnostics for the debug log: loudest output sample since the last call, and the summed loop target gains.
    float takePeak() { return peak_.exchange(0.0f); }
    float targetSum() const {
        float t = 0;
        for (const auto& v : voices_) if (v->variants && !v->variants->empty()) t += v->tgtL.load() + v->tgtR.load();
        return t;
    }

    // Interleaved stereo float, `frames` frames.
    void read(float* out, int frames) {
        std::fill(out, out + 2 * (size_t)frames, 0.0f);
        for (auto& v : voices_) mixLoop(*v, out, frames);
        for (int i = 0; i < 2 * frames; ++i) if (!std::isfinite(out[i])) out[i] = 0.0f;   // the cabin filters keep whatever they are fed
        mixShots(out, frames, true);                      // water splashes also come through the air, so they go in with the tyre noise
        cabin.process(out, frames);                       // the tyre noise reaches the cabin through the air: muffled
        mixShots(out, frames, false);                            // stones, impacts, crashes hit the structure: each hit rings the cabin in its own way
        float m = master.load(), t = total.load();
        float pk = 0.0f;
        if (!std::isfinite(m)) m = 0.8f;
        if (!std::isfinite(t)) t = 1.0f;
        for (int i = 0; i < 2 * frames; ++i) {
            const float x = std::isfinite(out[i]) ? out[i] : 0.0f;       // std::min(1, NaN) is 1: a full-scale click
            out[i] = std::max(-1.0f, std::min(1.0f, std::tanh(x * m) * t)); pk = std::max(pk, std::fabs(out[i]));
        }
        float old = peak_.load();
        while (pk > old && !peak_.compare_exchange_weak(old, pk)) {}
    }

private:
    struct Shot {
        const std::vector<float>* data = nullptr; double pos = 0.0; float gl = 0.0f, gr = 0.0f, rate = 1.0f; int lane = -1; cabin::Spot spot; float delayL = 0.0f, delayR = 0.0f;
        double lo = 0.0, hi = 0.0, fadeIn = 0.0, fadeOut = 0.0; int dir = 1;   // the slice that plays, which way, and its fades (source frames)
        float lpA = 1.0f, lpL = 0.0f, lpR = 0.0f;                               // the low-pass for soft ground (lpA = 1: none)
        bool airborne = false;                                                  // mixed in with the tyre noise, before the cabin's airborne path
    };
    std::vector<std::unique_ptr<LoopVoice>> voices_;
    std::vector<Shot> shots_;
    std::vector<float> lane_[CabinFilter::kLanes];               // the hits of this buffer, one lane for each so each rings the cabin its own way
    std::mutex mu_;
    std::atomic<float> peak_{0.0f};
    std::mt19937 rng_{777};

    // Gain and pitch are smoothed per sample (fast attack, slower release), so the noisy telemetry never turns into
    // flutter or a robotic stutter; a real tyre's sound swells and fades smoothly.
    void mixLoop(LoopVoice& v, float* out, int frames) {
        if (!v.variants || v.variants->empty()) return;
        float tl = v.tgtL.load(), tr = v.tgtR.load();
        if (!std::isfinite(tl)) tl = 0.0f;
        if (!std::isfinite(tr)) tr = 0.0f;
        bool silentNow = v.curL < 1e-4f && v.curR < 1e-4f;
        if (silentNow && tl < 1e-4f && tr < 1e-4f) { v.curL = v.curR = 0; return; }
        if (silentNow) {   // fading in from silence: new random variant and start point
            v.variant = (int)(rng_() % v.variants->size());
            v.pos = (rng_() / (double)rng_.max()) * (*v.variants)[v.variant].size();
            v.rateCur = v.rate.load();
        }
        const std::vector<float>& data = (*v.variants)[v.variant];
        size_t n = data.size();
        if (n < 2) return;
        static const float aUp = 1.0f - std::exp(-1.0f / (0.020f * kSampleRate));     // 20 ms attack
        static const float aDown = 1.0f - std::exp(-1.0f / (0.110f * kSampleRate));   // 110 ms release
        static const float aRate = 1.0f - std::exp(-1.0f / (0.200f * kSampleRate));   // 200 ms pitch glide
        static const float aTone = 1.0f - std::exp(-1.0f / (0.300f * kSampleRate));   // 300 ms tone glide
        static const float aXover = 1.0f - std::exp(-2.0f * 3.14159265f * 1100.0f / kSampleRate);   // 1.1 kHz crossover
        float toneT = std::min(1.0f, std::max(-1.0f, v.toneSet.load() + v.toneDyn.load()));
        float tc = v.toneCur, lps = v.lpState;
        double pos = v.pos; float rateT = v.rate.load();
        if (!std::isfinite(rateT)) rateT = 1.0f;
        float cl = v.curL, cr = v.curR, rc = v.rateCur;
        for (int i = 0; i < frames; ++i) {
            size_t i0 = (size_t)pos, i1 = i0 + 1 >= n ? 0 : i0 + 1;
            float s = data[i0] + (data[i1] - data[i0]) * (float)(pos - i0);
            tc += (toneT - tc) * aTone;
            lps += (s - lps) * aXover;                       // low band; the rest is the high band
            float gHigh = tc >= 0 ? 1.0f + 0.9f * tc : 1.0f + 0.85f * tc, gLow = tc >= 0 ? 1.0f - 0.12f * tc : 1.0f - 0.45f * tc;
            s = lps * gLow + (s - lps) * gHigh;
            cl += (tl - cl) * (tl > cl ? aUp : aDown);
            cr += (tr - cr) * (tr > cr ? aUp : aDown);
            rc += (rateT - rc) * aRate;
            out[2 * i] += s * cl; out[2 * i + 1] += s * cr;
            pos += rc; if (pos >= n) pos -= n;
        }
        if (tl < 1e-5f && cl < 1e-4f) cl = 0;
        if (tr < 1e-5f && cr < 1e-4f) cr = 0;
        v.pos = pos; v.curL = cl; v.curR = cr; v.rateCur = rc; v.toneCur = tc; v.lpState = lps;
    }

    void mixShots(float* out, int frames, bool air) {
        constexpr int L = CabinFilter::kLanes;
        float* lanes[L]; uint32_t seed[L] = {}; bool wrote[L] = {}; cabin::Spot spots[L];
        if (!air) for (int l = 0; l < L; ++l) {
            if (lane_[l].size() < 2 * (size_t)frames) lane_[l].assign(2 * (size_t)frames, 0.0f);
            std::fill(lane_[l].begin(), lane_[l].begin() + 2 * (size_t)frames, 0.0f); lanes[l] = lane_[l].data();
        }
        {   // the lock is only held while the shots are mixed: playOneShot (the game's thread) must never wait for the cabin DSP below
        std::lock_guard<std::mutex> lock(mu_);
        for (size_t k = shots_.size(); k-- > 0;) {
            Shot& sh = shots_[k];
            if (sh.airborne != air) continue;
            float* dst = out;                                                                                           // airborne: straight into the buffer
            if (!air) {
                if (sh.lane < 0) { sh.lane = cabin.pickLane(); seed[sh.lane] = cabin.nextSeed(); spots[sh.lane] = sh.spot; }     // a new hit: its own lane, tuned at random and by where it landed
                dst = lanes[sh.lane]; wrote[sh.lane] = true;
            }
            size_t n = sh.data->size(); double pos = sh.pos;
            const std::vector<float>& d = *sh.data;
            const double lo = sh.lo, hi = sh.hi, step = sh.dir * (double)sh.rate;
            // the sample inside its slice, with the fades measured from where playback starts and where it ends
            auto at = [&d, n, &sh, lo, hi](double p) {
                if (p < lo || p > hi || p < 0.0 || p >= (double)n - 1) return 0.0f;
                const size_t i0 = (size_t)p; float v = d[i0] + (d[i0 + 1] - d[i0]) * (float)(p - i0);
                if (sh.fadeIn > 0.0 || sh.fadeOut > 0.0) {
                    const double a = sh.dir > 0 ? p - lo : hi - p, b = sh.dir > 0 ? hi - p : p - lo;
                    if (sh.fadeIn > 0.0 && a < sh.fadeIn) v *= (float)(a / sh.fadeIn);
                    if (sh.fadeOut > 0.0 && b < sh.fadeOut) v *= (float)(b / sh.fadeOut);
                }
                return v;
            };
            const double dl = sh.delayL * sh.rate * sh.dir, dr = sh.delayR * sh.rate * sh.dir;   // the far ear hears the same sound a fraction of a ms later
            bool done = false;
            for (int i = 0; i < frames; ++i) {
                if (pos < lo || pos > hi) { done = true; break; }
                float sl = at(pos - dl), sr = at(pos - dr);
                if (sh.lpA < 1.0f) { sh.lpL += (sl - sh.lpL) * sh.lpA; sh.lpR += (sr - sh.lpR) * sh.lpA; sl = sh.lpL; sr = sh.lpR; }
                dst[2 * i] += sl * sh.gl; dst[2 * i + 1] += sr * sh.gr;
                pos += step;
            }
            sh.pos = pos;
            if (done || pos < lo || pos > hi) shots_.erase(shots_.begin() + k);
        }
        }
        if (!air) cabin.processLanes(lanes, seed, wrote, frames, out, spots);
    }
};

// Decides which sound set plays for each game material, from the files that actually exist in the sound bank.
//
// For a material such as "Gravel_Coarse_Deeper_Wet" the sample names tried, most specific first, are
//   gravel_coarse_deeper_wet, gravel_coarse_deeper, gravel_coarse, gravel_wet, gravel, <class default, e.g. "gravel">
// (each followed by _loop / _slide / _squeal / _hit; the first that exists wins, separately per kind). Wet/damp
// materials try "<family>_wet" / "<family>_damp" before the plain family. US2_/BR2_ gravel variants try their own
// names first, then the ordinary gravel ones. Snow on ice also tries "ice", snow tries "snow". Materials that resolve
// to the same files share one set, so a pack with only tarmac / gravel / grass / snow files still works, and every
// extra file you add makes that surface more specific. audio/surfaces.md lists the search order for every material.
class SoundSetMap : public ISoundSets {
public:
    struct Info { std::string loop, slide, squeal, hit, label; float vol = 1.f; };

    SoundSetMap(const SoundBank& bank, const MaterialTable& table, const Settings& s) : bank_(bank) {
        for (int& m : mat_) m = -1;
        for (int c = 0; c < 4; ++c) cls_[c] = add(resolve({s.surfaceNames[c]}), s.classVolume[c], -1);
        for (int id = 0; id < 256; ++id) {
            int c = table.cls(id);
            if (c >= 0) mat_[id] = add(resolve(chainFor(table.name(id), c, s)), s.classVolume[c], cls_[c]);
        }
    }

    int count() const override { return (int)sets_.size(); }
    int forMaterial(int id) const override { return id >= 0 && id < 256 ? mat_[id] : -1; }
    int forClass(int cls) const override { return cls_[cls >= 0 && cls < 4 ? cls : 0]; }
    float volume(int set) const override { return set >= 0 && set < (int)sets_.size() ? sets_[set].vol : 1.f; }
    const Info& info(int set) const { return sets_[set]; }

    // Names searched for a material, most specific first (pure function; also used to generate audio/surfaces.md).
    static std::vector<std::string> chainFor(const std::string& materialName, int cls, const Settings& s) {
        std::vector<std::string> t;
        for (const std::string& tok : detail::split(materialName, '_')) {
            std::string l = tok; for (char& ch : l) ch = (char)std::tolower((unsigned char)ch);
            if (!l.empty() && l != "clone") t.push_back(l);
        }
        std::vector<std::string> out;
        auto push = [&](const std::string& n) { if (!n.empty() && std::find(out.begin(), out.end(), n) == out.end()) out.push_back(n); };
        auto addChain = [&](const std::vector<std::string>& v) {
            if (v.empty()) return;
            std::string wet = (v.back() == "damp" || v.back() == "wet") ? v.back() : "";
            for (size_t k = v.size(); k >= 1; --k) {
                if (k == 1 && !wet.empty() && v[0] != "us2" && v[0] != "br2") push(v[0] + "_" + wet);
                std::string name = v[0]; for (size_t i = 1; i < k; ++i) name += "_" + v[i];
                push(name);
            }
        };
        addChain(t);
        std::vector<std::string> stripped = t;
        if (t.size() > 1 && (t[0] == "us2" || t[0] == "br2")) { stripped.erase(stripped.begin()); addChain(stripped); }
        if (!stripped.empty()) {
            if (stripped[0] == "snowonice") push("ice");
            if (stripped[0] == "snowongravel" || stripped[0] == "snowonice") push("snow");
        }
        push(s.surfaceNames[cls >= 0 && cls < 4 ? cls : 0]);
        return out;
    }

private:
    const SoundBank& bank_;
    std::vector<Info> sets_;
    int cls_[4] = {0, 0, 0, 0};
    int mat_[256];

    Info resolve(const std::vector<std::string>& chain) const {
        Info in;
        auto first = [&](const char* kind) {
            for (const std::string& b : chain) if (bank_.get(b + "_" + kind)) return b + "_" + kind;
            return std::string();
        };
        in.loop = first("loop"); in.slide = first("slide"); in.squeal = first("squeal"); in.hit = first("hit");
        for (const std::string* k : {&in.loop, &in.squeal, &in.slide, &in.hit}) if (!k->empty()) { in.label = *k; break; }
        if (in.label.empty()) in.label = chain.empty() ? "(none)" : chain.back() + " (no files)";
        return in;
    }
    int add(Info in, float vol, int fallback) {
        for (size_t i = 0; i < sets_.size(); ++i)
            if (sets_[i].loop == in.loop && sets_[i].slide == in.slide && sets_[i].squeal == in.squeal && sets_[i].hit == in.hit) return (int)i;
        if ((int)sets_.size() >= kMaxSets) return fallback >= 0 ? fallback : 0;
        in.vol = vol; sets_.push_back(in);
        return (int)sets_.size() - 1;
    }
};

// Maps controller output onto mixer voices using the sound bank and the sound sets.
class MixerSink : public IAudioSink {
public:
    // map = null: build one from the bank with the default material table.
    MixerSink(Mixer& mixer, const SoundBank& bank, const Settings& s, const SoundSetMap* map = nullptr) : mixer_(mixer), bank_(bank), eventLevel_((float)s.eventLevel), stoneLevel_((float)s.stoneLevel), squeakLevel_((float)s.squeakLevel), bottomLevel_((float)s.bottomLevel), rumbleLevel_((float)s.rumbleLevel), crashLevel_((float)s.crashLevel) {
        if (!map) { ownTable_.reset(new MaterialTable()); own_.reset(new SoundSetMap(bank, *ownTable_, s)); map = own_.get(); }
        map_ = map;
        int n = map_->count();
        for (int w = 0; w < 4; ++w)
            for (int i = 0; i < n; ++i) {
                const SoundSetMap::Info& in = map_->info(i);
                wheel_[w].push_back(mixer.addVoice(in.loop.empty() ? nullptr : bank.get(in.loop)));
                slide_[w].push_back(mixer.addVoice(in.slide.empty() ? nullptr : bank.get(in.slide)));
                squeal_[w].push_back(mixer.addVoice(in.squeal.empty() ? nullptr : bank.get(in.squeal)));
                float t = toneOfName(in.label.empty() ? in.loop : in.label);
                wheel_[w].back()->toneSet = t; slide_[w].back()->toneSet = t; squeal_[w].back()->toneSet = 0.3f * t;
            }
        rumble_ = mixer.addVoice(bank.get("debris_rumble"));
        // The water rolling sound for each tyre, on its own voices: it follows the water the tyre is in (see DynamicAudio::wading), not the material name.
        const SoundBank::Variants* wl = bank.get("water_loop"); if (!wl) wl = bank.get("water_surface_loop");
        for (int w = 0; w < 4; ++w) { wade_[w] = mixer.addVoice(wl); wade_[w]->toneSet = -0.8f; }
    }
    const ISoundSets* soundSets() const override { return map_; }

    void setWheelLoop(int w, int i, float gl, float gr, float rate) override { set(wheel_[w], i, gl, gr, rate); }
    void setWheelTone(int w, float tone) override {
        for (LoopVoice* v : wheel_[w]) v->toneDyn = tone;
        for (LoopVoice* v : slide_[w]) v->toneDyn = tone;
        for (LoopVoice* v : squeal_[w]) v->toneDyn = 0.3f * tone;
    }
    void setInside(float a) override { mixer_.cabin.setInside(a); }
    void setSlideLoop(int w, int i, float gl, float gr, float rate) override { set(slide_[w], i, gl, gr, rate); }
    void setWading(int w, float gl, float gr, float rate) override {
        if (w < 0 || w > 3 || !wade_[w]) return;
        wade_[w]->tgtL = gl; wade_[w]->tgtR = gr; wade_[w]->rate = rate;
    }
    void setSquealLoop(int w, int i, float gl, float gr, float rate) override { set(squeal_[w], i, gl, gr, rate); }
    void setRumble(float gl, float gr) override { rumble_->tgtL = gl * rumbleLevel_; rumble_->tgtR = gr * rumbleLevel_; rumble_->rate = 1.f; }
    void trigger(SoundEvent kind, int i, float gl, float gr, float rate) override { triggerAt(kind, i, gl, gr, rate, -1); }
    // wheel: the tyre the sound comes from (0 FL, 1 FR, 2 RL, 3 RR), -1 if not known. A stone lands somewhere on the car (the arch, the floor, a sill,
    // the boot, the glass): where decides its tone and which side it is heard from, so the pan the caller worked out is replaced by the spot's.
    void triggerAt(SoundEvent kind, int i, float gl, float gr, float rate, int wheel) override {
        if (i < 0 || i >= map_->count()) return;
        const std::string& hit = map_->info(i).hit;
        const SoundBank::Variants* v = nullptr;
        switch (kind) {
            case SoundEvent::StoneHit: v = hit.empty() ? nullptr : bank_.get(hit); if (!v) v = bank_.get("debris_stone"); break;
            case SoundEvent::Impact: v = bank_.get("debris_impact"); if (!v && !hit.empty()) v = bank_.get(hit); break;
            case SoundEvent::Landing: v = bank_.get("debris_landing"); if (!v) v = bank_.get("debris_impact"); break;
            case SoundEvent::SuspSqueak: v = bank_.get("susp_squeak"); break;
            case SoundEvent::SuspBottom: v = bank_.get("susp_bottom"); break;
            case SoundEvent::Splash: v = bank_.get("water_splash"); if (!v) v = bank_.get("debris_splash"); break;
            // Crashes: each takes its own sound (the RBR Impact folders, see tools/Copy-RbrSounds.ps1), and the thumps fall back to the bump and landing sounds
            case SoundEvent::CrashLight: v = bank_.get("crash_light"); if (!v) v = bank_.get("debris_impact"); break;
            case SoundEvent::CrashMedium: v = bank_.get("crash_medium"); if (!v) v = bank_.get("debris_impact"); break;
            case SoundEvent::CrashHeavy: v = bank_.get("crash_heavy"); if (!v) v = bank_.get("debris_landing"); if (!v) v = bank_.get("debris_impact"); break;
            case SoundEvent::CrashMetal: v = bank_.get("crash_metal"); break;
            case SoundEvent::CrashCrumple: v = bank_.get("crash_crumple"); break;
            case SoundEvent::CrashBranch: v = bank_.get("crash_branch"); break;
            case SoundEvent::CrashGlass: v = bank_.get("crash_glass"); break;
        }
        if (!v || v->empty()) return;
        float g;
        switch (kind) {
            case SoundEvent::StoneHit: g = stoneLevel_; break;
            case SoundEvent::SuspSqueak: g = squeakLevel_; break;
            case SoundEvent::SuspBottom: g = bottomLevel_; break;
            case SoundEvent::Splash: g = splashLevel_; break;
            case SoundEvent::CrashLight: case SoundEvent::CrashMedium: case SoundEvent::CrashHeavy: case SoundEvent::CrashMetal:
            case SoundEvent::CrashCrumple: case SoundEvent::CrashBranch: case SoundEvent::CrashGlass: g = crashLevel_; break;
            default: g = eventLevel_; break;
        }
        // No two hits are the same: a little random pitch and level on stones and the suspension, the sounds that come in numbers.
        auto u = [this]() { return (float)(rng_() / (double)rng_.max()) * 2.0f - 1.0f; };
        float jr = 0.0f, jg = 0.0f;
        if (kind == SoundEvent::StoneHit) { jr = 0.08f * u(); jg = 0.20f * u(); }
        else if (kind == SoundEvent::SuspSqueak || kind == SoundEvent::SuspBottom) { jr = 0.05f * u(); jg = 0.10f * u(); }
        cabin::Spot spot; float itd = 0.0f;
        if (kind == SoundEvent::StoneHit && wheel >= 0 && wheel < 4) {
            const float mag = std::sqrt(gl * gl + gr * gr);                                   // the level the caller chose, without its pan
            const cabin::StonePick pk = cabin::PickStoneSpot(wheel, u() * 0.5 + 0.5, u() * 0.5 + 0.5, u() * 0.5 + 0.5);
            panGains(pk.pan, mag * pk.gain, gl, gr);
            spot = pk.spot; itd = pk.itdMs;
        }
        mixer_.playOneShot(pickVariant(*v), gl * g * (1.0f + jg), gr * g * (1.0f + jg), rate * (1.0f + jr), spot, itd, nullptr, kind == SoundEvent::Splash);
    }
    // A flying stone: from the sample set of its ground (or the plain stone sound), a random slice of one sample that is not the one just played,
    // started where something happens in it, shaped by the size and the hardness of the ground, and landing on a part of the car that suits its size.
    void triggerStone(int i, float gl, float gr, float rate, int wheel, const stones::StoneInfo& info) override {
        if (i < 0 || i >= map_->count()) return;
        const std::string& hit = map_->info(i).hit;
        const SoundBank::Variants* v = hit.empty() ? nullptr : bank_.get(hit); if (!v) v = bank_.get("debris_stone");
        // More of RBR's own sounds: the extra stone sounds (Impact\Ranged) for any stone, the medium impacts for the big ones (see stones::PickPool).
        const SoundBank::Variants* ranged = bank_.get("debris_ranged"); if (ranged && ranged->empty()) ranged = nullptr;
        const SoundBank::Variants* medium = bank_.get("debris_impact"); if (medium && medium->empty()) medium = nullptr;
        if (!v || v->empty()) { v = ranged ? ranged : medium; }
        if (!v || v->empty()) return;
        auto u = [this]() { return (float)(rng_() / (double)rng_.max()) * 2.0f - 1.0f; };    // -1 .. 1
        const int pool = stones::PickPool(ranged != nullptr, medium != nullptr, info.size, rng_() / (double)rng_.max(), 0.0);
        if (pool == 1 && ranged) v = ranged; else if (pool == 2 && medium) v = medium;
        const std::vector<float>* d = pickVariant(*v);
        const stones::ShotShape shape = stones::PlanGrain(d->size(), kSampleRate, envelopeOf(d), kEnvWin, info.size, info.hardness, (uint32_t)rng_() | 1u);
        const float mag = std::sqrt(gl * gl + gr * gr) * stoneLevel_ * (1.0f + 0.20f * u());       // the level the caller chose, without its pan
        float l = gl, r = gr; cabin::Spot spot; float itd = 0.0f;
        if (wheel >= 0 && wheel < 4) {
            const cabin::StonePick pk = cabin::PickStoneSpot(wheel, u() * 0.5 + 0.5, u() * 0.5 + 0.5, u() * 0.5 + 0.5, info.size);
            panGains(pk.pan, mag * pk.gain, l, r);
            spot = pk.spot; itd = pk.itdMs;
        } else { l = gl * stoneLevel_; r = gr * stoneLevel_; }
        mixer_.playOneShot(d, l, r, rate * (1.0f + 0.04f * u()), spot, itd, &shape);
    }
    void silence() override {
        for (int w = 0; w < 4; ++w)
            for (size_t i = 0; i < wheel_[w].size(); ++i) { set(wheel_[w], (int)i, 0, 0, 1); set(slide_[w], (int)i, 0, 0, 1); set(squeal_[w], (int)i, 0, 0, 1); }
        rumble_->tgtL = rumble_->tgtR = 0.f;
        for (int w = 0; w < 4; ++w) if (wade_[w]) { wade_[w]->tgtL = 0.f; wade_[w]->tgtR = 0.f; }
    }
private:
    static constexpr int kEnvWin = kSampleRate / 100;       // the loudness of a sample is measured in 10 ms steps
    // Any variant but the one played last (when there is a choice), so the same sample never plays twice in a row.
    const std::vector<float>* pickVariant(const SoundBank::Variants& v) {
        size_t& last = last_[&v];
        const size_t k = stones::NextVariant(v.size(), last, (uint32_t)rng_(), (uint32_t)rng_());
        last = k;
        return &v[k];
    }
    // The loudness of a sample over time, worked out once.
    const std::vector<float>& envelopeOf(const std::vector<float>* d) {
        auto it = env_.find(d);
        if (it == env_.end()) it = env_.emplace(d, stones::Envelope(*d, kEnvWin)).first;
        return it->second;
    }
    std::map<const SoundBank::Variants*, size_t> last_;
    std::map<const std::vector<float>*, std::vector<float>> env_;
    static void set(std::vector<LoopVoice*>& v, int i, float gl, float gr, float rate) {
        if (i < 0 || i >= (int)v.size()) return;
        v[i]->tgtL = gl; v[i]->tgtR = gr; v[i]->rate = rate;
    }
    Mixer& mixer_; const SoundBank& bank_;
    float eventLevel_ = 1.5f, splashLevel_ = 0.8f, stoneLevel_ = 0.55f, squeakLevel_ = 0.2f, bottomLevel_ = 0.27f, rumbleLevel_ = 1.0f, crashLevel_ = 1.5f;
    std::unique_ptr<MaterialTable> ownTable_; std::unique_ptr<SoundSetMap> own_;
    const SoundSetMap* map_ = nullptr;
    std::vector<LoopVoice*> wheel_[4], slide_[4], squeal_[4];
    LoopVoice* rumble_ = nullptr;
    LoopVoice* wade_[4] = {nullptr, nullptr, nullptr, nullptr};
    std::mt19937 rng_{4242};
};

}  // namespace ffx
