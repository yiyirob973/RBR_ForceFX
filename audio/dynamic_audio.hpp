// Dynamic audio for ForceFX: the sounds of the ground under each tyre, squeal, slides, stones, bumps, landings and crashes.
//
// ForceFX already receives NGP's telemetry packets and already knows which material is under each tyre, so the audio has
// no UDP listener or memory scanner of its own. The plugin hands it the packets and a way to read the four material ids.
// Everything else (per-tyre analysis, sound sets, mixer, waveOut) lives in core.hpp, audio.hpp and waveout.hpp.
//
// It is off until the menu switch turns it on. Switching on loads the sounds on a background thread, so the force
// feedback loop never waits for the disk. Switching off tears everything down again.
#pragma once
#include <atomic>
#include <chrono>
#include <exception>
#include <cstdint>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>
#include "core.hpp"
#include "audio.hpp"
#include "water_sounds.hpp"
#include "waveout.hpp"

namespace ffx {

// Answers the audio code's "what is under each tyre" question from ForceFX's surface reader.
// Wheel order is LF, RF, LB, RB on both sides, so the ids pass straight through.
class ForceFXSurfaceMemory : public ISurfaceMemory {
public:
    std::function<bool(int ids[4])> read;      // false = no usable ids right now
    std::function<bool(SurfaceModel::Tyre out[4])> surface;   // class and looseness per tyre from the plugin; false = not available
    std::function<bool()> available;           // true once the reader has found the tyres
    std::function<std::string()> status;

    bool readMaterials(int ids[4]) override { return read && read(ids); }
    bool readSurface(SurfaceModel::Tyre out[4]) override { return surface && surface(out); }
    bool configured() const override { return available && available(); }
    std::string statusText() const override { return status ? status() : std::string("no reader"); }
};

class DynamicAudio {
public:
    enum State { Off = 0, Loading, Running, Failed };

    struct Hooks {
        std::function<bool(int ids[4])> readIds;
        std::function<bool(SurfaceModel::Tyre out[4])> readSurface;   // what the tyre reader decided about each tyre, the same as the road feel gets
        std::function<int()> cameraType;                              // the game's camera type (-1 = not known): decides if the sound is heard from inside the car
        std::function<bool()> idsAvailable;
        std::function<std::string()> idsStatus;
        std::function<void(const std::string&)> log;
    };

    // pluginDir: the folder holding the DLL. Settings: the [Audio] section of ForceFX.ini beside it. Sounds: ForceFXAudio\sounds.
    void configure(std::string pluginDir, Hooks hooks) {
        if (!pluginDir.empty() && pluginDir.back() != '\\' && pluginDir.back() != '/') pluginDir += '\\';
        dir_ = pluginDir;
        hooks_ = std::move(hooks);
        mem_.read = hooks_.readIds;
        mem_.surface = hooks_.readSurface;
        mem_.available = hooks_.idsAvailable;
        mem_.status = hooks_.idsStatus;
    }

    // Safe to call from any thread, as often as you like. Turning on returns at once; the sounds load in the background.
    void setActive(bool on) {
        if (on == wantOn_.load()) return;
        wantOn_ = on;
        if (on) {
            if (loading_.load()) return;                         // a load is already under way and will see wantOn_
            if (loader_.joinable()) loader_.join();
            state_ = Loading;
            loading_ = true;
            loader_ = std::thread(&DynamicAudio::load, this);
        } else {
            teardown();
            if (!loading_.load()) state_ = Off;                  // a load in progress sets Off itself when it notices
        }
    }

    // Stops everything and waits for the loader. Call before the DLL can unload.
    void shutdown() {
        wantOn_ = false;
        if (loader_.joinable()) loader_.join();
        teardown();
        state_ = Off;
    }
    ~DynamicAudio() { shutdown(); }

    // One NGP packet. Called from the ForceFX telemetry thread; t is seconds on any steady clock.
    void feed(const uint8_t* d, int n, double t) {
        if (state_.load() != Running) return;
        std::lock_guard<std::mutex> lk(mu_);
        if (!s_) return;
        TelemetryFrame f;
        if (!parsePacket(d, (size_t)n, t, f, s_->settings.packet)) return;
        if (hooks_.cameraType) {                                         // inside or outside the car: the sound follows the camera
            const int ct = hooks_.cameraType();
            s_->controller->setCameraType(ct);
            if (ct != lastCamType_) {
                lastCamType_ = ct;
                const int v = cabin::ViewOf(ct, s_->settings.cabinTypeLo, s_->settings.cabinTypeHi);
                log("Dynamic audio: camera type " + std::to_string(ct) + (v < 0 ? " (not known, heard from inside)" : v ? ": heard from inside the car" : ": heard from outside the car"));
            }
        }
        s_->controller->onFrame(f);
        if (s_->controller->debris.crashCount != crashesLogged_) {      // one line per crash, so the threshold can be tuned from the log
            crashesLogged_ = s_->controller->debris.crashCount;
            if (crashesLogged_ <= 100) log("Dynamic audio: crash, peak " + std::to_string(s_->controller->debris.crashLastG).substr(0, 5) + " g, strength " + std::to_string(s_->controller->debris.crashLastSeverity).substr(0, 4) + " at " + std::to_string((int)(s_->controller->analyzer.speedMs * 3.6)) + " km/h (CrashMinG=" + std::to_string(s_->settings.crashMinG).substr(0, 4) + ")");
        }
        ++frames_;
        lastFrameNs_ = nowNs();
        if (s_->settings.debugLog && lastFrameNs_ >= nextDebugNs_) { nextDebugNs_ = lastFrameNs_ + 1000000000LL; debugLine(); }
    }

    // Milliseconds since the last frame that was actually parsed and played. Packets that arrive but are not usable telemetry
    // don't count, so the caller can silence the loops when real frames stop, not only when packets stop.
    long long msSinceFrame() const {
        const long long last = lastFrameNs_.load();
        return last == 0 ? 1000000LL : (nowNs() - last) / 1000000LL;
    }

    // Telemetry stopped for a while: let the loops fade out instead of droning on.
    void telemetryLost() {
        if (state_.load() != Running) return;
        std::lock_guard<std::mutex> lk(mu_);
        if (s_) s_->controller->onTelemetryLost();
    }

    // A new stage may mean a new car: forget the per-car learned state.
    void newStage() {
        if (state_.load() != Running) return;
        std::lock_guard<std::mutex> lk(mu_);
        if (s_) remakeController();
    }

    // Live debris and impact multipliers from the menu (1 = as set in [Audio] of ForceFX.ini). Safe from any thread.
    void setLevels(float debris, float impacts, float suspension) {
        liveDebris_ = debris; liveImpacts_ = impacts; liveSusp_ = suspension;
        std::lock_guard<std::mutex> lk(mu_);
        if (s_) s_->sink->setLiveLevels(debris, impacts, suspension);
    }

    // A tyre hit (or left) standing water: plays the splash, panned to that tyre, louder and lower the harder it hit (0..1).
    // The splash is a short burst that has to stand out over the engine and the road in the cockpit, so it is played well above the other one-shots.
    // Safe to call from any thread.
    void splash(float strength, int tyre) {
        if (state_.load() != Running) { if (splashLogs_++ < 20) log("Dynamic audio: splash asked for but the audio is not running"); return; }
        std::lock_guard<std::mutex> lk(mu_);
        if (!s_) return;
        const float k = strength > 0.0f ? (strength < 1.0f ? strength : 1.0f) : 0.0f;
        const int w = tyre >= 0 && tyre < 4 ? tyre : 0;
        float l, r; panGains(kWheelPan[w], kSplashGain * (0.30f + 0.70f * k) * kWheelScale[w], l, r);
        s_->sink->trigger(SoundEvent::Splash, 0, l, r, 1.15f - 0.30f * k);
        if (splashLogs_++ < 20) {
            const SoundBank::Variants* v = s_->bank->get("water_splash");
            log("Dynamic audio: splash, strength " + std::to_string(k).substr(0, 4) + ", tyre " + std::to_string(w) + ", gains " + std::to_string(l).substr(0, 4) + "/" + std::to_string(r).substr(0, 4) +
                ", " + std::to_string(v ? v->size() : 0) + " splash sounds in the bank, " + std::to_string(s_->mixer->activeShots()) + " one-shots playing, event level " + std::to_string(s_->settings.eventLevel).substr(0, 4));
        }
    }

    // The rolling sound of tyres running through water: each tyre's share in the water (0..1, from the water effect) and the speed. Call it every frame.
    // It follows the water the tyre is in, so a ford made of wet gravel sounds like water too, not only the Water_Surface material. Safe to call from any thread.
    void wading(const float immersion[4], float kmh) {
        if (state_.load() != Running) return;
        std::lock_guard<std::mutex> lk(mu_);
        if (!s_) return;
        const float v = kmh > 0.0f ? (kmh < 70.0f ? kmh / 70.0f : 1.0f) : 0.0f;            // quiet when crawling, full from about 70 km/h
        const float rate = 0.80f + 0.35f * (kmh > 0.0f ? (kmh < 120.0f ? kmh / 120.0f : 1.0f) : 0.0f);
        for (int w = 0; w < 4; ++w) {
            const float im = immersion[w] > 0.0f ? (immersion[w] < 1.0f ? immersion[w] : 1.0f) : 0.0f;
            float l, r; panGains(kWheelPan[w], kWadeGain * im * (0.25f + 0.75f * v) * kWheelScale[w], l, r);
            s_->sink->setWading(w, im > 0.0f ? l : 0.0f, im > 0.0f ? r : 0.0f, rate);
        }
    }

    // Units of the telemetry speed field, from SpeedIsKph in [ForceFX]: one setting for the whole plugin.
    void setSpeedUnits(bool kph) {
        speedKph_ = kph;
        std::lock_guard<std::mutex> lk(mu_);
        if (s_) applyCar(s_->settings);
    }

    // The current car: which tyres the engine drives (Tyre::FWD / RWD / AWD) and its geometry in metres, for the per-tyre slip
    // angles. Set by the plugin from ForceFX.ini and ForceFXCars.ini. Safe from any thread.
    void setCar(int drivetrain, double wheelbase, double cgToFront, double trackWidth) {
        drive_ = drivetrain; wheelbase_ = wheelbase; cgToFront_ = cgToFront; trackWidth_ = trackWidth;
        std::lock_guard<std::mutex> lk(mu_);
        if (s_) applyCar(s_->settings);
    }

    // Where the fields are in the packet: the plugin's one telemetry layout (from [ForceFX] of ForceFX.ini). Safe from any thread.
    void setLayout(const Telem::Layout& l) {
        std::lock_guard<std::mutex> lk(mu_);
        layout_ = l;
        if (s_) s_->settings.packet = l;
    }

    State state() const { return state_.load(); }

    std::string status() {
        std::lock_guard<std::mutex> lk(mu_);
        switch (state_.load()) {
            case Off: return "Dynamic audio: off";
            case Loading: return "Dynamic audio: loading sounds...";
            case Failed: return "Dynamic audio: " + error_;
            default: break;
        }
        if (!s_) return "Dynamic audio: starting";
        return "Dynamic audio: on, " + setsText_ + ". " + s_->controller->surfaceSourceText();
    }

private:
    // Everything one running session owns. The members are declared in the order they must be built, so they are
    // destroyed in reverse: the audio thread stops first, then the controller, the sink, the sound sets, the mixer and the sounds.
    struct Session {
        Settings settings;
        std::unique_ptr<SoundBank> bank;
        std::unique_ptr<Mixer> mixer;
        MaterialTable matTable;
        std::unique_ptr<SoundSetMap> sets;
        std::unique_ptr<MixerSink> sink;
        std::unique_ptr<AudioController> controller;
        std::vector<float> beep;
        WaveOutPlayer player;
    };

    std::string dir_;
    Hooks hooks_;
    ForceFXSurfaceMemory mem_;
    std::mutex mu_;                             // guards s_ and layout_ between the telemetry thread and the loader / menu
    Telem::Layout layout_;                      // the plugin's packet layout (see setLayout)
    int crashesLogged_ = 0;                     // crashes already written to the log
    std::unique_ptr<Session> s_;
    std::thread loader_;
    std::atomic<bool> wantOn_{false}, loading_{false};
    std::atomic<int> drive_{Tyre::kDefaultDrivetrain};   // set by the plugin per car
    std::atomic<double> wheelbase_{2.5}, cgToFront_{1.25}, trackWidth_{1.5};
    void applyCar(Settings& st) const {
        st.speedIsKph = speedKph_.load();
        st.drivetrain = drive_.load(); st.wheelbase = wheelbase_.load(); st.cgToFront = cgToFront_.load(); st.trackWidth = trackWidth_.load();
    }
    std::atomic<bool> speedKph_{true};
    std::atomic<float> liveDebris_{1.0f}, liveImpacts_{1.0f}, liveSusp_{1.0f};
    int lastCamType_ = -2;
    std::atomic<long long> lastFrameNs_{0};
    long long nextDebugNs_ = 0;
    static long long nowNs() { return std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::steady_clock::now().time_since_epoch()).count(); }

    // DebugLog=1 in the [Audio] section of ForceFX.ini: once a second, what the tyre sounds are being told, so a sound that sticks can be traced.
    void debugLine() {          // caller holds mu_
        const SurfaceAnalyzer& a = s_->controller->analyzer;
        char b[560];
        snprintf(b, sizeof(b), "audio: %.1f m/s air %d %s grip %.2f | spin FL %.2f FR %.2f RL %.2f RR %.2f | slide %.2f %.2f %.2f %.2f | launch %.2f %.2f %.2f %.2f | loops %.2f peak %.2f shots %zu | %s",
                 a.speedMs, a.airborne ? 1 : 0, Tyre::DrivetrainName(s_->settings.drivetrain), a.gripUse,
                 a.wheels[0].spinN, a.wheels[1].spinN, a.wheels[2].spinN, a.wheels[3].spinN,
                 a.wheels[0].slideN, a.wheels[1].slideN, a.wheels[2].slideN, a.wheels[3].slideN,
                 a.wheels[0].launchSlip, a.wheels[1].launchSlip, a.wheels[2].launchSlip, a.wheels[3].launchSlip,
                 (double)s_->mixer->targetSum(), (double)s_->mixer->takePeak(), s_->mixer->activeShots(), s_->controller->surfaceSourceText().c_str());
        log(b);
    }
    std::atomic<State> state_{Off};
    std::string error_, setsText_;
    long long frames_ = 0;

    void log(const std::string& s) { if (hooks_.log) hooks_.log(s); }
    static constexpr float kSplashGain = 1.8f;    // the splash against the other one-shots (measured: about 0.2 of full scale in the cockpit view at x1)
    static constexpr float kWadeGain = 0.55f;     // the rolling water sound of one tyre in the water, at full speed
    std::atomic<int> splashLogs_{0};

    void teardown() {
        std::unique_ptr<Session> old;
        { std::lock_guard<std::mutex> lk(mu_); old = std::move(s_); }
        old.reset();                            // stops the audio thread; done outside the lock so the telemetry thread is never held up
    }

    void remakeController() {                   // caller holds mu_
        Session& s = *s_;
        s.controller.reset(new AudioController(s.settings, *s.sink));
        s.controller->setSurfaceMemory(&mem_);
        s.controller->materials().loadOverrides(dir_ + "ForceFXAudio\\materials.csv");
        s.sink->silence();
    }

    void fail(const std::string& why) {
        log("Dynamic audio: " + why);
        { std::lock_guard<std::mutex> lk(mu_); error_ = why; }
        state_ = Failed;
        wantOn_ = false;
    }

    // Runs on the loader thread.
    void load() {
        try {
            std::unique_ptr<Session> s(new Session());
            Settings& st = s->settings;
            const std::string ini = dir_ + "ForceFX.ini";
            if (!loadSettings(ini, st, "Audio")) log("Dynamic audio: no ForceFX.ini found, using defaults");
            { std::lock_guard<std::mutex> lk(mu_); st.packet = layout_; }
            applyCar(st);

            const std::string dataDir = dir_ + "ForceFXAudio\\";
            CreateDirectoryA(dataDir.c_str(), nullptr);
            const std::string sounds = st.soundsFolder.empty() ? dataDir + "sounds" : st.soundsFolder;

            s->bank.reset(new SoundBank());
            s->bank->normalize = st.normalizeSounds;
            s->bank->load(sounds);
            log("Dynamic audio: " + std::to_string(s->bank->fileCount) + " sound files from " + sounds);
            bool fromRbr = false;
            if (const int made = wsnd::addWaterFallbacks(*s->bank, &fromRbr)) log("Dynamic audio: made " + std::to_string(made) + " of splash / water_loop / water_hit that the sounds folder does not have" + (fromRbr ? " (the splash is built from RBR's own water sound)" : " in code") + " (add your own water_*.wav to replace them)");
            log("Audio devices: " + WaveOutPlayer::describeDevices());
            for (const std::string& e : s->bank->errors) log("  sound problem: " + e);

            s->mixer.reset(new Mixer());
            s->mixer->master = st.masterVolume;
            s->mixer->total = st.totalGain;
            s->mixer->cabin.configure(true, cabin::kLowpassHz, cabin::kBassDb, cabin::kReverb, cabin::kBoomDb);
            s->mixer->cabin.setTrim(cabin::kTrim);
            s->matTable.loadOverrides(dataDir + "materials.csv");
            s->sets.reset(new SoundSetMap(*s->bank, s->matTable, st));
            s->sink.reset(new MixerSink(*s->mixer, *s->bank, st, s->sets.get()));
            s->sink->setLiveLevels(liveDebris_.load(), liveImpacts_.load(), liveSusp_.load());
            s->controller.reset(new AudioController(st, *s->sink));
            s->controller->setSurfaceMemory(&mem_);
            s->controller->materials().loadOverrides(dataDir + "materials.csv");

            if (!wantOn_.load()) { state_ = Off; loading_ = false; return; }   // switched off again while loading

            if (!s->player.start(*s->mixer, st.outputDevice)) {
                const std::string why = s->player.error;
                s.reset();
                fail("audio output failed (" + why + ")");
                loading_ = false;
                return;
            }
            if (st.startupBeep) {                                      // half a second at 440 Hz: if you hear it, the output works
                s->beep.assign((size_t)(kSampleRate / 2), 0.0f);
                for (size_t i = 0; i < s->beep.size(); ++i) {
                    const double t = (double)i / kSampleRate, env = std::min(1.0, std::min(t / 0.02, (0.5 - t) / 0.05));
                    s->beep[i] = (float)(0.5 * env * std::sin(2.0 * 3.14159265358979 * 440.0 * t));
                }
                s->mixer->playOneShot(&s->beep, 1.0f, 1.0f, 1.0f);
            }
            {
                std::string labels;
                for (int i = 0; i < s->sets->count() && i < 8; ++i) labels += (i ? ", " : "") + s->sets->info(i).label;
                log("Dynamic audio: " + std::to_string(s->sets->count()) + " sound sets (" + labels + (s->sets->count() > 8 ? ", ..." : "") + ")");
                std::lock_guard<std::mutex> lk(mu_);
                setsText_ = std::to_string(s->sets->count()) + " sound sets from " + std::to_string(s->bank->fileCount) + " files";
                s->sink->setLiveLevels(liveDebris_.load(), liveImpacts_.load(), liveSusp_.load());
                s_ = std::move(s);
                crashesLogged_ = 0;
            }
            if (!wantOn_.load()) { teardown(); state_ = Off; loading_ = false; return; }
            state_ = Running;
            loading_ = false;
            log("Dynamic audio: running");
        } catch (const std::exception& e) {
            fail(std::string("could not start (") + e.what() + ")");
            loading_ = false;
        } catch (...) {
            fail("could not start");
            loading_ = false;
        }
    }
};

}  // namespace ffx
