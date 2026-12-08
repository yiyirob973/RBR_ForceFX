// Part of camera_fx.hpp: included from inside its anonymous namespace (ffx::cam), in the order listed there. Not a header on its own.
// ---- the game's own wiper object ----
// 0x5F8720 is CWiperData::Update (thiscall, one float argument: the time step). After it ran, the object holds both blade angles, their sweep limits
// and the stroke direction (see camera/ws_rain.hpp, WiperRaw). Reading those gives the real wiper stroke every frame, with no guessing from draw calls.
// Only reads memory: the original function always runs, so the wipers behave exactly as before. If anything about the object looks wrong the values
// are marked not ok and the new model simply sees a parked wiper.
struct GameWiperState {
    wsr::WiperRaw blade[2];
    std::atomic<uint32_t> ticks{0};          // times the update ran
    std::atomic<uint32_t> tick{0};           // GetTickCount of the last one
    std::atomic<uint32_t> bad{0};            // times the numbers did not look like a wiper
};
GameWiperState g_gw;
std::mutex g_gwMx;

using WiperUpdateFn = void(__fastcall*)(void* self, void* edx, float dt);
WiperUpdateFn g_origWiperUpdate = nullptr;

bool gwRead(void* self, wsr::WiperRaw (&out)[2]) {
    __try {
        const uint8_t* p = (const uint8_t*)self;
        const float a = *(const float*)(p + 0x78), aLo = *(const float*)(p + 0x80), aHi = *(const float*)(p + 0x7C);
        const float b = *(const float*)(p + 0x84), bLo = *(const float*)(p + 0x8C), bHi = *(const float*)(p + 0x88);
        const int fwd = *(const int*)(p + 0x30) != 0 ? 1 : 0;
        out[0].value = a; out[0].lo = aLo; out[0].hi = aHi; out[0].forward = fwd;
        out[1].value = b; out[1].lo = bLo; out[1].hi = bHi; out[1].forward = fwd;
        for (wsr::WiperRaw& w : out) w.ok = wsr::plausible(w);
        return true;
    } __except (EXCEPTION_EXECUTE_HANDLER) { return false; }
}

void __fastcall hkWiperUpdate(void* self, void* edx, float dt) {
    g_origWiperUpdate(self, edx, dt);
    wsr::WiperRaw r[2];
    const bool read = self && gwRead(self, r);
    const uint32_t n = ++g_gw.ticks;
    if (!read || !(r[0].ok || r[1].ok)) g_gw.bad++;
    {
        std::lock_guard<std::mutex> lk(g_gwMx);
        if (read) { g_gw.blade[0] = r[0]; g_gw.blade[1] = r[1]; } else { g_gw.blade[0].ok = g_gw.blade[1].ok = false; }
    }
    g_gw.tick = GetTickCount();
    if (read && (n <= 3 || n % 600 == 0))                              // the first calls and then every so often, so the log shows whether the fields mean what the code says
        Logf("GameWipers: update #%u self=%p dt=%.4f A value=%.3f lo=%.3f hi=%.3f B value=%.3f lo=%.3f hi=%.3f forward=%d phaseA=%.2f phaseB=%.2f ok=%d/%d",
             n, self, dt, r[0].value, r[0].lo, r[0].hi, r[1].value, r[1].lo, r[1].hi, r[0].forward, wsr::strokePhase(r[0]), wsr::strokePhase(r[1]), r[0].ok ? 1 : 0, r[1].ok ? 1 : 0);
}

// The wiper state as of the last game update (copied under the lock). false = the hook is not running or has not seen a wiper for a while.
bool gwGet(wsr::WiperRaw (&out)[2]) {
    if (!g_origWiperUpdate || GetTickCount() - g_gw.tick.load() > 500) return false;
    std::lock_guard<std::mutex> lk(g_gwMx);
    out[0] = g_gw.blade[0]; out[1] = g_gw.blade[1];
    return out[0].ok || out[1].ok;
}
