// Pure C++ real-time procedural engine synthesizer. No Oboe dependency, so it can
// be unit-tested on the host. The Oboe callback drains this synth at 48 kHz while
// the physics thread pushes excitation frames at 40 kHz.
#pragma once

#include "engine_sim.h"

#include <array>
#include <atomic>
#include <cmath>
#include <cstdint>

namespace xrm {

// Single-producer (physics thread) / single-consumer (Oboe callback) ring buffer.
class ExcitationRing {
public:
    static constexpr uint32_t kCapacity = 16384;  // power of two, ~410 ms at 40 kHz
    static constexpr uint32_t kMask = kCapacity - 1;

    bool push(const ExcitationFrame& f) {
        const uint32_t w = writePos_.load(std::memory_order_relaxed);
        const uint32_t r = readPos_.load(std::memory_order_acquire);
        if (w - r >= kCapacity) return false;
        frames_[w & kMask] = f;
        writePos_.store(w + 1, std::memory_order_release);
        return true;
    }

    bool pop(ExcitationFrame& out) {
        const uint32_t r = readPos_.load(std::memory_order_relaxed);
        const uint32_t w = writePos_.load(std::memory_order_acquire);
        if (r == w) return false;
        out = frames_[r & kMask];
        readPos_.store(r + 1, std::memory_order_release);
        return true;
    }

    uint32_t available() const {
        const uint32_t w = writePos_.load(std::memory_order_acquire);
        const uint32_t r = readPos_.load(std::memory_order_acquire);
        return w - r;
    }

    // Consumer-only: drop oldest frames to bound latency (e.g. after an underrun
    // or while the audio stream was closed in the background).
    void skipToLatest(uint32_t keep) {
        const uint32_t w = writePos_.load(std::memory_order_acquire);
        const uint32_t r = readPos_.load(std::memory_order_relaxed);
        if (w - r > keep) readPos_.store(w - keep, std::memory_order_release);
    }

private:
    std::array<ExcitationFrame, kCapacity> frames_{};
    std::atomic<uint32_t> writePos_{0};
    std::atomic<uint32_t> readPos_{0};
};

class AudioSynth {
public:
    static constexpr double kOutputSampleRate = 48000.0;
    static constexpr double kPhysicsRate = 40000.0;
    static constexpr uint32_t kPrimeFrames = 800;   // 20 ms jitter cushion
    static constexpr uint32_t kHighWater = 4000;    // 100 ms -> skip to 25 ms

    AudioSynth();

    void reset();
    // Called from the physics thread. Lock-free, wait-free, no allocation.
    bool pushFrame(const ExcitationFrame& f) { return ring_.push(f); }

    // Called from the Oboe callback. Renders mono float samples at 48 kHz.
    void render(float* out, int numFrames, float masterVolume);

    uint32_t bufferedFrames() const { return ring_.available(); }

private:
    // Topology-preserving-transform state-variable filter (trapezoidal integrators).
    // Unconditionally stable up to Nyquist, unlike the classic Chamberlin SVF whose
    // cutoff had to stay below ~fs/6. This is what previously broke the open-pipe
    // 7 kHz low-pass (output went NaN and the synth went silent).
    struct Svf {
        float g = 0.1f, k = 1.0f, a1 = 0.0f, a2 = 0.0f, a3 = 0.0f;
        float ic1 = 0.0f, ic2 = 0.0f;
        float lp = 0.0f, bp = 0.0f, hp = 0.0f;
        void set(float fc, float q, float fs) {
            const float safeFs = fs > 1000.0f ? fs : 48000.0f;
            const float clamped = fc < 20.0f ? 20.0f : (fc > safeFs * 0.45f ? safeFs * 0.45f : fc);
            g = std::tan(3.14159265358979323846f * clamped / safeFs);
            k = 1.0f / (q < 0.2f ? 0.2f : q);
            a1 = 1.0f / (1.0f + g * (g + k));
            a2 = g * a1;
            a3 = g * a2;
        }
        inline void process(float in) {
            const float x = in < -8.0f ? -8.0f : (in > 8.0f ? 8.0f : in);
            const float v3 = x - ic2;
            const float v1 = a1 * ic1 + a2 * v3;
            const float v2 = ic2 + a2 * ic1 + a3 * v3;
            ic1 = 2.0f * v1 - ic1;
            ic2 = 2.0f * v2 - ic2;
            lp = v2;
            bp = v1;
            hp = x - k * v1 - v2;
        }
    };

    inline float noise();
    inline float clampf(float v, float lo, float hi) const { return v < lo ? lo : (v > hi ? hi : v); }
    void configureExhaust(int type);
    void popFrame();
    void handleEvents(const ExcitationFrame& f);
    float renderOne(float masterVolume);

    ExcitationRing ring_;
    ExcitationFrame prev_{}, curr_{};
    bool primed_ = false;
    bool haveFrame_ = false;
    double framePhase_ = 0.0;

    uint32_t rng_ = 0x1234567u;
    float masterSmooth_ = 0.0f;

    // Smoothed continuous controls
    float thrSmooth_ = 0.0f;
    float starterSmooth_ = 0.0f;

    // Decaying event envelopes
    float tickInEnv_ = 0.0f, tickExEnv_ = 0.0f;
    float misfireEnv_ = 0.0f, afterfireEnv_ = 0.0f, limiterEnv_ = 0.0f, knockEnv_ = 0.0f;
    uint32_t activeFlags_ = 0;

    // Oscillator phases
    float tickPhaseIn_ = 0.0f, tickPhaseEx_ = 0.0f;
    float starterPhase_ = 0.0f, popPhase_ = 0.0f, knockPhase_ = 0.0f;

    // Mechanical engine-noise layer (crank/cam orders, piston slap, gear whine,
    // cam-drive rustle and cooling-fin ring).
    Svf mechRumble_, mechClatter_, mechSlap_, mechRing_, camRustle_;
    float crankPhase_ = 0.0f, camPhase_ = 0.0f, whinePhase_ = 0.0f;
    float slapEnv_ = 0.0f, slapLowPhase_ = 0.0f;
    float mechGainSmooth_ = 0.0f;
    int paramCounter_ = 0;
    float lastSlap_ = 0.0f;

    // Exhaust path
    Svf exhLp1_, exhLp2_, exhBody_, exhPresence_;
    int exhaustType_ = -1;
    float exhaustGain_ = 0.6f;
    float bodyMix_ = 0.35f;
    float presenceMix_ = 0.0f;
    std::array<float, 4096> waveguide_{};
    int wgPos_ = 0;
    float wgFbLp_ = 0.0f;
    float dcState_ = 0.0f;

    // Intake / mechanical / misc filters
    Svf intakeBand_, intakeWhistle_;
    float intakeNoiseLp_ = 0.0f;
    float chuffLp_ = 0.0f;
    float popLp_ = 0.0f;
    float knockHp_ = 0.0f;
};

}  // namespace xrm
