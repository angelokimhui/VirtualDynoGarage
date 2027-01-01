// JNI bridge: one lock-free telemetry seqlock for Kotlin (polled at 60 FPS) and
// one lock-free SPSC excitation ring for Oboe. No allocation on the physics/audio
// hot paths. Kotlin methods live in com.virtualdynogarage.app.NativeBridge.
#include "audio_engine.h"
#include "engine_sim.h"

#include <android/log.h>
#include <jni.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstring>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include <sys/resource.h>

using namespace xrm;

namespace {

constexpr const char* kTag = "XrmNative";
constexpr int kConfigFields = 45;

void configToFloats(const EngineConfig& c, float* o) {
    int i = 0;
    o[i++] = static_cast<float>(c.boreMm);
    o[i++] = static_cast<float>(c.strokeMm);
    o[i++] = static_cast<float>(c.rodLengthMm);
    o[i++] = static_cast<float>(c.compressionRatio);
    o[i++] = static_cast<float>(c.flywheelInertiaKgM2);
    o[i++] = static_cast<float>(c.intakeRunnerDiaMm);
    o[i++] = static_cast<float>(c.intakeRunnerLengthMm);
    o[i++] = static_cast<float>(c.filterType);
    o[i++] = static_cast<float>(c.venturiMm);
    o[i++] = static_cast<float>(c.mainJetMm);
    o[i++] = static_cast<float>(c.pilotJetMm);
    o[i++] = static_cast<float>(c.needleClip);
    o[i++] = static_cast<float>(c.fuelOctaneRon);
    o[i++] = static_cast<float>(c.camLiftIntakeMm);
    o[i++] = static_cast<float>(c.camLiftExhaustMm);
    o[i++] = static_cast<float>(c.camDurationDeg);
    o[i++] = static_cast<float>(c.camLsaDeg);
    o[i++] = static_cast<float>(c.intakeValveMm);
    o[i++] = static_cast<float>(c.exhaustValveMm);
    o[i++] = static_cast<float>(c.intakeLashMm);
    o[i++] = static_cast<float>(c.exhaustLashMm);
    o[i++] = static_cast<float>(c.valveSpringRateNPerMm);
    o[i++] = static_cast<float>(c.valveSpringPreloadN);
    o[i++] = static_cast<float>(c.cdiType);
    o[i++] = static_cast<float>(c.baseTimingDeg);
    o[i++] = static_cast<float>(c.advanceLowDeg);
    o[i++] = static_cast<float>(c.advanceMidDeg);
    o[i++] = static_cast<float>(c.advanceHighDeg);
    o[i++] = static_cast<float>(c.advanceMidRpm);
    o[i++] = static_cast<float>(c.advanceHighRpm);
    o[i++] = static_cast<float>(c.headerIdMm);
    o[i++] = static_cast<float>(c.headerLengthMm);
    o[i++] = static_cast<float>(c.exhaustType);
    o[i++] = static_cast<float>(c.primaryRatio);
    o[i++] = static_cast<float>(c.gear1);
    o[i++] = static_cast<float>(c.gear2);
    o[i++] = static_cast<float>(c.gear3);
    o[i++] = static_cast<float>(c.gear4);
    o[i++] = static_cast<float>(c.frontSprocket);
    o[i++] = static_cast<float>(c.rearSprocket);
    o[i++] = static_cast<float>(c.totalMassKg);
    o[i++] = static_cast<float>(c.rollingResistance);
    o[i++] = static_cast<float>(c.roadGradePercent);
    o[i++] = static_cast<float>(c.dragCdA);
    o[i++] = static_cast<float>(c.dynoMaxBrakeTorqueNm);
}

void floatsToConfig(const float* v, EngineConfig& c) {
    int i = 0;
    c.boreMm = v[i++];
    c.strokeMm = v[i++];
    c.rodLengthMm = v[i++];
    c.compressionRatio = v[i++];
    c.flywheelInertiaKgM2 = v[i++];
    c.intakeRunnerDiaMm = v[i++];
    c.intakeRunnerLengthMm = v[i++];
    c.filterType = static_cast<int>(v[i++] + 0.5f);
    c.venturiMm = v[i++];
    c.mainJetMm = v[i++];
    c.pilotJetMm = v[i++];
    c.needleClip = static_cast<int>(v[i++] + 0.5f);
    c.fuelOctaneRon = v[i++];
    c.camLiftIntakeMm = v[i++];
    c.camLiftExhaustMm = v[i++];
    c.camDurationDeg = v[i++];
    c.camLsaDeg = v[i++];
    c.intakeValveMm = v[i++];
    c.exhaustValveMm = v[i++];
    c.intakeLashMm = v[i++];
    c.exhaustLashMm = v[i++];
    c.valveSpringRateNPerMm = v[i++];
    c.valveSpringPreloadN = v[i++];
    c.cdiType = static_cast<int>(v[i++] + 0.5f);
    c.baseTimingDeg = v[i++];
    c.advanceLowDeg = v[i++];
    c.advanceMidDeg = v[i++];
    c.advanceHighDeg = v[i++];
    c.advanceMidRpm = v[i++];
    c.advanceHighRpm = v[i++];
    c.headerIdMm = v[i++];
    c.headerLengthMm = v[i++];
    c.exhaustType = static_cast<int>(v[i++] + 0.5f);
    c.primaryRatio = v[i++];
    c.gear1 = v[i++];
    c.gear2 = v[i++];
    c.gear3 = v[i++];
    c.gear4 = v[i++];
    c.frontSprocket = v[i++];
    c.rearSprocket = v[i++];
    c.totalMassKg = v[i++];
    c.rollingResistance = v[i++];
    c.roadGradePercent = v[i++];
    c.dragCdA = v[i++];
    c.dynoMaxBrakeTorqueNm = v[i++];
}

class NativeEngine {
public:
    NativeEngine() : sim_(EngineConfig::preset(0), 0xC0FFEE123456789ULL) {
        cfg_ = EngineConfig::preset(0);
        pendingCfg_ = cfg_;
        thread_ = std::thread([this] { physicsLoop(); });
    }

    ~NativeEngine() {
        threadRun_.store(false, std::memory_order_release);
        active_.store(false, std::memory_order_release);
        if (thread_.joinable()) thread_.join();
        audio_.stop();
    }

    void setActive(bool on) {
        const bool was = active_.load(std::memory_order_acquire);
        if (on == was) return;
        if (on) {
            // Start the low-latency stream before the producer resumes so the
            // excitation ring primes from the first frame of the new session.
            audio_.start();
            active_.store(true, std::memory_order_release);
        } else {
            active_.store(false, std::memory_order_release);
            audio_.stop();
        }
    }

    void setControls(float throttle, float dynoLoad, int gear) {
        throttle_.store(std::clamp(throttle, 0.0f, 1.0f), std::memory_order_relaxed);
        dynoLoad_.store(std::clamp(dynoLoad, 0.0f, 1.0f), std::memory_order_relaxed);
        gear_.store(std::clamp(gear, 0, 4), std::memory_order_relaxed);
    }
    void setRunning(bool r) { running_.store(r, std::memory_order_release); }
    void kick() { kick_.store(true, std::memory_order_release); }
    void setMuted(bool m) { audio_.setMuted(m); }
    void setVolume(float v) { audio_.setVolume(v); }

    void applyConfigFloats(const float* values) {
        EngineConfig c = EngineConfig::preset(0);
        floatsToConfig(values, c);
        {
            std::lock_guard<std::mutex> lk(cfgMutex_);
            pendingCfg_ = EngineConfig::sanitize(c);
            cfg_ = pendingCfg_;
            configDirty_.store(true, std::memory_order_release);
        }
    }

    void runSweep(double* out, int maxValues, int& count, std::string& diag) {
        EngineConfig c;
        {
            std::lock_guard<std::mutex> lk(cfgMutex_);
            c = pendingCfg_;
        }
        const DynoSweepResult res = EngineSim::runDynoSweep(c);
        count = 0;
        for (const auto& p : res.points) {
            if ((count + 1) * kDynoStride > maxValues) break;
            std::memcpy(out + count * kDynoStride, p.data(), sizeof(double) * kDynoStride);
            ++count;
        }
        diag.clear();
        for (const auto& d : res.diagnostics) {
            diag += std::to_string(d.severity);
            diag += '\t';
            diag += d.message;
            diag += '\n';
        }
        std::lock_guard<std::mutex> lk(diagMutex_);
        diagnostics_ = diag;
    }

    std::string diagnostics() {
        std::lock_guard<std::mutex> lk(diagMutex_);
        return diagnostics_;
    }

    bool readSnapshot(double* out) {
        for (int attempt = 0; attempt < 8; ++attempt) {
            const uint32_t s1 = snapSeq_.load(std::memory_order_acquire);
            if (s1 & 1u) continue;
            const int idx = static_cast<int>(s1 & 1u);
            std::memcpy(out, snap_[idx].v.data(), sizeof(double) * kSnapshotFields);
            std::atomic_thread_fence(std::memory_order_acquire);
            const uint32_t s2 = snapSeq_.load(std::memory_order_acquire);
            if (s1 == s2) return true;
        }
        return false;
    }

private:
    struct alignas(64) SnapSlot {
        std::array<double, kSnapshotFields> v{};
    };

    void publish(const Telemetry& t) {
        const uint32_t s = snapSeq_.load(std::memory_order_relaxed);
        snapSeq_.store(s + 1u, std::memory_order_release);
        snap_[s & 1u].v = t.v;
        std::atomic_thread_fence(std::memory_order_release);
        snapSeq_.store(s + 2u, std::memory_order_release);
    }

    void physicsLoop() {
        setpriority(PRIO_PROCESS, 0, -4);  // best effort; ignored if denied
        using clock = std::chrono::steady_clock;
        constexpr auto kStep = std::chrono::nanoseconds(25000);  // 40 kHz RK4
        auto next = clock::now();
        int snapCounter = 0;

        while (threadRun_.load(std::memory_order_acquire)) {
            if (!active_.load(std::memory_order_acquire)) {
                std::this_thread::sleep_for(std::chrono::milliseconds(2));
                next = clock::now();
                continue;
            }
            const auto now = clock::now();
            if (now < next) {
                std::this_thread::sleep_until(next);
                continue;
            }
            int burst = 0;
            while (burst < 80 && clock::now() >= next && active_.load(std::memory_order_acquire) &&
                   threadRun_.load(std::memory_order_acquire)) {
                if (configDirty_.exchange(false, std::memory_order_acq_rel)) {
                    EngineConfig c;
                    {
                        std::lock_guard<std::mutex> lk(cfgMutex_);
                        c = pendingCfg_;
                    }
                    sim_.setConfig(c);
                }
                const bool kickNow = kick_.exchange(false, std::memory_order_acq_rel);
                if (kickNow) {
                    // A kick is only meaningful from rest: hand the solver a stopped
                    // state first so requestKick() can energise the crank pulse, then
                    // latch the running set-point for subsequent steps.
                    sim_.setControls(throttle_.load(std::memory_order_relaxed),
                                     dynoLoad_.load(std::memory_order_relaxed),
                                     gear_.load(std::memory_order_relaxed), false);
                    sim_.requestKick();
                    running_.store(true, std::memory_order_release);
                } else {
                    sim_.setControls(throttle_.load(std::memory_order_relaxed),
                                     dynoLoad_.load(std::memory_order_relaxed),
                                     gear_.load(std::memory_order_relaxed),
                                     running_.load(std::memory_order_acquire));
                }
                sim_.stepFixed();
                audio_.pushFrame(sim_.takeExcitationFrame());
                if (++snapCounter >= 667) {  // ~60 Hz at 40 kHz
                    snapCounter = 0;
                    publish(sim_.telemetry());
                }
                next += kStep;
                ++burst;
            }
            const auto after = clock::now();
            if (after - next > std::chrono::milliseconds(25)) next = after;  // resync after stall
        }
    }

    EngineSim sim_;
    AudioEngine audio_;
    std::thread thread_;
    std::atomic<bool> threadRun_{true};
    std::atomic<bool> active_{false};
    std::atomic<bool> running_{false};
    std::atomic<bool> kick_{false};
    std::atomic<float> throttle_{0.0f};
    std::atomic<float> dynoLoad_{0.0f};
    std::atomic<int> gear_{0};

    std::mutex cfgMutex_;
    EngineConfig cfg_{};
    EngineConfig pendingCfg_{};
    std::atomic<bool> configDirty_{false};

    alignas(64) SnapSlot snap_[2]{};
    std::atomic<uint32_t> snapSeq_{0};

    std::mutex diagMutex_;
    std::string diagnostics_;
};

NativeEngine* fromHandle(jlong h) { return reinterpret_cast<NativeEngine*>(h); }

}  // namespace

extern "C" {

JNIEXPORT jlong JNICALL Java_com_virtualdynogarage_app_NativeBridge_nativeCreate(JNIEnv*, jobject) {
    auto* engine = new NativeEngine();
    return reinterpret_cast<jlong>(engine);
}

JNIEXPORT void JNICALL Java_com_virtualdynogarage_app_NativeBridge_nativeDestroy(JNIEnv*, jobject, jlong h) {
    delete fromHandle(h);
}

JNIEXPORT void JNICALL Java_com_virtualdynogarage_app_NativeBridge_nativeSetActive(JNIEnv*, jobject,
                                                                           jlong h, jboolean on) {
    if (auto* e = fromHandle(h)) e->setActive(on == JNI_TRUE);
}

JNIEXPORT void JNICALL Java_com_virtualdynogarage_app_NativeBridge_nativeSetControls(
    JNIEnv*, jobject, jlong h, jfloat throttle, jfloat dynoLoad, jint gear) {
    if (auto* e = fromHandle(h)) e->setControls(throttle, dynoLoad, gear);
}

JNIEXPORT void JNICALL Java_com_virtualdynogarage_app_NativeBridge_nativeSetRunning(JNIEnv*, jobject,
                                                                            jlong h, jboolean r) {
    if (auto* e = fromHandle(h)) e->setRunning(r == JNI_TRUE);
}

JNIEXPORT void JNICALL Java_com_virtualdynogarage_app_NativeBridge_nativeKick(JNIEnv*, jobject, jlong h) {
    if (auto* e = fromHandle(h)) e->kick();
}

JNIEXPORT void JNICALL Java_com_virtualdynogarage_app_NativeBridge_nativeSetAudio(JNIEnv*, jobject,
                                                                          jlong h, jboolean muted,
                                                                          jfloat volume) {
    if (auto* e = fromHandle(h)) {
        e->setMuted(muted == JNI_TRUE);
        e->setVolume(volume);
    }
}

JNIEXPORT jboolean JNICALL Java_com_virtualdynogarage_app_NativeBridge_nativeGetPreset(
    JNIEnv* env, jobject, jint index, jfloatArray out) {
    if (!out || env->GetArrayLength(out) < kConfigFields) return JNI_FALSE;
    float buf[kConfigFields];
    configToFloats(EngineConfig::preset(static_cast<int>(index)), buf);
    env->SetFloatArrayRegion(out, 0, kConfigFields, buf);
    return JNI_TRUE;
}

JNIEXPORT void JNICALL Java_com_virtualdynogarage_app_NativeBridge_nativeApplyConfig(
    JNIEnv* env, jobject, jlong h, jfloatArray values) {
    auto* e = fromHandle(h);
    if (!e || !values || env->GetArrayLength(values) < kConfigFields) return;
    float buf[kConfigFields];
    env->GetFloatArrayRegion(values, 0, kConfigFields, buf);
    e->applyConfigFloats(buf);
}

JNIEXPORT jboolean JNICALL Java_com_virtualdynogarage_app_NativeBridge_nativeGetSnapshot(
    JNIEnv* env, jobject, jlong h, jdoubleArray out) {
    auto* e = fromHandle(h);
    if (!e || !out || env->GetArrayLength(out) < kSnapshotFields) return JNI_FALSE;
    double buf[kSnapshotFields];
    if (!e->readSnapshot(buf)) return JNI_FALSE;
    env->SetDoubleArrayRegion(out, 0, kSnapshotFields, buf);
    return JNI_TRUE;
}

JNIEXPORT jint JNICALL Java_com_virtualdynogarage_app_NativeBridge_nativeRunDynoSweep(
    JNIEnv* env, jobject, jlong h, jdoubleArray out) {
    auto* e = fromHandle(h);
    if (!e || !out) return 0;
    const int cap = env->GetArrayLength(out);
    std::vector<double> buf(static_cast<size_t>(std::max(0, cap)), 0.0);
    int count = 0;
    std::string diag;
    e->runSweep(buf.data(), cap, count, diag);
    if (count > 0) env->SetDoubleArrayRegion(out, 0, count * kDynoStride, buf.data());
    return count;
}

JNIEXPORT jstring JNICALL Java_com_virtualdynogarage_app_NativeBridge_nativeGetDiagnostics(JNIEnv* env,
                                                                                    jobject,
                                                                                    jlong h) {
    auto* e = fromHandle(h);
    if (!e) return env->NewStringUTF("");
    return env->NewStringUTF(e->diagnostics().c_str());
}

}  // extern "C"
