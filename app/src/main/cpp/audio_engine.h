// Oboe (AAudio / OpenSL ES) output stream driving the procedural synthesizer.
#pragma once

#include "audio_synth.h"

#include <oboe/Oboe.h>

#include <atomic>
#include <memory>
#include <mutex>

namespace xrm {

class AudioEngine : public oboe::AudioStreamCallback {
public:
    AudioEngine();
    ~AudioEngine() override;

    // Opens and starts the low-latency output stream. Safe to call repeatedly.
    bool start();
    void stop();
    void setMuted(bool muted) { muted_.store(muted, std::memory_order_relaxed); }
    void setVolume(float v) { volume_.store(v < 0.0f ? 0.0f : (v > 1.0f ? 1.0f : v), std::memory_order_relaxed); }

    // Physics thread -> audio ring.
    bool pushFrame(const ExcitationFrame& f) { return synth_.pushFrame(f); }
    bool isRunning() const { return running_.load(std::memory_order_relaxed); }
    uint32_t bufferedFrames() const { return synth_.bufferedFrames(); }

    // Oboe data callback: real-time safe (no locks, no allocation).
    oboe::DataCallbackResult onAudioReady(oboe::AudioStream* stream, void* audioData,
                                         int32_t numFrames) override;

private:
    AudioSynth synth_;
    std::shared_ptr<oboe::AudioStream> stream_;
    std::mutex lifecycleMutex_;
    std::atomic<bool> running_{false};
    std::atomic<bool> muted_{false};
    std::atomic<float> volume_{0.85f};
};

}  // namespace xrm
