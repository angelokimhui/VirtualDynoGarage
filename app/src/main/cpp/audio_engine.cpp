#include "audio_engine.h"

#include <android/log.h>

namespace xrm {
namespace {
constexpr const char* kTag = "XrmAudio";
}

AudioEngine::AudioEngine() = default;

AudioEngine::~AudioEngine() { stop(); }

bool AudioEngine::start() {
    std::lock_guard<std::mutex> lock(lifecycleMutex_);
    if (stream_ && running_.load(std::memory_order_relaxed)) return true;

    synth_.reset();
    oboe::AudioStreamBuilder builder;
    builder.setDirection(oboe::Direction::Output)
        ->setPerformanceMode(oboe::PerformanceMode::LowLatency)
        ->setSharingMode(oboe::SharingMode::Exclusive)
        ->setFormat(oboe::AudioFormat::Float)
        ->setChannelCount(oboe::ChannelCount::Mono)
        ->setSampleRate(static_cast<int32_t>(AudioSynth::kOutputSampleRate))
        ->setUsage(oboe::Usage::Media)
        ->setContentType(oboe::ContentType::Music)
        ->setDataCallback(this)
        ->setErrorCallback(this);

    std::shared_ptr<oboe::AudioStream> stream;
    const oboe::Result result = builder.openStream(stream);
    if (result != oboe::Result::OK || !stream) {
        __android_log_print(ANDROID_LOG_WARN, kTag, "openStream failed: %d", static_cast<int>(result));
        return false;
    }
    // Keep the callback buffer modest for tactile throttle response while leaving
    // enough headroom for budget Android devices.
    stream->setBufferSizeInFrames(stream->getFramesPerBurst() * 2);
    stream_ = stream;
    const oboe::Result startResult = stream_->requestStart();
    if (startResult != oboe::Result::OK) {
        __android_log_print(ANDROID_LOG_WARN, kTag, "requestStart failed: %d",
                            static_cast<int>(startResult));
        stream_->close();
        stream_.reset();
        return false;
    }
    running_.store(true, std::memory_order_relaxed);
    return true;
}

void AudioEngine::stop() {
    std::lock_guard<std::mutex> lock(lifecycleMutex_);
    running_.store(false, std::memory_order_relaxed);
    if (!stream_) return;
    stream_->stop();
    stream_->close();
    stream_.reset();
}

oboe::DataCallbackResult AudioEngine::onAudioReady(oboe::AudioStream* /*stream*/, void* audioData,
                                                  int32_t numFrames) {
    float* out = static_cast<float*>(audioData);
    const float gain = muted_.load(std::memory_order_relaxed) ? 0.0f : volume_.load(std::memory_order_relaxed);
    synth_.render(out, numFrames, gain);
    return oboe::DataCallbackResult::Continue;
}

}  // namespace xrm
