#include "audio_synth.h"

#include <algorithm>

namespace xrm {
namespace {
inline float lerpf(float a, float b, float t) { return a + (b - a) * t; }
constexpr float kFs = 48000.0f;
constexpr float kTwoPiF = 6.283185307179586f;
constexpr float kPAmbF = 101325.0f;
}  // namespace

AudioSynth::AudioSynth() { reset(); }

void AudioSynth::reset() {
    // Consumer-owned ring positions are reset by recreating the ring state; the
    // producer is paused by NativeEngine while the stream is (re)opened.
    ring_.skipToLatest(0);  // consumer-side flush when the stream is (re)opened
    prev_ = curr_ = ExcitationFrame{};
    primed_ = false;
    haveFrame_ = false;
    framePhase_ = 0.0;
    rng_ = 0x1234567u;
    masterSmooth_ = 0.0f;
    thrSmooth_ = 0.0f;
    starterSmooth_ = 0.0f;
    tickInEnv_ = tickExEnv_ = misfireEnv_ = afterfireEnv_ = limiterEnv_ = knockEnv_ = 0.0f;
    activeFlags_ = 0;
    tickPhaseIn_ = tickPhaseEx_ = starterPhase_ = popPhase_ = knockPhase_ = 0.0f;
    exhLp1_ = exhLp2_ = exhBody_ = Svf{};
    exhaustType_ = -1;
    waveguide_.fill(0.0f);
    wgPos_ = 0;
    wgFbLp_ = 0.0f;
    dcState_ = 0.0f;
    intakeBand_ = intakeWhistle_ = Svf{};
    intakeBand_.set(650.0f, 1.4f, kFs);
    intakeWhistle_.set(1700.0f, 2.4f, kFs);
    intakeNoiseLp_ = chuffLp_ = popLp_ = knockHp_ = 0.0f;
    mechRumble_ = mechClatter_ = mechSlap_ = mechRing_ = camRustle_ = Svf{};
    mechRumble_.set(105.0f, 1.0f, kFs);
    mechClatter_.set(900.0f, 1.2f, kFs);
    mechSlap_.set(185.0f, 2.3f, kFs);
    mechRing_.set(1750.0f, 6.5f, kFs);
    camRustle_.set(3100.0f, 1.4f, kFs);
    crankPhase_ = camPhase_ = whinePhase_ = 0.0f;
    slapEnv_ = slapLowPhase_ = mechGainSmooth_ = lastSlap_ = 0.0f;
    paramCounter_ = 0;
}

inline float AudioSynth::noise() {
    rng_ ^= rng_ << 13;
    rng_ ^= rng_ >> 17;
    rng_ ^= rng_ << 5;
    return (static_cast<float>(rng_ & 0xFFFFFFu) / 8388607.5f) - 1.0f;
}

void AudioSynth::configureExhaust(int type) {
    if (type == exhaustType_) return;
    exhaustType_ = type;
    if (type == 0) {
        // Stock Quiet: heavily baffled chamber, low-passed hum around firing frequency.
        exhLp1_.set(1100.0f, 0.72f, kFs);
        exhLp2_.set(1600.0f, 0.72f, kFs);
        exhBody_.set(165.0f, 2.2f, kFs);
        exhPresence_.set(1800.0f, 0.7f, kFs);
        exhaustGain_ = 0.44f;
        bodyMix_ = 0.32f;
        presenceMix_ = 0.0f;
    } else if (type == 1) {
        // 28 mm dB killer: more upper-mid presence, still controlled.
        exhLp1_.set(2800.0f, 0.72f, kFs);
        exhLp2_.set(3800.0f, 0.72f, kFs);
        exhBody_.set(235.0f, 2.0f, kFs);
        exhPresence_.set(1600.0f, 0.7f, kFs);
        exhaustGain_ = 0.70f;
        bodyMix_ = 0.28f;
        presenceMix_ = 0.16f;
    } else {
        // Open pipe: bright, loud bark with strong low-order pipe resonance. The TPT
        // low-pass stays stable all the way to 11 kHz, preserving the harmonic edge.
        exhLp1_.set(8500.0f, 0.72f, kFs);
        exhLp2_.set(11500.0f, 0.72f, kFs);
        exhBody_.set(340.0f, 1.8f, kFs);
        exhPresence_.set(1400.0f, 0.7f, kFs);
        exhaustGain_ = 1.70f;
        bodyMix_ = 0.20f;
        presenceMix_ = 0.48f;
    }
}

void AudioSynth::handleEvents(const ExcitationFrame& f) {
    if (f.flags & A_TICK_INTAKE) tickInEnv_ = 1.0f;
    if (f.flags & A_TICK_EXHAUST) tickExEnv_ = 1.0f;
    if (f.flags & A_MISFIRE) misfireEnv_ = 1.0f;
    if (f.flags & A_AFTERFIRE) afterfireEnv_ = 1.0f;
    if (f.flags & A_LIMITER_CUT) limiterEnv_ = 1.0f;
    if (f.flags & A_KNOCK) knockEnv_ = 1.0f;
    configureExhaust(f.exhaustType);
}

void AudioSynth::popFrame() {
    ExcitationFrame f;
    if (!ring_.pop(f)) {
        prev_ = curr_;  // hold the last frame without interpolating stale data
        return;
    }
    prev_ = curr_;
    curr_ = f;
    haveFrame_ = true;
    handleEvents(f);
}

void AudioSynth::render(float* out, int numFrames, float masterVolume) {
    if (!out || numFrames <= 0) return;
    for (int i = 0; i < numFrames; ++i) {
        if (!primed_) {
            if (ring_.available() >= kPrimeFrames) {
                ExcitationFrame f;
                if (ring_.pop(f)) {
                    prev_ = curr_ = f;
                    haveFrame_ = true;
                    configureExhaust(f.exhaustType);
                    primed_ = true;
                    framePhase_ = 0.0;
                } else {
                    out[i] = 0.0f;
                    continue;
                }
            } else {
                out[i] = 0.0f;
                continue;
            }
        }
        if (ring_.available() > kHighWater) ring_.skipToLatest(1000);
        framePhase_ += kPhysicsRate / kOutputSampleRate;  // 0.8333 physics frames per output sample
        while (framePhase_ >= 1.0) {
            framePhase_ -= 1.0;
            popFrame();
        }
        out[i] = renderOne(masterVolume);
    }
}

float AudioSynth::renderOne(float masterVolume) {
    if (!haveFrame_) return 0.0f;
    const float a = static_cast<float>(framePhase_);
    const float rpm = lerpf(prev_.rpm, curr_.rpm, a);
    const float throttle = lerpf(prev_.throttle, curr_.throttle, a);
    const float pCyl = lerpf(prev_.cylPressurePa, curr_.cylPressurePa, a);
    const float pExh = lerpf(prev_.exhPressurePa, curr_.exhPressurePa, a);
    const float tExh = lerpf(prev_.exhTempK, curr_.exhTempK, a);
    const float liftIn = lerpf(prev_.intakeLiftMm, curr_.intakeLiftMm, a);
    const float liftEx = lerpf(prev_.exhaustLiftMm, curr_.exhaustLiftMm, a);
    // Interpolate crank phase across the 4*pi wrap without sweeping backwards
    // through the whole cycle (which would create a false piston-slap impulse).
    float cycleAngle = lerpf(prev_.cycleAngleRad, curr_.cycleAngleRad, a);
    if (curr_.cycleAngleRad < prev_.cycleAngleRad - 3.14159265f) {
        cycleAngle = std::fmod(prev_.cycleAngleRad + (curr_.cycleAngleRad + 12.56637061f - prev_.cycleAngleRad) * a, 12.56637061f);
    }
    const float venturi = curr_.venturiMm > 1.0f ? curr_.venturiMm : 20.0f;
    const float headerLen = curr_.headerLengthMm > 50.0f ? curr_.headerLengthMm : 450.0f;
    const float lashIn = curr_.lashIntakeMm;
    const float lashEx = curr_.lashExhaustMm;
    const float knockInt = lerpf(prev_.knockIntegral, curr_.knockIntegral, a);
    const uint32_t flags = curr_.flags;

    // Smooth control envelopes.
    thrSmooth_ += (throttle - thrSmooth_) * 0.0015f;
    const float starterTarget = (flags & A_STARTER) ? 1.0f : 0.0f;
    starterSmooth_ += (starterTarget - starterSmooth_) * (starterTarget > starterSmooth_ ? 0.003f : 0.0006f);
    masterSmooth_ += (masterVolume - masterSmooth_) * 0.001f;

    // Event envelope decay (per 48 kHz sample).
    tickInEnv_ *= 0.9950f;
    tickExEnv_ *= 0.9950f;
    misfireEnv_ *= 0.9972f;
    afterfireEnv_ *= 0.99955f;
    limiterEnv_ *= 0.9965f;
    knockEnv_ *= 0.9980f;

    const bool powered = (flags & (A_RUNNING | A_STARTER | A_KICK)) != 0u;
    const float white = noise();

    // ------------------------------------------------------------------ exhaust
    // Blowdown pulse: high cylinder pressure pushing through the opening exhaust
    // valve is the excitation; no pre-recorded waveform is involved.
    const float gateEx = clampf((liftEx - 0.04f) / 0.75f, 0.0f, 1.0f);
    const float dpBar = (pCyl - pExh) / 1.0e5f;
    float pulse = gateEx * std::tanh(std::max(0.0f, dpBar) / 1.35f);
    const float loadGain = 0.38f + 0.62f * thrSmooth_;
    // Header pressure waves (afterfire combustion) also excite the pipe.
    const float headerWave = clampf((pExh - kPAmbF) / 0.6e5f, -0.4f, 2.5f) * 0.08f;
    const float wgC = std::sqrt(1.4f * 287.0f * clampf(tExh, 650.0f, 1600.0f));
    const int delay = std::max(12, std::min(2048, static_cast<int>(kFs * 2.0f * headerLen * 1e-3f / wgC)));
    const float delayed = waveguide_[static_cast<size_t>((wgPos_ - delay) & 4095)];
    wgFbLp_ += 0.42f * (delayed - wgFbLp_);
    const float popIn = afterfireEnv_ * 1.8f * (0.45f + 0.55f * white);
    const float limiterDip = 1.0f - 0.55f * limiterEnv_;
    const float misfireDip = 1.0f - 0.62f * misfireEnv_;
    const float wgIn = clampf((pulse * 1.5f + headerWave + popIn) * misfireDip * limiterDip, -2.5f, 2.5f);
    const float wgOut = std::tanh(wgIn * 0.80f + wgFbLp_ * 0.86f);
    waveguide_[static_cast<size_t>(wgPos_)] = wgOut;
    wgPos_ = (wgPos_ + 1) & 4095;

    const float pipeDrive = wgOut * loadGain;
    exhLp1_.process(pipeDrive);
    exhLp2_.process(exhLp1_.lp);
    exhBody_.process(pipeDrive);
    exhPresence_.process(pipeDrive);
    // Open pipes keep the high-passed bark; the stock muffler adds none of it.
    const float exhaustOut = (exhLp2_.lp * 0.86f + exhBody_.bp * bodyMix_ + exhPresence_.hp * presenceMix_) *
                             exhaustGain_;

    // ------------------------------------------------------------------- intake
    // Broadband flow noise shaped by two velocity-tracking band-passes. Opening the
    // throttle and shrinking the venturi raise both level and centre frequency.
    // Re-tune velocity-dependent filters every 32 samples (cheap tan() calls, no
    // zipper noise at a 1.5 kHz update rate) instead of every sample.
    if ((paramCounter_++ & 31) == 0) {
        const float centre = clampf((420.0f + rpm * 0.085f) * std::sqrt(20.0f / venturi), 280.0f, 4200.0f);
        intakeBand_.set(centre, 1.35f, kFs);
        intakeWhistle_.set(std::min(centre * 2.4f, 7200.0f), 3.0f, kFs);
        mechClatter_.set(clampf(760.0f + rpm * 0.065f, 620.0f, 1650.0f), 1.25f, kFs);
    }
    const float intakeGate = clampf((liftIn - 0.08f) / 1.4f, 0.18f, 1.0f);
    const float intakeNoise = powered ? white : 0.0f;
    intakeBand_.process(intakeNoise);
    intakeWhistle_.process(intakeNoise * 0.6f);
    intakeNoiseLp_ += 0.25f * (intakeBand_.bp - intakeNoiseLp_);
    const float thrDrive = std::pow(clampf(thrSmooth_, 0.0f, 1.0f), 1.15f);
    const float intakeAmp = powered ? thrDrive * clampf(rpm / 7500.0f, 0.05f, 1.15f) *
                                          std::pow(20.0f / venturi, 0.35f) * (0.30f + 0.70f * intakeGate)
                                    : 0.0f;
    const float intakeOut = (intakeNoiseLp_ * 0.95f + intakeWhistle_.bp * 0.42f) * intakeAmp * 0.58f;

    // -------------------------------------------------------- mechanical ticking
    // Amplitude scales with the actual lash clearance (tighter lash = quieter).
    tickPhaseIn_ += kTwoPiF * 2350.0f / kFs;
    if (tickPhaseIn_ > kTwoPiF) tickPhaseIn_ -= kTwoPiF;
    tickPhaseEx_ += kTwoPiF * 3050.0f / kFs;
    if (tickPhaseEx_ > kTwoPiF) tickPhaseEx_ -= kTwoPiF;
    const float tickAmpIn = 0.30f + lashIn / 0.10f;
    const float tickAmpEx = 0.30f + lashEx / 0.10f;
    const float tickIn = tickInEnv_ * tickAmpIn * (std::sin(tickPhaseIn_) * 0.55f + white * 0.45f);
    const float tickEx = tickExEnv_ * tickAmpEx * (std::sin(tickPhaseEx_) * 0.50f + white * 0.50f);
    const float tickOut = (tickIn + tickEx) * 0.145f;

    // ------------------------------------------- engine mechanical noise layer
    // A single-cylinder air-cooled motor is not just exhaust: crank/cam order hum,
    // broadband crankcase rumble, piston slap at TDC/BDC, timing-chain rustle,
    // primary-gear whine and cooling-fin ring all contribute to its character.
    const float crankHz = clampf(rpm / 60.0f, 0.0f, 260.0f);  // revolutions per second
    const float camHz = crankHz * 0.5f;                        // camshaft / firing order
    crankPhase_ += kTwoPiF * crankHz / kFs;
    if (crankPhase_ > kTwoPiF) crankPhase_ -= kTwoPiF;
    camPhase_ += kTwoPiF * camHz / kFs;
    if (camPhase_ > kTwoPiF) camPhase_ -= kTwoPiF;

    const bool runningNoise = (flags & A_RUNNING) != 0u;
    const float nIn = runningNoise ? white : 0.0f;
    mechRumble_.process(nIn);
    mechClatter_.process(nIn);
    camRustle_.process((flags & (A_RUNNING | A_STARTER | A_KICK)) ? white : 0.0f);

    // Piston slap: direction reversals occur every 180 deg crank. TDC events carry
    // full combustion pressure (stronger), BDC events are lighter. A second-order
    // 185 Hz resonance and a high-Q 1.75 kHz fin/skirt ring colour the impacts.
    const float slapRaw = std::pow(std::max(0.0f, std::cos(2.0f * cycleAngle)), 44.0f);
    const float slapWeight = clampf(0.55f + 0.45f * std::cos(cycleAngle), 0.15f, 1.0f);
    const float slap = slapRaw * slapWeight;
    slapEnv_ *= 0.9915f;
    if (slap > slapEnv_) slapEnv_ = slap;
    const float slapDrive = runningNoise ? (slapEnv_ * 2.2f * white + slap * 1.4f) : 0.0f;
    mechSlap_.process(slapDrive);
    mechRing_.process(runningNoise ? (white * 0.22f + slapEnv_ * 0.85f) : 0.0f);
    lastSlap_ = slap;

    // Primary / balancer gear mesh whine tracks crank speed and fades with revs.
    const float whineF = clampf(crankHz * 31.0f + camHz * 7.0f, 90.0f, 9000.0f);
    whinePhase_ += kTwoPiF * whineF / kFs;
    if (whinePhase_ > kTwoPiF) whinePhase_ -= kTwoPiF;
    const float gearWhine = 0.5f * (std::sin(whinePhase_) + 0.42f * std::sin(2.01f * whinePhase_ + 0.3f) +
                                    0.18f * std::sin(3.02f * whinePhase_ + 1.1f));

    // Low-order throb: crank 1st/2nd orders, cam and firing order harmonics.
    const float orderTone = 0.50f * std::sin(camPhase_) + 0.38f * std::sin(2.0f * camPhase_ + 0.35f) +
                            0.24f * std::sin(2.0f * crankPhase_ + 0.9f) + 0.12f * std::sin(6.0f * crankPhase_);

    const float rpmNorm = clampf(rpm / 9500.0f, 0.0f, 1.3f);
    const float mechLoad = powered ? (0.30f + 0.70f * thrSmooth_) * (0.35f + 0.65f * clampf(rpmNorm, 0.0f, 1.0f)) : 0.0f;
    mechGainSmooth_ += (mechLoad - mechGainSmooth_) * 0.002f;
    const float chainRustle = camRustle_.bp * (0.55f + 0.45f * std::fabs(std::sin(3.0f * camPhase_)));
    const float mechRumbleOut = (mechRumble_.lp * 1.10f + mechRumble_.bp * 0.40f + orderTone * 0.20f) * 0.150f;
    const float mechClatterOut = mechClatter_.bp * 0.050f;
    const float slapOut = mechSlap_.bp * 0.56f + slap * 0.045f;
    const float finRingOut = mechRing_.bp * 0.025f;
    const float rustleOut = chainRustle * 0.018f;
    const float whineOut = gearWhine * 0.030f * std::pow(clampf(rpmNorm, 0.0f, 1.2f), 1.35f) *
                           (0.55f + 0.45f * thrSmooth_);
    const float mechOut = mechGainSmooth_ *
                          (mechRumbleOut + mechClatterOut + slapOut + finRingOut + rustleOut + whineOut);

    // ---------------------------------------------------- starter / kick cranking
    const float fStarter = 52.0f + rpm * 0.085f + 9.0f * clampf(starterSmooth_, 0.0f, 1.0f);
    starterPhase_ += kTwoPiF * fStarter / kFs;
    if (starterPhase_ > kTwoPiF) starterPhase_ -= kTwoPiF;
    const float starterTone = std::sin(starterPhase_) + 0.45f * std::sin(3.02f * starterPhase_) +
                              0.28f * std::sin(7.1f * starterPhase_);
    const float compressionThump = std::pow(std::max(0.0f, std::cos(cycleAngle)), 10.0f);
    chuffLp_ += 0.08f * (white - chuffLp_);
    float starterOut = starterSmooth_ * (starterTone * 0.22f + compressionThump * chuffLp_ * 0.85f +
                                         chuffLp_ * 0.22f) * 0.42f;
    const bool kicking = (flags & A_KICK) != 0u;
    if (kicking) {
        starterOut += 0.30f * (std::sin(starterPhase_ * 0.55f) * 0.5f + chuffLp_ * (0.6f + 0.4f * compressionThump));
    }

    // --------------------------------------- misfire sputter / afterfire backfire
    const float misfireNoiseLp = (chuffLp_ - 0.85f * intakeNoiseLp_) * misfireEnv_ * 0.24f;
    popLp_ += 0.022f * (white - popLp_);
    popPhase_ += kTwoPiF * (46.0f + rpm * 0.0025f) / kFs;
    if (popPhase_ > kTwoPiF) popPhase_ -= kTwoPiF;
    const float popOut = afterfireEnv_ * (popLp_ * 1.45f + std::sin(popPhase_) * 0.55f) * 0.65f;

    // Knock: a short metallic ping only once the induction integral reaches unity.
    float knockOut = 0.0f;
    if (knockInt > 1.0f && powered) {
        knockPhase_ += kTwoPiF * 4300.0f / kFs;
        if (knockPhase_ > kTwoPiF) knockPhase_ -= kTwoPiF;
        const float raw = std::sin(knockPhase_) * knockEnv_;
        knockHp_ = raw - 0.82f * knockHp_;  // simple high-pass-ish shimmer
        knockOut = raw * 0.10f * clampf((knockInt - 0.95f) * 2.0f, 0.0f, 1.0f);
    } else {
        knockPhase_ = 0.0f;
    }

    // ------------------------------------------------------------------ master
    float mix = exhaustOut * 1.15f + intakeOut * 0.85f + mechOut * 1.0f + tickOut + starterOut * 0.90f +
                misfireNoiseLp * 0.45f + popOut * 0.90f + knockOut;
    if (!powered && starterSmooth_ < 0.001f) mix *= 0.0f;
    mix = std::tanh(mix * 1.25f);
    mix = mix * clampf(masterSmooth_, 0.0f, 1.0f);
    dcState_ += 0.0015f * (mix - dcState_);
    return clampf(mix - dcState_, -1.0f, 1.0f);
}

}  // namespace xrm
