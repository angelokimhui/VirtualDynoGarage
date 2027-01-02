#include "engine_sim.h"

#include <algorithm>
#include <cmath>
#include <cstdarg>
#include <cstdio>
#include <limits>
#include <sstream>
#include <utility>

#ifndef XRM_PILOT_CD
#define XRM_PILOT_CD 0.0095
#endif
#ifndef XRM_IDLE_BYPASS_AREA
#define XRM_IDLE_BYPASS_AREA 0.55e-6
#endif
#ifndef XRM_IAC_ENABLE
#define XRM_IAC_ENABLE 1
#endif

namespace xrm {
namespace {

constexpr double kTwoPi = 2.0 * kPi;
constexpr double kFourPi = 4.0 * kPi;
constexpr double kCriticalRatio = 0.5282817877159556;  // (2/(gamma+1))^(gamma/(gamma-1))
constexpr double kChokedCoeff = 0.040418;              // sqrt(gamma/R) * (2/(gamma+1))^3 for gamma=1.4
constexpr double kSubCoeff = 0.156174;                 // sqrt(2*gamma/(R*(gamma-1)))
constexpr double kWheelRadiusM = 0.285;
constexpr double kDrivetrainEff = 0.88;
constexpr int kAuxMassKg = 6;  // rotating wheels / unsprung equivalent

inline double clampd(double v, double lo, double hi) { return v < lo ? lo : (v > hi ? hi : v); }
inline double smoothstep01(double e0, double e1, double x) {
    double t = clampd((x - e0) / (e1 - e0), 0.0, 1.0);
    return t * t * (3.0 - 2.0 * t);
}
inline double deg2rad(double d) { return d * kPi / 180.0; }
inline double rad2deg(double r) { return r * 180.0 / kPi; }
inline double wrap4pi(double a) {
    double r = std::fmod(a, kFourPi);
    if (r < 0.0) r += kFourPi;
    return r;
}
inline double smoothstep(double e0, double e1, double x) { return smoothstep01(e0, e1, x); }

// Valve separation from the cam as a fraction of peak lift. With the cam closed,
// bounce below 4 % is seating chatter (the lobe has no quietening ramp), not float.
double floatSeverity(double liftM, double camM, double peakM) {
    const double sev = std::max(0.0, liftM - camM) / std::max(1e-6, peakM);
    return camM > 0.0 ? sev : std::max(0.0, sev - 0.04);
}

// Compressible isentropic orifice flow, SI units. areaEff already contains Cd.
double orificeFlow(double p0, double t0, double pb, double areaEff, bool& choked) {
    choked = false;
    if (areaEff <= 0.0 || p0 <= pb + 1e-3) return 0.0;
    const double linear = std::min(1.0, (p0 - pb) / kOrificeLinearDpPa);
    const double pr = clampd((linear < 1.0 ? p0 - kOrificeLinearDpPa : pb) / p0, 0.0, 1.0);
    const double t = std::max(t0, 80.0);
    if (pr <= kCriticalRatio) {
        choked = true;
        return areaEff * (p0 / std::sqrt(t)) * kChokedCoeff;
    }
    const double term = std::pow(pr, 2.0 / kGamma) - std::pow(pr, (kGamma + 1.0) / kGamma);
    return linear * areaEff * (p0 / std::sqrt(t)) * kSubCoeff * std::sqrt(std::max(0.0, term));
}

std::string fmt(const char* f, ...) {
    char buf[512];
    va_list args;
    va_start(args, f);
    std::vsnprintf(buf, sizeof(buf), f, args);
    va_end(args);
    return std::string(buf);
}

struct SteadyPoint {
    double rpm = 0, torque = 0, power = 0, ve = 0, afr = 0, chtC = 0, egtC = 0;
    double knockMargin = 10, knockIntegral = 0, mapKpa = 0, backpressure = 0;
    double exhChoked = 0, intakeChoked = 0, floatSeverity = 0, misfireRate = 0;
    double advanceDeg = 0, meanPistonSpeed = 0, covPct = 0, airboxVacKpa = 0, intakeMach = 0;
    bool valid = false;
};

}  // namespace

// ============================================================================
// Configuration presets / sanitising / gearing
// ============================================================================
EngineConfig EngineConfig::preset(int index) {
    EngineConfig c{};
    if (index == 1) {
        // Street / Touring: mild big-bore, cam, carb and exhaust with stock CDI replaced.
        c.boreMm = 56.0;
        c.strokeMm = 55.5;
        c.compressionRatio = 10.0;
        c.flywheelInertiaKgM2 = 0.0065;
        c.intakeRunnerDiaMm = 26.0;
        c.intakeRunnerLengthMm = 130.0;
        c.filterType = 1;
        c.venturiMm = 21.0;
        c.mainJetMm = 0.99;
        c.pilotJetMm = 0.38;
        c.needleClip = 3;
        c.fuelOctaneRon = 96.0;
        c.camLiftIntakeMm = 6.8;
        c.camLiftExhaustMm = 6.2;
        c.camDurationDeg = 232.0;
        c.camLsaDeg = 103.0;
        c.intakeValveMm = 25.5;
        c.exhaustValveMm = 22.0;
        c.valveSpringRateNPerMm = 40.0;
        c.valveSpringPreloadN = 220.0;
        c.cdiType = 1;
        c.baseTimingDeg = 9.0;
        c.advanceLowDeg = 2.0;
        c.advanceMidDeg = 16.0;
        c.advanceHighDeg = 20.0;
        c.headerIdMm = 27.0;
        c.headerLengthMm = 480.0;
        c.exhaustType = 1;
        c.gear1 = 2.80;
        c.gear2 = 1.80;
        c.gear3 = 1.30;
        c.gear4 = 1.00;
        c.frontSprocket = 14.0;
        c.rearSprocket = 39.0;
        c.totalMassKg = 175.0;
        c.dynoMaxBrakeTorqueNm = 120.0;
    } else if (index == 2) {
        // Race / Open Spec: maximum displacement, big valve head, racing CDI, open pipe.
        c.boreMm = 63.0;
        c.strokeMm = 58.0;
        c.rodLengthMm = 105.0;
        c.compressionRatio = 12.3;
        c.flywheelInertiaKgM2 = 0.0045;
        c.intakeRunnerDiaMm = 32.0;
        c.intakeRunnerLengthMm = 75.0;
        c.filterType = 2;
        c.venturiMm = 30.0;
        c.mainJetMm = 1.37;
        c.pilotJetMm = 0.65;
        c.needleClip = 4;
        c.fuelOctaneRon = 100.0;
        c.camLiftIntakeMm = 8.8;
        c.camLiftExhaustMm = 8.2;
        c.camDurationDeg = 285.0;
        c.camLsaDeg = 100.0;
        c.intakeValveMm = 30.0;
        c.exhaustValveMm = 26.0;
        c.intakeLashMm = 0.05;
        c.exhaustLashMm = 0.08;
        c.valveSpringRateNPerMm = 55.0;
        c.valveSpringPreloadN = 300.0;
        c.cdiType = 1;
        c.baseTimingDeg = 10.0;
        c.advanceLowDeg = 3.0;
        c.advanceMidDeg = 17.0;
        c.advanceHighDeg = 22.0;
        c.headerIdMm = 34.0;
        c.headerLengthMm = 550.0;
        c.exhaustType = 2;
        c.primaryRatio = 3.20;
        c.gear1 = 2.90;
        c.gear2 = 1.90;
        c.gear3 = 1.35;
        c.gear4 = 1.00;
        c.frontSprocket = 14.0;
        c.rearSprocket = 41.0;
        c.totalMassKg = 165.0;
        c.dynoMaxBrakeTorqueNm = 140.0;
    }
    // index 0 and unknown indices: stock baseline (127.1 cc air-cooled single, 54.0 x 55.5 mm, 9.1:1)
    return sanitize(c);
}

EngineConfig EngineConfig::sanitize(EngineConfig c) {
    c.boreMm = clampd(c.boreMm, 50.0, 63.0);
    c.strokeMm = clampd(c.strokeMm, 49.5, 58.0);
    c.rodLengthMm = clampd(c.rodLengthMm, 85.0, 125.0);
    c.compressionRatio = clampd(c.compressionRatio, 8.5, 13.5);
    c.flywheelInertiaKgM2 = clampd(c.flywheelInertiaKgM2, 0.002, 0.020);
    c.intakeRunnerDiaMm = clampd(c.intakeRunnerDiaMm, 18.0, 36.0);
    c.intakeRunnerLengthMm = clampd(c.intakeRunnerLengthMm, 40.0, 300.0);
    c.filterType = std::clamp(c.filterType, 0, 2);
    c.venturiMm = clampd(c.venturiMm, 19.0, 34.0);
    c.mainJetMm = clampd(c.mainJetMm, 0.60, 1.80);
    c.pilotJetMm = clampd(c.pilotJetMm, 0.20, 0.65);
    c.needleClip = std::clamp(c.needleClip, 1, 5);
    c.fuelOctaneRon = clampd(c.fuelOctaneRon, 91.0, 102.0);
    c.camLiftIntakeMm = clampd(c.camLiftIntakeMm, 4.0, 10.0);
    c.camLiftExhaustMm = clampd(c.camLiftExhaustMm, 4.0, 10.0);
    c.camDurationDeg = clampd(c.camDurationDeg, 180.0, 300.0);
    c.camLsaDeg = clampd(c.camLsaDeg, 90.0, 120.0);
    c.intakeValveMm = clampd(c.intakeValveMm, 20.0, 32.0);
    c.exhaustValveMm = clampd(c.exhaustValveMm, 18.0, 28.0);
    c.intakeLashMm = clampd(c.intakeLashMm, 0.03, 0.15);
    c.exhaustLashMm = clampd(c.exhaustLashMm, 0.03, 0.15);
    c.valveSpringRateNPerMm = clampd(c.valveSpringRateNPerMm, 15.0, 55.0);
    c.valveSpringPreloadN = clampd(c.valveSpringPreloadN, 80.0, 320.0);
    c.cdiType = std::clamp(c.cdiType, 0, 1);
    c.baseTimingDeg = clampd(c.baseTimingDeg, 5.0, 20.0);
    c.advanceLowDeg = clampd(c.advanceLowDeg, 0.0, 20.0);
    c.advanceMidDeg = clampd(c.advanceMidDeg, 0.0, 30.0);
    c.advanceHighDeg = clampd(c.advanceHighDeg, 0.0, 30.0);
    c.advanceMidRpm = clampd(c.advanceMidRpm, 1500.0, 7000.0);
    c.advanceHighRpm = clampd(c.advanceHighRpm, c.advanceMidRpm + 500.0, 13000.0);
    c.headerIdMm = clampd(c.headerIdMm, 20.0, 40.0);
    c.headerLengthMm = clampd(c.headerLengthMm, 250.0, 900.0);
    c.exhaustType = std::clamp(c.exhaustType, 0, 2);
    c.primaryRatio = clampd(c.primaryRatio, 2.0, 5.0);
    c.gear1 = clampd(c.gear1, 0.7, 4.5);
    c.gear2 = clampd(c.gear2, 0.7, 3.5);
    c.gear3 = clampd(c.gear3, 0.7, 2.4);
    c.gear4 = clampd(c.gear4, 0.65, 2.0);
    c.frontSprocket = clampd(c.frontSprocket, 10.0, 20.0);
    c.rearSprocket = clampd(c.rearSprocket, 25.0, 55.0);
    c.totalMassKg = clampd(c.totalMassKg, 80.0, 280.0);
    c.rollingResistance = clampd(c.rollingResistance, 0.005, 0.040);
    c.roadGradePercent = clampd(c.roadGradePercent, -15.0, 20.0);
    c.dragCdA = clampd(c.dragCdA, 0.30, 1.00);
    c.dynoMaxBrakeTorqueNm = clampd(c.dynoMaxBrakeTorqueNm, 40.0, 250.0);
    // Physical sanity: rod must clear the crank throw by a generous margin.
    c.rodLengthMm = std::max(c.rodLengthMm, c.strokeMm * 1.45);
    return c;
}

double EngineConfig::gearRatio(int gear) const {
    switch (gear) {
        case 1: return gear1;
        case 2: return gear2;
        case 3: return gear3;
        case 4: return gear4;
        default: return 0.0;
    }
}

double EngineConfig::overallRatio(int gear) const {
    if (gear < 1 || gear > 4) return 0.0;
    return primaryRatio * gearRatio(gear) * (rearSprocket / std::max(1.0, frontSprocket));
}

// ============================================================================
// EngineSim construction / derived geometry
// ============================================================================
EngineSim::EngineSim() : EngineSim(EngineConfig::preset(0)) {}

EngineSim::EngineSim(const EngineConfig& cfg, uint64_t seed) {
    cfg_ = EngineConfig::sanitize(cfg);
    derive();
    reset(cfg_, seed);
}

void EngineSim::reset(const EngineConfig& cfg, uint64_t seed) {
    cfg_ = EngineConfig::sanitize(cfg);
    derive();
    rngState_ = seed ? seed : 0x9E3779B97F4A7C15ULL;
    simTime_ = 0.0;
    throttle_ = 0.0;
    dynoLoad_ = 0.0;
    gear_ = 0;
    running_ = false;
    starterEngaged_ = false;
    kickActive_ = false;
    kickTimer_ = 0.0;
    speedLocked_ = false;
    lockOmega_ = 0.0;
    limiterActive_ = false;
    idleValvePos_ = 0.70;
    idleIntegral_ = 0.70;
    idleTargetRpm_ = 1760.0;
    lastSparkCycle_ = -1;
    lastIvcAbs_ = -1.0;
    accStarted_ = false;
    afterIvc_ = false;
    completedCycles_ = 0;
    afterfireCooldown_ = 0.0;
    eventFlags_ = 0;
    misfireLastCycle_ = false;
    afterfireTotal_ = 0;
    knockAnnounced_ = false;
    comb_ = CombustionState{};
    lastCycle_ = CycleStats{};
    resetCycleAccumulators();
    resetState();
}

void EngineSim::resetState() {
    y_.fill(0.0);

    // theta = 2*pi is the start of the intake stroke (TDC overlap). This lets the
    // starter draw a fresh charge and fire on its first compression.
    const double theta = kTwoPi;
    y_[THETA] = theta;
    y_[OMEGA] = 0.0;
    y_[CHT] = kTAmb;
    y_[EGT] = kTAmb;
    y_[KNOCK] = 0.0;
    y_[VIN_L] = y_[VIN_V] = y_[VEX_L] = y_[VEX_V] = 0.0;

    auto fillVolume = [&](int base, double volume, double p, double t) {
        const double m = p * volume / (kGasR * t);
        y_[base + 0] = m;
        y_[base + 1] = m * kCv * t;
        y_[base + 2] = m;  // fresh air
        y_[base + 3] = 0.0;
    };
    fillVolume(AIR_M, d_.airboxVolume, kPAmb, kTAmb);
    fillVolume(INT_M, d_.intakeVolume, kPAmb, kTAmb);
    fillVolume(CYL_M, cylinderVolumeAt(theta), kPAmb, kTAmb);
    fillVolume(EXH_M, d_.headerVolume, kPAmb, kTAmb);

    prevTheta_ = theta;
    prevLiftIn_ = prevLiftEx_ = 0.0;
    lastGasTorque_ = 0.0;
    lastFricTorque_ = 0.0;
    ivcP_ = kPAmb;
    ivcT_ = kTAmb;
    ivcChargeCool_ = 1.0;
    ivcAir_ = 0.0;
    ivcFuel_ = 0.0;
    ivcResidual_ = 0.0;
}

void EngineSim::derive() {
    Derived d{};
    d.bore = cfg_.boreMm * 1e-3;
    d.stroke = cfg_.strokeMm * 1e-3;
    d.rod = cfg_.rodLengthMm * 1e-3;
    d.crankRadius = d.stroke * 0.5;
    d.pistonArea = 0.25 * kPi * d.bore * d.bore;
    d.displacement = d.pistonArea * d.stroke;
    d.clearanceVolume = d.displacement / (cfg_.compressionRatio - 1.0);

    const double runnerD = cfg_.intakeRunnerDiaMm * 1e-3;
    d.intakeRunnerArea = 0.25 * kPi * runnerD * runnerD;
    d.intakeVolume = d.intakeRunnerArea * (cfg_.intakeRunnerLengthMm * 1e-3) * 1.12 + 8.0e-6;

    const double headerD = cfg_.headerIdMm * 1e-3;
    d.headerArea = 0.25 * kPi * headerD * headerD;
    d.headerLengthM = cfg_.headerLengthMm * 1e-3;
    d.headerVolume = d.headerArea * d.headerLengthM * 1.15 + 6.0e-6;

    // Air filter / airbox effective flow area (already multiplied by Cd).
    if (cfg_.filterType == 0) {
        d.airboxVolume = 0.00090;
        d.filterEffA = 0.000150;
    } else if (cfg_.filterType == 1) {
        d.airboxVolume = 0.00032;
        d.filterEffA = 0.000250;
    } else {
        d.airboxVolume = 0.00010;
        d.filterEffA = 0.000390;
    }

    const double venturiD = cfg_.venturiMm * 1e-3;
    d.venturiArea = 0.25 * kPi * venturiD * venturiD;
    d.venturiEffA = 0.78 * d.venturiArea;
    d.idleBypassEffA = XRM_IDLE_BYPASS_AREA;  // fixed idle air screw / bypass port
    if (cfg_.exhaustType == 0) {
        d.exhaustEffA = 3.4e-4;  // quiet baffled muffler
    } else if (cfg_.exhaustType == 1) {
        d.exhaustEffA = 5.2e-4;  // 28 mm dB killer
    } else {
        d.exhaustEffA = 9.5e-4;  // open pipe
    }

    d.intakeValveDia = cfg_.intakeValveMm * 1e-3;
    d.exhaustValveDia = cfg_.exhaustValveMm * 1e-3;
    const double inPortD = d.intakeValveDia * 0.85;
    const double exPortD = d.exhaustValveDia * 0.85;
    d.intakePortArea = 0.25 * kPi * inPortD * inPortD;
    d.exhaustPortArea = 0.25 * kPi * exPortD * exPortD;

    d.intakeLift = cfg_.camLiftIntakeMm * 1e-3;
    d.exhaustLift = cfg_.camLiftExhaustMm * 1e-3;
    d.lsaRad = deg2rad(cfg_.camLsaDeg);
    d.intakeDurRad = deg2rad(cfg_.camDurationDeg);
    d.exhaustDurRad = deg2rad(cfg_.camDurationDeg + 8.0);
    d.intakeCenter = kTwoPi + d.lsaRad;
    d.exhaustCenter = kTwoPi - d.lsaRad;
    d.ivcCycleAngle = d.intakeCenter + 0.5 * d.intakeDurRad;
    d.intakeLash = cfg_.intakeLashMm * 1e-3;
    d.exhaustLash = cfg_.exhaustLashMm * 1e-3;
    d.springK = cfg_.valveSpringRateNPerMm * 1000.0;
    d.springPreload = cfg_.valveSpringPreloadN;
    const double inDiaRatio = d.intakeValveDia / 0.025;
    const double exDiaRatio = d.exhaustValveDia / 0.0215;
    d.valveMassIn = 0.036 * inDiaRatio * inDiaRatio;
    d.valveMassEx = 0.040 * exDiaRatio * exDiaRatio;
    d.cdiLimiterRpm = (cfg_.cdiType == 0) ? 9000.0 : 12800.0;
    d.cdiAdvanceScale = 1.0;
    d.chtCap = 2400.0;
    d.exhaustPipePerimeter = kPi * headerD;

    d.overall[0] = 0.0;
    d.reflectedInertia[0] = 0.0;
    for (int g = 1; g <= 4; ++g) {
        d.overall[g] = cfg_.overallRatio(g);
        const double r = d.overall[g];
        d.reflectedInertia[g] = (cfg_.totalMassKg + kAuxMassKg) * kWheelRadiusM * kWheelRadiusM / (r * r);
    }
    // Substeps needed to keep the explicit solver stable at the two stiffest
    // restrictions: carburettor (airbox and runner in series) and muffler exit.
    auto stableDp = [](double area, double volume, double temp) {
        const double g = kGamma * area * kSimulationStepSeconds / (2.0 * volume);
        return 2.0 * kPAmb * kGasR * temp * g * g;
    };
    const double carbVolume = 1.0 / (1.0 / d.airboxVolume + 1.0 / d.intakeVolume);
    const double need = std::max(stableDp(d.venturiEffA, carbVolume, kTAmb),
                                 stableDp(d.exhaustEffA, d.headerVolume, 900.0));
    d.substeps = std::clamp(static_cast<int>(std::ceil(std::sqrt(need / kOrificeLinearDpPa))), 1,
                            kMaxSubsteps);
    d_ = d;
}

void EngineSim::setConfig(const EngineConfig& cfg) {
    cfg_ = EngineConfig::sanitize(cfg);
    derive();
}

void EngineSim::preheat(double chtK, double egtK) {
    y_[CHT] = clampd(chtK, 180.0, 800.0);
    y_[EGT] = clampd(egtK, 180.0, 1600.0);
}

void EngineSim::settleThermals(double relax) {
    if (!lastCycle_.valid) return;
    const double omega = speedLocked_ ? lockOmega_ : y_[OMEGA];
    const double target = kTAmb + lastCycle_.heatToChtW / coolingConductanceWPerK(omega);
    preheat(y_[CHT] + relax * (target - y_[CHT]), lastCycle_.exhGasTempK);
}

void EngineSim::resetCycleAccumulators() {
    accMapInt_ = 0.0;
    accAirboxInt_ = 0.0;
    accExhTempInt_ = 0.0;
    accWork_ = 0.0;
    accFricWork_ = 0.0;
    accTime_ = 0.0;
    accAir_ = 0.0;
    accFuelIn_ = 0.0;
    accExhGaugeInt_ = 0.0;
    accExhChokedTime_ = 0.0;
    accIntakeChokedTime_ = 0.0;
    accPeakPressure_ = 0.0;
    accKnockMax_ = 0.0;
    accFloatSeverity_ = 0.0;
    accMisfires_ = 0.0;
    accAfterfires_ = 0.0;
    accResidual_ = 0.0;
    accHeatToCht_ = 0.0;
}

// ============================================================================
// Controls and kinematic helpers
// ============================================================================
void EngineSim::setControls(double throttle, double dynoLoad, int gear, bool running) {
    throttle_ = clampd(throttle, 0.0, 1.0);
    dynoLoad_ = clampd(dynoLoad, 0.0, 1.0);
    gear_ = std::clamp(gear, 0, 4);
    if (running && !running_) {
        running_ = true;
        starterEngaged_ = !speedLocked_;
        limiterActive_ = false;
    } else if (!running && running_) {
        running_ = false;
        starterEngaged_ = false;
        kickActive_ = false;
        kickTimer_ = 0.0;
        limiterActive_ = false;
    }
}

void EngineSim::requestKick() {
    if (running_ || speedLocked_) return;
    running_ = true;
    starterEngaged_ = false;
    kickActive_ = true;
    kickTimer_ = 0.16;
    limiterActive_ = false;
}

void EngineSim::setSpeedLock(bool enabled, double rpm) {
    speedLocked_ = enabled;
    if (enabled) {
        lockOmega_ = std::max(0.0, rpm) * kTwoPi / 60.0;
        y_[OMEGA] = lockOmega_;
        starterEngaged_ = false;
        kickActive_ = false;
        kickTimer_ = 0.0;
        limiterActive_ = std::max(0.0, rpm) >= d_.cdiLimiterRpm;
    } else {
        lockOmega_ = 0.0;
    }
}

double EngineSim::cylinderVolumeAt(double theta) const {
    const double r = d_.crankRadius;
    const double l = d_.rod;
    const double sn = std::sin(theta);
    const double cs = std::cos(theta);
    const double under = std::sqrt(std::max(1e-12, l * l - r * r * sn * sn));
    const double s = r * (1.0 - cs) + (l - under);
    return d_.clearanceVolume + d_.pistonArea * s;
}

double EngineSim::dVdThetaAt(double theta) const {
    const double r = d_.crankRadius;
    const double l = d_.rod;
    const double sn = std::sin(theta);
    const double cs = std::cos(theta);
    const double q = std::sqrt(std::max(1e-12, l * l - r * r * sn * sn));
    const double ds = r * sn * (1.0 + r * cs / q);
    return d_.pistonArea * ds;
}

double EngineSim::d2VdTheta2At(double theta) const {
    const double r = d_.crankRadius;
    const double l = d_.rod;
    const double sn = std::sin(theta);
    const double cs = std::cos(theta);
    const double q2 = std::max(1e-12, l * l - r * r * sn * sn);
    const double q = std::sqrt(q2);
    const double cos2 = cs * cs - sn * sn;
    const double d2s = r * cs + r * r * cos2 / q + std::pow(r, 4) * sn * sn * cs * cs / (q2 * q);
    return d_.pistonArea * d2s;
}

double EngineSim::pistonPosAt(double theta) const {
    return (cylinderVolumeAt(theta) - d_.clearanceVolume) / d_.pistonArea;
}

void EngineSim::kinematicsAt(double theta, double omega, double alpha, double& pos, double& vel,
                             double& acc, double& rodAngle) const {
    const double r = d_.crankRadius;
    const double l = d_.rod;
    const double sn = std::sin(theta);
    const double cs = std::cos(theta);
    const double q = std::sqrt(std::max(1e-12, l * l - r * r * sn * sn));
    const double s = r * (1.0 - cs) + (l - q);
    const double ds = r * sn * (1.0 + r * cs / q);
    const double cos2 = cs * cs - sn * sn;
    const double d2s = r * cs + r * r * cos2 / q + std::pow(r, 4) * sn * sn * cs * cs / (q * q * q);
    pos = s;
    vel = ds * omega;
    acc = d2s * omega * omega + ds * alpha;
    rodAngle = std::asin(clampd((r / l) * sn, -0.95, 0.95));
}

double EngineSim::advanceRadAt(double omega) const {
    const double rpm = std::max(0.0, omega * 60.0 / kTwoPi);
    double curve;
    if (rpm <= cfg_.advanceMidRpm) {
        const double x = clampd(rpm / std::max(1.0, cfg_.advanceMidRpm), 0.0, 1.0);
        curve = cfg_.advanceLowDeg + (cfg_.advanceMidDeg - cfg_.advanceLowDeg) * x;
    } else if (rpm <= cfg_.advanceHighRpm) {
        const double x = (rpm - cfg_.advanceMidRpm) / std::max(1.0, cfg_.advanceHighRpm - cfg_.advanceMidRpm);
        curve = cfg_.advanceMidDeg + (cfg_.advanceHighDeg - cfg_.advanceMidDeg) * x;
    } else {
        curve = cfg_.advanceHighDeg;
    }
    const double total = (cfg_.baseTimingDeg + curve) * d_.cdiAdvanceScale;
    return deg2rad(clampd(total, 0.0, 55.0));
}

double EngineSim::frictionTorqueAt(double omega, double peakPressurePa) const {
    const double rpm = std::abs(omega) * 60.0 / kTwoPi;
    const double sp = d_.stroke * std::abs(omega) / kPi;  // mean piston speed, m/s
    const double pmaxBar = clampd(peakPressurePa / 1e5, 1.0, 120.0);
    const double fmepBar = 0.28 + 0.0045 * pmaxBar + 0.050 * sp + 0.00060 * sp * sp +
                           0.0008 * cfg_.valveSpringRateNPerMm * (rpm / 1000.0);
    const double dryFactor = smoothstep01(0.0, 4.0, std::abs(omega));
    return fmepBar * 1e5 * d_.displacement / kFourPi * dryFactor;
}

double EngineSim::coolingConductanceWPerK(double omega) const {
    const double rpm = std::max(0.0, omega * 60.0 / kTwoPi);
    return 12.0 + 0.00155 * rpm;  // finned air-cooled head, ram-air assisted
}

// Woschni: h = 3.26 B^-0.2 p[kPa]^0.8 T^-0.55 w^0.8, with
// w = 6.18 Sp during gas exchange, 2.28 Sp with the valves closed, plus the
// combustion term 3.24e-3 (Vd Tr / pr Vr)(p - p_motored) after the spark.
double EngineSim::woschniCoeff(double theta, double omega, double pCyl, double tCyl) const {
    const double sp = d_.stroke * std::abs(omega) / kPi;
    const double cycle = wrap4pi(theta);
    const double evo = d_.exhaustCenter - 0.5 * d_.exhaustDurRad;
    const bool closedValves = cycle >= d_.ivcCycleAngle || cycle < evo;
    double w = (closedValves ? 2.28 : 6.18) * sp;
    if (closedValves && comb_.active && !comb_.misfired && theta >= comb_.sparkTheta) {
        const double vr = cylinderVolumeAt(d_.ivcCycleAngle);
        const double pm = ivcP_ * std::pow(vr / cylinderVolumeAt(theta), kUnburnedPolytropic);
        w += 3.24e-3 * d_.displacement * ivcT_ / (ivcP_ * vr) * std::max(0.0, pCyl - pm);
    }
    return clampd(3.26 * std::pow(d_.bore, -0.2) * std::pow(std::max(pCyl, 1.0e4) / 1000.0, 0.8) *
                      std::pow(std::max(tCyl, 300.0), -0.55) * std::pow(std::max(w, 1.0), 0.8),
                  40.0, 4800.0);
}

double EngineSim::gasTorqueAt(const double* y) const {
    const double theta = y[THETA];
    const double m = std::max(y[CYL_M], 1e-12);
    const double volume = cylinderVolumeAt(theta);
    const double p = (kGamma - 1.0) * y[CYL_U] / volume;
    if (!(p > 0.0) || !std::isfinite(p)) return 0.0;
    (void)m;
    return (p - kPAmb) * dVdThetaAt(theta);
}

// ============================================================================
// Valve train: cam command + spring/mass/contact dynamics
// ============================================================================
void EngineSim::camCommand(double theta, double omega, double alpha, bool intake,
                           double& y, double& dy, double& d2y) const {
    (void)omega;
    (void)alpha;
    const double cycle = wrap4pi(theta);
    const double center = intake ? d_.intakeCenter : d_.exhaustCenter;
    const double half = 0.5 * (intake ? d_.intakeDurRad : d_.exhaustDurRad);
    const double lift = intake ? d_.intakeLift : d_.exhaustLift;
    const double lash = intake ? d_.intakeLash : d_.exhaustLash;
    const double d = std::remainder(cycle - center, kFourPi);
    y = dy = d2y = 0.0;
    if (std::abs(d) < half) {
        const double k = kPi / half;
        const double arg = kPi + k * d;  // 0 at opening, pi at nose, 2*pi at closing
        // Harmonic cam profile: raised cosine plus a sin^2 term. Fuller flanks than
        // a pure sine-squared lobe, single peak equal to the configured lift, zero
        // velocity and finite acceleration at the seats.
        constexpr double b = kCamHarmonic;
        const double sa = std::sin(arg);
        const double ca = std::cos(arg);
        const double s2 = sa * sa;
        const double raw = lift * (0.5 * (1.0 - ca) + b * s2);
        if (raw > lash) {
            y = raw - lash;
            dy = lift * (0.5 * sa + 2.0 * b * sa * ca) * k;
            d2y = lift * (0.5 * ca + 2.0 * b * (ca * ca - s2)) * k * k;
        }
    }
}

double EngineSim::valveFlowArea(double valveDia, double portArea, double lift) const {
    if (lift <= 1e-7) return 0.0;
    const double curtain = kPi * valveDia * lift;
    const double geom = std::min(curtain, portArea);
    return 0.72 * geom;
}

void EngineSim::valveDerivs(bool intake, double l, double v, double camY, double camDY,
                            double camD2Y, double omega, double alpha, double pCyl, double pPort,
                            double& dl, double& dv) const {
    constexpr double kContact = 6.0e6;   // N/m, bucket-to-cam Hertzian contact stiffness
    constexpr double kContactC = 260.0;  // N s/m
    constexpr double kSeat = 1.5e7;      // N/m, seat and valve spring seat stiffness
    constexpr double kSeatC = 220.0;     // N s/m
    const double m = intake ? d_.valveMassIn : d_.valveMassEx;
    const double dia = intake ? d_.intakeValveDia : d_.exhaustValveDia;
    const double areaHead = 0.25 * kPi * dia * dia;

    const double camV = camDY * omega;
    const double camA = camD2Y * omega * omega + camDY * alpha;
    (void)camA;

    // The cam can only push the valve open. If the valve tries to open faster than
    // the receding cam profile, the penalty force vanishes and float/valve bounce
    // evolves freely under spring, seat and gas loads.
    double contact = 0.0;
    const double pen = camY - l;
    if (pen > 0.0) contact = kContact * pen + kContactC * std::max(0.0, camV - v);

    double seat = 0.0;
    if (l <= 0.0) seat = kSeat * (-l) - kSeatC * std::min(0.0, v);

    // Both valves open into the chamber: port pressure pushes them open, cylinder
    // pressure pushes them closed. During blowdown this helps seat the exhaust valve.
    const double fGas = (pPort - pCyl) * areaHead * 0.9;
    const double fSpring = d_.springPreload + d_.springK * l;
    const double a = (contact + seat + fGas - fSpring) / m;
    dl = v;
    dv = a;
}

// ============================================================================
// Gas dynamics: compressible flows and carburettor fuel circuits
// ============================================================================
void EngineSim::flowsFromState(const double* y, FlowState& f) const {
    const double volumes[4] = {d_.airboxVolume, d_.intakeVolume, cylinderVolumeAt(y[THETA]),
                               d_.headerVolume};
    const int bases[4] = {AIR_M, INT_M, CYL_M, EXH_M};
    f = FlowState{};
    for (int i = 0; i < 4; ++i) {
        const double m = std::max(y[bases[i]], 1e-12);
        f.p[i] = clampd((kGamma - 1.0) * y[bases[i] + 1] / volumes[i], 50.0, 5.0e7);
        f.T[i] = clampd(y[bases[i] + 1] / (m * kCv), 120.0, 4500.0);
    }
    f.cylVol = volumes[2];

    bool choked = false;
    // Ambient <-> airbox through air filter.
    if (f.p[0] < kPAmb) {
        const double md = orificeFlow(kPAmb, kTAmb, f.p[0], d_.filterEffA, choked);
        f.airFilter = md;  // positive: ambient -> airbox
        f.filterChoked = choked;
    } else {
        const double md = orificeFlow(f.p[0], f.T[0], kPAmb, d_.filterEffA, choked);
        f.airFilter = -md;  // negative: airbox -> ambient (reversion)
        f.filterChoked = choked;
    }

    // Venturi + throttle plate in series: the smaller effective area dominates.
    // Equivalent throttle restriction for a cable-operated piston/slide carb
    // (PZ27-style, not CV): throttle position directly opens the slide/needle.
    // Nearly closed at 0 % (0.4 deg stop) and fully open at 100 %; idle air is
    // supplied by the IAC bypass below.
    const double beta = deg2rad(0.4 + 89.6 * throttle_);
    const double plate = clampd(1.0 - std::cos(beta), 0.0, 1.0);
    const double throttleEffA = 0.95 * d_.venturiArea * plate;
    const double pathArea = std::min(d_.venturiEffA, throttleEffA);
    if (f.p[0] >= f.p[1]) {
        const double md = orificeFlow(f.p[0], f.T[0], f.p[1], pathArea, choked);
        f.path = md;
        f.pathChoked = choked;
    } else {
        const double md = orificeFlow(f.p[1], f.T[1], f.p[0], pathArea, choked);
        f.path = -md;
        f.pathChoked = false;
    }
    // Idle air control valve (IAC) beneath the throttle plate. It modulates bypass
    // air to hold the idle set-point and closes as the slide lifts.
    const double iacPos = XRM_IAC_ENABLE ? clampd(idleValvePos_, 0.0, 1.0) : 1.0;
    const double bypassArea = d_.idleBypassEffA * iacPos *
                              (1.0 - smoothstep(0.012, 0.065, throttle_));
    if (f.p[0] > f.p[1] && bypassArea > 0.0) {
        bool ch = false;
        f.bypass = orificeFlow(f.p[0], f.T[0], f.p[1], bypassArea, ch);
    }

    // Carburettor fuel metering. Main circuit sees venturi depression; the pilot
    // circuit sees manifold depression and fades as the throttle slide lifts.
    const bool fuelEnabled = running_ || starterEngaged_ || kickActive_;
    if (fuelEnabled && f.path > 0.0) {
        const double rhoAir = f.p[0] / (kGasR * f.T[0]);
        const double aThroat = std::max(1e-9, d_.venturiArea * 0.80);
        const double vThroat = f.path / (rhoAir * aThroat);
        f.intakeVelocity = vThroat;
        const double dpVenturi = 0.625 * rhoAir * vThroat * vThroat * 1.25;
        // The slide narrows the throat over the jet, so local air speed (and signal)
        // stays high at part throttle. Fuel and air here are scaled to the full bore,
        // which makes the fuel-level head shrink with the square of the opening.
        const double slideOpen = std::min(1.0, pathArea / std::max(1e-9, d_.venturiEffA));
        // Slide/needle metering: the pilot/progression circuit hands over to the
        // needle jet during the first few degrees of slide lift, after which the
        // tapered needle keeps fuel flow proportional to air flow. Clip position
        // adds a mid-lift bias that vanishes at WOT (clip 1 = lean, 5 = rich).
        const double baseNeedle = smoothstep01(0.004, 0.055, throttle_);
        const double clipShape = std::sin(kPi * clampd((throttle_ - 0.12) / 0.80, 0.0, 1.0));
        const double clipOffset = 0.07 * (cfg_.needleClip - 3);  // about 1 AFR point
        const double needleExposure = clampd(baseNeedle * (1.0 + clipOffset * clipShape), 0.0, 1.35);
        const double aMain = 0.25 * kPi * std::pow(cfg_.mainJetMm * 1e-3, 2.0);
        f.fuelMain = kMainJetCd * aMain * needleExposure * std::sqrt(2.0 * kRhoFuel * std::max(0.0, dpVenturi - kRhoFuel * 9.81 * kFuelHeadM * slideOpen * slideOpen));

        const double pilotExposure = 1.0 - smoothstep(0.08, 0.34, throttle_);
        const double dpPilot = std::max(0.0, f.p[0] - f.p[1] - 500.0);
        const double aPilot = 0.25 * kPi * std::pow(cfg_.pilotJetMm * 1e-3, 2.0);
        // Thermostatic auto-choke: an extra fuel passage adds up to +45 % pilot
        // enrichment while the head is cold, tapering out by ~92 C.
        const double coldFactor = clampd((365.0 - y_[CHT]) / 45.0, 0.0, 1.0);
        const double chokeEnrichment = 1.0 + 0.45 * coldFactor;
        f.fuelPilot = XRM_PILOT_CD * chokeEnrichment * aPilot * pilotExposure *
                      std::sqrt(2.0 * kRhoFuel * dpPilot);
    }

    // Intake valve.
    const double liftIn = std::max(0.0, y[VIN_L]);
    const double areaIn = valveFlowArea(d_.intakeValveDia, d_.intakePortArea, liftIn);
    if (areaIn > 0.0) {
        if (f.p[1] >= f.p[2]) {
            f.intakeValve = orificeFlow(f.p[1], f.T[1], f.p[2], areaIn, choked);
            f.intakeValveChoked = choked;
        } else {
            f.intakeValve = -orificeFlow(f.p[2], f.T[2], f.p[1], areaIn, choked);
        }
    }

    // Exhaust valve.
    const double liftEx = std::max(0.0, y[VEX_L]);
    const double areaEx = valveFlowArea(d_.exhaustValveDia, d_.exhaustPortArea, liftEx);
    if (areaEx > 0.0) {
        if (f.p[2] >= f.p[3]) {
            f.exhaustValve = orificeFlow(f.p[2], f.T[2], f.p[3], areaEx, choked);
        } else {
            f.exhaustValve = -orificeFlow(f.p[3], f.T[3], f.p[2], areaEx, choked);
        }
    }

    // Muffler / baffle / open pipe exit.
    if (f.p[3] >= kPAmb) {
        const double md = orificeFlow(f.p[3], f.T[3], kPAmb, d_.exhaustEffA, choked);
        f.exhaustOut = md;
        f.exhaustChoked = choked;
    } else {
        const double md = orificeFlow(kPAmb, kTAmb, f.p[3], d_.exhaustEffA, choked);
        f.exhaustOut = -md;
        f.exhaustChoked = false;
    }
    if (f.exhaustOut > 0.0) {
        const double rho = f.p[3] / (kGasR * f.T[3]);
        f.exhaustVelocity = f.exhaustOut / (rho * std::max(1e-9, d_.exhaustEffA));
    }
}

// ============================================================================
// RK4 derivative
// ============================================================================
void EngineSim::deriv(const double* y, double* dy) const {
    for (int i = 0; i < N_STATE; ++i) dy[i] = 0.0;

    const bool locked = speedLocked_;
    const double omega = locked ? lockOmega_ : y[OMEGA];
    const double dThetaDt = omega;
    const double theta = y[THETA];
    const double cycle = wrap4pi(theta);
    const double alpha = locked ? 0.0 : alphaAt(y);

    FlowState f;
    flowsFromState(y, f);
    const double pCyl = f.p[2];
    const double tCyl = f.T[2];
    const double pInt = f.p[1];
    const double tInt = f.T[1];
    const double pExh = f.p[3];
    const double tExh = f.T[3];

    const int base[4] = {AIR_M, INT_M, CYL_M, EXH_M};
    auto addFlow = [&](int src, int dst, double mdot, double tSrc) {
        if (!(mdot > 0.0)) return;
        double airFrac = 1.0, fuelFrac = 0.0;
        if (src >= 0) {
            const int sb = base[src];
            const double m = std::max(y[sb], 1e-12);
            airFrac = y[sb + 2] / m;
            fuelFrac = y[sb + 3] / m;
            const double h = kCp * tSrc;
            dy[sb + 0] -= mdot;
            dy[sb + 1] -= mdot * h;
            dy[sb + 2] -= mdot * airFrac;
            dy[sb + 3] -= mdot * fuelFrac;
        }
        if (dst >= 0) {
            const int db = base[dst];
            const double h = kCp * tSrc;
            dy[db + 0] += mdot;
            dy[db + 1] += mdot * h;
            dy[db + 2] += mdot * airFrac;
            dy[db + 3] += mdot * fuelFrac;
        }
    };

    // Airbox <-> ambient through the filter.
    if (f.airFilter >= 0.0) addFlow(-1, 0, f.airFilter, kTAmb);
    else addFlow(0, -1, -f.airFilter, f.T[0]);
    // Airbox <-> intake manifold through carburettor/throttle.
    if (f.path >= 0.0) addFlow(0, 1, f.path, f.T[0]);
    else addFlow(1, 0, -f.path, f.T[1]);
    if (f.bypass > 0.0) addFlow(0, 1, f.bypass, f.T[0]);

    // Carburettor fuel enters the intake manifold as vapour.
    const double fuel = f.fuelMain + f.fuelPilot;
    if (fuel > 0.0) {
        dy[INT_M] += fuel;
        dy[INT_U] += fuel * kCp * kTFuel;
        dy[INT_FUEL] += fuel;
    }

    if (f.intakeValve >= 0.0) addFlow(1, 2, f.intakeValve, tInt);
    else addFlow(2, 1, -f.intakeValve, tCyl);
    if (f.exhaustValve >= 0.0) addFlow(2, 3, f.exhaustValve, tCyl);
    else addFlow(3, 2, -f.exhaustValve, tExh);
    if (f.exhaustOut >= 0.0) addFlow(3, -1, f.exhaustOut, tExh);
    else addFlow(-1, 3, -f.exhaustOut, kTAmb);

    // Moving-boundary work.
    dy[CYL_U] -= pCyl * dVdThetaAt(theta) * dThetaDt;

    // Wiebe combustion.
    double xb = 0.0;
    if (comb_.active && !comb_.misfired) {
        const double u = (theta - comb_.sparkTheta - comb_.delayRad) / std::max(1e-6, comb_.burnDurRad);
        if (u > 0.0 && u < 1.0) {
            const double m1 = comb_.wiebeM + 1.0;
            const double e = std::exp(-5.0 * std::pow(u, m1));
            xb = 1.0 - e;
            const double dxbDu = 5.0 * m1 * std::pow(u, comb_.wiebeM) * e;
            const double dxbDt = dxbDu / comb_.burnDurRad * dThetaDt;
            if (dxbDt > 0.0) {
                dy[CYL_U] += comb_.qTotal * dxbDt;
                dy[CYL_FUEL] -= comb_.burnFuelTotal * dxbDt;
                dy[CYL_AIR] -= comb_.burnAirTotal * dxbDt;
            }
        } else if (u >= 1.0) {
            xb = 1.0;
        }
    }

    // Livengood-Wu end-gas autoignition integral (Douaud-Eyzat ignition delay).
    const bool knockWindow = afterIvc_ && (cycle > kTwoPi || cycle < kPi) &&
                             !(comb_.active && !comb_.misfired && xb > 0.92);
    if (knockWindow && ivcP_ > 1000.0) {
        const double pRatio = std::max(pCyl, ivcP_) / ivcP_;
        double tUnburned = ivcT_ * std::pow(pRatio, (kUnburnedPolytropic - 1.0) / kUnburnedPolytropic) *
                           ivcChargeCool_;
        tUnburned = clampd(tUnburned, 250.0, 1600.0);
        const double pAtm = std::max(pCyl / kPAmb, 0.5);
        const double onFactor = std::pow(cfg_.fuelOctaneRon / 100.0, 3.402);
        // Douaud-Eyzat: tau[ms] = 17.68 (ON/100)^3.402 p[atm]^-1.7 exp(3800/T).
        const double tauMs = kKnockDelayCalibration * 17.68 * onFactor * std::pow(pAtm, -1.7) * std::exp(3800.0 / tUnburned);
        dy[KNOCK] = 1.0 / (std::max(tauMs, 0.02) * 1e-3);
    }

    // Wall heat transfer (Woschni-style gas conductance) and thermal states.
    const double cht = clampd(y[CHT], 150.0, 650.0);
    const double pistonPos = std::max(0.0, pistonPosAt(theta));
    const double areaCyl = 2.0 * d_.pistonArea + kPi * d_.bore * pistonPos;
    const double hGas = woschniCoeff(theta, omega, pCyl, tCyl);
    const double qCyl = hGas * areaCyl * (tCyl - cht);
    dy[CYL_U] -= qCyl;
    const double portOpen = clampd(std::max(0.0, y[VEX_L]) / 0.004, 0.0, 1.0);
    const double qPort = 160.0 * (2.0 * d_.exhaustPortArea * portOpen) * (tExh - cht);
    dy[EXH_U] -= qPort;
    const double qPipe = 32.0 * d_.exhaustPipePerimeter * d_.headerLengthM * (tExh - kTAmb);
    dy[EXH_U] -= qPipe;
    const double qCool = coolingConductanceWPerK(omega) * (cht - kTAmb);
    dy[CHT] = (qCyl + qPort - qCool) / d_.chtCap;
    dy[EGT] = (tExh - y[EGT]) / 0.18;

    // Crank-slider kinematics for valve train and speed dynamics.
    double camYIn, camDYIn, camD2YIn, camYEx, camDYEx, camD2YEx;
    camCommand(theta, omega, alpha, true, camYIn, camDYIn, camD2YIn);
    camCommand(theta, omega, alpha, false, camYEx, camDYEx, camD2YEx);
    valveDerivs(true, y[VIN_L], y[VIN_V], camYIn, camDYIn, camD2YIn, omega, alpha, pCyl, pInt,
                dy[VIN_L], dy[VIN_V]);
    valveDerivs(false, y[VEX_L], y[VEX_V], camYEx, camDYEx, camD2YEx, omega, alpha, pCyl, pExh,
                dy[VEX_L], dy[VEX_V]);

    dy[OMEGA] = locked ? 0.0 : omegaDerivAt(y);
    dy[THETA] = dThetaDt;
}

double EngineSim::loadTorqueAndInertia(double omega, double& tLoad, double& inertia) const {
    tLoad = 0.0;
    inertia = cfg_.flywheelInertiaKgM2;
    if (gear_ < 1 || gear_ > 4) return 0.0;
    const double overall = d_.overall[gear_];
    if (overall <= 1e-6) return 0.0;
    const double wheelOmega = omega / overall;
    const double v = wheelOmega * kWheelRadiusM;
    if (dynoLoad_ > 0.005) {
        // Eddy-current brake absorbs torque at the drum; rolling/aero loads are absent.
        tLoad = dynoLoad_ * cfg_.dynoMaxBrakeTorqueNm / (overall * kDrivetrainEff);
        inertia += 0.8 / (overall * overall);
    } else {
        const double grade = std::atan(cfg_.roadGradePercent / 100.0);
        const double fRoll = cfg_.rollingResistance * cfg_.totalMassKg * 9.81 * std::cos(grade);
        const double fGrade = cfg_.totalMassKg * 9.81 * std::sin(grade);
        const double fAero = 0.5 * kRhoAmb * cfg_.dragCdA * v * std::abs(v);
        const double f = fRoll + fGrade + fAero;
        tLoad = f >= 0.0 ? f * kWheelRadiusM / (overall * kDrivetrainEff)
                         : f * kWheelRadiusM * kDrivetrainEff / overall;
        inertia = cfg_.flywheelInertiaKgM2 + d_.reflectedInertia[gear_];
    }
    return overall;
}

double EngineSim::omegaDerivAt(const double* y) const {
    const double omega = y[OMEGA];
    const double theta = y[THETA];
    const double volume = cylinderVolumeAt(theta);
    const double pCyl = clampd((kGamma - 1.0) * y[CYL_U] / volume, 50.0, 5.0e7);
    const double tGas = (pCyl - kPAmb) * dVdThetaAt(theta);
    const double omegaAbs = std::abs(omega);
    const double pmax = std::max(accPeakPressure_, pCyl);
    double sign = 1.0;
    double tFric = frictionTorqueAt(omegaAbs, pmax);
    if (omega < 0.0) { tFric = -tFric; sign = -1.0; }
    if (std::abs(omega) < 1e-4) tFric = 0.0;

    double tStarter = 0.0;
    if (running_ && starterEngaged_ && omega < 115.0) {
        tStarter = 22.0 * (1.0 - std::max(0.0, omega) / 115.0);
    }
    double tKick = 0.0;
    if (kickActive_ && kickTimer_ > 0.0) tKick = 14.0;

    double tLoad = 0.0, inertia = cfg_.flywheelInertiaKgM2;
    loadTorqueAndInertia(omega, tLoad, inertia);
    inertia = std::max(inertia, 1e-4);
    (void)sign;
    double net = tGas + tStarter + tKick - tFric - tLoad;
    // Do not let friction/load spin a stopped engine backwards in this model.
    if (omega <= 0.0 && net < 0.0) net = 0.0;
    return net / inertia;
}

double EngineSim::alphaAt(const double* y) const {
    if (speedLocked_) return 0.0;
    return omegaDerivAt(y);
}

// ============================================================================
// Combustion event, cycle statistics, stepping
// ============================================================================
double EngineSim::nextUniform() {
    rngState_ ^= rngState_ >> 12;
    rngState_ ^= rngState_ << 25;
    rngState_ ^= rngState_ >> 27;
    const uint64_t r = rngState_ * 2685821657736338717ULL;
    return (static_cast<double>(r >> 11) + 0.5) * (1.0 / 9007199254740992.0);
}

double EngineSim::nextNormal() {
    const double u1 = std::max(nextUniform(), 1e-12);
    const double u2 = nextUniform();
    return std::sqrt(-2.0 * std::log(u1)) * std::cos(kTwoPi * u2);
}

void EngineSim::beginCombustion(double sparkTargetTheta) {
    comb_ = CombustionState{};
    const double air = std::max(0.0, y_[CYL_AIR]);
    const double fuel = std::max(0.0, y_[CYL_FUEL]);
    const double total = std::max(y_[CYL_M], 1e-12);
    if (!running_ || air < 1e-9 || fuel < 1e-11) {
        comb_.active = true;
        comb_.misfired = true;
        comb_.sparkTheta = sparkTargetTheta;
        return;
    }

    const double lambda = clampd((air / fuel) / kStoich, 0.35, 2.5);
    const double residual = clampd(1.0 - (air + fuel) / total, 0.0, 0.85);
    const double sigma = lambda >= 0.92 ? 0.34 : 0.48;
    const double fLam = std::exp(-std::pow((lambda - 0.92) / sigma, 2.0));
    const double residualFactor = clampd(1.0 - 1.8 * residual, 0.25, 1.0);
    // Heat released per unit of burnable fuel. Best power falls near lambda 0.87
    // (AFR 12.8); about 4 % is lost at stoichiometric and the rich side is gentle.
    const double offPeak = lambda - 0.87;
    const double etaBase =
        lambda <= 1.0 ? 0.97 - (offPeak < 0.0 ? 1.2 : 2.4) * offPeak * offPeak
                      : std::max(0.45, 0.929 - 0.4 * (lambda - 1.0) * (lambda - 1.0));

    const double chtK = clampd(y_[CHT], 200.0, 600.0);
    // Cycle-to-cycle IMEP variability from mixture quality, residual dilution and cold
    // walls. Between lambda 0.75 and 1.05 the coefficient of variation is 2-3 %; it grows
    // sharply toward the lean/rich flammability limits, producing audible sputter.
    const double lambdaDev = std::max(0.0, std::abs(lambda - 0.90) - 0.15) / 0.18;
    double cov = 0.018 + 0.22 * std::pow(lambdaDev, 1.6) +
                 0.25 * std::max(0.0, residual - 0.10) + 0.03 * clampd((350.0 - chtK) / 50.0, 0.0, 1.0);
    cov = clampd(cov, 0.015, 0.75);
    double pMisfire = 0.0015 + 0.55 * std::pow(std::max(0.0, lambda - 1.18) / 0.16, 2.0) +
                      0.35 * std::pow(std::max(0.0, 0.62 - lambda) / 0.12, 2.0) +
                      0.25 * std::max(0.0, residual - 0.12) +
                      0.02 * clampd((320.0 - chtK) / 30.0, 0.0, 1.0);
    pMisfire = clampd(pMisfire, 0.0005, 0.95);

    const double z = clampd(nextNormal(), -3.5, 3.5);
    const double u = nextUniform();
    const double quality = clampd(1.0 + z * cov, 0.15, 1.6);
    const bool misfire = (u < pMisfire) || (quality < 0.30);

    const double flameFactor = clampd(fLam * residualFactor, 0.05, 1.2);
    const double rpm = std::abs(y_[OMEGA]) * 60.0 / kTwoPi;
    // Turbulence rises with speed but not fast enough to hold the burn angle, so
    // the duration in crank degrees grows (about N^0.2; 0.905 anchors 6000 RPM).
    const double speedStretch = 0.905 * std::pow(clampd(rpm, 1000.0, 13000.0) / 6000.0, 0.2);

    comb_.active = true;
    comb_.misfired = misfire;
    comb_.stochasticMisfire = misfire;
    comb_.sparkTheta = sparkTargetTheta;
    comb_.lambda = lambda;
    comb_.quality = quality;
    comb_.flameFactor = flameFactor;
    comb_.wiebeM = 2.0;

    const double delayDeg = (4.5 + 16.0 * std::pow(std::max(0.03, 1.0 - flameFactor), 1.2) +
                             14.0 * residual + 6.0 * std::abs(lambda - 0.90)) *
                            clampd(1.15 - 0.15 * quality, 0.70, 1.60);
    const double durDeg = (30.0 + 20.0 * std::pow(std::max(0.03, 1.0 - flameFactor), 1.1) +
                           10.0 * residual + 8.0 * std::abs(lambda - 0.95)) /
                          clampd(quality, 0.45, 1.2) * speedStretch;
    comb_.delayRad = deg2rad(clampd(delayDeg, 0.5, 55.0));
    comb_.burnDurRad = deg2rad(clampd(durDeg, 8.0, 140.0));

    if (!misfire) {
        const double burnableFuel = std::min(fuel, air / kStoich) * etaBase *
                                    clampd(quality, 0.35, 1.0);
        comb_.burnFuelTotal = std::max(0.0, burnableFuel);
        comb_.burnAirTotal = comb_.burnFuelTotal * kStoich;
        comb_.qTotal = comb_.burnFuelTotal * kLhv;
    } else {
        comb_.burnFuelTotal = 0.0;
        comb_.burnAirTotal = 0.0;
        comb_.qTotal = 0.0;
    }
    misfireLastCycle_ = misfire;
    if (misfire) {
        setEvent(A_MISFIRE);
        accMisfires_ += 1.0;
    }
}

void EngineSim::closeCycle(double omega) {
    CycleStats s;
    s.valid = (accTime_ > 1e-6);
    if (s.valid) {
        const double fourPi = kFourPi;
        const double netWork = accWork_ - accFricWork_;
        s.torqueNm = netWork / fourPi;
        s.powerHp = s.torqueNm * omega / 745.6998716;
        s.imepBar = accWork_ / (d_.displacement * 1e5);
        s.bmepBar = (s.torqueNm * fourPi) / (d_.displacement * 1e5);
        // Volumetric efficiency and AFR are based on the fresh charge actually
        // trapped in the cylinder when the intake valve closes (not on gross
        // forward flow, which includes overlap reversion).
        s.airMassKg = ivcAir_;
        s.fuelMassKg = ivcFuel_;
        s.ve = ivcAir_ / (kRhoAmb * d_.displacement);
        s.afr = ivcFuel_ > 1e-10 ? ivcAir_ / ivcFuel_ : 0.0;
        s.lambda = s.afr / kStoich;
        s.durationS = accTime_;
        s.knockIntegralMax = accKnockMax_;
        s.residualFraction = ivcResidual_;
        s.exhaustBackpressureBar = (accExhGaugeInt_ / std::max(accTime_, 1e-9)) / 1e5;
        s.exhaustChokedFrac = accExhChokedTime_ / std::max(accTime_, 1e-9);
        s.intakeChokedFrac = accIntakeChokedTime_ / std::max(accTime_, 1e-9);
        s.misfireCount = accMisfires_;
        s.valveFloatSeverity = accFloatSeverity_;
        s.afterfireCount = accAfterfires_;
        s.heatToChtW = accHeatToCht_ / std::max(accTime_, 1e-9);
        s.mapPa = accMapInt_ / std::max(accTime_, 1e-9);
        s.airboxPa = accAirboxInt_ / std::max(accTime_, 1e-9);
        s.exhGasTempK = accExhTempInt_ / std::max(accTime_, 1e-9);
        lastCycle_ = s;
        ++completedCycles_;
    }
    resetCycleAccumulators();
}

void EngineSim::accumulateStep(std::array<double, N_STATE>& before, double thetaBefore, double dt,
                               double gasT0, double fricT0) {
    (void)before;
    const double thetaNew = y_[THETA];
    const double dTheta = thetaNew - thetaBefore;
    const double omega = speedLocked_ ? lockOmega_ : y_[OMEGA];
    const double gasT1 = gasTorqueAt(y_.data());
    const double pCylNow = clampd((kGamma - 1.0) * y_[CYL_U] / cylinderVolumeAt(thetaNew), 50.0, 5.0e7);
    const double fricT1 = frictionTorqueAt(omega, std::max(accPeakPressure_, pCylNow));

    FlowState f;
    flowsFromState(y_.data(), f);
    // The previous derivative stage may have advanced theta; refresh boundary flows for accumulators.
    const double chk = 0.0;
    (void)chk;

    if (accStarted_) {
        accWork_ += 0.5 * (gasT0 + gasT1) * dTheta;
        accFricWork_ += 0.5 * (fricT0 + fricT1) * dTheta;
        accTime_ += dt;
        const double mInt = std::max(y_[INT_M], 1e-12);
        if (f.intakeValve > 0.0) {
            accAir_ += f.intakeValve * (y_[INT_AIR] / mInt) * dt;
            accFuelIn_ += f.intakeValve * (y_[INT_FUEL] / mInt) * dt;
        }
        accExhGaugeInt_ += std::max(0.0, f.p[3] - kPAmb) * dt;
        accMapInt_ += f.p[1] * dt;
        accAirboxInt_ += f.p[0] * dt;
        accExhTempInt_ += f.T[3] * dt;
        if (f.exhaustChoked && f.exhaustOut > 0.0) accExhChokedTime_ += dt;
        if (f.pathChoked && f.path > 0.0) accIntakeChokedTime_ += dt;
        accPeakPressure_ = std::max(accPeakPressure_, pCylNow);
        accKnockMax_ = std::max(accKnockMax_, y_[KNOCK]);
        // Actual lift minus command is computed below through a local cam query.
        double cy, cdy, cd2y, ey, edy, ed2y;
        const double alpha = speedLocked_ ? 0.0 : alphaAt(y_.data());
        camCommand(thetaNew, omega, alpha, true, cy, cdy, cd2y);
        camCommand(thetaNew, omega, alpha, false, ey, edy, ed2y);
        const double sevI = floatSeverity(y_[VIN_L], cy, d_.intakeLift);
        const double sevE = floatSeverity(y_[VEX_L], ey, d_.exhaustLift);
        accFloatSeverity_ = std::max(accFloatSeverity_, std::max(sevI, sevE));
        const double cM = std::max(y_[CYL_M], 1e-12);
        const double residual = clampd(1.0 - (y_[CYL_AIR] + y_[CYL_FUEL]) / cM, 0.0, 1.0);
        accResidual_ += residual * dt;
        // Cycle-averaged heat flux into the head, used for steady CHT estimates.
        const double cht = clampd(y_[CHT], 150.0, 650.0);
        const double tCyl = f.T[2];
        const double pos = std::max(0.0, pistonPosAt(thetaNew));
        const double areaCyl = 2.0 * d_.pistonArea + kPi * d_.bore * pos;
        const double hGas = woschniCoeff(thetaNew, omega, pCylNow, tCyl);
        const double qCyl = hGas * areaCyl * (tCyl - cht);
        const double portOpen = clampd(std::max(0.0, y_[VEX_L]) / 0.004, 0.0, 1.0);
        const double qPort = 160.0 * (2.0 * d_.exhaustPortArea * portOpen) * (f.T[3] - cht);
        accHeatToCht_ += (qCyl + qPort) * dt;
    }
    lastGasTorque_ = gasT1;
    lastFricTorque_ = fricT1;
    prevTheta_ = thetaNew;
}

void EngineSim::checkAfterfire() {
    if (afterfireCooldown_ > 0.0) return;
    if (!running_ || speedLocked_) return;
    const double rpm = y_[OMEGA] * 60.0 / kTwoPi;
    if (throttle_ > 0.07 || rpm < 2200.0) return;
    const double tExh = clampd(y_[EXH_U] / (std::max(y_[EXH_M], 1e-12) * kCv), 100.0, 3000.0);
    if (tExh < 680.0) return;
    const double fuel = std::max(0.0, y_[EXH_FUEL]);
    const double air = std::max(0.0, y_[EXH_AIR]);
    const double burnable = std::min(fuel, air / kStoich);
    if (burnable < 9.0e-6) return;  // need a flammable pocket (9 mg) in the hot header

    const double consumedFuel = 0.85 * burnable;
    const double consumedAir = consumedFuel * kStoich;
    const double q = consumedFuel * kLhv * 0.65;
    y_[EXH_U] += q;
    y_[EXH_FUEL] -= consumedFuel;
    y_[EXH_AIR] -= consumedAir;
    y_[EXH_M] = std::max(y_[EXH_M], 1e-9);
    afterfireCooldown_ = 0.28;
    ++afterfireTotal_;
    accAfterfires_ += 1.0;
    setEvent(A_AFTERFIRE);
}

void EngineSim::step(double dt) {
    if (!(dt > 0.0)) return;
    const double maxDt = kSimulationStepSeconds / d_.substeps;
    if (dt > maxDt * 1.001) {
        const int n = static_cast<int>(std::ceil(dt / maxDt - 0.001));
        for (int i = 0; i < n; ++i) step(dt / n);
        return;
    }
    const double omega0 = speedLocked_ ? lockOmega_ : y_[OMEGA];
    const double theta0 = y_[THETA];
    const double rpm0 = omega0 * 60.0 / kTwoPi;
    const double dThetaEst = omega0 * dt;

    // Rev limiter hysteresis.
    if (rpm0 >= d_.cdiLimiterRpm) limiterActive_ = true;
    else if (rpm0 < d_.cdiLimiterRpm - 180.0 && !speedLocked_) limiterActive_ = false;
    if (speedLocked_) limiterActive_ = rpm0 >= d_.cdiLimiterRpm;

    // Starter / kick state changes at the boundary.
    if (running_ && starterEngaged_ && rpm0 > 820.0 && !speedLocked_) starterEngaged_ = false;
    if (running_ && !starterEngaged_ && !kickActive_ && rpm0 < 360.0 && !speedLocked_ &&
        kickTimer_ <= 0.0) {
        starterEngaged_ = true;
    }

    // --- Intake valve closing event: capture end-gas reference and reset knock integral.
    if (omega0 > 0.0) {
        const int64_t cycIdx = static_cast<int64_t>(std::floor(theta0 / kFourPi));
        double ivcAbs = static_cast<double>(cycIdx) * kFourPi + d_.ivcCycleAngle;
        if (ivcAbs < theta0 - 1e-9) ivcAbs += kFourPi;
        if (theta0 + dThetaEst >= ivcAbs && std::abs(lastIvcAbs_ - ivcAbs) > 1e-7) {
            const double vol = cylinderVolumeAt(theta0);
            ivcP_ = clampd((kGamma - 1.0) * y_[CYL_U] / vol, 1000.0, 5.0e7);
            ivcT_ = clampd(y_[CYL_U] / (std::max(y_[CYL_M], 1e-12) * kCv), 150.0, 2000.0);
            const double air = std::max(0.0, y_[CYL_AIR]);
            const double fuel = std::max(0.0, y_[CYL_FUEL]);
            const double afr = fuel > 1e-11 ? air / fuel : 14.7;
            ivcAir_ = air;
            ivcFuel_ = fuel;
            ivcResidual_ = clampd(1.0 - (air + fuel) / std::max(y_[CYL_M], 1e-12), 0.0, 0.95);
            ivcChargeCool_ = clampd(1.0 - 0.055 * clampd((kStoich - afr) / 4.0, -0.5, 1.0), 0.92, 1.03);
            y_[KNOCK] = 0.0;
            afterIvc_ = true;
            knockAnnounced_ = false;
            lastIvcAbs_ = ivcAbs;
        }
    }

    // --- Spark trigger for the upcoming firing TDC.
    if (omega0 > 0.0) {
        const int64_t cycIdx = static_cast<int64_t>(std::floor(theta0 / kFourPi));
        const double adv = advanceRadAt(omega0);
        const double target = static_cast<double>(cycIdx + 1) * kFourPi - adv;
        if (theta0 + dThetaEst >= target && lastSparkCycle_ < cycIdx) {
            if (accStarted_) closeCycle(omega0);
            else {
                accStarted_ = true;
                resetCycleAccumulators();
            }
            lastSparkCycle_ = cycIdx;
            misfireLastCycle_ = false;
            if (!running_ || limiterActive_) {
                comb_ = CombustionState{};
                if (limiterActive_ && running_) setEvent(A_LIMITER_CUT);
            } else {
                beginCombustion(std::max(target, theta0));
            }
            lastGasTorque_ = gasTorqueAt(y_.data());
            lastFricTorque_ = frictionTorqueAt(omega0, std::max(accPeakPressure_, kPAmb));
        }
    }

    // --- Classic RK4 integration.
    double* k1 = k1_.data();
    double* k2 = k2_.data();
    double* k3 = k3_.data();
    double* k4 = k4_.data();
    deriv(y_.data(), k1);
    for (int i = 0; i < N_STATE; ++i) tmp_[i] = y_[i] + 0.5 * dt * k1[i];
    deriv(tmp_.data(), k2);
    for (int i = 0; i < N_STATE; ++i) tmp_[i] = y_[i] + 0.5 * dt * k2[i];
    deriv(tmp_.data(), k3);
    for (int i = 0; i < N_STATE; ++i) tmp_[i] = y_[i] + dt * k3[i];
    deriv(tmp_.data(), k4);
    for (int i = 0; i < N_STATE; ++i) {
        y_[i] += dt / 6.0 * (k1[i] + 2.0 * k2[i] + 2.0 * k3[i] + k4[i]);
    }

    // Physical guards for extreme user configurations.
    for (int b = 0; b < 16; b += 4) {
        if (!std::isfinite(y_[b]) || y_[b] < 1e-12) y_[b] = 1e-12;
        if (!std::isfinite(y_[b + 1]) || y_[b + 1] < 1e-6) y_[b + 1] = y_[b] * kCv * kTAmb;
        y_[b + 2] = clampd(y_[b + 2], 0.0, y_[b]);
        y_[b + 3] = clampd(y_[b + 3], 0.0, y_[b] - y_[b + 2]);
    }
    if (!std::isfinite(y_[OMEGA])) y_[OMEGA] = 0.0;
    if (!speedLocked_ && y_[OMEGA] < 0.0) y_[OMEGA] = 0.0;
    if (speedLocked_) y_[OMEGA] = lockOmega_;
    y_[THETA] = std::max(theta0, y_[THETA]);
    y_[CHT] = clampd(y_[CHT], 180.0, 800.0);
    y_[EGT] = clampd(y_[EGT], 180.0, 1600.0);
    y_[KNOCK] = clampd(y_[KNOCK], 0.0, 50.0);

    // Knock event flag when the induction integral crosses unity.
    if (!knockAnnounced_ && y_[KNOCK] >= 1.0) {
        knockAnnounced_ = true;
        setEvent(A_KNOCK);
    }

    // Valve seating / opening ticks (audio amplitude is scaled by lash in the synth).
    const double liftIn = std::max(0.0, y_[VIN_L]);
    const double liftEx = std::max(0.0, y_[VEX_L]);
    constexpr double kTickThreshold = 0.00008;
    if ((prevLiftIn_ > kTickThreshold) != (liftIn > kTickThreshold)) setEvent(A_TICK_INTAKE);
    if ((prevLiftEx_ > kTickThreshold) != (liftEx > kTickThreshold)) setEvent(A_TICK_EXHAUST);
    prevLiftIn_ = liftIn;
    prevLiftEx_ = liftEx;

    // Exhaust afterfire in hot overrun conditions.
    checkAfterfire();

    // Cycle statistics (uses the pre-step torque cached in lastGasTorque_/lastFricTorque_).
    std::array<double, N_STATE> beforeState = y_;
    accumulateStep(beforeState, theta0, dt, lastGasTorque_, lastFricTorque_);

    // Timers and post-step starter catch.
    if (kickTimer_ > 0.0) {
        kickTimer_ -= dt;
        if (kickTimer_ <= 0.0) {
            kickTimer_ = 0.0;
            kickActive_ = false;
        }
    }
    if (afterfireCooldown_ > 0.0) afterfireCooldown_ -= dt;

    if (!speedLocked_) {
        const double rpmNew = y_[OMEGA] * 60.0 / kTwoPi;
        if (running_ && starterEngaged_ && rpmNew > 820.0) starterEngaged_ = false;
        if (running_ && !starterEngaged_ && !kickActive_ && rpmNew < 330.0 && kickTimer_ <= 0.0) {
            starterEngaged_ = true;
        }
        // Closed-loop idle air control: cold engines idle faster; PI keeps the
        // throttle-closed engine at the target without touching fuel metering.
        if (XRM_IAC_ENABLE && running_) {
            idleTargetRpm_ = 1500.0 + 150.0 * clampd((365.0 - y_[CHT]) / 65.0, 0.0, 1.0);
            if (starterEngaged_ || kickActive_) {
                // Cranking air schedule: a fixed partial opening keeps the mixture
                // ignitable until the engine catches, then the PI loop takes over.
                idleIntegral_ = 0.70;
                idleValvePos_ = 0.70;
            } else if (throttle_ < 0.035) {
                const double err = idleTargetRpm_ - rpmNew;
                idleIntegral_ = clampd(idleIntegral_ + 0.0006 * err * dt, 0.0, 1.0);
                idleValvePos_ = clampd(idleIntegral_ + 0.0004 * err, 0.0, 1.0);
            } else if (throttle_ > 0.12) {
                // Fully off-idle: let the valve park at a small opening.
                idleIntegral_ = clampd(idleIntegral_ - 0.4 * dt, 0.05, 1.0);
                idleValvePos_ = idleIntegral_;
            }
        } else {
            idleIntegral_ = 0.70;
            idleValvePos_ = 0.70;
        }
    }

    simTime_ += dt;
    ++stepCount_;
}

// ============================================================================
// Telemetry / audio excitation
// ============================================================================
Telemetry EngineSim::telemetry() const {
    Telemetry out;
    auto& v = out.v;
    v.fill(0.0);
    const double omega = speedLocked_ ? lockOmega_ : y_[OMEGA];
    const double rpm = std::abs(omega) * 60.0 / kTwoPi;
    const double theta = y_[THETA];
    const double cycle = wrap4pi(theta);

    // Angular acceleration and exact piston kinematics.
    std::array<double, N_STATE> dyTmp{};
    deriv(y_.data(), dyTmp.data());
    const double alpha = speedLocked_ ? 0.0 : dyTmp[OMEGA];
    double pos, vel, acc, rodAngle;
    kinematicsAt(theta, omega, alpha, pos, vel, acc, rodAngle);

    FlowState f;
    flowsFromState(y_.data(), f);
    const double volCyl = f.cylVol;
    const double pCyl = f.p[2];
    const double tCyl = f.T[2];

    double camYIn, camDYIn, camD2YIn, camYEx, camDYEx, camD2YEx;
    camCommand(theta, omega, alpha, true, camYIn, camDYIn, camD2YIn);
    camCommand(theta, omega, alpha, false, camYEx, camDYEx, camD2YEx);
    const double liftIn = std::max(0.0, y_[VIN_L]);
    const double liftEx = std::max(0.0, y_[VEX_L]);

    auto camLift = [&](bool intake) {
        double yy, dyy, ddyy;
        camCommand(theta, omega, alpha, intake, yy, dyy, ddyy);
        return yy;
    };
    const double cmdIn = camLift(true);
    const double cmdEx = camLift(false);
    const double sevIn = floatSeverity(y_[VIN_L], cmdIn, d_.intakeLift);
    const double sevEx = floatSeverity(y_[VEX_L], cmdEx, d_.exhaustLift);
    const double sev = std::max(sevIn, sevEx);

    const bool floatIn = sevIn > 0.015;
    const bool floatEx = sevEx > 0.015;

    uint32_t flags = 0;
    if (running_) flags |= F_RUNNING;
    if (starterEngaged_ && running_) flags |= F_STARTER;
    if (limiterActive_) flags |= F_LIMITER;
    if (floatIn) flags |= F_FLOAT_INTAKE;
    if (floatEx) flags |= F_FLOAT_EXHAUST;
    if (y_[KNOCK] >= 1.0 || accKnockMax_ >= 1.0) flags |= F_KNOCK;
    if (misfireLastCycle_) flags |= F_MISFIRE;
    if (afterfireCooldown_ > 0.0) flags |= F_AFTERFIRE;
    if (kickActive_) flags |= F_KICK;
    if (lastCycle_.valid) flags |= F_CYCLE_VALID;
    if (running_ && !limiterActive_) flags |= F_IGNITION;

    const double coolingHA = coolingConductanceWPerK(omega);
    const double chtC = y_[CHT] - 273.15;
    const double egtC = y_[EGT] - 273.15;
    const double chtSteadyC = kTAmb + (lastCycle_.valid ? lastCycle_.heatToChtW / coolingHA : 0.0) - 273.15;

    const bool cycleReady = lastCycle_.valid && running_;
    const double torque = cycleReady ? lastCycle_.torqueNm : 0.0;
    const double power = cycleReady ? lastCycle_.powerHp : 0.0;
    const double afr = cycleReady ? lastCycle_.afr : 0.0;
    const double ve = cycleReady ? lastCycle_.ve : 0.0;
    const double lambda = afr > 0.05 ? afr / kStoich : 0.0;
    const double airFlow = (cycleReady && lastCycle_.durationS > 1e-6)
                               ? lastCycle_.airMassKg / lastCycle_.durationS
                               : 0.0;
    const double fuelFlow = (cycleReady && lastCycle_.durationS > 1e-6)
                                ? lastCycle_.fuelMassKg / lastCycle_.durationS
                                : 0.0;

    const int gear = gear_;
    double wheelKph = 0.0, wheelTorque = 0.0;
    if (gear >= 1 && gear <= 4) {
        const double overall = d_.overall[gear];
        if (overall > 1e-6) {
            wheelKph = (omega / overall) * kWheelRadiusM * 3.6;
            wheelTorque = torque * overall * kDrivetrainEff;
        }
    }

    const double meanPistonSpeed = 2.0 * d_.stroke * (rpm / 60.0);
    const double speedOfSoundIntake = std::sqrt(kGamma * kGasR * f.T[1]);
    const double intakeMachIndex = (d_.pistonArea / std::max(1e-9, d_.intakePortArea)) *
                                   (meanPistonSpeed / (0.72 * speedOfSoundIntake));

    v[S_TIME] = simTime_;
    v[S_RPM] = rpm;
    v[S_OMEGA] = omega;
    v[S_CYCLE_ANGLE_RAD] = cycle;
    v[S_CRANK_DEG] = rad2deg(cycle);
    v[S_THROTTLE] = throttle_;
    v[S_DYNO_LOAD] = dynoLoad_;
    v[S_GEAR] = gear;
    v[S_FLAGS] = static_cast<double>(flags);
    v[S_PISTON_POS_MM] = pos * 1000.0;
    v[S_PISTON_VEL_MPS] = vel;
    v[S_PISTON_ACCEL_MPS2] = acc;
    v[S_ROD_ANGLE_RAD] = rodAngle;
    v[S_MEAN_PISTON_SPEED_MPS] = meanPistonSpeed;
    v[S_INTAKE_VALVE_LIFT_MM] = liftIn * 1000.0;
    v[S_EXHAUST_VALVE_LIFT_MM] = liftEx * 1000.0;
    v[S_INTAKE_CAM_MM] = cmdIn * 1000.0;
    v[S_EXHAUST_CAM_MM] = cmdEx * 1000.0;
    v[S_INTAKE_VALVE_VEL_MPS] = y_[VIN_V];
    v[S_EXHAUST_VALVE_VEL_MPS] = y_[VEX_V];
    v[S_SPARK_ADVANCE_DEG] = rad2deg(advanceRadAt(omega));
    if (comb_.active && !comb_.misfired) {
        const double u = (theta - comb_.sparkTheta - comb_.delayRad) / std::max(1e-6, comb_.burnDurRad);
        if (u <= 0.0) v[S_BURN_FRACTION] = 0.0;
        else if (u >= 1.0) v[S_BURN_FRACTION] = 1.0;
        else v[S_BURN_FRACTION] = 1.0 - std::exp(-5.0 * std::pow(u, comb_.wiebeM + 1.0));
    }
    v[S_CYL_VOLUME_CC] = volCyl * 1e6;
    v[S_CYL_PRESSURE_BAR] = pCyl / 1e5;
    v[S_CYL_TEMP_K] = tCyl;
    v[S_INTAKE_PRESSURE_BAR] = f.p[1] / 1e5;
    v[S_INTAKE_TEMP_K] = f.T[1];
    v[S_EXHAUST_PRESSURE_BAR] = f.p[3] / 1e5;
    v[S_EXHAUST_TEMP_K] = f.T[3];
    v[S_AIRBOX_PRESSURE_BAR] = f.p[0] / 1e5;
    v[S_CHT_C] = chtC;
    v[S_EGT_C] = egtC;
    v[S_VE] = ve;
    v[S_AFR] = afr;
    v[S_LAMBDA] = lambda;
    v[S_TORQUE_NM] = torque;
    v[S_POWER_HP] = power;
    v[S_WHEEL_SPEED_KPH] = wheelKph;
    v[S_AIRFLOW_GPS] = airFlow * 1000.0;
    v[S_FUELFLOW_GPS] = fuelFlow * 1000.0;
    v[S_RESIDUAL_FRACTION] = clampd(1.0 - (y_[CYL_AIR] + y_[CYL_FUEL]) /
                                              std::max(y_[CYL_M], 1e-12),
                                    0.0, 1.0);
    // lastCycle_.knockIntegralMax is the peak integral of the cycle that just closed
    // (spark-to-spark); this is what the dyno sweep samples at cycle closure.
    const double knockPeak = std::max(lastCycle_.knockIntegralMax, std::max(y_[KNOCK], accKnockMax_));
    v[S_KNOCK_INTEGRAL] = knockPeak;
    v[S_KNOCK_MARGIN_DEG] = 10.0 * (1.0 - knockPeak);
    v[S_INTAKE_MACH_INDEX] = intakeMachIndex;
    v[S_EXHAUST_BACKPRESSURE_BAR] = lastCycle_.exhaustBackpressureBar;
    v[S_EXHAUST_CHOKED_FRAC] = lastCycle_.exhaustChokedFrac;
    v[S_INTAKE_CHOKED_FRAC] = lastCycle_.intakeChokedFrac;
    v[S_VALVE_FLOAT_SEVERITY] = std::max(sev, lastCycle_.valveFloatSeverity);
    v[S_MISFIRE_COUNT] = lastCycle_.misfireCount;
    v[S_LIMITER_RPM] = d_.cdiLimiterRpm;
    v[S_FLOAT_RPM_INTAKE] = theoreticalFloatRpm(cfg_, true);
    v[S_FLOAT_RPM_EXHAUST] = theoreticalFloatRpm(cfg_, false);
    v[S_AFTERFIRE_TOTAL] = static_cast<double>(afterfireTotal_);
    v[S_BMEP_BAR] = lastCycle_.valid ? lastCycle_.bmepBar : 0.0;
    v[S_FRICTION_TORQUE_NM] = lastCycle_.valid
                                  ? (lastCycle_.durationS > 1e-9
                                         ? (lastCycle_.imepBar - lastCycle_.bmepBar) * 1e5 * d_.displacement /
                                               kFourPi
                                         : 0.0)
                                  : 0.0;
    v[S_WHEEL_TORQUE_NM] = wheelTorque;
    v[S_CHT_STEADY_C] = chtSteadyC;
    return out;
}

ExcitationFrame EngineSim::takeExcitationFrame() {
    ExcitationFrame fr;
    FlowState f;
    flowsFromState(y_.data(), f);
    const double omega = speedLocked_ ? lockOmega_ : y_[OMEGA];
    fr.rpm = static_cast<float>(std::abs(omega) * 60.0 / kTwoPi);
    fr.cycleAngleRad = static_cast<float>(wrap4pi(y_[THETA]));
    fr.throttle = static_cast<float>(throttle_);
    fr.cylPressurePa = static_cast<float>(f.p[2]);
    fr.cylTempK = static_cast<float>(f.T[2]);
    fr.exhPressurePa = static_cast<float>(f.p[3]);
    fr.exhTempK = static_cast<float>(f.T[3]);
    fr.intakePressurePa = static_cast<float>(f.p[1]);
    fr.intakeLiftMm = static_cast<float>(std::max(0.0, y_[VIN_L]) * 1000.0);
    fr.exhaustLiftMm = static_cast<float>(std::max(0.0, y_[VEX_L]) * 1000.0);
    fr.airflowKgS = static_cast<float>(std::max(0.0, f.path + f.bypass));
    fr.fuelFlowKgS = static_cast<float>(std::max(0.0, f.fuelMain + f.fuelPilot));
    fr.venturiMm = static_cast<float>(cfg_.venturiMm);
    fr.headerLengthMm = static_cast<float>(cfg_.headerLengthMm);
    fr.lashIntakeMm = static_cast<float>(cfg_.intakeLashMm);
    fr.lashExhaustMm = static_cast<float>(cfg_.exhaustLashMm);
    fr.springRateNPerMm = static_cast<float>(cfg_.valveSpringRateNPerMm);
    fr.compressionRatio = static_cast<float>(cfg_.compressionRatio);
    fr.burnFraction = static_cast<float>(telemetryBurnFraction());
    fr.knockIntegral = static_cast<float>(y_[KNOCK]);
    uint32_t flags = eventFlags_;
    if (running_) flags |= A_RUNNING;
    if (running_ && starterEngaged_) flags |= A_STARTER;
    if (kickActive_) flags |= A_KICK;
    if (limiterActive_) flags |= A_LIMITER_ACTIVE;
    if (comb_.active && !comb_.misfired) flags |= A_COMBUSTION;
    fr.flags = flags;
    fr.exhaustType = cfg_.exhaustType;
    fr.cdiType = cfg_.cdiType;
    eventFlags_ = 0;
    return fr;
}

double EngineSim::telemetryBurnFraction() const {
    if (!comb_.active || comb_.misfired) return 0.0;
    const double u = (y_[THETA] - comb_.sparkTheta - comb_.delayRad) / std::max(1e-6, comb_.burnDurRad);
    if (u <= 0.0) return 0.0;
    if (u >= 1.0) return 1.0;
    return 1.0 - std::exp(-5.0 * std::pow(u, comb_.wiebeM + 1.0));
}

// ============================================================================
// Valve float estimate
// ============================================================================
double EngineSim::theoreticalFloatRpm(const EngineConfig& inCfg, bool intake) {
    const EngineConfig c = EngineConfig::sanitize(inCfg);
    const double dur = deg2rad(c.camDurationDeg + (intake ? 0.0 : 8.0));
    const double k = kPi / (0.5 * dur);
    const double lift = (intake ? c.camLiftIntakeMm : c.camLiftExhaustMm) * 1e-3;
    const double lash = (intake ? c.intakeLashMm : c.exhaustLashMm) * 1e-3;
    const double dia = (intake ? c.intakeValveMm : c.exhaustValveMm) * 1e-3;
    const double dRatio = intake ? (dia / 0.025) : (dia / 0.0215);
    const double mass = (intake ? 0.036 : 0.040) * dRatio * dRatio;

    // Float starts at the lowest crank speed for which m*y''(theta)*omega^2 exceeds
    // the spring force at that same point of the lobe.
    double minOmegaSq = std::numeric_limits<double>::max();
    constexpr int kSamples = 720;
    for (int i = 0; i <= kSamples; ++i) {
        const double x = kTwoPi * i / kSamples;
        const double sa = std::sin(x);
        const double ca = std::cos(x);
        const double y = lift * (0.5 * (1.0 - ca) + kCamHarmonic * sa * sa);
        const double d2y = lift * (0.5 * ca + 2.0 * kCamHarmonic * (ca * ca - sa * sa)) * k * k;
        if (y <= lash || d2y >= 0.0) continue;
        const double force = c.valveSpringPreloadN + c.valveSpringRateNPerMm * 1000.0 * (y - lash);
        minOmegaSq = std::min(minOmegaSq, force / (mass * -d2y));
    }
    return std::sqrt(minOmegaSq) * 60.0 / kTwoPi;
}

// ============================================================================
// Dyno sweep and diagnostics
// ============================================================================
namespace {

SteadyPoint measureSteady(const EngineConfig& cfg, double rpm, double throttle,
                          int warmupCycles, int measureCycles, uint64_t seed) {
    EngineSim sim(cfg, seed);
    sim.setSpeedLock(true, rpm);
    sim.setControls(throttle, 0.0, 0, true);
    sim.preheat(430.0, 800.0);  // a dyno pull starts with a warm engine
    const int total = warmupCycles + measureCycles;
    uint64_t last = sim.completedCycles();
    int done = 0;
    int guard = 0;
    std::vector<double> torques;
    torques.reserve(static_cast<size_t>(measureCycles));
    SteadyPoint acc;
    acc.rpm = rpm;

    while (done < total && guard++ < 6000000) {
        sim.stepFixed();
        const uint64_t now = sim.completedCycles();
        if (now == last) continue;
        last = now;
        ++done;
        sim.settleThermals(0.5);
        if (done <= warmupCycles) continue;
        const Telemetry t = sim.telemetry();
        const auto& v = t.v;
        acc.torque += v[S_TORQUE_NM];
        acc.power += v[S_POWER_HP];
        acc.ve += v[S_VE];
        acc.afr += v[S_AFR];
        acc.chtC += v[S_CHT_STEADY_C];
        acc.egtC += v[S_EGT_C];
        acc.knockIntegral = std::max(acc.knockIntegral, v[S_KNOCK_INTEGRAL]);
        acc.mapKpa += sim.lastCycleMapPa() / 1000.0;
        acc.backpressure += v[S_EXHAUST_BACKPRESSURE_BAR];
        acc.exhChoked += v[S_EXHAUST_CHOKED_FRAC];
        acc.intakeChoked += v[S_INTAKE_CHOKED_FRAC];
        acc.floatSeverity = std::max(acc.floatSeverity, sim.lastCycleFloatSeverity());
        acc.misfireRate += v[S_MISFIRE_COUNT];
        acc.advanceDeg = v[S_SPARK_ADVANCE_DEG];
        acc.meanPistonSpeed = v[S_MEAN_PISTON_SPEED_MPS];
        acc.airboxVacKpa += (kPAmb - sim.lastCycleAirboxPa()) / 1000.0;
        acc.intakeMach = v[S_INTAKE_MACH_INDEX];
        torques.push_back(v[S_TORQUE_NM]);
        acc.valid = true;
    }
    const double n = static_cast<double>(std::max(1, static_cast<int>(torques.size())));
    if (torques.empty()) return acc;
    acc.torque /= n;
    acc.power /= n;
    acc.ve /= n;
    acc.afr /= n;
    acc.chtC /= n;
    acc.egtC /= n;
    acc.mapKpa /= n;
    acc.backpressure /= n;
    acc.exhChoked /= n;
    acc.intakeChoked /= n;
    acc.misfireRate /= n;
    acc.airboxVacKpa /= n;
    double var = 0.0;
    for (double q : torques) var += (q - acc.torque) * (q - acc.torque);
    var /= n;
    acc.covPct = std::abs(acc.torque) > 0.05 ? (std::sqrt(var) / std::abs(acc.torque)) * 100.0 : 0.0;
    acc.knockMargin = 10.0 * (1.0 - acc.knockIntegral);
    return acc;
}

std::array<double, kDynoStride> packPoint(const SteadyPoint& p) {
    std::array<double, kDynoStride> a{};
    a[D_RPM] = p.rpm;
    a[D_TORQUE_NM] = p.torque;
    a[D_POWER_HP] = p.power;
    a[D_VE] = p.ve;
    a[D_AFR] = p.afr;
    a[D_CHT_C] = p.chtC;
    a[D_EGT_C] = p.egtC;
    a[D_KNOCK_MARGIN_DEG] = p.knockMargin;
    a[D_KNOCK_INTEGRAL_MAX] = p.knockIntegral;
    a[D_MAP_KPA] = p.mapKpa;
    a[D_EXHAUST_BACKPRESSURE_BAR] = p.backpressure;
    a[D_EXHAUST_CHOKED_FRAC] = p.exhChoked;
    a[D_INTAKE_CHOKED_FRAC] = p.intakeChoked;
    a[D_VALVE_FLOAT_SEVERITY] = p.floatSeverity;
    a[D_MISFIRE_RATE] = p.misfireRate;
    a[D_SPARK_ADVANCE_DEG] = p.advanceDeg;
    a[D_MEAN_PISTON_SPEED_MPS] = p.meanPistonSpeed;
    a[D_COV_IMEP] = p.covPct;
    a[D_AIRBOX_VACUUM_KPA] = p.airboxVacKpa;
    a[D_INTAKE_MACH_INDEX] = p.intakeMach;
    return a;
}

// Fixed seed, so every jet sees the same cycle-to-cycle combustion sequence.
SteadyPoint trial(const EngineConfig& cfg, double rpm, double throttle) {
    return measureSteady(cfg, rpm, throttle, 8, 10, 0x1E7ULL);
}

double jetSize(double mm) { return std::round(clampd(mm, 0.60, 1.80) * 100.0) / 100.0; }

// Full-load mixture window for an air-cooled single, and the point aimed for in it.
constexpr double kTargetAfr = 12.6;
constexpr double kRichLimitAfr = 11.8;
constexpr double kLeanLimitAfr = 13.5;

// Keeps the fitted setting if its AFR is in the window and it is within 1 % of the
// best in-window power. Otherwise takes the in-window setting nearest the target
// among those within 0.5 % of that power (or simply the nearest AFR if none is in it).
std::size_t pickMixture(const std::vector<SteadyPoint>& tried, std::size_t current) {
    auto inWindow = [](const SteadyPoint& p) { return p.afr >= kRichLimitAfr && p.afr <= kLeanLimitAfr; };
    double most = -1e9;
    for (const auto& p : tried) {
        if (inWindow(p)) most = std::max(most, p.power);
    }
    const bool any = most > -1e9;
    if (any && inWindow(tried[current]) && tried[current].power >= most - 0.01 * std::abs(most)) return current;
    std::size_t pick = current;
    double err = 1e9;
    for (std::size_t i = 0; i < tried.size(); ++i) {
        if (any && (!inWindow(tried[i]) || tried[i].power < most - 0.005 * std::abs(most))) continue;
        if (std::abs(tried[i].afr - kTargetAfr) < err) {
            err = std::abs(tried[i].afr - kTargetAfr);
            pick = i;
        }
    }
    return pick;
}

struct JetChoice {
    double jet = 0.0;
    SteadyPoint now, best;  // fitted jet and suggested jet at this speed
};

// AFR scales with 1/jet diameter^2, so aim at the target first, then try 0.02 mm
// steps around it and let pickMixture judge them by horsepower.
JetChoice bestMainJet(const EngineConfig& cfg, double rpm) {
    std::vector<double> jets;
    std::vector<SteadyPoint> points;
    auto test = [&](double mm) {
        const double jet = jetSize(mm);
        for (std::size_t i = 0; i < jets.size(); ++i) {
            if (std::abs(jets[i] - jet) < 0.005) return points[i];
        }
        EngineConfig c = cfg;
        c.mainJetMm = jet;
        jets.push_back(jet);
        points.push_back(trial(c, rpm, 1.0));
        return points.back();
    };
    const SteadyPoint now = test(cfg.mainJetMm);  // index 0: the fitted jet
    double aim = cfg.mainJetMm;
    for (int i = 0; i < 2; ++i) {
        aim = jetSize(aim * std::sqrt(clampd(test(aim).afr, 7.0, 25.0) / kTargetAfr));
    }
    for (int k = -3; k <= 3; ++k) test(aim + 0.02 * k);
    const std::size_t pick = pickMixture(points, 0);
    return JetChoice{jets[pick], now, points[pick]};
}

void addJettingAdvice(const EngineConfig& cfg, double peakRpm, std::vector<Diagnostic>& out) {
    constexpr double kLugRpm = 3000.0;
    const double now = jetSize(cfg.mainJetMm);
    const JetChoice high = bestMainJet(cfg, peakRpm);
    const double top = high.jet;
    EngineConfig fitted = cfg;
    fitted.mainJetMm = top;
    const SteadyPoint lugNow = trial(cfg, kLugRpm, 1.0);
    const SteadyPoint lugNew = trial(fitted, kLugRpm, 1.0);

    if (std::abs(top - now) < 0.019) {
        out.push_back({DIAG_OK, fmt("Main jet #%.0f suits full load: %.2f hp at %.0f RPM (AFR %.1f), %.2f hp at %.0f RPM (AFR %.1f).",
                                    now * 100.0, high.now.power, peakRpm, high.now.afr, lugNow.power, kLugRpm, lugNow.afr)});
    } else {
        const bool matters = high.now.afr > 13.8 || high.best.power > 1.02 * high.now.power;
        out.push_back({matters ? DIAG_WARN : DIAG_INFO,
                       fmt("Main jet: try #%.0f (%.2f mm) instead of #%.0f. At %.0f RPM full throttle %.2f -> %.2f hp (AFR %.1f -> %.1f); at %.0f RPM full load %.2f -> %.2f hp (AFR %.1f -> %.1f).",
                           top * 100.0, top, now * 100.0, peakRpm, high.now.power, high.best.power, high.now.afr,
                           high.best.afr, kLugRpm, lugNow.power, lugNew.power, lugNow.afr, lugNew.afr)});
    }

    // Low speed, high load: would a different size serve better there?
    const JetChoice low = bestMainJet(fitted, kLugRpm);
    if (std::abs(low.jet - top) >= 0.039 && low.best.power > 1.01 * lugNew.power) {
        out.push_back({DIAG_INFO, fmt("Low-speed full load alone favours #%.0f: %.2f hp at %.0f RPM vs %.2f hp with #%.0f. A slide carb has one main jet at full slide, so choose by where you ride.",
                                      low.jet * 100.0, low.best.power, kLugRpm, lugNew.power, top * 100.0)});
    }

    // Needle: part-open slide under load at low speed.
    constexpr double kThrottle = 0.60;
    constexpr double kRpm = 3500.0;
    std::vector<SteadyPoint> clips;
    for (int i = 0; i < 5; ++i) {
        EngineConfig c = fitted;
        c.needleClip = i + 1;
        clips.push_back(trial(c, kRpm, kThrottle));
    }
    const int cur = cfg.needleClip - 1;
    const int pick = static_cast<int>(pickMixture(clips, static_cast<std::size_t>(cur)));
    if (pick == cur) {
        out.push_back({DIAG_OK, fmt("Needle clip %d suits %.0f%% throttle at %.0f RPM with a #%.0f main: %.2f hp, AFR %.1f.",
                                    cur + 1, kThrottle * 100.0, kRpm, top * 100.0, clips[cur].power, clips[cur].afr)});
    } else {
        out.push_back({DIAG_INFO, fmt("Needle: with a #%.0f main, try clip %d instead of %d at %.0f%% throttle, %.0f RPM (%.2f -> %.2f hp, AFR %.1f -> %.1f).",
                                      top * 100.0, pick + 1, cur + 1, kThrottle * 100.0, kRpm, clips[cur].power,
                                      clips[pick].power, clips[cur].afr, clips[pick].afr)});
    }
}

}  // namespace

DynoSweepResult EngineSim::runDynoSweep(const EngineConfig& inCfg) {
    const EngineConfig cfg = EngineConfig::sanitize(inCfg);
    DynoSweepResult result;
    const double limiter = (cfg.cdiType == 0) ? 9000.0 : 12800.0;
    const double redline = limiter - 50.0;

    // Full-throttle sweep, 250 RPM grid with a final near-limiter point.
    std::vector<double> rpms;
    for (double r = 1500.0; r <= redline + 0.1; r += 250.0) rpms.push_back(r);
    if (rpms.empty() || rpms.back() < redline - 40.0) rpms.push_back(redline);

    std::vector<SteadyPoint> all;
    all.reserve(rpms.size());
    for (size_t i = 0; i < rpms.size(); ++i) {
        const SteadyPoint p = measureSteady(cfg, rpms[i], 1.0, 9, 5, 0xA11CEULL + i * 7919ULL);
        if (p.valid) all.push_back(p);
    }

    // A dyno pull only plots usable points. Once the valvetrain floats (or torque
    // turns negative from pumping/friction after combustion collapses), further
    // high-RPM points are non-physical for a graph: they made the HP curve dive
    // below zero and produced wild jumps. Keep those points out of the plotted curve
    // while still remembering where float started for the diagnostic log.
    size_t usableCount = all.size();
    for (size_t i = 0; i < all.size(); ++i) {
        if (all[i].floatSeverity > 0.015 || all[i].torque <= 0.0 || all[i].power <= 0.0) {
            usableCount = std::max<size_t>(1, i);
            break;
        }
    }
    double floatFromRpm = 0.0, floatAtOnset = 0.0, floatAtOnsetSeverity = 0.0;
    for (const auto& p : all) {
        if (p.floatSeverity > 0.015) {
            floatFromRpm = p.rpm;
            floatAtOnset = p.rpm;
            floatAtOnsetSeverity = p.floatSeverity;
            break;
        }
    }
    std::vector<SteadyPoint> full(all.begin(), all.begin() + static_cast<std::ptrdiff_t>(usableCount));
    for (const auto& p : full) result.points.push_back(packPoint(p));

    // Part-throttle diagnostic map at 6,000 RPM (or lower for very low limiters).
    const double mapRpm = std::min(6000.0, std::max(3000.0, redline - 500.0));
    std::vector<SteadyPoint> part;
    for (int i = 0; i <= 18; ++i) {
        const double th = 0.10 + 0.05 * i;  // 10% .. 100%
        const SteadyPoint p = measureSteady(cfg, mapRpm, th, 5, 6, 0xB0BULL + i * 104729ULL);
        if (p.valid) {
            part.push_back(p);
        }
    }

    auto addDiag = [&](int sev, const std::string& msg) { result.diagnostics.push_back({sev, msg}); };

    // --- Peak power / torque summary
    if (!full.empty()) {
        auto peakPow = std::max_element(full.begin(), full.end(), [](const SteadyPoint& a, const SteadyPoint& b) { return a.power < b.power; });
        auto peakTrq = std::max_element(full.begin(), full.end(), [](const SteadyPoint& a, const SteadyPoint& b) { return a.torque < b.torque; });
        const double vdCc = 0.25 * kPi * cfg.boreMm * cfg.boreMm * cfg.strokeMm / 1000.0;
        addDiag(DIAG_INFO, fmt("Full-throttle pull: %.1f hp @ %.0f RPM, %.1f Nm @ %.0f RPM (%.0f cc, CR %.1f:1).",
                               peakPow->power, peakPow->rpm, peakTrq->torque, peakTrq->rpm, vdCc,
                               cfg.compressionRatio));
    }

    // --- Knock margin
    if (!full.empty()) {
        auto worst = std::max_element(full.begin(), full.end(), [](const SteadyPoint& a, const SteadyPoint& b) { return a.knockIntegral < b.knockIntegral; });
        if (worst->knockIntegral >= 0.98) {
            addDiag(DIAG_CRIT, fmt("Knock predicted near %.0f RPM: autoignition integral %.2f, margin %.0f%%. Retard spark 2-5 deg, lower CR, enrich WOT, or use higher-RON fuel (%.0f RON).",
                                    worst->rpm, worst->knockIntegral, worst->knockMargin * 10.0, cfg.fuelOctaneRon));
        } else if (worst->knockIntegral >= 0.80) {
            addDiag(DIAG_WARN, fmt("Knock margin is thin at %.0f RPM: integral %.2f (%.0f%% margin) on %.0f RON at CR %.1f:1. Retard timing slightly or use premium fuel.",
                                    worst->rpm, worst->knockIntegral, worst->knockMargin * 10.0, cfg.fuelOctaneRon, cfg.compressionRatio));
        } else {
            addDiag(DIAG_OK, fmt("No knock: worst autoignition integral %.2f at %.0f RPM (%.0f%% margin, %.0f RON, CR %.1f:1).",
                                  worst->knockIntegral, worst->rpm, worst->knockMargin * 10.0, cfg.fuelOctaneRon, cfg.compressionRatio));
        }
    }

    // --- Thermal
    if (!full.empty()) {
        auto worstCht = std::max_element(full.begin(), full.end(), [](const SteadyPoint& a, const SteadyPoint& b) { return a.chtC < b.chtC; });
        auto worstEgt = std::max_element(full.begin(), full.end(), [](const SteadyPoint& a, const SteadyPoint& b) { return a.egtC < b.egtC; });
        const bool chtBad = worstCht->chtC > 250.0;
        const bool egtBad = worstEgt->egtC > 900.0;
        if (worstCht->chtC > 270.0 || worstEgt->egtC > 980.0) {
            addDiag(DIAG_CRIT, fmt("Overheat risk: steady CHT %.0f C at %.0f RPM, EGT %.0f C. Enrich WOT, retard timing, reduce CR or add oil cooling.",
                                    worstCht->chtC, worstCht->rpm, worstEgt->egtC));
        } else if (chtBad || egtBad) {
            addDiag(DIAG_WARN, fmt("Thermal load high: CHT %.0f C, EGT %.0f C at redline. Enrich the main circuit or retard ignition for headroom.",
                                    worstCht->chtC, worstEgt->egtC));
        } else {
            addDiag(DIAG_OK, fmt("Thermal headroom: peak steady CHT %.0f C, peak EGT %.0f C (limits 250 C / 900 C).",
                                  worstCht->chtC, worstEgt->egtC));
        }
    }

    // --- Exhaust choke
    if (full.size() > 3) {
        const double peakTorque = std::max_element(full.begin(), full.end(), [](const SteadyPoint& a, const SteadyPoint& b) { return a.torque < b.torque; })->torque;
        const SteadyPoint* choke = nullptr;
        for (const auto& p : full) {
            if (p.rpm > 0.5 * redline && p.exhChoked > 0.30 && p.backpressure > 0.11 &&
                p.torque < 0.90 * peakTorque) {
                choke = &p;
                break;
            }
        }
        if (choke != nullptr) {
            const char* type = cfg.exhaustType == 0 ? "Stock Quiet muffler" : (cfg.exhaustType == 1 ? "28 mm dB killer" : "open pipe");
            addDiag(DIAG_WARN, fmt("Exhaust choked above %.0f RPM (%s, %.0f mm header): backpressure %.2f bar, VE falls to %.0f%%, torque -%.0f%% vs peak. Fit a free-flowing muffler/header.",
                                    choke->rpm, type, cfg.headerIdMm, choke->backpressure, choke->ve * 100.0,
                                    (1.0 - choke->torque / peakTorque) * 100.0));
        } else {
            const SteadyPoint& top = full.back();
            addDiag(DIAG_OK, fmt("Exhaust not flow-limited: %s / %.0f mm header holds backpressure to %.2f bar at %.0f RPM (VE %.0f%%).",
                                  cfg.exhaustType == 0 ? "stock muffler" : (cfg.exhaustType == 1 ? "dB killer" : "open pipe"),
                                  cfg.headerIdMm, top.backpressure, top.rpm, top.ve * 100.0));
        }
    }

    // --- Intake choke / low-RPM velocity
    if (full.size() > 3) {
        const double peakTorque = std::max_element(full.begin(), full.end(), [](const SteadyPoint& a, const SteadyPoint& b) { return a.torque < b.torque; })->torque;
        const SteadyPoint* choke = nullptr;
        for (const auto& p : full) {
            if (p.rpm > 0.55 * redline && p.intakeChoked > 0.40 && p.mapKpa < 88.0 &&
                p.torque < 0.90 * peakTorque) {
                choke = &p;
                break;
            }
        }
        if (choke != nullptr) {
            addDiag(DIAG_WARN, fmt("Intake tract choking above %.0f RPM: %s filter, %.0f mm venturi, MAP %.0f kPa, VE %.0f%%. Enlarge the venturi/filter or shorten the runner.",
                                    choke->rpm, cfg.filterType == 0 ? "stock airbox" : (cfg.filterType == 1 ? "cone" : "velocity-stack"),
                                    cfg.venturiMm, choke->mapKpa, choke->ve * 100.0));
        }
        auto low = std::min_element(full.begin(), full.end(), [](const SteadyPoint& a, const SteadyPoint& b) { return std::abs(a.rpm - 3000.0) < std::abs(b.rpm - 3000.0); });
        if (low != full.end() && low->ve < 0.62 && cfg.venturiMm >= 24.0) {
            addDiag(DIAG_WARN, fmt("Low-RPM intake velocity loss: %.0f mm venturi leaves only %.0f%% VE at 3,000 RPM (MAP %.0f kPa). A smaller carburettor restores signal and low-end torque.",
                                    cfg.venturiMm, low->ve * 100.0, low->mapKpa));
        } else if (choke == nullptr) {
            addDiag(DIAG_OK, fmt("Intake tract adequate: %.0f mm venturi / %s filter, VE %.0f%% at %.0f RPM, MAP %.0f kPa.",
                                  cfg.venturiMm, cfg.filterType == 0 ? "stock airbox" : (cfg.filterType == 1 ? "cone" : "velocity stack"),
                                  full.back().ve * 100.0, full.back().rpm, full.back().mapKpa));
        }
    }

    // --- Valve float
    if (!full.empty()) {
        const double fIn = theoreticalFloatRpm(cfg, true);
        const double fEx = theoreticalFloatRpm(cfg, false);
        const double fMin = std::min(fIn, fEx);
        if (floatFromRpm > 0.0) {
            const int sev = (floatAtOnset < limiter - 300.0) ? DIAG_CRIT : DIAG_WARN;
            addDiag(sev, fmt("Valve float detected from %.0f RPM: valve lift lags the cam profile (severity %.1f%%, %.0f N/mm springs). Fit stiffer springs or reduce lift/duration.",
                              floatAtOnset, floatAtOnsetSeverity * 100.0, cfg.valveSpringRateNPerMm));
        } else {
            addDiag(DIAG_OK, fmt("Valvetrain follows the cam to %.0f RPM: spring %.0f N/mm, theoretical float %.0f RPM (%s).",
                                  all.empty() ? full.back().rpm : all.back().rpm, cfg.valveSpringRateNPerMm, fMin,
                                  fIn < fEx ? "intake" : "exhaust"));
        }
    }

    // --- Mean piston speed (evaluated at the highest simulated point, even if the graph stops earlier)
    if (!all.empty()) {
        const SteadyPoint& top = all.back();
        if (top.meanPistonSpeed > 22.0) {
            addDiag(DIAG_WARN, fmt("Mean piston speed reaches %.1f m/s at %.0f RPM (reliability limit ~22 m/s). Short-stroke the crank or lower the rev limit.",
                                    top.meanPistonSpeed, top.rpm));
        } else {
            addDiag(DIAG_OK, fmt("Mean piston speed %.1f m/s at %.0f RPM stays below the 22 m/s reliability limit.",
                                  top.meanPistonSpeed, top.rpm));
        }
    }

    // --- Valve lash: lost motion, noise and float margin
    {
        const double lashI = cfg.intakeLashMm;
        const double lashE = cfg.exhaustLashMm;
        const double lashMax = std::max(lashI, lashE);
        if (lashMax > 0.0601) {
            addDiag(lashMax > 0.10 ? DIAG_WARN : DIAG_INFO,
                    fmt("Valve lash I %.2f / E %.2f mm is looser than the stock 0.03-0.05 mm cap: clearance is subtracted from lift and shortens both ramp ends, ticking is louder and float margin tightens. Peak-power loss is small at this clearance; excessive lash mainly costs top-end breathing and valve-train life.",
                        lashI, lashE));
        } else {
            addDiag(DIAG_INFO, fmt("Valve lash I %.2f / E %.2f mm (stock cap 0.03-0.05 mm): lash only trims lost motion from the lobe ramps, so peak power changes by a few tenths of a horsepower across 0.03-0.15 mm; its main effects are ticking level and valve-float margin.",
                        lashI, lashE));
        }
    }

    // --- Part-throttle mixture zones
    auto rangeText = [&](size_t i0, size_t i1) {
        const int a = static_cast<int>(std::lround((0.10 + 0.05 * static_cast<double>(i0)) * 100.0));
        const int b = static_cast<int>(std::lround((0.10 + 0.05 * static_cast<double>(i1)) * 100.0));
        return a == b ? fmt("%d%%", a) : fmt("%d-%d%%", a, b);
    };
    if (!part.empty()) {
        bool anyMixtureIssue = false;
        // Lean zones: lean AFR plus elevated COV / misfires.
        size_t i = 0;
        while (i < part.size()) {
            const bool leanBad = part[i].afr > 15.4 && (part[i].misfireRate > 0.15 || part[i].covPct > 22.0);
            if (!leanBad) { ++i; continue; }
            size_t j = i;
            while (j + 1 < part.size() && part[j + 1].afr > 15.2 && (part[j + 1].misfireRate > 0.12 || part[j + 1].covPct > 18.0)) ++j;
            double afr = 0, misf = 0, cov = 0;
            for (size_t k = i; k <= j; ++k) { afr += part[k].afr; misf += part[k].misfireRate; cov += part[k].covPct; }
            const double cnt = static_cast<double>(j - i + 1);
            addDiag(part[i].misfireRate > 0.25 ? DIAG_CRIT : DIAG_WARN,
                    fmt("Lean misfire zone at %s throttle (%.0f RPM): AFR %.1f, %.0f%% misfires, COV %.0f%%. %s",
                        rangeText(i, j).c_str(), mapRpm, afr / cnt, (misf / cnt) * 100.0, cov / cnt,
                        cfg.needleClip < 5 ? "Raise the needle clip (richer) or enlarge the main/pilot jet."
                                           : "Needle clip is already fully rich: enlarge the main/pilot jet."));
            anyMixtureIssue = true;
            i = j + 1;
        }
        // Rich zones.
        i = 0;
        while (i < part.size()) {
            const bool richBad = part[i].afr < 11.0 && (part[i].misfireRate > 0.15 || part[i].covPct > 22.0);
            if (!richBad) { ++i; continue; }
            size_t j = i;
            while (j + 1 < part.size() && part[j + 1].afr < 11.2 && (part[j + 1].misfireRate > 0.12 || part[j + 1].covPct > 18.0)) ++j;
            double afr = 0, misf = 0, cov = 0;
            for (size_t k = i; k <= j; ++k) { afr += part[k].afr; misf += part[k].misfireRate; cov += part[k].covPct; }
            const double cnt = static_cast<double>(j - i + 1);
            addDiag(part[i].misfireRate > 0.25 ? DIAG_CRIT : DIAG_WARN,
                    fmt("Over-rich zone at %s throttle (%.0f RPM): AFR %.1f, %.0f%% misfires, COV %.0f%%. %s",
                        rangeText(i, j).c_str(), mapRpm, afr / cnt, (misf / cnt) * 100.0, cov / cnt,
                        cfg.needleClip > 1 ? "Lower the needle clip (leaner) or fit a smaller pilot/main jet."
                                           : "Needle clip is already fully lean: fit a smaller pilot/main jet."));
            anyMixtureIssue = true;
            i = j + 1;
        }
        if (!anyMixtureIssue) {
            // Report the mid-throttle mixture window so the user sees the needle circuit is healthy.
            double afrMid = 0, covMid = 0, misfMid = 0;
            int cnt = 0;
            for (const auto& p : part) {
                const double th = 0.10 + 0.05 * (&p - part.data());
                if (th >= 0.50 && th <= 0.80) { afrMid += p.afr; covMid += p.covPct; misfMid += p.misfireRate; ++cnt; }
            }
            if (cnt > 0) {
                const double afrMean = afrMid / cnt;
                const double covMean = covMid / cnt;
                const double misfMean = (misfMid / cnt) * 100.0;
                if (afrMean > 15.2) {
                    addDiag(DIAG_WARN, fmt("Needle circuit lean at 50-80%% throttle (%.0f RPM): mean AFR %.1f, COV %.1f%%, misfires %.0f%%. Enrich the needle circuit (raise clip toward 5) or enlarge the main/pilot jet.",
                                            mapRpm, afrMean, covMean, misfMean));
                } else if (afrMean < 11.6) {
                    addDiag(DIAG_WARN, fmt("Needle circuit rich at 50-80%% throttle (%.0f RPM): mean AFR %.1f, COV %.1f%%, misfires %.0f%%. Lower the needle clip (toward 1) or fit a smaller main/pilot jet.",
                                            mapRpm, afrMean, covMean, misfMean));
                } else {
                    addDiag(DIAG_OK, fmt("Needle circuit clean at 50-80%% throttle (%.0f RPM): mean AFR %.1f, COV %.1f%%, misfires %.0f%%.",
                                          mapRpm, afrMean, covMean, misfMean));
                }
            }
        }
        // Idle / low-throttle stability (15-25 % throttle, where cycle torque is high
        // enough for COV to be meaningful).
        double covLow = 0, misfLow = 0, trqLow = 0;
        int cntLow = 0;
        for (size_t k = 0; k < part.size(); ++k) {
            const double th = 0.10 + 0.05 * static_cast<double>(k);
            if (th >= 0.15 && th <= 0.25) {
                covLow += part[k].covPct;
                misfLow += part[k].misfireRate;
                trqLow += part[k].torque;
                ++cntLow;
            }
        }
        const double meanTrqLow = cntLow > 0 ? trqLow / cntLow : 0.0;
        if (cntLow > 0 && ((misfLow / cntLow) > 0.20 || (covLow / cntLow > 35.0 && meanTrqLow > 1.0))) {
            addDiag(DIAG_WARN, fmt("Poor low-throttle stability (15-25%% throttle, %.0f RPM): misfires %.0f%%, COV %.0f%%. Re-jet the pilot circuit (%.2f mm) and check idle mixture.",
                                    mapRpm, (misfLow / cntLow) * 100.0, covLow / cntLow, cfg.pilotJetMm));
        }
    }

    // --- Main jet and needle, judged by horsepower under load
    if (!full.empty()) {
        const auto peakPow = std::max_element(full.begin(), full.end(), [](const SteadyPoint& a, const SteadyPoint& b) { return a.power < b.power; });
        addJettingAdvice(cfg, peakPow->rpm, result.diagnostics);
    }

    // --- Rev limiter / CDI
    if (cfg.cdiType == 0) {
        if (!full.empty() && full.size() >= 2) {
            const double lastTorque = full.back().torque;
            const double peakT = std::max_element(full.begin(), full.end(), [](const SteadyPoint& a, const SteadyPoint& b) { return a.torque < b.torque; })->torque;
            if (lastTorque > 0.88 * peakT) {
                addDiag(DIAG_WARN, fmt("Stock CDI cuts spark at %.0f RPM while torque is still %.0f%% of peak. An uncapped racing CDI (limit 12,800 RPM) unlocks over-rev, subject to valve float and piston-speed limits.",
                                        limiter, lastTorque / peakT * 100.0));
            }
        }
    } else {
        if (!full.empty() && full.back().rpm < redline - 100.0) {
            addDiag(DIAG_INFO, fmt("Racing CDI active: rev limiter raised to %.0f RPM with hard spark cut. The pull is plotted to %.0f RPM; points above are omitted from the graph because valve float/negative torque there is not a usable power reading.", limiter, full.back().rpm));
        } else {
            addDiag(DIAG_INFO, fmt("Racing CDI active: rev limiter raised to %.0f RPM with hard spark cut. Sweep ended at %.0f RPM.", limiter, redline));
        }
    }
    if (cfg.cdiType == 0) {
        addDiag(DIAG_INFO, fmt("Stock CDI: rev limiter %.0f RPM with spark cut; sweep ended at %.0f RPM.", limiter, full.empty() ? redline : full.back().rpm));
    }
    if (!full.empty() && !all.empty() && full.back().rpm < all.back().rpm - 1.0) {
        addDiag(DIAG_INFO, fmt("Dyno graph truncated at %.0f RPM: the next grid point (%.0f RPM) already shows valve float or negative torque, so higher points are excluded from the curve and peak numbers.", full.back().rpm, all[usableCount < all.size() ? usableCount : all.size() - 1].rpm));
    }

    // Sort by severity (critical first), stable within severity.
    std::stable_sort(result.diagnostics.begin(), result.diagnostics.end(),
                     [](const Diagnostic& a, const Diagnostic& b) { return a.severity > b.severity; });
    return result;
}

}  // namespace xrm
