#include "audio_synth.h"
#include "engine_sim.h"

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <vector>

using namespace xrm;

namespace {

// Simulates a dyno-locked engine for a number of completed cycles and returns the
// telemetry snapshot at the last cycle closure.
Telemetry runLocked(const EngineConfig& cfg, double rpm, double throttle, int cycles,
                    uint64_t seed = 1234) {
    EngineSim sim(cfg, seed);
    sim.setSpeedLock(true, rpm);
    sim.setControls(throttle, 0.0, 0, true);
    sim.preheat(430.0, 800.0);  // same warm start as a dyno point
    uint64_t last = sim.completedCycles();
    int done = 0;
    int guard = 0;
    while (done < cycles && guard++ < 2000000) {
        sim.stepFixed();
        const uint64_t now = sim.completedCycles();
        if (now != last) {
            last = now;
            ++done;
        }
    }
    return sim.telemetry();
}

double stockPowerHp() {
    const DynoSweepResult res = EngineSim::runDynoSweep(EngineConfig::preset(0));
    double peak = 0.0;
    for (const auto& p : res.points) peak = std::max(peak, p[D_POWER_HP]);
    return peak;
}

}  // namespace

TEST(EngineConfig, PresetsAreSanitisedAndHaveExpectedDisplacement) {
    const EngineConfig stock = EngineConfig::preset(0);
    EXPECT_NEAR(stock.boreMm, 54.0, 1e-9);
    EXPECT_NEAR(stock.strokeMm, 55.5, 1e-9);
    EXPECT_NEAR(stock.compressionRatio, 9.1, 1e-9);
    const double vdCc = 0.25 * kPi * stock.boreMm * stock.boreMm * stock.strokeMm / 1000.0;
    EXPECT_NEAR(vdCc, 127.1, 0.3);
    EXPECT_NEAR(stock.intakeLashMm, 0.04, 1e-9);
    EXPECT_NEAR(stock.exhaustLashMm, 0.04, 1e-9);

    const EngineConfig street = EngineConfig::preset(1);
    const EngineConfig race = EngineConfig::preset(2);
    EXPECT_GT(street.boreMm, stock.boreMm);
    EXPECT_GT(race.boreMm, street.boreMm);
    EXPECT_GT(race.compressionRatio, street.compressionRatio);

    // Deliberately out-of-range inputs must clamp instead of reaching the solver.
    EngineConfig wild = race;
    wild.boreMm = 500.0;
    wild.compressionRatio = 40.0;
    wild.venturiMm = 1.0;
    wild.advanceMidRpm = 9000.0;
    wild.advanceHighRpm = 1000.0;
    const EngineConfig safe = EngineConfig::sanitize(wild);
    EXPECT_LE(safe.boreMm, 63.0);
    EXPECT_LE(safe.compressionRatio, 13.5);
    EXPECT_GE(safe.venturiMm, 19.0);
    EXPECT_GT(safe.advanceHighRpm, safe.advanceMidRpm);
}

TEST(EngineSim, CrankSliderReachesTdcAndBdcAndMeanPistonSpeedIsExact) {
    EngineSim sim(EngineConfig::preset(0), 7);
    sim.setSpeedLock(true, 6000.0);
    sim.setControls(0.0, 0.0, 0, true);
    double minPos = 1e9, maxPos = -1e9, maxRodAngle = 0.0, maxAccel = 0.0;
    double meanSpeed = 0.0;
    for (int i = 0; i < 2000; ++i) {
        sim.stepFixed();
        const Telemetry t = sim.telemetry();
        minPos = std::min(minPos, t.v[S_PISTON_POS_MM]);
        maxPos = std::max(maxPos, t.v[S_PISTON_POS_MM]);
        maxRodAngle = std::max(maxRodAngle, std::abs(t.v[S_ROD_ANGLE_RAD]));
        maxAccel = std::max(maxAccel, std::abs(t.v[S_PISTON_ACCEL_MPS2]));
        meanSpeed = t.v[S_MEAN_PISTON_SPEED_MPS];
    }
    EXPECT_NEAR(minPos, 0.0, 0.5);
    EXPECT_NEAR(maxPos, 55.5, 0.05);
    EXPECT_NEAR(meanSpeed, 2.0 * 0.0555 * (6000.0 / 60.0), 1e-6);
    const double expectedRodAngle = std::asin((55.5 * 0.5) / 100.0);
    EXPECT_NEAR(maxRodAngle, expectedRodAngle, 0.01);
    EXPECT_GT(maxAccel, 1000.0);
}

TEST(EngineSim, StockEngineMakesRealisticWideOpenThrottleTorque) {
    const Telemetry full = runLocked(EngineConfig::preset(0), 6000.0, 1.0, 14);
    EXPECT_GT(full.v[S_TORQUE_NM], 6.5);
    EXPECT_LT(full.v[S_TORQUE_NM], 14.0);
    EXPECT_NEAR(full.v[S_SPARK_ADVANCE_DEG], 29.7, 0.5);
    EXPECT_GT(full.v[S_VE], 0.65);
    EXPECT_LT(full.v[S_VE], 1.05);
    EXPECT_GT(full.v[S_AFR], 10.5);
    EXPECT_LT(full.v[S_AFR], 15.5);
    EXPECT_NEAR(full.v[S_MEAN_PISTON_SPEED_MPS], 11.10, 0.02);
    // The snapshot is taken at the spark, part-way up the compression stroke.
    EXPECT_GT(full.v[S_CYL_PRESSURE_BAR], 5.0);
    EXPECT_TRUE(std::isfinite(full.v[S_POWER_HP]));

    // Part throttle must produce less torque and a throttled manifold.
    const Telemetry part = runLocked(EngineConfig::preset(0), 6000.0, 0.25, 14);
    EXPECT_LT(part.v[S_TORQUE_NM], full.v[S_TORQUE_NM]);
    EXPECT_LT(part.v[S_INTAKE_PRESSURE_BAR], 0.98);
    EXPECT_TRUE(std::isfinite(part.v[S_AFR]));
}

TEST(EngineSim, ClosedThrottleIdleIsControlledAndStable) {
    EngineSim sim(EngineConfig::preset(0), 4321);
    sim.setControls(0.0, 0.0, 0, true);
    double rpmMin = 1e9, rpmMax = 0.0;
    for (int i = 0; i < 120000; ++i) {  // 3.0 s at 40 kHz
        sim.stepFixed();
        if (i > 80000) {
            const double rpm = sim.telemetry().v[S_RPM];
            rpmMin = std::min(rpmMin, rpm);
            rpmMax = std::max(rpmMax, rpm);
        }
    }
    EXPECT_GT(rpmMin, 1000.0);
    EXPECT_LT(rpmMax, 2600.0);
    const Telemetry t = sim.telemetry();
    EXPECT_TRUE(t.v[S_FLAGS] != 0.0);
}

TEST(EngineSim, KnockIntegralRespondsToCompressionOctaneAndTiming) {
    EngineConfig stock = EngineConfig::preset(0);
    Telemetry base = runLocked(stock, 3000.0, 1.0, 12, 99);
    EXPECT_LT(base.v[S_KNOCK_INTEGRAL], 0.85);

    EngineConfig aggressive = stock;
    aggressive.compressionRatio = 13.2;
    aggressive.fuelOctaneRon = 91.0;
    aggressive.baseTimingDeg = 15.0;
    aggressive.advanceMidDeg = 25.0;
    Telemetry knock = runLocked(aggressive, 3000.0, 1.0, 12, 99);
    EXPECT_GT(knock.v[S_KNOCK_INTEGRAL], base.v[S_KNOCK_INTEGRAL] * 1.5);
    EXPECT_GT(knock.v[S_KNOCK_INTEGRAL], 0.8);
    EXPECT_LT(knock.v[S_KNOCK_MARGIN_DEG], base.v[S_KNOCK_MARGIN_DEG]);

    EngineConfig premium = aggressive;
    premium.fuelOctaneRon = 102.0;
    Telemetry betterFuel = runLocked(premium, 3000.0, 1.0, 12, 99);
    EXPECT_LT(betterFuel.v[S_KNOCK_INTEGRAL], knock.v[S_KNOCK_INTEGRAL]);
}

TEST(EngineSim, WeakValveSpringsInduceFloatThatStifferSpringsCure) {
    EngineConfig soft = EngineConfig::preset(0);
    soft.cdiType = 1;
    soft.valveSpringRateNPerMm = 15.0;
    soft.valveSpringPreloadN = 80.0;
    soft.camLiftIntakeMm = 8.0;
    soft.camDurationDeg = 270.0;

    EngineConfig stiff = soft;
    stiff.valveSpringRateNPerMm = 55.0;
    stiff.valveSpringPreloadN = 300.0;

    const Telemetry softT = runLocked(soft, 9000.0, 1.0, 16, 5);
    const Telemetry stiffT = runLocked(stiff, 9000.0, 1.0, 16, 5);
    EXPECT_GT(softT.v[S_VALVE_FLOAT_SEVERITY], stiffT.v[S_VALVE_FLOAT_SEVERITY]);
    EXPECT_GT(softT.v[S_VALVE_FLOAT_SEVERITY], 0.01);
    EXPECT_LT(EngineSim::theoreticalFloatRpm(soft, true), EngineSim::theoreticalFloatRpm(stiff, true));
    // The floating engine must lose volumetric efficiency versus the controlled one.
    EXPECT_LT(softT.v[S_VE], stiffT.v[S_VE]);
}

TEST(EngineSim, ExhaustAndIntakeRestrictionsReduceTopEndVolumetricEfficiency) {
    EngineConfig stock = EngineConfig::preset(0);
    stock.cdiType = 1;
    Telemetry open = runLocked(stock, 8000.0, 1.0, 14, 11);

    EngineConfig restricted = stock;
    restricted.exhaustType = 0;
    restricted.headerIdMm = 20.0;
    restricted.venturiMm = 19.0;
    restricted.filterType = 0;
    restricted.mainJetMm = 0.86;  // keep mixture in a comparable range
    // Choke the intake further than stock by using a tiny simulated venturi while
    // keeping bore/cam high (sanitisation clamps at 19 mm).
    restricted.boreMm = 63.0;
    restricted.strokeMm = 58.0;
    restricted.camDurationDeg = 270.0;
    restricted.camLiftIntakeMm = 8.0;
    restricted.camLiftExhaustMm = 7.5;
    restricted.valveSpringRateNPerMm = 55.0;
    restricted.valveSpringPreloadN = 300.0;
    const Telemetry r = runLocked(restricted, 8000.0, 1.0, 14, 11);
    EXPECT_GT(r.v[S_AIRFLOW_GPS], 0.0);
    EXPECT_TRUE(std::isfinite(open.v[S_VE]));
    // 181 cc through a 19 mm carb and 20 mm header cannot match the larger stock VE.
    EXPECT_LT(r.v[S_VE], open.v[S_VE]);
}

TEST(DynoSweep, StockSweepProducesFullCurveAndDiagnostics) {
    const DynoSweepResult res = EngineSim::runDynoSweep(EngineConfig::preset(0));
    ASSERT_GE(res.points.size(), 20u);
    EXPECT_LE(res.points.size(), static_cast<size_t>(kMaxDynoPoints));
    double peakHp = 0.0, peakTq = 0.0;
    for (const auto& p : res.points) {
        for (double v : p) EXPECT_TRUE(std::isfinite(v));
        peakHp = std::max(peakHp, p[D_POWER_HP]);
        peakTq = std::max(peakTq, p[D_TORQUE_NM]);
        EXPECT_GT(p[D_RPM], 1000.0);
        EXPECT_GT(p[D_VE], 0.3);
        EXPECT_GT(p[D_AFR], 9.0);
        EXPECT_LT(p[D_AFR], 18.0);
    }
    EXPECT_GT(peakHp, 7.5);
    EXPECT_LT(peakHp, 13.0);
    EXPECT_GT(peakTq, 8.5);
    ASSERT_FALSE(res.diagnostics.empty());
    bool hasSummary = false;
    for (const auto& d : res.diagnostics) {
        if (d.message.find("Full-throttle pull") != std::string::npos) hasSummary = true;
    }
    EXPECT_TRUE(hasSummary);
    EXPECT_LT(stockPowerHp(), 14.0);
}

TEST(DynoSweep, StopsPlottingAtValveFloatOrNegativeTorque) {
    // Racing CDI with stock valve springs: above ~9.5k the valvetrain floats and
    // torque/power collapse. Those points must not reach the graph (they made the
    // HP curve dive below zero and scrambled the peak numbers).
    EngineConfig c = EngineConfig::preset(0);
    c.cdiType = 1;
    c.filterType = 2;
    c.venturiMm = 24.0;
    c.exhaustType = 2;
    c.mainJetMm = 1.02;
    c.pilotJetMm = 0.44;
    const DynoSweepResult res = EngineSim::runDynoSweep(c);
    ASSERT_GE(res.points.size(), 10u);
    EXPECT_LT(res.points.back()[D_RPM], 12700.0);  // limiter is 12,800; float cuts the pull short
    for (const auto& p : res.points) {
        EXPECT_GT(p[D_POWER_HP], 0.0);
        EXPECT_GT(p[D_TORQUE_NM], 0.0);
        EXPECT_LE(p[D_VALVE_FLOAT_SEVERITY], 0.015);
    }
    const bool truncatedNote = std::any_of(res.diagnostics.begin(), res.diagnostics.end(), [](const Diagnostic& d) {
        return d.message.find("Dyno graph truncated") != std::string::npos ||
               d.message.find("omitted from the graph") != std::string::npos;
    });
    EXPECT_TRUE(truncatedNote);
    // Peak figures must come from the plotted points, not from post-float junk.
    double peakHp = 0.0;
    for (const auto& p : res.points) peakHp = std::max(peakHp, p[D_POWER_HP]);
    bool summaryMatches = false;
    for (const auto& d : res.diagnostics) {
        if (d.message.rfind("Full-throttle pull:", 0) == 0) {
            char buf[64];
            std::snprintf(buf, sizeof(buf), "Full-throttle pull: %.1f hp", peakHp);
            summaryMatches = d.message.rfind(buf, 0) == 0;
        }
    }
    EXPECT_TRUE(summaryMatches);
}

TEST(DynoSweep, RacePresetMakesMorePowerThanStreetWhichMakesMoreThanStock) {
    auto peak = [](int preset) {
        const auto r = EngineSim::runDynoSweep(EngineConfig::preset(preset));
        double p = 0.0;
        for (const auto& pt : r.points) p = std::max(p, pt[D_POWER_HP]);
        return p;
    };
    const double stock = peak(0);
    const double street = peak(1);
    const double race = peak(2);
    EXPECT_GT(street, stock);
    EXPECT_GT(race, street * 1.25);
}

TEST(AudioSynth, MechanicalEngineNoiseIsAudibleWithoutExhaustPulses) {
    AudioSynth synth;
    float block[256];
    double peak = 0.0, energy = 0.0;
    bool finite = true;
    int measured = 0;
    float ca = 0.0f;
    for (int b = 0; b < 360; ++b) {
        for (int j = 0; j < 213; ++j) {
            ExcitationFrame f;
            f.rpm = 2600.0f;
            f.throttle = 0.0f;
            ca += 6.2831853f * (2600.0f / 60.0f) / 40000.0f;
            if (ca > 12.56637f) ca -= 12.56637f;
            f.cycleAngleRad = ca;
            f.cylPressurePa = 101325.0f;
            f.exhPressurePa = 101325.0f;
            f.intakePressurePa = 101325.0f;
            f.exhTempK = 500.0f;
            f.intakeLiftMm = f.exhaustLiftMm = 0.0f;  // no exhaust blowdown excitation
            f.flags = A_RUNNING;
            f.exhaustType = 2;
            f.venturiMm = 20.0f;
            f.headerLengthMm = 450.0f;
            f.lashIntakeMm = 0.05f;
            f.lashExhaustMm = 0.10f;
            synth.pushFrame(f);
        }
        synth.render(block, 256, 0.85f);
        if (b >= 120) {
            for (float x : block) {
                if (!std::isfinite(x)) finite = false;
                peak = std::max(peak, static_cast<double>(std::abs(x)));
                energy += static_cast<double>(x) * x;
            }
            ++measured;
        }
    }
    const double rms = std::sqrt(energy / (static_cast<double>(measured) * 256.0));
    EXPECT_TRUE(finite);
    EXPECT_GT(peak, 0.02);
    EXPECT_GT(rms, 0.004);
    EXPECT_LE(peak, 1.0);
}

TEST(AudioSynth, OpenPipeProducesStableLoudAudioInsteadOfNaN) {
    auto renderPipe = [](int exhaustType) {
        AudioSynth synth;
        float block[256];
        double peak = 0.0, energy = 0.0;
        bool finite = true;
        int measured = 0;
        float ca = 0.0f;
        for (int b = 0; b < 420; ++b) {
            for (int j = 0; j < 213; ++j) {
                ExcitationFrame f;
                f.rpm = 6000.0f;
                f.throttle = 1.0f;
                ca += 6.2831853f * (6000.0f / 60.0f) / 40000.0f;
                if (ca > 12.56637f) ca -= 12.56637f;
                f.cycleAngleRad = ca;
                const bool evo = ca > 2.0f && ca < 4.5f;
                f.exhaustLiftMm = evo ? 5.0f * std::sin((ca - 2.0f) / 2.5f * 3.14159265f) : 0.0f;
                f.intakeLiftMm = (ca > 8.0f && ca < 10.0f) ? 4.0f : 0.0f;
                f.cylPressurePa = ca < 2.0f ? 4000000.0f : 1200000.0f;
                f.exhPressurePa = 110000.0f;
                f.exhTempK = 900.0f;
                f.intakePressurePa = 95000.0f;
                f.flags = A_RUNNING;
                f.exhaustType = exhaustType;
                f.venturiMm = 20.0f;
                f.headerLengthMm = 450.0f;
                f.lashIntakeMm = 0.05f;
                f.lashExhaustMm = 0.10f;
                synth.pushFrame(f);
            }
            synth.render(block, 256, 0.85f);
            if (b >= 120) {
                for (float x : block) {
                    if (!std::isfinite(x)) finite = false;
                    peak = std::max(peak, static_cast<double>(std::abs(x)));
                    energy += static_cast<double>(x) * x;
                }
                ++measured;
            }
        }
        struct Out { bool finite; double peak; double rms; } o{};
        o.finite = finite;
        o.peak = peak;
        o.rms = std::sqrt(energy / (static_cast<double>(measured) * 256.0));
        return o;
    };
    const auto stock = renderPipe(0);
    const auto open = renderPipe(2);
    EXPECT_TRUE(stock.finite);
    EXPECT_TRUE(open.finite);
    EXPECT_GT(open.peak, 0.2);
    EXPECT_GT(open.rms, 0.05);
    EXPECT_GT(open.rms, stock.rms);  // the open pipe must not lose level
    EXPECT_LE(open.peak, 1.0);
}

TEST(AudioSynth, RendersFiniteNonSilentProceduralAudioFromLivePhysics) {
    EngineSim sim(EngineConfig::preset(0), 77);
    sim.setControls(0.0, 0.0, 0, true);
    AudioSynth synth;
    float block[256];
    double peak = 0.0, energy = 0.0;
    bool finite = true;
    for (int b = 0; b < 240; ++b) {
        if (b == 80) sim.setControls(0.6, 0.0, 1, true);
        for (int j = 0; j < 213; ++j) {  // 213 * 40 kHz ~= 256 * 48 kHz
            sim.stepFixed();
            synth.pushFrame(sim.takeExcitationFrame());
        }
        synth.render(block, 256, 0.85f);
        for (float x : block) {
            if (!std::isfinite(x)) finite = false;
            peak = std::max(peak, static_cast<double>(std::abs(x)));
            energy += static_cast<double>(x) * x;
        }
    }
    EXPECT_TRUE(finite);
    EXPECT_GT(peak, 0.05);
    EXPECT_LE(peak, 1.0);
    EXPECT_GT(energy, 1e-4);
    EXPECT_LT(synth.bufferedFrames(), 2000u);  // latency stays bounded
}

TEST(Formulas, CamReachesTheConfiguredValveLift) {
    EngineSim sim(EngineConfig::preset(0), 3);
    sim.setSpeedLock(true, 3000.0);
    sim.setControls(1.0, 0.0, 0, true);
    double camIn = 0.0, camEx = 0.0;
    for (int i = 0; i < 8000; ++i) {
        sim.stepFixed();
        const Telemetry t = sim.telemetry();
        camIn = std::max(camIn, t.v[S_INTAKE_CAM_MM]);
        camEx = std::max(camEx, t.v[S_EXHAUST_CAM_MM]);
    }
    const EngineConfig c = EngineConfig::preset(0);
    EXPECT_NEAR(camIn, c.camLiftIntakeMm - c.intakeLashMm, 0.01);
    EXPECT_NEAR(camEx, c.camLiftExhaustMm - c.exhaustLashMm, 0.01);
}

TEST(Formulas, StockSweepRunsWarmAndBelowAmbientManifoldPressure) {
    const DynoSweepResult res = EngineSim::runDynoSweep(EngineConfig::preset(0));
    for (const auto& p : res.points) {
        EXPECT_LT(p[D_MAP_KPA], 101.4);
        EXPECT_LT(p[D_KNOCK_INTEGRAL_MAX], 0.85);
        EXPECT_LT(p[D_VALVE_FLOAT_SEVERITY], 0.015);
        if (p[D_RPM] >= 4000.0) {
            EXPECT_GT(p[D_EGT_C], 400.0);
            EXPECT_GT(p[D_CHT_C], 130.0);
        }
    }
}

// Mixture must not depend on the solver time step: it once read AFR 9.6 at 1500 RPM.
TEST(Formulas, FullLoadMixtureIsFlatFromLowToHighSpeed) {
    const double low = runLocked(EngineConfig::preset(0), 1500.0, 1.0, 24, 5).v[S_AFR];
    const double high = runLocked(EngineConfig::preset(0), 8500.0, 1.0, 24, 5).v[S_AFR];
    EXPECT_NEAR(low, high, 0.6);
    EXPECT_NEAR(low, 13.0, 0.7);
}

TEST(Formulas, JettingAdviceFlagsAnUndersizedMainJetByHorsepower) {
    EngineConfig lean = EngineConfig::preset(0);
    lean.mainJetMm = 0.80;
    const DynoSweepResult res = EngineSim::runDynoSweep(lean);
    const bool flagged = std::any_of(res.diagnostics.begin(), res.diagnostics.end(), [](const Diagnostic& d) {
        return d.severity == DIAG_WARN && d.message.rfind("Main jet: try #", 0) == 0;
    });
    EXPECT_TRUE(flagged);
}
