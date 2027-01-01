package com.virtualdynogarage.app

import kotlin.math.PI

/** 45-field build sheet. Field order is the native ABI (see jni_bridge.cpp). */
data class EngineConfig(
    val boreMm: Double = 54.0,
    val strokeMm: Double = 55.5,
    val rodLengthMm: Double = 100.0,
    val compressionRatio: Double = 9.1,
    val flywheelInertiaKgM2: Double = 0.0060,
    val intakeRunnerDiaMm: Double = 24.0,
    val intakeRunnerLengthMm: Double = 120.0,
    val filterType: Int = 0,
    val venturiMm: Double = 19.0,
    val mainJetMm: Double = 0.90,
    val pilotJetMm: Double = 0.35,
    val needleClip: Int = 3,
    val fuelOctaneRon: Double = 95.0,
    val camLiftIntakeMm: Double = 6.0,
    val camLiftExhaustMm: Double = 5.5,
    val camDurationDeg: Double = 220.0,
    val camLsaDeg: Double = 105.0,
    val intakeValveMm: Double = 25.0,
    val exhaustValveMm: Double = 21.5,
    val intakeLashMm: Double = 0.04,
    val exhaustLashMm: Double = 0.04,
    val valveSpringRateNPerMm: Double = 28.0,
    val valveSpringPreloadN: Double = 170.0,
    val cdiType: Int = 0,
    val baseTimingDeg: Double = 10.0,
    val advanceLowDeg: Double = 4.0,
    val advanceMidDeg: Double = 18.0,
    val advanceHighDeg: Double = 22.0,
    val advanceMidRpm: Double = 4500.0,
    val advanceHighRpm: Double = 8000.0,
    val headerIdMm: Double = 25.0,
    val headerLengthMm: Double = 450.0,
    val exhaustType: Int = 0,
    val primaryRatio: Double = 4.059,
    val gear1: Double = 4.059,
    val gear2: Double = 2.833,
    val gear3: Double = 1.706,
    val gear4: Double = 0.958,
    val frontSprocket: Double = 14.0,
    val rearSprocket: Double = 36.0,
    val totalMassKg: Double = 151.0,
    val rollingResistance: Double = 0.018,
    val roadGradePercent: Double = 0.0,
    val dragCdA: Double = 0.55,
    val dynoMaxBrakeTorqueNm: Double = 110.0,
) {
    fun toFloatArray(): FloatArray = floatArrayOf(
        boreMm.toFloat(), strokeMm.toFloat(), rodLengthMm.toFloat(), compressionRatio.toFloat(),
        flywheelInertiaKgM2.toFloat(), intakeRunnerDiaMm.toFloat(), intakeRunnerLengthMm.toFloat(),
        filterType.toFloat(), venturiMm.toFloat(), mainJetMm.toFloat(), pilotJetMm.toFloat(),
        needleClip.toFloat(), fuelOctaneRon.toFloat(), camLiftIntakeMm.toFloat(),
        camLiftExhaustMm.toFloat(), camDurationDeg.toFloat(), camLsaDeg.toFloat(),
        intakeValveMm.toFloat(), exhaustValveMm.toFloat(), intakeLashMm.toFloat(),
        exhaustLashMm.toFloat(), valveSpringRateNPerMm.toFloat(), valveSpringPreloadN.toFloat(),
        cdiType.toFloat(), baseTimingDeg.toFloat(), advanceLowDeg.toFloat(), advanceMidDeg.toFloat(),
        advanceHighDeg.toFloat(), advanceMidRpm.toFloat(), advanceHighRpm.toFloat(),
        headerIdMm.toFloat(), headerLengthMm.toFloat(), exhaustType.toFloat(), primaryRatio.toFloat(),
        gear1.toFloat(), gear2.toFloat(), gear3.toFloat(), gear4.toFloat(),
        frontSprocket.toFloat(), rearSprocket.toFloat(), totalMassKg.toFloat(),
        rollingResistance.toFloat(), roadGradePercent.toFloat(), dragCdA.toFloat(),
        dynoMaxBrakeTorqueNm.toFloat(),
    )

    val displacementCc: Double
        get() = PI * boreMm * boreMm * strokeMm / 4000.0
    val rodStrokeRatio: Double get() = rodLengthMm / strokeMm
    val limiterRpm: Double get() = if (cdiType == 0) 9000.0 else 12800.0
    val peakTimingDeg: Double get() = baseTimingDeg + advanceHighDeg

    fun gearRatio(gear: Int): Double = when (gear) {
        1 -> gear1; 2 -> gear2; 3 -> gear3; 4 -> gear4; else -> 0.0
    }

    fun overallRatio(gear: Int): Double =
        if (gear in 1..4) primaryRatio * gearRatio(gear) * rearSprocket / frontSprocket else 0.0

    companion object {
        val PRESET_NAMES = listOf("Stock", "Street / Touring", "Race / Open Spec")

        fun fromFloatArray(v: FloatArray): EngineConfig {
            require(v.size >= NativeBridge.CONFIG_FIELDS)
            var i = 0
            return EngineConfig(
                boreMm = v[i++].toDouble(), strokeMm = v[i++].toDouble(), rodLengthMm = v[i++].toDouble(),
                compressionRatio = v[i++].toDouble(), flywheelInertiaKgM2 = v[i++].toDouble(),
                intakeRunnerDiaMm = v[i++].toDouble(), intakeRunnerLengthMm = v[i++].toDouble(),
                filterType = v[i++].toInt(), venturiMm = v[i++].toDouble(), mainJetMm = v[i++].toDouble(),
                pilotJetMm = v[i++].toDouble(), needleClip = v[i++].toInt(), fuelOctaneRon = v[i++].toDouble(),
                camLiftIntakeMm = v[i++].toDouble(), camLiftExhaustMm = v[i++].toDouble(),
                camDurationDeg = v[i++].toDouble(), camLsaDeg = v[i++].toDouble(),
                intakeValveMm = v[i++].toDouble(), exhaustValveMm = v[i++].toDouble(),
                intakeLashMm = v[i++].toDouble(), exhaustLashMm = v[i++].toDouble(),
                valveSpringRateNPerMm = v[i++].toDouble(), valveSpringPreloadN = v[i++].toDouble(),
                cdiType = v[i++].toInt(), baseTimingDeg = v[i++].toDouble(), advanceLowDeg = v[i++].toDouble(),
                advanceMidDeg = v[i++].toDouble(), advanceHighDeg = v[i++].toDouble(),
                advanceMidRpm = v[i++].toDouble(), advanceHighRpm = v[i++].toDouble(),
                headerIdMm = v[i++].toDouble(), headerLengthMm = v[i++].toDouble(),
                exhaustType = v[i++].toInt(), primaryRatio = v[i++].toDouble(), gear1 = v[i++].toDouble(),
                gear2 = v[i++].toDouble(), gear3 = v[i++].toDouble(), gear4 = v[i++].toDouble(),
                frontSprocket = v[i++].toDouble(), rearSprocket = v[i++].toDouble(),
                totalMassKg = v[i++].toDouble(), rollingResistance = v[i++].toDouble(),
                roadGradePercent = v[i++].toDouble(), dragCdA = v[i++].toDouble(),
                dynoMaxBrakeTorqueNm = v[i].toDouble(),
            )
        }
    }
}

/** A named, persistent build sheet saved for future reference. */
data class SavedBuild(
    val id: String,
    val name: String,
    val config: EngineConfig,
    val savedAt: Long,
)

/** Visible data plate of the 127.1 cc air-cooled stock single. Output/power figures
 *  are deliberately omitted: the solver derives those, nothing is hard-coded. */
object StockReference {
    val lines: List<String> = listOf(
        "Stock data plate: 127.1 cc air-cooled single · bore 54.0 × stroke 55.5 mm · CR 9.1:1",
        "Idle 1500 ± 150 RPM · valve clearance 0.03–0.05 mm (intake & exhaust)",
        "Spark plug A7TC · gap 0.6–0.8 mm · dry weight 91 kg · max load 150 kg incl. rider",
        "Carburettor model: cable-operated piston/slide (PZ27-style), not CV. Venturi = narrow throat, not outer bore.",
        "Overall 1960 × 660 × 1115 mm · wheelbase 1300 mm · tyres 70/90-17 / 100/80-17",
        "Primary 4.059:1 · gears 4.059 / 2.833 / 1.706 / 0.958 :1 · sprockets 14:36",
        "Ignition C.D.I · battery 12 V 5 Ah · oil 0.9 L · fuel tank 4.5 L",
    )
}

/** Live 60 Hz telemetry decoded from the JNI seqlock snapshot. */
data class EngineSnapshot(
    val time: Double = 0.0,
    val rpm: Double = 0.0,
    val cycleAngleRad: Double = 0.0,
    val crankDeg: Double = 0.0,
    val throttle: Double = 0.0,
    val dynoLoad: Double = 0.0,
    val gear: Int = 0,
    val flags: Int = 0,
    val pistonPosMm: Double = 0.0,
    val pistonVelMps: Double = 0.0,
    val pistonAccelMps2: Double = 0.0,
    val rodAngleRad: Double = 0.0,
    val meanPistonSpeedMps: Double = 0.0,
    val intakeValveLiftMm: Double = 0.0,
    val exhaustValveLiftMm: Double = 0.0,
    val intakeCamMm: Double = 0.0,
    val exhaustCamMm: Double = 0.0,
    val sparkAdvanceDeg: Double = 0.0,
    val burnFraction: Double = 0.0,
    val cylVolumeCc: Double = 0.0,
    val cylPressureBar: Double = 1.0,
    val cylTempK: Double = 298.0,
    val intakePressureBar: Double = 1.0,
    val exhaustPressureBar: Double = 1.0,
    val airboxPressureBar: Double = 1.0,
    val chtC: Double = 25.0,
    val egtC: Double = 25.0,
    val chtSteadyC: Double = 25.0,
    val ve: Double = 0.0,
    val afr: Double = 0.0,
    val lambda: Double = 0.0,
    val torqueNm: Double = 0.0,
    val powerHp: Double = 0.0,
    val wheelSpeedKph: Double = 0.0,
    val wheelTorqueNm: Double = 0.0,
    val airflowGps: Double = 0.0,
    val fuelFlowGps: Double = 0.0,
    val residualFraction: Double = 0.0,
    val knockIntegral: Double = 0.0,
    val knockMarginDeg: Double = 10.0,
    val intakeMachIndex: Double = 0.0,
    val exhaustBackpressureBar: Double = 0.0,
    val exhaustChokedFrac: Double = 0.0,
    val intakeChokedFrac: Double = 0.0,
    val valveFloatSeverity: Double = 0.0,
    val misfireCount: Double = 0.0,
    val limiterRpm: Double = 9000.0,
    val floatRpmIntake: Double = 0.0,
    val floatRpmExhaust: Double = 0.0,
    val afterfireTotal: Double = 0.0,
    val bmepBar: Double = 0.0,
    val frictionTorqueNm: Double = 0.0,
) {
    val isRunning: Boolean get() = (flags and 1) != 0
    val isCranking: Boolean get() = (flags and 2) != 0
    val limiterActive: Boolean get() = (flags and 4) != 0
    val intakeFloat: Boolean get() = (flags and 8) != 0
    val exhaustFloat: Boolean get() = (flags and 16) != 0
    val knockActive: Boolean get() = (flags and 32) != 0
    val misfire: Boolean get() = (flags and 64) != 0
    val afterfire: Boolean get() = (flags and 128) != 0
    val kickActive: Boolean get() = (flags and 256) != 0
    val cycleValid: Boolean get() = (flags and 512) != 0
    val ignitionOn: Boolean get() = (flags and 1024) != 0

    companion object {
        fun fromDoubleArray(v: DoubleArray): EngineSnapshot = EngineSnapshot(
            time = v[0], rpm = v[1], cycleAngleRad = v[3], crankDeg = v[4], throttle = v[5],
            dynoLoad = v[6], gear = v[7].toInt(), flags = v[8].toInt(),
            pistonPosMm = v[9], pistonVelMps = v[10], pistonAccelMps2 = v[11],
            rodAngleRad = v[12], meanPistonSpeedMps = v[13],
            intakeValveLiftMm = v[14], exhaustValveLiftMm = v[15],
            intakeCamMm = v[16], exhaustCamMm = v[17], sparkAdvanceDeg = v[20],
            burnFraction = v[21], cylVolumeCc = v[22], cylPressureBar = v[23],
            cylTempK = v[24], intakePressureBar = v[25], exhaustPressureBar = v[27],
            airboxPressureBar = v[29], chtC = v[30], egtC = v[31], ve = v[32], afr = v[33],
            lambda = v[34], torqueNm = v[35], powerHp = v[36], wheelSpeedKph = v[37],
            airflowGps = v[38], fuelFlowGps = v[39], residualFraction = v[40],
            knockIntegral = v[41], knockMarginDeg = v[42], intakeMachIndex = v[43],
            exhaustBackpressureBar = v[44], exhaustChokedFrac = v[45],
            intakeChokedFrac = v[46], valveFloatSeverity = v[47], misfireCount = v[48],
            limiterRpm = v[49], floatRpmIntake = v[50], floatRpmExhaust = v[51],
            afterfireTotal = v[52], bmepBar = v[53], frictionTorqueNm = v[54],
            wheelTorqueNm = v[55], chtSteadyC = v[56],
        )
    }
}

data class DynoPoint(
    val rpm: Double,
    val torqueNm: Double,
    val powerHp: Double,
    val ve: Double,
    val afr: Double,
    val chtC: Double,
    val egtC: Double,
    val knockMarginDeg: Double,
    val knockIntegralMax: Double,
    val mapKpa: Double,
    val exhaustBackpressureBar: Double,
    val exhaustChokedFrac: Double,
    val intakeChokedFrac: Double,
    val valveFloatSeverity: Double,
    val misfireRate: Double,
    val sparkAdvanceDeg: Double,
    val meanPistonSpeedMps: Double,
    val covImepPct: Double,
    val airboxVacuumKpa: Double,
    val intakeMachIndex: Double,
) {
    companion object {
        fun fromArray(v: DoubleArray, count: Int): List<DynoPoint> {
            val out = ArrayList<DynoPoint>(count)
            for (k in 0 until count) {
                val b = k * NativeBridge.DYNO_STRIDE
                out += DynoPoint(
                    rpm = v[b], torqueNm = v[b + 1], powerHp = v[b + 2], ve = v[b + 3],
                    afr = v[b + 4], chtC = v[b + 5], egtC = v[b + 6], knockMarginDeg = v[b + 7],
                    knockIntegralMax = v[b + 8], mapKpa = v[b + 9], exhaustBackpressureBar = v[b + 10],
                    exhaustChokedFrac = v[b + 11], intakeChokedFrac = v[b + 12],
                    valveFloatSeverity = v[b + 13], misfireRate = v[b + 14], sparkAdvanceDeg = v[b + 15],
                    meanPistonSpeedMps = v[b + 16], covImepPct = v[b + 17],
                    airboxVacuumKpa = v[b + 18], intakeMachIndex = v[b + 19],
                )
            }
            return out
        }
    }
}

data class DiagEntry(val severity: Int, val message: String)

data class DynoResult(
    val points: List<DynoPoint> = emptyList(),
    val diagnostics: List<DiagEntry> = emptyList(),
    val peakPowerHp: Double = 0.0,
    val peakPowerRpm: Double = 0.0,
    val peakTorqueNm: Double = 0.0,
    val peakTorqueRpm: Double = 0.0,
) {
    companion object {
        fun parseDiagnostics(text: String): List<DiagEntry> =
            text.lineSequence().filter { it.isNotBlank() }.mapNotNull { line ->
                val tab = line.indexOf('\t')
                if (tab <= 0) null else DiagEntry(line.substring(0, tab).toIntOrNull() ?: 0, line.substring(tab + 1))
            }.toList()
    }
}
