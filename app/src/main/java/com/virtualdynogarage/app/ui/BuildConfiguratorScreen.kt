package com.virtualdynogarage.app.ui

import androidx.compose.foundation.ScrollState
import androidx.compose.foundation.background
import androidx.compose.foundation.border
import androidx.compose.foundation.layout.Arrangement
import androidx.compose.foundation.layout.Column
import androidx.compose.foundation.layout.Row
import androidx.compose.foundation.layout.Spacer
import androidx.compose.foundation.layout.fillMaxSize
import androidx.compose.foundation.layout.fillMaxWidth
import androidx.compose.foundation.layout.height
import androidx.compose.foundation.layout.padding
import androidx.compose.foundation.layout.width
import androidx.compose.foundation.shape.RoundedCornerShape
import androidx.compose.foundation.layout.size
import androidx.compose.foundation.verticalScroll
import androidx.compose.material3.MaterialTheme
import androidx.compose.material3.OutlinedTextField
import androidx.compose.material3.Text
import androidx.compose.runtime.Composable
import androidx.compose.runtime.getValue
import androidx.compose.runtime.mutableStateOf
import androidx.compose.runtime.remember
import androidx.compose.runtime.saveable.rememberSaveable
import androidx.compose.runtime.setValue
import androidx.compose.ui.Modifier
import androidx.compose.ui.draw.clip
import androidx.compose.ui.text.font.FontFamily
import androidx.compose.ui.unit.dp
import androidx.compose.ui.unit.sp
import com.virtualdynogarage.app.EngineConfig
import com.virtualdynogarage.app.EngineViewModel
import com.virtualdynogarage.app.SavedBuild
import com.virtualdynogarage.app.StockReference
import com.virtualdynogarage.app.ui.theme.LabColors
import java.text.SimpleDateFormat
import java.util.Date
import java.util.Locale

@Composable
fun BuildConfiguratorScreen(vm: EngineViewModel, scrollState: ScrollState, modifier: Modifier = Modifier) {
    val cfg = vm.config
    var imperial by rememberSaveable { mutableStateOf(false) }
    val update: (EngineConfig) -> Unit = { vm.applyConfig(it) }
    fun len(mm: Double, decimals: Int = 1): String =
        if (imperial) "${fmt(mm / 25.4, decimals + 1)} in · ${fmt(mm, decimals)} mm"
        else "${fmt(mm, decimals)} mm · ${fmt(mm / 25.4, decimals + 1)} in"
    fun mass(kg: Double): String =
        if (imperial) "${fmt(kg * 2.20462, 0)} lb · ${fmt(kg, 0)} kg"
        else "${fmt(kg, 0)} kg · ${fmt(kg * 2.20462, 0)} lb"

    Column(modifier = modifier.fillMaxSize()) {
        // Sticky number strip: displacement / CR / timing / lash stay visible while
        // scrolling down through the long slider categories.
        BuildStickyStrip(cfg)
        Column(
            modifier = Modifier.weight(1f).fillMaxWidth().verticalScroll(scrollState).padding(horizontal = 14.dp, vertical = 6.dp),
            verticalArrangement = Arrangement.spacedBy(10.dp),
        ) {
        PanelCard {
            SectionHeader("Build Preset", accent = LabColors.Orange)
            SelectorRow(
                options = EngineConfig.PRESET_NAMES,
                selected = vm.presetIndex,
                onSelect = { vm.loadPreset(it) },
            )
            Spacer(Modifier.height(10.dp))
            Row(horizontalArrangement = Arrangement.spacedBy(8.dp), modifier = Modifier.fillMaxWidth()) {
                MetricTile("Displacement", fmt(cfg.displacementCc, 1), "cc", Modifier.weight(1f), LabColors.Orange)
                MetricTile("Compression", fmt(cfg.compressionRatio, 1), ":1", Modifier.weight(1f), LabColors.Cyan)
                MetricTile("Rod / stroke", fmt(cfg.rodStrokeRatio, 2), "", Modifier.weight(1f), LabColors.Yellow)
            }
            Spacer(Modifier.height(8.dp))
            KeyValueRow("Bore × stroke", "${fmt(cfg.boreMm, 1)} × ${fmt(cfg.strokeMm, 1)} mm")
            KeyValueRow("Total ignition advance @ ${fmt(cfg.advanceHighRpm, 0)} RPM", "${fmt(cfg.peakTimingDeg, 1)}° BTDC", LabColors.Orange)
            KeyValueRow("Rev limiter", "${fmt(cfg.limiterRpm, 0)} RPM (${if (cfg.cdiType == 0) "stock CDI" else "racing CDI"})", LabColors.Cyan)
            Spacer(Modifier.height(8.dp))
            SelectorRow(
                options = listOf("Metric (mm · kg)", "Imperial (in · lb)"),
                selected = if (imperial) 1 else 0,
                onSelect = { imperial = it == 1 },
                accent = LabColors.Cyan,
            )
            Spacer(Modifier.height(8.dp))
            Text(
                "Every edit is pushed live to the 40 kHz solver and the Oboe synth. Re-run the dyno pull to refresh the curves and diagnostics.",
                style = MaterialTheme.typography.bodySmall,
                color = LabColors.Muted,
            )
            Spacer(Modifier.height(8.dp))
            LabButton("RUN DYNO SWEEP WITH THIS BUILD", onClick = { vm.runDyno() }, enabled = !vm.dynoRunning, modifier = Modifier.fillMaxWidth())
        }

        SavedBuildsPanel(vm)

        PanelCard {
            SectionHeader("Stock Data Plate · Defaults", accent = LabColors.Cyan)
            StockReference.lines.forEach { line ->
                Text("▸ $line", style = MaterialTheme.typography.bodySmall, color = LabColors.Text, modifier = Modifier.padding(vertical = 2.dp))
            }
            Spacer(Modifier.height(4.dp))
            Text(
                "Power and torque are not copied from the data plate — the solver calculates them from airflow, fuel, combustion and friction.",
                style = MaterialTheme.typography.bodySmall,
                color = LabColors.Muted,
            )
        }

        // ------------------------------------------------------------ BOTTOM END
        PanelCard {
            SectionHeader("Bottom End", accent = LabColors.Orange)
            LabSlider("Bore", len(cfg.boreMm), cfg.boreMm, 50.0..63.0, { update(cfg.copy(boreMm = it)) })
            LabSlider("Stroke", len(cfg.strokeMm), cfg.strokeMm, 49.5..58.0, { update(cfg.copy(strokeMm = it)) })
            LabSlider("Connecting rod length", len(cfg.rodLengthMm, 0), cfg.rodLengthMm, 85.0..125.0, { update(cfg.copy(rodLengthMm = it)) })
            LabSlider("Compression ratio", "${fmt(cfg.compressionRatio, 2)} : 1", cfg.compressionRatio, 8.5..13.5, { update(cfg.copy(compressionRatio = it)) }, accent = LabColors.Cyan)
            LabSlider("Flywheel inertia", "${fmt(cfg.flywheelInertiaKgM2, 4)} kg·m²  ·  ${fmt(cfg.flywheelInertiaKgM2 * 23.7304, 1)} lb·ft²", cfg.flywheelInertiaKgM2, 0.002..0.020, { update(cfg.copy(flywheelInertiaKgM2 = it)) }, accent = LabColors.Cyan)
        }

        // ------------------------------------------------------ INTAKE / CARB
        PanelCard {
            SectionHeader("Intake & Carburettor · Piston/Slide", accent = LabColors.Cyan)
            Text(
                "Direct cable-operated piston/slide carburettor (PZ27-style), not a CV carb: throttle position directly lifts the slide and needle. Enter the narrow venturi throat (about 24 mm on a PZ27), not the 27 mm outer bore.",
                style = MaterialTheme.typography.bodySmall,
                color = LabColors.Muted,
            )
            Spacer(Modifier.height(4.dp))
            LabSlider("Intake runner diameter", len(cfg.intakeRunnerDiaMm), cfg.intakeRunnerDiaMm, 18.0..36.0, { update(cfg.copy(intakeRunnerDiaMm = it)) }, accent = LabColors.Cyan)
            LabSlider("Intake runner length", len(cfg.intakeRunnerLengthMm, 0), cfg.intakeRunnerLengthMm, 40.0..300.0, { update(cfg.copy(intakeRunnerLengthMm = it)) }, accent = LabColors.Cyan)
            Text("Air filter / airbox", style = MaterialTheme.typography.bodySmall, color = LabColors.Muted)
            SelectorRow(
                options = listOf("Stock Airbox", "Cone Filter", "Open Velocity Stack"),
                selected = cfg.filterType,
                onSelect = { update(cfg.copy(filterType = it)) },
                accent = LabColors.Cyan,
            )
            Spacer(Modifier.height(4.dp))
            LabSlider("Carburettor venturi", "${fmt(cfg.venturiMm, 1)} mm", cfg.venturiMm, 19.0..34.0, { update(cfg.copy(venturiMm = it)) }, accent = LabColors.Cyan)
            LabSlider("Main jet", "${fmt(cfg.mainJetMm, 2)} mm  ·  #${(cfg.mainJetMm * 100).toInt()}", cfg.mainJetMm, 0.60..1.80, { update(cfg.copy(mainJetMm = it)) }, accent = LabColors.Orange)
            LabSlider("Pilot jet", "${fmt(cfg.pilotJetMm, 2)} mm  ·  #${(cfg.pilotJetMm * 100).toInt()}", cfg.pilotJetMm, 0.20..0.65, { update(cfg.copy(pilotJetMm = it)) }, accent = LabColors.Orange)
            Text("Needle clip position  (1 = lean · 5 = rich)", style = MaterialTheme.typography.bodySmall, color = LabColors.Muted)
            SelectorRow(
                options = listOf("Clip 1", "Clip 2", "Clip 3", "Clip 4", "Clip 5"),
                selected = cfg.needleClip - 1,
                onSelect = { update(cfg.copy(needleClip = it + 1)) },
                accent = LabColors.Orange,
            )
            Spacer(Modifier.height(4.dp))
            LabSlider("Fuel octane rating", "${fmt(cfg.fuelOctaneRon, 0)} RON", cfg.fuelOctaneRon, 91.0..102.0, { update(cfg.copy(fuelOctaneRon = it)) }, accent = LabColors.Yellow)
        }

        // --------------------------------------------------------- VALVETRAIN
        PanelCard {
            SectionHeader("Valvetrain", accent = LabColors.Orange)
            LabSlider("Cam lift — intake", len(cfg.camLiftIntakeMm, 2), cfg.camLiftIntakeMm, 4.0..10.0, { update(cfg.copy(camLiftIntakeMm = it)) })
            LabSlider("Cam lift — exhaust", len(cfg.camLiftExhaustMm, 2), cfg.camLiftExhaustMm, 4.0..10.0, { update(cfg.copy(camLiftExhaustMm = it)) })
            LabSlider("Cam duration (seat)", "${fmt(cfg.camDurationDeg, 0)}°", cfg.camDurationDeg, 180.0..300.0, { update(cfg.copy(camDurationDeg = it)) })
            LabSlider("Lobe separation angle", "${fmt(cfg.camLsaDeg, 1)}°", cfg.camLsaDeg, 90.0..120.0, { update(cfg.copy(camLsaDeg = it)) })
            LabSlider("Intake valve diameter", len(cfg.intakeValveMm, 1), cfg.intakeValveMm, 20.0..32.0, { update(cfg.copy(intakeValveMm = it)) }, accent = LabColors.Cyan)
            LabSlider("Exhaust valve diameter", len(cfg.exhaustValveMm, 1), cfg.exhaustValveMm, 18.0..28.0, { update(cfg.copy(exhaustValveMm = it)) }, accent = LabColors.Cyan)
            LabSlider("Intake valve lash", len(cfg.intakeLashMm, 3), cfg.intakeLashMm, 0.03..0.15, { update(cfg.copy(intakeLashMm = it)) }, accent = LabColors.Yellow)
            LabSlider("Exhaust valve lash", len(cfg.exhaustLashMm, 3), cfg.exhaustLashMm, 0.03..0.15, { update(cfg.copy(exhaustLashMm = it)) }, accent = LabColors.Yellow)
            LabSlider("Valve spring rate", "${fmt(cfg.valveSpringRateNPerMm, 1)} N/mm  ·  ${fmt(cfg.valveSpringRateNPerMm * 5.71015, 1)} lb/in", cfg.valveSpringRateNPerMm, 15.0..55.0, { update(cfg.copy(valveSpringRateNPerMm = it)) }, accent = LabColors.Cyan)
            LabSlider("Valve spring preload", "${fmt(cfg.valveSpringPreloadN, 0)} N  ·  ${fmt(cfg.valveSpringPreloadN * 0.224809, 1)} lbf", cfg.valveSpringPreloadN, 80.0..320.0, { update(cfg.copy(valveSpringPreloadN = it)) }, accent = LabColors.Cyan)
            Text(
                "Valvetrain is integrated as a spring-mass-damper with unilateral cam contact. When spring force cannot follow the cam's closing acceleration the valve floats and loses lift and flow.",
                style = MaterialTheme.typography.bodySmall,
                color = LabColors.Muted,
            )
        }

        // ----------------------------------------------------------- IGNITION
        PanelCard {
            SectionHeader("CDI Ignition", accent = LabColors.Yellow)
            SelectorRow(
                options = listOf("Stock AC/DC restricted", "Uncapped Racing CDI"),
                selected = cfg.cdiType,
                onSelect = { update(cfg.copy(cdiType = it)) },
                accent = LabColors.Yellow,
            )
            Spacer(Modifier.height(4.dp))
            LabSlider("Base timing", "${fmt(cfg.baseTimingDeg, 1)}° BTDC", cfg.baseTimingDeg, 5.0..20.0, { update(cfg.copy(baseTimingDeg = it)) }, accent = LabColors.Yellow)
            LabSlider("Low-RPM curve add", "${fmt(cfg.advanceLowDeg, 1)}°  →  ${fmt(cfg.baseTimingDeg + cfg.advanceLowDeg, 1)}° total", cfg.advanceLowDeg, 0.0..20.0, { update(cfg.copy(advanceLowDeg = it)) }, accent = LabColors.Yellow)
            LabSlider("Mid-RPM curve add", "${fmt(cfg.advanceMidDeg, 1)}°  →  ${fmt(cfg.baseTimingDeg + cfg.advanceMidDeg, 1)}° total", cfg.advanceMidDeg, 0.0..30.0, { update(cfg.copy(advanceMidDeg = it)) }, accent = LabColors.Yellow)
            LabSlider("High-RPM curve add", "${fmt(cfg.advanceHighDeg, 1)}°  →  ${fmt(cfg.baseTimingDeg + cfg.advanceHighDeg, 1)}° total", cfg.advanceHighDeg, 0.0..30.0, { update(cfg.copy(advanceHighDeg = it)) }, accent = LabColors.Yellow)
            LabSlider("Mid curve RPM", "${fmt(cfg.advanceMidRpm, 0)} RPM", cfg.advanceMidRpm, 1500.0..7000.0, { update(cfg.copy(advanceMidRpm = it)) }, accent = LabColors.Yellow)
            LabSlider("High curve RPM", "${fmt(cfg.advanceHighRpm, 0)} RPM", cfg.advanceHighRpm, 4500.0..13000.0, { update(cfg.copy(advanceHighRpm = it)) }, accent = LabColors.Yellow)
        }

        // ------------------------------------------------------------ EXHAUST
        PanelCard {
            SectionHeader("Exhaust", accent = LabColors.Orange)
            LabSlider("Header inner diameter", len(cfg.headerIdMm, 1), cfg.headerIdMm, 20.0..40.0, { update(cfg.copy(headerIdMm = it)) })
            LabSlider("Primary header length", len(cfg.headerLengthMm, 0), cfg.headerLengthMm, 250.0..900.0, { update(cfg.copy(headerLengthMm = it)) })
            Text("Muffler / baffle geometry", style = MaterialTheme.typography.bodySmall, color = LabColors.Muted)
            SelectorRow(
                options = listOf("Stock Quiet", "28 mm dB Killer", "Open Pipe"),
                selected = cfg.exhaustType,
                onSelect = { update(cfg.copy(exhaustType = it)) },
            )
        }

        // ---------------------------------------------------------- DRIVETRAIN
        PanelCard {
            SectionHeader("Drivetrain & External Load", accent = LabColors.Cyan)
            LabSlider("Primary reduction", "${fmt(cfg.primaryRatio, 2)} : 1", cfg.primaryRatio, 2.0..5.0, { update(cfg.copy(primaryRatio = it)) }, accent = LabColors.Cyan)
            LabSlider("1st gear", "${fmt(cfg.gear1, 2)} : 1", cfg.gear1, 0.70..4.50, { update(cfg.copy(gear1 = it)) }, accent = LabColors.Cyan)
            LabSlider("2nd gear", "${fmt(cfg.gear2, 2)} : 1", cfg.gear2, 0.70..3.50, { update(cfg.copy(gear2 = it)) }, accent = LabColors.Cyan)
            LabSlider("3rd gear", "${fmt(cfg.gear3, 2)} : 1", cfg.gear3, 0.70..2.40, { update(cfg.copy(gear3 = it)) }, accent = LabColors.Cyan)
            LabSlider("4th gear", "${fmt(cfg.gear4, 2)} : 1", cfg.gear4, 0.65..2.00, { update(cfg.copy(gear4 = it)) }, accent = LabColors.Cyan)
            LabSlider("Front sprocket", "${fmt(cfg.frontSprocket, 0)} T", cfg.frontSprocket, 10.0..20.0, { update(cfg.copy(frontSprocket = kotlin.math.round(it))) }, accent = LabColors.Cyan)
            LabSlider("Rear sprocket", "${fmt(cfg.rearSprocket, 0)} T  ·  final ${fmt(cfg.rearSprocket / cfg.frontSprocket, 2)}:1", cfg.rearSprocket, 25.0..55.0, { update(cfg.copy(rearSprocket = kotlin.math.round(it))) }, accent = LabColors.Cyan)
            LabSlider("Bike + rider mass", mass(cfg.totalMassKg), cfg.totalMassKg, 80.0..280.0, { update(cfg.copy(totalMassKg = it)) })
            LabSlider("Rolling resistance coefficient", "Crr ${fmt(cfg.rollingResistance, 3)}", cfg.rollingResistance, 0.005..0.040, { update(cfg.copy(rollingResistance = it)) })
            LabSlider("Road grade", "${fmt(cfg.roadGradePercent, 1)} %  (${if (cfg.roadGradePercent >= 0) "uphill" else "downhill"})", cfg.roadGradePercent, -15.0..20.0, { update(cfg.copy(roadGradePercent = it)) })
            LabSlider("Aerodynamic drag C_d·A", "${fmt(cfg.dragCdA, 2)} m²  ·  ${fmt(cfg.dragCdA * 10.7639, 1)} ft²", cfg.dragCdA, 0.30..1.00, { update(cfg.copy(dragCdA = it)) })
            LabSlider("Max eddy-current brake @ wheel", "${fmt(cfg.dynoMaxBrakeTorqueNm, 0)} Nm  ·  ${fmt(cfg.dynoMaxBrakeTorqueNm * 0.737562, 0)} lb·ft", cfg.dynoMaxBrakeTorqueNm, 40.0..250.0, { update(cfg.copy(dynoMaxBrakeTorqueNm = it)) }, accent = LabColors.Orange)
            Spacer(Modifier.height(4.dp))
            Text(
                "Eddy-current mode (dyno load > 0) replaces road loads with drum braking at the selected gear. At 0 % the same gearing drives the bike against rolling, grade and aero drag.",
                style = MaterialTheme.typography.bodySmall,
                color = LabColors.Muted,
            )
        }

            Spacer(Modifier.height(16.dp))
        }
    }
}

@Composable
private fun BuildStickyStrip(cfg: EngineConfig) {
    Row(
        modifier = Modifier
            .fillMaxWidth()
            .padding(start = 14.dp, end = 14.dp, top = 6.dp, bottom = 2.dp)
            .clip(RoundedCornerShape(12.dp))
            .background(LabColors.PanelHi)
            .border(1.dp, LabColors.PanelLine, RoundedCornerShape(12.dp))
            .padding(horizontal = 6.dp, vertical = 7.dp),
    ) {
        StickyValue("DISPLACEMENT", "${fmt(cfg.displacementCc, 1)} cc", LabColors.Orange, Modifier.weight(1f))
        StickyValue("COMPRESSION", "${fmt(cfg.compressionRatio, 1)}:1", LabColors.Cyan, Modifier.weight(1f))
        StickyValue("TOTAL TIMING", "${fmt(cfg.peakTimingDeg, 1)}°", LabColors.Yellow, Modifier.weight(1f))
        StickyValue("LASH I/E", "${fmt(cfg.intakeLashMm, 2)}/${fmt(cfg.exhaustLashMm, 2)}", LabColors.Green, Modifier.weight(1f))
    }
}

@Composable
private fun StickyValue(label: String, value: String, accent: androidx.compose.ui.graphics.Color, modifier: Modifier = Modifier) {
    Column(modifier = modifier, horizontalAlignment = androidx.compose.ui.Alignment.CenterHorizontally) {
        Text(label, style = MaterialTheme.typography.labelSmall, color = LabColors.Muted, fontSize = 8.sp, maxLines = 1)
        Text(value, style = MaterialTheme.typography.labelMedium, color = accent, fontWeight = androidx.compose.ui.text.font.FontWeight.Bold, maxLines = 1)
    }
}

@Composable
private fun SavedBuildsPanel(vm: EngineViewModel) {
    val dateFormat = remember { SimpleDateFormat("dd MMM HH:mm", Locale.US) }
    PanelCard {
        SectionHeader("Saved Builds", accent = LabColors.Yellow)
        Row(verticalAlignment = androidx.compose.ui.Alignment.CenterVertically, horizontalArrangement = Arrangement.spacedBy(8.dp)) {
            OutlinedTextField(
                value = vm.buildNameDraft,
                onValueChange = { vm.updateBuildNameDraft(it) },
                singleLine = true,
                label = { Text("Build name") },
                textStyle = MaterialTheme.typography.bodyMedium.copy(color = LabColors.Text),
                modifier = Modifier.weight(1f),
            )
            LabButton(
                text = "SAVE",
                onClick = { vm.saveCurrentBuild() },
                enabled = vm.buildNameDraft.isNotBlank(),
                modifier = Modifier.width(72.dp),
                accent = LabColors.Yellow,
            )
        }
        Spacer(Modifier.height(6.dp))
        if (vm.savedBuilds.isEmpty()) {
            Text(
                "Name the current build and tap SAVE. Saved builds persist across app restarts; tap LOAD to apply one to the live solver and dyno.",
                style = MaterialTheme.typography.bodySmall,
                color = LabColors.Muted,
            )
        } else {
            vm.savedBuilds.forEach { build ->
                SavedBuildRow(
                    build = build,
                    whenText = dateFormat.format(Date(build.savedAt)),
                    onLoad = { vm.applySavedBuild(build.id) },
                    onDelete = { vm.deleteSavedBuild(build.id) },
                )
            }
        }
    }
}

@Composable
private fun SavedBuildRow(build: SavedBuild, whenText: String, onLoad: () -> Unit, onDelete: () -> Unit) {
    val cfg = build.config
    Row(
        modifier = Modifier
            .fillMaxWidth()
            .padding(vertical = 4.dp)
            .clip(RoundedCornerShape(10.dp))
            .background(LabColors.PanelHi)
            .border(1.dp, LabColors.PanelLine, RoundedCornerShape(10.dp))
            .padding(horizontal = 9.dp, vertical = 6.dp),
        verticalAlignment = androidx.compose.ui.Alignment.CenterVertically,
        horizontalArrangement = Arrangement.spacedBy(6.dp),
    ) {
        Column(Modifier.weight(1f)) {
            Text(build.name, style = MaterialTheme.typography.labelLarge, color = LabColors.Text, maxLines = 1)
            Text(
                "${fmt(cfg.displacementCc, 1)} cc · CR ${fmt(cfg.compressionRatio, 1)}:1 · ${fmt(cfg.camDurationDeg, 0)}° cam · saved $whenText",
                style = MaterialTheme.typography.labelSmall,
                color = LabColors.Muted,
                maxLines = 2,
            )
        }
        LabButton("LOAD", onLoad, Modifier.width(58.dp), accent = LabColors.Cyan, filled = false)
        LabButton("DEL", onDelete, Modifier.width(50.dp), accent = LabColors.Red, filled = false)
    }
}
