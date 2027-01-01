package com.virtualdynogarage.app.ui

import android.graphics.Paint
import android.graphics.Typeface
import androidx.compose.foundation.Canvas
import androidx.compose.foundation.ScrollState
import androidx.compose.foundation.background
import androidx.compose.foundation.border
import androidx.compose.foundation.layout.Arrangement
import androidx.compose.foundation.layout.Box
import androidx.compose.foundation.layout.Column
import androidx.compose.foundation.layout.Row
import androidx.compose.foundation.layout.Spacer
import androidx.compose.foundation.layout.fillMaxSize
import androidx.compose.foundation.layout.fillMaxWidth
import androidx.compose.foundation.layout.height
import androidx.compose.foundation.layout.padding
import androidx.compose.foundation.layout.size
import androidx.compose.foundation.layout.width
import androidx.compose.foundation.rememberScrollState
import androidx.compose.foundation.shape.CircleShape
import androidx.compose.foundation.shape.RoundedCornerShape
import androidx.compose.foundation.verticalScroll
import androidx.compose.material3.MaterialTheme
import androidx.compose.material3.Text
import androidx.compose.runtime.Composable
import androidx.compose.runtime.remember
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.draw.clip
import androidx.compose.ui.geometry.CornerRadius
import androidx.compose.ui.geometry.Offset
import androidx.compose.ui.geometry.Size
import androidx.compose.ui.graphics.Brush
import androidx.compose.ui.graphics.Color
import androidx.compose.ui.graphics.StrokeCap
import androidx.compose.ui.graphics.drawscope.DrawScope
import androidx.compose.ui.graphics.drawscope.Stroke
import androidx.compose.ui.graphics.nativeCanvas
import androidx.compose.ui.graphics.toArgb
import androidx.compose.ui.text.font.FontFamily
import androidx.compose.ui.unit.dp
import androidx.compose.ui.unit.sp
import com.virtualdynogarage.app.EngineConfig
import com.virtualdynogarage.app.EngineSnapshot
import com.virtualdynogarage.app.EngineViewModel
import com.virtualdynogarage.app.ui.theme.LabColors
import kotlin.math.PI
import kotlin.math.cos
import kotlin.math.roundToInt
import kotlin.math.sin
import kotlin.math.sqrt

private fun DrawScope.drawTag(paint: Paint, text: String, x: Float, y: Float, color: Color, sizePx: Float, bold: Boolean = false) {
    paint.color = color.toArgb()
    paint.textSize = sizePx
    paint.typeface = if (bold) Typeface.create(Typeface.MONOSPACE, Typeface.BOLD) else Typeface.MONOSPACE
    drawContext.canvas.nativeCanvas.drawText(text, x, y, paint)
}

@Composable
fun EngineVisualizerScreen(vm: EngineViewModel, scrollState: ScrollState, modifier: Modifier = Modifier) {
    val s = vm.snapshot
    val cfg = vm.config
    Column(
        modifier = modifier.fillMaxSize().verticalScroll(scrollState).padding(horizontal = 14.dp, vertical = 6.dp),
        verticalArrangement = Arrangement.spacedBy(10.dp),
    ) {
        EngineCrossSection(s, cfg)
        LiveControls(vm, s)
        LiveMetrics(s)
        Spacer(Modifier.height(16.dp))
    }
}

@Composable
private fun EngineCrossSection(s: EngineSnapshot, cfg: EngineConfig) {
    val paint = remember { Paint(Paint.ANTI_ALIAS_FLAG) }
    Box(
        modifier = Modifier
            .fillMaxWidth()
            .height(292.dp)
            .clip(RoundedCornerShape(16.dp))
            .border(1.dp, LabColors.PanelLine, RoundedCornerShape(16.dp)),
    ) {
        Canvas(Modifier.fillMaxSize()) {
            val w = size.width
            val h = size.height
            val cy = h * 0.55f
            val stroke = cfg.strokeMm.toFloat()
            val rod = cfg.rodLengthMm.toFloat()
            val bore = cfg.boreMm.toFloat()
            val r = stroke * 0.5f
            val scale = (w * 0.62f) / (rod + stroke)
            val strokePx = stroke * scale
            val crownOff = (strokePx * 0.36f).coerceAtLeast(8.dp.toPx())
            val clearanceMm = (stroke / (cfg.compressionRatio.toFloat() - 1f)).coerceAtLeast(3f)
            val clearancePx = clearanceMm * scale * 0.8f
            val xHead = w * 0.94f
            val xPinTdc = xHead - clearancePx - crownOff
            val xCrank = xPinTdc - scale * (rod + r)
            val xBdcCrown = xHead - clearancePx - strokePx
            val borePx = (bore * scale).coerceAtLeast(h * 0.24f)
            val halfBore = borePx * 0.5f
            val boreTop = cy - halfBore
            val crankRad = (s.cycleAngleRad % (2.0 * PI)).toFloat()
            val sinT = sin(crankRad)
            val cosT = cos(crankRad)
            val underRoot = sqrt((rod * rod - r * r * sinT * sinT).coerceAtLeast(1f))
            val pinX = xCrank + scale * (r * cosT + underRoot)
            val crankPin = Offset(xCrank + scale * r * cosT, cy + scale * r * sinT)
            val crownX = pinX + crownOff

            // Studio background.
            drawRect(
                brush = Brush.verticalGradient(listOf(Color(0xFF0C121B), LabColors.Bg), startY = 0f, endY = h),
            )
            for (i in 1..6) {
                drawLine(LabColors.Grid.copy(alpha = 0.5f), Offset(w * i / 7f, 0f), Offset(w * i / 7f, h), 1f)
            }
            drawLine(LabColors.Grid.copy(alpha = 0.6f), Offset(0f, cy), Offset(w, cy), 1f)

            // Crankcase.
            val caseR = scale * (r + 17f)
            drawCircle(Color(0xFF0D141E), radius = caseR, center = Offset(xCrank, cy))
            drawCircle(LabColors.PanelLine, radius = caseR, center = Offset(xCrank, cy), style = Stroke(2.dp.toPx()))
            drawCircle(LabColors.Grid, radius = caseR * 0.72f, center = Offset(xCrank, cy), style = Stroke(1.dp.toPx()))

            // Cylinder block and cooling fins.
            val blockLeft = xBdcCrown - crownOff * 1.15f
            val blockTop = boreTop - halfBore * 0.72f
            val blockBottom = cy + halfBore + halfBore * 0.72f
            drawRoundRect(
                color = Color(0xFF101A27),
                topLeft = Offset(blockLeft, blockTop),
                size = Size((xHead + w * 0.035f) - blockLeft, blockBottom - blockTop),
                cornerRadius = CornerRadius(10.dp.toPx(), 10.dp.toPx()),
            )
            for (i in 0 until 6) {
                val fx = blockLeft + (xHead - blockLeft) * (0.12f + i * 0.145f)
                drawLine(LabColors.PanelLine, Offset(fx, blockTop - 8.dp.toPx()), Offset(fx, blockTop), 3.dp.toPx(), StrokeCap.Round)
                drawLine(LabColors.PanelLine, Offset(fx, blockBottom), Offset(fx, blockBottom + 8.dp.toPx()), 3.dp.toPx(), StrokeCap.Round)
            }
            // Bore cavity.
            drawRoundRect(
                color = Color(0xFF04070C),
                topLeft = Offset(blockLeft + 4.dp.toPx(), boreTop),
                size = Size((xHead + 2.dp.toPx()) - (blockLeft + 4.dp.toPx()), borePx),
                cornerRadius = CornerRadius(halfBore * 0.18f, halfBore * 0.18f),
            )

            // In-cylinder charge colour tracks the live 4-stroke phase.
            val burning = s.burnFraction in 0.015..0.995 && s.rpm > 40.0
            val power = s.crankDeg < 180.0
            val exhaustStroke = s.crankDeg in 180.0..360.0
            val intakeStroke = s.crankDeg in 360.0..540.0
            val exhaustOpen = s.exhaustValveLiftMm > 0.12
            val intakeOpen = s.intakeValveLiftMm > 0.12
            val baseGas = when {
                exhaustOpen -> Color(0xFFB65428)
                intakeOpen -> Color(0xFF128CB8)
                else -> explicitStrokeColor(power, exhaustStroke, intakeStroke, s.airboxPressureBar)
            }
            val gasLeft = crownX.coerceIn(blockLeft, xHead)
            val gasWidth = (xHead - gasLeft).coerceAtLeast(0f)
            if (gasWidth > 1f) {
                val alpha = if (s.rpm < 30.0) 0.22f else 0.62f
                drawRoundRect(
                    brush = Brush.horizontalGradient(
                        colors = listOf(baseGas.copy(alpha = alpha * 0.45f), baseGas.copy(alpha = alpha)),
                        startX = gasLeft,
                        endX = xHead,
                    ),
                    topLeft = Offset(gasLeft, boreTop + 2.dp.toPx()),
                    size = Size(gasWidth, (borePx - 4.dp.toPx()).coerceAtLeast(1f)),
                    cornerRadius = CornerRadius(halfBore * 0.12f, halfBore * 0.12f),
                )
            }
            if (burning) {
                val heat = (s.burnFraction * (1.0 - s.burnFraction) * 4.0).coerceIn(0.0, 1.0).toFloat()
                val flameCenter = Offset(gasLeft + gasWidth * 0.42f, cy - halfBore * 0.12f)
                val flameR = (borePx * (0.35f + 0.55f * s.burnFraction.toFloat())).coerceAtMost(gasWidth * 0.9f + 20f)
                drawCircle(
                    brush = Brush.radialGradient(
                        colors = listOf(Color(0xFFFFF3C4), Color(0xFFFFB02E).copy(alpha = 0.85f), Color(0xFFFF4B00).copy(alpha = 0.0f)),
                        center = flameCenter,
                        radius = flameR.coerceAtLeast(24f),
                    ),
                    radius = flameR.coerceAtLeast(24f),
                    center = flameCenter,
                    alpha = (0.35f + 0.65f * heat),
                )
            }

            // Spark flash at the exact commanded BTDC angle.
            val sparkDeg = (720.0 - s.sparkAdvanceDeg).let { if (it >= 720.0) it - 720.0 else it }
            var sparkDelta = s.crankDeg - sparkDeg
            if (sparkDelta > 360.0) sparkDelta -= 720.0
            if (sparkDelta < -360.0) sparkDelta += 720.0
            if (s.ignitionOn && sparkDelta in -2.0..10.0) {
                val flash = Offset(xHead - 6.dp.toPx(), boreTop + halfBore * 0.18f)
                val intensity = 1f - ((sparkDelta + 2.0) / 12.0).toFloat().coerceIn(0f, 1f)
                drawCircle(
                    brush = Brush.radialGradient(
                        colors = listOf(Color.White.copy(alpha = 0.95f * intensity), Color(0xFF8FE9FF).copy(alpha = 0.55f * intensity), Color.Transparent),
                        center = flash,
                        radius = 46.dp.toPx(),
                    ),
                    radius = 46.dp.toPx(),
                    center = flash,
                )
                for (a in 0 until 6) {
                    val ang = a * PI.toFloat() / 3f
                    drawLine(
                        Color.White.copy(alpha = intensity),
                        flash,
                        Offset(flash.x + cos(ang) * 18.dp.toPx(), flash.y + sin(ang) * 18.dp.toPx()),
                        1.5.dp.toPx(),
                        StrokeCap.Round,
                    )
                }
            }

            // Piston with crown, rings and wrist pin.
            val pistonHeight = crownOff * 1.95f
            drawRoundRect(
                color = Color(0xFF1E2D40),
                topLeft = Offset(crownX - pistonHeight, cy - halfBore + 1.5.dp.toPx()),
                size = Size(pistonHeight, borePx - 3.dp.toPx()),
                cornerRadius = CornerRadius(5.dp.toPx(), 5.dp.toPx()),
            )
            drawLine(Color(0xFF8EA6C2), Offset(crownX - 1.dp.toPx(), cy - halfBore + 2.dp.toPx()), Offset(crownX - 1.dp.toPx(), cy + halfBore - 2.dp.toPx()), 2.dp.toPx())
            for (ring in 1..2) {
                val rx = crownX - 3.dp.toPx() - ring * 5.dp.toPx()
                drawLine(Color(0xFF536A85), Offset(rx, cy - halfBore + 3.dp.toPx()), Offset(rx, cy + halfBore - 3.dp.toPx()), 1.5.dp.toPx())
            }
            drawCircle(Color(0xFF0B111A), radius = 5.dp.toPx(), center = Offset(pinX, cy))
            drawCircle(LabColors.Cyan.copy(alpha = 0.8f), radius = 2.2.dp.toPx(), center = Offset(pinX, cy))

            // Connecting rod and crank web.
            drawLine(Color(0xFF93A9C2), Offset(crankPin.x, crankPin.y), Offset(pinX, cy), (borePx * 0.09f).coerceIn(4.dp.toPx(), 12.dp.toPx()), StrokeCap.Round)
            drawLine(Color(0xFF34475E), Offset(xCrank, cy), Offset(crankPin.x, crankPin.y), (borePx * 0.13f).coerceIn(6.dp.toPx(), 16.dp.toPx()), StrokeCap.Round)
            drawCircle(LabColors.Orange, radius = scale * r * 0.24f + 2.dp.toPx(), center = crankPin)
            drawCircle(Color(0xFFD9E4F2), radius = scale * r * 0.34f + 2.dp.toPx(), center = Offset(xCrank, cy))
            drawCircle(Color(0xFF182331), radius = scale * r * 0.15f, center = Offset(xCrank, cy))

            // Cylinder head and two poppet valves.
            val headW = w * 0.055f
            drawRoundRect(
                color = Color(0xFF162436),
                topLeft = Offset(xHead, boreTop - halfBore * 0.95f),
                size = Size(headW, borePx + halfBore * 1.9f),
                cornerRadius = CornerRadius(6.dp.toPx(), 6.dp.toPx()),
            )
            drawLine(LabColors.PanelLine, Offset(xHead, boreTop - halfBore * 0.95f), Offset(xHead, boreTop + borePx + halfBore * 0.95f), 1.5.dp.toPx())

            val chamberSpan = (xHead - xBdcCrown).coerceAtLeast(30.dp.toPx())
            val intakeX = xHead - chamberSpan * 0.28f
            val exhaustX = xHead - chamberSpan * 0.66f
            drawValve(intakeX, boreTop, halfBore, s.intakeValveLiftMm.toFloat(), scale, LabColors.Cyan)
            drawValve(exhaustX, boreTop, halfBore, s.exhaustValveLiftMm.toFloat(), scale, LabColors.Orange)

            // Labels.
            val p = paint
            drawTag(p, "LIVE CROSS-SECTION  ·  40 kHz RK4", 12.dp.toPx(), 19.dp.toPx(), LabColors.Muted, 9.sp.toPx())
            drawTag(p, "${fmt(s.rpm, 0)} RPM", 12.dp.toPx(), 45.dp.toPx(), LabColors.Orange, 21.sp.toPx(), true)
            drawTag(p, "θ ${fmt(s.crankDeg, 0)}°   SPARK ${fmt(s.sparkAdvanceDeg, 1)}° BTDC", 12.dp.toPx(), 62.dp.toPx(), LabColors.Muted, 9.sp.toPx())
            val stateText = when {
                !s.isRunning -> "ENGINE OFF"
                s.isCranking -> "CRANKING"
                s.limiterActive -> "REV LIMITER CUT"
                burning -> "COMBUSTION"
                exhaustOpen -> "EXHAUST"
                intakeOpen -> "INTAKE"
                else -> if (s.crankDeg < 360.0) "POWER" else "COMPRESSION"
            }
            drawTag(p, stateText, 12.dp.toPx(), 82.dp.toPx(), if (s.isRunning) LabColors.Green else LabColors.Muted, 10.sp.toPx(), true)
            drawTag(p, "I", intakeX - 3.dp.toPx(), boreTop - 15.dp.toPx(), LabColors.Cyan, 10.sp.toPx(), true)
            drawTag(p, "E", exhaustX - 3.dp.toPx(), boreTop - 15.dp.toPx(), LabColors.Orange, 10.sp.toPx(), true)
            drawTag(p, "TDC", xPinTdc - 10.dp.toPx(), cy + halfBore + 45.dp.toPx(), LabColors.Muted, 8.sp.toPx())
            drawTag(p, "BDC", xBdcCrown - 10.dp.toPx(), cy + halfBore + 45.dp.toPx(), LabColors.Muted, 8.sp.toPx())
            drawTag(p, "${fmt(s.cylPressureBar, 1)} bar  ·  ${fmt(s.cylTempK - 273.15, 0)} °C", w - 12.dp.toPx() - 132.dp.toPx(), h - 12.dp.toPx(), LabColors.OrangeSoft, 9.sp.toPx())
        }
    }
}

private fun explicitStrokeColor(power: Boolean, exhaustStroke: Boolean, intakeStroke: Boolean, airboxBar: Double): Color = when {
    power -> Color(0xFFB35A1E)
    exhaustStroke -> Color(0xFF6B3A2A)
    intakeStroke -> Color(0xFF12506E)
    airboxBar < 0.9 -> Color(0xFF1D5C7A)
    else -> Color(0xFF1D5C7A)
}

private fun DrawScope.drawValve(x: Float, boreTop: Float, halfBore: Float, liftMm: Float, scale: Float, color: Color) {
    val stemTop = boreTop - halfBore * 0.78f
    val visualLift = liftMm * scale * 4.2f
    val discY = boreTop + 4.dp.toPx() + visualLift
    drawLine(Color(0xFF8FA4BC), Offset(x, stemTop), Offset(x, discY), 3.dp.toPx(), StrokeCap.Round)
    drawLine(color, Offset(x, stemTop), Offset(x, discY - 2.dp.toPx()), 1.2.dp.toPx(), StrokeCap.Round)
    drawRoundRect(
        color = color,
        topLeft = Offset(x - 9.dp.toPx(), discY - 2.dp.toPx()),
        size = Size(18.dp.toPx(), 4.dp.toPx()),
        cornerRadius = CornerRadius(2.dp.toPx(), 2.dp.toPx()),
    )
    // Tiny spring indication above the port.
    for (i in 0..3) {
        val sy = stemTop - 2.dp.toPx() - i * 3.dp.toPx()
        drawLine(color.copy(alpha = 0.45f), Offset(x - 5.dp.toPx(), sy), Offset(x + 5.dp.toPx(), sy), 1.dp.toPx())
    }
}

@Composable
private fun LiveControls(vm: EngineViewModel, s: EngineSnapshot) {
    PanelCard {
        Row(verticalAlignment = Alignment.CenterVertically) {
            Box(
                Modifier
                    .size(9.dp)
                    .clip(CircleShape)
                    .background(
                        when {
                            !vm.running -> LabColors.Muted
                            s.isCranking -> LabColors.Yellow
                            s.limiterActive -> LabColors.Red
                            else -> LabColors.Green
                        },
                    ),
            )
            Spacer(Modifier.width(8.dp))
            Text(
                when {
                    !vm.running -> "ENGINE STOPPED"
                    s.isCranking -> "STARTER CRANKING"
                    s.limiterActive -> "REV LIMITER ACTIVE"
                    else -> "ENGINE RUNNING · LIVE"
                },
                style = MaterialTheme.typography.titleSmall,
                color = if (vm.running) LabColors.Text else LabColors.Muted,
            )
            Spacer(Modifier.weight(1f))
            Text("${fmt(s.rpm, 0)} RPM", fontFamily = FontFamily.Monospace, color = LabColors.Orange, fontSize = 15.sp)
        }
        Spacer(Modifier.height(10.dp))
        Row(horizontalArrangement = Arrangement.spacedBy(8.dp), modifier = Modifier.fillMaxWidth()) {
            LabButton(
                text = if (vm.running) "■ STOP" else "▶ START",
                onClick = { vm.toggleRunning() },
                modifier = Modifier.weight(1.25f),
                accent = if (vm.running) LabColors.Red else LabColors.Green,
                contentColor = Color(0xFF06120C),
            )
            LabButton(
                text = "KICK",
                onClick = { vm.kickStart() },
                modifier = Modifier.weight(0.8f),
                accent = LabColors.Cyan,
                filled = false,
                enabled = !vm.running,
            )
            LabButton(
                text = "BLIP",
                onClick = { vm.quickBlip() },
                modifier = Modifier.weight(0.8f),
                accent = LabColors.Yellow,
                filled = false,
                enabled = vm.running,
            )
        }
        Spacer(Modifier.height(8.dp))
        LabSlider(
            label = "Throttle",
            valueText = "${(vm.throttle * 100f).roundToInt()} %",
            value = vm.throttle.toDouble(),
            range = 0.0..1.0,
            onChange = { vm.updateThrottle(it.toFloat()) },
            accent = LabColors.Orange,
        )
        LabSlider(
            label = "Eddy-current dyno brake (in gear)",
            valueText = "${(vm.dynoLoad * 100f).roundToInt()} %  ·  ${fmt(vm.dynoLoad * vm.config.dynoMaxBrakeTorqueNm, 0)} Nm@wheel",
            value = vm.dynoLoad.toDouble(),
            range = 0.0..1.0,
            onChange = { vm.updateDynoLoad(it.toFloat()) },
            accent = LabColors.Cyan,
        )
        Spacer(Modifier.height(2.dp))
        Text("GEARBOX", style = MaterialTheme.typography.labelSmall, color = LabColors.Muted)
        Spacer(Modifier.height(6.dp))
        SelectorRow(
            options = listOf("N", "1st", "2nd", "3rd", "4th"),
            selected = vm.gear,
            onSelect = { vm.selectGear(it) },
            accent = LabColors.Orange,
        )
        Spacer(Modifier.height(6.dp))
        val ratio = vm.config.overallRatio(vm.gear)
        Text(
            if (ratio > 0.0) "Overall ratio ${fmt(ratio, 2)}:1  ·  ${fmt(s.wheelSpeedKph, 0)} km/h  ·  ${fmt(s.wheelTorqueNm, 1)} Nm at wheel"
            else "Neutral: engine free-revs, dyno brake and road load are disconnected",
            style = MaterialTheme.typography.bodySmall,
            color = LabColors.Muted,
        )
    }
}

@Composable
private fun LiveMetrics(s: EngineSnapshot) {
    Column(verticalArrangement = Arrangement.spacedBy(8.dp)) {
        Row(horizontalArrangement = Arrangement.spacedBy(8.dp), modifier = Modifier.fillMaxWidth()) {
            MetricTile("Power", fmt(s.powerHp, 2), "hp", Modifier.weight(1f), LabColors.Orange)
            MetricTile("Torque", fmt(s.torqueNm, 2), "Nm", Modifier.weight(1f), LabColors.Orange)
            MetricTile("AFR", if (s.afr > 0.1) fmt(s.afr, 1) else "--", ":1", Modifier.weight(1f), LabColors.Yellow)
        }
        Row(horizontalArrangement = Arrangement.spacedBy(8.dp), modifier = Modifier.fillMaxWidth()) {
            MetricTile("Vol. eff.", fmt(s.ve * 100.0, 0), "%", Modifier.weight(1f), LabColors.Cyan)
            MetricTile("CHT", fmt(s.chtC, 0), "°C", Modifier.weight(1f), if (s.chtC > 250) LabColors.Red else LabColors.Green)
            MetricTile("EGT", fmt(s.egtC, 0), "°C", Modifier.weight(1f), if (s.egtC > 900) LabColors.Red else LabColors.OrangeSoft)
        }
        Row(horizontalArrangement = Arrangement.spacedBy(8.dp), modifier = Modifier.fillMaxWidth()) {
            MetricTile("Cyl. pressure", fmt(s.cylPressureBar, 1), "bar", Modifier.weight(1f), LabColors.OrangeSoft)
            MetricTile("MAP", fmt(s.intakePressureBar, 2), "bar", Modifier.weight(1f), LabColors.Cyan)
            MetricTile("Knock margin", fmt(s.knockMarginDeg * 10.0, 0), "%", Modifier.weight(1f), if (s.knockMarginDeg < 0) LabColors.Red else LabColors.Green)
        }
        val alerts = buildList {
            if (s.isCranking) add("Starter engaged")
            if (s.limiterActive) add("Rev limiter spark cut @ ${fmt(s.limiterRpm, 0)} RPM")
            if (s.knockActive) add("Knock integral ${fmt(s.knockIntegral, 2)} — detonation")
            if (s.intakeFloat || s.exhaustFloat) add("Valve float (${fmt(s.valveFloatSeverity * 100, 1)}% lift loss)")
            if (s.misfire) add("Combustion misfire")
            if (s.afterfire) add("Exhaust afterfire")
            if (s.afr > 0.1 && s.afr > 16.2 && s.isRunning) add("Lean mixture ${fmt(s.afr, 1)}:1")
            if (s.afr > 0.1 && s.afr < 10.5 && s.isRunning) add("Rich mixture ${fmt(s.afr, 1)}:1")
        }
        if (alerts.isNotEmpty()) {
            Text(
                alerts.joinToString("  ·  "),
                style = MaterialTheme.typography.labelSmall,
                color = if (s.knockActive || s.limiterActive) LabColors.Red else LabColors.Yellow,
                modifier = Modifier
                    .fillMaxWidth()
                    .clip(RoundedCornerShape(10.dp))
                    .background(LabColors.Panel)
                    .border(1.dp, LabColors.PanelLine, RoundedCornerShape(10.dp))
                    .padding(10.dp),
            )
        }
    }
}
