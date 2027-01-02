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
import androidx.compose.foundation.shape.RoundedCornerShape
import androidx.compose.foundation.verticalScroll
import androidx.compose.material3.LinearProgressIndicator
import androidx.compose.material3.MaterialTheme
import androidx.compose.material3.Text
import androidx.compose.runtime.Composable
import androidx.compose.runtime.remember
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.draw.clip
import androidx.compose.ui.geometry.Offset
import androidx.compose.ui.graphics.Color
import androidx.compose.ui.graphics.Path
import androidx.compose.ui.graphics.PathEffect
import androidx.compose.ui.graphics.StrokeCap
import androidx.compose.ui.graphics.drawscope.DrawScope
import androidx.compose.ui.graphics.drawscope.Stroke
import androidx.compose.ui.graphics.nativeCanvas
import androidx.compose.ui.graphics.toArgb
import androidx.compose.ui.text.font.FontFamily
import androidx.compose.ui.text.font.FontWeight
import androidx.compose.ui.unit.dp
import androidx.compose.ui.unit.sp
import com.virtualdynogarage.app.DiagEntry
import com.virtualdynogarage.app.DynoPoint
import com.virtualdynogarage.app.DynoResult
import com.virtualdynogarage.app.EngineViewModel
import com.virtualdynogarage.app.ui.theme.LabColors
import kotlin.math.ceil
import kotlin.math.max

private fun DrawScope.chartLabel(paint: Paint, text: String, x: Float, y: Float, color: Color, sizePx: Float, align: Paint.Align = Paint.Align.LEFT, bold: Boolean = false) {
    paint.color = color.toArgb()
    paint.textSize = sizePx
    paint.textAlign = align
    paint.typeface = if (bold) Typeface.create(Typeface.MONOSPACE, Typeface.BOLD) else Typeface.MONOSPACE
    drawContext.canvas.nativeCanvas.drawText(text, x, y, paint)
}

@Composable
fun DynoScreen(vm: EngineViewModel, scrollState: ScrollState, modifier: Modifier = Modifier) {
    val result = vm.dynoResult
    Column(
        modifier = modifier.fillMaxSize().verticalScroll(scrollState).padding(horizontal = 14.dp, vertical = 6.dp),
        verticalArrangement = Arrangement.spacedBy(10.dp),
    ) {
        PanelCard {
            Row(verticalAlignment = Alignment.CenterVertically) {
                Column(Modifier.weight(1f)) {
                    Text("EDDY-CURRENT DYNO", style = MaterialTheme.typography.titleMedium, color = LabColors.Text)
                    Text("Full-throttle sweep · locked-RPM cycle integration", style = MaterialTheme.typography.bodySmall, color = LabColors.Muted)
                }
                LabButton(
                    text = if (vm.dynoRunning) "RUNNING…" else "RUN PULL",
                    onClick = { vm.runDyno() },
                    enabled = !vm.dynoRunning,
                    accent = LabColors.Orange,
                    modifier = Modifier.width(112.dp),
                )
            }
            if (vm.dynoRunning) {
                Spacer(Modifier.height(8.dp))
                LinearProgressIndicator(modifier = Modifier.fillMaxWidth(), color = LabColors.Orange, trackColor = LabColors.PanelHi)
            }
            Spacer(Modifier.height(10.dp))
            Row(horizontalArrangement = Arrangement.spacedBy(8.dp), modifier = Modifier.fillMaxWidth()) {
                MetricTile("Peak power", fmt(result.peakPowerHp, 1), "hp", Modifier.weight(1f), LabColors.Orange)
                MetricTile("Peak torque", fmt(result.peakTorqueNm, 1), "Nm", Modifier.weight(1f), LabColors.Cyan)
                MetricTile("Peak power at", fmt(result.peakPowerRpm, 0), "RPM", Modifier.weight(1f), LabColors.Yellow)
            }
            Spacer(Modifier.height(8.dp))
            KeyValueRow("Sweep window", if (result.points.isEmpty()) "—" else "${fmt(result.points.first().rpm, 0)} – ${fmt(result.points.last().rpm, 0)} RPM (${result.points.size} points)")
            KeyValueRow("Measured limit", "${fmt(vm.config.limiterRpm, 0)} RPM · ${if (vm.config.cdiType == 0) "stock CDI" else "racing CDI"}", LabColors.Cyan)
            KeyValueRow("Displacement / CR", "${fmt(vm.config.displacementCc, 1)} cc · ${fmt(vm.config.compressionRatio, 1)}:1", LabColors.OrangeSoft)
        }

        PanelCard(padding = androidx.compose.foundation.layout.PaddingValues(10.dp)) {
            SectionHeader("Power & Torque", modifier = Modifier.padding(horizontal = 4.dp), accent = LabColors.Orange)
            PowerTorqueChart(result.points, Modifier.fillMaxWidth().height(246.dp))
            Row(modifier = Modifier.fillMaxWidth().padding(start = 8.dp, top = 2.dp), horizontalArrangement = Arrangement.spacedBy(16.dp)) {
                LegendDot(LabColors.Orange, "Power (hp)")
                LegendDot(LabColors.Cyan, "Torque (Nm)")
                Spacer(Modifier.weight(1f))
                Text("crank · corrected 0", style = MaterialTheme.typography.labelSmall, color = LabColors.Muted)
            }
        }

        PanelCard(padding = androidx.compose.foundation.layout.PaddingValues(10.dp)) {
            SectionHeader("Volumetric Efficiency & AFR", modifier = Modifier.padding(horizontal = 4.dp), accent = LabColors.Cyan)
            VeAfrChart(result.points, Modifier.fillMaxWidth().height(222.dp))
            Row(modifier = Modifier.fillMaxWidth().padding(start = 8.dp, top = 2.dp), horizontalArrangement = Arrangement.spacedBy(16.dp)) {
                LegendDot(LabColors.Cyan, "VE (%)")
                LegendDot(LabColors.Yellow, "AFR")
                Spacer(Modifier.weight(1f))
                Text("stoich 14.7", style = MaterialTheme.typography.labelSmall, color = LabColors.Muted)
            }
        }

        DiagnosticsCard(result.diagnostics)
        Spacer(Modifier.height(16.dp))
    }
}

@Composable
private fun LegendDot(color: Color, label: String) {
    Row(verticalAlignment = Alignment.CenterVertically) {
        Box(Modifier.size(8.dp).clip(RoundedCornerShape(2.dp)).background(color))
        Spacer(Modifier.width(6.dp))
        Text(label, style = MaterialTheme.typography.labelSmall, color = LabColors.Muted)
    }
}

@Composable
private fun DiagnosticsCard(diags: List<DiagEntry>) {
    PanelCard {
        SectionHeader("Diagnostic Log", accent = LabColors.Yellow)
        if (diags.isEmpty()) {
            Text("No sweep results yet. Tap RUN PULL to simulate a full-throttle pull and a part-throttle mixture map.", style = MaterialTheme.typography.bodySmall, color = LabColors.Muted)
        } else {
            Column(verticalArrangement = Arrangement.spacedBy(8.dp)) {
                diags.forEach { d ->
                    val color = SeverityColor(d.severity)
                    Row(
                        modifier = Modifier
                            .fillMaxWidth()
                            .clip(RoundedCornerShape(10.dp))
                            .background(LabColors.PanelHi)
                            .border(1.dp, LabColors.PanelLine, RoundedCornerShape(10.dp))
                            .padding(10.dp),
                    ) {
                        Box(Modifier.width(4.dp).height(34.dp).clip(RoundedCornerShape(2.dp)).background(color))
                        Spacer(Modifier.width(9.dp))
                        Column(Modifier.weight(1f)) {
                            Text(SeverityLabel(d.severity), style = MaterialTheme.typography.labelSmall, color = color, fontWeight = FontWeight.Bold)
                            Spacer(Modifier.height(2.dp))
                            Text(d.message, style = MaterialTheme.typography.bodySmall, color = LabColors.Text)
                        }
                    }
                }
            }
        }
    }
}

@Composable
private fun PowerTorqueChart(points: List<DynoPoint>, modifier: Modifier = Modifier) {
    val paint = remember { Paint(Paint.ANTI_ALIAS_FLAG) }
    Canvas(modifier) {
        drawRect(LabColors.Bg, size = size)
        if (points.size < 2) {
            chartLabel(paint, "NO DYNO DATA — RUN PULL", size.width * 0.5f, size.height * 0.5f, LabColors.Muted, 11.sp.toPx(), Paint.Align.CENTER, true)
            return@Canvas
        }
        val left = 36.dp.toPx()
        val right = size.width - 36.dp.toPx()
        val top = 12.dp.toPx()
        val bottom = size.height - 24.dp.toPx()
        val rpmMin = points.first().rpm
        val rpmMax = max(points.last().rpm, rpmMin + 1.0)
        val hpMax = niceMax(points.maxOf { max(0.0, it.powerHp) })
        val tqMax = niceMax(points.maxOf { max(0.0, it.torqueNm) })

        fun xOf(rpm: Double): Float = (left + (right - left) * ((rpm - rpmMin) / (rpmMax - rpmMin))).toFloat()
        fun yOf(v: Double, maxV: Double): Float = (bottom - (bottom - top) * ((v.coerceAtLeast(0.0)) / maxV).coerceIn(0.0, 1.08)).toFloat()

        // Grid + horizontal labels.
        for (i in 0..4) {
            val y = top + (bottom - top) * i / 4f
            drawLine(LabColors.Grid, Offset(left, y), Offset(right, y), 1f)
            val hpTick = hpMax * (4 - i) / 4.0
            val tqTick = tqMax * (4 - i) / 4.0
            chartLabel(paint, fmt(hpTick, 0), left - 5.dp.toPx(), y + 3.dp.toPx(), LabColors.Orange, 8.sp.toPx(), Paint.Align.RIGHT)
            chartLabel(paint, fmt(tqTick, 0), right + 5.dp.toPx(), y + 3.dp.toPx(), LabColors.Cyan, 8.sp.toPx(), Paint.Align.LEFT)
        }
        for (i in 0..5) {
            val x = left + (right - left) * i / 5f
            drawLine(LabColors.Grid.copy(alpha = 0.55f), Offset(x, top), Offset(x, bottom), 1f)
            val rpmTick = rpmMin + (rpmMax - rpmMin) * i / 5.0
            chartLabel(paint, fmt(rpmTick, 0), x, bottom + 13.dp.toPx(), LabColors.Muted, 8.sp.toPx(), Paint.Align.CENTER)
        }
        // Axis titles.
        chartLabel(paint, "hp", left - 5.dp.toPx(), top - 2.dp.toPx(), LabColors.Orange, 8.sp.toPx(), Paint.Align.RIGHT, true)
        chartLabel(paint, "Nm", right + 5.dp.toPx(), top - 2.dp.toPx(), LabColors.Cyan, 8.sp.toPx(), Paint.Align.LEFT, true)
        chartLabel(paint, "RPM", right, size.height - 2.dp.toPx(), LabColors.Muted, 8.sp.toPx(), Paint.Align.RIGHT)

        // Filled area under power curve.
        val hpPath = Path()
        val hpFill = Path()
        points.forEachIndexed { idx, p ->
            val x = xOf(p.rpm)
            val y = yOf(p.powerHp, hpMax)
            if (idx == 0) { hpPath.moveTo(x, y); hpFill.moveTo(x, bottom); hpFill.lineTo(x, y) }
            else { hpPath.lineTo(x, y); hpFill.lineTo(x, y) }
        }
        hpFill.lineTo(xOf(points.last().rpm), bottom)
        hpFill.close()
        drawPath(hpFill, LabColors.Orange.copy(alpha = 0.12f))
        drawPath(hpPath, LabColors.Orange, style = Stroke(width = 2.4.dp.toPx(), cap = StrokeCap.Round))

        val tqPath = Path()
        points.forEachIndexed { idx, p ->
            val x = xOf(p.rpm)
            val y = yOf(p.torqueNm, tqMax)
            if (idx == 0) tqPath.moveTo(x, y) else tqPath.lineTo(x, y)
        }
        drawPath(tqPath, LabColors.Cyan, style = Stroke(width = 2.2.dp.toPx(), cap = StrokeCap.Round))

        // Peak markers.
        val peakHp = points.filter { it.powerHp > 0.0 }.maxByOrNull { it.powerHp }
        val peakTq = points.filter { it.torqueNm > 0.0 }.maxByOrNull { it.torqueNm }
        peakHp?.let {
            val c = Offset(xOf(it.rpm), yOf(it.powerHp, hpMax))
            drawCircle(LabColors.Orange, 4.dp.toPx(), c)
            drawCircle(LabColors.Text, 1.6.dp.toPx(), c)
        }
        peakTq?.let {
            val c = Offset(xOf(it.rpm), yOf(it.torqueNm, tqMax))
            drawCircle(LabColors.Cyan, 4.dp.toPx(), c)
            drawCircle(LabColors.Text, 1.6.dp.toPx(), c)
        }
    }
}

@Composable
private fun VeAfrChart(points: List<DynoPoint>, modifier: Modifier = Modifier) {
    val paint = remember { Paint(Paint.ANTI_ALIAS_FLAG) }
    Canvas(modifier) {
        drawRect(LabColors.Bg, size = size)
        if (points.size < 2) {
            chartLabel(paint, "NO DYNO DATA", size.width * 0.5f, size.height * 0.5f, LabColors.Muted, 11.sp.toPx(), Paint.Align.CENTER, true)
            return@Canvas
        }
        val left = 40.dp.toPx()
        val right = size.width - 34.dp.toPx()
        val top = 12.dp.toPx()
        val bottom = size.height - 24.dp.toPx()
        val rpmMin = points.first().rpm
        val rpmMax = max(points.last().rpm, rpmMin + 1.0)
        val veMax = 1.0
        val afrMin = 9.0
        val afrMax = 19.0

        fun xOf(rpm: Double): Float = (left + (right - left) * ((rpm - rpmMin) / (rpmMax - rpmMin))).toFloat()
        fun yVe(v: Double): Float = (bottom - (bottom - top) * (v / veMax).coerceIn(0.0, 1.04)).toFloat()
        fun yAfr(v: Double): Float = (bottom - (bottom - top) * ((v - afrMin) / (afrMax - afrMin)).coerceIn(0.0, 1.0)).toFloat()

        for (i in 0..4) {
            val y = top + (bottom - top) * i / 4f
            drawLine(LabColors.Grid, Offset(left, y), Offset(right, y), 1f)
            val veTick = veMax * (4 - i) / 4.0
            val afrTick = afrMax - (afrMax - afrMin) * i / 4.0
            chartLabel(paint, "${(veTick * 100).toInt()}", left - 5.dp.toPx(), y + 3.dp.toPx(), LabColors.Cyan, 8.sp.toPx(), Paint.Align.RIGHT)
            chartLabel(paint, fmt(afrTick, 1), right + 5.dp.toPx(), y + 3.dp.toPx(), LabColors.Yellow, 8.sp.toPx(), Paint.Align.LEFT)
        }
        for (i in 0..5) {
            val x = left + (right - left) * i / 5f
            drawLine(LabColors.Grid.copy(alpha = 0.55f), Offset(x, top), Offset(x, bottom), 1f)
            chartLabel(paint, fmt(rpmMin + (rpmMax - rpmMin) * i / 5.0, 0), x, bottom + 13.dp.toPx(), LabColors.Muted, 8.sp.toPx(), Paint.Align.CENTER)
        }
        chartLabel(paint, "VE%", left - 5.dp.toPx(), top - 2.dp.toPx(), LabColors.Cyan, 8.sp.toPx(), Paint.Align.RIGHT, true)
        chartLabel(paint, "AFR", right + 5.dp.toPx(), top - 2.dp.toPx(), LabColors.Yellow, 8.sp.toPx(), Paint.Align.LEFT, true)

        // Stoichiometric reference.
        val stoichY = yAfr(14.7)
        drawLine(
            LabColors.Muted.copy(alpha = 0.7f),
            Offset(left, stoichY),
            Offset(right, stoichY),
            1.dp.toPx(),
            pathEffect = PathEffect.dashPathEffect(floatArrayOf(5.dp.toPx(), 5.dp.toPx())),
        )

        val vePath = Path()
        val afrPath = Path()
        points.forEachIndexed { idx, p ->
            val x = xOf(p.rpm)
            if (idx == 0) { vePath.moveTo(x, yVe(p.ve)); afrPath.moveTo(x, yAfr(p.afr)) }
            else { vePath.lineTo(x, yVe(p.ve)); afrPath.lineTo(x, yAfr(p.afr)) }
        }
        drawPath(vePath, LabColors.Cyan, style = Stroke(width = 2.2.dp.toPx(), cap = StrokeCap.Round))
        drawPath(afrPath, LabColors.Yellow, style = Stroke(width = 2.0.dp.toPx(), cap = StrokeCap.Round))

        // Highlight float regions with a red tint on the VE curve.
        points.filter { it.valveFloatSeverity > 0.015 }.forEach { p ->
            drawCircle(LabColors.Red, 3.dp.toPx(), Offset(xOf(p.rpm), yVe(p.ve)))
        }
    }
}

private fun niceMax(v: Double): Double {
    if (v <= 0.0) return 1.0
    val step = when {
        v > 200 -> 50.0
        v > 100 -> 20.0
        v > 40 -> 10.0
        v > 15 -> 5.0
        v > 5 -> 2.0
        else -> 1.0
    }
    return ceil(v * 1.08 / step) * step
}
