package com.virtualdynogarage.app.ui.theme

import androidx.compose.material3.MaterialTheme
import androidx.compose.material3.Typography
import androidx.compose.material3.darkColorScheme
import androidx.compose.runtime.Composable
import androidx.compose.ui.graphics.Color
import androidx.compose.ui.text.TextStyle
import androidx.compose.ui.text.font.FontFamily
import androidx.compose.ui.text.font.FontWeight
import androidx.compose.ui.unit.sp

object LabColors {
    val Bg = Color(0xFF06080C)
    val Panel = Color(0xFF0E131C)
    val PanelHi = Color(0xFF151D2A)
    val PanelLine = Color(0xFF223044)
    val Orange = Color(0xFFFF5F1F)
    val OrangeSoft = Color(0xFFFF9A5C)
    val Cyan = Color(0xFF19D3FF)
    val Green = Color(0xFF3DFFA2)
    val Yellow = Color(0xFFFFD166)
    val Red = Color(0xFFFF3B5C)
    val Text = Color(0xFFE8EEF7)
    val Muted = Color(0xFF8A97AA)
    val Grid = Color(0xFF1B2636)
}

private val LabScheme = darkColorScheme(
    primary = LabColors.Orange,
    onPrimary = Color(0xFF1A0900),
    primaryContainer = Color(0xFF3B1A08),
    onPrimaryContainer = LabColors.OrangeSoft,
    secondary = LabColors.Cyan,
    onSecondary = Color(0xFF00151D),
    secondaryContainer = Color(0xFF0B2B36),
    onSecondaryContainer = LabColors.Cyan,
    tertiary = LabColors.Yellow,
    onTertiary = Color(0xFF1E1600),
    background = LabColors.Bg,
    onBackground = LabColors.Text,
    surface = LabColors.Panel,
    onSurface = LabColors.Text,
    surfaceVariant = LabColors.PanelHi,
    onSurfaceVariant = LabColors.Muted,
    outline = LabColors.PanelLine,
    error = LabColors.Red,
    onError = Color.White,
)

private val LabType = Typography(
    titleLarge = TextStyle(fontFamily = FontFamily.SansSerif, fontWeight = FontWeight.Black, fontSize = 20.sp, letterSpacing = 0.5.sp),
    titleMedium = TextStyle(fontFamily = FontFamily.SansSerif, fontWeight = FontWeight.Bold, fontSize = 15.sp, letterSpacing = 0.4.sp),
    titleSmall = TextStyle(fontFamily = FontFamily.SansSerif, fontWeight = FontWeight.Bold, fontSize = 12.sp, letterSpacing = 1.2.sp),
    bodyMedium = TextStyle(fontFamily = FontFamily.SansSerif, fontSize = 13.sp, lineHeight = 18.sp),
    bodySmall = TextStyle(fontFamily = FontFamily.SansSerif, fontSize = 11.sp, lineHeight = 15.sp),
    labelLarge = TextStyle(fontFamily = FontFamily.Monospace, fontWeight = FontWeight.Bold, fontSize = 13.sp, letterSpacing = 0.4.sp),
    labelMedium = TextStyle(fontFamily = FontFamily.Monospace, fontWeight = FontWeight.Medium, fontSize = 11.sp, letterSpacing = 0.3.sp),
    labelSmall = TextStyle(fontFamily = FontFamily.Monospace, fontSize = 10.sp, letterSpacing = 0.5.sp),
)

@Composable
fun VirtualDynoTheme(content: @Composable () -> Unit) {
    MaterialTheme(colorScheme = LabScheme, typography = LabType, content = content)
}
