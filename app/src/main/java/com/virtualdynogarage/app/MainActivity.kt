package com.virtualdynogarage.app

import android.os.Bundle
import androidx.activity.ComponentActivity
import androidx.activity.compose.setContent
import androidx.activity.viewModels
import androidx.compose.foundation.ScrollState
import androidx.compose.foundation.background
import androidx.compose.foundation.border
import androidx.compose.foundation.clickable
import androidx.compose.foundation.rememberScrollState
import androidx.compose.foundation.layout.Arrangement
import androidx.compose.foundation.layout.Box
import androidx.compose.foundation.layout.Column
import androidx.compose.foundation.layout.Row
import androidx.compose.foundation.layout.Spacer
import androidx.compose.foundation.layout.WindowInsets
import androidx.compose.foundation.layout.fillMaxSize
import androidx.compose.foundation.layout.fillMaxWidth
import androidx.compose.foundation.layout.height
import androidx.compose.foundation.layout.padding
import androidx.compose.foundation.layout.size
import androidx.compose.foundation.layout.systemBars
import androidx.compose.foundation.layout.width
import androidx.compose.foundation.layout.windowInsetsPadding
import androidx.compose.foundation.shape.CircleShape
import androidx.compose.foundation.shape.RoundedCornerShape
import androidx.compose.material3.MaterialTheme
import androidx.compose.material3.Text
import androidx.compose.runtime.Composable
import androidx.compose.runtime.getValue
import androidx.compose.runtime.mutableIntStateOf
import androidx.compose.runtime.saveable.rememberSaveable
import androidx.compose.runtime.setValue
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.draw.clip
import androidx.compose.ui.graphics.Color
import androidx.compose.ui.text.font.FontFamily
import androidx.compose.ui.text.font.FontWeight
import androidx.compose.ui.unit.dp
import androidx.compose.ui.unit.sp
import androidx.core.view.WindowCompat
import com.virtualdynogarage.app.ui.BuildConfiguratorScreen
import com.virtualdynogarage.app.ui.DynoScreen
import com.virtualdynogarage.app.ui.EngineVisualizerScreen
import com.virtualdynogarage.app.ui.fmt
import com.virtualdynogarage.app.ui.theme.LabColors
import com.virtualdynogarage.app.ui.theme.VirtualDynoTheme

class MainActivity : ComponentActivity() {
    private val viewModel: EngineViewModel by viewModels()

    override fun onCreate(savedInstanceState: Bundle?) {
        super.onCreate(savedInstanceState)
        WindowCompat.setDecorFitsSystemWindows(window, false)
        WindowCompat.getInsetsController(window, window.decorView).apply {
            isAppearanceLightStatusBars = false
            isAppearanceLightNavigationBars = false
        }
        setContent {
            VirtualDynoTheme {
                LabRoot(viewModel)
            }
        }
    }

    override fun onStart() {
        super.onStart()
        viewModel.setHostActive(true)
    }

    override fun onStop() {
        viewModel.setHostActive(false)
        super.onStop()
    }
}

@Composable
private fun LabRoot(vm: EngineViewModel) {
    var tab by rememberSaveable { mutableIntStateOf(0) }
    val tabs = listOf("ENGINE", "BUILD", "DYNO")
    val s = vm.snapshot
    // Kept above the tab switch so each tab returns to its exact scroll position.
    val engineScroll = rememberScrollState()
    val buildScroll = rememberScrollState()
    val dynoScroll = rememberScrollState()
    Box(Modifier.fillMaxSize().background(LabColors.Bg)) {
        Column(Modifier.fillMaxSize().windowInsetsPadding(WindowInsets.systemBars)) {
            Column(
                modifier = Modifier
                    .fillMaxWidth()
                    .background(LabColors.Bg)
                    .padding(start = 14.dp, end = 14.dp, top = 8.dp, bottom = 6.dp),
            ) {
                Row(verticalAlignment = Alignment.CenterVertically) {
                    Column(Modifier.weight(1f)) {
                        Row(verticalAlignment = Alignment.Bottom) {
                            Text("VIRTUAL", color = LabColors.Orange, fontFamily = FontFamily.SansSerif, fontWeight = FontWeight.Black, fontSize = 23.sp, letterSpacing = 0.5.sp)
                            Spacer(Modifier.width(5.dp))
                            Text("DYNO GARAGE", color = LabColors.Text, fontFamily = FontFamily.Monospace, fontWeight = FontWeight.Bold, fontSize = 14.sp, modifier = Modifier.padding(bottom = 3.dp))
                        }
                        Text("PHYSICS & AUDIO LAB", style = MaterialTheme.typography.labelMedium, color = LabColors.Muted, letterSpacing = 1.6.sp)
                    }
                    Column(horizontalAlignment = Alignment.End) {
                        Row(verticalAlignment = Alignment.CenterVertically) {
                            Box(
                                Modifier
                                    .size(7.dp)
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
                            Spacer(Modifier.width(5.dp))
                            Text(
                                when {
                                    !vm.running -> "STANDBY"
                                    s.isCranking -> "CRANKING"
                                    else -> "LIVE"
                                },
                                style = MaterialTheme.typography.labelSmall,
                                color = if (vm.running) LabColors.Green else LabColors.Muted,
                                fontWeight = FontWeight.Bold,
                            )
                        }
                        Text(
                            "${fmt(s.rpm, 0)} RPM · ${fmt(s.powerHp, 1)} hp",
                            fontFamily = FontFamily.Monospace,
                            fontSize = 12.sp,
                            fontWeight = FontWeight.Bold,
                            color = LabColors.Orange,
                        )
                    }
                    Spacer(Modifier.width(8.dp))
                    Box(
                        modifier = Modifier
                            .clip(RoundedCornerShape(8.dp))
                            .background(if (vm.muted) LabColors.PanelHi else LabColors.Cyan.copy(alpha = 0.14f))
                            .border(1.dp, if (vm.muted) LabColors.PanelLine else LabColors.Cyan.copy(alpha = 0.7f), RoundedCornerShape(8.dp))
                            .clickable { vm.updateMuted(!vm.muted) }
                            .padding(horizontal = 7.dp, vertical = 6.dp),
                        contentAlignment = Alignment.Center,
                    ) {
                        Text(if (vm.muted) "MUTE" else "AUDIO", style = MaterialTheme.typography.labelSmall, color = if (vm.muted) LabColors.Muted else LabColors.Cyan, fontWeight = FontWeight.Bold)
                    }
                }
                Spacer(Modifier.height(10.dp))
                Row(
                    modifier = Modifier
                        .fillMaxWidth()
                        .clip(RoundedCornerShape(12.dp))
                        .background(LabColors.Panel)
                        .border(1.dp, LabColors.PanelLine, RoundedCornerShape(12.dp))
                        .padding(4.dp),
                    horizontalArrangement = Arrangement.spacedBy(4.dp),
                ) {
                    tabs.forEachIndexed { index, title ->
                        val active = tab == index
                        Box(
                            modifier = Modifier
                                .weight(1f)
                                .clip(RoundedCornerShape(9.dp))
                                .background(if (active) LabColors.Orange else Color.Transparent)
                                .clickable { tab = index }
                                .padding(vertical = 9.dp),
                            contentAlignment = Alignment.Center,
                        ) {
                            Text(
                                title,
                                style = MaterialTheme.typography.labelMedium,
                                color = if (active) Color(0xFF150800) else LabColors.Muted,
                                fontWeight = FontWeight.Bold,
                                letterSpacing = 1.sp,
                            )
                        }
                    }
                }
            }
            Box(Modifier.weight(1f).fillMaxWidth()) {
                when (tab) {
                    0 -> EngineVisualizerScreen(vm, engineScroll, Modifier.fillMaxSize())
                    1 -> BuildConfiguratorScreen(vm, buildScroll, Modifier.fillMaxSize())
                    else -> DynoScreen(vm, dynoScroll, Modifier.fillMaxSize())
                }
            }
        }
    }
}
