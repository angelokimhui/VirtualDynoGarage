package com.virtualdynogarage.app

import android.app.Application
import android.view.Choreographer
import androidx.compose.runtime.getValue
import androidx.compose.runtime.mutableStateOf
import androidx.compose.runtime.setValue
import androidx.lifecycle.AndroidViewModel
import androidx.lifecycle.viewModelScope
import kotlinx.coroutines.Dispatchers
import kotlinx.coroutines.delay
import kotlinx.coroutines.launch
import kotlinx.coroutines.withContext
import org.json.JSONArray
import org.json.JSONObject

/**
 * Owns the native engine handle. The physics solver runs in its own C++ thread at
 * 40 kHz; this ViewModel only pushes controls and polls the lock-free snapshot at
 * display refresh rate (Choreographer, ~60 Hz).
 */
class EngineViewModel(app: Application) : AndroidViewModel(app) {
    private var handle: Long = 0L
    private val snapshotBuffer = DoubleArray(NativeBridge.SNAPSHOT_FIELDS)
    private val choreographer = Choreographer.getInstance()
    private var frameScheduled = false
    private var autoStarted = false
    private val prefs = app.getSharedPreferences("virtual_dyno_garage", 0)

    var savedBuilds by mutableStateOf<List<SavedBuild>>(emptyList())
        private set
    var buildNameDraft by mutableStateOf("")
        private set

    var snapshot by mutableStateOf(EngineSnapshot())
        private set
    var config by mutableStateOf(EngineConfig())
        private set
    var presetIndex by mutableStateOf(0)
        private set
    var throttle by mutableStateOf(0f)
        private set
    var dynoLoad by mutableStateOf(0f)
        private set
    var gear by mutableStateOf(0)
        private set
    var running by mutableStateOf(false)
        private set
    var muted by mutableStateOf(false)
        private set
    var active by mutableStateOf(false)
        private set
    var dynoResult by mutableStateOf(DynoResult())
        private set
    var dynoRunning by mutableStateOf(false)
        private set

    private val frameCallback = object : Choreographer.FrameCallback {
        override fun doFrame(frameTimeNanos: Long) {
            frameScheduled = false
            if (!active || handle == 0L) return
            if (NativeBridge.nativeGetSnapshot(handle, snapshotBuffer)) {
                snapshot = EngineSnapshot.fromDoubleArray(snapshotBuffer)
            }
            scheduleFrame()
        }
    }

    init {
        handle = NativeBridge.nativeCreate()
        loadSavedBuilds()
        loadPreset(0, sweepAfter = false, persist = false)
        // Restore the last working build (sliders are persisted on every edit and
        // when backgrounding). A fresh install starts from stock defaults.
        prefs.getString(KEY_CURRENT, null)?.let { decodeConfig(it) }?.let { restored ->
            config = restored
            presetIndex = -1
            NativeBridge.nativeApplyConfig(handle, restored.toFloatArray())
        }
        runDyno()
    }

    private fun scheduleFrame() {
        if (frameScheduled || !active) return
        frameScheduled = true
        choreographer.postFrameCallback(frameCallback)
    }

    /** Called from Activity onStart/onStop. Pauses physics + audio when backgrounded. */
    fun setHostActive(on: Boolean) {
        if (handle == 0L || on == active) return
        active = on
        NativeBridge.nativeSetActive(handle, on)
        if (on) {
            if (!autoStarted) {
                autoStarted = true
                running = true
                NativeBridge.nativeSetRunning(handle, true)
            }
            scheduleFrame()
        } else {
            choreographer.removeFrameCallback(frameCallback)
            frameScheduled = false
            persistCurrentConfig()
        }
    }

    // ------------------------------------------------------------ build library
    private fun encodeConfig(cfg: EngineConfig): String {
        val arr = JSONArray()
        cfg.toFloatArray().forEach { arr.put(it.toDouble()) }
        return arr.toString()
    }

    private fun decodeConfig(text: String): EngineConfig? = try {
        val arr = JSONArray(text)
        if (arr.length() != NativeBridge.CONFIG_FIELDS) null
        else EngineConfig.fromFloatArray(FloatArray(NativeBridge.CONFIG_FIELDS) { arr.getDouble(it).toFloat() })
    } catch (_: Exception) {
        null
    }

    private fun persistCurrentConfig() {
        prefs.edit().putString(KEY_CURRENT, encodeConfig(config)).apply()
    }

    private fun persistSavedBuilds() {
        val arr = JSONArray()
        savedBuilds.forEach { b ->
            val o = JSONObject()
            o.put("id", b.id)
            o.put("name", b.name)
            o.put("savedAt", b.savedAt)
            val vals = JSONArray()
            b.config.toFloatArray().forEach { vals.put(it.toDouble()) }
            o.put("values", vals)
            arr.put(o)
        }
        prefs.edit().putString(KEY_SAVED, arr.toString()).apply()
    }

    private fun loadSavedBuilds() {
        val text = prefs.getString(KEY_SAVED, null) ?: return
        try {
            val arr = JSONArray(text)
            val out = ArrayList<SavedBuild>(arr.length())
            for (i in 0 until arr.length()) {
                val o = arr.optJSONObject(i) ?: continue
                val vals = o.optJSONArray("values") ?: continue
                if (vals.length() != NativeBridge.CONFIG_FIELDS) continue
                val floats = FloatArray(NativeBridge.CONFIG_FIELDS) { vals.getDouble(it).toFloat() }
                out += SavedBuild(
                    id = o.optString("id", i.toString()),
                    name = o.optString("name", "Build ${i + 1}"),
                    config = EngineConfig.fromFloatArray(floats),
                    savedAt = o.optLong("savedAt", 0L),
                )
            }
            savedBuilds = out
        } catch (_: Exception) {
            savedBuilds = emptyList()
        }
    }

    fun updateBuildNameDraft(value: String) {
        buildNameDraft = value.take(40)
    }

    /** Saves the current working build under a name; same-name saves overwrite. */
    fun saveCurrentBuild() {
        val name = buildNameDraft.trim()
        if (name.isEmpty()) return
        val now = System.currentTimeMillis()
        val existing = savedBuilds.firstOrNull { it.name.equals(name, ignoreCase = true) }
        val entry = SavedBuild(
            id = existing?.id ?: now.toString(),
            name = name,
            config = config,
            savedAt = now,
        )
        savedBuilds = listOf(entry) + savedBuilds.filterNot { it.id == entry.id }
        buildNameDraft = ""
        persistSavedBuilds()
        persistCurrentConfig()
    }

    fun applySavedBuild(id: String) {
        val entry = savedBuilds.firstOrNull { it.id == id } ?: return
        config = entry.config
        presetIndex = -1
        NativeBridge.nativeApplyConfig(handle, entry.config.toFloatArray())
        persistCurrentConfig()
        runDyno()
    }

    fun deleteSavedBuild(id: String) {
        savedBuilds = savedBuilds.filterNot { it.id == id }
        persistSavedBuilds()
    }

    private companion object {
        const val KEY_SAVED = "saved_builds_v1"
        const val KEY_CURRENT = "current_build_v1"
    }

    private fun pushControls() {
        if (handle == 0L) return
        NativeBridge.nativeSetControls(handle, throttle, dynoLoad, gear)
    }

    fun updateThrottle(value: Float) {
        throttle = value.coerceIn(0f, 1f)
        pushControls()
    }

    fun updateDynoLoad(value: Float) {
        dynoLoad = value.coerceIn(0f, 1f)
        pushControls()
    }

    fun selectGear(value: Int) {
        gear = value.coerceIn(0, 4)
        pushControls()
    }

    fun toggleRunning() {
        running = !running
        NativeBridge.nativeSetRunning(handle, running)
    }

    fun kickStart() {
        if (running) return
        running = true
        NativeBridge.nativeKick(handle)
    }

    fun quickBlip() {
        val previous = throttle
        throttle = 1f
        pushControls()
        viewModelScope.launch {
            delay(170)
            if (throttle == 1f) {
                throttle = previous
                pushControls()
            }
        }
    }

    fun updateMuted(value: Boolean) {
        muted = value
        NativeBridge.nativeSetAudio(handle, value, 0.85f)
    }

    fun loadPreset(index: Int, sweepAfter: Boolean = true, persist: Boolean = true) {
        val buf = FloatArray(NativeBridge.CONFIG_FIELDS)
        if (!NativeBridge.nativeGetPreset(index, buf)) return
        presetIndex = index.coerceIn(0, 2)
        val newConfig = EngineConfig.fromFloatArray(buf)
        config = newConfig
        NativeBridge.nativeApplyConfig(handle, buf)
        if (persist) persistCurrentConfig()
        if (sweepAfter) runDyno()
    }

    fun applyConfig(newConfig: EngineConfig) {
        config = newConfig
        NativeBridge.nativeApplyConfig(handle, newConfig.toFloatArray())
        persistCurrentConfig()
    }

    fun runDyno() {
        if (dynoRunning || handle == 0L) return
        dynoRunning = true
        viewModelScope.launch {
            val result = withContext(Dispatchers.Default) {
                val buffer = DoubleArray(NativeBridge.MAX_DYNO_POINTS * NativeBridge.DYNO_STRIDE)
                val count = NativeBridge.nativeRunDynoSweep(handle, buffer)
                val diagText = NativeBridge.nativeGetDiagnostics(handle)
                val pts = DynoPoint.fromArray(buffer, count)
                val diags = DynoResult.parseDiagnostics(diagText)
                DynoResult(
                    points = pts,
                    diagnostics = diags,
                    peakPowerHp = pts.maxOfOrNull { it.powerHp } ?: 0.0,
                    peakPowerRpm = pts.maxByOrNull { it.powerHp }?.rpm ?: 0.0,
                    peakTorqueNm = pts.maxOfOrNull { it.torqueNm } ?: 0.0,
                    peakTorqueRpm = pts.maxByOrNull { it.torqueNm }?.rpm ?: 0.0,
                )
            }
            dynoResult = result
            dynoRunning = false
        }
    }

    override fun onCleared() {
        choreographer.removeFrameCallback(frameCallback)
        persistCurrentConfig()
        if (handle != 0L) {
            NativeBridge.nativeSetActive(handle, false)
            NativeBridge.nativeDestroy(handle)
            handle = 0L
        }
        super.onCleared()
    }
}
