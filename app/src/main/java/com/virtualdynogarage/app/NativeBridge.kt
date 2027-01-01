package com.virtualdynogarage.app

/** Thin JNI surface. All hot-path data crosses as pre-allocated primitive arrays. */
object NativeBridge {
    init {
        System.loadLibrary("xrm110")
    }

    const val CONFIG_FIELDS = 45
    const val SNAPSHOT_FIELDS = 57
    const val DYNO_STRIDE = 20
    const val MAX_DYNO_POINTS = 96

    external fun nativeCreate(): Long
    external fun nativeDestroy(handle: Long)
    external fun nativeSetActive(handle: Long, active: Boolean)
    external fun nativeSetControls(handle: Long, throttle: Float, dynoLoad: Float, gear: Int)
    external fun nativeSetRunning(handle: Long, running: Boolean)
    external fun nativeKick(handle: Long)
    external fun nativeSetAudio(handle: Long, muted: Boolean, volume: Float)
    external fun nativeGetPreset(index: Int, out: FloatArray): Boolean
    external fun nativeApplyConfig(handle: Long, values: FloatArray)
    external fun nativeGetSnapshot(handle: Long, out: DoubleArray): Boolean
    external fun nativeRunDynoSweep(handle: Long, out: DoubleArray): Int
    external fun nativeGetDiagnostics(handle: Long): String
}
