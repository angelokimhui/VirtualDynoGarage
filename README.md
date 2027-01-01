# XRM 110 Physics & Dyno Lab

A build-ready Android app that turns a Honda XRM 110–architecture single-cylinder four-stroke into a live, tunable physics bench: 64-bit C++20 engine thermodynamics, a procedural Oboe exhaust synthesizer, and a dark motorsport Jetpack Compose interface.

> **Real-time path:** physics runs on its own C++ thread at **40 kHz** (fixed 25 µs RK4) and never touches the UI thread. Compose polls a lock-free telemetry seqlock at display refresh rate; sliders push controls through atomics; Oboe drains a lock-free 48 kHz procedural synth fed at 40 kHz. Throttle, gear, dyno brake, Start/Stop, Kick and Blip respond while the solver is running.

## Download / CI

`.github/workflows/android-build.yml` runs on every push, PR, tag and manual dispatch:

1. Installs Java 17, Android SDK 35, **NDK 27.0.12077973** and **CMake 3.22.1**.
2. Builds and runs native C++20 unit tests (`tests/`, GoogleTest + CTest).
3. Compiles the NDK library (Oboe 1.9.0 fetched by CMake `FetchContent`) and the Compose app.
4. Uploads a debug-signed, installable APK artifact (`xrm110-physics-dyno-lab-apk`).
5. On `v*` tags, publishes a GitHub Release with the APK and SHA-256 checksum.

Create a release build with:

```bash
git tag v1.0.0 && git push origin v1.0.0
```

Local build requires Android SDK 35 + NDK 27.0.12077973 + CMake 3.22.1 + JDK 17:

```bash
cmake -S tests -B build-native-tests -DCMAKE_BUILD_TYPE=Release
cmake --build build-native-tests && ctest --test-dir build-native-tests --output-on-failure
./gradlew assembleDebug
# app/build/outputs/apk/debug/app-debug.apk
```

## What is simulated

### C++20 backend (`app/src/main/cpp/`)
- **`engine_sim.*`** — deterministic double-precision solver.
  - Four coupled ideal-gas control volumes: airbox, intake runner/manifold, variable-volume cylinder, exhaust header. Mass, internal energy, fresh-air mass and fuel-vapour mass are integrated; pressure and temperature come from the ideal gas law.
  - Compressible isentropic orifice flow with choked/unchoked branches through filter, carburettor venturi/throttle plate, idle bypass, poppet valves and muffler/baffle/open pipe. Choking, VE drop-off and oversized-intake low-RPM velocity loss emerge from the flow equations.
  - Carburettor: venturi-depression main/needle circuit (clip 1–5), manifold-vacuum pilot circuit, thermostatic auto-choke, idle air control valve. Delivered mixture is measured from the fresh charge trapped at intake-valve closing.
  - Exact crank-slider kinematics: piston position, velocity, acceleration, rod angularity, mean piston speed and instantaneous `dV/dθ`.
  - Valvetrain as a spring-mass-damper with unilateral cam contact: actual valve lift/velocity states follow the lobe, lag below it, or float and bounce when spring force cannot match cam acceleration. Lash clearance is lost motion and drives audible ticking.
  - Wiebe heat release with ignition delay, residual dilution, stochastic cycle-to-cycle combustion variability, lean/rich misfire and unburned-fuel transport to the exhaust.
  - Livengood–Wu / Douaud–Eyzat end-gas autoignition integral for octane-, CR-, timing- and mixture-dependent knock margin.
  - Woschni-style wall heat transfer, integrated CHT and lagged EGT, Chen-Flynn friction, pumping work, starter/kick cranking, road load (mass, Crr, grade, CdA, gearing) and eddy-current dyno load.
  - Spark-cut rev limiter (stock 9,000 RPM vs racing 12,800 RPM), overrun exhaust afterfire in hot low-throttle operation.
- **`audio_synth.*` / `audio_engine.*`** — pure DSP synth (host-testable) plus Oboe AAudio/OpenSL ES output.
  - Exhaust waveguide excited by `(p_cyl − p_exh) × exhaust-valve lift` blowdown pulses, delay set by header length and live gas temperature; resonant body filter and muffler-dependent low-pass/bark/presence shaping (Stock Quiet / 28 mm dB killer / open pipe). All filters use an unconditionally stable TPT state-variable topology, so the open-pipe 8.5–11.5 kHz path stays finite and is the loudest/brightest exhaust mode.
  - **Engine mechanical-noise layer:** crank/cam/firing-order hum, broadband crankcase rumble, piston-slap impacts at TDC/BDC exciting 185 Hz skirt and 1.75 kHz fin resonances, primary-gear mesh whine scaled with RPM/load, cam-chain rustle and valvetrain ticks scaled by actual lash. It remains audible at closed throttle and when exhaust pulses are absent.
  - Velocity-tracking intake/carburettor noise roar scaled by throttle, RPM and venturi size; starter/kick whine and compression chuffs; misfire sputter, limiter cuts, knock ping and afterfire/overrun backfires.
  - Zero allocations, no locks and no pre-recorded audio in the Oboe callback.
- **`jni_bridge.cpp`** — flat `double[57]` snapshot via seqlock, atomic controls, lock-free audio ring, pinned config bridge, background dyno sweep entry points.

### Android UI (`app/src/main/java/com/xrm110/dynolab/`)
- **Engine** — custom Canvas horizontal cross-section: animated crank/rod/piston, valve lift, gas colour by stroke, combustion flame, spark flash at exact spark angle, plus Start/Stop, Kick, Quick Blip, throttle, eddy-current dyno brake, gearbox selector and live telemetry tiles.
- **Build** — three one-click presets (Stock, Street/Touring, Race/Open Spec) and categorized sliders with metric/imperial readouts for bottom end, intake/carb, valvetrain, CDI timing curve, exhaust and drivetrain/road load. Every edit updates the live solver.
- **Dyno** — locked-RPM full-throttle sweep (HP/torque, VE/AFR), part-throttle mixture map, peak readouts and a severity-ranked diagnostic log naming concrete bottlenecks (exhaust/intake choking, valve float, piston speed, knock, thermal load, lean/rich zones with throttle windows, stock-CDI over-rev).

## Repository layout

```
.
├── .github/workflows/android-build.yml
├── app/
│   ├── build.gradle.kts
│   └── src/main/
│       ├── AndroidManifest.xml
│       ├── cpp/
│       │   ├── CMakeLists.txt          # NDK library + FetchContent Oboe 1.9.0
│       │   ├── engine_sim.h / .cpp     # RK4 thermodynamics, kinematics, valvetrain, dyno sweep
│       │   ├── audio_synth.h / .cpp    # pure procedural DSP + SPSC ring
│       │   ├── audio_engine.h / .cpp   # Oboe stream wrapper
│       │   └── jni_bridge.cpp          # seqlock snapshot, controls, sweep JNI
│       ├── java/com/xrm110/dynolab/
│       │   ├── MainActivity.kt
│       │   ├── NativeBridge.kt
│       │   ├── EngineModels.kt
│       │   ├── EngineViewModel.kt
│       │   └── ui/
│       │       ├── Components.kt
│       │       ├── EngineVisualizerScreen.kt
│       │       ├── BuildConfiguratorScreen.kt
│       │       ├── DynoScreen.kt
│       │       └── theme/Theme.kt
│       └── res/…
├── tests/CMakeLists.txt + engine_sim_test.cpp
├── gradle/wrapper/… + gradlew
└── settings.gradle.kts / build.gradle.kts
```

## Modelling notes

- The gas model is a 0-D filling-and-emptying / 1-D wave-excitation hybrid: control volumes are well mixed; exhaust header length matters through volume and the audio waveguide. It is ideal for interactive what-if exploration and audio/physics coupling, not a replacement for a 3-D CFD or a full 1-D method-of-characteristics code.
- Octane response uses a calibrated Douaud–Eyzat induction correlation; mixture stochasticity is a Gaussian cycle-to-cycle quality factor whose variance grows toward lean/rich limits.
- The dyno sweep is a real simulation (numeric, not a lookup table): ~31–46 locked-RPM points, each warmed up and cycle-averaged, plus a 19-point part-throttle map. On a modern phone it completes in roughly 1–3 seconds and runs off the UI thread.
- Presets are starting points: Street and Race deliberately surface real trade-offs (e.g. Race rev limit vs mean piston speed; low-throttle behaviour of a 30 mm venturi and 285° cam) in the diagnostic log rather than hiding them.
- Oboe is fetched at CMake configure time; the first CI/local build needs network access to GitHub.

## License

MIT — see [LICENSE](LICENSE).
