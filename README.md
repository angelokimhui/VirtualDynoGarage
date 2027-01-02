# VirtualDynoGarage

**VirtualDynoGarage** is a build-ready Android physics bench for a 127.1 cc air-cooled single-cylinder four-stroke: a 64-bit C++20 engine solver, a procedural Oboe engine-noise synthesizer, and a dark motorsport Jetpack Compose garage.

> **Real-time path:** the solver runs on its own C++ thread at **40 kHz** (fixed 25 µs RK4) and never touches the UI thread. Compose polls a lock-free telemetry seqlock at display refresh; sliders, Start/Stop, Kick, Blip, gear and dyno brake write atomics; Oboe drains a lock-free 48 kHz procedural synth fed at 40 kHz. The engine auto-starts into closed-loop idle, so every control is usable immediately.

## Download / CI

`.github/workflows/android-build.yml` runs on every push, PR, tag and manual dispatch:

1. Installs Java 17, Android SDK 35, **NDK 27.0.12077973** and **CMake 3.22.1**.
2. Builds and runs native C++20 unit tests (`tests/`, GoogleTest + CTest).
3. Compiles the NDK library (Oboe 1.9.0 via CMake `FetchContent`) and the Compose app.
4. Uploads a debug-signed, installable APK artifact (`VirtualDynoGarage-apk`).
5. On `v*` tags publishes a GitHub Release with the APK and SHA-256 checksum.

```bash
# Local verification
cmake -S tests -B build-native-tests -DCMAKE_BUILD_TYPE=Release
cmake --build build-native-tests && ctest --test-dir build-native-tests --output-on-failure
./gradlew assembleDebug
# app/build/outputs/apk/debug/app-debug.apk
```

## Stock baseline (data-plate defaults)

The default Stock preset replicates the visible data plate of the 127.1 cc air-cooled Chinese four-stroke single:

| Item | Default used |
|---|---|
| Cylinder bore × stroke | 54.0 × 55.5 mm → 127.1 cc |
| Compression ratio | 9.1 : 1 |
| Idle speed | 1500 ± 150 RPM (closed-loop IAC target; cold fast-idle capped at 1650) |
| Valve clearance, intake & exhaust | 0.04 / 0.04 mm default, slider range 0.03–0.15 mm (stock cap 0.03–0.05) |
| Spark plug | A7TC, gap 0.6–0.8 mm (reference; not a combustion input) |
| Dry weight / max load | 91 kg dry · 150 kg max load incl. rider → default bike + rider 151 kg |
| Transmission | primary 4.059:1 · 1st 4.059, 2nd 2.833, 3rd 1.706, 4th 0.958 :1 · sprockets 14:36 |
| Other data plate | 1960 × 660 × 1115 mm · wheelbase 1300 mm · 70/90-17 / 100/80-17 tyres · C.D.I ignition · 12 V 5 Ah battery · 0.9 L oil · 4.5 L fuel |

**No power or torque figures are copied into the default or diagnostics.** Output is always computed by the solver from airflow, fuel metering, Wiebe combustion, friction and pumping. Spark-plug and chassis dimensions are shown as reference data only.

## What is simulated

### C++20 backend (`app/src/main/cpp/`)
- **`engine_sim.*`** — deterministic double-precision solver.
  - Four ideal-gas control volumes: airbox, intake runner/manifold, variable-volume cylinder and exhaust header, each tracking mass, energy, fresh air and fuel vapour.
  - Compressible isentropic orifice flow with choked/unchoked branches through filter, carburettor venturi/throttle, idle bypass, poppet valves and muffler/baffle/open pipe. Choking, VE fall-off and oversized-intake velocity loss emerge from the flow equations.
  - Carburettor: venturi-depression main/needle circuit (clip 1–5), manifold-vacuum pilot circuit, thermostatic auto-choke and closed-loop idle air valve. Mixture quality is measured from the trapped fresh charge at intake-valve closing.
  - Exact crank-slider kinematics: piston position, velocity, acceleration, rod angularity, mean piston speed, instantaneous `dV/dθ`.
  - Valvetrain as a spring-mass-damper with unilateral cam contact and lash; actual valve lift/velocity float and bounce when spring force cannot follow the cam.
  - Wiebe heat release with ignition delay, residual dilution, stochastic cycle-to-cycle combustion variability, lean/rich misfire and unburned-fuel transport to the exhaust.
  - Livengood–Wu / Douaud–Eyzat end-gas autoignition integral for octane-, CR-, timing- and mixture-dependent knock margin.
  - Woschni-style wall heat transfer, integrated CHT, lagged EGT, Chen-Flynn friction, pumping work, starter/kick cranking, road loads (mass, Crr, grade, CdA, gearing) and eddy-current dyno braking.
  - Spark-cut rev limiter (stock 9,000 RPM vs racing 12,800 RPM) and overrun exhaust afterfire.
- **`audio_synth.*` / `audio_engine.*`** — pure host-testable DSP plus Oboe AAudio/OpenSL ES output.
  - Exhaust waveguide excited by `(p_cyl − p_exh) × exhaust-valve lift` blowdown pulses, delay from header length and live gas temperature; TPT state-variable filters are unconditionally stable, so the open-pipe 8.5–11.5 kHz path remains finite, loudest and brightest. Stock Quiet / 28 mm dB killer / open pipe each have their own body resonance, low-pass and presence.
  - **Engine mechanical-noise layer:** crank/cam/firing-order hum, crankcase rumble, piston-slap impacts at TDC/BDC driving 185 Hz skirt and 1.75 kHz fin resonances, primary-gear mesh whine, cam-chain rustle, and valvetrain ticks scaled by actual lash. It stays audible at closed throttle and without exhaust pulses.
  - Velocity-tracking intake/carburettor roar; starter/kick whine and compression chuffs; misfire sputter, limiter cuts, knock ping, afterfire/overrun backfires.
  - Zero allocations, no locks and no pre-recorded audio in the Oboe callback.
- **`jni_bridge.cpp`** — flat 57-double snapshot via seqlock, atomic controls, lock-free audio ring, config bridge, background dyno sweep entry points.

### Android UI (`app/src/main/java/com/virtualdynogarage/app/`)
- **Engine** — horizontal Canvas cross-section: crank/rod/piston motion, valve lift, stroke-coloured charge, combustion flame, spark flash at exact spark angle; Start/Stop, Kick, Quick Blip, throttle, eddy-current dyno brake, gearbox and live telemetry tiles.
- **Build** — Stock, Street/Touring and Race/Open Spec presets plus categorized metric/imperial sliders for bottom end, intake/carb, valvetrain, CDI curve, exhaust and drivetrain. A sticky numeric strip keeps displacement, compression, total timing and lash visible while scrolling. Every edit updates the live solver.
  - **Saved Builds:** name and save any working config; entries persist in `SharedPreferences` across restarts with Load/Delete. The last working config is also auto-restored on launch.
- **Dyno** — locked-RPM full-throttle sweep (HP/torque, VE/AFR), part-throttle mixture map, peak readouts and a severity-ranked diagnostic log pinching concrete bottlenecks (exhaust/intake choking, valve float, piston speed, knock, thermal load, lean/rich zones with throttle windows, stock-CDI over-rev).
- **Per-tab scroll memory:** Engine, Build and Dyno each keep their own `ScrollState` above the tab switch, so jumping between tabs returns to the exact spot being edited or inspected.

## Repository layout

```
.
├── .github/workflows/android-build.yml
├── app/
│   ├── build.gradle.kts
│   └── src/main/
│       ├── AndroidManifest.xml
│       ├── cpp/
│       │   ├── CMakeLists.txt
│       │   ├── engine_sim.h / .cpp
│       │   ├── audio_synth.h / .cpp
│       │   ├── audio_engine.h / .cpp
│       │   └── jni_bridge.cpp
│       ├── java/com/virtualdynogarage/app/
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

- Valve lash is modelled as lost motion subtracted at both ends of the cam ramp, plus lash-scaled ticking in the synth. Within 0.03–0.15 mm its power effect is intentionally small (a few tenths of a hp); out-of-spec tight lash valve hang/burn is not modelled, while loose lash (>0.06 mm) is reported in the Dyno log.
- The carburettor model is a **cable-operated piston/slide carburettor (PZ27-style), not a CV carburettor**: throttle input directly lifts the slide/needle and opens the throttle path, with no vacuum-operated slide lag. The venturi field is the narrow metering throat (~24 mm on a PZ27), not the 27 mm bore. The flow path uses an equivalent throttle-area curve rather than an exact round-slide cutaway CAD geometry.
- The gas model is a 0-D filling-and-emptying model with 1-D wave excitation: control volumes are well mixed; exhaust header length matters through volume and the audio waveguide. It is built for interactive what-if exploration and physics/audio coupling, not as a replacement for 3-D CFD or a full method-of-characteristics code.
- Octane response uses a calibrated Douaud–Eyzat induction correlation; mixture stochasticity is a Gaussian cycle-to-cycle quality factor whose variance grows toward the lean/rich limits.
- The dyno sweep is a real simulation (not a lookup table): 31–46 locked-RPM points, each warmed up and cycle-averaged, plus a 19-point part-throttle map. It runs off the UI thread.
- Street and Race presets are starting points and deliberately surface real trade-offs in diagnostics rather than hiding them.
- Oboe is fetched at CMake configure time; the first CI/local build needs network access to GitHub.

- Physics references: isentropic orifice flow, exact crank-slider kinematics, Wiebe heat release, Woschni wall heat transfer (2.28 / 6.18 piston-speed coefficients plus the combustion term), Chen-Flynn friction and Douaud-Eyzat autoignition (published constant with an explicit 2.7 calibration multiplier in `engine_sim.h`).
- Dyno points are measured on a warm engine: head and EGT temperatures are settled during the warm-up cycles. Gauges in the sweep are cycle averages.
- Carburettor: orifice flow is linear below 100 Pa and stiff (big-carb) builds use smaller substeps, so the mixture does not depend on the time step. The main jet includes the fuel-level head and the slide keeps air speed up at part throttle.
- Jetting advice: the dyno sweep trials main jets at peak-power RPM and at 3000 RPM full load, and needle clips at 60% throttle, and judges them by horsepower inside an AFR 11.8-13.5 window. It is a model estimate: confirm with a plug reading or wideband.
- Calibrated (fitted, not measured) values: main-jet discharge coefficient, knock delay multiplier, combustion efficiency against mixture.
- Known simplification: the working gas has a constant ratio of specific heats (1.4), so peak cylinder temperature and pressure are optimistic.

## License

MIT — see [LICENSE](LICENSE).
