// VirtualDynoGarage — deterministic C++20 engine thermodynamics solver.
// All engine calculations are performed in double precision. No allocation happens
// on the real-time stepping path.
#pragma once

#include <array>
#include <cstdint>
#include <string>
#include <vector>

namespace xrm {

inline constexpr double kPi = 3.14159265358979323846;
inline constexpr double kGamma = 1.4;
inline constexpr double kCv = 717.5;       // J/(kg K)
inline constexpr double kCp = 1004.5;      // J/(kg K)
inline constexpr double kGasR = 287.0;     // J/(kg K)
inline constexpr double kLhv = 43.0e6;     // J/kg, gasoline lower heating value
inline constexpr double kStoich = 14.7;    // gasoline stoichiometric AFR
inline constexpr double kPAmb = 101325.0;  // Pa
inline constexpr double kTAmb = 298.15;    // K
inline constexpr double kRhoAmb = kPAmb / (kGasR * kTAmb);
inline constexpr double kRhoFuel = 740.0;  // kg/m3
inline constexpr double kTFuel = 310.0;    // K, carburetted fuel charge temperature

// Cam lobe: lift fraction = 0.5(1-cos x) + kCamHarmonic*sin^2 x, x = 0..2pi.
// The peak is exactly 1.0 at the nose for any kCamHarmonic <= 0.25.
inline constexpr double kCamHarmonic = 0.20;
// Polytropic index of the unburned charge (real mixtures: about 1.30-1.35).
inline constexpr double kUnburnedPolytropic = 1.32;

// Below this pressure difference orifice flow is linear. The square-root law has an
// infinite slope at zero, which made the explicit solver oscillate every step and
// the venturi turn that noise into extra fuel (very rich at low RPM, high load).
// Main-jet discharge coefficient, set so the stock #90 jet runs near AFR 13 wide open.
inline constexpr double kMainJetCd = 0.88;
// Fuel level sits below the main nozzle: rho*g*h must be overcome before it flows.
inline constexpr double kFuelHeadM = 0.004;
inline constexpr double kOrificeLinearDpPa = 100.0;
inline constexpr int kMaxSubsteps = 12;

// Multiplier on the published Douaud-Eyzat delay. The correlation comes from CFR
// test engines and over-predicts knock here; 2.7 keeps the stock build
// (CR 9.1, 95 RON) clear while CR 13 on 91 RON with advanced spark still knocks.
inline constexpr double kKnockDelayCalibration = 2.7;

inline constexpr double kSimulationStepSeconds = 25.0e-6;  // 40 kHz RK4
inline constexpr int kDynoStride = 20;
inline constexpr int kMaxDynoPoints = 96;
inline constexpr int kSnapshotFields = 57;

// -----------------------------------------------------------------------------
// User-configurable build / drivetrain description.
// Units are carried in every identifier. Values are clamped by sanitize().
// -----------------------------------------------------------------------------
struct EngineConfig {
    // Bottom end
    double boreMm = 54.0;
    double strokeMm = 55.5;
    double rodLengthMm = 100.0;
    double compressionRatio = 9.1;
    double flywheelInertiaKgM2 = 0.0060;

    // Intake, air filter, carburettor
    double intakeRunnerDiaMm = 24.0;
    double intakeRunnerLengthMm = 120.0;
    int filterType = 0;  // 0 Stock Airbox, 1 Cone Filter, 2 Open Velocity Stack
    double venturiMm = 18.0;
    double mainJetMm = 0.90;
    double pilotJetMm = 0.35;
    int needleClip = 3;          // 1 (lean) .. 5 (rich)
    double fuelOctaneRon = 95.0;

    // Valvetrain
    double camLiftIntakeMm = 6.0;
    double camLiftExhaustMm = 5.5;
    double camDurationDeg = 220.0;
    double camLsaDeg = 105.0;
    double intakeValveMm = 25.0;
    double exhaustValveMm = 21.5;
    double intakeLashMm = 0.04;
    double exhaustLashMm = 0.04;
    double valveSpringRateNPerMm = 28.0;
    double valveSpringPreloadN = 170.0;

    // Ignition / CDI
    int cdiType = 0;  // 0 Stock restricted, 1 Uncapped Racing
    double baseTimingDeg = 10.0;
    double advanceLowDeg = 4.0;    // curve add at low RPM; total = base + curve
    double advanceMidDeg = 18.0;
    double advanceHighDeg = 22.0;
    double advanceMidRpm = 4500.0;
    double advanceHighRpm = 8000.0;

    // Exhaust
    double headerIdMm = 25.0;
    double headerLengthMm = 450.0;
    int exhaustType = 0;  // 0 Stock Quiet, 1 28 mm dB Killer, 2 Open Pipe

    // Drivetrain / external load
    double primaryRatio = 4.059;
    double gear1 = 4.059;
    double gear2 = 2.833;
    double gear3 = 1.706;
    double gear4 = 0.958;
    double frontSprocket = 14.0;
    double rearSprocket = 36.0;
    double totalMassKg = 151.0;
    double rollingResistance = 0.018;
    double roadGradePercent = 0.0;
    double dragCdA = 0.55;
    double dynoMaxBrakeTorqueNm = 110.0;

    static EngineConfig preset(int index);
    static EngineConfig sanitize(EngineConfig c);
    double gearRatio(int gear) const;  // 0 = neutral, 1..4
    double overallRatio(int gear) const;
};

// -----------------------------------------------------------------------------
// Flat telemetry snapshot (mapped 1:1 to the JNI double[] contract).
// -----------------------------------------------------------------------------
enum SnapField : int {
    S_TIME = 0,
    S_RPM,
    S_OMEGA,
    S_CYCLE_ANGLE_RAD,
    S_CRANK_DEG,
    S_THROTTLE,
    S_DYNO_LOAD,
    S_GEAR,
    S_FLAGS,
    S_PISTON_POS_MM,
    S_PISTON_VEL_MPS,
    S_PISTON_ACCEL_MPS2,
    S_ROD_ANGLE_RAD,
    S_MEAN_PISTON_SPEED_MPS,
    S_INTAKE_VALVE_LIFT_MM,
    S_EXHAUST_VALVE_LIFT_MM,
    S_INTAKE_CAM_MM,
    S_EXHAUST_CAM_MM,
    S_INTAKE_VALVE_VEL_MPS,
    S_EXHAUST_VALVE_VEL_MPS,
    S_SPARK_ADVANCE_DEG,
    S_BURN_FRACTION,
    S_CYL_VOLUME_CC,
    S_CYL_PRESSURE_BAR,
    S_CYL_TEMP_K,
    S_INTAKE_PRESSURE_BAR,
    S_INTAKE_TEMP_K,
    S_EXHAUST_PRESSURE_BAR,
    S_EXHAUST_TEMP_K,
    S_AIRBOX_PRESSURE_BAR,
    S_CHT_C,
    S_EGT_C,
    S_VE,
    S_AFR,
    S_LAMBDA,
    S_TORQUE_NM,
    S_POWER_HP,
    S_WHEEL_SPEED_KPH,
    S_AIRFLOW_GPS,
    S_FUELFLOW_GPS,
    S_RESIDUAL_FRACTION,
    S_KNOCK_INTEGRAL,
    S_KNOCK_MARGIN_DEG,
    S_INTAKE_MACH_INDEX,
    S_EXHAUST_BACKPRESSURE_BAR,
    S_EXHAUST_CHOKED_FRAC,
    S_INTAKE_CHOKED_FRAC,
    S_VALVE_FLOAT_SEVERITY,
    S_MISFIRE_COUNT,
    S_LIMITER_RPM,
    S_FLOAT_RPM_INTAKE,
    S_FLOAT_RPM_EXHAUST,
    S_AFTERFIRE_TOTAL,
    S_BMEP_BAR,
    S_FRICTION_TORQUE_NM,
    S_WHEEL_TORQUE_NM,
    S_CHT_STEADY_C,
};

enum SnapFlag : uint32_t {
    F_RUNNING = 1u << 0,
    F_STARTER = 1u << 1,
    F_LIMITER = 1u << 2,
    F_FLOAT_INTAKE = 1u << 3,
    F_FLOAT_EXHAUST = 1u << 4,
    F_KNOCK = 1u << 5,
    F_MISFIRE = 1u << 6,
    F_AFTERFIRE = 1u << 7,
    F_KICK = 1u << 8,
    F_CYCLE_VALID = 1u << 9,
    F_IGNITION = 1u << 10,
};

// Dyno sweep point layout (kDynoStride doubles per point).
enum DynoField : int {
    D_RPM = 0,
    D_TORQUE_NM,
    D_POWER_HP,
    D_VE,
    D_AFR,
    D_CHT_C,
    D_EGT_C,
    D_KNOCK_MARGIN_DEG,
    D_KNOCK_INTEGRAL_MAX,
    D_MAP_KPA,
    D_EXHAUST_BACKPRESSURE_BAR,
    D_EXHAUST_CHOKED_FRAC,
    D_INTAKE_CHOKED_FRAC,
    D_VALVE_FLOAT_SEVERITY,
    D_MISFIRE_RATE,
    D_SPARK_ADVANCE_DEG,
    D_MEAN_PISTON_SPEED_MPS,
    D_COV_IMEP,
    D_AIRBOX_VACUUM_KPA,
    D_INTAKE_MACH_INDEX,
};

enum DiagSeverity : int { DIAG_INFO = 0, DIAG_OK = 1, DIAG_WARN = 2, DIAG_CRIT = 3 };

struct Diagnostic {
    int severity = DIAG_INFO;
    std::string message;
};

struct DynoSweepResult {
    std::vector<std::array<double, kDynoStride>> points;
    std::vector<Diagnostic> diagnostics;
};

// -----------------------------------------------------------------------------
// Audio excitation frame: pushed at 40 kHz by the physics thread into a
// lock-free SPSC ring consumed by the Oboe callback. POD, no pointers.
// -----------------------------------------------------------------------------
enum AudioFlag : uint32_t {
    A_RUNNING = 1u << 0,
    A_STARTER = 1u << 1,
    A_KICK = 1u << 2,
    A_MISFIRE = 1u << 3,
    A_AFTERFIRE = 1u << 4,
    A_LIMITER_CUT = 1u << 5,
    A_KNOCK = 1u << 6,
    A_TICK_INTAKE = 1u << 7,
    A_TICK_EXHAUST = 1u << 8,
    A_COMBUSTION = 1u << 9,
    A_LIMITER_ACTIVE = 1u << 10,
};

struct ExcitationFrame {
    float rpm = 0.0f;
    float cycleAngleRad = 0.0f;
    float throttle = 0.0f;
    float cylPressurePa = 0.0f;
    float cylTempK = 0.0f;
    float exhPressurePa = 0.0f;
    float exhTempK = 0.0f;
    float intakePressurePa = 0.0f;
    float intakeLiftMm = 0.0f;
    float exhaustLiftMm = 0.0f;
    float airflowKgS = 0.0f;
    float fuelFlowKgS = 0.0f;
    float venturiMm = 18.0f;
    float headerLengthMm = 450.0f;
    float lashIntakeMm = 0.05f;
    float lashExhaustMm = 0.10f;
    float springRateNPerMm = 28.0f;
    float compressionRatio = 9.0f;
    float burnFraction = 0.0f;
    float knockIntegral = 0.0f;
    uint32_t flags = 0;
    int32_t exhaustType = 0;
    int32_t cdiType = 0;
};

// Snapshot exposed to JNI/Kotlin. Filled by telemetry().
struct Telemetry {
    std::array<double, kSnapshotFields> v{};
};

class EngineSim {
public:
    EngineSim();
    explicit EngineSim(const EngineConfig& cfg, uint64_t seed = 0x9E3779B97F4A7C15ULL);

    void reset(const EngineConfig& cfg, uint64_t seed);
    void setConfig(const EngineConfig& cfg);
    const EngineConfig& config() const { return cfg_; }

    void setControls(double throttle, double dynoLoad, int gear, bool running);
    void requestKick();
    void setSpeedLock(bool enabled, double rpm);

    // Advance the solver by exactly dt seconds using classic RK4.
    void step(double dt);
    void stepFixed() { step(kSimulationStepSeconds); }

    Telemetry telemetry() const;
    // Builds the next audio excitation frame and clears one-shot event flags.
    ExcitationFrame takeExcitationFrame();
    double time() const { return simTime_; }
    uint64_t completedCycles() const { return completedCycles_; }

    // Averages over the last completed cycle (pressure gauges, float peak).
    double lastCycleMapPa() const { return lastCycle_.mapPa; }
    double lastCycleAirboxPa() const { return lastCycle_.airboxPa; }
    double lastCycleFloatSeverity() const { return lastCycle_.valveFloatSeverity; }
    // Moves head and EGT-probe temperatures toward their steady values for the
    // last cycle, so that a short dyno point represents a warm engine.
    void settleThermals(double relax);
    void preheat(double chtK, double egtK);

    // Offline full-throttle sweep + part-throttle diagnostic map.
    static DynoSweepResult runDynoSweep(const EngineConfig& cfg);

    // Theoretical valve float speed (nose acceleration vs spring force), RPM.
    static double theoreticalFloatRpm(const EngineConfig& cfg, bool intake);

    // Useful public diagnostics helpers.
    double lastCycleTorqueNm() const { return lastCycle_.valid ? lastCycle_.torqueNm : 0.0; }
    double lastCyclePowerHp() const { return lastCycle_.valid ? lastCycle_.powerHp : 0.0; }

private:
    static constexpr int N_STATE = 25;
    // State layout: four control volumes x {m, U, m_air, m_fuel}, then valve and
    // crank/thermal states.
    static constexpr int AIR_M = 0, AIR_U = 1, AIR_AIR = 2, AIR_FUEL = 3;
    static constexpr int INT_M = 4, INT_U = 5, INT_AIR = 6, INT_FUEL = 7;
    static constexpr int CYL_M = 8, CYL_U = 9, CYL_AIR = 10, CYL_FUEL = 11;
    static constexpr int EXH_M = 12, EXH_U = 13, EXH_AIR = 14, EXH_FUEL = 15;
    static constexpr int VIN_L = 16, VIN_V = 17, VEX_L = 18, VEX_V = 19;
    static constexpr int OMEGA = 20, THETA = 21, CHT = 22, EGT = 23, KNOCK = 24;

    struct Derived {
        // geometry
        double bore = 0, stroke = 0, rod = 0, crankRadius = 0, pistonArea = 0;
        double displacement = 0, clearanceVolume = 0;
        double intakeVolume = 0, headerVolume = 0, airboxVolume = 0;
        double intakeRunnerArea = 0, headerArea = 0, headerLengthM = 0.45;
        double filterEffA = 0, venturiArea = 0, venturiEffA = 0, exhaustEffA = 0;
        double idleBypassEffA = 0;
        double intakeValveDia = 0, exhaustValveDia = 0;
        double intakePortArea = 0, exhaustPortArea = 0;
        double intakeLift = 0, exhaustLift = 0;
        double intakeDurRad = 0, exhaustDurRad = 0;
        double intakeCenter = 0, exhaustCenter = 0;
        double lsaRad = 0, ivcCycleAngle = 0;
        double intakeLash = 0, exhaustLash = 0;
        double springK = 0, springPreload = 0;
        double valveMassIn = 0.04, valveMassEx = 0.045;
        double cdiLimiterRpm = 9000.0;
        double cdiAdvanceScale = 1.0;
        int substeps = 1;  // >1 for large carburettors / small pipes (stiff flow)
        double chtCap = 2400.0;  // J/K, finned head + oil thermal mass
        double exhaustPipeArea = 0, exhaustPipePerimeter = 0;
        double overall[5] = {0, 0, 0, 0, 0};
        double reflectedInertia[5] = {0, 0, 0, 0, 0};
    };

    struct FlowState {
        double p[4] = {kPAmb, kPAmb, kPAmb, kPAmb};
        double T[4] = {kTAmb, kTAmb, kTAmb, kTAmb};
        double cylVol = 0;
        double airFilter = 0, path = 0, bypass = 0, intakeValve = 0, exhaustValve = 0, exhaustOut = 0;
        double fuelMain = 0, fuelPilot = 0;
        bool filterChoked = false, pathChoked = false, exhaustChoked = false, intakeValveChoked = false;
        double intakeVelocity = 0, exhaustVelocity = 0;
    };

    struct CycleStats {
        bool valid = false;
        double torqueNm = 0, powerHp = 0, ve = 0, afr = 0, lambda = 0;
        double imepBar = 0, bmepBar = 0, knockIntegralMax = 0, residualFraction = 0;
        double exhaustBackpressureBar = 0, exhaustChokedFrac = 0, intakeChokedFrac = 0;
        double misfireCount = 0, valveFloatSeverity = 0, afterfireCount = 0;
        double airMassKg = 0, fuelMassKg = 0, durationS = 0;
        double heatToChtW = 0;
        double mapPa = kPAmb, airboxPa = kPAmb, exhGasTempK = kTAmb;
    };

    struct CombustionState {
        bool active = false;
        bool misfired = false;
        bool stochasticMisfire = false;
        double sparkTheta = 0;
        double burnAirTotal = 0;
        double burnFuelTotal = 0;
        double qTotal = 0;
        double delayRad = 0;
        double burnDurRad = 0;
        double wiebeM = 2.0;
        double quality = 1.0;
        double flameFactor = 0.0;
        double lambda = 1.0;
    };

    // Configuration and derived data
    EngineConfig cfg_{};
    Derived d_{};

    // Integrator state
    std::array<double, N_STATE> y_{};
    std::array<double, N_STATE> k1_{}, k2_{}, k3_{}, k4_{}, tmp_{};

    // Controls
    double throttle_ = 0.0;
    double dynoLoad_ = 0.0;
    int gear_ = 0;
    bool running_ = false;
    bool starterEngaged_ = false;
    bool kickActive_ = false;
    double kickTimer_ = 0.0;
    bool speedLocked_ = false;
    double lockOmega_ = 0.0;
    bool limiterActive_ = false;
    double idleValvePos_ = 0.65;   // 0..1 idle air control valve opening
    double idleIntegral_ = 0.55;   // PI integrator
    double idleTargetRpm_ = 1500.0;

    // Event scheduling
    int64_t lastSparkCycle_ = -1;
    double lastIvcAbs_ = -1.0;
    bool accStarted_ = false;
    bool afterIvc_ = false;
    double ivcP_ = kPAmb, ivcT_ = kTAmb, ivcChargeCool_ = 1.0;
    double ivcAir_ = 0.0, ivcFuel_ = 0.0, ivcResidual_ = 0.0;
    double afterfireCooldown_ = 0.0;
    double simTime_ = 0.0;
    uint64_t stepCount_ = 0;
    uint64_t rngState_ = 0x9E3779B97F4A7C15ULL;

    // Per-cycle parameters
    CombustionState comb_{};
    double prevTheta_ = 0.0;
    double maxKnockThisCycle_ = 0.0;
    bool knockAnnounced_ = false;
    bool afterfireRecent_ = false;

    // Cycle accumulators (spark-to-spark)
    double accWork_ = 0.0, accFricWork_ = 0.0, accTime_ = 0.0;
    double accAir_ = 0.0, accFuelIn_ = 0.0;
    double accExhGaugeInt_ = 0.0, accExhChokedTime_ = 0.0, accIntakeChokedTime_ = 0.0;
    double accPeakPressure_ = 0.0, accKnockMax_ = 0.0, accFloatSeverity_ = 0.0;
    double accMisfires_ = 0.0, accAfterfires_ = 0.0, accResidual_ = 0.0;
    double accHeatToCht_ = 0.0;
    double accMapInt_ = 0.0, accAirboxInt_ = 0.0, accExhTempInt_ = 0.0;
    double lastGasTorque_ = 0.0, lastFricTorque_ = 0.0;
    CycleStats lastCycle_{};
    uint64_t completedCycles_ = 0;

    // Valve/event edge detection and excitation events
    double prevLiftIn_ = 0.0, prevLiftEx_ = 0.0;
    uint32_t eventFlags_ = 0;
    bool misfireLastCycle_ = false;
    uint64_t afterfireTotal_ = 0;

    // Derived helpers
    void derive();
    void resetState();
    void applyFuelAndSparkState() {}

    // RK4 plumbing
    void deriv(const double* y, double* dy) const;
    void flowsFromState(const double* y, FlowState& f) const;
    double advanceRadAt(double omega) const;
    double frictionTorqueAt(double omega, double peakPressurePa) const;
    double coolingConductanceWPerK(double omega) const;
    double gasTorqueAt(const double* y) const;
    double woschniCoeff(double theta, double omega, double pCyl, double tCyl) const;
    double alphaAt(const double* y) const;
    double omegaDerivAt(const double* y) const;
    double loadTorqueAndInertia(double omega, double& tLoad, double& inertia) const;
    void resetCycleAccumulators();
    void closeCycle(double omega);
    void beginCombustion(double sparkTargetTheta);
    void accumulateStep(std::array<double, N_STATE>& before, double thetaBefore,
                        double dt, double gasT0, double fricT0);
    void checkAfterfire();

    // Cam profile at crank angle theta (absolute unwrapped)
    void camCommand(double theta, double omega, double alpha, bool intake,
                    double& y, double& dy, double& d2y) const;
    void valveDerivs(bool intake, double l, double v, double y, double dy, double d2y,
                     double omega, double alpha, double pCyl, double pPort,
                     double& dl, double& dv) const;
    double valveFlowArea(double valveDia, double portArea, double lift) const;

    // Kinematics
    double cylinderVolumeAt(double theta) const;
    double dVdThetaAt(double theta) const;
    double d2VdTheta2At(double theta) const;
    double pistonPosAt(double theta) const;
    double telemetryBurnFraction() const;
    void kinematicsAt(double theta, double omega, double alpha, double& pos, double& vel,
                      double& acc, double& rodAngle) const;

    // Random numbers (fast xorshift64*, deterministic for a given seed)
    double nextUniform();
    double nextNormal();

    // Excitation helpers
    void setEvent(uint32_t flag) { eventFlags_ |= flag; }
};

}  // namespace xrm
