use serde::{Deserialize, Serialize};

/// Declarative description of one engine. See `engines/*.ron`.
///
/// Angle convention: all cycle angles are crank degrees in `[0, 720)` where
/// 0 = firing TDC of the cylinder in question. Spark timing is given in
/// degrees *before* firing TDC.
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct EngineConfig {
    pub name: String,
    pub mechanism: MechanismConfig,
    pub crank: CrankConfig,
    pub valvetrain: ValvetrainConfig,
    pub intake: IntakeConfig,
    pub exhaust: ExhaustConfig,
    pub ignition: IgnitionConfig,
    pub fuel: FuelConfig,
    pub starter: StarterConfig,
    /// Presentation-chain settings (consumed by the app, not the sim).
    #[serde(default)]
    pub audio: AudioConfig,
}

/// How the engine is *heard*: noise mix, brightness, and the impulse
/// response it is "recorded" through. The sim itself never reads this.
#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(default)]
pub struct AudioConfig {
    /// Path to an impulse-response WAV, relative to the workspace root.
    pub impulse_response: Option<String>,
    /// IR wet mix, 0..1.
    pub convolution: f64,
    pub volume: f64,
    pub lf_noise: f64,
    pub hf_noise: f64,
    pub brightness: f64,
    /// Turbo whine level, 0..1 (chain-synthesized from shaft state,
    /// ADR-0012). NA engines leave this 0.
    pub whine: f64,
}

impl Default for AudioConfig {
    fn default() -> Self {
        Self {
            impulse_response: None,
            convolution: 0.65,
            volume: 1.0,
            lf_noise: 0.15,
            hf_noise: 0.1,
            brightness: 1.0,
            whine: 0.0,
        }
    }
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub enum MechanismConfig {
    CrankSlider(CrankSliderConfig),
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct CrankSliderConfig {
    pub bore_mm: f64,
    pub stroke_mm: f64,
    pub rod_mm: f64,
    pub compression_ratio: f64,
    pub cylinders: Vec<CylinderConfig>,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct CylinderConfig {
    /// Crank angle (deg, within the 720° cycle) at which this cylinder is at firing TDC.
    pub fire_deg: f64,
    /// Bank tilt from vertical (deg), for the cross-section view. Purely
    /// visual — the phase relationships live entirely in `fire_deg`.
    #[serde(default)]
    pub bank_deg: f64,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct CrankConfig {
    pub inertia_kgm2: f64,
    pub friction_constant_nm: f64,
    pub friction_viscous_nms: f64,
    /// Chen–Flynn-style load friction: Nm of extra crank friction per bar of
    /// peak cylinder pressure (mean across chambers, EMA'd). 0 disables.
    /// Under boost this is what makes mechanical losses grow with load.
    #[serde(default)]
    pub friction_load_nm_per_bar: f64,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct ValvetrainConfig {
    pub intake: ValveConfig,
    pub exhaust: ValveConfig,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct ValveConfig {
    pub diameter_mm: f64,
    pub max_lift_mm: f64,
    pub open_deg: f64,
    pub close_deg: f64,
    pub cd: f64,
    /// Optional flow-bench table: (lift mm, CFM at 28 inH2O). When present it
    /// defines effective flow area vs lift directly (subsuming `cd`), which
    /// captures the high-lift port plateau the geometric curtain misses.
    /// Published head data pastes in as-is.
    #[serde(default)]
    pub flow_table: Option<Vec<(f64, f64)>>,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct IntakeConfig {
    pub plenum_volume_l: f64,
    pub throttle_diameter_mm: f64,
    /// Fraction of throttle area that stays open at closed throttle (base idle screw).
    pub idle_bleed: f64,
    /// Idle air control target: a feedback valve feeds extra air when rpm sags
    /// below this, which is what lets big-overlap cams idle without stalling.
    pub idle_rpm_target: f64,
    /// Per-cylinder intake runner (plenum → valve): induction honk and ram tuning.
    pub runner: PipeConfig,
}

/// Exhaust routing. Each bank is a group of cylinders sharing a collector and
/// tailpipe — the uneven firing spacing *within* a bank is what gives a
/// crossplane V8 its rumble, so bank assignment shapes the sound directly.
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct ExhaustConfig {
    pub banks: Vec<ExhaustBankConfig>,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct ExhaustBankConfig {
    /// Cylinder indices (into `mechanism.cylinders`) feeding this bank.
    pub cylinders: Vec<usize>,
    /// Per-cylinder header tube (valve → collector): rasp and burble texture.
    pub primary: PipeConfig,
    /// Header-merge volume between the primaries and the pipe.
    pub collector_volume_l: f64,
    /// The exhaust pipe proper — its length/diameter tune the resonances.
    pub pipe: PipeConfig,
    /// Optional muffler at the end of the pipe; `None` is a straight pipe.
    #[serde(default)]
    pub muffler: Option<MufflerConfig>,
    /// Optional Turbo on this bank (ADR-0011). The turbine sits between this
    /// bank's collector and its pipe; every turbo's compressor feeds the
    /// engine's single shared Charge Volume.
    #[serde(default)]
    pub turbo: Option<TurboConfig>,
}

/// An expansion chamber plus exit tailpipe. The area mismatch reflects pulse
/// energy (reactive silencing). `absorption` is retained in the config for a
/// future non-reflective packing model; it must not be implemented as added
/// tailpipe flow resistance, which turns the outlet into a high-Q whistle.
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct MufflerConfig {
    pub volume_l: f64,
    pub absorption: f64,
    pub tailpipe: PipeConfig,
}

/// One Turbo: turbine + compressor coupled by a shaft state (ADR-0011).
/// All values are starting points to be tuned against `examples/spool.rs`.
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct TurboConfig {
    pub shaft: TurboShaftConfig,
    pub compressor: CompressorConfig,
    pub turbine: TurbineConfig,
    pub wastegate: WastegateConfig,
    /// `None` invites Surge (flutter) on lift; Vented is the loud psshh.
    #[serde(default)]
    pub bov: BovConfig,
    /// Intercooler + piping between compressor and throttle. Boost lives here.
    pub charge_volume_l: f64,
    /// 0 = no intercooling, 1 = charge cools hard toward ambient.
    pub intercooler_effectiveness: f64,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct TurboShaftConfig {
    pub inertia_kgm2: f64,
    /// Viscous bearing drag, Nm·s/rad.
    pub friction_nms: f64,
    pub rpm_max: f64,
}

/// Analytic compressor map: capable pressure ratio rises with shaft speed²
/// and the flow relaxes toward conductance × (capable − actual head).
/// Deliberately not digitized turbo data (no badges).
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct CompressorConfig {
    /// Pressure ratio the map tops out at, at rpm_max and zero flow.
    pub pr_max: f64,
    /// Flow at rpm_max into an ambient-pressure receiver, kg/s.
    pub flow_max_kgs: f64,
    pub efficiency: f64,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct TurbineConfig {
    pub area_mm2: f64,
    pub efficiency: f64,
}

/// Bypass around the turbine, servoed to hold the boost target.
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct WastegateConfig {
    /// Gauge pressure in the Charge Volume the gate holds, kPa.
    pub boost_target_kpa: f64,
    pub area_mm2: f64,
}

/// Blow-Off Valve on the Charge Volume. Gas-path-wise Vented and Recirc are
/// identical (the compressor inlet IS ambient in this network); they differ
/// in the chain: Recirc suppresses the vent voice (quiet, like real
/// economy-car recirc valves).
#[derive(Clone, Debug, Default, Serialize, Deserialize)]
pub enum BovConfig {
    #[default]
    None,
    Vented(BovValveConfig),
    Recirc(BovValveConfig),
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct BovValveConfig {
    /// Opens when (charge − plenum) differential exceeds this, kPa.
    pub threshold_kpa: f64,
    pub area_mm2: f64,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct PipeConfig {
    pub length_m: f64,
    pub diameter_mm: f64,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct IgnitionConfig {
    pub timing_deg_btdc: f64,
    pub burn_duration_deg: f64,
    pub rev_limit_rpm: f64,
    /// Spark-cut hold after touching the rev limit, seconds. The dwell —
    /// sparks stay off even as rpm falls back — is the limiter's bounce-bark
    /// texture (engine-sim ships 0.5 s; that reads slow, we default 0.1).
    #[serde(default = "default_limiter_hold")]
    pub limiter_hold_s: f64,
    /// Optional advance curve: (rpm, deg BTDC), linear interpolation with
    /// clamped ends. Overrides `timing_deg_btdc` when present — idle retard
    /// and mid-range advance are what fixed spark timing can't express.
    #[serde(default)]
    pub timing_curve: Option<Vec<(f64, f64)>>,
}

fn default_limiter_hold() -> f64 {
    0.10
}

/// Charge is treated as premixed at stoichiometry set by `afr`; energy released
/// per kg of fresh charge is `lhv / (1 + afr) * combustion_efficiency`.
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct FuelConfig {
    pub afr: f64,
    pub lhv_mj_per_kg: f64,
    pub combustion_efficiency: f64,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct StarterConfig {
    pub torque_nm: f64,
    pub max_rpm: f64,
}

impl EngineConfig {
    pub fn from_ron_str(s: &str) -> Result<Self, String> {
        ron::from_str(s).map_err(|e| e.to_string())
    }

    pub fn load(path: &std::path::Path) -> Result<Self, String> {
        let s = std::fs::read_to_string(path).map_err(|e| e.to_string())?;
        Self::from_ron_str(&s)
    }
}

/// Declarative description of one car — the vehicle an engine mounts in.
/// Cars and engines compose by reference, never by embedding (ADR-0009):
/// `engine` is a path to an Engine Config, workspace-root-relative (falling
/// back to resolution beside the car file's parent, like IR paths).
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct CarConfig {
    pub name: String,
    pub engine: String,
    pub mass_kg: f64,
    pub wheel_radius_m: f64,
    /// Aerodynamic drag area Cd·A, m².
    pub drag_cda_m2: f64,
    pub rolling_coeff: f64,
    /// Total braking force at full pedal, N.
    pub brake_force_n: f64,
    pub gearbox: GearboxConfig,
    pub clutch: ClutchConfig,
    pub driveline: DrivelineConfig,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct GearboxConfig {
    /// Forward ratios, 1st → top.
    pub ratios: Vec<f64>,
    pub final_drive: f64,
    /// Clutch disc + input shaft inertia, kg·m². Small by design: locking
    /// the clutch only merges the crank with this, not the whole car —
    /// that's what keeps the stick-slip transition benign (ADR-0008).
    pub input_inertia_kgm2: f64,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct ClutchConfig {
    /// Torque the clutch transmits fully engaged, Nm.
    pub capacity_nm: f64,
    /// Engagement below which a gear change is accepted (clutch-gated shift).
    pub engage_gate: f64,
}

/// Lumped torsional compliance between the gearbox and the car's reflected
/// mass (clutch-hub springs + halfshaft wind-up), expressed at the wheel.
/// This is where launch bucking and shift shunt come from (ADR-0008).
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct DrivelineConfig {
    pub stiffness_nm_per_rad: f64,
    pub damping_nms_per_rad: f64,
}

impl CarConfig {
    pub fn from_ron_str(s: &str) -> Result<Self, String> {
        ron::from_str(s).map_err(|e| e.to_string())
    }

    pub fn load(path: &std::path::Path) -> Result<Self, String> {
        let s = std::fs::read_to_string(path).map_err(|e| e.to_string())?;
        Self::from_ron_str(&s)
    }
}
