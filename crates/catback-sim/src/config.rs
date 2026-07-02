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
