pub mod combustion;
pub mod config;
pub mod engine;
pub mod gas;
pub mod mechanism;
pub mod motor;
pub mod powertrain;
pub mod turbo;
pub mod valvetrain;

pub use config::{CarConfig, EngineConfig, MotorConfig};
pub use motor::{Motor, MotorInputs, MotorState};
pub use engine::{
    BankView, CycleTrace, Engine, Gauges, Inputs, MicTap, TurboBankView, TurboState, ViewState,
};
pub use powertrain::{
    AxleStep, Car, DriveInputs, DriveView, Driveline, Dyno, DynoHold, GearRequest, PowerSource,
    Powertrain, Rig,
};
pub use turbo::Turbo;

/// Fixed simulation rate. The audio path resamples from this to the device rate.
pub const SIM_RATE: u32 = 48_000;
pub const DT: f64 = 1.0 / SIM_RATE as f64;

/// Wrap `x` into `[0, m)`.
pub fn wrap(x: f64, m: f64) -> f64 {
    x.rem_euclid(m)
}
