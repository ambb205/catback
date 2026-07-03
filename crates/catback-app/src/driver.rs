//! The virtual foot: turns binary keys into pedal travel and layers the
//! driving Assists on top. Assists only ever operate the same DriveInputs a
//! human would — they never touch the Powertrain's physics directly, so the
//! sim can't tell an assisted launch from a talented left foot.

use catback_sim::{GearRequest, Powertrain};

/// Pedal travel rates, fraction per second.
const CLUTCH_PRESS_RATE: f64 = 12.0;
const CLUTCH_RELEASE_RATE: f64 = 3.0;
const SHIFT_CLOSE_RATE: f64 = 6.0;
const BRAKE_RATE: f64 = 8.0;
/// Auto-clutch launch: engagement ramps over this rpm window.
const LAUNCH_RPM0: f64 = 1100.0;
const LAUNCH_RPM_SPAN: f64 = 1600.0;
const LAUNCH_ENGAGE_RATE: f64 = 2.5;
/// Stall-guard thresholds (latching).
const STALL_RPM: f64 = 550.0;
const STALL_CLEAR_RPM: f64 = 950.0;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct AssistToggles {
    /// Throttle alone slips the clutch out from a standstill.
    pub launch: bool,
    /// Auto-declutch when rpm collapses toward a stall.
    pub stall_guard: bool,
    /// Shift keys work the clutch through the shift.
    pub shift_clutch: bool,
    /// Rev-match blip while the clutch is open on a downshift.
    pub blip: bool,
}

impl Default for AssistToggles {
    fn default() -> Self {
        Self {
            launch: true,
            stall_guard: true,
            shift_clutch: true,
            blip: true,
        }
    }
}

/// Raw driver intent from the UI: key states and the ramped throttle pedal.
#[derive(Clone, Copy, Debug, Default)]
pub struct Intent {
    pub throttle: f64,
    /// Held = clutch pedal to the floor.
    pub clutch_key: bool,
    /// Held = brake pedal down.
    pub brake_key: bool,
}

enum ShiftPhase {
    Open,
    Close,
}

struct AssistedShift {
    req: GearRequest,
    phase: ShiftPhase,
}

pub struct Driver {
    pub assists: AssistToggles,
    pub intent: Intent,
    /// Clutch engagement position 0..1 (1 = fully engaged).
    clutch: f64,
    brake: f64,
    shift: Option<AssistedShift>,
    stall_hold: bool,
}

impl Default for Driver {
    fn default() -> Self {
        Self {
            assists: AssistToggles::default(),
            intent: Intent::default(),
            clutch: 1.0,
            brake: 0.0,
            shift: None,
            stall_hold: false,
        }
    }
}

impl Driver {
    /// A gear request from the UI. With the shift-clutch Assist on (and the
    /// pedal not already down) the driver works the clutch itself; otherwise
    /// the request goes straight to the gearbox and lives or dies by the
    /// clutch gate like any manual shift.
    pub fn request_gear(&mut self, pt: &mut Powertrain, req: GearRequest) {
        let Some(car) = pt.car_mut() else { return };
        if self.assists.shift_clutch && !self.intent.clutch_key && self.clutch > 0.2 {
            self.shift = Some(AssistedShift {
                req,
                phase: ShiftPhase::Open,
            });
        } else {
            car.request_gear(req);
        }
    }

    /// Move the pedals one tick and write them into the sim inputs.
    pub fn apply(&mut self, pt: &mut Powertrain, dt: f64) {
        // One-pedal EVs: the accelerator goes straight through (the map
        // lives in the Motor — drive-unit firmware, not the foot). No
        // clutch, no shifts, no stall to guard; the brake pedal still
        // slews like a foot.
        if pt.source.as_motor().is_some() {
            pt.source.set_pedal(self.intent.throttle);
            let brake_target = if self.intent.brake_key { 1.0 } else { 0.0 };
            self.brake += (brake_target - self.brake).clamp(-BRAKE_RATE * dt, BRAKE_RATE * dt);
            if let Some(car) = pt.car_mut() {
                car.inputs.brake = self.brake;
            }
            return;
        }
        pt.source.set_pedal(self.intent.throttle);
        let rpm = pt.source.rpm();
        let Some(view) = pt.car().map(|c| c.view()) else {
            return;
        };

        // Where is the foot going? 1 = engaged unless something says otherwise.
        let mut target: f64 = if self.intent.clutch_key { 0.0 } else { 1.0 };
        let mut release_rate = CLUTCH_RELEASE_RATE;
        let mut throttle = self.intent.throttle;

        // Assisted shift state machine.
        match &mut self.shift {
            Some(s) => {
                match s.phase {
                    ShiftPhase::Open => {
                        target = 0.0;
                        throttle = 0.0;
                        if self.clutch <= 0.05 {
                            if let Some(car) = pt.car_mut() {
                                car.request_gear(s.req);
                            }
                            s.phase = ShiftPhase::Close;
                        }
                    }
                    ShiftPhase::Close => {
                        target = 1.0;
                        release_rate = SHIFT_CLOSE_RATE;
                        if self.clutch >= 1.0 {
                            self.shift = None;
                        }
                    }
                }
                // The pedal key overrides an assisted shift mid-flight.
                if self.intent.clutch_key {
                    self.shift = None;
                    target = 0.0;
                }
            }
            None => {
                // Auto-clutch launch: from (near) standstill in gear, feed the
                // clutch as rpm comes up instead of demanding a third pedal.
                if self.assists.launch
                    && !self.intent.clutch_key
                    && view.gear.is_some()
                    && view.speed_kmh < 15.0
                {
                    target = target.min(((rpm - LAUNCH_RPM0) / LAUNCH_RPM_SPAN).clamp(0.0, 1.0));
                    release_rate = LAUNCH_ENGAGE_RATE;
                }
            }
        }

        // Stall-guard: latching auto-declutch when rpm collapses in gear.
        if self.assists.stall_guard && view.gear.is_some() {
            if rpm < STALL_RPM && self.clutch > 0.05 {
                self.stall_hold = true;
            }
            if self.stall_hold {
                if rpm > STALL_CLEAR_RPM || view.gear.is_none() {
                    self.stall_hold = false;
                } else {
                    target = 0.0;
                }
            }
        } else {
            self.stall_hold = false;
        }

        // Rev-match blip: clutch open on a downshift, shaft spinning faster
        // than the crank — heel-toe for free.
        if self.assists.blip
            && view.gear.is_some()
            && self.clutch < 0.5
            && view.shaft_rpm > rpm + 300.0
        {
            throttle = throttle.max(0.5);
        }

        // Slew the pedals.
        let rate = if target < self.clutch {
            CLUTCH_PRESS_RATE
        } else {
            release_rate
        };
        self.clutch += (target - self.clutch).clamp(-rate * dt, rate * dt);
        let brake_target = if self.intent.brake_key { 1.0 } else { 0.0 };
        self.brake += (brake_target - self.brake).clamp(-BRAKE_RATE * dt, BRAKE_RATE * dt);

        pt.source.set_pedal(throttle);
        if let Some(car) = pt.car_mut() {
            car.inputs.clutch = self.clutch;
            car.inputs.brake = self.brake;
        }
    }
}
