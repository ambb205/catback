//! The Turbo: turbine + compressor flow elements coupled by a shaft state
//! (ADR-0011). One Turbo attaches per Exhaust Bank; every turbo's compressor
//! feeds the engine's single shared Charge Volume. Lag, boost torque, and
//! Surge (flutter) are emergent; nothing here scripts a sound.

use crate::config::{BovConfig, TurboConfig};
use crate::gas::{self, Volume, CP, GAMMA, P_ATM};
use std::f64::consts::TAU;

/// Discharge coefficient for turbine/wastegate/BOV orifices.
const CD: f64 = 0.8;
/// Compressor duct gas inertance as a relaxation time (s). Together with the
/// Charge Volume compliance this sets the surge (flutter) rate.
const COMP_TAU: f64 = 0.003;
/// Deep-surge hysteresis: past the surge line the map cannot hold its head —
/// capability collapses to SURGE_COLLAPSE of it (gauge) until backflow has
/// relieved the charge below the SURGE_REARM fraction. A linear conductance
/// map alone is overdamped and cannot limit-cycle; this collapse is the
/// spec's sanctioned relaxation-oscillation surge model (the gas dynamics
/// still set the rate). The surge line sits at SURGE_LINE_FRAC of the
/// zero-flow head: it must be BELOW the head the pump-up phase asymptotes
/// toward, or the cycle can never re-trigger (found by the flutter test).
const SURGE_COLLAPSE: f64 = 0.3;
const SURGE_REARM: f64 = 0.85;
const SURGE_LINE_FRAC: f64 = 0.95;
const SURGE_FLOW_FRAC: f64 = 0.1;
/// Torque = power / max(ω, this fraction of ω_max): a stalled turbine has
/// large but finite torque (blade impulse); bare P/ω would spool the shaft
/// instantly from rest.
const TORQUE_OMEGA_FLOOR_FRAC: f64 = 0.25;
/// Wastegate proportional band (fraction of boost target) and slew (1/s).
const WG_PBAND: f64 = 0.15;
const WG_SLEW: f64 = 10.0;
/// BOV proportional band (fraction of threshold) and slew (1/s) — spring
/// valves move in milliseconds.
const BOV_PBAND: f64 = 0.5;
const BOV_SLEW: f64 = 40.0;
/// Hard overspeed clamp headroom; hitting it in a harness is a failure
/// (the wastegate must prevent it).
const OVERSPEED: f64 = 1.05;
/// The whine key's flow normalization, as a fraction of flow_max. flow_max
/// carries ~3x headroom over what an engine ever consumes (map-droop
/// tuning), so raw flow/flow_max plateaus near 0.3 and load² crushed the
/// whine ~50 dB below audibility for every engine (found by ear at the
/// turbo-phase gate). An engine at full boost pulls ~a third of flow_max;
/// that operating point should read as load ≈ 1.
const LOAD_FLOW_FRAC: f64 = 0.35;

pub struct Turbo {
    // Shaft.
    omega: f64,
    inertia: f64,
    friction: f64,
    omega_max: f64,
    // Compressor map.
    pr_max: f64,
    flow_max: f64,
    eff_c: f64,
    // Turbine.
    turbine_area: f64,
    eff_t: f64,
    /// Small downpipe-entry volume between turbine and the bank pipe.
    pub outlet: Volume,
    // Wastegate.
    boost_target: f64, // Pa gauge
    wg_area: f64,
    wg: f64,
    // BOV.
    bov: BovConfig,
    bov_open: f64,
    /// Deep-surge latch (see SURGE_COLLAPSE).
    surging: bool,
    // Telemetry, read by Engine for gauges/audio/view.
    pub compressor_flow: f64,
    pub vent_flow: f64,
    pub w_turbine: f64,
}

impl Turbo {
    pub fn from_config(cfg: &TurboConfig) -> Result<Self, String> {
        for (what, v) in [
            ("turbo shaft inertia_kgm2", cfg.shaft.inertia_kgm2),
            ("turbo shaft rpm_max", cfg.shaft.rpm_max),
            ("compressor pr_max - 1", cfg.compressor.pr_max - 1.0),
            ("compressor flow_max_kgs", cfg.compressor.flow_max_kgs),
            ("compressor efficiency", cfg.compressor.efficiency),
            ("turbine area_mm2", cfg.turbine.area_mm2),
            ("turbine efficiency", cfg.turbine.efficiency),
            ("wastegate boost_target_kpa", cfg.wastegate.boost_target_kpa),
            ("wastegate area_mm2", cfg.wastegate.area_mm2),
            ("charge_volume_l", cfg.charge_volume_l),
        ] {
            if v <= 0.0 {
                return Err(format!("{what} must be positive"));
            }
        }
        Ok(Self {
            omega: 0.0,
            inertia: cfg.shaft.inertia_kgm2,
            friction: cfg.shaft.friction_nms,
            omega_max: cfg.shaft.rpm_max * TAU / 60.0,
            pr_max: cfg.compressor.pr_max,
            flow_max: cfg.compressor.flow_max_kgs,
            eff_c: cfg.compressor.efficiency.min(1.0),
            turbine_area: cfg.turbine.area_mm2 * 1e-6,
            eff_t: cfg.turbine.efficiency.min(1.0),
            outlet: Volume::new_ambient(2.0 / 1000.0),
            boost_target: cfg.wastegate.boost_target_kpa * 1000.0,
            wg_area: cfg.wastegate.area_mm2 * 1e-6,
            wg: 0.0,
            bov: cfg.bov.clone(),
            bov_open: 0.0,
            surging: false,
            compressor_flow: 0.0,
            vent_flow: 0.0,
            w_turbine: 0.0,
        })
    }

    pub fn shaft_rpm(&self) -> f64 {
        self.omega * 60.0 / TAU
    }

    pub fn rpm_max(&self) -> f64 {
        self.omega_max * 60.0 / TAU
    }

    /// Whine key, 0..1: spin × forward flow (normalized to the realistic
    /// operating fraction of the map, LOAD_FLOW_FRAC). Collapses to 0 during
    /// surge backflow, which is what amplitude-modulates the whine into
    /// flutter.
    pub fn load(&self) -> f64 {
        (self.omega / self.omega_max).clamp(0.0, 1.0)
            * (self.compressor_flow.max(0.0) / (LOAD_FLOW_FRAC * self.flow_max)).clamp(0.0, 1.0)
    }

    pub fn bov_is_recirc(&self) -> bool {
        matches!(self.bov, BovConfig::Recirc(_))
    }

    pub fn boost_target_kpa(&self) -> f64 {
        self.boost_target / 1000.0
    }

    pub fn wg_open(&self) -> f64 {
        self.wg
    }

    /// Turbine + wastegate for one step. `boost_gauge_pa` is the Charge
    /// Volume gauge pressure (the engine reads it before the bank loop).
    /// `self.outlet` is applied by the engine's plena loop, like collectors.
    pub fn step_exhaust(&mut self, collector: &mut Volume, boost_gauge_pa: f64, dt: f64) {
        // Wastegate: proportional above the boost target, slewed like an
        // actuator. A small overboost spike before it settles is physical
        // (spring preload) and audible — keep it.
        let err = (boost_gauge_pa - self.boost_target) / (WG_PBAND * self.boost_target);
        let s = WG_SLEW * dt;
        self.wg += (err.clamp(0.0, 1.0) - self.wg).clamp(-s, s);

        // Turbine: orifice flow, enthalpy extracted to the shaft; the parcel
        // arrives in the outlet cooler and calmer (the muffled turbo note).
        self.w_turbine = 0.0;
        let (p_up, p_dn) = (collector.pressure(), self.outlet.pressure());
        if p_up > p_dn {
            let t_up = collector.temperature();
            let mdot = gas::orifice_mass_flow(p_up, t_up, p_dn, self.turbine_area, CD);
            let (dm, h, fresh) = collector.withdraw(mdot * dt);
            let pr = (p_dn / p_up).clamp(1e-3, 1.0);
            let w_per_kg = self.eff_t * CP * t_up * (1.0 - pr.powf((GAMMA - 1.0) / GAMMA));
            self.outlet.deposit(dm, (h - w_per_kg).max(0.1 * h), fresh);
            self.w_turbine = w_per_kg * dm / dt;
        } else {
            // Brief reverse puff (wave reflection); no work either way.
            gas::exchange(&mut self.outlet, collector, self.turbine_area, CD, dt);
        }

        // Wastegate bypass around the turbine, collector → outlet.
        if self.wg > 1e-4 {
            gas::exchange(collector, &mut self.outlet, self.wg_area * self.wg, CD, dt);
        }
    }

    /// Compressor + BOV + shaft integration. Uses `w_turbine` from the
    /// previous step's exhaust phase (one-step lag, 20 µs at SIM_RATE).
    pub fn step_intake(
        &mut self,
        ambient: &mut Volume,
        charge: &mut Volume,
        plenum_p: f64,
        dt: f64,
    ) {
        // Analytic map: capable delivery pressure rises with spin²; flow
        // relaxes toward conductance × (capable − actual) head. Charge
        // pressure above capability drives the flow NEGATIVE: surge backflow.
        let spin = (self.omega / self.omega_max).clamp(0.0, 1.2);
        let mut p_cap = P_ATM * (1.0 + (self.pr_max - 1.0) * spin * spin);
        // Deep-surge hysteresis: crossing the surge line collapses the
        // capability until backflow relieves the charge — the relaxation
        // limit cycle whose rate the charge volume + conductance set. This
        // is the flutter (chu-chu-chu).
        let head = p_cap - P_ATM;
        if self.surging {
            if charge.pressure() < P_ATM + SURGE_REARM * head {
                self.surging = false;
            }
        } else if charge.pressure() > P_ATM + SURGE_LINE_FRAC * head
            && self.compressor_flow < SURGE_FLOW_FRAC * self.flow_max
        {
            self.surging = true;
        }
        if self.surging {
            p_cap = P_ATM + SURGE_COLLAPSE * head;
        }
        let g = self.flow_max / (P_ATM * (self.pr_max - 1.0));
        let target = g * (p_cap - charge.pressure());
        let k = (dt / COMP_TAU).min(1.0);
        self.compressor_flow += (target - self.compressor_flow) * k;

        let pr = (charge.pressure() / P_ATM).max(1.0);
        let ideal_w = CP * ambient.temperature() * (pr.powf((GAMMA - 1.0) / GAMMA) - 1.0);
        let mut w_c = 0.0;
        if self.compressor_flow > 0.0 {
            // Forward: pump ambient air in, heated by compression work.
            let (dm, h, fresh) = ambient.withdraw(self.compressor_flow * dt);
            charge.deposit(dm, h + ideal_w / self.eff_c, fresh);
            w_c = self.compressor_flow * ideal_w / self.eff_c;
        } else if self.compressor_flow < 0.0 {
            // Surge: the charge blows back out through the compressor.
            let (dm, h, fresh) = charge.withdraw(-self.compressor_flow * dt);
            ambient.deposit(dm, h, fresh);
        }

        // BOV: spring valve on (charge − plenum) differential. Gas-path-wise
        // Vented and Recirc are identical here (compressor inlet is ambient);
        // Recirc only quiets the chain voice (Engine::turbo_state).
        self.vent_flow = 0.0;
        if let BovConfig::Vented(v) | BovConfig::Recirc(v) = &self.bov {
            let thr = v.threshold_kpa * 1000.0;
            let target = ((charge.pressure() - plenum_p - thr) / (BOV_PBAND * thr)).clamp(0.0, 1.0);
            let s = BOV_SLEW * dt;
            self.bov_open += (target - self.bov_open).clamp(-s, s);
            if self.bov_open > 1e-4 {
                let area = v.area_mm2 * 1e-6 * self.bov_open;
                self.vent_flow = gas::exchange(charge, ambient, area, CD, dt).max(0.0);
            }
        }

        // Shaft: I·dω/dt = (W_t − W_c)/ω_eff − friction·ω. Turbo lag IS this
        // line. ω_eff floors at a fraction of ω_max so stall torque is large
        // but finite (see TORQUE_OMEGA_FLOOR_FRAC).
        let w_eff = self.omega.max(TORQUE_OMEGA_FLOOR_FRAC * self.omega_max);
        let torque = (self.w_turbine - w_c) / w_eff - self.friction * self.omega;
        self.omega =
            (self.omega + torque / self.inertia * dt).clamp(0.0, self.omega_max * OVERSPEED);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::config::{
        BovValveConfig, CompressorConfig, TurbineConfig, TurboShaftConfig, WastegateConfig,
    };
    use crate::gas::T_ATM;
    use crate::DT;

    fn cfg(bov: BovConfig) -> TurboConfig {
        TurboConfig {
            shaft: TurboShaftConfig {
                inertia_kgm2: 1.5e-4,
                friction_nms: 2e-6,
                rpm_max: 140_000.0,
            },
            compressor: CompressorConfig {
                pr_max: 2.6,
                flow_max_kgs: 0.30,
                efficiency: 0.72,
            },
            turbine: TurbineConfig {
                area_mm2: 1200.0,
                efficiency: 0.65,
            },
            wastegate: WastegateConfig {
                boost_target_kpa: 90.0,
                area_mm2: 800.0,
            },
            bov,
            charge_volume_l: 9.0,
            intercooler_effectiveness: 0.75,
        }
    }

    #[test]
    fn spinning_compressor_builds_boost() {
        let mut t = Turbo::from_config(&cfg(BovConfig::None)).unwrap();
        let mut amb = Volume::new_ambient(1000.0);
        let mut charge = Volume::new_ambient(0.009);
        for _ in 0..48_000 {
            t.omega = t.omega_max; // full spin, held against compressor load
            t.step_intake(&mut amb, &mut charge, P_ATM, DT);
            amb.apply();
            charge.apply();
        }
        let pr = charge.pressure() / P_ATM;
        assert!(pr > 2.0, "full-speed map should near pr_max, got {pr:.2}");
        assert!(pr < 2.7, "cannot exceed the map, got {pr:.2}");
        assert!(
            charge.temperature() > T_ATM + 20.0,
            "compression heats the charge (got {:.0} K)",
            charge.temperature()
        );
    }

    #[test]
    fn unpowered_shaft_spins_down() {
        let mut t = Turbo::from_config(&cfg(BovConfig::None)).unwrap();
        t.omega = 0.5 * t.omega_max;
        let w0 = t.omega;
        let mut amb = Volume::new_ambient(1000.0);
        let mut charge = Volume::new_ambient(0.009);
        let mut sink = Volume::new_ambient(1000.0);
        for _ in 0..96_000 {
            t.step_intake(&mut amb, &mut charge, P_ATM, DT);
            // Drain sized so the charge holds a mid pressure ratio: sustained
            // flow AGAINST head is what costs shaft work. A wide-open drain
            // pins the charge at ambient where the isentropic head — and the
            // work — is zero, and a dead-headed charge stalls the flow.
            gas::exchange(&mut charge, &mut sink, 2.5e-4, 0.7, DT);
            amb.apply();
            charge.apply();
            sink.apply();
        }
        assert!(
            t.omega < 0.9 * w0,
            "compressor work + friction must decelerate it, at {:.2} of start",
            t.omega / w0
        );
    }

    #[test]
    fn bov_vents_when_throttle_closes_on_boost() {
        let mut t = Turbo::from_config(&cfg(BovConfig::Vented(BovValveConfig {
            threshold_kpa: 20.0,
            area_mm2: 400.0,
        })))
        .unwrap();
        let mut amb = Volume::new_ambient(1000.0);
        let mut charge = Volume::new(0.009, 1.8 * P_ATM, 330.0);
        // Closed throttle: plenum deep in vacuum.
        let plenum_p = 0.35 * P_ATM;
        let mut vent_peak = 0.0f64;
        for _ in 0..(0.5 / DT) as usize {
            t.step_intake(&mut amb, &mut charge, plenum_p, DT);
            amb.apply();
            charge.apply();
            vent_peak = vent_peak.max(t.vent_flow);
        }
        assert!(
            vent_peak > 0.02,
            "vent flow must spike, got {vent_peak:.3} kg/s"
        );
        assert!(
            charge.pressure() < 1.15 * P_ATM,
            "charge must blow down, got {:.0} Pa",
            charge.pressure()
        );
    }

    #[test]
    fn hot_exhaust_spins_the_shaft_up() {
        let mut t = Turbo::from_config(&cfg(BovConfig::None)).unwrap();
        let mut amb = Volume::new_ambient(1000.0);
        let mut charge = Volume::new_ambient(0.009);
        let mut sink = Volume::new_ambient(1000.0);
        for _ in 0..(2.0 / DT) as usize {
            // A fresh hot high-pressure collector every step: a WOT feed.
            let mut coll = Volume::new(0.0012, 1.8 * P_ATM, 950.0);
            t.step_exhaust(&mut coll, 0.0, DT);
            t.outlet.apply();
            coll.apply();
            // Outlet drains to ambient so backpressure doesn't build.
            gas::exchange(&mut t.outlet, &mut sink, 3.5e-3, 0.8, DT);
            t.outlet.apply();
            sink.apply();
            t.step_intake(&mut amb, &mut charge, P_ATM, DT);
            amb.apply();
            charge.apply();
        }
        assert!(
            t.shaft_rpm() > 20_000.0,
            "2 s of hot flow must spool it, got {:.0} rpm",
            t.shaft_rpm()
        );
        assert!(
            t.shaft_rpm() <= t.rpm_max() * OVERSPEED + 1.0,
            "clamped, got {:.0}",
            t.shaft_rpm()
        );
        assert!(
            charge.pressure() > 1.1 * P_ATM,
            "spooled shaft must be making boost, got {:.0} Pa",
            charge.pressure()
        );
    }

    #[test]
    fn turbine_cools_the_gas_it_passes() {
        let mut t = Turbo::from_config(&cfg(BovConfig::None)).unwrap();
        let mut coll = Volume::new(0.0012, 2.0 * P_ATM, 900.0);
        // The sealed collector equalizes with the outlet in ~40 ms, after
        // which the turbine legitimately extracts nothing — judge the peak.
        let mut w_peak = 0.0f64;
        for _ in 0..2000 {
            t.step_exhaust(&mut coll, 0.0, DT);
            coll.apply();
            t.outlet.apply();
            w_peak = w_peak.max(t.w_turbine);
        }
        assert!(
            t.outlet.temperature() < 890.0,
            "work extraction leaves the outlet cooler than the feed, got {:.0} K",
            t.outlet.temperature()
        );
        assert!(w_peak > 0.0, "turbine extracted work while flow lasted");
    }

    #[test]
    fn wastegate_opens_above_target_and_closes_below() {
        let mut t = Turbo::from_config(&cfg(BovConfig::None)).unwrap();
        let mut coll = Volume::new(0.0012, 1.5 * P_ATM, 800.0);
        for _ in 0..(0.5 / DT) as usize {
            t.step_exhaust(&mut coll, 120_000.0, DT); // 120 kPa boost > 90 target
            coll.apply();
            t.outlet.apply();
        }
        assert!(
            t.wg_open() > 0.9,
            "well over target: gate open, got {}",
            t.wg_open()
        );
        for _ in 0..(0.5 / DT) as usize {
            t.step_exhaust(&mut coll, 40_000.0, DT); // under target
            coll.apply();
            t.outlet.apply();
        }
        assert!(
            t.wg_open() < 0.1,
            "under target: gate closed, got {}",
            t.wg_open()
        );
    }

    #[test]
    fn no_bov_surges_in_a_limit_cycle() {
        let mut t = Turbo::from_config(&cfg(BovConfig::None)).unwrap();
        let mut amb = Volume::new_ambient(1000.0);
        // Charge pumped well above what 0.6·ω_max can hold: surge territory.
        let mut charge = Volume::new(0.009, 2.2 * P_ATM, 330.0);
        let mut onsets = 0;
        let mut prev = 0.0f64;
        for _ in 0..(1.0 / DT) as usize {
            t.omega = 0.6 * t.omega_max; // hold speed; we test the flow cycle
            t.step_intake(&mut amb, &mut charge, 2.0 * P_ATM, DT);
            amb.apply();
            charge.apply();
            if prev >= 0.0 && t.compressor_flow < 0.0 {
                onsets += 1;
            }
            prev = t.compressor_flow;
        }
        assert!(
            (2..=80).contains(&onsets),
            "expected a flutter limit cycle, got {onsets} backflow onsets"
        );
    }
}
