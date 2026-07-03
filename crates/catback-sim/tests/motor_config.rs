use catback_sim::config::{CarConfig, MotorConfig, PowerRef};

const MOTOR_RON: &str = r#"
MotorConfig(
    name: "test motor",
    torque_max_nm: 420.0,
    power_max_kw: 200.0,
    rpm_max: 14000.0,
    rotor_inertia_kgm2: 0.05,
    regen: ( torque_max_nm: 200.0, power_max_kw: 75.0 ),
    battery: ( capacity_kwh: 60.0, discharge_kw: 250.0, regen_kw: 75.0 ),
    voice: (
        gear_stages: [ ( teeth_in: 21, teeth_out: 63 ), ( teeth_in: 27, teeth_out: 81 ) ],
        pole_pairs: 3,
        carrier_hz: 10000.0,
    ),
)
"#;

#[test]
fn motor_config_parses_and_validates() {
    let cfg = MotorConfig::from_ron_str(MOTOR_RON).expect("parse");
    cfg.validate().expect("valid");
    // Base speed = P/T: 200 kW / 420 Nm = 476 rad/s ≈ 4547 rpm.
    assert!((cfg.base_rpm() - 4547.0).abs() < 5.0, "base rpm {}", cfg.base_rpm());
    // Defaults fill in.
    assert!((cfg.one_pedal.zero_point - 0.18).abs() < 1e-9);
    assert!((cfg.command_lag_s - 0.008).abs() < 1e-9);
    // Voice tooth product: (63/21)·(81/27) = 9.0.
    assert!((cfg.reduction() - 9.0).abs() < 1e-9);
}

#[test]
fn rpm_max_below_base_speed_is_rejected() {
    let bad = MOTOR_RON.replace("rpm_max: 14000.0", "rpm_max: 3000.0");
    let cfg = MotorConfig::from_ron_str(&bad).expect("parse");
    let err = cfg.validate().unwrap_err();
    assert!(err.contains("rpm_max"), "message names the field: {err}");
}

#[test]
fn negative_caps_are_rejected() {
    let bad = MOTOR_RON.replace("discharge_kw: 250.0", "discharge_kw: -1.0");
    let cfg = MotorConfig::from_ron_str(&bad).expect("parse");
    let err = cfg.validate().unwrap_err();
    assert!(err.contains("discharge_kw"), "message names the field: {err}");
}

#[test]
fn car_power_ref_is_exactly_one() {
    // Existing engine cars parse unchanged.
    let e46 = CarConfig::load(std::path::Path::new(concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/../../cars/e46_m3.ron"
    )))
    .expect("e46 parses");
    assert!(matches!(e46.power_ref(), Ok(PowerRef::Engine(_))));

    let ev = r#"CarConfig(
        name: "EV", motor: "motors/x.ron",
        mass_kg: 1750.0, wheel_radius_m: 0.334, drag_cda_m2: 0.51,
        rolling_coeff: 0.010, brake_force_n: 16000.0,
        gearbox: ( ratios: [9.0], final_drive: 1.0, input_inertia_kgm2: 0.01 ),
        driveline: ( stiffness_nm_per_rad: 40000.0, damping_nms_per_rad: 300.0 ),
    )"#;
    let ev = CarConfig::from_ron_str(ev).expect("EV car parses without clutch");
    assert!(matches!(ev.power_ref(), Ok(PowerRef::Motor(_))));

    let neither = ev_with(r#""#);
    assert!(neither.power_ref().is_err(), "neither engine nor motor must error");
    let both = ev_with(r#"engine: "engines/s54.ron", motor: "motors/x.ron","#);
    assert!(both.power_ref().is_err(), "both set must error");
}

fn ev_with(power_lines: &str) -> CarConfig {
    CarConfig::from_ron_str(&format!(
        r#"CarConfig(
            name: "T", {power_lines}
            mass_kg: 1750.0, wheel_radius_m: 0.334, drag_cda_m2: 0.51,
            rolling_coeff: 0.010, brake_force_n: 16000.0,
            gearbox: ( ratios: [9.0], final_drive: 1.0, input_inertia_kgm2: 0.01 ),
            driveline: ( stiffness_nm_per_rad: 40000.0, damping_nms_per_rad: 300.0 ),
        )"#
    ))
    .expect("parses")
}
