//! EV driving: locked single-reduction driveline, one-pedal regen (ADR-0014).
use catback_sim::{CarConfig, GearRequest, Motor, MotorConfig, Powertrain, DT};

const MOTOR: &str = r#"MotorConfig(
    name: "test drive unit", torque_max_nm: 420.0, power_max_kw: 200.0,
    rpm_max: 14000.0, rotor_inertia_kgm2: 0.05,
    regen: ( torque_max_nm: 200.0, power_max_kw: 75.0 ),
    battery: ( capacity_kwh: 60.0, discharge_kw: 250.0, regen_kw: 75.0 ),
    voice: ( gear_stages: [ (teeth_in: 21, teeth_out: 63), (teeth_in: 27, teeth_out: 81) ],
             pole_pairs: 3, carrier_hz: 10000.0 ),
)"#;

const CAR: &str = r#"CarConfig(
    name: "test EV", motor: "unused-by-test.ron",
    mass_kg: 1750.0, wheel_radius_m: 0.334, drag_cda_m2: 0.51,
    rolling_coeff: 0.010, brake_force_n: 16000.0,
    gearbox: ( ratios: [9.0], final_drive: 1.0, input_inertia_kgm2: 0.01 ),
    driveline: ( stiffness_nm_per_rad: 40000.0, damping_nms_per_rad: 300.0 ),
)"#;

fn ev() -> Powertrain {
    let m = Motor::from_config(&MotorConfig::from_ron_str(MOTOR).unwrap()).unwrap();
    Powertrain::with_car(m, &CarConfig::from_ron_str(CAR).unwrap()).unwrap()
}

fn drive(pt: &mut Powertrain, pedal: f64, secs: f64) {
    pt.source.set_pedal(pedal);
    for _ in 0..(secs / DT) as usize {
        pt.step(DT);
    }
}

#[test]
fn ev_car_accelerates_on_pedal_alone() {
    let mut pt = ev();
    drive(&mut pt, 1.0, 3.0);
    let v = pt.car().unwrap().view().speed_kmh;
    assert!(v > 60.0, "3 s of full pedal from rest: {v:.1} km/h");
}

#[test]
fn one_pedal_regen_stops_the_car() {
    let mut pt = ev();
    drive(&mut pt, 1.0, 4.0);
    let soc_before = pt.motor_state().unwrap().soc;
    drive(&mut pt, 0.0, 25.0); // lift; no brake
    let v = pt.car().unwrap().view().speed_kmh;
    assert!(v < 3.0, "regen alone must bring it to rest: {v:.1} km/h");
    assert!(
        pt.motor_state().unwrap().soc > soc_before,
        "regen must charge the battery"
    );
    // ...and it stays at rest (taper reaches zero — no creep, no hunting).
    drive(&mut pt, 0.0, 2.0);
    assert!(pt.car().unwrap().view().speed_kmh.abs() < 1.0);
}

#[test]
fn gear_requests_are_inert_in_an_ev() {
    let mut pt = ev();
    pt.car_mut().unwrap().request_gear(GearRequest::Neutral);
    drive(&mut pt, 1.0, 2.0);
    assert!(
        pt.car().unwrap().view().speed_kmh > 30.0,
        "Neutral must not disengage a fixed-gear EV"
    );
}

#[test]
fn dyno_hold_works_on_a_motor() {
    let m = Motor::from_config(&MotorConfig::from_ron_str(MOTOR).unwrap()).unwrap();
    let mut pt = Powertrain::dyno(m);
    pt.set_dyno_hold(5000.0, 2000.0);
    pt.source.set_pedal(0.6);
    for _ in 0..(6.0 / DT) as usize {
        pt.step(DT);
    }
    let rpm = pt.source.rpm();
    assert!((rpm - 5000.0).abs() < 100.0, "hold pins rpm: {rpm:.0}");
    assert!(pt.dyno_nm() > 50.0, "brake absorbs the motor's torque");
}
