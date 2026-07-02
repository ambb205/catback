//! Schema guards for the turbo config section (ADR-0011) and the two
//! turbo engine files. NA configs must keep parsing with no turbo section.

use catback_sim::config::BovConfig;
use catback_sim::EngineConfig;

#[test]
fn turbo_engines_parse_with_expected_shape() {
    let i6 = EngineConfig::from_ron_str(include_str!("../../../engines/i6_turbo.ron"))
        .expect("parse i6_turbo");
    let t = i6.exhaust.banks[0]
        .turbo
        .as_ref()
        .expect("i6_turbo has a turbo");
    assert!(t.shaft.rpm_max > 50_000.0);
    assert!(t.compressor.pr_max > 1.0);
    assert!(t.wastegate.boost_target_kpa > 0.0);
    assert!(
        matches!(t.bov, BovConfig::Vented(_)),
        "showcase vents to atmosphere"
    );
    assert!(i6.audio.whine > 0.0);

    let i4 = EngineConfig::from_ron_str(include_str!("../../../engines/i4_commuter_turbo.ron"))
        .expect("parse i4_commuter_turbo");
    let t = i4.exhaust.banks[0].turbo.as_ref().expect("commuter turbo");
    assert!(
        matches!(t.bov, BovConfig::Recirc(_)),
        "commuter recirculates (quiet)"
    );
    assert!(
        t.wastegate.boost_target_kpa
            < i6.exhaust.banks[0]
                .turbo
                .as_ref()
                .unwrap()
                .wastegate
                .boost_target_kpa,
        "control runs less boost than the showcase"
    );
}

#[test]
fn na_configs_still_parse_without_turbo() {
    let cfg = EngineConfig::from_ron_str(include_str!("../../../engines/i4_commuter.ron"))
        .expect("parse NA commuter");
    assert!(cfg.exhaust.banks[0].turbo.is_none());
    assert_eq!(cfg.audio.whine, 0.0);
}
