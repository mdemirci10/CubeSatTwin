//! Yerdeki ikiz gizli bozulmaları yalnızca telemetriden bulmalı, sağlıklı uyduyu suçlamamalı.

mod common;

use common::{HOUR, found, observe_all};
use health::{Parameter, Trend};
use sim_core::{Fault, FaultKind, Scenario};
use twin_runner::{Backend, Twin};

/// Bozulmanın başladığı an, s.
const START: f64 = 4.0 * HOUR;

/// Yaşlanan batarya şarjda daha yüksek gerilime çıkar; bu, ölçüm arızası sayılmamalı.
#[test]
fn an_aged_battery_is_not_mistaken_for_a_broken_sensor() {
    let aged = degraded(FaultKind::BatteryAging {
        capacity_loss: 0.25,
        resistance_rise: 0.8,
    });
    let mut twin = Twin::new(aged, Backend::Host.connect().unwrap());
    let mut highest = 0f32;
    while twin.sim.state.time < 12.0 * HOUR {
        let hk = twin.step().unwrap().housekeeping.unwrap();
        highest = highest.max(hk.battery_v);
        assert_eq!(hk.fault, None);
    }
    assert!(highest > 9.2, "{highest}");
}

fn degraded(kind: FaultKind) -> Scenario {
    Scenario {
        faults: vec![Fault { at: START, kind }],
        ..Scenario::default()
    }
}

/// Aşama 4 çıkış ölçütü: gizli bozulma, büyüklüğü ve başladığı zamanla bulunur; başka hiçbir
/// değer suçlanmaz.
#[test]
fn hidden_degradations_are_found_from_telemetry_alone() {
    use Parameter::{Capacity, ExtraLoad, Heater, Panels, Resistance};
    let aging = |capacity_loss, resistance_rise| FaultKind::BatteryAging {
        capacity_loss,
        resistance_rise,
    };
    // Bozulma ve beklenen gerçek değerler.
    let cases: Vec<(FaultKind, Vec<(Parameter, f64)>)> = vec![
        (aging(0.15, 0.0), vec![(Capacity, 5.2 * 0.85)]),
        (
            aging(0.25, 0.5),
            vec![(Capacity, 5.2 * 0.75), (Resistance, 0.18)],
        ),
        (FaultKind::SolarDegradation(0.15), vec![(Panels, 0.85)]),
        (FaultKind::ExtraLoad(0.8), vec![(ExtraLoad, 0.8)]),
        (FaultKind::HeaterLoss, vec![(Heater, 0.0)]),
        // Bir kanat, +Y yüzündeki 0,129 m² hücrenin 0,054 m²'sidir.
        (FaultKind::PanelLoss(0), vec![(Panels, 1.0 - 0.054 / 0.129)]),
    ];
    let scenarios = cases.iter().map(|(kind, _)| degraded(*kind)).collect();
    let results = observe_all(scenarios, 21.0);
    let epoch = Scenario::default().epoch_days * 86_400.0;
    for ((kind, expected), trends) in cases.iter().zip(&results) {
        let parameters: Vec<_> = expected.iter().map(|e| e.0).collect();
        assert_eq!(found(trends), parameters, "{kind:?}");
        for (parameter, truth) in expected {
            let trend = trends.iter().find(|t| t.parameter == *parameter).unwrap();
            let (value, sigma) = trend.current.unwrap();
            let since = trend.deviates_since_us.unwrap() as f64 / 1e6 - epoch;
            println!(
                "{parameter:?}: gerçek {truth:.3}, bulunan {value:.3} ± {sigma:.3}, başlangıç {:.1}. saat",
                since / HOUR
            );
            // Kabul payının beşte biri: sığada %1.
            assert!((value - truth).abs() < 0.2 * trend.tolerance + 3.0 * sigma);
            // Bozulma ısıtıcı ilk açılınca ya da batarya boşalınca görünür.
            assert!(since > START - 5_700.0 && since < START + 3.0 * HOUR);
        }
    }
}

/// Başka arızalar güç sistemini suçlatmaz: uydu güvenli moda girse de ölçümler anlamlıdır.
#[test]
fn healthy_power_systems_are_not_blamed() {
    let gyro = FaultKind::GyroBias(sim_core::Vec3::new(0.02, 0.0, 0.0));
    let mut scenarios = vec![
        Scenario::default(),
        degraded(FaultKind::MagnetometerLoss),
        degraded(FaultKind::ThermometerLoss),
        degraded(FaultKind::WheelStuck(0)),
        degraded(gyro),
    ];
    scenarios.extend((2..=4).map(|seed| Scenario {
        seed,
        ..Scenario::default()
    }));
    for trends in observe_all(scenarios.clone(), 21.0) {
        assert_eq!(found(&trends), []);
    }
}

/// Yanlış alarm oranı: 1.000 saatten uzun sağlıklı uçuş, farklı yörünge düzlemi ve tohumlarla.
#[test]
#[ignore = "yaklaşık iki dakika sürer"]
fn false_alarm_rate_and_smallest_detectable_loss() {
    let hours = 34.0;
    let healthy: Vec<Scenario> = (0..40)
        .map(|i| Scenario {
            seed: 100 + i,
            raan_from_sun: (f64::from(i as u32 % 8) * 45.0 - 180.0).to_radians(),
            ..Scenario::default()
        })
        .collect();
    let losses: Vec<f64> = vec![0.02, 0.04, 0.05, 0.06, 0.07, 0.08, 0.1, 0.12];
    let sweep = losses.iter().map(|&capacity_loss| {
        degraded(FaultKind::BatteryAging {
            capacity_loss,
            resistance_rise: 0.0,
        })
    });
    let count = healthy.len();
    let all = observe_all(healthy.into_iter().chain(sweep).collect(), hours);
    let (healthy, sweep) = all.split_at(count);
    for (k, parameter) in Parameter::ALL.into_iter().enumerate() {
        let trends = || healthy.iter().map(|t| &t[k]);
        let estimates = || trends().flat_map(|t| t.estimates.iter().map(move |e| (t, e)));
        let error = |(t, e): (&Trend, &health::Estimate)| (e.value - t.reference) / t.tolerance;
        let n = estimates().count() as f64;
        let mean = estimates().map(error).sum::<f64>() / n;
        let spread = (estimates().map(|e| (error(e) - mean).powi(2)).sum::<f64>() / n).sqrt();
        let worst = estimates().map(|e| error(e).abs()).fold(0.0, f64::max);
        let findings = trends().filter(|t| t.deviates_since_us.is_some()).count();
        println!(
            "{parameter:?}: {n} kestirim, kabul payının {mean:+.2} ± {spread:.2} katı, en çok {worst:.2}; \
             {findings} yanlış bulgu"
        );
        for t in trends().filter(|t| t.deviates_since_us.is_some()) {
            println!(
                "   {:?}",
                t.estimates
                    .iter()
                    .map(|e| (e.value * 1e3).round() / 1e3)
                    .collect::<Vec<_>>()
            );
        }
    }
    for (loss, trends) in losses.iter().zip(sweep) {
        println!(
            "%{:.0} sığa kaybı: {:?} {:.3?}",
            loss * 100.0,
            found(trends),
            trends[0].current
        );
    }
    assert!(healthy.iter().all(|t| found(t).is_empty()));
}
