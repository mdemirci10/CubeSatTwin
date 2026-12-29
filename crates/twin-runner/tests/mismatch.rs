//! Gerçek uydu modelden ayrılınca ikizin ne kadar bozulduğu.

mod common;

use common::{HOUR, found, observe_all};
use health::{Parameter, Trend};
use sim_core::mismatch::Mismatch;
use sim_core::{Fault, FaultKind, Scenario};

/// Küçük bir uydu için olağan sayılabilecek farklar, tek tek.
fn single() -> Vec<(&'static str, Mismatch)> {
    let none = Mismatch::default();
    vec![
        ("fark yok", none),
        (
            "akım +20 mA",
            Mismatch {
                current_offset: 0.02,
                ..none
            },
        ),
        (
            "akım -20 mA",
            Mismatch {
                current_offset: -0.02,
                ..none
            },
        ),
        (
            "akım ölçeği +%1",
            Mismatch {
                current_scale: 0.01,
                ..none
            },
        ),
        (
            "gerilim +10 mV",
            Mismatch {
                voltage_offset: 0.01,
                ..none
            },
        ),
        (
            "gerilim -10 mV",
            Mismatch {
                voltage_offset: -0.01,
                ..none
            },
        ),
        (
            "eğri +20 mV",
            Mismatch {
                curve: 0.02,
                ..none
            },
        ),
        (
            "eğri -20 mV",
            Mismatch {
                curve: -0.02,
                ..none
            },
        ),
        (
            "soğukta direnç %1,5/K",
            Mismatch {
                cold_resistance: 0.015,
                ..none
            },
        ),
        (
            "kutuplanma 40 mΩ, 20 dk",
            Mismatch {
                polarization_resistance: 0.04,
                polarization_time: 1_200.0,
                ..none
            },
        ),
        (
            "yansıyan ışık",
            Mismatch {
                albedo: 1.0,
                ..none
            },
        ),
        (
            "ısı değerleri",
            Mismatch {
                wing_heat_capacity: 0.1,
                wing_emissivity: -0.05,
                body_absorptivity: 0.05,
                battery_conductance: -0.2,
                ..none
            },
        ),
    ]
}

/// Hepsi birlikte; `sign` sensör sapmalarının ve eğri farkının yönü.
fn typical(sign: f64) -> Mismatch {
    Mismatch {
        current_offset: 0.02 * sign,
        current_scale: 0.01 * sign,
        voltage_offset: 0.01 * sign,
        curve: 0.02 * sign,
        cold_resistance: 0.015,
        polarization_resistance: 0.04,
        polarization_time: 1_200.0,
        albedo: 1.0,
        wing_heat_capacity: 0.1,
        wing_emissivity: -0.05,
        body_absorptivity: 0.05,
        battery_conductance: -0.2,
    }
}

fn satellite(mismatch: Mismatch, fault: Option<FaultKind>) -> Scenario {
    let fault = fault.map(|kind| Fault {
        at: 4.0 * HOUR,
        kind,
    });
    Scenario {
        mismatch,
        faults: fault.into_iter().collect(),
        ..Scenario::default()
    }
}

/// Kestirimlerin tasarımdan ortalama farkı, kabul payı biriminde.
fn bias(trend: &Trend) -> f64 {
    let errors = trend
        .estimates
        .iter()
        .map(|e| (e.value - trend.reference) / trend.tolerance);
    errors.sum::<f64>() / trend.estimates.len() as f64
}

/// Modelden her yönüyle ayrılan sağlıklı uydu suçlanmaz; yaşlanan batarya yine bulunur.
#[test]
fn a_satellite_unlike_the_model_is_judged_fairly() {
    let aging = FaultKind::BatteryAging {
        capacity_loss: 0.15,
        resistance_rise: 0.0,
    };
    let signs = [1.0, -1.0];
    let healthy = signs.map(|sign| satellite(typical(sign), None));
    let aged = signs.map(|sign| satellite(typical(sign), Some(aging)));
    let all = observe_all(healthy.into_iter().chain(aged).collect(), 21.0);
    let (healthy, aged) = all.split_at(signs.len());
    for trends in healthy {
        assert_eq!(found(trends), []);
    }
    for trends in aged {
        assert_eq!(found(trends), [Parameter::Capacity]);
        let capacity = &trends[0];
        let loss = 1.0 - capacity.current.unwrap().0 / capacity.reference;
        assert!((0.12..0.20).contains(&loss), "{loss}");
    }
}

#[test]
#[ignore = "yaklaşık yarım dakika sürer"]
fn effect_of_each_mismatch() {
    let aging = FaultKind::BatteryAging {
        capacity_loss: 0.15,
        resistance_rise: 0.0,
    };
    let mut cases = single();
    cases.push(("hepsi (+)", typical(1.0)));
    cases.push(("hepsi (-)", typical(-1.0)));
    let healthy = cases.iter().map(|(_, m)| satellite(*m, None));
    let aged = cases.iter().map(|(_, m)| satellite(*m, Some(aging)));
    let all = observe_all(healthy.chain(aged).collect(), 21.0);
    let (healthy, aged) = all.split_at(cases.len());
    println!(
        "sağlıklı uydu: kabul payına göre ortalama fark {:?}",
        Parameter::ALL
    );
    for ((name, _), trends) in cases.iter().zip(healthy) {
        let row: Vec<String> = trends.iter().map(|t| format!("{:+.2}", bias(t))).collect();
        println!(
            "  {name:26} {}  yanlış bulgu {:?}",
            row.join("  "),
            found(trends)
        );
    }
    println!("sığası %15 azalmış uydu (gerçek 4,420 Ah)");
    for ((name, _), trends) in cases.iter().zip(aged) {
        let found = found(trends);
        let current = trends[0].current.map_or(f64::NAN, |c| c.0);
        println!(
            "  {name:26} {current:.3} Ah, değişim %{:+.1}  {found:?}",
            (current / trends[0].reference - 1.0) * 100.0,
        );
    }
}

/// Farkları olağan sınırların `level` katı içinde rastgele seçilmiş bir uydu.
fn random_satellite(seed: u64, level: f64, fault: Option<FaultKind>) -> Scenario {
    let mut x = seed.wrapping_mul(0x9E37_79B9_7F4A_7C15) | 1;
    let mut share = || {
        x ^= x << 13;
        x ^= x >> 7;
        x ^= x << 17;
        (x >> 11) as f64 / (1u64 << 53) as f64
    };
    let limit = typical(1.0);
    let mut either = |limit: f64| level * limit * (2.0 * share() - 1.0);
    let signed = Mismatch {
        current_offset: either(limit.current_offset),
        current_scale: either(limit.current_scale),
        voltage_offset: either(limit.voltage_offset),
        curve: either(limit.curve),
        wing_heat_capacity: either(limit.wing_heat_capacity),
        wing_emissivity: either(limit.wing_emissivity),
        body_absorptivity: either(limit.body_absorptivity),
        battery_conductance: either(limit.battery_conductance),
        ..limit
    };
    Scenario {
        seed,
        raan_from_sun: (360.0 * share() - 180.0).to_radians(),
        ..satellite(
            Mismatch {
                cold_resistance: level * limit.cold_resistance * share(),
                polarization_resistance: level * limit.polarization_resistance * share(),
                polarization_time: 300.0 + 2_700.0 * share(),
                albedo: share(),
                ..signed
            },
            fault,
        )
    }
}

/// Birbirinden farklı uydularda ve yörünge düzlemlerinde yanlış alarm ve yakalama oranı.
#[test]
#[ignore = "yaklaşık iki dakika sürer"]
fn false_alarms_and_detections_with_random_mismatch() {
    let loss = 0.15;
    let aging = FaultKind::BatteryAging {
        capacity_loss: loss,
        resistance_rise: 0.0,
    };
    for (level, count) in [(1.0, 24), (2.0, 16)] {
        let fly = |fault| (0..count).map(move |k| random_satellite(500 + k, level, fault));
        let all = observe_all(fly(None).chain(fly(Some(aging))).collect(), 28.0);
        let (healthy, aged) = all.split_at(count as usize);
        println!("farklar olağanın {level} katına dek");
        for (k, parameter) in Parameter::ALL.into_iter().enumerate() {
            let errors = healthy.iter().flat_map(|t| {
                let t = &t[k];
                t.estimates
                    .iter()
                    .map(|e| ((e.value - t.reference) / t.tolerance).abs())
            });
            let blamed = healthy
                .iter()
                .filter(|t| t[k].deviates_since_us.is_some())
                .count();
            println!(
                "  {parameter:?}: {} kestirim, en çok {:.2} pay, {blamed}/{count} uyduda yanlış bulgu",
                errors.clone().count(),
                errors.fold(0.0, f64::max),
            );
        }
        // Gölgeye girmeyen yörüngede sığa yalnızca ayrılıştan sonraki ilk şarjda ölçülür.
        let measurable = aged.iter().filter(|t| t[0].estimates.len() >= 4);
        let caught = measurable
            .clone()
            .filter(|t| found(t).contains(&Parameter::Capacity));
        let others = aged
            .iter()
            .filter(|t| found(t).iter().any(|p| *p != Parameter::Capacity));
        let losses: Vec<f64> = caught
            .clone()
            .map(|t| 1.0 - t[0].current.unwrap().0 / t[0].reference)
            .collect();
        println!(
            "  %15 sığa kaybı: ölçülebilen {} uydunun {}'inde bulundu, bulunan kayıp %{:.1}–%{:.1}; \
             {} uyduda başka değer de suçlandı",
            measurable.clone().count(),
            losses.len(),
            losses.iter().copied().fold(f64::INFINITY, f64::min) * 100.0,
            losses.iter().copied().fold(0.0, f64::max) * 100.0,
            others.count(),
        );
        if level == 1.0 {
            assert!(healthy.iter().all(|t| found(t).is_empty()));
            assert_eq!(measurable.count(), losses.len());
        }
        // Yanılınan uyduların sığa geçmişi.
        let wrong = healthy
            .iter()
            .enumerate()
            .filter(|(_, t)| !found(t).is_empty());
        let missed = aged.iter().enumerate();
        let missed = missed.filter(|(_, t)| !found(t).contains(&Parameter::Capacity));
        for (k, trends) in wrong.chain(missed) {
            let t = &trends[0];
            let values = t
                .estimates
                .iter()
                .map(|e| format!("{:.2}±{:.2}", e.value, e.sigma));
            println!(
                "    uydu {k}: başta {:.2}; {}",
                t.reference,
                values.collect::<Vec<_>>().join(" ")
            );
        }
    }
}
