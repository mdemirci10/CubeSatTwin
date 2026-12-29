//! Öngörü yalnızca telemetriden başlar; uydunun sonradan yaşadıklarını tutturmalı.

use std::thread;

use sim_core::mismatch::Mismatch;
use sim_core::{Fault, FaultKind, Scenario};
use twin_runner::{
    Backend, Branch, Design, Forecast, Forecaster, Outset, Telecommand, Twin, WhatIf, assess,
};

const HOUR: f64 = 3_600.0;
/// Dört geçişin telemetrisi inmiştir ve son telemetri güneştedir.
const SUNLIT: f64 = 21.0 * HOUR;
/// İki geçişin telemetrisi inmiştir ve uydu son telemetride gölgededir.
const ECLIPSED: f64 = 10.2 * HOUR;
const HORIZON: f64 = 24.0 * HOUR;

/// Uyduyu `until` saniyesine dek koşar ve yalnızca yere ulaşandan dallanır.
fn observe(scenario: Scenario, until: f64) -> (Twin, Outset) {
    let design = Design::of(&scenario);
    let mut twin = Twin::new(scenario, Backend::Host.connect().unwrap());
    while twin.sim.state.time < until {
        twin.step().unwrap();
    }
    let found = assess(&design, twin.control.archive().statuses());
    let now_us = (twin.sim.days() * 86_400e6) as u64;
    let outset = Outset::new(&design, &found, &twin.control, now_us).unwrap();
    (twin, outset)
}

/// Dallanma anındaki kestirimin gerçekten farkı.
#[test]
fn the_outset_matches_the_real_satellite() {
    let (_, outset) = observe(Scenario::default(), SUNLIT);
    let known = outset.known();
    // Gerçek uydu, son telemetrinin üretildiği ana dek yeniden koşulur.
    let mut twin = Twin::new(Scenario::default(), Backend::Host.connect().unwrap());
    while twin.sim.days() * 86_400e6 < known.time_us as f64 - 1e3 {
        twin.step().unwrap();
    }
    let (truth, state) = (&twin.sim.state, &known.state);
    let position = (state.position - truth.position).norm();
    let velocity = (state.velocity - truth.velocity).norm();
    let attitude = state.attitude.angle_to(&truth.attitude).to_degrees();
    let rate = (state.rate - truth.rate).norm().to_degrees();
    let soc = state.power.soc - truth.power.soc;
    let thermal = [
        state.thermal.body - truth.thermal.body,
        state.thermal.wings - truth.thermal.wings,
        state.thermal.battery - truth.thermal.battery,
    ];
    println!(
        "konum {position:.1} m, hız {velocity:.4} m/s, yönelim {attitude:.2}°, dönüş {rate:.3}°/s, \
         doluluk {soc:+.4}, sıcaklık {thermal:+.1?} °C"
    );
    assert!(position < 50.0 && velocity < 0.05);
    assert!(attitude < 1.0 && rate < 0.2);
    assert!(soc.abs() < 0.02);
}

/// Aynı süre için gerçek uydunun yaşadıkları.
fn reality(mut twin: Twin, outset: &Outset, command: Option<Telecommand>) -> Branch {
    if let Some(command) = command {
        twin.control.command(command);
    }
    let made = outset.known().time_us as f64 / 86_400e6;
    let late = (twin.sim.days() - made) * 86_400.0;
    let mut branch = Branch::new(&twin);
    branch.follow(&mut twin, HORIZON - late, || true).unwrap();
    branch
}

/// Eğrilerin dolulukta en büyük farkı ve zamanı (s); zamanlar dallanma anına göredir. Gün
/// doğarken okuma bir dakikadan kısa sürede sıçrar: gerçek değer, öngörünün önceki ve sonraki
/// noktası arasındaysa fark yoktur.
fn largest_gap(forecast: &Branch, real: &Branch, late: f64) -> (f64, f64) {
    let gaps = real.points.iter().filter_map(|p| {
        let time = p.time + late;
        let next = forecast.points.partition_point(|f| f.time < time);
        let before = forecast.points.get(next.checked_sub(1)?)?.soc;
        let after = forecast.points.get(next)?.soc;
        let nearest = p.soc.clamp(before.min(after), before.max(after));
        Some(((p.soc - nearest).abs(), time))
    });
    gaps.fold((0.0, 0.0), |a, b| if b.0 > a.0 { b } else { a })
}

fn show(name: &str, b: &Branch) {
    println!(
        "  {name}: en düşük doluluk %{:.1}, en düşük batarya {:.1} °C, faydalı yük {:.2} sa, \
         ısıtıcı {:.2} sa, güvenli mod {:.2} sa {:?}",
        b.lowest_soc * 100.0,
        b.lowest_battery_c,
        b.payload_time / HOUR,
        b.heater_time / HOUR,
        b.safe_time / HOUR,
        b.first_safe,
    );
}

/// Bozulmuş uyduda öngörü gerçekleşeni tutturur; tasarım değerleriyle yapılan tutturamaz.
/// Komutlu dal da komut gerçekten verilince olanı söyler.
#[test]
fn forecasts_agree_with_what_happens_next() {
    let aging = FaultKind::BatteryAging {
        capacity_loss: 0.4,
        resistance_rise: 0.5,
    };
    let faults = [aging, FaultKind::ExtraLoad(1.5)];
    let faulty = Scenario {
        faults: faults
            .map(|kind| Fault {
                at: 4.0 * HOUR,
                kind,
            })
            .to_vec(),
        ..Scenario::default()
    };
    let (twin, outset) = observe(faulty, SUNLIT);
    let late = twin.sim.days() * 86_400.0 - outset.known().time_us as f64 / 1e6;
    let cases = [
        (WhatIf::Continue, None),
        (
            WhatIf::TogglePayload { on: false },
            Some(Telecommand::DisablePayload),
        ),
        (
            WhatIf::ToggleSafeMode { on: true },
            Some(Telecommand::EnterSafeMode),
        ),
    ];
    let (forecast, real): (Forecast, Vec<Branch>) = thread::scope(|scope| {
        let runs = cases.map(|(_, command)| {
            let (twin, outset) = (twin.fork().unwrap(), &outset);
            scope.spawn(move || reality(twin, outset, command))
        });
        let forecast = Forecaster::spawn(outset.clone(), HORIZON).wait();
        let real = runs.map(|run| run.join().unwrap());
        (forecast, real.into())
    });
    assert!(forecast.is_complete());
    println!("dallanma {:.0} s önceki telemetriden", late);
    for (what, branch) in &forecast.branches {
        show(&format!("{what:?}"), branch.as_ref().unwrap());
    }
    for ((what, _), real) in cases.iter().zip(&real) {
        let branch = forecast.branch(*what).unwrap();
        show(&format!("gerçekleşen {what:?}"), real);
        let (gap, time) = largest_gap(branch, real, late);
        println!(
            "  en büyük doluluk farkı {gap:.4}, {:.2}. saatte",
            time / HOUR
        );
        assert!(gap < 0.03, "{what:?}: {gap}");
        assert!((branch.lowest_soc - real.lowest_soc).abs() < 0.02);
        assert!((branch.payload_time - real.payload_time).abs() < 0.03 * HORIZON);
    }
    let design = forecast.branch(WhatIf::Undamaged).unwrap();
    let (gap, _) = largest_gap(design, &real[0], late);
    println!("  bozulmalar bilinmeseydi fark {gap:.4}");
    assert!(gap > 0.05);
}

/// Gölgede yeni açılan uçuş yazılımı yönelimini bulamaz; dal buna rağmen ilk yörüngede de
/// gerçekleşeni tutturmalı.
#[test]
fn a_forecast_made_in_eclipse_holds_from_the_first_orbit() {
    let (twin, outset) = observe(Scenario::default(), ECLIPSED);
    let last = twin.control.archive().statuses().next_back().unwrap().0;
    let rewind = (last - outset.known().time_us) as f64 / 1e6;
    assert!(twin.sim.in_eclipse() && rewind > 0.0);
    let late = twin.sim.days() * 86_400.0 - outset.known().time_us as f64 / 1e6;
    let real = reality(twin, &outset, None);
    let forecast = Forecaster::spawn(outset, HORIZON).wait();
    let branch = forecast.branch(WhatIf::Continue).unwrap();
    show("öngörü", branch);
    show("gerçekleşen", &real);
    let (gap, time) = largest_gap(branch, &real, late);
    println!(
        "  {rewind:.0} s geriden; en büyük fark {gap:.4}, {:.2}. saatte",
        time / HOUR
    );
    assert!(gap < 0.03, "{gap}");
}

/// Sensörleri ve bataryası modelden ayrılan, üstelik yaşlanmış uyduda öngörü.
#[test]
fn forecasts_survive_a_satellite_unlike_the_model() {
    let aging = FaultKind::BatteryAging {
        capacity_loss: 0.4,
        resistance_rise: 0.5,
    };
    let unlike = |sign: f64| Scenario {
        mismatch: Mismatch {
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
        },
        faults: vec![Fault {
            at: 4.0 * HOUR,
            kind: aging,
        }],
        ..Scenario::default()
    };
    thread::scope(|scope| {
        for sign in [1.0, -1.0] {
            scope.spawn(move || {
                let (twin, outset) = observe(unlike(sign), SUNLIT);
                let late = twin.sim.days() * 86_400.0 - outset.known().time_us as f64 / 1e6;
                let real = reality(twin, &outset, None);
                let forecast = Forecaster::spawn(outset, HORIZON).wait();
                let branch = forecast.branch(WhatIf::Continue).unwrap();
                let (gap, time) = largest_gap(branch, &real, late);
                show(&format!("farklı uydu ({sign:+}), öngörü"), branch);
                show(&format!("farklı uydu ({sign:+}), gerçekleşen"), &real);
                println!(
                    "  en büyük doluluk farkı {gap:.4}, {:.2}. saatte",
                    time / HOUR
                );
                assert!(gap < 0.05, "{gap}");
            });
        }
    });
}
