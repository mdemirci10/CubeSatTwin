//! Yer istasyonu kapalı çevrimde: görev kontrol uyduyu yalnızca telsizden ve yalnızca
//! geçişlerde görür.

use sim_core::{Fault as Injected, FaultKind, Scenario};
use twin_runner::{
    AlarmKind, Backend, CommandState, Event, Fault, Mode, Sample, Telecommand, Twin,
};

const HOUR: f64 = 3_600.0;

fn twin(scenario: Scenario) -> Twin {
    Twin::new(scenario, Backend::Host.connect().unwrap())
}

/// `done` sağlanana dek yürütür; `limit` saniyede sağlanmazsa test kırılır.
fn run_until(twin: &mut Twin, limit: f64, mut done: impl FnMut(&Twin, &Sample) -> bool) -> Sample {
    let deadline = twin.sim.state.time + limit;
    loop {
        let sample = twin.step().unwrap();
        if done(twin, &sample) {
            return sample;
        }
        assert!(
            twin.sim.state.time < deadline,
            "beklenen olmadı: {sample:?}"
        );
    }
}

fn last_command(twin: &Twin) -> CommandState {
    twin.control.commands().last().unwrap().state
}

/// Aşama 3'ün ölçütü: telemetri de komut da yalnızca görüş penceresinde geçer.
#[test]
fn the_ground_hears_the_satellite_only_during_passes() {
    let mut twin = twin(Scenario::default());
    twin.control.command(Telecommand::Ping);
    let predicted = twin_passes(&mut twin);
    let (mut received, mut in_contact) = (0, false);
    let mut passes: Vec<(f64, f64, u32, u32)> = Vec::new();
    while twin.sim.state.time < 24.0 * HOUR {
        let now = twin.sim.state.time;
        let sample = twin.step().unwrap();
        let total = twin.control.total().received;
        if !sample.in_contact {
            assert_eq!(total, received, "{now:.1}. s: görüş yokken paket geldi");
            if passes.is_empty() {
                assert_eq!(last_command(&twin), CommandState::Waiting);
                assert!(twin.control.status().is_none());
            }
        } else if !in_contact {
            passes.push((now, now, 0, 0));
        }
        if sample.in_contact {
            let pass = twin.control.pass();
            let entry = passes.last_mut().unwrap();
            (entry.1, entry.2, entry.3) = (now, pass.received, pass.lost);
        }
        (received, in_contact) = (total, sample.in_contact);
    }
    assert_eq!(last_command(&twin), CommandState::Completed);
    assert_eq!(passes.len(), predicted.len());
    for ((start, end, got, lost), (expected, _)) in passes.iter().zip(&predicted) {
        let duration = end - start;
        println!(
            "{start:.0}. s: {duration:.0} s, {got} paket geldi, {lost} kayıp (%{:.0})",
            100.0 * f64::from(*lost) / f64::from(got + lost)
        );
        assert!((start - expected).abs() < 5.0);
        // Saniyede bir durum paketi ve indirme isteklerinin yanıtları; ufka yakın bölümde
        // bazıları kaybolur.
        assert!(f64::from(*got) > 0.6 * duration && f64::from(got + lost) < 1.2 * duration);
    }
    // Yerdeki bilgi, son geçişin sonundan kalmadır.
    let status = twin.control.status().unwrap();
    let (_, end, ..) = passes.last().unwrap();
    assert!((status.received_at - end).abs() < 30.0);
}

fn twin_passes(twin: &mut Twin) -> Vec<(f64, f64)> {
    twin.step().unwrap();
    twin.passes().iter().map(|p| (p.start, p.end)).collect()
}

#[test]
fn safe_mode_is_commanded_in_one_pass_and_ended_in_the_next() {
    let mut twin = twin(Scenario::default());
    twin.control.command(Telecommand::EnterSafeMode);
    // Komut geçişe dek bekler; uydu bu arada görevini yapar.
    let before = run_until(&mut twin, 12.0 * HOUR, |_, s| s.in_contact);
    assert_eq!(before.fsw.mode, Mode::Nadir);
    let start = twin.sim.state.time;
    run_until(&mut twin, 60.0, |_, s| s.fsw.mode == Mode::Safe);
    println!("komut {:.1} s'de uygulandı", twin.sim.state.time - start);
    run_until(&mut twin, 60.0, |t, _| {
        last_command(t) == CommandState::Completed
    });
    // Neden güvenli modda olduğunu yer de öğrenir.
    run_until(&mut twin, 60.0, |t, _| {
        let raised = Event::FaultRaised(Fault::GroundCommand);
        t.control
            .archive()
            .events()
            .iter()
            .any(|e| e.event == raised)
    });
    run_until(&mut twin, 1_000.0, |_, s| !s.in_contact);
    twin.control.command(Telecommand::LeaveSafeMode);
    let next = run_until(&mut twin, 24.0 * HOUR, |_, s| s.in_contact);
    assert_eq!(next.fsw.mode, Mode::Safe);
    assert!(!next.fsw.payload_on && next.state.power.soc > 0.7);
    run_until(&mut twin, HOUR, |_, s| {
        s.fsw.mode == Mode::Nadir && s.fsw.payload_on
    });
}

/// Yer arızayı silebilir ama takılı teker yeniden bulunur: komut arızayı gizlemez.
#[test]
fn clearing_a_real_fault_only_brings_it_back() {
    let scenario = Scenario {
        faults: vec![Injected {
            at: 4.0 * HOUR,
            kind: FaultKind::WheelStuck(0),
        }],
        ..Scenario::default()
    };
    let mut twin = twin(scenario);
    let fault = |s: &Sample| s.housekeeping.and_then(|hk| hk.fault);
    twin.control.command(Telecommand::ClearFaults);
    run_until(&mut twin, 8.0 * HOUR, |_, s| fault(s) == Some(Fault::Wheel));
    run_until(&mut twin, 12.0 * HOUR, |_, s| fault(s).is_none());
    assert!(
        twin.sim.state.time > 8.0 * HOUR,
        "komut geçişten önce gitti"
    );
    let cleared = twin.sim.state.time;
    run_until(&mut twin, 3.0 * HOUR, |_, s| fault(s) == Some(Fault::Wheel));
    println!(
        "silinen arıza {:.0} s sonra geri geldi",
        twin.sim.state.time - cleared
    );
}

#[test]
fn the_payload_stays_off_while_the_ground_forbids_it() {
    let mut twin = twin(Scenario::default());
    twin.control.command(Telecommand::DisablePayload);
    run_until(&mut twin, 12.0 * HOUR, |_, s| s.in_contact);
    run_until(&mut twin, 60.0, |_, s| !s.fsw.payload_on);
    let end = twin.sim.state.time + 6.0 * HOUR;
    run_until(&mut twin, 7.0 * HOUR, |t, s| {
        assert!(!s.fsw.payload_on && s.fsw.mode == Mode::Nadir);
        t.sim.state.time > end
    });
    let status = twin.control.status().unwrap().housekeeping;
    assert!(!status.payload_on && !status.payload_enabled);
}

/// Uydu saatinin simülasyon süresine çevrilmesi, s.
fn mission_time(twin: &Twin, time_us: u64) -> f64 {
    time_us as f64 / 1e6 - (twin.sim.days() * 86_400.0 - twin.sim.state.time)
}

/// Görüş dışındaki her kayıt eksiksiz ve değişmeden yere iner; sağlıklı uydu alarm vermez.
#[test]
fn records_made_between_passes_all_reach_the_ground() {
    let mut twin = twin(Scenario::default());
    let mut truth = Vec::new();
    let (mut in_contact, mut start, mut complete) = (false, 0.0, None);
    let mut passes = 0;
    while twin.sim.state.time < 21.0 * HOUR {
        let now = twin.sim.state.time;
        let sample = twin.step().unwrap();
        let hk = sample.housekeeping.unwrap();
        if hk.cycle.is_multiple_of(300) && truth.last().is_none_or(|(_, last)| *last != hk) {
            truth.push((now, hk));
        }
        let (received, stored) = twin.control.records();
        let status = twin.control.status();
        // Önceki geçişten kalan bilgiyle değil, bu geçişte duyulanla ölçülür.
        let heard = status.is_some_and(|s| s.received_at > start);
        if sample.in_contact && !in_contact {
            (start, complete) = (now, None);
        } else if sample.in_contact && complete.is_none() && heard && received == stored {
            complete = Some(now - start);
        } else if !sample.in_contact && in_contact {
            let records = twin.control.pass().records;
            println!(
                "{start:.0}. s: {stored} kaydın hepsi {:.0}. saniyede indi; {records} paket, geçiş {:.0} s",
                complete.expect("kayıtlar geçişe sığmadı"),
                now - start
            );
            passes += 1;
            truth.retain(|(t, hk)| {
                let mut known = twin.control.archive().statuses();
                let found = known.any(|(_, k)| k == hk);
                // Son kayıtlar ufka denk gelmiş olabilir.
                assert!(found || now - t < 60.0, "{t:.1}. s kaydı yerde yok");
                !found
            });
        }
        in_contact = sample.in_contact;
    }
    assert_eq!(passes, 4);
    assert_eq!(twin.control.archive().alarms(), []);
}

/// Isıtıcısı bozuk uydu geçişler arasında güvenli moda girip çıkar. Yer bunu kayıtlardan,
/// doğru anlarıyla öğrenir.
#[test]
fn alarms_between_passes_are_reported_with_their_times() {
    let scenario = Scenario {
        faults: vec![Injected {
            at: 4.0 * HOUR,
            kind: FaultKind::HeaterLoss,
        }],
        ..Scenario::default()
    };
    let mut twin = twin(scenario);
    let mut truth: Vec<(f64, Option<f64>)> = Vec::new();
    let mut end_of_contact = 0.0;
    while twin.sim.state.time < 21.0 * HOUR {
        let now = twin.sim.state.time;
        let sample = twin.step().unwrap();
        let fault = sample.housekeeping.and_then(|hk| hk.fault);
        match (fault, truth.last()) {
            (Some(Fault::BatteryTemperature), None | Some((_, Some(_)))) => truth.push((now, None)),
            (None, Some((_, None))) => truth.last_mut().unwrap().1 = Some(now),
            _ => {}
        }
        if sample.in_contact {
            end_of_contact = now;
        }
    }
    truth.retain(|(start, _)| *start < end_of_contact - 60.0);
    assert!(truth.len() >= 2, "senaryo arıza üretmedi: {truth:?}");
    let alarms = twin.control.archive().alarms();
    let kind = AlarmKind::Fault(Fault::BatteryTemperature);
    let found: Vec<_> = alarms.iter().filter(|a| a.kind == kind).collect();
    assert_eq!(found.len(), truth.len());
    for (alarm, (start, end)) in found.iter().zip(&truth) {
        let at = mission_time(&twin, alarm.start_us);
        println!("arıza {start:.1}. s, yerde {at:.1}. s");
        assert!((at - start).abs() < 1.1);
        if let (Some(a), Some(b)) = (alarm.end_us, end) {
            assert!((mission_time(&twin, a) - b).abs() < 1.1);
        }
    }
    // Yerin kendi sınırı arızadan önce uyarır.
    let warning = alarms
        .iter()
        .find(|a| a.kind == AlarmKind::BatteryTemperature);
    assert!(warning.unwrap().start_us < found[0].start_us);
}

/// Hat dört kat yavaşken indirilen kayıtlar canlı telemetriyi bekletmez.
#[test]
fn a_slow_link_does_not_delay_live_telemetry() {
    let mut scenario = Scenario::default();
    scenario.radio.downlink.bit_rate = 2_400.0;
    let mut twin = twin(scenario);
    run_until(&mut twin, 12.0 * HOUR, |t, _| t.control.status().is_some());
    let (mut worst, mut last) = (0f64, 0);
    run_until(&mut twin, HOUR, |t, s| {
        let status = t.control.status().unwrap();
        if status.time_us != last {
            last = status.time_us;
            worst = worst.max(status.received_at - mission_time(t, status.time_us));
        }
        !s.in_contact
    });
    let pass = twin.control.pass();
    println!("en çok {worst:.1} s gecikme, {} kayıt indi", pass.records);
    assert!(worst < 2.5 && pass.records > 200);
}
