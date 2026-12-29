//! QEMU ve derlenmiş `fsw/rtems/build/fsw.img` gerekir:
//! `cargo test -p twin-runner --test qemu -- --ignored --nocapture`

use std::process::{self, Stdio};
use std::sync::Arc;
use std::thread::sleep;
use std::time::{Duration, Instant};

use sim_core::Scenario;
use twin_protocol::pus::{Packet, Telecommand, Telemetry, decode_telemetry};
use twin_protocol::{CycleInput, SensorFrame};
use twin_runner::{
    Action, Backend, Command, CommandState, Fault, LiveTwin, Log, Mission, Mode, Recording, Source,
    Twin,
};

/// Kapalı çevrimde bir bitlik fark bile sonraki tüm adımları ayırır; bu yüzden tam eşitlik
/// aranır. 40.000 çevrim aynı zamanda planın D2 ölçütüdür (kayıpsız hat, ölçülmüş gecikme).
#[test]
#[ignore = "RTEMS uçuş yazılımı ve QEMU gerekir"]
fn rtems_matches_host_bit_for_bit() {
    const CYCLES: u32 = 40_000;
    let mut host = Twin::new(Scenario::default(), Backend::Host.connect().unwrap());
    let mut rtems = Twin::new(Scenario::default(), Backend::Qemu.connect().unwrap());
    let mut latency_us = Vec::new();
    let (mut detumbled, mut pointed) = (false, false);
    let mut runs = None;
    for k in 0..CYCLES {
        let a = host.step().unwrap();
        let start = Instant::now();
        let b = rtems.step().unwrap_or_else(|e| panic!("çevrim {k}: {e}"));
        latency_us.push(start.elapsed().as_micros());
        assert_eq!(a.fsw, b.fsw, "çevrim {k}");
        assert_eq!(a.state, b.state, "çevrim {k}");
        assert_eq!(a.housekeeping, b.housekeeping, "çevrim {k}");
        runs = b.housekeeping.map(|hk| hk.runs);
        detumbled |= b.fsw.mode == Mode::Detumble && b.fsw.dipole_am2 != [0.0; 3];
        pointed |= b.fsw.mode == Mode::Nadir && b.fsw.wheel_torque_nm != [0.0; 3];
    }
    assert!(
        detumbled && pointed,
        "kontrolcü hiç devreye girmedi; karşılaştırma anlamsız olurdu"
    );
    let runs = runs.unwrap();
    assert_eq!(
        (runs.adcs, runs.fdir, runs.eps, runs.tmtc),
        (CYCLES - 9, CYCLES / 2 - 4, CYCLES / 10, CYCLES / 10)
    );
    let boot = latency_us.remove(0);
    latency_us.sort_unstable();
    let at = |q: f64| latency_us[(q * (latency_us.len() - 1) as f64) as usize];
    println!(
        "açılış {} ms; gidiş-dönüş ortanca {} µs, %99 {} µs, en uzun {} µs",
        boot / 1000,
        at(0.5),
        at(0.99),
        at(1.0)
    );
}

/// Manyetometre kesilince RTEMS'teki FDIR görevi güvenli moda geçirmeli, ölçüm dönünce
/// çıkarmalı; yerin komutuna uymalı; batarya düşünce yeniden geçirmeli.
#[test]
#[ignore = "RTEMS uçuş yazılımı ve QEMU gerekir"]
fn rtems_matches_host_through_faults() {
    let mut host = Backend::Host.connect().unwrap();
    let mut rtems = Backend::Qemu.connect().unwrap();
    let (mut modes, mut faults) = (Vec::new(), Vec::new());
    let (mut answers, mut records) = (Vec::new(), Vec::new());
    for seq in 0..1_000u32 {
        let angle = seq as f32 * 0.01;
        let mag_t = if (300..400).contains(&seq) {
            [f32::NAN; 3]
        } else {
            [3e-5 * (1.0 - angle * angle / 200.0), 3e-6 * angle, 1e-5]
        };
        let sensors = SensorFrame {
            seq,
            time_us: u64::from(seq) * 100_000,
            mag_t,
            gyro: [0.0, 0.0, -0.01],
            // Güneş görünmez: yönelim kestirimi başlamaz, jiroskop denetlenmez.
            sun: None,
            position: [6.9e6, 0.0, 0.0],
            velocity: [0.0, 7.6e3, 0.0],
            wheel_speed: [0.0; 3],
            // Sonlara doğru batarya düşer: EPS görevi de arıza bildirmeli.
            battery_v: if seq < 800 { 8.0 } else { 6.5 },
            battery_a: -0.5,
            // Isıtıcı açılıp kapanır, sonra termometre susar.
            battery_c: if seq < 500 {
                6.0 + 8.0 * (seq as f32 * 0.03).cos()
            } else {
                f32::NAN
            },
            body_c: 2.0,
            radio_backlog: if seq < 720 { 1_000 } else { 100 },
        };
        let telecommand = match seq {
            200 => Some(Telecommand::Ping.encode(0)),
            210 => Packet::new(&[0x18; 40]),
            650 => Some(Telecommand::EnterSafeMode.encode(1)),
            680 => Some(Telecommand::LeaveSafeMode.encode(2)),
            // Ortasındaki kayıtlar: 30 ve 60. saniye ile aradaki olaylar.
            700 => Some(
                Telecommand::Retrieve {
                    from_us: 20_000_000,
                    to_us: 65_000_000,
                }
                .encode(3),
            ),
            _ => None,
        };
        let input = CycleInput {
            sensors,
            telecommand,
        };
        let a = host.exchange(&input).unwrap();
        let b = rtems
            .exchange(&input)
            .unwrap_or_else(|e| panic!("çevrim {seq}: {e}"));
        assert_eq!(a, b, "çevrim {seq}");
        if modes.last() != Some(&b.actuator.mode) {
            modes.push(b.actuator.mode);
        }
        for packet in b.telemetry.iter() {
            let report = decode_telemetry(packet.as_bytes()).unwrap();
            if report.recorded {
                records.push((seq, report.time_us));
                continue;
            }
            match report.telemetry {
                Telemetry::Housekeeping(hk) => {
                    if let Some(fault) = hk.fault
                        && faults.last() != Some(&fault)
                    {
                        faults.push(fault);
                    }
                }
                Telemetry::Event(_) => {}
                answer => answers.push((seq, answer)),
            }
        }
    }
    use Mode::{Boot, Detumble, Safe};
    let recovery = [Safe, Boot, Detumble];
    assert_eq!(modes[..2], [Boot, Detumble]);
    assert_eq!(modes[2..], [&recovery[..], &recovery, &[Safe]].concat());
    assert_eq!(
        faults,
        [Fault::Magnetometer, Fault::GroundCommand, Fault::LowBattery]
    );
    // Kabul ve tamamlanma üç komutta da, ping'de bir yanıt fazla, bozuk pakette bir ret.
    let count = |at| answers.iter().filter(|(seq, _)| *seq == at).count();
    assert_eq!([200, 210, 650, 680].map(count), [3, 1, 2, 2]);
    // İndirmenin kabulü hemen, tamamlanması kayıtlar bitince gelir.
    assert_eq!(answers.len(), 10);
    assert!(records.iter().all(|(seq, _)| (720..740).contains(seq)));
    assert!(records.is_sorted_by_key(|(_, time)| *time));
    let has = |time| records.iter().any(|(_, t)| *t == time);
    // İki durum; manyetometre arızasının başı ve sonu, güvenli moda girişi ve çıkışı.
    assert!(has(30_000_000) && has(60_000_000) && records.len() >= 6);
}

/// İkiz zorla kapatılsa bile (kill -9) QEMU arkada çalışmaya devam etmemeli.
#[test]
#[ignore = "RTEMS uçuş yazılımı ve QEMU gerekir"]
fn qemu_stops_when_the_twin_is_killed() {
    let mut twin = process::Command::new(env!("CARGO_BIN_EXE_twin-runner"))
        .args(["--fsw", "qemu", "--seconds", "100000"])
        .stdout(Stdio::null())
        .stderr(Stdio::null())
        .spawn()
        .unwrap();
    let parent = twin.id().to_string();
    let find = || {
        let out = process::Command::new("pgrep")
            .args(["-P", &parent, "-x", "qemu-system-aarch64"])
            .output()
            .unwrap();
        String::from_utf8(out.stdout).unwrap().trim().to_owned()
    };
    let wait = |mut done: Box<dyn FnMut() -> bool + '_>| {
        (0..100).any(|_| {
            sleep(Duration::from_millis(50));
            done()
        })
    };
    let started = wait(Box::new(|| !find().is_empty()));
    // Gözcünün de kurulmuş olması için ikizin çalışmaya başlamasını bekle.
    sleep(Duration::from_secs(1));
    let qemu = find();
    twin.kill().unwrap();
    twin.wait().unwrap();
    assert!(started && !qemu.is_empty(), "QEMU başlamadı");
    let alive = || {
        process::Command::new("kill")
            .args(["-0", &qemu])
            .stderr(Stdio::null())
            .status()
            .unwrap()
            .success()
    };
    assert!(wait(Box::new(|| !alive())), "QEMU {qemu} geride kaldı");
}

/// RTEMS'te kaydedilen oturum, QEMU olmadan bu bilgisayarda aynen oynar.
#[test]
#[ignore = "RTEMS uçuş yazılımı ve QEMU gerekir"]
fn a_session_recorded_on_rtems_replays_on_the_host() {
    let path = std::env::temp_dir().join(format!("cubesat-rtems-{}.toml", std::process::id()));
    // Uydu ayrıldığında bu istasyonun üstündedir: telsiz ve komutlar da kayda girer.
    let text = Mission::default().text;
    let text = text.replacen("latitude_deg = 39.9", "latitude_deg = 15.0", 1);
    let text = text.replacen("longitude_deg = 32.8", "longitude_deg = -20.0", 1);
    let live = Source::Mission {
        mission: Box::new(Mission::parse(&text).unwrap()),
        record: Some(path.clone()),
    };
    let link = Backend::Qemu.connect().unwrap();
    let mut session = live.start(Backend::Qemu, link).unwrap();
    for cycle in 0..5_000 {
        if cycle == 1_000 {
            let command = Action::Telecommand(Telecommand::EnterSafeMode);
            session.act(command).unwrap();
        }
        session.step().unwrap();
    }
    let digest = session.twin.digest();
    let command = session.twin.control.commands().next().unwrap().state;
    assert_eq!(command, CommandState::Completed);
    session.finish().unwrap();

    let recording = Recording::load(&path).unwrap();
    std::fs::remove_file(&path).unwrap();
    assert_eq!(recording.backend, Backend::Qemu);
    let link = Backend::Host.connect().unwrap();
    let recording = Arc::new(recording);
    let replay = Source::Replay(recording.clone());
    let mut replay = replay.start(Backend::Host, link).unwrap();
    while !replay.finished() {
        replay.step().unwrap();
    }
    assert_eq!((replay.diverged(), replay.twin.digest()), (None, digest));

    // RTEMS'te de oynar; kopyalanamadığı için geri giderken baştan başlar.
    let twin = LiveTwin::spawn(Backend::Qemu, Source::Replay(recording), 1.0);
    twin.send(Command::SetPaused(true));
    for seconds in [120.0, 30.0] {
        twin.send(Command::Seek(seconds));
        let start = Instant::now();
        loop {
            assert_eq!(twin.error(), None);
            if let Some(s) = twin.snapshot()
                && (s.sample.state.time - seconds).abs() < 0.05
            {
                assert!(matches!(s.log, Log::Replay { diverged: None, .. }));
                break;
            }
            assert!(start.elapsed() < Duration::from_secs(30));
            sleep(Duration::from_millis(5));
        }
    }
}
