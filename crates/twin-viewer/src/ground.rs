//! Görev kontrol paneli. Uydu hakkında yalnızca telsizden geleni gösterir; anten yönü ve
//! geçiş zamanları yer istasyonunun yörünge bilgisinden gelir.

use std::cmp::Reverse;

use bevy_egui::egui::{Color32, RichText, ScrollArea, Ui};
use twin_runner::{
    Action, AlarmKind, Command, CommandState, Event, Fault, Log, Rejection, Snapshot, Telecommand,
};

use crate::ui::{TARGET, TRUTH, clock, fault_name, mode_name, table};
use crate::{Twin, health};

const WAITING: Color32 = Color32::from_rgb(255, 180, 70);

pub fn panel(ui: &mut Ui, twin: &Twin, s: &Snapshot) {
    ui.label(format!("Yer istasyonu · {}", s.station_name));
    contact(ui, s);
    ui.separator();
    alarms(ui, twin, s);
    health::findings(ui, s);
    ui.separator();
    telemetry(ui, s);
    ui.separator();
    command_buttons(ui, twin, s);
    ScrollArea::vertical().show(ui, |ui| {
        ui.set_width(ui.available_width());
        commands(ui, s);
        ui.separator();
        events(ui, s);
    });
}

fn contact(ui: &mut Ui, s: &Snapshot) {
    let now = s.sample.state.time;
    let look = &s.sample.look;
    let title = |text, color| RichText::new(text).color(color).strong().size(15.0);
    if s.sample.in_contact {
        ui.label(title("GÖRÜŞ VAR", TARGET));
        let left = s.passes.first().map_or(0.0, |p| p.end - now);
        let rows = [
            ("Kalan süre", clock(left)),
            (
                "Yükseklik / yön",
                format!(
                    "{:.0}° / {:.0}°",
                    look.elevation.to_degrees(),
                    look.azimuth.to_degrees()
                ),
            ),
            ("Uzaklık", format!("{:.0} km", look.range / 1e3)),
        ];
        table(ui, "gorus", &rows);
    } else {
        ui.label(title("GÖRÜŞ YOK", WAITING));
        // Süren geçişin öngörüsü birkaç saniye erken bitmiş olabilir.
        match s.passes.iter().find(|p| p.start > now) {
            Some(p) => {
                let rows = [
                    ("Sıradaki geçiş", format!("{} sonra", clock(p.start - now))),
                    ("Süresi", clock(p.end - p.start)),
                    (
                        "En yüksek",
                        format!("{:.0}°", p.maximum_elevation.to_degrees()),
                    ),
                ];
                table(ui, "gorus", &rows);
            }
            None => {
                ui.label("Yakında geçiş yok");
            }
        }
    }
    let pass = s.ground.control.pass();
    let name = if s.sample.in_contact {
        "Bu geçişte"
    } else {
        "Son geçişte"
    };
    let text = format!("{name}: {} paket geldi, {} kayıp", pass.received, pass.lost);
    ui.small(text);
}

/// Görevin başlangıcı, uydunun saatiyle (J2000'den beri s).
pub fn mission_start(s: &Snapshot) -> f64 {
    s.days * 86_400.0 - s.sample.state.time
}

pub fn alarm_name(kind: AlarmKind) -> String {
    match kind {
        AlarmKind::Fault(f) => format!("Arıza: {}", fault_name(f)),
        AlarmKind::BatteryCharge => "Batarya %50 altında".into(),
        AlarmKind::BatteryTemperature => "Batarya sıcaklığı sınırda".into(),
    }
}

fn alarms(ui: &mut Ui, twin: &Twin, s: &Snapshot) {
    let alarms = &s.ground.alarms;
    let new = alarms.iter().filter(|a| !a.acknowledged).count();
    ui.horizontal(|ui| {
        if new > 0 {
            let text = RichText::new(format!("{new} yeni alarm")).color(TRUTH);
            ui.label(text.strong());
            if !replaying(s) && ui.small_button("Gördüm").clicked() {
                twin.0.send(Command::Act(Action::AcknowledgeAlarms));
            }
        } else if alarms.is_empty() {
            ui.label("Alarm yok");
        } else {
            ui.label("Yeni alarm yok");
        }
    });
    // Görülmemişler, sonra sürenler, sonra en yeniler.
    let mut order: Vec<_> = alarms.iter().collect();
    order.sort_by_key(|a| (a.acknowledged, a.end_us.is_some(), Reverse(a.start_us)));
    let start = mission_start(s);
    let at = |time_us: u64| clock(time_us as f64 / 1e6 - start);
    for a in order.iter().take(5) {
        let color = if a.acknowledged { Color32::GRAY } else { TRUTH };
        ui.colored_label(color, alarm_name(a.kind));
        let end = a.end_us.map_or("sürüyor".into(), at);
        ui.small(format!("{} – {end}", at(a.start_us)));
    }
    if order.len() > 5 {
        ui.small(format!("ve {} alarm daha", order.len() - 5));
    }
}

fn telemetry(ui: &mut Ui, s: &Snapshot) {
    let Some(status) = s.ground.control.status() else {
        ui.label("Uydudan henüz telemetri gelmedi");
        return;
    };
    let age = s.sample.state.time - status.received_at;
    let (text, color) = if age < 5.0 {
        ("Telemetri canlı".into(), TARGET)
    } else {
        (format!("Son telemetri {} önce", clock(age)), WAITING)
    };
    ui.colored_label(color, text);
    let hk = &status.housekeeping;
    let rows = [
        ("Mod", mode_name(hk.mode).into()),
        ("Arıza", hk.fault.map_or("Yok", fault_name).into()),
        (
            "Batarya",
            format!(
                "%{:.0}  {}",
                hk.battery_soc * 100.0,
                hk.battery_c.map_or("– °C".into(), |c| format!("{c:.1} °C"))
            ),
        ),
        (
            "Yönelme sapması",
            hk.pointing_error
                .map_or("–".into(), |e| format!("{:.2}°", e.to_degrees())),
        ),
        (
            "Faydalı yük",
            match (hk.payload_enabled, hk.payload_on) {
                (false, _) => "Yer kapattı",
                (true, true) => "Açık",
                (true, false) => "Kapalı",
            }
            .into(),
        ),
        (
            "Komut",
            format!(
                "{} kabul, {} ret",
                hk.accepted_commands, hk.rejected_commands
            ),
        ),
        ("Uydudaki kayıt", {
            let (received, stored) = s.ground.control.records();
            let state = if s.ground.control.is_retrieving() {
                ", iniyor"
            } else {
                ""
            };
            format!("{received}/{stored} yerde{state}")
        }),
    ];
    table(ui, "telemetri", &rows);
}

fn command_name(command: Telecommand) -> &'static str {
    match command {
        Telecommand::Ping => "Bağlantıyı sına",
        Telecommand::EnterSafeMode => "Güvenli moda al",
        Telecommand::LeaveSafeMode => "Göreve döndür",
        Telecommand::EnablePayload => "Yükü aç",
        Telecommand::DisablePayload => "Yükü kapat",
        Telecommand::ClearFaults => "Arızaları sil",
        Telecommand::Retrieve { .. } => "Kayıtları indir",
    }
}

fn replaying(s: &Snapshot) -> bool {
    matches!(s.log, Log::Replay { .. })
}

fn command_buttons(ui: &mut Ui, twin: &Twin, s: &Snapshot) {
    ui.label("Komutlar");
    if replaying(s) {
        ui.small("Oynatmada işlemler kayıttan gelir.");
        return;
    }
    ui.horizontal_wrapped(|ui| {
        for command in Telecommand::ALL {
            if ui.button(command_name(command)).clicked() {
                twin.0.send(Command::Act(Action::Telecommand(command)));
            }
        }
    });
    let mut states = s.ground.control.commands().map(|c| c.state);
    if states.any(|c| c == CommandState::Waiting) {
        ui.horizontal(|ui| {
            ui.small("Bekleyenler görüş başlayınca gider.");
            if ui.small_button("Vazgeç").clicked() {
                twin.0.send(Command::Act(Action::CancelWaiting));
            }
        });
    }
}

fn commands(ui: &mut Ui, s: &Snapshot) {
    for c in s.ground.control.commands().rev().take(8) {
        let (state, color) = match c.state {
            CommandState::Waiting => ("bekliyor", WAITING),
            CommandState::Sent { .. } => ("gönderildi", WAITING),
            CommandState::Accepted { .. } => ("alındı", WAITING),
            CommandState::Completed => ("tamamlandı", TARGET),
            CommandState::Rejected(reason) => (rejection(reason), TRUTH),
            CommandState::NoReply => ("yanıt gelmedi", TRUTH),
        };
        ui.horizontal(|ui| {
            ui.label(command_name(c.command));
            ui.colored_label(color, state);
            if c.attempts > 1 {
                ui.small(format!("{}. deneme", c.attempts));
            }
        });
    }
}

fn rejection(reason: Rejection) -> &'static str {
    match reason {
        Rejection::Malformed => "ret: bozuk paket",
        Rejection::WrongApid => "ret: yanlış adres",
        Rejection::UnknownService => "ret: bilinmeyen servis",
        Rejection::UnknownFunction => "ret: bilinmeyen işlev",
        Rejection::InvalidRange => "ret: geçersiz aralık",
    }
}

fn events(ui: &mut Ui, s: &Snapshot) {
    ui.label("Uydudan gelen olaylar");
    let events = s.ground.control.archive().events();
    if events.is_empty() {
        ui.small("Henüz yok");
    }
    let start = mission_start(s);
    for e in events.iter().rev().take(30) {
        let text = match e.event {
            Event::ModeChanged { to, .. } => format!("Mod: {}", mode_name(to)),
            Event::FaultRaised(Fault::GroundCommand) => "Güvenli mod isteği uygulandı".into(),
            Event::FaultCleared(Fault::GroundCommand) => "Güvenli mod isteği kalktı".into(),
            Event::FaultRaised(f) => format!("Arıza: {}", fault_name(f)),
            Event::FaultCleared(f) => format!("Arıza geçti: {}", fault_name(f)),
        };
        let color = if e.event.is_severe() {
            TRUTH
        } else {
            Color32::WHITE
        };
        ui.horizontal(|ui| {
            ui.monospace(clock(e.time_us as f64 / 1e6 - start));
            ui.colored_label(color, text);
        });
    }
}
