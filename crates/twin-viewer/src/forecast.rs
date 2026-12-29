//! "Ya şöyle olsaydı": yerin bildiği son hâlden dallanan öngörüler ve sonradan gerçekleşen.

use bevy_egui::egui::{Color32, Grid, RichText, Ui};
use egui_plot::{Line, Plot, PlotPoints, Points, VLine};
use twin_runner::{Branch, Command, Forecast, Snapshot, Unknown, WhatIf};

use crate::Twin;
use crate::ground::mission_start;
use crate::ui::{TARGET, TRUTH, clock, fault_name};

const HOUR: f64 = 3_600.0;
const TABLE_WIDTH: f32 = 460.0;
/// Eğrilerin her noktası bir yörüngenin en düşük doluluğudur, s.
const ORBIT: f64 = 5_700.0;

fn name(what: WhatIf) -> &'static str {
    match what {
        WhatIf::Continue => "Aynen devam",
        WhatIf::TogglePayload { on: false } => "Yük kapatılırsa",
        WhatIf::TogglePayload { on: true } => "Yük açılırsa",
        WhatIf::ToggleSafeMode { on: true } => "Güvenli moda alınırsa",
        WhatIf::ToggleSafeMode { on: false } => "Göreve döndürülürse",
        WhatIf::HeaterLoss => "Isıtıcı bozulursa",
        WhatIf::WingLoss => "Bir kanat koparsa",
        WhatIf::HalfBattery => "Batarya yarıya inerse",
        WhatIf::Undamaged => "Bozulma olmasaydı",
    }
}

fn color(what: WhatIf) -> Color32 {
    match what {
        WhatIf::Continue => Color32::WHITE,
        WhatIf::TogglePayload { .. } => Color32::from_rgb(120, 200, 255),
        WhatIf::ToggleSafeMode { .. } => Color32::from_rgb(200, 150, 255),
        WhatIf::HeaterLoss => Color32::from_rgb(255, 120, 160),
        WhatIf::WingLoss => Color32::from_rgb(230, 220, 110),
        WhatIf::HalfBattery => Color32::from_rgb(255, 150, 60),
        WhatIf::Undamaged => Color32::from_gray(140),
    }
}

/// Sekme açılınca öngörü kendiliğinden istenir.
pub fn show(ui: &mut Ui, twin: &Twin, s: &Snapshot) {
    let outlook = &s.outlook;
    if outlook.forecast.is_none() && !outlook.pending {
        twin.0.send(Command::Forecast);
    }
    let Some(forecast) = &outlook.forecast else {
        ui.label(match outlook.waiting {
            Some(Unknown::TooLittleTelemetry) => {
                "Öngörü bekliyor: yörüngeyi bulacak kadar telemetri inmedi."
            }
            Some(Unknown::NotPointed) => "Öngörü bekliyor: uydu dönüyor, yönelimi izlenemiyor.",
            None => "Öngörü başlatılıyor…",
        });
        return;
    };
    let from = forecast.from_us as f64 / 1e6 - mission_start(s);
    ui.horizontal_top(|ui| {
        let highlighted = ui
            .vertical(|ui| {
                ui.set_width(TABLE_WIDTH);
                ui.horizontal(|ui| {
                    ui.small(format!("{} telemetrisinden sonraki 24 saat", clock(from)));
                    if outlook.pending {
                        ui.spinner();
                    } else if ui.small_button("Şimdiden yeniden öngör").clicked() {
                        twin.0.send(Command::Forecast);
                    }
                });
                table(ui, forecast)
            })
            .inner;
        curves(ui, s, forecast, from, highlighted);
    });
}

/// Farenin üstünde durduğu dalı döner.
fn table(ui: &mut Ui, forecast: &Forecast) -> Option<WhatIf> {
    let mut highlighted = None;
    Grid::new("ongoru").spacing([12.0, 2.0]).show(ui, |ui| {
        for title in ["Ya…", "En az dolu", "En soğuk", "Yük açık", "Güvenli mod"] {
            ui.small(title);
        }
        ui.end_row();
        for (what, branch) in &forecast.branches {
            if ui.colored_label(color(*what), name(*what)).hovered() {
                highlighted = Some(*what);
            }
            match branch {
                Some(branch) => row(ui, branch),
                None => {
                    ui.label("koşuyor…");
                }
            }
            ui.end_row();
        }
    });
    highlighted
}

fn row(ui: &mut Ui, b: &Branch) {
    let mut value = |text: String| {
        // Türkçe ondalık ayırıcı.
        let text = RichText::new(text.replace('.', ",")).monospace();
        ui.label(text.color(Color32::WHITE));
    };
    value(format!("%{:.0}", b.lowest_soc * 100.0));
    value(if b.lowest_battery_c.is_finite() {
        format!("{:.1} °C", b.lowest_battery_c)
    } else {
        "–".into()
    });
    value(format!("{:.1} sa", b.payload_time / HOUR));
    match (b.blackout, b.first_safe) {
        (Some(at), _) => ui.colored_label(TRUTH, format!("{} sonra enerji biter", clock(at))),
        (None, Some((_, fault))) => {
            let hours = format!("{:.1} sa", b.safe_time / HOUR).replace('.', ",");
            let commanded = fault == twin_runner::Fault::GroundCommand;
            let reason = if commanded {
                "komutla"
            } else {
                fault_name(fault)
            };
            let color = if commanded { TARGET } else { TRUTH };
            ui.colored_label(color, format!("{hours} · {reason}"))
        }
        (None, None) => ui.label("yok"),
    };
}

fn curves(ui: &mut Ui, s: &Snapshot, forecast: &Forecast, from: f64, highlighted: Option<WhatIf>) {
    let hours = |time: f64| (from + time) / HOUR;
    Plot::new("ongoru_egrisi")
        .x_axis_label("Görev süresi (saat)")
        .y_axis_label("Yörüngede en az (%)")
        .include_x(hours(0.0))
        .include_x(hours(forecast.duration))
        .allow_scroll(false)
        .allow_drag(false)
        .allow_zoom(false)
        .show(ui, |plot| {
            // "Aynen devam" üstte kalsın diye sondan başa çizilir.
            for (what, branch) in forecast.branches.iter().rev() {
                let Some(branch) = branch else { continue };
                let points = branch.points.iter().map(|p| (p.time, p.soc));
                let points = lowest_per_orbit(points, forecast.duration, hours);
                let width = if highlighted == Some(*what) { 3.5 } else { 1.2 };
                let line = Line::new(name(*what), points);
                plot.line(line.color(color(*what)).width(width));
            }
            let real = lowest_per_orbit(realized(s, forecast), forecast.duration, hours);
            plot.points(Points::new("Gerçekleşen", real).color(TARGET).radius(4.0));
            plot.vline(VLine::new("Şimdi", s.sample.state.time / HOUR).color(TRUTH));
        });
}

/// Dallanmadan sonra yere ulaşan telemetri: dallanmadan beri geçen süre (s) ve doluluk.
fn realized(s: &Snapshot, forecast: &Forecast) -> impl Iterator<Item = (f64, f64)> {
    let statuses = s.ground.control.archive().statuses();
    statuses.filter_map(|(time_us, hk)| {
        let time = time_us.checked_sub(forecast.from_us)? as f64 / 1e6;
        Some((time, f64::from(hk.battery_soc)))
    })
}

/// Yalnızca sonuna dek bilinen yörüngeler; süren yörüngenin en düşüğü henüz belli değildir.
fn lowest_per_orbit(
    points: impl Iterator<Item = (f64, f64)>,
    duration: f64,
    hours: impl Fn(f64) -> f64,
) -> PlotPoints<'static> {
    // Kayıtlar 30, öngörünün noktaları 60 saniyede birdir.
    const SLACK: f64 = 90.0;
    let mut lowest = vec![(f64::INFINITY, 0.0); (duration / ORBIT) as usize];
    for (time, soc) in points {
        if let Some((low, until)) = lowest.get_mut((time / ORBIT) as usize) {
            *low = soc.min(*low);
            *until = time;
        }
    }
    let known = lowest.iter().enumerate().filter_map(|(i, (low, until))| {
        let end = (i + 1) as f64 * ORBIT;
        (*until > end - SLACK).then(|| [hours(end - ORBIT / 2.0), low * 100.0])
    });
    known.collect()
}
