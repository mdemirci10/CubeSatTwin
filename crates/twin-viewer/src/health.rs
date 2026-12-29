//! Yerdeki ikizin telemetriden bulduğu değerler: tasarımla karşılaştırma ve geçmiş.

use bevy_egui::egui::{Color32, Grid, RichText, Ui};
use egui_plot::{HLine, Line, Plot, PlotPoints, Points};
use twin_runner::{Parameter, Quirks, Snapshot, Trend};

use crate::ground::mission_start;
use crate::ui::{TARGET, TRUTH, clock};

const TABLE_WIDTH: f32 = 500.0;

fn name(parameter: Parameter) -> &'static str {
    match parameter {
        Parameter::Capacity => "Batarya sığası",
        Parameter::Resistance => "İç direnç",
        Parameter::ExtraLoad => "Fazla tüketim",
        Parameter::Heater => "Isıtıcı gücü",
        Parameter::Panels => "Panel üretimi",
    }
}

fn color(parameter: Parameter) -> Color32 {
    match parameter {
        Parameter::Capacity => Color32::from_rgb(120, 200, 255),
        Parameter::Resistance => Color32::from_rgb(200, 150, 255),
        Parameter::ExtraLoad => Color32::from_rgb(255, 180, 70),
        Parameter::Heater => Color32::from_rgb(255, 120, 160),
        Parameter::Panels => Color32::from_rgb(230, 220, 110),
    }
}

fn number(parameter: Parameter, value: f64) -> String {
    match parameter {
        Parameter::Capacity => format!("{value:.2} Ah"),
        Parameter::Resistance => format!("{:.0} mΩ", value * 1e3),
        Parameter::ExtraLoad | Parameter::Heater => format!("{value:.2} W"),
        Parameter::Panels => format!("%{:.0}", value * 100.0),
    }
    // Türkçe ondalık ayırıcı.
    .replace('.', ",")
}

/// Başlangıçtaki değerinden sapanlar; yoksa hiçbir şey göstermez.
pub fn findings(ui: &mut Ui, s: &Snapshot) {
    for t in &s.ground.health.trends {
        if let (Some(since), Some((value, _))) = (t.deviates_since_us, t.current) {
            let text = format!("İkiz: {} {}", name(t.parameter), number(t.parameter, value));
            ui.colored_label(TRUTH, text);
            let since = clock(since as f64 / 1e6 - mission_start(s));
            let reference = number(t.parameter, t.reference);
            ui.small(format!("başta {reference} · {since} dolayından beri"));
        }
    }
}

pub fn show(ui: &mut Ui, s: &Snapshot) {
    let trends = &s.ground.health.trends;
    if trends.iter().all(|t| t.estimates.is_empty()) {
        ui.label("İkiz henüz bir şey bulamadı: en az bir yörüngelik telemetri inmeli.");
        return;
    }
    ui.horizontal_top(|ui| {
        ui.vertical(|ui| {
            ui.set_width(TABLE_WIDTH);
            table(ui, trends, mission_start(s));
            quirks(ui, &s.ground.health.quirks);
        });
        history(ui, trends, mission_start(s));
    });
}

fn table(ui: &mut Ui, trends: &[Trend], start: f64) {
    let value = |text: String| RichText::new(text).monospace().color(Color32::WHITE);
    Grid::new("ikiz").spacing([14.0, 6.0]).show(ui, |ui| {
        for title in ["Değer", "Tasarım", "Başta", "Bulunan", "Son ölçüm", ""] {
            ui.small(title);
        }
        ui.end_row();
        for t in trends {
            ui.colored_label(color(t.parameter), name(t.parameter));
            ui.label(value(number(t.parameter, t.design)));
            ui.label(value(number(t.parameter, t.reference)));
            match (t.current, t.estimates.last()) {
                (Some((current, _)), Some(last)) => {
                    ui.label(value(number(t.parameter, current)));
                    ui.label(value(clock(last.end_us as f64 / 1e6 - start)));
                    if t.deviates_since_us.is_some() {
                        ui.colored_label(TRUTH, "SAPMA");
                    } else {
                        ui.colored_label(TARGET, "olağan");
                    }
                }
                _ => {
                    ui.label("-");
                    ui.label("-");
                    ui.label("ölçülemedi");
                }
            }
            ui.end_row();
        }
    });
}

/// Sapma sayılmayan ama hesaba katılan özellikler.
fn quirks(ui: &mut Ui, q: &Quirks) {
    ui.small(format!(
        "Hesaba katılan: akım ölçümü sapması {:+.0} mA, batarya kutuplanması {:.0} mΩ",
        q.current_offset * 1e3,
        q.polarization * 1e3
    ));
}

/// Bütün değerler tek ölçekte: 1, olağan farkın sınırıdır. Renkler tablodakilerdir.
fn history(ui: &mut Ui, trends: &[Trend], start: f64) {
    Plot::new("ikiz_gecmisi")
        .x_axis_label("Görev süresi (saat)")
        .y_axis_label("Sapma (±1: sınır)")
        .include_y(-2.0)
        .include_y(2.0)
        .include_x(0.0)
        .allow_scroll(false)
        .allow_drag(false)
        .allow_zoom(false)
        .show(ui, |plot| {
            for limit in [-1.0, 1.0] {
                plot.hline(HLine::new("Sınır", limit).color(TARGET));
            }
            for t in trends.iter().filter(|t| !t.estimates.is_empty()) {
                let points = || -> PlotPoints {
                    let point = |e: &twin_runner::Estimate| {
                        let middle = (e.start_us + e.end_us) as f64 / 2e6 - start;
                        [middle / 3_600.0, (e.value - t.reference) / t.tolerance]
                    };
                    t.estimates.iter().map(point).collect()
                };
                let (name, color) = (name(t.parameter), color(t.parameter));
                plot.line(Line::new(name, points()).color(color));
                plot.points(Points::new(name, points()).color(color).radius(2.5));
            }
        });
}
