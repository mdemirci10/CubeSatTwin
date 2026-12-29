//! Yer istasyonunun bildiği geçmiş ve öngördüğü geçişler, tek zaman ekseninde. Boş yerler
//! yerin bilmediği zamanlardır; kayıtlar indikçe dolar.

use bevy_egui::egui::{
    Align2, Color32, CornerRadius, FontId, Painter, Pos2, Rect, Sense, Stroke, Ui, vec2,
};
use twin_runner::{AlarmKind, Fault, Mode, Segment, Snapshot};

use crate::ground::{alarm_name, mission_start};
use crate::ui::{TARGET, clock, fault_name, mode_name};

const HOUR: f64 = 3_600.0;
/// Çizelge şimdiden bu kadar geriye ve ileriye gider, s.
const PAST: f64 = 24.0 * HOUR;
const FUTURE: f64 = 12.0 * HOUR;
const LABELS: f32 = 90.0;
const ROW: f32 = 28.0;

const RED: Color32 = Color32::from_rgb(200, 60, 50);
const AMBER: Color32 = Color32::from_rgb(200, 130, 40);
const GREEN: Color32 = Color32::from_rgb(50, 130, 70);
const UNKNOWN: Color32 = Color32::from_gray(38);

/// Çizelgedeki bir dilim; süreler görev süresiyle, s.
struct Bar {
    start: f64,
    end: f64,
    color: Color32,
    text: String,
}

pub fn show(ui: &mut Ui, s: &Snapshot) {
    let now = s.sample.state.time;
    let start = (now - PAST).max(0.0);
    let end = now + FUTURE;
    let size = vec2(ui.available_width(), 5.0 * ROW + 22.0);
    let (response, painter) = ui.allocate_painter(size, Sense::hover());
    let area = response.rect;
    let chart = Rect::from_min_max(area.min + vec2(LABELS, 0.0), area.max - vec2(8.0, 22.0));
    let x = |t: f64| {
        let share = ((t - start) / (end - start)).clamp(0.0, 1.0);
        chart.left() + share as f32 * chart.width()
    };
    let font = FontId::proportional(12.0);
    let text = Color32::from_gray(205);

    let rows = [
        ("Görüş", contacts(s, now)),
        ("Mod", from_segments(s, &s.ground.modes, |m| Some(mode(m)))),
        ("Arıza", from_segments(s, &s.ground.faults, fault)),
        ("Faydalı yük", from_segments(s, &s.ground.payload, payload)),
        ("Sınır alarmı", limit_alarms(s, now)),
    ];
    let pointer = response.hover_pos();
    let mut hovered = None;
    for (i, (name, bars)) in rows.iter().enumerate() {
        let top = chart.top() + i as f32 * ROW;
        let line = |from, to| {
            Rect::from_min_max(Pos2::new(from, top + 4.0), Pos2::new(to, top + ROW - 4.0))
        };
        let label = Pos2::new(area.left() + 4.0, top + ROW / 2.0);
        painter.text(label, Align2::LEFT_CENTER, name, font.clone(), text);
        painter.rect_filled(line(chart.left(), x(now)), CornerRadius::ZERO, UNKNOWN);
        for bar in bars.iter().filter(|b| b.end >= start && b.start <= end) {
            let rect = line(x(bar.start), x(bar.end).max(x(bar.start) + 1.5));
            painter.rect_filled(rect, CornerRadius::ZERO, bar.color);
            write_inside(&painter, rect, &bar.text, &font);
            // İnce dilimler de fareyle bulunabilsin.
            if pointer.is_some_and(|p| rect.expand2(vec2(2.0, 4.0)).contains(p)) {
                let span = format!("{} – {}", clock(bar.start), clock(bar.end));
                hovered = Some(format!("{}\n{span}", bar.text));
            }
        }
    }
    hours(&painter, chart, start, end, &x);
    let line = Stroke::new(1.5, Color32::WHITE);
    painter.vline(x(now), chart.y_range(), line);
    if let Some(text) = hovered {
        response.on_hover_text_at_pointer(text);
    }
}

fn write_inside(painter: &Painter, rect: Rect, text: &str, font: &FontId) {
    let galley = painter.layout_no_wrap(text.into(), font.clone(), Color32::WHITE);
    if galley.size().x + 6.0 < rect.width() {
        painter.galley(rect.center() - galley.size() / 2.0, galley, Color32::WHITE);
    }
}

fn hours(painter: &Painter, chart: Rect, start: f64, end: f64, x: &impl Fn(f64) -> f32) {
    let step = 3.0 * HOUR;
    let mut t = (start / step).ceil() * step;
    while t < end {
        let line = Stroke::new(0.5, Color32::from_gray(90));
        painter.vline(x(t), chart.y_range(), line);
        painter.text(
            Pos2::new(x(t), chart.bottom() + 3.0),
            Align2::CENTER_TOP,
            format!("{:.0}. saat", t / HOUR),
            FontId::proportional(11.0),
            Color32::from_gray(160),
        );
        t += step;
    }
}

fn contacts(s: &Snapshot, now: f64) -> Vec<Bar> {
    let past = s.ground.control.contacts().map(|(start, end)| Bar {
        start,
        end,
        color: TARGET,
        text: "Görüş".into(),
    });
    let ahead = s.passes.iter().filter(|p| p.end > now).map(|p| Bar {
        start: p.start.max(now),
        end: p.end,
        color: Color32::from_rgb(70, 120, 170),
        text: format!(
            "Öngörülen geçiş, en çok {:.0}°",
            p.maximum_elevation.to_degrees()
        ),
    });
    past.chain(ahead).collect()
}

fn from_segments<T: Copy>(
    s: &Snapshot,
    segments: &[Segment<T>],
    style: impl Fn(T) -> Option<(Color32, String)>,
) -> Vec<Bar> {
    let start = mission_start(s);
    let bar = |segment: &Segment<T>| {
        let (color, text) = style(segment.value)?;
        Some(Bar {
            start: segment.start_us as f64 / 1e6 - start,
            end: segment.end_us as f64 / 1e6 - start,
            color,
            text,
        })
    };
    segments.iter().filter_map(bar).collect()
}

fn mode(mode: Mode) -> (Color32, String) {
    let color = match mode {
        Mode::Boot => Color32::from_gray(110),
        Mode::Detumble => AMBER,
        Mode::Sun => Color32::from_rgb(150, 130, 30),
        Mode::Nadir => GREEN,
        Mode::Safe => RED,
    };
    (color, mode_name(mode).into())
}

fn fault(fault: Option<Fault>) -> Option<(Color32, String)> {
    Some(match fault {
        None => (GREEN, "Yok".into()),
        Some(Fault::GroundCommand) => (AMBER, "Güvenli modu yer istedi".into()),
        Some(f) => (RED, fault_name(f).into()),
    })
}

fn payload(on: bool) -> Option<(Color32, String)> {
    Some(if on {
        (GREEN, "Açık".into())
    } else {
        (Color32::from_gray(80), "Kapalı".into())
    })
}

/// Arızalar kendi satırındadır; burada yalnızca yerin sınırları vardır.
fn limit_alarms(s: &Snapshot, now: f64) -> Vec<Bar> {
    let start = mission_start(s);
    let alarms = s.ground.alarms.iter();
    let alarms = alarms.filter(|a| !matches!(a.kind, AlarmKind::Fault(_)));
    let bar = |a: &twin_runner::Alarm| Bar {
        start: a.start_us as f64 / 1e6 - start,
        end: a.end_us.map_or(now, |t| t as f64 / 1e6 - start),
        color: if a.acknowledged { AMBER } else { RED },
        text: alarm_name(a.kind),
    };
    alarms.map(bar).collect()
}
