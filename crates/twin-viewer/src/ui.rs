//! Durum paneli, koşu denetimleri, grafikler ve pencerenin yerleşimi.

use bevy::camera::visibility::RenderLayers;
use bevy::camera::{CameraOutputMode, Viewport};
use bevy::prelude::*;
use bevy::render::render_resource::BlendState;
use bevy_egui::{
    EguiContexts, EguiGlobalSettings, EguiPlugin, EguiPrimaryContextPass, PrimaryEguiContext, egui,
};
use egui::{Color32, LayerId, RichText, Ui, UiBuilder};
use egui_plot::{Corner, HLine, Legend, Line, Plot, PlotPoints, uniform_grid_spacer};
use twin_runner::{Backend, Command, Fault, HistoryPoint, Log, Mode, Snapshot};

use crate::camera::{Focus, OrbitCamera, WorldCamera};
use crate::{Controls, Twin, forecast, ground, health, timeline};

pub const MIN_SPEED: f64 = 1.0;
pub const MAX_SPEED: f64 = 1_000.0;
/// Görüş varken en yüksek hız: on dakikalık geçiş yarım dakika sürer.
pub const CONTACT_SPEED: f64 = 20.0;

pub const TRUTH: Color32 = Color32::from_rgb(255, 99, 71);
pub const TARGET: Color32 = Color32::from_rgb(110, 220, 130);
const ESTIMATE: Color32 = Color32::from_rgb(120, 200, 255);
const BODY: Color32 = Color32::from_rgb(190, 190, 200);
const WINGS: Color32 = Color32::from_rgb(255, 200, 80);

/// Yönelme grafiğinin üst sınırı, derece.
const POINTING_TOP: f64 = 6.0;

#[derive(Clone, Copy, PartialEq, Eq)]
pub enum PlotKind {
    Rate,
    Pointing,
    Battery,
    Temperature,
    /// Yer istasyonunun bildiği geçmiş ve sıradaki geçişler.
    Timeline,
    /// Yerdeki ikizin telemetriden bulduğu değerler.
    Health,
    /// Yerin bildiği son hâlden dallanan öngörüler.
    Forecast,
}

pub fn plugin(app: &mut App) {
    app.add_plugins(EguiPlugin::default())
        .add_systems(Startup, setup)
        .add_systems(EguiPrimaryContextPass, draw);
}

/// Arayüzün kendi kamerası vardır; 3B kamera yalnızca panellerin bıraktığı alana çizer.
fn setup(mut commands: Commands, mut settings: ResMut<EguiGlobalSettings>) {
    settings.auto_create_primary_context = false;
    commands.spawn((
        PrimaryEguiContext,
        Camera2d,
        RenderLayers::none(),
        Camera {
            order: 1,
            output_mode: CameraOutputMode::Write {
                blend_state: Some(BlendState::ALPHA_BLENDING),
                clear_color: ClearColorConfig::None,
            },
            clear_color: ClearColorConfig::Custom(Color::NONE),
            ..default()
        },
    ));
}

fn draw(
    mut contexts: EguiContexts,
    twin: Res<Twin>,
    mut controls: ResMut<Controls>,
    mut orbit: ResMut<OrbitCamera>,
    mut camera: Single<&mut Camera, With<WorldCamera>>,
) -> Result {
    let ctx = contexts.ctx_mut()?;
    let snapshot = twin.0.snapshot();
    ctx.global_style_mut(|style| style.visuals.override_text_color = Some(Color32::from_gray(205)));
    let area = UiBuilder::new()
        .layer_id(LayerId::background())
        .max_rect(ctx.viewport_rect());
    let mut root = Ui::new(ctx.clone(), "root".into(), area);

    let left = egui::Panel::left("durum")
        .resizable(false)
        .exact_size(300.0)
        .show(&mut root, |ui| {
            ui.add_space(8.0);
            backend_badge(ui, twin.0.backend);
            if let Some(s) = &snapshot {
                log_badge(ui, s);
            }
            ui.small("Gerçek durum (yer istasyonu bunu görmez)");
            ui.separator();
            if let Some(error) = twin.0.error() {
                ui.colored_label(Color32::LIGHT_RED, error);
            } else if let Some(s) = &snapshot {
                status(ui, s);
            } else {
                ui.horizontal(|ui| {
                    ui.spinner();
                    ui.label("Uçuş yazılımı başlatılıyor…");
                });
            }
            ui.separator();
            run_controls(ui, &twin, &mut controls, snapshot.as_ref());
            ui.separator();
            view_controls(ui, &mut orbit);
        });
    let right = egui::Panel::right("yer")
        .resizable(false)
        .exact_size(310.0)
        .show(&mut root, |ui| {
            ui.add_space(8.0);
            if let Some(s) = &snapshot {
                ground::panel(ui, &twin, s);
            }
        });
    let bottom = egui::Panel::bottom("grafik")
        .resizable(false)
        .default_size(220.0)
        .show(&mut root, |ui| {
            ui.add_space(4.0);
            if let Some(s) = &snapshot {
                replay_bar(ui, &twin, &mut controls, s);
            }
            plot_tabs(ui, &mut controls.plot);
            match (controls.plot, &snapshot) {
                (PlotKind::Timeline, Some(s)) => timeline::show(ui, s),
                (PlotKind::Health, Some(s)) => health::show(ui, s),
                (PlotKind::Forecast, Some(s)) => forecast::show(ui, &twin, s),
                (PlotKind::Timeline | PlotKind::Health | PlotKind::Forecast, None) => {}
                (kind, _) => history_plot(ui, &twin, kind),
            }
        });

    // Kayıt kipinde yüzey pencere değildir; ölçü arayüzün çizdiği alandan alınır.
    let scale = ctx.pixels_per_point();
    let whole = ctx.viewport_rect().size() * scale;
    let x = left.response.rect.width() * scale;
    let width = whole.x - x - right.response.rect.width() * scale;
    let height = whole.y - bottom.response.rect.height() * scale;
    camera.viewport = Some(Viewport {
        physical_position: UVec2::new(x.min(whole.x - 1.0) as u32, 0),
        physical_size: UVec2::new(width.max(1.0) as u32, height.max(1.0) as u32),
        ..default()
    });
    Ok(())
}

/// Sonucun nereden geldiği her zaman görünür; Mac'teki koşu RTEMS sonucu sanılmamalı.
fn backend_badge(ui: &mut Ui, backend: Backend) {
    ui.label("Uçuş yazılımı");
    let (text, color) = match backend {
        Backend::Host => (
            "Mac'te çalışıyor (RTEMS yok)",
            Color32::from_rgb(255, 180, 70),
        ),
        Backend::Qemu => ("RTEMS · QEMU Cortex-A72", Color32::from_rgb(110, 220, 130)),
    };
    ui.label(RichText::new(text).color(color).strong().size(15.0));
}

/// Kaydedilen dosya ya da oynatmanın kayıtla aynı olup olmadığı.
fn log_badge(ui: &mut Ui, s: &Snapshot) {
    match &s.log {
        Log::None => {}
        Log::Recording(path) => {
            let name = path.file_name().unwrap_or_default().to_string_lossy();
            ui.colored_label(TRUTH, format!("Kaydediliyor: {name}"));
        }
        Log::Replay {
            recording,
            diverged,
            ..
        } => {
            let source = match recording.backend {
                Backend::Host => "Mac",
                Backend::Qemu => "RTEMS",
            };
            ui.label(RichText::new(format!("KAYIT OYNATILIYOR ({source} kaydı)")).strong());
            match diverged {
                None => ui.colored_label(TARGET, "Şu ana kadar kayıtla bit bit aynı"),
                Some(at) => {
                    ui.colored_label(TRUTH, format!("{} itibarıyla kayıttan farklı", clock(*at)))
                }
            };
        }
    }
}

/// Kaydın bütününde gezinme. Çizgiler operatörün işlemleridir.
fn replay_bar(ui: &mut Ui, twin: &Twin, controls: &mut Controls, s: &Snapshot) {
    let Log::Replay {
        recording, seeking, ..
    } = &s.log
    else {
        return;
    };
    let end = recording.duration();
    let now = s.sample.state.time;
    ui.horizontal(|ui| {
        let mut at = controls.dragged.or(*seeking).unwrap_or(now);
        let state = if now >= end { " · bitti" } else { "" };
        let text = format!("{} / {}{state}", clock(at), clock(end));
        // Yazı değişince çubuk oynamasın.
        ui.add_sized(
            [190.0, 18.0],
            egui::Label::new(RichText::new(text).monospace()),
        );
        ui.spacing_mut().slider_width = ui.available_width() - 12.0;
        let slider = egui::Slider::new(&mut at, 0.0..=end).show_value(false);
        let bar = ui.add(slider);
        // Çubuğun topuzu uçlarda yarıçapı kadar içeridedir.
        let track = bar.rect.shrink2(egui::vec2(bar.rect.height() / 2.5, 0.0));
        for (cycle, _) in &recording.actions {
            let share = (f64::from(*cycle) / 10.0 / end) as f32;
            let x = track.left() + share * track.width();
            let line = egui::Stroke::new(1.5, Color32::from_rgb(255, 180, 70));
            ui.painter().vline(x, bar.rect.y_range(), line);
        }
        if bar.dragged() {
            controls.dragged = Some(at);
        } else if bar.drag_stopped() || bar.changed() {
            controls.dragged = None;
            twin.0.send(Command::Seek(at));
        }
    });
}

pub fn mode_name(mode: Mode) -> &'static str {
    match mode {
        Mode::Boot => "Açılış",
        Mode::Detumble => "Dönüş söndürme",
        Mode::Sun => "Güneş'e yönelme",
        Mode::Nadir => "Dünya'ya yönelme",
        Mode::Safe => "Güvenli mod",
    }
}

pub fn fault_name(fault: Fault) -> &'static str {
    match fault {
        Fault::Magnetometer => "Manyetometre",
        Fault::Control => "Kontrol çıktısı",
        Fault::LowBattery => "Batarya kritik",
        Fault::BatterySensor => "Batarya ölçümü",
        Fault::BatteryTemperature => "Batarya sıcaklığı",
        Fault::Wheel => "Tepki tekeri",
        Fault::Gyro => "Jiroskop",
        Fault::GroundCommand => "Yok, yer istedi",
    }
}

pub fn clock(seconds: f64) -> String {
    let t = seconds.max(0.0) as u64;
    format!("{:02}:{:02}:{:02}", t / 3600, t / 60 % 60, t % 60)
}

pub fn table(ui: &mut Ui, id: &str, rows: &[(&str, String)]) {
    egui::Grid::new(id)
        .num_columns(2)
        .spacing([14.0, 5.0])
        .show(ui, |ui| {
            for (name, value) in rows {
                ui.label(*name);
                // Türkçe ondalık ayırıcı.
                let value = value.replace('.', ",");
                ui.label(RichText::new(value).monospace().color(Color32::WHITE));
                ui.end_row();
            }
        });
}

fn status(ui: &mut Ui, s: &Snapshot) {
    let state = &s.sample.state;
    let fsw = &s.sample.fsw;
    let power = &state.power;
    let fault = s.sample.housekeeping.and_then(|hk| hk.fault);
    let rows = [
        ("Mod", mode_name(fsw.mode).into()),
        ("Arıza", fault.map_or("Yok", fault_name).into()),
        ("Görev süresi", clock(state.time)),
        (
            "Gerçek dönüş",
            format!("{:.2} °/s", state.rate.norm().to_degrees()),
        ),
        (
            "Kestirilen dönüş",
            format!("{:.2} °/s", fsw.rate_estimate.to_degrees()),
        ),
        (
            "Yönelme sapması",
            s.sample
                .pointing_error
                .map_or("–".into(), |e| format!("{:.2}°", e.to_degrees())),
        ),
        (
            "Kestirim hatası",
            s.sample
                .attitude_error
                .map_or("–".into(), |e| format!("{:.2}°", e.to_degrees())),
        ),
        ("Tekerler", {
            let [x, y, z] = (state.wheel_momentum / s.max_wheel_momentum * 100.0).into();
            format!("{x:+.1} {y:+.1} {z:+.1} %")
        }),
        ("Tork çubukları", {
            let [x, y, z] = fsw.dipole_am2;
            format!("{x:+.2} {y:+.2} {z:+.2} A·m²")
        }),
        (
            "Batarya",
            // Boş bataryada gerçek uydu kapanır; burada uçuş yazılımı çalışmayı sürdürür.
            if power.unserved > 0.0 {
                "BOŞ, yük beslenemiyor".into()
            } else {
                format!("%{:.0}  {:.2} V", power.soc * 100.0, power.battery_voltage)
            },
        ),
        (
            "Üretim / yük",
            format!("{:.1} / {:.1} W", power.generation, power.load),
        ),
        (
            "Batarya sıcaklığı",
            format!(
                "{:.1} °C{}",
                state.thermal.battery,
                match (fsw.heater_on, s.heater_lost) {
                    (true, true) => "  ısıtıcı bozuk",
                    (true, false) => "  ısıtılıyor",
                    (false, _) => "",
                }
            ),
        ),
        (
            "Gövde / kanat",
            format!("{:.0} / {:.0} °C", state.thermal.body, state.thermal.wings),
        ),
        (
            "Faydalı yük",
            if fsw.payload_on { "Açık" } else { "Kapalı" }.into(),
        ),
        (
            "İrtifa",
            format!(
                "{:.0} km",
                (state.position.norm() - sim_core::EARTH_RADIUS) / 1e3
            ),
        ),
        (
            "Manyetik alan",
            format!("{:.1} µT", s.field_eci.norm() * 1e6),
        ),
        (
            "Aydınlanma",
            if s.eclipse {
                "Dünya'nın gölgesinde"
            } else {
                "Güneşte"
            }
            .into(),
        ),
    ];
    table(ui, "gercek", &rows);
}

fn run_controls(ui: &mut Ui, twin: &Twin, controls: &mut Controls, s: Option<&Snapshot>) {
    ui.label("Zaman hızı");
    let slider = egui::Slider::new(&mut controls.speed, MIN_SPEED..=MAX_SPEED)
        .logarithmic(true)
        .fixed_decimals(0)
        .suffix("×");
    ui.add(slider);
    ui.checkbox(
        &mut controls.slow_in_contact,
        format!("Görüş varken en çok {CONTACT_SPEED:.0}×"),
    );
    let in_contact = s.is_some_and(|s| s.sample.in_contact);
    let speed = if controls.slow_in_contact && in_contact {
        controls.speed.min(CONTACT_SPEED)
    } else {
        controls.speed
    };
    if speed != controls.sent_speed {
        controls.sent_speed = speed;
        twin.0.send(Command::SetSpeed(speed));
    }
    if let Some(s) = s
        && !controls.paused
        && s.achieved_speed > 0.0
        && s.achieved_speed < 0.9 * controls.sent_speed
    {
        ui.small(format!("Ulaşılabilen: {:.0}×", s.achieved_speed));
    }
    ui.horizontal(|ui| {
        if ui
            .button(if controls.paused {
                "Devam et"
            } else {
                "Duraklat"
            })
            .clicked()
        {
            controls.paused = !controls.paused;
            twin.0.send(Command::SetPaused(controls.paused));
        }
        if ui.button("Baştan başlat").clicked() {
            twin.0.send(Command::Reset);
        }
    });
}

fn view_controls(ui: &mut Ui, orbit: &mut OrbitCamera) {
    ui.label("Görünüm");
    ui.horizontal(|ui| {
        for (focus, name) in [(Focus::Satellite, "Uydu"), (Focus::Earth, "Dünya")] {
            if ui.selectable_label(orbit.focus == focus, name).clicked() {
                orbit.look_at(focus);
            }
        }
    });
    ui.small("Sürükle: döndür · Tekerlek: yakınlaştır");
    if orbit.focus == Focus::Satellite && orbit.distance < 1.0e4 {
        ui.colored_label(TRUTH, "➡ Dönüş ekseni ve hızı");
        ui.colored_label(Color32::from_rgb(0, 191, 255), "➡ Manyetik alan");
        ui.colored_label(Color32::GOLD, "➡ Güneş");
        ui.colored_label(Color32::WHITE, "➡ Kamera");
        ui.colored_label(Color32::GREEN, "➡ Yer istasyonu (görüş varken)");
    }
}

/// Bir grafikteki çizgi: adı, rengi ve kayıttaki değeri. NaN olan noktalar çizilmez.
type Curve = (&'static str, Color32, fn(&HistoryPoint) -> f64);

fn plot_tabs(ui: &mut Ui, kind: &mut PlotKind) {
    ui.horizontal(|ui| {
        ui.selectable_value(kind, PlotKind::Rate, "Dönüş hızı");
        ui.selectable_value(kind, PlotKind::Pointing, "Yönelme");
        ui.selectable_value(kind, PlotKind::Battery, "Batarya");
        ui.selectable_value(kind, PlotKind::Temperature, "Sıcaklık");
        ui.selectable_value(kind, PlotKind::Timeline, "Zaman çizelgesi (yer)");
        ui.selectable_value(kind, PlotKind::Health, "İkiz (yer)");
        ui.selectable_value(kind, PlotKind::Forecast, "Öngörü (yer)");
    });
}

fn history_plot(ui: &mut Ui, twin: &Twin, kind: PlotKind) {
    const ESTIMATED: &str = "Uçuş yazılımının kestirimi";
    let curves: &[Curve] = match kind {
        PlotKind::Timeline | PlotKind::Health | PlotKind::Forecast => return,
        PlotKind::Rate => &[
            ("Gerçek", TRUTH, |p| p.rate[0].to_degrees()),
            (ESTIMATED, ESTIMATE, |p| p.rate[1].to_degrees()),
        ],
        PlotKind::Pointing => &[
            ("Gerçek", TRUTH, |p| cut(p.pointing[0])),
            (ESTIMATED, ESTIMATE, |p| cut(p.pointing[1])),
        ],
        PlotKind::Battery => &[
            ("Gerçek", TRUTH, |p| p.soc[0] * 100.0),
            (ESTIMATED, ESTIMATE, |p| p.soc[1] * 100.0),
        ],
        PlotKind::Temperature => &[
            ("Kanatlar", WINGS, |p| p.wings_c),
            ("Gövde", BODY, |p| p.body_c),
            ("Batarya", TRUTH, |p| p.battery_c[0]),
            ("Batarya, ölçülen", ESTIMATE, |p| p.battery_c[1]),
        ],
    };
    // Uzun koşularda çizilen nokta sayısı sınırlanır.
    let lines: Vec<Vec<[f64; 2]>> = twin.0.with_history(|h| {
        let stride = h.len() / 1_500 + 1;
        let column = |value: fn(&HistoryPoint) -> f64| {
            h.iter()
                .step_by(stride)
                .map(|p| [p.time / 60.0, value(p)])
                .filter(|[_, y]| !y.is_nan())
                .collect()
        };
        curves.iter().map(|(_, _, value)| column(*value)).collect()
    });
    let (id, axis, top, limit, limit_name) = match kind {
        PlotKind::Timeline | PlotKind::Health | PlotKind::Forecast => return,
        PlotKind::Rate => ("donus_hizi", "Dönüş hızı (°/s)", 10.0, 0.5, "Hedef: 0,5°/s"),
        PlotKind::Pointing => (
            "yonelme",
            "Sapma (°, 6 üstü kesik)",
            POINTING_TOP,
            5.0,
            "Faydalı yük sınırı: 5°",
        ),
        PlotKind::Battery => ("batarya", "Doluluk (%)", 100.0, 25.0, "Kritik: %25"),
        PlotKind::Temperature => (
            "sicaklik",
            "Sıcaklık (°C)",
            40.0,
            0.0,
            "Batarya alt sınırı: 0 °C",
        ),
    };
    let mut plot = Plot::new(id)
        // En yeni veri sağdadır; lejant onu örtmesin.
        .legend(Legend::default().position(Corner::LeftTop))
        .x_axis_label("Görev süresi (dakika)")
        .y_axis_label(axis)
        .include_y(0.0)
        .include_y(top)
        .include_x(0.0)
        .include_x(10.0)
        .allow_scroll(false)
        .allow_drag(false)
        .allow_zoom(false);
    if kind == PlotKind::Temperature {
        // Varsayılan aralık onun kuvvetleridir ve bu grafikte yalnızca 0'ı yazar.
        plot = plot.y_grid_spacer(uniform_grid_spacer(|_| [100.0, 50.0, 10.0]));
    }
    plot.show(ui, |plot| {
        plot.hline(HLine::new(limit_name, limit).color(TARGET));
        for ((name, color, _), points) in curves.iter().zip(lines) {
            plot.line(Line::new(*name, PlotPoints::from(points)).color(*color));
        }
    });
}

/// Dönerken sapma 180°'ye çıkar; kesilmezse yönelme başarımı okunmaz. NaN korunur.
fn cut(radians: f64) -> f64 {
    if radians.is_nan() {
        return f64::NAN;
    }
    radians.to_degrees().min(POINTING_TOP)
}

#[cfg(test)]
mod tests {
    use std::sync::Arc;
    use std::time::{Duration, Instant};

    use bevy_egui::egui::{Event, PointerButton, Pos2, RawInput, Rect, vec2};
    use twin_runner::{LiveTwin, Mission, Recording, Source};

    use super::*;

    /// Çubuk sürüklenirken koşu yerinde kalır, bırakılınca oraya gider.
    #[test]
    fn dragging_the_replay_bar_seeks_when_released() {
        let path = std::env::temp_dir().join(format!("cubesat-cubuk-{}.toml", std::process::id()));
        let live = Source::Mission {
            mission: Box::<Mission>::default(),
            record: Some(path.clone()),
        };
        let link = Backend::Host.connect().unwrap();
        let mut session = live.start(Backend::Host, link).unwrap();
        for _ in 0..10_000 {
            session.step().unwrap();
        }
        session.finish().unwrap();
        let recording = Recording::load(&path).unwrap();
        std::fs::remove_file(&path).unwrap();

        let source = Source::Replay(Arc::new(recording));
        let twin = Twin(LiveTwin::spawn(Backend::Host, source, 1.0));
        twin.0.send(Command::SetPaused(true));
        let mut controls = Controls {
            speed: 1.0,
            slow_in_contact: false,
            sent_speed: 1.0,
            paused: true,
            dragged: None,
            plot: PlotKind::Rate,
        };
        let wait = |done: &dyn Fn(&Snapshot) -> bool| {
            let start = Instant::now();
            loop {
                if let Some(s) = twin.0.snapshot().filter(|s| done(s)) {
                    return s;
                }
                assert!(start.elapsed() < Duration::from_secs(10));
                std::thread::sleep(Duration::from_millis(5));
            }
        };
        let before = wait(&|s| s.speed == 0.0);

        let context = egui::Context::default();
        let frame = |events: Vec<Event>, controls: &mut Controls| {
            let input = RawInput {
                screen_rect: Some(Rect::from_min_size(Pos2::ZERO, vec2(800.0, 100.0))),
                events,
                ..Default::default()
            };
            let mut output = context.run_ui(input, |ui| replay_bar(ui, &twin, controls, &before));
            // Ekran yok; dokular bilerek atılır.
            output.textures_delta.clear();
        };
        let button = |x: f32, pressed: bool| Event::PointerButton {
            pos: Pos2::new(x, 9.0),
            button: PointerButton::Primary,
            pressed,
            modifiers: Default::default(),
        };
        // İlk kare yerleşimi kurar.
        frame(vec![], &mut controls);
        frame(
            vec![Event::PointerMoved(Pos2::new(300.0, 9.0))],
            &mut controls,
        );
        frame(vec![button(300.0, true)], &mut controls);
        frame(
            vec![Event::PointerMoved(Pos2::new(650.0, 9.0))],
            &mut controls,
        );
        let target = controls.dragged.expect("çubuk sürüklenmedi");
        assert!((600.0..950.0).contains(&target), "{target}");
        std::thread::sleep(Duration::from_millis(50));
        let time = |s: &Snapshot| s.sample.state.time;
        assert_eq!(time(&twin.0.snapshot().unwrap()), time(&before));

        frame(vec![button(650.0, false)], &mut controls);
        assert_eq!(controls.dragged, None);
        wait(&|s| (time(s) - target).abs() < 0.11);
    }
}
