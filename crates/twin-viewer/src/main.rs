//! Bevy görselleştirmesi. Fizik hesaplamaz; `twin-runner`'ın yayımladığı durumu gösterir.
//!
//! `twin-viewer [--mission DOSYA] [--fsw host|qemu] [--speed N] [--view uydu|dunya] [--plot donus|yonelme|batarya|sicaklik|cizelge|ikiz|ongoru]`
//! `[--command AD]...` ilk geçişte uyduya komut gönderir.
//! `[--record DOSYA]` oturumu kaydeder, `--replay DOSYA [--seek SANİYE]` kaydı oynatır.
//! `[--screenshot DOSYA --after SANİYE]` pencereyi kaydedip çıkar (otomatik kontrol için).
//! `[--frames KLASÖR --count N --after SANİYE]` saniyede on kare kaydedip çıkar; README'deki
//! hareketli görüntüler `tools/readme-gorselleri.sh` ile bunlardan yapılır.

mod camera;
mod forecast;
mod ground;
mod health;
mod scene;
mod timeline;
mod ui;

use std::error::Error;
use std::path::PathBuf;
use std::process::ExitCode;
use std::str::FromStr;

use bevy::camera::{ImageRenderTarget, RenderTarget};
use bevy::prelude::*;
use bevy::render::render_resource::TextureFormat;
use bevy::render::view::screenshot::{Screenshot, ScreenshotCaptured, save_to_disk};
use bevy::window::WindowResolution;
use twin_runner::{Action, Backend, Command, LiveTwin, Source, commands_from_args};

use camera::Focus;

/// Arka planda çalışan ikiz.
#[derive(Resource)]
struct Twin(LiveTwin);

/// Arayüzden seçilen koşu ayarları.
#[derive(Resource)]
struct Controls {
    speed: f64,
    /// Görüş varken hız [`ui::CONTACT_SPEED`] ile sınırlanır; yoksa geçiş göz açıp kapayana biter.
    slow_in_contact: bool,
    /// İkize en son iletilen hız.
    sent_speed: f64,
    paused: bool,
    /// Oynatma çubuğunda sürüklenen an, s; bırakılınca oraya gidilir.
    dragged: Option<f64>,
    plot: ui::PlotKind,
}

/// Pencere açmadan kaydedilecek görüntüler.
#[derive(Resource)]
struct Capture {
    /// Sırayla yazılacak dosyalar.
    files: std::vec::IntoIter<PathBuf>,
    /// Sıradaki karenin zamanı, s.
    at: f32,
    /// İstenip henüz yazılmamış kare sayısı.
    pending: usize,
    /// Kameraların çizdiği görüntü.
    image: Option<ImageRenderTarget>,
    scale: f32,
}

const WIDTH: u32 = 1440;
const HEIGHT: u32 = 900;
const SCREENSHOT_SCALE: f32 = 2.0;
/// Hareketli görüntünün kareleri arasındaki süre, s.
const FRAME_PERIOD: f32 = 0.1;

/// `--screenshot` veya `--frames` verildiyse.
fn capture_from_args() -> Result<Option<Capture>, Box<dyn Error>> {
    let (files, scale) = if let Some(path) = option::<PathBuf>("--screenshot")? {
        (vec![path], SCREENSHOT_SCALE)
    } else if let Some(folder) = option::<PathBuf>("--frames")? {
        std::fs::create_dir_all(&folder)?;
        let count = option::<usize>("--count")?.unwrap_or(100);
        let name = |i| folder.join(format!("{i:04}.png"));
        ((0..count).map(name).collect(), 1.0)
    } else {
        return Ok(None);
    };
    Ok(Some(Capture {
        files: files.into_iter(),
        at: option::<f32>("--after")?.unwrap_or(5.0),
        pending: 0,
        image: None,
        scale,
    }))
}

fn option<T: FromStr>(name: &str) -> Result<Option<T>, Box<dyn Error>> {
    let args: Vec<String> = std::env::args().collect();
    let Some(i) = args.iter().position(|a| a == name) else {
        return Ok(None);
    };
    let value = args
        .get(i + 1)
        .ok_or_else(|| format!("{name} bir değer ister"))?;
    value
        .parse()
        .map(Some)
        .map_err(|_| format!("{name} için geçersiz değer: {value}").into())
}

fn main() -> ExitCode {
    match run() {
        Ok(()) => ExitCode::SUCCESS,
        Err(e) => {
            eprintln!("hata: {e}");
            ExitCode::FAILURE
        }
    }
}

fn run() -> Result<(), Box<dyn Error>> {
    let source = Source::from_args()?;
    let mission = source.mission().clone();
    let backend = Backend::from_args()?;
    let speed = option::<f64>("--speed")?
        .unwrap_or(60.0)
        .clamp(ui::MIN_SPEED, ui::MAX_SPEED);
    let focus = match option::<String>("--view")?.as_deref() {
        None | Some("uydu") => Focus::Satellite,
        Some("dunya") => Focus::Earth,
        Some(other) => return Err(format!("--view için uydu veya dunya beklenir: {other}").into()),
    };

    let plot = match option::<String>("--plot")?.as_deref() {
        None | Some("donus") => ui::PlotKind::Rate,
        Some("yonelme") => ui::PlotKind::Pointing,
        Some("batarya") => ui::PlotKind::Battery,
        Some("sicaklik") => ui::PlotKind::Temperature,
        Some("cizelge") => ui::PlotKind::Timeline,
        Some("ikiz") => ui::PlotKind::Health,
        Some("ongoru") => ui::PlotKind::Forecast,
        Some(other) => {
            return Err(format!(
                "--plot için donus, yonelme, batarya, sicaklik, cizelge, ikiz veya ongoru beklenir: {other}"
            )
            .into());
        }
    };
    let panels = mission.scenario.power.panels.iter();
    let panels = scene::PanelNames(panels.map(|p| p.name.clone()).collect());

    let twin = LiveTwin::spawn(backend, source, speed);
    for command in commands_from_args()? {
        twin.send(Command::Act(Action::Telecommand(command)));
    }
    if let Some(time) = option::<f64>("--seek")? {
        twin.send(Command::Seek(time));
    }

    let capture = capture_from_args()?;
    let mut resolution = WindowResolution::new(WIDTH, HEIGHT);
    if let Some(capture) = &capture {
        resolution.set_scale_factor_override(Some(capture.scale));
    }

    let mut app = App::new();
    app.add_plugins(DefaultPlugins.set(WindowPlugin {
        primary_window: Some(Window {
            title: format!("CubeSat Dijital İkiz · {}", mission.name),
            resolution,
            visible: capture.is_none(),
            ..default()
        }),
        ..default()
    }))
    .add_plugins((scene::plugin, camera::plugin, ui::plugin))
    .insert_resource(Twin(twin))
    .insert_resource(panels)
    .insert_resource(Controls {
        speed,
        slow_in_contact: true,
        sent_speed: speed,
        paused: false,
        dragged: None,
        plot,
    })
    .insert_resource(camera::OrbitCamera::new(focus));
    if let Some(capture) = capture {
        app.insert_resource(capture)
            .add_systems(PostStartup, draw_offscreen)
            .add_systems(Update, save_frames);
    }
    app.run();
    Ok(())
}

/// Kayıt kipinde pencere açılmaz, kameralar belleğe çizer: macOS örtülü pencereyi çizmediği için
/// görüntü yoksa ekranda ne olduğuna bağlı kalır ve simsiyah çıkabilir.
fn draw_offscreen(
    mut commands: Commands,
    mut images: ResMut<Assets<Image>>,
    mut capture: ResMut<Capture>,
    cameras: Query<Entity, With<Camera>>,
) {
    let [width, height] = [WIDTH, HEIGHT].map(|n| (n as f32 * capture.scale) as u32);
    let image = Image::new_target_texture(width, height, TextureFormat::Rgba8UnormSrgb, None);
    let target = ImageRenderTarget {
        handle: images.add(image),
        scale_factor: capture.scale,
    };
    for camera in &cameras {
        let target = RenderTarget::Image(target.clone());
        commands.entity(camera).insert(target);
    }
    capture.image = Some(target);
}

fn save_frames(
    mut commands: Commands,
    time: Res<Time>,
    mut capture: ResMut<Capture>,
    mut exit: MessageWriter<AppExit>,
) {
    let Some(image) = capture.image.clone() else {
        return;
    };
    if time.elapsed_secs() < capture.at {
        return;
    }
    let Some(path) = capture.files.next() else {
        if capture.pending == 0 {
            exit.write(AppExit::Success);
        }
        return;
    };
    capture.at += FRAME_PERIOD;
    capture.pending += 1;
    // `Screenshot::image` ölçeği 1 sayar; hedef kameralarınkiyle birebir aynı olmalı.
    commands
        .spawn(Screenshot(RenderTarget::Image(image)))
        .observe(save_to_disk(path))
        .observe(|_: On<ScreenshotCaptured>, mut capture: ResMut<Capture>| {
            capture.pending -= 1;
        });
}
