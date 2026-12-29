//! 3B sahne. Birim metredir ve başlangıç noktası her karede uydudur: böylece uydu f32'nin en
//! hassas olduğu yerde kalır, Dünya ise metre düzeyinde yuvarlamayla uzakta durur.

use std::f32::consts::FRAC_PI_2;

use bevy::asset::RenderAssetUsages;
use bevy::camera::visibility::RenderLayers;
use bevy::color::palettes::css;
use bevy::prelude::*;
use bevy::render::render_resource::{Extent3d, TextureDimension, TextureFormat};
use sim_core::{EARTH_RADIUS, environment};

use crate::Twin;
use crate::camera::{Focus, OrbitCamera, WorldCamera};

/// Uydu ayrı bir ışık katmanındadır; gölgeye girince yalnızca onun Güneş'i söner.
const SATELLITE_LAYER: usize = 1;
const SUNLIGHT: f32 = 9_000.0;

/// Bu karede çizilen durum, Bevy eksenlerinde (Y kuzey) ve uyduya göre.
#[derive(Resource, Default)]
pub struct Frame {
    pub ready: bool,
    pub earth: Vec3,
    pub sun: Vec3,
    /// Yörünge çerçevesi: Y Dünya'dan dışarı, X yaklaşık hız yönü.
    pub orbital: Quat,
    velocity: Vec3,
    field: Vec3,
    rate: Vec3,
    /// Kameranın baktığı yön.
    camera: Vec3,
    station: Vec3,
    in_contact: bool,
}

/// Görev dosyasındaki panel adları, sırasıyla.
#[derive(Resource)]
pub struct PanelNames(pub Vec<String>);

#[derive(SystemSet, Debug, Clone, PartialEq, Eq, Hash)]
pub struct SceneSet;

#[derive(Component)]
struct Earth;
#[derive(Component)]
struct Satellite;
/// Kopunca gizlenen kanat: gövde X'indeki tarafı, +1 veya -1.
#[derive(Component)]
struct Wing(f64);
#[derive(Component)]
struct EarthSun;
#[derive(Component)]
struct SatelliteSun;

pub fn plugin(app: &mut App) {
    app.init_resource::<Frame>()
        .insert_resource(ClearColor(Color::srgb(0.004, 0.005, 0.012)))
        .insert_resource(GlobalAmbientLight {
            brightness: 250.0,
            ..default()
        })
        .add_systems(Startup, setup)
        .add_systems(
            Update,
            (update.in_set(SceneSet), draw_overlays, hide_lost_wings).chain(),
        );
}

/// ECI (Z kuzey) → Bevy (Y kuzey).
fn axes() -> Quat {
    Quat::from_rotation_x(-FRAC_PI_2)
}

fn to_bevy(v: sim_core::Vec3) -> Vec3 {
    Vec3::new(v.x as f32, v.z as f32, -v.y as f32)
}

fn setup(
    mut commands: Commands,
    mut meshes: ResMut<Assets<Mesh>>,
    mut materials: ResMut<Assets<StandardMaterial>>,
    mut images: ResMut<Assets<Image>>,
) {
    commands.spawn((
        WorldCamera,
        Camera3d::default(),
        Projection::from(PerspectiveProjection {
            fov: 0.8,
            near: 0.05,
            far: 1.0e9,
            ..default()
        }),
        RenderLayers::from_layers(&[0, SATELLITE_LAYER]),
    ));
    let sunlight = DirectionalLight {
        illuminance: SUNLIGHT,
        ..default()
    };
    commands.spawn((EarthSun, sunlight, Transform::default()));
    commands.spawn((
        SatelliteSun,
        sunlight,
        Transform::default(),
        RenderLayers::layer(SATELLITE_LAYER),
    ));

    commands.spawn((
        Earth,
        Mesh3d(meshes.add(Sphere::new(EARTH_RADIUS as f32).mesh().uv(256, 128))),
        MeshMaterial3d(materials.add(StandardMaterial {
            base_color_texture: Some(images.add(graticule())),
            perceptual_roughness: 0.85,
            reflectance: 0.2,
            ..default()
        })),
        Transform::default(),
    ));

    // Gövde eksenlerinde 10×10×34 cm'lik 3U gövde ve ±X yönünde açılan paneller.
    let mut part = |size: [f32; 3], at: [f32; 3], color: Color, metallic: f32| {
        (
            Mesh3d(meshes.add(Cuboid::from_size(size.into()))),
            MeshMaterial3d(materials.add(StandardMaterial {
                base_color: color,
                metallic,
                perceptual_roughness: 0.6,
                reflectance: 0.3,
                ..default()
            })),
            Transform::from_translation(at.into()),
            RenderLayers::layer(SATELLITE_LAYER),
        )
    };
    let frame = Color::srgb(0.62, 0.64, 0.68);
    let cells = Color::srgb(0.05, 0.09, 0.32);
    let gold = Color::srgb(0.85, 0.6, 0.2);
    let lens = Color::srgb(0.02, 0.02, 0.03);
    let parts = [
        part([0.1, 0.1, 0.34], [0.0; 3], frame, 0.4),
        part([0.084, 0.104, 0.3], [0.0; 3], cells, 0.2),
        part([0.104, 0.084, 0.3], [0.0; 3], gold, 0.6),
        part([0.06, 0.06, 0.02], [0.0, 0.0, 0.175], lens, 0.1),
    ];
    let wings = [1.0, -1.0].map(|side| {
        let at = [0.155 * side as f32, 0.048, 0.0];
        (Wing(side), part([0.2, 0.004, 0.32], at, cells, 0.2))
    });
    commands
        .spawn((Satellite, Transform::default(), Visibility::Hidden))
        .with_children(|body| {
            for p in parts {
                body.spawn(p);
            }
            for w in wings {
                body.spawn(w);
            }
        });
}

/// Mavi küre üzerinde 15° enlem/boylam ağı; ekvator ve başlangıç meridyeni belirgindir.
/// Kıtalar bilinçli olarak yoktur: elimizde gerçek harita verisi olmadan uydurulmaz.
fn graticule() -> Image {
    const W: usize = 2880;
    const H: usize = 1440;
    let mut data = Vec::with_capacity(W * H * 4);
    for y in 0..H {
        for x in 0..W {
            let near = |v: usize, step: usize, half: usize| (v + half) % step <= 2 * half;
            let main = y.abs_diff(H / 2) <= 3 || x <= 3 || x >= W - 3;
            let color: [u8; 3] = if main {
                [235, 190, 90]
            } else if near(x, W / 24, 1) || near(y, H / 12, 1) {
                [88, 140, 190]
            } else {
                [18, 62, 122]
            };
            data.extend_from_slice(&[color[0], color[1], color[2], 255]);
        }
    }
    Image::new(
        Extent3d {
            width: W as u32,
            height: H as u32,
            depth_or_array_layers: 1,
        },
        TextureDimension::D2,
        data,
        TextureFormat::Rgba8UnormSrgb,
        RenderAssetUsages::RENDER_WORLD,
    )
}

type Only<'w, 's, T, W> = Single<'w, 's, &'static mut T, W>;

// Bevy sorgu tipleri doğası gereği uzundur.
#[allow(clippy::type_complexity)]
fn update(
    twin: Res<Twin>,
    mut frame: ResMut<Frame>,
    mut earth: Only<Transform, (With<Earth>, Without<Satellite>)>,
    satellite: Single<(&mut Transform, &mut Visibility), With<Satellite>>,
    mut earth_sun: Only<Transform, (With<EarthSun>, Without<Earth>, Without<Satellite>)>,
    satellite_sun: Single<
        (&mut Transform, &mut DirectionalLight),
        (
            With<SatelliteSun>,
            Without<EarthSun>,
            Without<Earth>,
            Without<Satellite>,
        ),
    >,
) {
    let (mut body, mut body_visibility) = satellite.into_inner();
    let Some(s) = twin.0.snapshot() else {
        frame.ready = false;
        *body_visibility = Visibility::Hidden;
        return;
    };
    // Fizik 10 Hz ilerler; aradaki kareler son durumdan en çok bir periyot ileri taşınır.
    let ahead = (s.at.elapsed().as_secs_f64() * s.speed).min(0.1);
    let state = &s.sample.state;
    let position = state.position + state.velocity * ahead;
    let q = state.attitude * sim_core::Rotation::from_scaled_axis(state.rate * ahead);
    let attitude = Quat::from_xyzw(q.i as f32, q.j as f32, q.k as f32, q.w as f32);

    let up = to_bevy(position).normalize();
    let normal = up.cross(to_bevy(state.velocity)).normalize();
    let orbital = Quat::from_mat3(&Mat3::from_cols(up.cross(normal) * -1.0, up, -normal));

    *frame = Frame {
        ready: true,
        orbital,
        earth: to_bevy(-position),
        sun: to_bevy(s.sun),
        velocity: to_bevy(state.velocity),
        field: to_bevy(s.field_eci),
        rate: to_bevy(state.attitude * state.rate),
        camera: axes() * attitude * Vec3::Z,
        station: to_bevy(s.station_eci - position),
        in_contact: s.sample.in_contact,
    };
    let spin_angle = environment::earth_rotation(s.days) as f32;
    earth.translation = frame.earth;
    earth.rotation = axes() * Quat::from_rotation_z(spin_angle);
    body.rotation = axes() * attitude;
    *body_visibility = Visibility::Inherited;

    let sunward = Transform::default().looking_to(-frame.sun, Vec3::Y);
    earth_sun.rotation = sunward.rotation;
    let (mut transform, mut light) = satellite_sun.into_inner();
    transform.rotation = sunward.rotation;
    light.illuminance = if s.eclipse { 0.0 } else { SUNLIGHT };
}

/// Kanatlar görev dosyasında `+X kanat` ve `-X kanat` adlarıyla tanınır.
fn hide_lost_wings(
    twin: Res<Twin>,
    panels: Res<PanelNames>,
    mut wings: Query<(&Wing, &mut Visibility)>,
) {
    let Some(s) = twin.0.snapshot() else { return };
    for (wing, mut visibility) in &mut wings {
        let name = if wing.0 > 0.0 { "+X kanat" } else { "-X kanat" };
        let index = panels.0.iter().position(|p| p == name);
        let lost = index.is_none_or(|i| s.lost_panels[i]);
        *visibility = if lost {
            Visibility::Hidden
        } else {
            Visibility::Inherited
        };
    }
}

/// Yörünge çizgisi, yer istasyonu ve yön okları.
fn draw_overlays(mut gizmos: Gizmos, frame: Res<Frame>, orbit: Res<OrbitCamera>) {
    if !frame.ready {
        return;
    }
    // Neredeyse dairesel yörünge: anlık konum ve hız düzleminde çember.
    let radius = frame.earth.length();
    let radial = -frame.earth;
    let along = frame.velocity.normalize() * radius;
    let point = |a: f32| frame.earth + radial * a.cos() + along * a.sin();
    let far = orbit.distance > 1.0e4;
    if far {
        let ring = (0..=256).map(|k| point(k as f32 / 256.0 * std::f32::consts::TAU));
        gizmos.linestrip(ring, css::DARK_ORANGE);
        // Uydu bu ölçekte görünmez; yerini sabit ekran boyutlu bir işaret gösterir.
        let size = match orbit.focus {
            Focus::Satellite => orbit.distance,
            Focus::Earth => orbit.distance * 0.75,
        };
        gizmos.sphere(Isometry3d::IDENTITY, size * 0.012, css::WHITE);
        gizmos.sphere(
            Isometry3d::from_translation(frame.station),
            size * 0.01,
            css::LIME,
        );
        if frame.in_contact {
            gizmos.line(Vec3::ZERO, frame.station, css::LIME);
        }
        return;
    }
    if frame.in_contact {
        gizmos.arrow(Vec3::ZERO, frame.station.normalize() * 0.55, css::LIME);
    }
    gizmos.arrow(
        Vec3::ZERO,
        frame.field.normalize_or_zero() * 0.55,
        css::DEEP_SKY_BLUE,
    );
    gizmos.arrow(Vec3::ZERO, frame.sun * 0.55, css::GOLD);
    gizmos.arrow(frame.camera * 0.19, frame.camera * 0.45, css::WHITE);
    // Dönüş ekseni; 10°/s'de 0,6 m.
    let rate = frame.rate * (0.6 / 10f32.to_radians());
    if rate.length() > 0.01 {
        gizmos.arrow(Vec3::ZERO, rate, css::TOMATO);
    }
}
