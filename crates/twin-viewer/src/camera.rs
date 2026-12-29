//! Uydunun (1 m) ve Dünya'nın (30.000 km) aynı sahnede incelenebildiği yörünge kamerası.

use bevy::input::mouse::{AccumulatedMouseMotion, AccumulatedMouseScroll, MouseScrollUnit};
use bevy::prelude::*;
use bevy_egui::input::EguiWantsInput;

use crate::scene::{Frame, SceneSet};

#[derive(Clone, Copy, PartialEq, Eq)]
pub enum Focus {
    Satellite,
    Earth,
}

impl Focus {
    fn default_distance(self) -> f32 {
        match self {
            Self::Satellite => 1.6,
            Self::Earth => 2.4e7,
        }
    }
}

#[derive(Component)]
pub struct WorldCamera;

#[derive(Resource)]
pub struct OrbitCamera {
    pub focus: Focus,
    pub distance: f32,
    yaw: f32,
    pitch: f32,
    /// İlk durum gelince başlangıç açısı seçilir.
    aimed: bool,
}

impl OrbitCamera {
    pub fn new(focus: Focus) -> Self {
        Self {
            focus,
            distance: focus.default_distance(),
            yaw: 0.0,
            pitch: 0.0,
            aimed: false,
        }
    }

    pub fn look_at(&mut self, focus: Focus) {
        *self = Self::new(focus);
    }
}

pub fn plugin(app: &mut App) {
    app.add_systems(Update, (read_input, place_camera.after(SceneSet)).chain());
}

fn read_input(
    mut orbit: ResMut<OrbitCamera>,
    buttons: Res<ButtonInput<MouseButton>>,
    motion: Res<AccumulatedMouseMotion>,
    scroll: Res<AccumulatedMouseScroll>,
    egui: Res<EguiWantsInput>,
) {
    if egui.wants_any_pointer_input() {
        return;
    }
    if buttons.pressed(MouseButton::Left) || buttons.pressed(MouseButton::Right) {
        orbit.yaw -= motion.delta.x * 0.006;
        orbit.pitch = (orbit.pitch + motion.delta.y * 0.006).clamp(-1.5, 1.5);
    }
    let notches = match scroll.unit {
        MouseScrollUnit::Line => scroll.delta.y,
        MouseScrollUnit::Pixel => scroll.delta.y / 40.0,
    };
    // Üstel yakınlaştırma: her adım mesafeyi aynı oranda değiştirir.
    let nearest = if orbit.focus == Focus::Earth {
        7.0e6
    } else {
        0.5
    };
    orbit.distance = (orbit.distance * (-notches * 0.12).exp()).clamp(nearest, 1.0e8);
}

fn place_camera(
    mut orbit: ResMut<OrbitCamera>,
    frame: Res<Frame>,
    mut camera: Single<&mut Transform, With<WorldCamera>>,
) {
    if !frame.ready {
        return;
    }
    // Uydu görünümü yörüngeyle birlikte döner: Dünya hep altta kalır. Dünya görünümü
    // uzayda sabittir, böylece Dünya'nın ve uydunun hareketi görülür.
    let (target, base) = match orbit.focus {
        Focus::Satellite => (Vec3::ZERO, frame.orbital),
        Focus::Earth => (frame.earth, Quat::IDENTITY),
    };
    if !orbit.aimed {
        (orbit.yaw, orbit.pitch) = match orbit.focus {
            Focus::Satellite => (0.7, 0.3),
            Focus::Earth => {
                let direction = (frame.sun - frame.earth.normalize() * 0.8).normalize();
                (direction.x.atan2(direction.z), direction.y.asin())
            }
        };
        orbit.aimed = true;
    }
    let rotation = base * Quat::from_euler(EulerRot::YXZ, orbit.yaw, -orbit.pitch, 0.0);
    camera.rotation = rotation;
    camera.translation = target + rotation * Vec3::Z * orbit.distance;
}
