//! Dünya'nın dönüşü, Güneş'in yönü ve gölge.

use crate::{EARTH_RADIUS, Rotation, Vec3};

/// Greenwich yıldız zamanı açısı, rad.
pub fn earth_rotation(days: f64) -> f64 {
    (280.460_618_37 + 360.985_647_366_29 * days).to_radians() % std::f64::consts::TAU
}

/// Dünya ile dönen eksenden ECI'ye dönüş.
pub fn earth_to_eci(days: f64) -> Rotation {
    Rotation::from_axis_angle(&Vec3::z_axis(), earth_rotation(days))
}

/// Dünya'dan Güneş'e birim vektör (ECI). Yaklaşık 0,01° doğruluk.
pub fn sun_direction(days: f64) -> Vec3 {
    let mean_longitude = 280.460 + 0.985_647_4 * days;
    let g = (357.528 + 0.985_600_3 * days).to_radians();
    let lon = (mean_longitude + 1.915 * g.sin() + 0.020 * (2.0 * g).sin()).to_radians();
    let tilt = (23.439 - 4e-7 * days).to_radians();
    Vec3::new(lon.cos(), tilt.cos() * lon.sin(), tilt.sin() * lon.sin())
}

/// Silindirik gölge modeli.
pub fn in_eclipse(position: Vec3, sun: Vec3) -> bool {
    let along = position.dot(&sun);
    along < 0.0 && (position - along * sun).norm() < EARTH_RADIUS
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn sun_is_at_the_equinox_and_solstice() {
        // 2026 Mart ekinoksu: 20 Mart 14:46 UTC; Haziran gündönümü: 21 Haziran 08:25 UTC.
        let equinox = sun_direction(9_575.115);
        let solstice = sun_direction(9_667.851);
        assert!(equinox.z.abs() < 1e-3 && equinox.x > 0.999, "{equinox}");
        assert!(
            (solstice.z.asin().to_degrees() - 23.436).abs() < 0.01,
            "{solstice}"
        );
    }

    #[test]
    fn eclipse_only_behind_the_earth() {
        let sun = Vec3::x();
        assert!(in_eclipse(Vec3::new(-7e6, 1e6, 0.0), sun));
        assert!(!in_eclipse(Vec3::new(7e6, 0.0, 0.0), sun));
        assert!(!in_eclipse(Vec3::new(-7e6, 6.5e6, 0.0), sun));
    }
}
