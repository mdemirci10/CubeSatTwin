//! Üst atmosfer: yoğunluk (NRLMSISE-00) ve sürükleme.
//!
//! Sadeleştirmeler: hava Dünya ile birlikte döner (rüzgâr yoktur), Güneş etkinliği koşu boyunca
//! sabittir, yüzeyler birbirini gölgelemez ve yüzeye paralel sürtünme `drag_coefficient`
//! içindedir.

use nrlmsise00::{Input, MagneticActivity, Model};

use crate::power::Panel;
use crate::{EARTH_RADIUS, Vec3};

pub(crate) const EARTH_FLATTENING: f64 = 1.0 / 298.257_223_563;
/// Dünya'nın dönüş hızı, rad/s.
const EARTH_RATE: f64 = 7.292_115e-5;

/// Yoğunluğu 500 km'de yaklaşık on kat değiştirebilen Güneş etkinliği.
#[derive(Clone, Debug, PartialEq)]
pub struct SolarActivity {
    /// 10,7 cm radyo akısı, sfu: sakin Güneş'te 70, etkin Güneş'te 200 dolayı.
    pub f107: f64,
    /// Günlük jeomanyetik etkinlik: sakin günde 4, fırtınada 100'ün üstü.
    pub ap: f64,
}

impl Default for SolarActivity {
    fn default() -> Self {
        Self {
            f107: 150.0,
            ap: 10.0,
        }
    }
}

/// Uydunun havaya gösterdiği yüzey. Kanatlar panel listesindedir ([`Panel::exposed_area`]).
#[derive(Clone, Debug, PartialEq)]
pub struct Aerodynamics {
    pub drag_coefficient: f64,
    /// Gövdenin her eksene dik yüzünün alanı, m².
    pub body_area: Vec3,
    /// Gövdenin basınç merkezi; kütle merkezine göre, m.
    pub pressure_centre: Vec3,
}

impl Default for Aerodynamics {
    fn default() -> Self {
        Self {
            drag_coefficient: 2.2,
            body_area: Vec3::new(0.034, 0.034, 0.01),
            pressure_centre: Vec3::new(0.0, 0.0, 0.01),
        }
    }
}

impl Aerodynamics {
    /// Sürükleme kuvveti (N) ve kütle merkezine göre torku (N·m), gövde ekseninde.
    ///
    /// `wind`: uydunun havaya göre hızı, gövde ekseninde.
    pub fn force_and_torque<'a>(
        &self,
        density: f64,
        wind: Vec3,
        panels: impl Iterator<Item = &'a Panel>,
    ) -> (Vec3, Vec3) {
        let speed = wind.norm();
        if speed == 0.0 {
            return (Vec3::zeros(), Vec3::zeros());
        }
        let direction = wind / speed;
        let body = self.body_area.dot(&direction.abs());
        let (area, moment) = panels.fold(
            (body, self.pressure_centre * body),
            |(area, moment), panel| {
                let a = panel.exposed_area * panel.normal.dot(&direction).abs();
                (area + a, moment + panel.centre * a)
            },
        );
        let push = -0.5 * density * self.drag_coefficient * speed * wind;
        (push * area, moment.cross(&push))
    }
}

/// Uydunun Dünya ile dönen havaya göre hızı, ECI.
pub fn wind(position: Vec3, velocity: Vec3) -> Vec3 {
    velocity - Vec3::new(0.0, 0.0, EARTH_RATE).cross(&position)
}

/// Hava yoğunluğu, kg/m³. `position` Dünya ile dönen eksendedir.
pub fn density(position: Vec3, days: f64, sun: &SolarActivity) -> f64 {
    let (latitude, altitude) = geodetic(position);
    // J2000 öğlen başlar.
    let since_midnight = days + 0.5;
    let input = Input::consistent(
        day_of_year(since_midnight.floor() as i64),
        since_midnight.rem_euclid(1.0) * 86_400.0,
        altitude / 1e3,
        latitude.to_degrees(),
        position.y.atan2(position.x).to_degrees(),
        sun.f107,
        sun.f107,
        MagneticActivity::Daily { ap: sun.ap },
    );
    Model::new().gtd7d::<f64>(&input).total_mass
}

/// WGS-84 elipsoidine göre enlem (rad) ve yükseklik (m). Bowring'in tek adımı alçak yörüngede
/// milimetrenin altında hata bırakır.
fn geodetic(p: Vec3) -> (f64, f64) {
    let (a, b) = (EARTH_RADIUS, EARTH_RADIUS * (1.0 - EARTH_FLATTENING));
    let e2 = EARTH_FLATTENING * (2.0 - EARTH_FLATTENING);
    let side = p.x.hypot(p.y);
    let (s, c) = (p.z * a).atan2(side * b).sin_cos();
    let latitude = (p.z + e2 / (1.0 - e2) * b * s.powi(3)).atan2(side - e2 * a * c.powi(3));
    let (s, c) = latitude.sin_cos();
    let altitude = side * c + p.z * s - a * (1.0 - e2 * s * s).sqrt();
    (latitude, altitude)
}

/// 1–366; `day` 2000-01-01'den beri geçen gündür.
fn day_of_year(day: i64) -> i32 {
    // 400 yıllık döngü 2000-01-01'de başlar.
    let mut day = day.rem_euclid(146_097);
    for year in 0.. {
        let leap = year % 4 == 0 && (year % 100 != 0 || year % 400 == 0);
        let length = if leap { 366 } else { 365 };
        if day < length {
            break;
        }
        day -= length;
    }
    day as i32 + 1
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::power::PowerSystem;

    #[test]
    fn day_of_year_follows_the_calendar() {
        for (days, expected) in [(0, 1), (59, 60), (365, 366), (366, 1), (9_858, 362)] {
            assert_eq!(day_of_year(days), expected, "{days}");
        }
    }

    #[test]
    fn altitude_is_measured_from_the_ellipsoid() {
        let polar_radius = EARTH_RADIUS * (1.0 - EARTH_FLATTENING);
        let (lat, h) = geodetic(Vec3::new(0.0, 0.0, polar_radius + 500e3));
        assert!((lat.to_degrees() - 90.0).abs() < 1e-9 && (h - 500e3).abs() < 1e-3);
        // Elipsoit yüzeyinin 45° enlemindeki noktasından dik olarak 500 km yukarısı.
        let (s, c) = 45f64.to_radians().sin_cos();
        let e2 = 1.0 - (1.0 - EARTH_FLATTENING).powi(2);
        let n = EARTH_RADIUS / (1.0 - e2 * s * s).sqrt();
        let p = Vec3::new((n + 500e3) * c, 0.0, (n * (1.0 - e2) + 500e3) * s);
        let (lat, h) = geodetic(p);
        let error = (lat.to_degrees() - 45.0, h - 500e3);
        assert!(error.0.abs() < 1e-6 && error.1.abs() < 1e-3, "{error:?}");
    }

    /// Bir kanat kopunca kalan kanat uyduyu döndürür; iki kanat Z çevresinde dengelidir.
    #[test]
    fn a_missing_wing_leaves_an_unbalanced_torque() {
        let panels = PowerSystem::default().panels;
        let aero = Aerodynamics::default();
        let wind = Vec3::new(0.0, 7_600.0, 0.0);
        let (force, both) = aero.force_and_torque(1e-12, wind, panels.iter());
        let (less, one) = aero.force_and_torque(1e-12, wind, panels.iter().skip(1));
        // ½ρv²·Cd·A, A = 0,034 + 2 · 0,064 m²
        let expected = 0.5 * 1e-12 * 7_600f64.powi(2) * 2.2 * 0.162;
        assert!((force.y + expected).abs() < 1e-12 && force.x == 0.0);
        assert!(less.y > force.y);
        assert!(both.z.abs() < 1e-15 && one.z > 5e-7, "{both} {one}");
    }
}
