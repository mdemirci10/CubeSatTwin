//! Uydunun ısı dengesi: gövde, kanatlar ve batarya olmak üzere üç düğüm.
//!
//! Dışarıdan Güneş ışığı, Dünya'dan yansıyan ışık (albedo) ve Dünya'nın kızılötesi ışıması gelir;
//! ısı yalnızca ışımayla atılır. İçeride harcanan elektriğin tamamı ısıya döner.
//!
//! Sadeleştirmeler: her düğümün sıcaklığı tektir, yüzeyler birbirini görmez ve gölgelemez,
//! albedo ile Dünya'nın ışıması her yerde ortalama değerindedir.

use crate::Vec3;
use crate::power::{Panel, SOLAR_CONSTANT};

pub const STEFAN_BOLTZMANN: f64 = 5.670_374_419e-8;
const ZERO_CELSIUS: f64 = 273.15;
/// Dünya'nın yansıttığı Güneş ışığı oranı ve yüzeyinden yayılan kızılötesi, W/m².
const ALBEDO: f64 = 0.3;
const EARTH_INFRARED: f64 = 237.0;

#[derive(Clone, Debug, PartialEq)]
pub struct ThermalSystem {
    /// Gövdenin ısı sığası, J/K; yüzeyinin ortalama soğurması ve yayması.
    pub body_heat_capacity: f64,
    pub body_absorptivity: f64,
    pub body_emissivity: f64,
    /// Kanatların birim alan başına ısı sığası, J/(m²·K). Kanat iki yüzünden de ışır.
    pub wing_heat_capacity: f64,
    pub wing_absorptivity: f64,
    pub wing_emissivity: f64,
    /// Bir kanadın menteşesinden gövdeye iletim, W/K.
    pub wing_conductance: f64,
    pub battery_heat_capacity: f64,
    /// Bataryanın gövdeye bağlantısı, W/K.
    pub battery_conductance: f64,
    /// Batarya ısıtıcısının gücü, W.
    pub heater_power: f64,
    /// Ayrılma anında bütün düğümler, °C.
    pub initial: f64,
    /// Sıcaklık ölçümlerinin gürültüsü (1σ), °C.
    pub noise: f64,
}

impl Default for ThermalSystem {
    fn default() -> Self {
        Self {
            body_heat_capacity: 2_700.0,
            body_absorptivity: 0.6,
            body_emissivity: 0.7,
            wing_heat_capacity: 2_700.0,
            wing_absorptivity: 0.9,
            wing_emissivity: 0.85,
            wing_conductance: 0.05,
            battery_heat_capacity: 250.0,
            battery_conductance: 0.1,
            heater_power: 1.5,
            initial: 15.0,
            noise: 0.2,
        }
    }
}

/// Düğümlerin sıcaklığı, °C.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ThermalState {
    pub body: f64,
    pub wings: f64,
    pub battery: f64,
}

/// Uydunun çevresi, gövde ekseninde.
#[derive(Clone, Copy, Debug)]
pub struct Surroundings {
    /// Güneş yönü; gölgede yoktur.
    pub sun: Option<Vec3>,
    pub nadir: Vec3,
    /// Uydunun altındaki noktada Güneş'in yüksekliğinin sinüsü.
    pub sun_height: f64,
    /// Dünya'nın merkezine uzaklık / Dünya'nın yarıçapı.
    pub distance: f64,
}

/// Düğümlere içeriden giren (ya da elektrik olarak çekilen) güç, W.
#[derive(Clone, Copy, Debug, Default)]
pub struct InternalHeat {
    pub body: f64,
    pub wings: f64,
    pub battery: f64,
}

impl Surroundings {
    /// `normal` yönüne bakan yüzeye Dünya'dan yansıyan ışığın Güneş ışınımına oranı.
    pub(crate) fn reflected(&self, normal: Vec3) -> f64 {
        ALBEDO * earth_view(normal.dot(&self.nadir), self.distance) * self.sun_height.max(0.0)
    }

    /// `normal` yönüne bakan birim alanın soğurduğu güç, W/m².
    fn absorbed(&self, normal: Vec3, absorptivity: f64, emissivity: f64) -> f64 {
        let direct = self.sun.map_or(0.0, |sun| normal.dot(&sun).max(0.0));
        let view = earth_view(normal.dot(&self.nadir), self.distance);
        let reflected = ALBEDO * view * self.sun_height.max(0.0);
        absorptivity * SOLAR_CONSTANT * (direct + reflected) + emissivity * EARTH_INFRARED * view
    }
}

impl ThermalSystem {
    pub fn initial(&self) -> ThermalState {
        ThermalState {
            body: self.initial,
            wings: self.initial,
            battery: self.initial,
        }
    }

    /// `dt` saniye ilerler. En hızlı düğümün zaman sabiti dakikalar olduğundan Euler yeter.
    /// `wings` takılı kanatlardır; hiç kanat yoksa kanat sıcaklığı değişmez.
    pub fn advance<'a>(
        &self,
        s: &ThermalState,
        around: &Surroundings,
        body_area: Vec3,
        wings: impl Iterator<Item = &'a Panel>,
        heat: InternalHeat,
        dt: f64,
    ) -> ThermalState {
        let (alpha, epsilon) = (self.body_absorptivity, self.body_emissivity);
        let mut body = heat.body - 2.0 * body_area.sum() * epsilon * emitted(s.body);
        for (axis, area) in [Vec3::x(), Vec3::y(), Vec3::z()]
            .iter()
            .zip(body_area.iter())
        {
            for normal in [*axis, -axis] {
                body += area * around.absorbed(normal, alpha, epsilon);
            }
        }

        let (alpha, epsilon) = (self.wing_absorptivity, self.wing_emissivity);
        let (mut wing, mut wing_area) = (heat.wings, 0.0);
        for panel in wings {
            let incoming = around.absorbed(panel.normal, alpha, epsilon)
                + around.absorbed(-panel.normal, alpha, epsilon);
            let conducted = self.wing_conductance * (s.body - s.wings);
            wing += panel.exposed_area * (incoming - 2.0 * epsilon * emitted(s.wings)) + conducted;
            body -= conducted;
            wing_area += panel.exposed_area;
        }

        let to_battery = self.battery_conductance * (s.body - s.battery);
        body -= to_battery;
        let wing_rate = if wing_area > 0.0 {
            wing / (wing_area * self.wing_heat_capacity)
        } else {
            0.0
        };
        ThermalState {
            body: s.body + dt * body / self.body_heat_capacity,
            wings: s.wings + dt * wing_rate,
            battery: s.battery + dt * (heat.battery + to_battery) / self.battery_heat_capacity,
        }
    }
}

/// Siyah cismin yaydığı güç, W/m².
fn emitted(celsius: f64) -> f64 {
    STEFAN_BOLTZMANN * (celsius + ZERO_CELSIUS).powi(4)
}

/// Düz bir yüzeyin gördüğü yarım kürede Dünya'nın payı (görüş katsayısı).
///
/// `cos`: yüzey normali ile Dünya'nın merkezi arasındaki açının kosinüsü; `h`: merkeze uzaklık /
/// yarıçap. Ufuk yüzeyi keserse Dünya'nın yalnızca bir bölümü görünür.
fn earth_view(cos: f64, h: f64) -> f64 {
    let full = cos / (h * h);
    let root = (h * h - 1.0).sqrt();
    // Dünya'nın görünen yarı açısının sinüsü 1/h'dir.
    if cos.abs() * h >= 1.0 {
        return full.max(0.0);
    }
    let sin = (1.0 - cos * cos).sqrt();
    let inside = (1.0 - h * h * cos * cos).sqrt();
    let edge = (root / (h * sin)).clamp(-1.0, 1.0).asin();
    let cut = (-root * cos / sin).clamp(-1.0, 1.0).acos();
    0.5 - edge / std::f64::consts::PI + (cos * cut - root * inside) / (std::f64::consts::PI * h * h)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::power::PowerSystem;

    /// Dünya'nın olmadığı kadar uzak.
    fn deep_space(sun: Option<Vec3>) -> Surroundings {
        Surroundings {
            sun,
            nadir: -Vec3::z(),
            sun_height: 0.0,
            distance: 1e9,
        }
    }

    /// Görüş katsayısı, tanımındaki integralin sayısal değeriyle uyuşmalı.
    #[test]
    fn earth_view_matches_direct_integration() {
        for h in [1.03_f64, 1.078, 1.5, 4.0] {
            for degrees in (0..=180).step_by(10) {
                let angle = f64::from(degrees).to_radians();
                let (s, c) = angle.sin_cos();
                // Dünya'nın görünen konisi üzerinde max(0, n·ω)/π toplanır.
                let half = (1.0 / h).asin();
                let (rings, sectors) = (400, 400);
                let mut sum = 0.0;
                for i in 0..rings {
                    let t = (f64::from(i) + 0.5) / f64::from(rings) * half;
                    for j in 0..sectors {
                        let p = (f64::from(j) + 0.5) / f64::from(sectors) * std::f64::consts::TAU;
                        sum += (c * t.cos() + s * t.sin() * p.cos()).max(0.0) * t.sin();
                    }
                }
                let cell = half / f64::from(rings) * std::f64::consts::TAU / f64::from(sectors);
                let expected = sum * cell / std::f64::consts::PI;
                let got = earth_view(c, h);
                assert!(
                    (got - expected).abs() < 1e-4,
                    "h {h}, {degrees}°: {got} {expected}"
                );
            }
        }
    }

    /// Güneş'e dik ince levhanın denge sıcaklığı: αS = 2εσT⁴.
    #[test]
    fn a_lone_wing_reaches_the_analytic_equilibrium() {
        let system = ThermalSystem {
            wing_conductance: 0.0,
            ..ThermalSystem::default()
        };
        let panels = PowerSystem::default().panels;
        let mut s = system.initial();
        for _ in 0..20_000 {
            s = system.advance(
                &s,
                &deep_space(Some(Vec3::y())),
                Vec3::zeros(),
                panels[..2].iter(),
                InternalHeat::default(),
                1.0,
            );
        }
        let expected = (0.9 * SOLAR_CONSTANT / (2.0 * 0.85 * STEFAN_BOLTZMANN)).powf(0.25);
        assert!(
            (s.wings + ZERO_CELSIUS - expected).abs() < 0.01,
            "{}",
            s.wings
        );
    }

    /// Dışarıyla alışveriş yokken içeri verilen her joule düğümlerde birikir.
    #[test]
    fn heat_moves_between_nodes_without_being_lost() {
        let system = ThermalSystem {
            body_emissivity: 0.0,
            wing_emissivity: 0.0,
            ..ThermalSystem::default()
        };
        let panels = PowerSystem::default().panels;
        let mut s = ThermalState {
            body: 20.0,
            wings: -40.0,
            battery: 5.0,
        };
        let energy = |s: &ThermalState| {
            s.body * system.body_heat_capacity
                + s.wings * system.wing_heat_capacity * 0.128
                + s.battery * system.battery_heat_capacity
        };
        let before = energy(&s);
        let heat = InternalHeat {
            body: 3.0,
            wings: -1.0,
            battery: 1.5,
        };
        for _ in 0..50_000 {
            let area = Vec3::new(0.034, 0.034, 0.01);
            s = system.advance(&s, &deep_space(None), area, panels[..2].iter(), heat, 0.1);
        }
        assert!((energy(&s) - before - 3.5 * 5_000.0).abs() < 1e-3);
        // Isıtılan batarya gövdeden sıcak, ısı çekilen kanatlar soğuktur.
        assert!(s.battery > s.body && s.body > s.wings);
    }
}
