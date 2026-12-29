//! Güneş panelleri, batarya ve yükler.
//!
//! Sadeleştirmeler: paneller birbirini gölgelemez, Dünya'dan yansıyan ışık elektrik üretmez,
//! bataryanın direnci ve sığası sıcaklıkla değişmez. Yaşlanma yalnızca arıza olarak vardır.
//! Son ikisi [`crate::mismatch`] ile gerçeğe eklenebilir.

use crate::mismatch::Cell;
use crate::thermal::ThermalState;
use crate::{Actuation, Vec3};

/// Dünya'nın Güneş'e ortalama uzaklığında ışınım, W/m².
pub const SOLAR_CONSTANT: f64 = 1_361.0;
/// Hücre veriminin verildiği sıcaklık, °C.
const CELL_REFERENCE: f64 = 28.0;

#[derive(Clone, Debug, PartialEq)]
pub struct Panel {
    pub name: String,
    /// Hücrelerin baktığı yön (gövde), birim vektör.
    pub normal: Vec3,
    /// Yalnızca hücrelerin alanı, m².
    pub cell_area: f64,
    /// Gövdenin dışına taşan yapının havaya gösterdiği alan (m²) ve merkezi (gövde, m).
    /// Gövdeye yapışık panelde alan sıfırdır.
    pub exposed_area: f64,
    pub centre: Vec3,
}

impl Panel {
    /// Gövdenin dışına taşan panel ayrı bir ısı düğümüdür.
    pub fn is_wing(&self) -> bool {
        self.exposed_area > 0.0
    }
}

#[derive(Clone, Debug, PartialEq)]
pub struct PowerSystem {
    pub panels: Vec<Panel>,
    /// 28 °C'de.
    pub cell_efficiency: f64,
    /// Her derecede verimin göreli değişimi, 1/K.
    pub cell_temperature_coefficient: f64,
    /// Panel ile bara arasındaki dönüştürücünün verimi.
    pub converter_efficiency: f64,
    /// 2S lityum iyon bataryanın sığası, Ah.
    pub capacity_ah: f64,
    pub resistance: f64,
    /// Bunun altında koruma devresi şarjı keser, °C: donmuş hücreyi doldurmak onu bozar.
    pub charge_minimum: f64,
    pub initial_soc: f64,
    /// Her zaman açık yükler, W.
    pub bus_load: f64,
    pub payload_load: f64,
    /// Bir tork çubuğunun 1 A·m²'deki tüketimi, W.
    pub rod_load: f64,
    /// Bir tepki tekerinin en büyük hızındaki tüketimi, W.
    pub wheel_load: f64,
    /// Batarya gerilimi (V) ve akımı (A) ölçümlerinin gürültüsü, 1σ.
    pub voltage_noise: f64,
    pub current_noise: f64,
}

impl Default for PowerSystem {
    fn default() -> Self {
        let panel = |name: &str, normal, cell_area| Panel {
            name: name.into(),
            normal,
            cell_area,
            exposed_area: 0.0,
            centre: Vec3::zeros(),
        };
        let wing = |name: &str, x| Panel {
            exposed_area: 0.064,
            centre: Vec3::new(x, 0.048, 0.0),
            ..panel(name, Vec3::y(), 0.054)
        };
        Self {
            panels: vec![
                wing("+X kanat", 0.155),
                wing("-X kanat", -0.155),
                panel("+Y gövde", Vec3::y(), 0.021),
                panel("-Y gövde", -Vec3::y(), 0.021),
            ],
            cell_efficiency: 0.29,
            cell_temperature_coefficient: -0.0023,
            converter_efficiency: 0.9,
            capacity_ah: 5.2,
            resistance: 0.12,
            charge_minimum: 0.0,
            initial_soc: 0.8,
            bus_load: 3.0,
            payload_load: 4.0,
            rod_load: 1.0,
            wheel_load: 0.4,
            voltage_noise: 0.005,
            current_noise: 0.005,
        }
    }
}

/// Son adımdaki güç durumu. Akım şarjda pozitiftir.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PowerState {
    pub soc: f64,
    /// Panellerden baraya gelebilecek güç, W.
    pub generation: f64,
    pub load: f64,
    /// Batarya doluyken veya donmuşken kullanılmayan üretim, W.
    pub unused: f64,
    /// Batarya boşken karşılanamayan yük, W.
    pub unserved: f64,
    pub battery_voltage: f64,
    pub battery_current: f64,
    /// Akımla yavaşça biriken gerilim, V; yalnızca model farkında vardır.
    pub polarization: f64,
}

impl PowerSystem {
    pub fn initial(&self) -> PowerState {
        PowerState {
            soc: self.initial_soc,
            generation: 0.0,
            load: 0.0,
            unused: 0.0,
            unserved: 0.0,
            battery_voltage: open_circuit_voltage(self.initial_soc),
            battery_current: 0.0,
            polarization: 0.0,
        }
    }

    /// Gövdedeki ve kanatlardaki panellerin baraya verebileceği güç, W.
    ///
    /// `sun`: gövde ekseninde Güneş yönü, gölgede `None`.
    pub fn generation(
        &self,
        sun: Option<Vec3>,
        lost: impl Fn(usize) -> bool,
        temperature: &ThermalState,
    ) -> [f64; 2] {
        let Some(sun) = sun else { return [0.0; 2] };
        let mut power = [0.0; 2];
        for (i, panel) in self.panels.iter().enumerate() {
            if lost(i) {
                continue;
            }
            let (part, celsius) = if panel.is_wing() {
                (1, temperature.wings)
            } else {
                (0, temperature.body)
            };
            let warm = 1.0 + self.cell_temperature_coefficient * (celsius - CELL_REFERENCE);
            power[part] += panel.cell_area
                * panel.normal.dot(&sun).max(0.0)
                * SOLAR_CONSTANT
                * self.cell_efficiency
                * warm.max(0.0)
                * self.converter_efficiency;
        }
        power
    }

    /// Dünya'dan yansıyan ışığın gövdedeki ve kanatlardaki panellerde üreteceği güç, W.
    ///
    /// `reflected`: verilen yöne bakan yüzeye düşen yansımanın Güneş ışınımına oranı.
    pub(crate) fn reflected(
        &self,
        reflected: impl Fn(Vec3) -> f64,
        lost: impl Fn(usize) -> bool,
    ) -> [f64; 2] {
        let mut power = [0.0; 2];
        for (_, panel) in self.panels.iter().enumerate().filter(|(i, _)| !lost(*i)) {
            power[usize::from(panel.is_wing())] += panel.cell_area
                * reflected(panel.normal)
                * SOLAR_CONSTANT
                * self.cell_efficiency
                * self.converter_efficiency;
        }
        power
    }

    pub fn load(&self, command: &Actuation, wheel_use: f64) -> f64 {
        let rods: f64 = command.dipole.iter().map(|m| m.abs() * self.rod_load).sum();
        let payload = if command.payload_on {
            self.payload_load
        } else {
            0.0
        };
        self.bus_load + payload + rods + wheel_use * self.wheel_load
    }

    /// Bataryayı `dt` saniye boyunca sabit güçle doldurur veya boşaltır. `celsius` bataryanın
    /// sıcaklığı, `cell` şu andaki eşdeğer devresidir. Kutuplanmayı çağıran yürütür.
    pub fn advance(
        &self,
        soc: f64,
        cell: Cell,
        generation: f64,
        load: f64,
        celsius: f64,
        dt: f64,
    ) -> PowerState {
        let net = generation - load;
        let Cell {
            volts: ocv,
            resistance: r,
        } = cell;
        // Uçlardaki güç: (ocv + r·i)·i = net.
        let discriminant = ocv * ocv + 4.0 * r * net;
        let mut current = (discriminant.max(0.0).sqrt() - ocv) / (2.0 * r);
        let per_amp = dt / 3_600.0 / self.capacity_ah;
        let (mut unused, mut unserved) = (0.0, 0.0);
        // Dolu veya donmuş batarya daha fazla almaz, boş batarya daha fazla vermez.
        let room = if celsius < self.charge_minimum {
            0.0
        } else {
            (1.0 - soc) / per_amp
        };
        let limit = (-soc / per_amp, room);
        if dt > 0.0 && !(limit.0..=limit.1).contains(&current) {
            current = current.clamp(limit.0, limit.1);
            let missing = net - (ocv + r * current) * current;
            unused = missing.max(0.0);
            unserved = (-missing).max(0.0);
        }
        PowerState {
            soc: (soc + current * per_amp).clamp(0.0, 1.0),
            generation,
            load,
            unused,
            unserved,
            battery_voltage: ocv + r * current,
            battery_current: current,
            polarization: 0.0,
        }
    }
}

/// Yüksüz gerilimin (V) gösterdiği doluluk; eğrinin tersi.
pub fn soc_at(voltage: f64) -> f64 {
    let (mut low, mut high) = (0.0, 1.0);
    for _ in 0..40 {
        let middle = 0.5 * (low + high);
        if open_circuit_voltage(middle) < voltage {
            low = middle;
        } else {
            high = middle;
        }
    }
    0.5 * (low + high)
}

/// Yüksüz gerilim, V. Lityum iyon hücre için temsili eğri, iki hücre seri.
pub fn open_circuit_voltage(soc: f64) -> f64 {
    const CELL: [(f64, f64); 8] = [
        (0.0, 3.00),
        (0.05, 3.30),
        (0.1, 3.45),
        (0.2, 3.58),
        (0.4, 3.70),
        (0.6, 3.85),
        (0.8, 4.00),
        (1.0, 4.18),
    ];
    let k = CELL[1..CELL.len() - 1]
        .iter()
        .filter(|(s, _)| *s <= soc)
        .count();
    let ((s0, v0), (s1, v1)) = (CELL[k], CELL[k + 1]);
    2.0 * (v0 + (v1 - v0) * (soc - s0) / (s1 - s0))
}

#[cfg(test)]
mod tests {
    use super::*;

    fn cell(p: &PowerSystem, soc: f64) -> Cell {
        Cell {
            volts: open_circuit_voltage(soc),
            resistance: p.resistance,
        }
    }

    #[test]
    fn generation_follows_sun_angle_eclipse_and_panel_loss() {
        let p = PowerSystem::default();
        let none = |_| false;
        let at = ThermalState {
            body: 28.0,
            wings: 28.0,
            battery: 20.0,
        };
        let total =
            |sun, lost: fn(usize) -> bool| -> f64 { p.generation(sun, lost, &at).iter().sum() };
        let full = total(Some(Vec3::y()), none);
        // Elle: 0,129 m² · 1361 · 0,29 · 0,9.
        assert!((full - 45.823).abs() < 0.01, "{full}");
        let tilted = Vec3::new(3f64.sqrt() / 2.0, 0.5, 0.0);
        assert!((total(Some(tilted), none) / full - 0.5).abs() < 1e-12);
        let back = total(Some(-Vec3::y()), none);
        assert!((back / full - 0.021 / 0.129).abs() < 1e-12);
        assert_eq!(total(Some(Vec3::x()), none), 0.0);
        assert_eq!(total(None, none), 0.0);
        let without_wings = total(Some(Vec3::y()), |i| i < 2);
        assert!((without_wings / full - 0.021 / 0.129).abs() < 1e-12);
        // Kanatlar 40° ısınınca yalnızca onların verimi düşer.
        let hot = ThermalState { wings: 68.0, ..at };
        let [body, wings] = p.generation(Some(Vec3::y()), none, &hot);
        let cool = p.generation(Some(Vec3::y()), none, &at);
        assert!(body == cool[0] && (wings / cool[1] - 0.908).abs() < 1e-12);
    }

    /// Üretilen enerji ya yüke, ya bataryaya, ya dirence gider; doluyken veya boşken kalan yazılır.
    #[test]
    fn energy_balance_closes_at_every_charge_level() {
        let p = PowerSystem::default();
        for soc in [0.0, 1e-7, 0.03, 0.5, 0.97, 1.0 - 1e-7, 1.0] {
            for (generation, load) in [(0.0, 7.0), (45.0, 3.0), (5.0, 5.0)] {
                let s = p.advance(soc, cell(&p, soc), generation, load, 20.0, 0.1);
                let i = s.battery_current;
                let stored = open_circuit_voltage(soc) * i;
                let heat = p.resistance * i * i;
                let error = generation - load - stored - heat - s.unused + s.unserved;
                assert!(error.abs() < 1e-9, "soc {soc}: {error}");
                assert!((0.0..=1.0).contains(&s.soc));
                let moved = (s.soc - soc) * p.capacity_ah * 3_600.0;
                assert!((moved - i * 0.1).abs() < 1e-9);
            }
        }
        assert!(p.advance(1.0, cell(&p, 1.0), 45.0, 3.0, 20.0, 0.1).unused > 41.0);
        assert!(p.advance(0.0, cell(&p, 0.0), 0.0, 7.0, 20.0, 0.1).unserved > 6.9);
        // Donmuş batarya dolmaz ama yükü beslemeyi sürdürür.
        let frozen = p.advance(0.5, cell(&p, 0.5), 45.0, 3.0, -1.0, 0.1);
        assert!(frozen.battery_current == 0.0 && (frozen.unused - 42.0).abs() < 1e-9);
        assert!(
            p.advance(0.5, cell(&p, 0.5), 0.0, 3.0, -1.0, 0.1)
                .battery_current
                < 0.0
        );
    }

    #[test]
    fn voltage_curve_is_continuous_and_rising() {
        let mut previous = open_circuit_voltage(0.0);
        assert_eq!(previous, 6.0);
        for k in 1..=1_000 {
            let v = open_circuit_voltage(f64::from(k) / 1_000.0);
            assert!(v > previous && v - previous < 0.02);
            previous = v;
            assert!((soc_at(v) - f64::from(k) / 1_000.0).abs() < 1e-9);
        }
        assert!((previous - 8.36).abs() < 1e-12);
    }
}
