//! Gerçek uydunun modelden farkı.
//!
//! Simülasyon ile yerdeki ikiz aynı denklemleri kullanır; bu farklar olmadan ikizin doğruluğu
//! gerçekte beklenecek olandan iyi görünür. Farkları ne uçuş yazılımı ne yer bilir. Hepsi sıfırken
//! gerçek, modelin kendisidir.

use crate::power::{PowerSystem, open_circuit_voltage};
use crate::thermal::ThermalSystem;

/// Direncin verildiği sıcaklık, °C.
const RESISTANCE_REFERENCE: f64 = 20.0;

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Mismatch {
    /// Akım ölçümüne eklenen sabit (A) ve ölçümün göreli ölçek hatası.
    pub current_offset: f64,
    pub current_scale: f64,
    /// Gerilim ölçümüne eklenen sabit, V.
    pub voltage_offset: f64,
    /// Yüksüz gerilim eğrisinin veri sayfasından en büyük farkı, V. Uçlarda fark yoktur.
    pub curve: f64,
    /// İç direncin 20 °C'nin altındaki her derecede göreli artışı, 1/K.
    pub cold_resistance: f64,
    /// Akım sürdükçe yavaşça biriken gerilim: direnci (Ω) ve zaman sabiti (s).
    pub polarization_resistance: f64,
    pub polarization_time: f64,
    /// Dünya'dan yansıyan ışığın elektrik üretimine katılan payı, 0–1.
    pub albedo: f64,
    /// Isı değerlerinin göreli farkları.
    pub wing_heat_capacity: f64,
    pub wing_emissivity: f64,
    pub body_absorptivity: f64,
    pub battery_conductance: f64,
}

/// Bataryanın bir andaki eşdeğer devresi: yüksüz gerilim (V) ve ona seri direnç (Ω).
#[derive(Clone, Copy, Debug)]
pub struct Cell {
    pub volts: f64,
    pub resistance: f64,
}

impl Mismatch {
    pub(crate) fn cell(
        &self,
        system: &PowerSystem,
        soc: f64,
        polarization: f64,
        celsius: f64,
    ) -> Cell {
        let bend = self.curve * (std::f64::consts::TAU * soc).sin();
        let cold = (RESISTANCE_REFERENCE - celsius).max(0.0);
        Cell {
            volts: open_circuit_voltage(soc) + bend + polarization,
            resistance: system.resistance * (1.0 + self.cold_resistance * cold),
        }
    }

    /// `current` akımı `dt` saniye aktıktan sonraki kutuplanma, V.
    pub(crate) fn polarize(&self, polarization: f64, current: f64, dt: f64) -> f64 {
        if self.polarization_time <= 0.0 {
            return 0.0;
        }
        let target = current * self.polarization_resistance;
        polarization + (target - polarization) * dt / self.polarization_time
    }

    pub(crate) fn thermal(&self, design: &ThermalSystem) -> ThermalSystem {
        ThermalSystem {
            wing_heat_capacity: design.wing_heat_capacity * (1.0 + self.wing_heat_capacity),
            wing_emissivity: design.wing_emissivity * (1.0 + self.wing_emissivity),
            body_absorptivity: design.body_absorptivity * (1.0 + self.body_absorptivity),
            battery_conductance: design.battery_conductance * (1.0 + self.battery_conductance),
            ..design.clone()
        }
    }
}
