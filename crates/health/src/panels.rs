//! Panellerin üretiminin tasarıma oranı.
//!
//! Hücrenin verimi sıcaklığına bağlıdır ve kanatların sıcaklığı ölçülmez; tasarımın ısı modeli
//! telemetrideki konum ve yönelimle yürütülerek bulunur.

use sim_core::power::open_circuit_voltage;
use sim_core::thermal::{InternalHeat, Surroundings, ThermalState};
use sim_core::{EARTH_RADIUS, environment};

use crate::{Design, Light, Loads, Sample, mean, sun_at};

/// Isı modelinin adımı, s.
const STEP: f64 = 10.0;
/// Bundan uzun süre bilinmeyen uydunun sıcaklığı da bilinmez, s.
const LONGEST_GAP: f64 = 95.0;
/// Kanatlar başlangıç sıcaklığını bu sürede unutur, s; zaman sabitleri yaklaşık 6 dakikadır.
const WARM_UP: f64 = 1_800.0;
/// Tasarımın bundan az üretim beklediği ölçümler oranı belirlemez, W.
const LEAST_POWER: f64 = 8.0;
/// Bunun üstünde batarya üretimin tamamını almayabilir.
const NEARLY_FULL: f64 = 0.985;

/// Her ölçüm anında gövde ve kanat sıcaklıkları; bilinmiyorsa yoktur.
pub fn wing_temperatures(design: &Design, samples: &[Sample]) -> Vec<Option<ThermalState>> {
    let mut state = design.thermal.initial();
    let mut since = f64::NEG_INFINITY;
    let mut result = Vec::with_capacity(samples.len());
    for (i, s) in samples.iter().enumerate() {
        let previous = i.checked_sub(1).map(|i| &samples[i]);
        match previous {
            Some(p) if s.time - p.time <= LONGEST_GAP && p.attitude.is_some() => {
                advance(design, &mut state, p, s);
            }
            // Bataryanın sıcaklığı gövdeninkine yakındır.
            _ => {
                let celsius = s.battery_c.unwrap_or(design.thermal.initial);
                state = ThermalState {
                    body: celsius,
                    wings: celsius,
                    battery: celsius,
                };
                since = s.time;
            }
        }
        result.push((s.time - since >= WARM_UP).then_some(state));
    }
    result
}

/// İki ölçüm arasında konum ve yönelim doğrusal değişmiş sayılır.
fn advance(design: &Design, state: &mut ThermalState, from: &Sample, to: &Sample) {
    let (Some(a), Some(b)) = (from.attitude, to.attitude.or(from.attitude)) else {
        return;
    };
    let steps = ((to.time - from.time) / STEP).ceil().max(1.0);
    let dt = (to.time - from.time) / steps;
    for k in 0..steps as u32 {
        let share = (f64::from(k) + 0.5) / steps;
        let time = from.time + share * (to.time - from.time);
        let position = from.position.lerp(&to.position, share);
        let inverse = a.nlerp(&b, share).inverse();
        let sun = sun_at(time);
        let up = position.normalize();
        let lit = !environment::in_eclipse(position, sun);
        let sun_body = lit.then(|| inverse * sun);
        let power = &design.power;
        let generation = power.generation(sun_body, |_| false, state);
        let [from_body, from_wings] = generation.map(|p| p / power.converter_efficiency);
        let heat = InternalHeat {
            body: power.bus_load - from_body,
            wings: -from_wings,
            battery: 0.0,
        };
        let around = Surroundings {
            sun: sun_body,
            nadir: inverse * -up,
            sun_height: up.dot(&sun),
            distance: position.norm() / EARTH_RADIUS,
        };
        let wings = power.panels.iter().filter(|p| p.is_wing());
        *state = design
            .thermal
            .advance(state, &around, design.body_area, wings, heat, dt);
        // Gövdenin sıcaklığı bataryanınkinden bilinir.
        if let Some(celsius) = from.battery_c {
            (state.body, state.battery) = (celsius, celsius);
        }
    }
}

/// Güneşteyken bataryaya giren güç ile tüketimin toplamı üretimdir.
pub fn fit(
    design: &Design,
    span: &[Sample],
    temperatures: &[Option<ThermalState>],
    loads: &Loads,
    open_volts: impl Fn(&Sample) -> f64,
) -> Option<(f64, f64)> {
    let full = open_circuit_voltage(NEARLY_FULL);
    let ratios = span.iter().zip(temperatures).filter_map(|(s, state)| {
        let (state, attitude) = ((*state)?, s.attitude?);
        // Dolu ya da donmuş batarya üretimin tamamını almaz.
        let takes_all = open_volts(s) < full
            && s.battery_c
                .is_some_and(|c| c > design.power.charge_minimum + 2.0);
        if s.light != Light::Sun || !s.pointed || !takes_all {
            return None;
        }
        let sun = attitude.inverse() * sun_at(s.time);
        let expected: f64 = design
            .power
            .generation(Some(sun), |_| false, &state)
            .iter()
            .sum();
        (expected > LEAST_POWER).then(|| (s.battery_power() + loads.at(design, s)) / expected)
    });
    mean(ratios)
}
