//! Uydunun telemetriden bilinen son hâli: geleceğe koşulacak modelin başlangıcı.
//!
//! Koşuda uçuş yazılımı yeni açılır ve yönelimini bulmak için Güneş'i görmesi gerekir. Bu yüzden
//! başlangıç, ardından yeterince güneş olan son telemetridir: gölgede birkaç on dakika eskidir.

use nalgebra::{SMatrix, SVector};
use sim_core::power::{open_circuit_voltage, soc_at};
use sim_core::radio::coast;
use sim_core::thermal::ThermalState;
use sim_core::{EARTH_MU, State, Vec3, environment};
use twin_protocol::{Fault, Housekeeping, Mode};

use crate::{Assessment, Design, Light, Sample, battery, panels, remove_offset, sun_at, thinned};

/// Yörünge, bu süredeki konumlardan bulunur, s.
const ARC: f64 = 6_000.0;
/// Daha kısa bir yay hızı yeterince belirlemez, s.
const SHORTEST_ARC: f64 = 300.0;
/// Dönüş hızı bu kadar arayla iki yönelimden bulunur, s.
const RATE_BASE: f64 = 25.0;

/// Yeni açılan uçuş yazılımı bu sürede yönelimi bulur, Güneş'e ve sonra Dünya'ya döner, s.
const SETTLING: f64 = 900.0;
/// Başlangıç en çok bu kadar geriye alınır, s: bir yörünge.
const LONGEST_REWIND: f64 = 6_000.0;

/// Yerin, uydunun bilinen son hâli hakkında bildikleri. Ayarlar hep son telemetridendir.
#[derive(Clone, Copy, Debug)]
pub struct Known {
    /// `state`'in anı, uydunun saatiyle.
    pub time_us: u64,
    /// `time` sıfırdır; tekerler durgun sayılır.
    pub state: State,
    pub mode: Mode,
    pub fault: Option<Fault>,
    pub payload_on: bool,
    pub payload_enabled: bool,
    /// Uydu batarya sıcaklığını ölçemiyor.
    pub thermometer_lost: bool,
    /// Uydunun kestirdiği jiroskop sapması, rad/s.
    pub gyro_bias: Vec3,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Unknown {
    /// Yörüngeyi bulacak kadar telemetri yok.
    TooLittleTelemetry,
    /// Uydu dönüyor: yönelimi iki telemetri arasında izlenemez.
    NotPointed,
}

/// `found`, aynı telemetrinin [`crate::assess`] sonucudur.
pub fn known_state<'a>(
    design: &Design,
    found: &Assessment,
    statuses: impl DoubleEndedIterator<Item = (u64, &'a Housekeeping)> + Clone,
) -> Result<Known, Unknown> {
    let (time_us, hk) = statuses
        .clone()
        .rev()
        .find(|(t, hk)| Sample::new(*t, hk).is_some())
        .ok_or(Unknown::TooLittleTelemetry)?;
    let latest = Sample::new(time_us, hk).ok_or(Unknown::TooLittleTelemetry)?;
    if !latest.steady || latest.attitude.is_none() {
        return Err(Unknown::NotPointed);
    }
    let design = design.updated(found);
    let mut samples = thinned(statuses);
    // Seyreltme son ölçümü atlamış olabilir.
    samples.retain(|s| s.time < latest.time);
    samples.push(latest);
    let quirks = &found.quirks;
    remove_offset(&mut samples, quirks.current_offset);
    battery::filter_current(&mut samples, quirks.polarization_time);
    let (position, velocity) = recent_orbit(&samples).ok_or(Unknown::TooLittleTelemetry)?;
    samples.truncate(outset(&samples, position, velocity) + 1);
    let last = samples[samples.len() - 1];
    let attitude = last.attitude.ok_or(Unknown::NotPointed)?;
    let (position, velocity) = recent_orbit(&samples).ok_or(Unknown::TooLittleTelemetry)?;
    let from = arc(&samples);
    let earlier = samples[from..]
        .iter()
        .rev()
        .find(|s| last.time - s.time >= RATE_BASE);
    let rate = earlier.and_then(|s| {
        let turn = s.attitude?.inverse() * attitude;
        Some(turn.scaled_axis() / (last.time - s.time))
    });

    // Birkaç ölçümün ortalaması; aralarındaki yük sayaçtan bilinir.
    let power = &design.power;
    let recent = &samples[samples.len().saturating_sub(10)..];
    let soc = recent.iter().map(|s| {
        let then = soc_at(quirks.open_volts(s, power.resistance));
        then + (last.charge_ah - s.charge_ah) / power.capacity_ah
    });
    let soc = (soc.sum::<f64>() / recent.len() as f64).clamp(0.0, 1.0);
    let mut electrical = power.initial();
    electrical.soc = soc;
    electrical.battery_current = last.amps;
    electrical.polarization = quirks.polarization * last.slow_amps;
    electrical.battery_voltage =
        open_circuit_voltage(soc) + power.resistance * last.amps + electrical.polarization;

    let modelled = panels::wing_temperatures(&design, &samples).pop().flatten();
    let celsius = last.battery_c.unwrap_or(design.thermal.initial);
    let thermal = modelled.unwrap_or(ThermalState {
        body: celsius,
        wings: celsius,
        battery: celsius,
    });
    Ok(Known {
        time_us: (last.time * 1e6).round() as u64,
        state: State {
            time: 0.0,
            position,
            velocity,
            attitude,
            rate: rate.unwrap_or_default(),
            wheel_momentum: Vec3::zeros(),
            power: electrical,
            thermal,
        },
        mode: hk.mode,
        fault: hk.fault,
        payload_on: hk.payload_on,
        payload_enabled: hk.payload_enabled,
        thermometer_lost: hk.battery_c.is_none(),
        gyro_bias: Vec3::from(hk.gyro_bias.map(f64::from)),
    })
}

/// Başlangıç olacak ölçümün sırası: ardından [`SETTLING`] boyunca güneş olan en yenisi. Yoksa
/// son ölçüm. `position` ve `velocity` son ölçüm anındadır.
fn outset(samples: &[Sample], position: Vec3, velocity: Vec3) -> usize {
    const STEP: f64 = 30.0;
    let newest = samples.len() - 1;
    let now = samples[newest].time;
    let lit = |p, time| !environment::in_eclipse(p, sun_at(time));
    // Bakılan ölçümden sonraki ilk gölge: önce gelecekten, sonra geriye doğru ölçümlerden.
    let (mut p, mut v, mut time) = (position, velocity, now);
    let mut dark_from = f64::INFINITY;
    while time < now + SETTLING {
        (p, v) = coast(p, v, STEP);
        time += STEP;
        if !lit(p, time) {
            dark_from = time;
            break;
        }
    }
    for (i, s) in samples.iter().enumerate().rev() {
        if now - s.time > LONGEST_REWIND {
            break;
        }
        if s.light != Light::Sun {
            dark_from = s.time;
        } else if s.time + SETTLING < dark_from && s.steady && s.attitude.is_some() {
            return i;
        }
    }
    newest
}

/// Yörüngenin bulunduğu yayın ilk ölçümü.
fn arc(samples: &[Sample]) -> usize {
    let last = samples[samples.len() - 1].time;
    samples.partition_point(|s| s.time < last - ARC)
}

fn recent_orbit(samples: &[Sample]) -> Option<(Vec3, Vec3)> {
    orbit(&samples[arc(samples)..])
}

type Orbit = SVector<f64, 6>;

/// Son ölçüm anındaki konum ve hız: yalnızca çekimle ilerleyen ve GPS noktalarına en küçük
/// karelerle uyan yörünge.
fn orbit(samples: &[Sample]) -> Option<(Vec3, Vec3)> {
    let last = samples.last()?;
    let before = samples[..samples.len() - 1].last()?;
    if last.time - samples[0].time < SHORTEST_ARC {
        return None;
    }
    // İlk tahmin: son iki nokta arasındaki ortalama hız, çekimin yarı aralıktaki etkisiyle.
    let dt = last.time - before.time;
    let pull = -last.position * (EARTH_MU / last.position.norm().powi(3));
    let velocity = (last.position - before.position) / dt + pull * (dt / 2.0);
    let mut x = Orbit::zeros();
    x.fixed_rows_mut::<3>(0).copy_from(&last.position);
    x.fixed_rows_mut::<3>(3).copy_from(&velocity);
    for _ in 0..8 {
        let nominal = positions(&x, samples);
        let moved: Vec<(f64, Vec<Vec3>)> = (0..6)
            .map(|i| {
                let step = if i < 3 { 10.0 } else { 0.01 };
                let mut other = x;
                other[i] += step;
                (step, positions(&other, samples))
            })
            .collect();
        let mut normal = SMatrix::<f64, 6, 6>::zeros();
        let mut gradient = Orbit::zeros();
        for (k, sample) in samples.iter().enumerate() {
            let error = sample.position - nominal[k];
            for axis in 0..3 {
                let row = Orbit::from_fn(|i, _| {
                    let (step, positions) = &moved[i];
                    (positions[k][axis] - nominal[k][axis]) / step
                });
                normal += row * row.transpose();
                gradient += row * error[axis];
            }
        }
        let step = normal.cholesky()?.solve(&gradient);
        x += step;
        if step.fixed_rows::<3>(3).amax() < 1e-7 {
            break;
        }
    }
    let found = (x.fixed_rows::<3>(0).into(), x.fixed_rows::<3>(3).into());
    x.iter().all(|v| v.is_finite()).then_some(found)
}

/// Yörüngenin her ölçüm anındaki konumu; `x` son ölçüm anındadır.
fn positions(x: &Orbit, samples: &[Sample]) -> Vec<Vec3> {
    const STEP: f64 = 15.0;
    let (mut p, mut v): (Vec3, Vec3) = (x.fixed_rows::<3>(0).into(), x.fixed_rows::<3>(3).into());
    let mut result = vec![p; samples.len()];
    for k in (0..samples.len() - 1).rev() {
        let gap = samples[k].time - samples[k + 1].time;
        let steps = (-gap / STEP).ceil().max(1.0);
        for _ in 0..steps as u32 {
            (p, v) = coast(p, v, gap / steps);
        }
        result[k] = p;
    }
    result
}
