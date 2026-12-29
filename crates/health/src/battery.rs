//! Bataryanın sığası ve iç direnci:
//! `gerilim = yüksüz(doluluk₀ + yük / sığa) + direnç · akım + kutuplanma · süzülmüş akım`.
//!
//! Yük, uydunun saydığı Ah'tir; kayıtlar arasında kaçan akım değişimleri de içindedir. Kutuplanma
//! hesaba katılmazsa gölgede yavaşça artan gerilim düşümü küçülmüş bir batarya gibi görünür.

use sim_core::power::open_circuit_voltage;
use sim_core::{Matrix, Vec3};

use crate::{Design, FEWEST, Light, Quirks, Sample, mean, sun_at};

pub struct Fit {
    /// Değer ve 1σ belirsizlik.
    pub capacity: (f64, f64),
    pub resistance: (f64, f64),
}

/// Dilimde akan yük tasarım sığasının bu kadarından azsa sığa ölçülemez: gerilimdeki değişim
/// gürültüde kalır. Gölgeye girmeyen yörüngede batarya hep doludur.
const LEAST_SWING: f64 = 0.03;
/// Kutuplanma için denenen zaman sabitleri, s: 5 dakikadan 80 dakikaya, √2 katlarıyla.
const FASTEST: f64 = 300.0;
const TIMES: i32 = 9;
/// Bundan uzun süre bilinmeyen bataryanın kutuplanması da bilinmez, s.
const LONGEST_GAP: f64 = 95.0;
/// Paneller bu kadar üretecekken akım [`IDLE`] altındaysa batarya doludur, W ve A.
const PLENTY: f64 = 15.0;
const IDLE: f64 = 0.15;

/// Paneller bolca üretirken akım yoksa batarya doludur.
fn is_full(design: &Design, s: &Sample) -> bool {
    // Donmuş batarya da akım almaz.
    let warm = s
        .battery_c
        .is_none_or(|c| c > design.power.charge_minimum + 2.0);
    let idle = s.amps.abs() < IDLE && s.volts > open_circuit_voltage(0.9);
    let Some(attitude) = s.attitude.filter(|_| idle && warm) else {
        return false;
    };
    let sun = attitude.inverse() * sun_at(s.time);
    let temperature = design.thermal.initial();
    let power = design.power.generation(Some(sun), |_| false, &temperature);
    s.light == Light::Sun && s.pointed && power.iter().sum::<f64>() > PLENTY
}

/// Dolu bataryaya akım girmez: o sırada ölçülen, sensörün sapmasıdır.
pub fn current_offset(design: &Design, span: &[Sample]) -> Option<f64> {
    let full = span.iter().filter(|s| is_full(design, s));
    mean(full.map(|s| s.amps)).map(|(offset, _)| offset)
}

/// Her ölçümde `time` zaman sabitiyle süzülmüş akımı yazar.
pub fn filter_current(samples: &mut [Sample], time: f64) {
    for i in 0..samples.len() {
        samples[i].slow_amps = match i.checked_sub(1).map(|k| samples[k]) {
            Some(p) if samples[i].time - p.time <= LONGEST_GAP => {
                let dt = samples[i].time - p.time;
                let average = (samples[i].charge_ah - p.charge_ah) * 3_600.0 / dt;
                average + (p.slow_amps - average) * (-dt / time).exp()
            }
            _ => samples[i].amps,
        };
    }
}

/// Kutuplanmanın direnci (Ω) ve zaman sabiti (s); `samples` o sabitle süzülür.
///
/// Yalnızca dolu bataryadan ölçülür: akım ve doluluk değişmezken gerilimin yavaşça düşmesinin
/// başka nedeni yoktur. Böylece gerilim eğrisinin ve direncin model hataları karışmaz.
pub fn polarization(design: &Design, samples: &mut [Sample]) -> (f64, f64) {
    let full: Vec<usize> = (0..samples.len())
        .filter(|&i| is_full(design, &samples[i]))
        .collect();
    let mut best = (f64::INFINITY, 0.0, FASTEST);
    for k in 0..TIMES {
        let time = FASTEST * 2f64.powf(f64::from(k) / 2.0);
        filter_current(samples, time);
        let points = full
            .iter()
            .map(|&i| (samples[i].slow_amps, samples[i].volts));
        if let Some((ohm, squares)) = slope_of_line(points)
            && squares < best.0
        {
            best = (squares, ohm, time);
        }
    }
    filter_current(samples, best.2);
    (best.1, best.2)
}

/// Doğrunun eğimi ve açıklayamadığı kareler toplamı. Belirsizliğinden ayrılamayan ya da
/// fiziksel olmayan (negatif) eğim sıfır sayılır.
fn slope_of_line(points: impl Iterator<Item = (f64, f64)> + Clone) -> Option<(f64, f64)> {
    let n = points.clone().count() as f64;
    if n < FEWEST as f64 {
        return None;
    }
    let sum = |f: fn((f64, f64)) -> f64| points.clone().map(f).sum::<f64>() / n;
    let (x, y) = (sum(|p| p.0), sum(|p| p.1));
    let spread: f64 = points.clone().map(|p| (p.0 - x).powi(2)).sum();
    let total: f64 = points.clone().map(|p| (p.1 - y).powi(2)).sum();
    let shared: f64 = points.map(|p| (p.0 - x) * (p.1 - y)).sum();
    let slope = shared / spread;
    let squares = total - slope * shared;
    let sigma = (squares / (n - 2.0) / spread).sqrt();
    Some(if slope > 3.0 * sigma {
        (slope, squares)
    } else {
        (0.0, total)
    })
}

/// Gauss-Newton ile en küçük kareler. Batarya yeterince çalışmadıysa belirsizlik büyür.
pub fn fit(design: &Design, span: &[Sample], quirks: &Quirks) -> Option<Fit> {
    if span.len() < FEWEST {
        return None;
    }
    let power = &design.power;
    let charges = || span.iter().map(|s| s.charge_ah);
    let swing = charges().fold(f64::MIN, f64::max) - charges().fold(f64::MAX, f64::min);
    if swing < LEAST_SWING * power.capacity_ah {
        return None;
    }
    let start = span[0].charge_ah;
    // Bilinmeyenler: dilim başındaki doluluk, 1/sığa, direnç.
    let mut x = Vec3::new(0.8, 1.0 / power.capacity_ah, power.resistance);
    let mut normal = Matrix::zeros();
    let mut squares = 0.0;
    for _ in 0..12 {
        normal = Matrix::zeros();
        squares = 0.0;
        let mut gradient = Vec3::zeros();
        for s in span {
            let charge = s.charge_ah - start;
            let soc = x[0] + x[1] * charge;
            let slope = slope(soc);
            let error = quirks.open_volts(s, x[2]) - open_circuit_voltage(soc);
            let row = Vec3::new(slope, slope * charge, s.amps);
            normal += row * row.transpose();
            gradient += row * error;
            squares += error * error;
        }
        let step = normal.try_inverse()? * gradient;
        x += step;
        if step.amax() < 1e-9 {
            break;
        }
    }
    let covariance = normal.try_inverse()?;
    // Model gürültüden kötü uyuyorsa belirsizlik de o kadar büyüktür.
    let noise = squares / (span.len() - 3) as f64;
    let variance = noise.max(power.voltage_noise.powi(2));
    let sigma = |i: usize| (covariance[(i, i)] * variance).sqrt();
    let capacity = 1.0 / x[1];
    let physical = x[1] > 0.0 && x.iter().all(|v| v.is_finite());
    physical.then(|| Fit {
        capacity: (capacity, sigma(1) * capacity * capacity),
        resistance: (x[2], sigma(2)),
    })
}

/// Yüksüz gerilim eğrisinin eğimi, V.
fn slope(soc: f64) -> f64 {
    const STEP: f64 = 1e-3;
    (open_circuit_voltage(soc + STEP) - open_circuit_voltage(soc - STEP)) / (2.0 * STEP)
}

impl Quirks {
    /// Akımın dirençte ve kutuplanmada düşürdüğü gerilim çıkarılınca kalan, V.
    pub(crate) fn open_volts(&self, s: &Sample, resistance: f64) -> f64 {
        s.volts - resistance * s.amps - self.polarization * s.slow_amps
    }
}
