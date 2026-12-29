//! Manyetometrenin sabit sapmasının uçuşta kestirimi.
//!
//! Alanın şiddeti yönelimden bağımsızdır: sapma `b`, ölçülen şiddeti modelinkinden yaklaşık
//! `m̂·b` kadar ayırır. Uydu alana göre döndükçe üç eksen de gözlenir. Yönelim ve jiroskop
//! kullanılmadığı için onların arızasını gizlemez, onlardan da etkilenmez.

use crate::math::{IDENTITY, M3, V3, add, apply, dot, mix, norm, scale, sub};

/// Tek ölçümün belirsizliği, tesla. Gürültüden (0,1 µT) büyüktür: modelin kendi hatası
/// dakikalarca aynı yönde kalır ve çok ölçümle azalmaz.
const SIGMA: f64 = 1e-6;
/// Sapmanın başlangıç belirsizliği, tesla.
const INITIAL_BIAS: f64 = 3e-7;
/// Bundan büyük şiddet farkı sapma değil, bozuk ölçümdür.
const LARGEST_MISMATCH: f64 = 2e-6;

#[derive(Clone)]
pub struct Calibration {
    bias: V3,
    covariance: M3,
}

impl Calibration {
    pub fn new() -> Self {
        Self {
            bias: [0.0; 3],
            covariance: mix([[0.0; 3]; 3], INITIAL_BIAS * INITIAL_BIAS, IDENTITY),
        }
    }

    /// `measured` gövdede ölçülen alan, `model` alanın beklenen şiddeti (tesla). Sapması
    /// çıkarılmış ölçümü döner.
    pub fn correct(&mut self, measured: V3, model: f64) -> V3 {
        let corrected = sub(measured, self.bias);
        let strength = norm(corrected);
        let mismatch = strength - model;
        if strength > 0.0 && mismatch.abs() < LARGEST_MISMATCH {
            let h = scale(corrected, 1.0 / strength);
            let ph = apply(self.covariance, h);
            let gain = scale(ph, 1.0 / (dot(h, ph) + SIGMA * SIGMA));
            self.bias = add(self.bias, scale(gain, mismatch));
            self.covariance = core::array::from_fn(|i| {
                core::array::from_fn(|j| self.covariance[i][j] - gain[i] * ph[j])
            });
        }
        sub(measured, self.bias)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const BIAS: V3 = [1.5e-7, -1e-7, 2e-7];

    fn field(k: u32) -> V3 {
        let phase = f64::from(k) * 1e-3;
        let direction = [libm::cos(phase), libm::sin(phase), libm::sin(0.4 * phase)];
        scale(direction, 3e-5)
    }

    #[test]
    fn learns_the_bias_from_field_strength_alone() {
        let mut c = Calibration::new();
        for k in 0..20_000 {
            c.correct(add(field(k), BIAS), norm(field(k)));
        }
        let left = norm(sub(c.bias, BIAS));
        assert!(left < 1e-8, "kalan sapma {left:e} T");
    }

    #[test]
    fn a_broken_reading_does_not_change_the_bias() {
        let mut c = Calibration::new();
        c.correct([6e-5, 0.0, 0.0], 3e-5);
        c.correct([0.0; 3], 3e-5);
        c.correct([f64::NAN; 3], 3e-5);
        assert_eq!(c.bias, [0.0; 3]);
    }
}
