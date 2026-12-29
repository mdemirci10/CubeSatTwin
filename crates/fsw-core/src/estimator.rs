//! Yönelim kestirimi: çarpımsal Kalman süzgeci (MEKF).
//!
//! Durum, gövdeden ECI'ye dönüş ve jiroskop sapmasıdır. Jiroskop dönüşü ilerletir; Güneş ve
//! manyetik alan yönleri düzeltir. Hata vektörü gövde ekseninde `[δθ, δb]`'dir, kovaryans
//! `[[a, b], [bᵀ, c]]` bloklarıyla tutulur.

use crate::math::{
    IDENTITY, M3, Quat, V3, add, align, apply, conjugate, dot, inverse, mix, mul, norm, qmul,
    rotate, scale, skew, small_rotation, sub, symmetric, transpose, unit,
};

/// Güneş yönünün belirsizliği, rad (1σ).
const SUN_SIGMA: f64 = 0.006;
/// Manyetik ölçümün belirsizliği, tesla (1σ). Alan modelinin hatasını ve
/// [`crate::calibration`] sonrasında kalan sapmayı da karşılar. Yöndeki karşılığı zayıf alanda
/// (Güney Atlantik'te 20 µT) kutuptakinin iki katından büyüktür.
const FIELD_SIGMA: f64 = 4e-7;
/// Jiroskop gürültüsü, rad/s; sapmasının bir saniyedeki yürüyüşü, rad/s.
const GYRO_SIGMA: f64 = 2.5e-4;
const BIAS_WALK: f64 = 1e-6;
/// Başlangıç belirsizlikleri: yönelim (rad) ve veri sayfasındaki en büyük sapma (rad/s).
const INITIAL_ANGLE: f64 = 0.03;
const INITIAL_BIAS: f64 = 2e-3;
/// Kestirimin kullanılabilmesi için en büyük toplam belirsizlik: 2°, rad².
const MAX_VARIANCE: f64 = 0.035 * 0.035;

#[derive(Clone)]
pub struct Estimator {
    dt: f64,
    q: Option<Quat>,
    bias: V3,
    a: M3,
    b: M3,
    c: M3,
    previous_gyro: Option<V3>,
    /// Ölçümlerin kestirimle uyumsuzluğunun süzülmüş ölçüsü; sağlıklıyken 1–2'dir.
    disagreement: f64,
}

/// Aynı yönün gövdede ölçülen ve ECI'de bilinen hâli, birim vektörler.
#[derive(Clone, Copy)]
pub struct Direction {
    pub body: V3,
    pub eci: V3,
    /// Ölçümün belirsizliği, rad (1σ).
    pub sigma: f64,
}

impl Direction {
    pub fn sun(body: V3, eci: V3) -> Option<Self> {
        Some(Self {
            body: unit(body)?,
            eci: unit(eci)?,
            sigma: SUN_SIGMA,
        })
    }

    /// Alanlar tesla cinsindendir.
    pub fn field(body: V3, eci: V3) -> Option<Self> {
        Some(Self {
            body: unit(body)?,
            eci: unit(eci)?,
            sigma: FIELD_SIGMA / norm(eci),
        })
    }
}

impl Estimator {
    pub fn new(dt: f64) -> Self {
        Self {
            dt,
            q: None,
            bias: [0.0; 3],
            a: [[0.0; 3]; 3],
            b: [[0.0; 3]; 3],
            c: [[0.0; 3]; 3],
            previous_gyro: None,
            disagreement: 0.0,
        }
    }

    /// Kestirim yeterince oturduysa yönelim.
    pub fn attitude(&self) -> Option<Quat> {
        self.q.filter(|_| trace(self.a) < MAX_VARIANCE)
    }

    /// `eci` yönünün gövdedeki yeri yeterince iyi biliniyorsa yönelim. Yönün kendi
    /// etrafındaki dönüş bilinmeyebilir; Güneş'e yönelmek için gerekmez.
    pub fn attitude_toward(&self, eci: V3) -> Option<Quat> {
        self.q.filter(|q| {
            let n = skew(rotate(conjugate(*q), eci));
            trace(mul(mul(n, self.a), transpose(n))) < MAX_VARIANCE
        })
    }

    pub fn bias(&self) -> V3 {
        self.bias
    }

    pub fn disagreement(&self) -> f64 {
        self.disagreement
    }

    pub fn update(&mut self, gyro: V3, sun: Option<Direction>, field: Option<Direction>) {
        // Aralık boyunca hız, uçlardaki ölçümlerin ortalamasıdır.
        let mean = scale(add(gyro, self.previous_gyro.unwrap_or(gyro)), 0.5);
        self.previous_gyro = Some(gyro);
        let Some(q) = self.q else {
            if let (Some(s), Some(f)) = (sun, field) {
                self.start(s, f);
            }
            return;
        };
        self.q = Some(self.propagate(q, sub(mean, self.bias)));
        for direction in [sun, field].into_iter().flatten() {
            self.correct(direction);
        }
    }

    fn start(&mut self, sun: Direction, field: Direction) {
        self.q = align((sun.body, sun.eci), (field.body, field.eci));
        self.bias = [0.0; 3];
        self.a = mix([[0.0; 3]; 3], INITIAL_ANGLE * INITIAL_ANGLE, IDENTITY);
        self.b = [[0.0; 3]; 3];
        self.c = mix([[0.0; 3]; 3], INITIAL_BIAS * INITIAL_BIAS, IDENTITY);
        self.disagreement = 0.0;
    }

    fn propagate(&mut self, q: Quat, rate: V3) -> Quat {
        let dt = self.dt;
        let w = skew(scale(rate, dt));
        let f = mix(mix(IDENTITY, -1.0, w), 0.5, mul(w, w));
        let fb = mul(f, self.b);
        let a = mul(mul(f, self.a), transpose(f));
        let a = mix(mix(a, -dt, fb), -dt, transpose(fb));
        let a = mix(a, dt * dt, self.c);
        let angle_step = GYRO_SIGMA * dt;
        self.a = symmetric(mix(a, angle_step * angle_step, IDENTITY));
        self.b = mix(fb, -dt, self.c);
        self.c = mix(self.c, BIAS_WALK * BIAS_WALK * dt, IDENTITY);
        turn(q, scale(rate, dt))
    }

    fn correct(&mut self, d: Direction) {
        let Some(q) = self.q else { return };
        let expected = rotate(conjugate(q), d.eci);
        // Ölçülen − beklenen = beklenen × δθ
        let n = skew(expected);
        let residual = sub(d.body, expected);
        let (na, nb) = (mul(n, self.a), mul(n, self.b));
        let s = mix(mul(na, transpose(n)), d.sigma * d.sigma, IDENTITY);
        let Some(si) = inverse(s) else { return };
        let ka = mul(transpose(na), si);
        let kb = mul(transpose(nb), si);
        self.q = Some(turn(q, apply(ka, residual)));
        self.bias = add(self.bias, apply(kb, residual));
        self.a = symmetric(mix(self.a, -1.0, mul(ka, na)));
        self.b = mix(self.b, -1.0, mul(ka, nb));
        self.c = symmetric(mix(self.c, -1.0, mul(kb, nb)));
        let mismatch = dot(residual, apply(si, residual));
        self.disagreement += 0.02 * (mismatch - self.disagreement);
    }
}

fn trace(a: M3) -> f64 {
    a[0][0] + a[1][1] + a[2][2]
}

fn turn(q: Quat, rotation: V3) -> Quat {
    qmul(q, small_rotation(rotation))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::math::normalize;

    const SUN: V3 = [0.6, 0.0, 0.8];
    const RATE: V3 = [0.01, -0.02, 0.015];
    const BIAS: V3 = [8e-4, -5e-4, 7e-4];

    /// Alan yönü yörünge boyunca döner; tek yön tüm eksenleri gözletmezdi.
    fn field(k: u32) -> V3 {
        let phase = f64::from(k) * 1e-4;
        unit([libm::cos(phase), libm::sin(phase), 0.3]).unwrap()
    }

    struct Truth {
        q: Quat,
        k: u32,
    }

    impl Truth {
        fn new() -> Self {
            Self {
                q: normalize([0.5, -0.4, 0.3, 0.2]),
                k: 0,
            }
        }

        /// Gerçeği ve süzgeci birlikte ilerletir. `sunlit` kapalıyken Güneş görünmez.
        fn run(&mut self, e: &mut Estimator, cycles: u32, bias: V3, sunlit: bool) {
            for _ in 0..cycles {
                let body = |eci| rotate(conjugate(self.q), eci);
                let sun = Direction::sun(body(SUN), SUN).filter(|_| sunlit);
                let field = scale(field(self.k), 3e-5);
                e.update(add(RATE, bias), sun, Direction::field(body(field), field));
                self.q = qmul(self.q, small_rotation(scale(RATE, 0.1)));
                self.k += 1;
            }
        }

        fn error(&self, e: &Estimator) -> f64 {
            // Süzgeç son ölçüm anındadır, gerçek bir adım ileridedir.
            let now = qmul(e.attitude().unwrap(), small_rotation(scale(RATE, 0.1)));
            let d = qmul(conjugate(now), self.q);
            2.0 * norm3(d)
        }
    }

    fn norm3(q: Quat) -> f64 {
        crate::math::norm([q[0], q[1], q[2]])
    }

    #[test]
    fn finds_the_gyro_bias_and_holds_attitude_through_eclipse() {
        let (mut truth, mut e) = (Truth::new(), Estimator::new(0.1));
        // Güneş görünmeden başlayamaz.
        truth.run(&mut e, 100, BIAS, false);
        assert!(e.attitude().is_none());
        truth.run(&mut e, 12_000, BIAS, true);
        assert!(truth.error(&e) < 1e-3, "{}", truth.error(&e));
        let left = crate::math::norm(sub(e.bias(), BIAS));
        assert!(left < 2e-5, "kalan sapma {left}");
        truth.run(&mut e, 20_000, BIAS, false);
        assert!(truth.error(&e) < 3e-3, "{}", truth.error(&e));
        assert!(e.disagreement() < 3.0);
    }

    #[test]
    fn a_gyro_jump_shows_up_as_disagreement() {
        let (mut truth, mut e) = (Truth::new(), Estimator::new(0.1));
        truth.run(&mut e, 12_000, BIAS, true);
        assert!(e.disagreement() < 1.0);
        truth.run(&mut e, 200, add(BIAS, [0.0, 0.01, 0.0]), true);
        assert!(e.disagreement() > 20.0, "{}", e.disagreement());
    }
}
