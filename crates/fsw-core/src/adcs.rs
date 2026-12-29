//! `ADCS`, 10 Hz: yönelim kestirimi, mod makinesi ve kontrol.

use twin_protocol::{Fault, Mode, SensorFrame};

use crate::calibration::Calibration;
use crate::estimator::{Direction, Estimator};
use crate::math::{
    Quat, V3, add, align, angle, conjugate, cross, dot, is_finite, limit, norm, qmul, rotate,
    rotation_vector, scale, sub, unit, widen,
};
use crate::{CAMERA_AXIS, Config, PANEL_AXIS, models};

#[derive(Clone, Copy, Debug)]
pub struct AdcsInput {
    pub sensors: SensorFrame,
    /// FDIR'in bildirdiği arıza; varsa güvenli moda geçilir.
    pub fault: Option<Fault>,
    /// EPS bataryanın doldurulmasını istiyor: faydalı yük yerine Güneş'e yönelinir.
    pub charge: bool,
}

#[derive(Clone, Copy, Debug)]
pub struct AdcsOutput {
    pub mode: Mode,
    /// Gövde ekseninde istenen manyetik moment, A·m².
    pub dipole_am2: [f64; 3],
    /// Tekerlerin motor torku, N·m.
    pub wheel_torque_nm: [f64; 3],
    /// Kestirilen dönüş hızı, rad/s.
    pub rate_estimate: f64,
    /// Kestirilen yönelim, gövdeden ECI'ye `[x, y, z, w]`.
    pub attitude: Option<[f64; 4]>,
    /// Yönelinen eksenin hedefinden kestirilen sapması, rad.
    pub pointing_error: Option<f64>,
    pub gyro_bias: [f64; 3],
    /// Jiroskopun Güneş ve manyetik alanla uyumsuzluğu; bkz. `Estimator`.
    pub disagreement: f64,
    /// Art arda gelen geçersiz manyetometre ölçümü sayısı.
    pub invalid_streak: u32,
    pub invalid_total: u32,
    pub runs: u32,
}

/// Bir gövde eksenini bir yöne tam, ötekini olabildiğince hizalayan hedef.
struct Target {
    attitude: Quat,
    axis: V3,
    direction: V3,
}

/// Geçerli manyetometre ölçümü ve süzülmüş türevi.
#[derive(Clone, Copy)]
struct Field {
    tesla: V3,
    rate_of_change: V3,
}

#[derive(Clone)]
pub struct Adcs {
    cfg: Config,
    mode: Mode,
    estimator: Estimator,
    calibration: Calibration,
    /// Süzülmüş manyetik alan; ilk ölçümle başlatılır.
    filtered: Option<V3>,
    /// Yalnızca manyetometreden kestirilen dönüş hızı, rad/s; jiroskop arızasında kullanılır.
    field_rate: f64,
    /// Önceki çevrimin hedefi; hedefin kendi dönüş hızı bundan bulunur.
    previous_target: Option<(Mode, Quat)>,
    /// Bulunulan modda geçiş koşulunun sağlandığı süre, s.
    timer: f64,
    invalid_streak: u32,
    invalid_total: u32,
    runs: u32,
}

impl Adcs {
    pub fn new(cfg: Config) -> Self {
        Self {
            cfg,
            mode: Mode::Boot,
            estimator: Estimator::new(cfg.dt),
            calibration: Calibration::new(),
            filtered: None,
            field_rate: 0.0,
            previous_target: None,
            timer: 0.0,
            invalid_streak: 0,
            invalid_total: 0,
            runs: 0,
        }
    }

    /// Bir kontrol çevrimi.
    pub fn run(&mut self, input: &AdcsInput) -> AdcsOutput {
        self.runs = self.runs.wrapping_add(1);
        let s = &input.sensors;
        // Arızalı sayılan manyetometre yeniden ölçse de arıza kalkana dek kullanılmaz.
        let field = self
            .filter_field(widen(s.mag_t))
            .filter(|_| input.fault != Some(Fault::Magnetometer));

        let gyro = widen(s.gyro);
        let gyro_ok = input.fault != Some(Fault::Gyro) && is_finite(gyro);
        let days = models::days(s.time_us);
        let position = Some(widen(s.position)).filter(|p| models::plausible_position(*p));
        let sun_eci = models::sun_direction(days);
        let field_direction = field.and_then(|f| {
            let eci = models::field(position?, days);
            let body = self.calibration.correct(f.tesla, norm(eci));
            Direction::field(body, eci)
        });
        if gyro_ok {
            let sun = s.sun.and_then(|v| Direction::sun(widen(v), sun_eci));
            self.estimator.update(gyro, sun, field_direction);
        } else {
            // Jiroskopsuz ilerletilemez; düzelirse baştan başlar.
            self.estimator = Estimator::new(self.cfg.dt);
        }
        let attitude = self.estimator.attitude();
        let rate = gyro_ok.then(|| sub(gyro, self.estimator.bias()));
        let rate_estimate = rate.map_or(self.field_rate, norm);

        let nadir = position.and_then(|p| unit(scale(p, -1.0)));
        let error_in = |mode| {
            let t = target(mode, sun_eci, nadir)?;
            Some(angle(rotate(attitude?, t.axis), t.direction))
        };
        self.update_mode(
            input,
            rate_estimate,
            attitude.is_some(),
            error_in(self.mode),
        );

        // Güvenli modda arızalı parçayı kullanmayan en iyi yolla Güneş'e yönelinir: önce
        // tekerlerle, olmazsa tork çubuklarıyla. Kendi çıktımız bozuksa hiçbiri kullanılmaz.
        let slow = rate_estimate < self.cfg.retumble_rate;
        let wheels_usable = slow && !matches!(input.fault, Some(Fault::Wheel | Fault::Gyro));
        let pointing = match self.mode {
            _ if input.fault == Some(Fault::Control) => None,
            Mode::Sun | Mode::Nadir => Some(self.mode),
            Mode::Safe if wheels_usable => Some(Mode::Sun),
            _ => None,
        };

        let mut dipole = [0.0; 3];
        let mut wheels = [0.0; 3];
        let wheel_momentum = scale(widen(s.wheel_speed), self.cfg.wheel_inertia);
        let goal = pointing.and_then(|mode| Some((mode, target(mode, sun_eci, nadir)?)));
        let known = match pointing {
            Some(Mode::Sun) => self.estimator.attitude_toward(sun_eci),
            _ => attitude,
        };
        if let (Some((mode, t)), Some(q), Some(w)) = (&goal, known, rate) {
            wheels = self.point(*mode, t, q, w, wheel_momentum);
            if let Some(f) = field {
                dipole = self.unload(wheel_momentum, f.tesla);
            }
        } else {
            self.previous_target = None;
            if let Some(f) = field {
                dipole = match self.mode {
                    Mode::Detumble => self.damp(f),
                    Mode::Safe if input.fault != Some(Fault::Control) => {
                        self.turn_to_sun_with_rods(f, s.sun.map(widen))
                    }
                    _ => dipole,
                };
            }
            if self.mode == Mode::Safe && input.fault != Some(Fault::Control) {
                // Dönen teker uyduyu topaç gibi tutar; momentumu yavaşça gövdeye, oradan
                // tork çubuklarına bırakılır.
                wheels = scale(wheel_momentum, -self.cfg.wheel_release);
            }
        }

        AdcsOutput {
            mode: self.mode,
            dipole_am2: dipole,
            wheel_torque_nm: wheels,
            rate_estimate,
            attitude,
            pointing_error: goal
                .and_then(|(_, t)| Some(angle(rotate(known?, t.axis), t.direction))),
            gyro_bias: self.estimator.bias(),
            // Sayı olmayan ölçüm en büyük uyumsuzluktur.
            disagreement: if is_finite(gyro) {
                self.estimator.disagreement()
            } else {
                f64::INFINITY
            },
            invalid_streak: self.invalid_streak,
            invalid_total: self.invalid_total,
            runs: self.runs,
        }
    }

    /// Geçersiz ölçüm süzgeci bozmaz ve o çevrimde tork çubuklarını kapatır.
    fn filter_field(&mut self, tesla: V3) -> Option<Field> {
        let b2 = dot(tesla, tesla);
        if !b2.is_finite() || b2 <= 0.0 {
            self.invalid_streak = self.invalid_streak.saturating_add(1);
            self.invalid_total = self.invalid_total.saturating_add(1);
            return None;
        }
        self.invalid_streak = 0;
        // Birinci derece yüksek geçiren süzgeç: gürültüyü bastırılmış dB/dt.
        let c = &self.cfg;
        let previous = self.filtered.unwrap_or(tesla);
        let alpha = c.dt / (c.filter_tau + c.dt);
        let low = add(previous, scale(sub(tesla, previous), alpha));
        let rate_of_change = scale(sub(tesla, low), 1.0 / c.filter_tau);
        self.filtered = Some(low);
        // |dB/dt| / |B|, dönüşün alana dik bileşenidir.
        let raw = libm::sqrt(dot(rate_of_change, rate_of_change) / b2);
        self.field_rate += 0.02 * (raw - self.field_rate);
        Some(Field {
            tesla,
            rate_of_change,
        })
    }

    fn update_mode(&mut self, input: &AdcsInput, rate: f64, attitude: bool, error: Option<f64>) {
        let c = self.cfg;
        if input.fault.is_some() {
            self.mode = Mode::Safe;
            self.timer = 0.0;
            return;
        }
        let settled = error.is_some_and(|e| e < c.pointing_limit);
        let fast = rate > c.retumble_rate;
        let (condition, hold, next) = match self.mode {
            Mode::Safe => {
                // Süzgeçteki alan arızadan kalmadır; sıfırdan oturtulur.
                self.filtered = None;
                (true, 0.0, Mode::Boot)
            }
            Mode::Boot => (true, c.boot_time, Mode::Detumble),
            Mode::Detumble => (rate < c.capture_rate && attitude, 60.0, Mode::Sun),
            Mode::Sun | Mode::Nadir if fast || !attitude => (true, 5.0, Mode::Detumble),
            Mode::Sun => (settled && !input.charge, 60.0, Mode::Nadir),
            Mode::Nadir => (input.charge, 0.0, Mode::Sun),
        };
        self.timer = if condition { self.timer + c.dt } else { 0.0 };
        if condition && self.timer >= hold {
            self.mode = next;
            self.timer = 0.0;
        }
    }

    /// Manyetik sönümleme (B-dot).
    fn damp(&self, f: Field) -> V3 {
        let c = &self.cfg;
        let k = -c.gain / dot(f.tesla, f.tesla);
        f.rate_of_change
            .map(|d| (k * d).clamp(-c.max_dipole, c.max_dipole))
    }

    /// Jiroskop ve teker istemeyen yedek: panelleri tork çubuklarıyla Güneş'e çevirir.
    ///
    /// Alan ekseninde tork üretilemez; alan yörünge boyunca döndüğü için ortalamada yönelir.
    /// Gölgede yalnızca sönümler.
    fn turn_to_sun_with_rods(&self, f: Field, sun: Option<V3>) -> V3 {
        let c = &self.cfg;
        let b2 = dot(f.tesla, f.tesla);
        let toward = sun.map_or([0.0; 3], |sun| {
            let side = cross(PANEL_AXIS, sun);
            // Güneş arkadaysa sinüs küçülse de tam torkla dönülür.
            let side = if dot(PANEL_AXIS, sun) < 0.0 {
                unit(side).unwrap_or(CAMERA_AXIS)
            } else {
                side
            };
            scale(cross(f.tesla, side), c.rod_sun_torque)
        });
        // m = B × T / |B|² torku, T'nin alana dik kısmıdır.
        sub(toward, scale(f.rate_of_change, c.rod_damping))
            .map(|m| (m / b2).clamp(-c.max_dipole, c.max_dipole))
    }

    /// Hedefe tekerlerle yönelir: açı hatası istenen hızı, hız hatası torku belirler.
    fn point(&mut self, mode: Mode, t: &Target, q: Quat, rate: V3, wheel: V3) -> V3 {
        let c = self.cfg;
        // Hedefin kendi dönüşü (gövde), örneğin Dünya'ya bakarken yörünge hızı.
        let drift = match self.previous_target {
            Some((m, previous)) if m == mode => {
                let step = rotation_vector(qmul(conjugate(previous), t.attitude));
                limit(scale(step, 1.0 / c.dt), c.slew_rate)
            }
            _ => [0.0; 3],
        };
        self.previous_target = Some((mode, t.attitude));
        let error = rotation_vector(qmul(conjugate(q), t.attitude));
        let wanted = limit(add(scale(error, c.angle_gain), drift), c.slew_rate);
        let acceleration = scale(sub(wanted, rate), c.rate_gain);
        let inertia = c.inertia;
        let along = |v: V3| -> V3 { core::array::from_fn(|i| inertia[i] * v[i]) };
        let gyroscopic = cross(rate, add(along(rate), wheel));
        // Gövde, motor torkunun tersini hisseder.
        let torque = scale(add(along(acceleration), gyroscopic), -1.0);
        core::array::from_fn(|i| {
            let room = |limit: f64| (limit - wheel[i]) / c.dt;
            torque[i]
                .clamp(-c.max_wheel_torque, c.max_wheel_torque)
                .min(room(c.max_wheel_momentum))
                .max(room(-c.max_wheel_momentum))
        })
    }

    /// Tekerlerde biriken momentumu tork çubuklarıyla Dünya'nın alanına aktarır.
    fn unload(&self, wheel: V3, field: V3) -> V3 {
        let c = &self.cfg;
        let k = c.unload_gain / dot(field, field);
        cross(wheel, field).map(|m| (k * m).clamp(-c.max_dipole, c.max_dipole))
    }
}

/// `mode`'un hedefi; yönelme olmayan modlarda veya konum yokken `None`.
fn target(mode: Mode, sun: V3, nadir: Option<V3>) -> Option<Target> {
    let (axis, direction, secondary) = match mode {
        // Güneş'in dik açıklığı en çok 23°'dir; kuzey yönü ona hiç paralel olmaz.
        Mode::Sun => (PANEL_AXIS, sun, (CAMERA_AXIS, [0.0, 0.0, 1.0])),
        Mode::Nadir => (CAMERA_AXIS, nadir?, (PANEL_AXIS, sun)),
        _ => return None,
    };
    // Güneş tam tepedeyse paneller için her yön eşdeğerdir; kuzey seçilir.
    let attitude = align((axis, direction), secondary)
        .or_else(|| align((axis, direction), (PANEL_AXIS, [0.0, 0.0, 1.0])))?;
    Some(Target {
        attitude,
        axis,
        direction,
    })
}
