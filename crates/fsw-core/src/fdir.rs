//! `FDIR`, 5 Hz: ADCS'nin girdisini ve çıktısını ondan bağımsız denetler.

use twin_protocol::Fault;

use crate::math::{V3, add, is_finite, scale, sub, widen};
use crate::{Config, Directives};

/// Arıza sayılması için art arda geçersiz ölçüm sayısı (10 Hz'de 1 s).
const INVALID_LIMIT: u32 = 10;
/// Manyetometre arızasının kalkması için art arda temiz denetim sayısı (5 Hz'de 10 s).
const CLEAR_AFTER: u32 = 50;
/// Tekerin komutla açıklanamayan momentumu, N·m·s (kapasitenin %2'si) ve denetim başına unutma.
const WHEEL_LIMIT: f64 = 2e-4;
const WHEEL_MEMORY: f64 = 0.98;
/// Jiroskop uyumsuzluğu. Ölçülen: sağlıklıyken en çok 1,5, manyetometresiz 2,1; 0,1°/s'lik ek
/// sapma her eksende sınırı yarım dakikada aşar.
const GYRO_LIMIT: f64 = 3.0;

#[derive(Clone, Copy, Debug)]
pub struct FdirInput {
    pub dipole_am2: [f64; 3],
    pub wheel_torque_nm: [f64; 3],
    /// Önceki denetimden bu yana uygulanan torkların çevrim toplamı, N·m.
    pub wheel_torque_sum: [f64; 3],
    /// Ölçülen teker hızları, rad/s.
    pub wheel_speed: [f32; 3],
    pub rate_estimate: f64,
    /// Jiroskopun öteki sensörlerle uyumsuzluğu.
    pub disagreement: f64,
    pub invalid_streak: u32,
    /// EPS'in bildirdiği arıza.
    pub power_fault: Option<Fault>,
    pub directives: Directives,
}

#[derive(Clone, Copy, Debug)]
pub struct FdirOutput {
    pub fault: Option<Fault>,
    pub runs: u32,
}

#[derive(Clone)]
pub struct Fdir {
    cfg: Config,
    /// Bu üçü kendiliğinden geçmiş sayılmaz; yer istasyonu siler.
    control: bool,
    wheel: bool,
    gyro: bool,
    previous_momentum: Option<V3>,
    /// Teker momentumunun komutlardan sapması, N·m·s.
    wheel_error: V3,
    magnetometer: bool,
    /// Yerine getirilmiş arıza silme isteği sayısı.
    resets: u32,
    clean: u32,
    runs: u32,
}

impl Fdir {
    pub fn new(cfg: Config) -> Self {
        Self {
            cfg,
            control: false,
            wheel: false,
            gyro: false,
            previous_momentum: None,
            wheel_error: [0.0; 3],
            magnetometer: false,
            resets: 0,
            clean: 0,
            runs: 0,
        }
    }

    pub fn run(&mut self, input: &FdirInput) -> FdirOutput {
        self.runs = self.runs.wrapping_add(1);
        let c = self.cfg;
        if input.directives.fault_resets != self.resets {
            self.resets = input.directives.fault_resets;
            (self.control, self.wheel, self.gyro) = (false, false, false);
            // Eski birikim arızayı hemen geri getirmesin; süren arıza yeniden birikir.
            self.wheel_error = [0.0; 3];
        }
        // `<=` NaN için de yanlıştır.
        let within = |v: V3, max: f64| v.iter().all(|x| x.abs() <= max);
        self.control |= !(within(input.dipole_am2, c.max_dipole)
            && within(input.wheel_torque_nm, c.max_wheel_torque)
            && input.rate_estimate.is_finite());
        self.check_wheels(input);
        self.gyro |= input.disagreement > GYRO_LIMIT;

        self.clean = if input.invalid_streak == 0 {
            self.clean.saturating_add(1)
        } else {
            0
        };
        self.magnetometer = if self.magnetometer {
            self.clean < CLEAR_AFTER
        } else {
            input.invalid_streak >= INVALID_LIMIT
        };

        // Birden çok arıza varsa en ağırı bildirilir; hepsi güvenli modda tutar.
        let fault = if self.control {
            Some(Fault::Control)
        } else if self.magnetometer {
            Some(Fault::Magnetometer)
        } else if self.gyro {
            Some(Fault::Gyro)
        } else if self.wheel {
            Some(Fault::Wheel)
        } else {
            let commanded = input.directives.safe_mode;
            input
                .power_fault
                .or(commanded.then_some(Fault::GroundCommand))
        };
        FdirOutput {
            fault,
            runs: self.runs,
        }
    }

    /// Hız değişimi verilen torkla açıklanmıyorsa teker komutu izlemiyordur.
    fn check_wheels(&mut self, input: &FdirInput) {
        let momentum = scale(widen(input.wheel_speed), self.cfg.wheel_inertia);
        if let Some(previous) = self.previous_momentum {
            let expected = scale(input.wheel_torque_sum, self.cfg.dt);
            let unexplained = sub(sub(momentum, previous), expected);
            self.wheel_error = add(scale(self.wheel_error, WHEEL_MEMORY), unexplained);
            let ok = self.wheel_error.iter().all(|e| e.abs() <= WHEEL_LIMIT);
            self.wheel |= !ok;
        }
        // Ölçüm sayı değilse bir sonraki karşılaştırma ondan başlamaz.
        self.previous_momentum = Some(momentum).filter(|m| is_finite(*m));
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn input(dipole: f64, rate_estimate: f64, invalid_streak: u32) -> FdirInput {
        FdirInput {
            dipole_am2: [0.0, dipole, 0.0],
            wheel_torque_nm: [0.0; 3],
            wheel_torque_sum: [0.0; 3],
            wheel_speed: [0.0; 3],
            rate_estimate,
            disagreement: 1.0,
            invalid_streak,
            power_fault: None,
            directives: Directives::new(),
        }
    }

    #[test]
    fn control_fault_latches_for_any_out_of_range_output() {
        for bad in [
            input(0.201, 0.0, 0),
            input(-0.201, 0.0, 0),
            input(f64::NAN, 0.0, 0),
            input(0.0, f64::INFINITY, 0),
            FdirInput {
                wheel_torque_nm: [0.0, 0.0, 1.1e-3],
                ..input(0.0, 0.0, 0)
            },
        ] {
            let mut fdir = Fdir::new(Config::default());
            assert_eq!(fdir.run(&input(-0.2, 0.1, 0)).fault, None);
            assert_eq!(fdir.run(&bad).fault, Some(Fault::Control));
            for _ in 0..1_000 {
                assert_eq!(fdir.run(&input(0.0, 0.0, 0)).fault, Some(Fault::Control));
            }
        }
    }

    /// Komutu izleyen teker sorunsuzdur; aynı komutta duran teker arızadır.
    #[test]
    fn a_wheel_that_ignores_commands_is_a_latched_fault() {
        for (follows, expected) in [(true, None), (false, Some(Fault::Wheel))] {
            let mut fdir = Fdir::new(Config::default());
            let mut last = None;
            for k in 0..200 {
                let momentum = if follows { f64::from(k) * 1e-5 } else { 0.0 };
                last = fdir
                    .run(&FdirInput {
                        wheel_torque_sum: [1e-4, 0.0, 0.0],
                        wheel_speed: [(momentum / 1.7e-5) as f32, 0.0, 0.0],
                        ..input(0.0, 0.0, 0)
                    })
                    .fault;
            }
            assert_eq!(last, expected);
        }
    }

    #[test]
    fn gyro_disagreement_is_a_latched_fault() {
        let mut fdir = Fdir::new(Config::default());
        let with = |disagreement| FdirInput {
            disagreement,
            ..input(0.0, 0.0, 0)
        };
        assert_eq!(fdir.run(&with(3.0)).fault, None);
        assert_eq!(fdir.run(&with(f64::INFINITY)).fault, Some(Fault::Gyro));
        assert_eq!(fdir.run(&with(0.0)).fault, Some(Fault::Gyro));
    }

    /// Yer arızayı silebilir ama süren arızayı gizleyemez.
    #[test]
    fn ground_can_clear_a_latched_fault_once_per_request() {
        let mut fdir = Fdir::new(Config::default());
        let with = |disagreement, fault_resets| FdirInput {
            disagreement,
            directives: Directives {
                fault_resets,
                ..Directives::new()
            },
            ..input(0.0, 0.0, 0)
        };
        assert_eq!(fdir.run(&with(9.0, 0)).fault, Some(Fault::Gyro));
        assert_eq!(fdir.run(&with(0.0, 1)).fault, None);
        assert_eq!(fdir.run(&with(9.0, 1)).fault, Some(Fault::Gyro));
        assert_eq!(fdir.run(&with(0.0, 1)).fault, Some(Fault::Gyro));
        assert_eq!(fdir.run(&with(9.0, 2)).fault, Some(Fault::Gyro));
    }

    #[test]
    fn commanded_safe_mode_does_not_hide_a_real_fault() {
        let mut fdir = Fdir::new(Config::default());
        let commanded = |power_fault| FdirInput {
            power_fault,
            directives: Directives {
                safe_mode: true,
                ..Directives::new()
            },
            ..input(0.0, 0.0, 0)
        };
        assert_eq!(fdir.run(&commanded(None)).fault, Some(Fault::GroundCommand));
        let low = fdir.run(&commanded(Some(Fault::LowBattery)));
        assert_eq!(low.fault, Some(Fault::LowBattery));
        assert_eq!(fdir.run(&input(0.0, 0.0, 0)).fault, None);
    }

    #[test]
    fn a_power_fault_is_not_hidden_when_the_magnetometer_recovers() {
        let mut fdir = Fdir::new(Config::default());
        let low = |invalid_streak| FdirInput {
            power_fault: Some(Fault::LowBattery),
            ..input(0.0, 0.0, invalid_streak)
        };
        assert_eq!(fdir.run(&low(10)).fault, Some(Fault::Magnetometer));
        let last = (0..60).map(|_| fdir.run(&low(0))).last().unwrap();
        assert_eq!(last.fault, Some(Fault::LowBattery));
        assert_eq!(fdir.run(&input(0.0, 0.0, 0)).fault, None);
    }
}
