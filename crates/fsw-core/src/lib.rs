//! Uçuş mantığı. RTEMS'i, simülasyonu ve gerçek durumu bilmez; yalnızca sensör verisi görür.
//!
//! Temel aritmetik IEEE 754'te tam tanımlıdır; `sin`, `cos` ve `atan2` iki tarafta da aynı
//! `libm` kodundan gelir. Böylece Mac'te ve RTEMS/A72'de sonuç bit düzeyinde aynıdır.
#![no_std]
#![forbid(unsafe_code)]

mod adcs;
mod calibration;
mod eps;
mod estimator;
mod fdir;
mod igrf;
mod math;
mod models;
mod store;
mod tmtc;

pub use adcs::{Adcs, AdcsInput, AdcsOutput};
pub use eps::{Eps, EpsInput, EpsOutput};
pub use fdir::{Fdir, FdirInput, FdirOutput};
pub use store::Store;
pub use tmtc::{Directives, Tmtc, TmtcInput, TmtcOutput};

use core::ops::DerefMut;

use twin_protocol::pus::Packets;
use twin_protocol::{ActuatorFrame, CycleInput};

/// Kameranın ve güneş panellerinin gövdede baktığı yön.
pub const CAMERA_AXIS: [f64; 3] = [0.0, 0.0, 1.0];
pub const PANEL_AXIS: [f64; 3] = [0.0, 1.0, 0.0];

#[derive(Clone, Copy, Debug)]
pub struct Config {
    /// Kontrol periyodu, s.
    pub dt: f64,
    /// Manyetik alan türevini alan süzgecin zaman sabiti, s.
    pub filter_tau: f64,
    /// B-dot kazancı, N·m·s.
    pub gain: f64,
    /// Bir tork çubuğunun en büyük manyetik momenti, A·m².
    pub max_dipole: f64,
    /// Süzgecin oturması için beklenen süre, s.
    pub boot_time: f64,
    /// Bu hızın altında tekerler yönelmeyi devralır, rad/s.
    pub capture_rate: f64,
    /// Bu hızın üstünde yeniden DETUMBLE moduna dönülür, rad/s.
    pub retumble_rate: f64,
    /// Tasarım eylemsizlik momentleri, kg·m².
    pub inertia: [f64; 3],
    /// Bir tekerin eylemsizliği (kg·m²) ve sınırları (N·m·s, N·m).
    pub wheel_inertia: f64,
    pub max_wheel_momentum: f64,
    pub max_wheel_torque: f64,
    /// Açı hatasından istenen hıza ve hız hatasından ivmeye kazançlar, 1/s.
    pub angle_gain: f64,
    pub rate_gain: f64,
    /// Yönelirken en büyük dönüş hızı, rad/s.
    pub slew_rate: f64,
    /// Teker momentumunun boşaltılma hızı, 1/s.
    pub unload_gain: f64,
    /// Tekersiz Güneş'e yönelmede tork (N·m) ve sönüm (N·m·s).
    pub rod_sun_torque: f64,
    pub rod_damping: f64,
    /// Kullanılmayan tekerlerin yavaşlatılma hızı, 1/s.
    pub wheel_release: f64,
    /// Sapma bunun altındaysa hedefe yönelinmiş sayılır, rad.
    pub pointing_limit: f64,
    /// Bataryanın veri sayfasındaki iç direnci, ohm.
    pub battery_resistance: f64,
    /// Bu doluluğun altında faydalı yük kapanır, `restore_soc` üstünde geri açılabilir.
    pub shed_soc: f64,
    pub restore_soc: f64,
    /// Bu doluluğun altında güvenli moda geçilir, `recover_soc` üstünde çıkılır.
    pub critical_soc: f64,
    pub recover_soc: f64,
    /// Batarya ısıtıcısı ilk sıcaklığın altında açılır, ikincinin üstünde kapanır, °C.
    pub heater_on_c: f64,
    pub heater_off_c: f64,
    /// Isıtıcı yetmeyip batarya bunun altına inerse faydalı yük, hangi modda olursa olsun ısısı
    /// için açılır; `heater_on_c` üstünde bırakılır, °C.
    pub warm_up_c: f64,
    /// Bataryanın izin verilen sıcaklık aralığı, °C. Arıza, aralığın `temperature_margin`
    /// içine dönünce kalkar.
    pub battery_min_c: f64,
    pub battery_max_c: f64,
    pub temperature_margin: f64,
}

impl Default for Config {
    fn default() -> Self {
        const DEG: f64 = core::f64::consts::PI / 180.0;
        Self {
            dt: 0.1,
            filter_tau: 2.0,
            gain: 6e-5,
            max_dipole: 0.2,
            boot_time: 10.0,
            // Bu hızdaki momentum teker kapasitesinin yaklaşık %6'sıdır.
            capture_rate: 1.0 * DEG,
            retumble_rate: 3.0 * DEG,
            inertia: [0.036, 0.036, 0.0067],
            wheel_inertia: 1.7e-5,
            max_wheel_momentum: 0.01,
            max_wheel_torque: 1e-3,
            angle_gain: 0.1,
            rate_gain: 0.5,
            slew_rate: 0.4 * DEG,
            unload_gain: 2e-3,
            rod_sun_torque: 2e-6,
            rod_damping: 3e-4,
            wheel_release: 5e-3,
            pointing_limit: 5.0 * DEG,
            battery_resistance: 0.1,
            shed_soc: 0.50,
            restore_soc: 0.65,
            critical_soc: 0.25,
            recover_soc: 0.40,
            heater_on_c: 5.0,
            heater_off_c: 8.0,
            warm_up_c: 2.0,
            battery_min_c: 0.0,
            battery_max_c: 45.0,
            temperature_margin: 3.0,
        }
    }
}

/// Bir kontrol çevriminin çıktısı.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CycleOutput {
    pub actuator: ActuatorFrame,
    /// Telsize verilecek paketler; yalnızca TMTC'nin çalıştığı çevrimlerde vardır.
    pub telemetry: Packets,
}

/// Uçuş görevleri. RTEMS'te her çağrı ayrı bir göreve gider, Mac'te doğrudan çalışır.
pub trait Tasks {
    fn adcs(&mut self, input: AdcsInput) -> AdcsOutput;
    fn eps(&mut self, input: EpsInput) -> EpsOutput;
    fn fdir(&mut self, input: FdirInput) -> FdirOutput;
    fn tmtc(&mut self, input: TmtcInput) -> TmtcOutput;
}

/// Hangi görevin hangi çevrimde çalışacağına karar verir.
///
/// Görevler saate göre değil çevrim sayısına göre çalışır ve çevrim, hepsi bitince kapanır.
/// Kilitli adımda sonucun görev zamanlamasına bağlı olmamasını bu sağlar.
#[derive(Clone)]
pub struct Schedule {
    cycle: u32,
    fdir: FdirOutput,
    eps: EpsOutput,
    directives: Directives,
    /// TMTC kayıt indiriyor.
    retrieving: bool,
    /// FDIR'in son çalışmasından beri istenen teker torklarının toplamı.
    wheel_torque_sum: [f64; 3],
}

impl Default for Schedule {
    fn default() -> Self {
        Self::new()
    }
}

impl Schedule {
    const FDIR_EVERY: u32 = 2;
    const EPS_EVERY: u32 = 10;
    const TMTC_EVERY: u32 = 10;

    pub const fn new() -> Self {
        Self {
            cycle: 0,
            fdir: FdirOutput {
                fault: None,
                runs: 0,
            },
            eps: EpsOutput {
                soc: 0.0,
                battery_v: 0.0,
                battery_a: 0.0,
                charge_ah: 0.0,
                payload_on: false,
                heater_on: false,
                warm_up: false,
                battery_c: None,
                charge: false,
                fault: None,
                runs: 0,
            },
            directives: Directives::new(),
            retrieving: false,
            wheel_torque_sum: [0.0; 3],
        }
    }

    pub fn run(&mut self, input: &CycleInput, tasks: &mut impl Tasks) -> CycleOutput {
        let sensors = &input.sensors;
        // FDIR'in, EPS'in ve yer istasyonunun kararları bir sonraki çevrimde uygulanır.
        let adcs = tasks.adcs(AdcsInput {
            sensors: *sensors,
            fault: self.fdir.fault,
            charge: self.eps.charge,
        });
        if self.cycle.is_multiple_of(Self::EPS_EVERY) {
            self.eps = tasks.eps(EpsInput {
                battery_v: sensors.battery_v,
                battery_a: sensors.battery_a,
                battery_c: sensors.battery_c,
                body_c: sensors.body_c,
                mode: adcs.mode,
                pointing_error: adcs.pointing_error,
            });
        }
        if self.cycle.is_multiple_of(Self::FDIR_EVERY) {
            self.fdir = tasks.fdir(FdirInput {
                dipole_am2: adcs.dipole_am2,
                wheel_torque_nm: adcs.wheel_torque_nm,
                wheel_torque_sum: self.wheel_torque_sum,
                wheel_speed: sensors.wheel_speed,
                rate_estimate: adcs.rate_estimate,
                disagreement: adcs.disagreement,
                invalid_streak: adcs.invalid_streak,
                power_fault: self.eps.fault,
                directives: self.directives,
            });
            self.wheel_torque_sum = [0.0; 3];
        }
        // Bu çevrimin torku henüz uygulanmadı; bir sonraki denetime sayılır.
        self.wheel_torque_sum = math::add(self.wheel_torque_sum, adcs.wheel_torque_nm);
        // Yerin yasağı ısıtma için de geçerlidir: yük, bozuk olduğu için kapatılmış olabilir.
        let payload_on = self.directives.payload_enabled
            && (self.eps.payload_on && self.fdir.fault.is_none() || self.eps.warm_up);
        let mut telemetry = Packets::new();
        let report = self.cycle.is_multiple_of(Self::TMTC_EVERY);
        if report || input.telecommand.is_some() || self.retrieving {
            let output = tasks.tmtc(TmtcInput {
                cycle: self.cycle,
                time_us: sensors.time_us,
                position: sensors.position,
                adcs,
                fdir: self.fdir,
                eps: self.eps,
                payload_on,
                report,
                radio_backlog: sensors.radio_backlog,
                telecommand: input.telecommand,
            });
            self.directives = output.directives;
            self.retrieving = output.retrieving;
            telemetry = output.packets;
        }
        self.cycle = self.cycle.wrapping_add(1);
        CycleOutput {
            actuator: ActuatorFrame {
                seq: sensors.seq,
                mode: adcs.mode,
                dipole_am2: math::narrow(adcs.dipole_am2),
                wheel_torque_nm: math::narrow(adcs.wheel_torque_nm),
                payload_on,
                heater_on: self.eps.heater_on,
                rate_estimate: adcs.rate_estimate as f32,
            },
            telemetry,
        }
    }
}

/// Uçuş yazılımının tamamı tek iş parçacığında; RTEMS'siz koşu ve testler için.
#[derive(Clone)]
pub struct FlightSoftware<S> {
    schedule: Schedule,
    tasks: Inline<S>,
}

#[derive(Clone)]
struct Inline<S> {
    adcs: Adcs,
    eps: Eps,
    fdir: Fdir,
    tmtc: Tmtc<S>,
}

impl<S: DerefMut<Target = Store>> Tasks for Inline<S> {
    fn adcs(&mut self, input: AdcsInput) -> AdcsOutput {
        self.adcs.run(&input)
    }

    fn eps(&mut self, input: EpsInput) -> EpsOutput {
        self.eps.run(&input)
    }

    fn fdir(&mut self, input: FdirInput) -> FdirOutput {
        self.fdir.run(&input)
    }

    fn tmtc(&mut self, input: TmtcInput) -> TmtcOutput {
        self.tmtc.run(&input)
    }
}

impl<S: DerefMut<Target = Store>> FlightSoftware<S> {
    /// `store`, boş kayıt belleğidir; bu kasa bellek ayıramadığı için dışarıdan gelir.
    pub fn new(cfg: Config, store: S) -> Self {
        Self {
            schedule: Schedule::new(),
            tasks: Inline {
                adcs: Adcs::new(cfg),
                eps: Eps::new(cfg),
                fdir: Fdir::new(cfg),
                tmtc: Tmtc::new(store),
            },
        }
    }

    pub fn step(&mut self, input: &CycleInput) -> CycleOutput {
        self.schedule.run(input, &mut self.tasks)
    }
}

#[cfg(test)]
mod tests {
    extern crate std;
    use std::boxed::Box;
    use std::vec::Vec;

    use super::*;
    use crate::math::{Quat, V3, conjugate, narrow, qmul, rotate, scale, small_rotation};
    use twin_protocol::pus::{
        Event, Packet, Report, RequestId, Telecommand, Telemetry, decode_telemetry,
    };
    use twin_protocol::{Fault, Housekeeping, Mode, SensorFrame};

    /// Sabit konumda, verilen hızla dönen uydunun ölçümleri. Tekerler komutu izler ama
    /// uyduyu etkilemez; kapalı çevrim `twin-runner` testlerindedir.
    struct Bench {
        fsw: FlightSoftware<Box<Store>>,
        q: Quat,
        rate: V3,
        wheel_speed: V3,
        cycle: u32,
        mag_ok: bool,
        battery_v: f32,
        last: Option<Housekeeping>,
        telecommand: Option<Packet>,
        radio_backlog: u16,
        received: Vec<Telemetry>,
        /// Bellekten gelen kayıtlar.
        records: Vec<Report>,
    }

    impl Bench {
        fn new() -> Self {
            Self {
                fsw: FlightSoftware::new(Config::default(), Box::default()),
                q: [0.0, 0.0, 0.0, 1.0],
                rate: [0.0; 3],
                wheel_speed: [0.0; 3],
                cycle: 0,
                mag_ok: true,
                battery_v: 8.0,
                last: None,
                telecommand: None,
                radio_backlog: 0,
                received: Vec::new(),
                records: Vec::new(),
            }
        }

        fn frame(&self, rate: V3) -> SensorFrame {
            let time_us = 851_731_200_000_000 + u64::from(self.cycle) * 100_000;
            let days = models::days(time_us);
            let position = [6.9e6, 0.0, 1e5];
            let body = |v| rotate(conjugate(self.q), v);
            let field = body(models::field(position, days));
            SensorFrame {
                seq: self.cycle,
                time_us,
                mag_t: if self.mag_ok {
                    narrow(field)
                } else {
                    [f32::NAN; 3]
                },
                gyro: narrow(rate),
                sun: Some(narrow(body(models::sun_direction(days)))),
                position: narrow(position),
                velocity: [0.0, 7.6e3, 0.0],
                wheel_speed: narrow(self.wheel_speed),
                battery_v: self.battery_v,
                battery_a: 0.0,
                battery_c: 20.0,
                body_c: 20.0,
                radio_backlog: self.radio_backlog,
            }
        }

        fn step(&mut self, rate: V3) -> ActuatorFrame {
            // Hız iki ölçüm arasında doğrusal değişir.
            let mean = scale(math::add(self.rate, rate), 0.5);
            self.q = qmul(self.q, small_rotation(scale(mean, 0.1)));
            self.rate = rate;
            let out = self.fsw.step(&CycleInput {
                sensors: self.frame(rate),
                telecommand: self.telecommand.take(),
            });
            let torque = math::widen(out.actuator.wheel_torque_nm);
            self.wheel_speed = math::add(self.wheel_speed, scale(torque, 0.1 / 1.7e-5));
            self.cycle += 1;
            for packet in out.telemetry.iter() {
                let report = decode_telemetry(packet.as_bytes()).unwrap();
                if report.recorded {
                    self.records.push(report);
                    continue;
                }
                match report.telemetry {
                    Telemetry::Housekeeping(hk) => self.last = Some(hk),
                    other => self.received.push(other),
                }
            }
            out.actuator
        }

        /// z ekseni etrafında `rate` rad/s ile `secs` saniye.
        fn spin(&mut self, rate: f64, secs: f64) -> ActuatorFrame {
            let cycles = (secs / 0.1) as u32;
            (0..cycles)
                .map(|_| self.step([0.0, 0.0, rate]))
                .last()
                .unwrap()
        }
    }

    #[test]
    fn modes_follow_rate_with_hysteresis() {
        let mut b = Bench::new();
        assert_eq!(b.spin(0.1, 5.0).mode, Mode::Boot);
        assert_eq!(b.spin(0.1, 120.0).mode, Mode::Detumble);
        // 1°/s'nin altında bir dakika kalınca tekerler devralır.
        assert_eq!(b.spin(0.01, 50.0).mode, Mode::Detumble);
        assert_eq!(b.spin(0.01, 20.0).mode, Mode::Sun);
        // 2°/s, geri dönüş eşiğinin altında: mod korunur.
        assert_eq!(b.spin(0.035, 30.0).mode, Mode::Sun);
        assert_eq!(b.spin(0.1, 10.0).mode, Mode::Detumble);
    }

    #[test]
    fn commands_stay_within_limits_and_match_the_mode() {
        let mut b = Bench::new();
        let boot = b.spin(1.0, 5.0);
        assert_eq!(boot.dipole_am2, [0.0; 3]);
        let detumble = b.spin(1.0, 60.0);
        assert!(detumble.dipole_am2.iter().any(|m| m.abs() > 0.0));
        assert!(detumble.dipole_am2.iter().all(|m| m.abs() <= 0.2));
        assert_eq!(detumble.wheel_torque_nm, [0.0; 3]);
        // Bir çevrimde durmak fiziksel değildir ve jiroskop arızası sayılır.
        for k in (0..100).rev() {
            b.step([0.0, 0.0, f64::from(k) * 0.01]);
        }
        let sun = b.spin(0.0, 100.0);
        assert_eq!(sun.mode, Mode::Sun);
        assert!(sun.wheel_torque_nm.iter().any(|t| t.abs() > 0.0));
        assert!(sun.wheel_torque_nm.iter().all(|t| t.abs() <= 1e-3));
    }

    #[test]
    fn invalid_measurement_disables_rods_without_poisoning_state() {
        let mut b = Bench::new();
        b.spin(0.1, 60.0);
        for bad in [[f32::NAN, 0.0, 0.0], [f32::INFINITY, 0.0, 0.0], [0.0; 3]] {
            let frame = SensorFrame {
                mag_t: bad,
                ..b.frame([0.0, 0.0, 0.1])
            };
            let input = CycleInput {
                sensors: frame,
                telecommand: None,
            };
            assert_eq!(b.fsw.step(&input).actuator.dipole_am2, [0.0; 3]);
        }
        let out = b.spin(0.1, 10.0);
        assert!(out.rate_estimate.is_finite() && out.dipole_am2.iter().all(|m| m.is_finite()));
    }

    #[test]
    fn tasks_run_at_their_planned_rates() {
        let mut b = Bench::new();
        let frames: Vec<_> = (0..100)
            .filter_map(|_| {
                b.step([0.0; 3]);
                b.last.take()
            })
            .collect();
        assert_eq!(frames.len(), 10);
        let last = frames[9];
        assert_eq!(last.cycle, 90);
        let runs = last.runs;
        assert_eq!(
            (runs.adcs, runs.fdir, runs.eps, runs.tmtc),
            (91, 46, 10, 10)
        );
    }

    #[test]
    fn magnetometer_outage_enters_safe_mode_and_recovers_through_boot() {
        let mut b = Bench::new();
        assert_eq!(b.spin(0.1, 60.0).mode, Mode::Detumble);
        // Kısa kesinti arıza sayılmaz.
        b.mag_ok = false;
        assert_eq!(b.spin(0.1, 0.5).mode, Mode::Detumble);
        b.mag_ok = true;
        assert_eq!(b.spin(0.1, 1.0).mode, Mode::Detumble);

        b.mag_ok = false;
        let outage: Vec<_> = (0..30).map(|_| b.step([0.0, 0.0, 0.1])).collect();
        let entered = outage.iter().position(|o| o.mode == Mode::Safe).unwrap();
        assert!((9..=12).contains(&entered), "{entered}. çevrimde");
        assert!(outage.iter().all(|o| o.dipole_am2 == [0.0; 3]));
        assert_eq!(b.last.unwrap().fault, Some(Fault::Magnetometer));
        assert_eq!(b.last.unwrap().mode, Mode::Safe);

        b.mag_ok = true;
        let out = b.spin(0.1, 5.0);
        assert_eq!((out.mode, out.dipole_am2), (Mode::Safe, [0.0; 3]));
        assert_eq!(b.spin(0.1, 8.0).mode, Mode::Boot);
        assert_eq!(b.spin(0.1, 20.0).mode, Mode::Detumble);
    }

    /// Batarya arızası yönelimi bozmaz: güvenli modda da Güneş'e dönülür.
    #[test]
    fn low_battery_keeps_turning_the_panels_to_the_sun() {
        let mut b = Bench::new();
        b.battery_v = 6.5;
        let out = b.spin(0.001, 60.0);
        assert_eq!(out.mode, Mode::Safe);
        assert_eq!(b.last.unwrap().fault, Some(Fault::LowBattery));
        assert!(b.last.unwrap().pointing_error.is_some());
        assert!(out.wheel_torque_nm.iter().any(|t| t.abs() > 0.0));
        assert!(!out.payload_on);
    }

    #[test]
    fn telecommands_are_acknowledged_and_obeyed() {
        let mut b = Bench::new();
        b.spin(0.1, 60.0);
        b.received.clear();
        let send = |b: &mut Bench, command: Telecommand, sequence| {
            let packet = command.encode(sequence);
            b.telecommand = Some(packet);
            // Komut, telemetri sırasını beklemeden aynı çevrimde yanıtlanır.
            b.step([0.0, 0.0, 0.1]);
            let id = RequestId::of(&packet).unwrap();
            let received = core::mem::take(&mut b.received);
            assert_eq!(received.first(), Some(&Telemetry::Accepted(id)));
            assert_eq!(received.last(), Some(&Telemetry::Completed(id)));
            received
        };
        let ping = send(&mut b, Telecommand::Ping, 0);
        assert_eq!(ping[1], Telemetry::Pong);

        send(&mut b, Telecommand::EnterSafeMode, 1);
        assert_eq!(b.spin(0.1, 30.0).mode, Mode::Safe);
        assert_eq!(b.last.unwrap().fault, Some(Fault::GroundCommand));
        let events = core::mem::take(&mut b.received);
        assert_eq!(
            events,
            [
                Telemetry::Event(Event::FaultRaised(Fault::GroundCommand)),
                Telemetry::Event(Event::ModeChanged {
                    from: Mode::Detumble,
                    to: Mode::Safe
                }),
            ]
        );

        send(&mut b, Telecommand::DisablePayload, 2);
        send(&mut b, Telecommand::LeaveSafeMode, 3);
        assert_eq!(b.spin(0.1, 5.0).mode, Mode::Boot);
        let hk = b.last.unwrap();
        assert!(!hk.payload_enabled && hk.fault.is_none());
        assert_eq!((hk.accepted_commands, hk.rejected_commands), (4, 0));
    }

    #[test]
    fn a_damaged_telecommand_is_refused_without_effect() {
        let mut b = Bench::new();
        b.spin(0.1, 20.0);
        b.received.clear();
        let mut bytes = Telecommand::EnterSafeMode.encode(7).as_bytes().to_vec();
        *bytes.last_mut().unwrap() ^= 1;
        b.telecommand = Packet::new(&bytes);
        assert_eq!(b.spin(0.1, 10.0).mode, Mode::Detumble);
        assert!(matches!(b.received[0], Telemetry::Rejected(..)));
        let hk = b.last.unwrap();
        assert_eq!((hk.accepted_commands, hk.rejected_commands), (0, 1));
    }

    #[test]
    fn records_are_retrieved_by_time_without_crowding_out_live_telemetry() {
        let mut b = Bench::new();
        b.spin(0.1, 600.0);
        let start = b.frame([0.0; 3]).time_us - 600_000_000;
        let retrieve = |from: u64, to: u64, sequence| {
            Telecommand::Retrieve {
                from_us: start + from * 1_000_000,
                to_us: start + to * 1_000_000,
            }
            .encode(sequence)
        };
        // 0, 30, …, 570. saniyeler ve dönüş söndürmeye geçiş olayı.
        assert_eq!(b.last.unwrap().records, 21);
        b.received.clear();

        // Telsiz doluyken kayıt gitmez, canlı telemetri sürer.
        let request = retrieve(0, 300, 3);
        b.telecommand = Some(request);
        b.radio_backlog = 1_000;
        let live = b.last.unwrap().cycle;
        b.spin(0.1, 10.0);
        assert!(b.records.is_empty() && b.last.unwrap().cycle >= live + 90);

        b.radio_backlog = 0;
        b.spin(0.1, 5.0);
        // Uçlar dahil 11 durum ve olay; sıra sayıları kesintisiz.
        assert!(b.records.iter().map(|r| r.sequence).eq(0..12));
        assert_eq!(b.records[11].time_us, start + 300_000_000);
        let changed = |r: &Report| matches!(r.telemetry, Telemetry::Event(_));
        assert_eq!(b.records.iter().filter(|r| changed(r)).count(), 1);
        let id = RequestId::of(&request).unwrap();
        assert_eq!(
            b.received,
            [Telemetry::Accepted(id), Telemetry::Completed(id)]
        );

        // Yeni istek sürenin yerine geçer. Boş aralık hemen tamamlanır.
        b.records.clear();
        b.received.clear();
        b.telecommand = Some(retrieve(0, 600, 4));
        b.step([0.0, 0.0, 0.1]);
        let empty = retrieve(301, 302, 5);
        b.telecommand = Some(empty);
        b.spin(0.1, 5.0);
        assert!(b.records.len() <= 1);
        let id = RequestId::of(&empty).unwrap();
        assert_eq!(b.received.last(), Some(&Telemetry::Completed(id)));
    }
}
