//! Simülasyonu ve uçuş yazılımını kilitli adımda birlikte yürütür.
#![forbid(unsafe_code)]

mod command;
mod forecast;
mod link;
mod live;
mod mission;
mod session;

pub use command::{command_name, commands_from_args};
pub use forecast::{Branch, FORECAST_HORIZON, Forecast, ForecastPoint, Forecaster, Outset, WhatIf};
pub use fsw_core::Config as FswConfig;
pub use ground::{Alarm, AlarmKind, CommandState, Counts, MissionControl, Segment};
pub use health::{Assessment, Design, Estimate, Parameter, Quirks, Trend, Unknown, assess};
pub use link::{Backend, FswLink, LinkError};
pub use live::{Command, GroundView, HistoryPoint, LiveTwin, Log, Outlook, Snapshot};
pub use mission::{Mission, MissionError};
pub use session::{Action, Recording, Session, SessionError, Source};
pub use twin_protocol::pus::{Event, Rejection, Telecommand};
pub use twin_protocol::{Fault, Housekeeping, Mode};

use std::collections::VecDeque;

use fsw_core::CycleOutput;
use session::Digest;
use sim_core::power::PowerState;
use sim_core::radio::{Look, Pass, Radio};
use sim_core::thermal::ThermalState;
use sim_core::{Actuation, Rotation, Scenario, Simulation, State, Vec3, environment};
use twin_protocol::pus::{Packet, Telemetry, decode_telemetry};
use twin_protocol::{ActuatorFrame, CycleInput, MAX_FRAME, SensorFrame, encode};

/// Bir kontrol çevriminin sonucu. Hatalar gerçek duruma göredir; uydu bunları bilemez.
#[derive(Clone, Copy, Debug)]
pub struct Sample {
    pub state: State,
    pub fsw: ActuatorFrame,
    /// Uydunun ürettiği son durum telemetrisi (1 Hz). Uçuş yazılımının kendi hattından okunur,
    /// telsizden geçmesi gerekmez; yer istasyonunun bildiği [`Twin::control`]'dadır.
    pub housekeeping: Option<Housekeeping>,
    /// Yönelinen eksenin hedefinden gerçek sapması, rad; yönelme yoksa yoktur.
    pub pointing_error: Option<f64>,
    /// Son telemetrideki yönelim kestiriminin hatası, rad.
    pub attitude_error: Option<f64>,
    /// Yer istasyonundan uyduya bakış ve hattın kurulup kurulmadığı.
    pub look: Look,
    pub in_contact: bool,
}

/// Geçişler bu kadar ileriye dek öngörülür, s.
const PASS_HORIZON: f64 = 86_400.0;

pub struct Twin {
    pub sim: Simulation,
    /// Görev kontrol; uyduyla yalnızca `radio` üzerinden konuşur.
    pub control: MissionControl,
    radio: Radio,
    /// Öngörülen geçişler (simülasyon süresi) ve yeniden hesaplanacakları an.
    passes: Vec<Pass>,
    passes_until: f64,
    link: Box<dyn FswLink>,
    /// Telsizi beklemeden uyduya verilecek komutlar: dalın başındaki ayarlar.
    presets: VecDeque<Packet>,
    seq: u32,
    dt: f64,
    housekeeping: Option<Housekeeping>,
    attitude_error: Option<f64>,
    digest: Digest,
}

impl Twin {
    pub fn new(scenario: Scenario, link: Box<dyn FswLink>) -> Self {
        Self {
            control: MissionControl::new(),
            radio: Radio::new(
                scenario.station.clone(),
                scenario.radio.clone(),
                scenario.seed,
            ),
            passes: Vec::new(),
            passes_until: 0.0,
            sim: Simulation::new(scenario),
            link,
            presets: VecDeque::new(),
            seq: 0,
            dt: FswConfig::default().dt,
            housekeeping: None,
            attitude_error: None,
            digest: Digest::new(),
        }
    }

    /// Şimdiye dek tamamlanan çevrim sayısı.
    pub fn cycle(&self) -> u32 {
        self.seq
    }

    /// Bütün çevrimlerin girdi, çıktı ve gerçek durumlarının özeti. İki koşunun özeti aynıysa
    /// koşular bit düzeyinde aynıdır.
    pub fn digest(&self) -> u64 {
        self.digest.0
    }

    /// Bağımsız ilerleyen bir kopya; uçuş yazılımı kopyalanamıyorsa yoktur.
    pub fn fork(&self) -> Option<Self> {
        Some(Self {
            link: self.link.fork()?,
            sim: self.sim.clone(),
            control: self.control.clone(),
            radio: self.radio.clone(),
            passes: self.passes.clone(),
            presets: self.presets.clone(),
            ..*self
        })
    }

    /// Ölç, uçuş yazılımına sor, komutu uygulayıp bir periyot ilerle.
    pub fn step(&mut self) -> Result<Sample, LinkError> {
        let now = self.sim.state.time;
        let station = &self.sim.scenario.station;
        let look = station.look(self.sim.state.position, self.sim.days());
        let in_contact = station.sees(&look);
        self.predict_passes(now);
        if let Some(command) = self.control.update(now, in_contact) {
            self.radio.send_up(now, command.as_bytes());
        }
        let telecommand = self.presets.pop_front().or_else(|| {
            let bytes = self.radio.receive_up(now, &look)?;
            Packet::new(&bytes)
        });

        let narrow = |v: Vec3| -> [f32; 3] { v.map(|x| x as f32).into() };
        let mag = self.sim.measure_magnetic_field();
        let gyro = self.sim.measure_rate();
        let sun = self.sim.measure_sun();
        let (position, velocity) = self.sim.measure_orbit();
        let (battery_v, battery_a) = self.sim.measure_battery();
        let (body_c, battery_c) = self.sim.measure_temperature();
        let sensors = SensorFrame {
            seq: self.seq,
            time_us: (self.sim.days() * 86_400e6).round() as u64,
            mag_t: narrow(mag),
            gyro: narrow(gyro),
            sun: sun.map(narrow),
            position: narrow(position),
            velocity: narrow(velocity),
            wheel_speed: narrow(self.sim.wheel_speed()),
            battery_v: battery_v as f32,
            battery_a: battery_a as f32,
            battery_c: battery_c as f32,
            body_c: body_c as f32,
            radio_backlog: self.radio.down_backlog(now) as u16,
        };
        let input = CycleInput {
            sensors,
            telecommand,
        };
        let output = self.link.exchange(&input)?;
        let fsw = output.actuator;
        let mut housekeeping = None;
        for packet in output.telemetry.iter() {
            self.radio.send_down(now, packet.as_bytes());
            let report = decode_telemetry(packet.as_bytes());
            // Bellekten indirilen eski kayıtlar şimdiki durum değildir.
            let live = report.filter(|r| !r.recorded);
            if let Some(Telemetry::Housekeeping(hk)) = live.map(|r| r.telemetry) {
                housekeeping = Some(hk);
            }
        }
        while let Some(bytes) = self.radio.receive_down(now, &look) {
            self.control.receive(now, &bytes);
        }
        if let Some(hk) = housekeeping {
            self.attitude_error = hk.attitude.map(|q| {
                let [x, y, z, w] = q.map(f64::from);
                let estimate = Rotation::from_quaternion([x, y, z, w].into());
                estimate.angle_to(&self.sim.state.attitude)
            });
            self.housekeeping = Some(hk);
        }
        if fsw.seq != self.seq {
            return Err(LinkError::OutOfStep {
                sent: self.seq,
                received: fsw.seq,
            });
        }
        self.seq = self.seq.wrapping_add(1);
        let command = Actuation {
            dipole: Vec3::from(fsw.dipole_am2.map(f64::from)),
            wheel_torque: Vec3::from(fsw.wheel_torque_nm.map(f64::from)),
            payload_on: fsw.payload_on,
            heater_on: fsw.heater_on,
        };
        self.sim.step(self.dt, &command);
        self.extend_digest(&input, &output);
        Ok(Sample {
            state: self.sim.state,
            fsw,
            housekeeping: self.housekeeping,
            pointing_error: self.pointing_error(),
            attitude_error: self.attitude_error,
            look,
            in_contact,
        })
    }

    fn extend_digest(&mut self, input: &CycleInput, output: &CycleOutput) {
        let mut frame = [0; MAX_FRAME];
        let n = encode(input, &mut frame).expect("çevrim girdisi MAX_FRAME'e sığar");
        self.digest.bytes(&frame[..n]);
        let n = encode(&output.actuator, &mut frame).expect("eyleyici çerçevesi sığar");
        self.digest.bytes(&frame[..n]);
        for packet in output.telemetry.iter() {
            self.digest.bytes(packet.as_bytes());
        }
        // Alanlar tek tek sayılır: yeni bir alan burada unutulursa derlenmez.
        let State {
            time,
            position,
            velocity,
            attitude,
            rate,
            wheel_momentum,
            power,
            thermal,
        } = &self.sim.state;
        self.digest.numbers(&[*time]);
        for vector in [position, velocity, rate, wheel_momentum] {
            self.digest.numbers(vector.as_slice());
        }
        self.digest.numbers(attitude.coords.as_slice());
        let PowerState {
            soc,
            generation,
            load,
            unused,
            unserved,
            battery_voltage,
            battery_current,
            polarization,
        } = *power;
        self.digest
            .numbers(&[soc, generation, load, unused, unserved]);
        self.digest.numbers(&[battery_voltage, battery_current]);
        // Kutuplanmasız koşuların özeti, bu değer yokken alınmış kayıtlarla aynı kalır.
        if polarization != 0.0 {
            self.digest.numbers(&[polarization]);
        }
        let ThermalState {
            body,
            wings,
            battery,
        } = *thermal;
        self.digest.numbers(&[body, wings, battery]);
        // Yolda kaybolan paketler uyduya geri dönmeyebilir; yerin duydukları da sayılır.
        let Counts {
            received,
            lost,
            records,
        } = self.control.total();
        for count in [received, lost, records] {
            self.digest.bytes(&count.to_le_bytes());
        }
    }

    /// Süren ve gelecek geçişler, simülasyon süresiyle.
    ///
    /// Öngörü uydunun gerçek konumundan başlar: istasyonun yörünge bilgisi hatasız sayılır.
    pub fn passes(&self) -> &[Pass] {
        &self.passes
    }

    fn predict_passes(&mut self, now: f64) {
        // Süren geçiş, uydu ufkun altına inene dek listede kalır.
        self.passes.retain(|p| p.end + 5.0 > now);
        let ongoing = self.passes.first().is_some_and(|p| p.start <= now);
        if now < self.passes_until || ongoing {
            return;
        }
        let (sim, state) = (&self.sim, &self.sim.state);
        let station = &sim.scenario.station;
        let ahead = station.passes(state.position, state.velocity, sim.days(), PASS_HORIZON);
        self.passes = ahead
            .into_iter()
            .map(|p| Pass {
                start: p.start + now,
                end: p.end + now,
                ..p
            })
            .collect();
        self.passes_until = now + PASS_HORIZON / 4.0;
    }

    fn pointing_error(&self) -> Option<f64> {
        let hk = self.housekeeping?;
        hk.pointing_error?;
        let state = &self.sim.state;
        let (axis, target) = match hk.mode {
            Mode::Nadir => (fsw_core::CAMERA_AXIS, -state.position),
            // Güvenli modda yönelme varsa Güneş'edir.
            _ => (
                fsw_core::PANEL_AXIS,
                environment::sun_direction(self.sim.days()),
            ),
        };
        Some((state.attitude * Vec3::from(axis)).angle(&target))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn detumble(seed: u64) -> Vec<Sample> {
        let link = Backend::Host.connect().unwrap();
        let mut twin = Twin::new(
            Scenario {
                seed,
                ..Scenario::default()
            },
            link,
        );
        (0..3 * 57_000).map(|_| twin.step().unwrap()).collect()
    }

    /// Aşama 1 çıkış ölçütü: 10°/s ile ayrılan uydu 0,5°/s'nin altına iner ve orada kalır.
    #[test]
    fn detumbles_within_three_orbits_for_several_seeds() {
        for seed in 1..=3 {
            let run = detumble(seed);
            let rate = |s: &Sample| s.state.rate.norm().to_degrees();
            // Bir kez inmesi yetmez: koşunun sonuna kadar altta kalmalı.
            let settled = run.iter().rposition(|s| rate(s) >= 0.5).unwrap() + 1;
            println!(
                "tohum {seed}: {:.2} → {:.3}°/s, 0,5°/s altı {:.0}. dakikada, son mod {:?}",
                rate(&run[0]),
                rate(run.last().unwrap()),
                run.get(settled).map_or(f64::NAN, |s| s.state.time / 60.0),
                run.last().unwrap().fsw.mode,
            );
            assert!(settled < run.len(), "0,5°/s altına inemedi");
            assert_eq!(run.last().unwrap().fsw.mode, Mode::Nadir);
        }
    }

    #[test]
    fn same_seed_reproduces_the_run_exactly() {
        let (a, b) = (detumble(9), detumble(9));
        assert!(
            a.iter()
                .zip(&b)
                .all(|(x, y)| x.state == y.state && x.fsw == y.fsw)
        );
    }
}
