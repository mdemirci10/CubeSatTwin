//! Uydu fiziği: J2 ve sürüklemeli yörünge, katı cisim dönüşü, IGRF manyetik alanı, tepki tekerleri,
//! sensörler, güç, ısı ve yer istasyonu telsizi.
//!
//! Tüm değerler SI birimindedir, sıcaklıklar °C'dir. Eylemsiz çerçeve ECI, gövde çerçevesi uydunun 3U eksenidir
//! (uzun kenar +Z). Grafik veya duvar saati bilmez; aynı girdi her zaman aynı sonucu verir.
#![forbid(unsafe_code)]

pub mod atmosphere;
pub mod environment;
pub mod magnetic;
pub mod mismatch;
pub mod power;
pub mod radio;
mod rng;
pub mod thermal;

use atmosphere::{Aerodynamics, SolarActivity};
use magnetic::MagneticField;
use mismatch::Mismatch;
use nalgebra::{Matrix3, Quaternion, UnitQuaternion, Vector3};
use power::{PowerState, PowerSystem};
use radio::{GroundStation, RadioSystem};
use rng::Rng;
use thermal::{InternalHeat, Surroundings, ThermalState, ThermalSystem};

pub type Vec3 = Vector3<f64>;
pub type Rotation = UnitQuaternion<f64>;
pub type Matrix = Matrix3<f64>;

pub const EARTH_MU: f64 = 3.986_004_418e14;
pub const EARTH_RADIUS: f64 = 6_378_137.0;
const EARTH_J2: f64 = 1.082_626_68e-3;

#[derive(Clone, Debug, PartialEq)]
pub struct Scenario {
    pub seed: u64,
    /// J2000'den bu yana geçen gün (UT1 ≈ UTC kabul edilir).
    pub epoch_days: f64,
    pub altitude: f64,
    pub inclination: f64,
    /// Yükselen düğümün Güneş'in sağ açıklığına göre açısı, rad.
    pub raan_from_sun: f64,
    pub sun: SolarActivity,
    /// kg
    pub mass: f64,
    /// Asal eylemsizlik momentleri, kg·m².
    pub inertia: Vec3,
    pub aerodynamics: Aerodynamics,
    /// Fırlatıcıdan ayrılma anındaki açısal hız (gövde), rad/s.
    pub initial_rate: Vec3,
    /// Manyetometre gürültüsü (1σ) ve sabit sapması, tesla.
    pub mag_noise: f64,
    pub mag_bias: Vec3,
    /// Uydunun kalıcı mıknatıslığı, A·m².
    pub residual_dipole: Vec3,
    pub sensors: Sensors,
    pub wheels: Wheels,
    pub power: PowerSystem,
    pub thermal: ThermalSystem,
    pub station: GroundStation,
    pub radio: RadioSystem,
    /// Yukarıdaki değerlerin anlatmadığı gerçek; uydu da yer de bilmez.
    pub mismatch: Mismatch,
    pub faults: Vec<Fault>,
}

/// Manyetometre dışındaki yönelim sensörleri. Gürültüler 1σ.
#[derive(Clone, Debug, PartialEq)]
pub struct Sensors {
    /// Jiroskop gürültüsü ve sabit sapması, rad/s.
    pub gyro_noise: f64,
    pub gyro_bias: Vec3,
    /// Güneş yönü gürültüsü, rad. Sensör takımının her yönü gördüğü varsayılır.
    pub sun_noise: f64,
    /// GPS konum (m) ve hız (m/s) gürültüsü.
    pub gps_position_noise: f64,
    pub gps_velocity_noise: f64,
}

impl Default for Sensors {
    fn default() -> Self {
        Self {
            gyro_noise: 0.01_f64.to_radians(),
            gyro_bias: Vec3::new(
                0.05_f64.to_radians(),
                -0.03_f64.to_radians(),
                0.04_f64.to_radians(),
            ),
            sun_noise: 0.3_f64.to_radians(),
            gps_position_noise: 10.0,
            gps_velocity_noise: 0.1,
        }
    }
}

/// Gövde eksenlerinde üç özdeş tepki tekeri.
#[derive(Clone, Debug, PartialEq)]
pub struct Wheels {
    /// Bir tekerin dönme ekseni etrafındaki eylemsizliği, kg·m².
    pub inertia: f64,
    /// En büyük açısal momentum (N·m·s) ve tork (N·m).
    pub max_momentum: f64,
    pub max_torque: f64,
}

impl Default for Wheels {
    fn default() -> Self {
        Self {
            inertia: 1.7e-5,
            max_momentum: 0.01,
            max_torque: 1e-3,
        }
    }
}

/// Belirli bir anda başlayan ve kalıcı olan arıza.
#[derive(Clone, Debug, PartialEq)]
pub struct Fault {
    /// Simülasyon süresi, s.
    pub at: f64,
    pub kind: FaultKind,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum FaultKind {
    /// `PowerSystem::panels` içindeki sırası verilen panel kopar.
    PanelLoss(usize),
    /// Manyetometre geçerli ölçüm vermez.
    MagnetometerLoss,
    /// Verilen eksendeki (0–2) teker frenlenir ve komut dinlemez.
    WheelStuck(usize),
    /// Jiroskopa verilen sapma eklenir, rad/s.
    GyroBias(Vec3),
    /// Batarya ısıtıcısı komutla açılmaz.
    HeaterLoss,
    /// Batarya termometresi geçerli ölçüm vermez.
    ThermometerLoss,
    /// Bataryanın sığası verilen oranda azalır, iç direnci verilen oranda artar.
    BatteryAging {
        capacity_loss: f64,
        resistance_rise: f64,
    },
    /// Bütün hücrelerin verimi verilen oranda düşer.
    SolarDegradation(f64),
    /// Hiçbir anahtarın kapatamadığı ek tüketim, W.
    ExtraLoad(f64),
}

/// Uçuş yazılımının uyduya verdiği komutlar.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Actuation {
    /// Tork çubuklarının manyetik momenti (gövde), A·m².
    pub dipole: Vec3,
    /// Tekerlere uygulanan motor torku (gövde), N·m. Gövde bunun tersini hisseder.
    pub wheel_torque: Vec3,
    pub payload_on: bool,
    pub heater_on: bool,
}

impl Default for Actuation {
    fn default() -> Self {
        Self {
            dipole: Vec3::zeros(),
            wheel_torque: Vec3::zeros(),
            payload_on: false,
            heater_on: false,
        }
    }
}

impl Default for Scenario {
    /// Temsili 4 kg'lık 3U CubeSat, 500 km güneş eşzamanlı yörünge, 10°/s ilk dönüş.
    fn default() -> Self {
        Self {
            seed: 1,
            epoch_days: 9_858.0,
            altitude: 500e3,
            inclination: 97.4_f64.to_radians(),
            raan_from_sun: -22.5_f64.to_radians(),
            sun: SolarActivity::default(),
            mass: 4.0,
            inertia: Vec3::new(0.036, 0.036, 0.0067),
            aerodynamics: Aerodynamics::default(),
            initial_rate: Vec3::new(0.6, -0.65, 0.4663).normalize() * 10_f64.to_radians(),
            mag_noise: 100e-9,
            mag_bias: Vec3::new(80e-9, -50e-9, 30e-9),
            residual_dipole: Vec3::new(1e-3, -5e-4, 2e-3),
            sensors: Sensors::default(),
            wheels: Wheels::default(),
            power: PowerSystem::default(),
            thermal: ThermalSystem::default(),
            station: GroundStation::default(),
            radio: RadioSystem::default(),
            mismatch: Mismatch::default(),
            faults: Vec::new(),
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct State {
    /// Simülasyon süresi, s.
    pub time: f64,
    pub position: Vec3,
    pub velocity: Vec3,
    /// Gövdeden ECI'ye dönüş.
    pub attitude: UnitQuaternion<f64>,
    /// Gövde ekseninde açısal hız, rad/s.
    pub rate: Vec3,
    /// Tekerlerin gövdeye göre açısal momentumu, N·m·s.
    pub wheel_momentum: Vec3,
    pub power: PowerState,
    pub thermal: ThermalState,
}

/// `State`'in zamana göre türevi.
#[derive(Clone, Copy)]
struct Derivative {
    velocity: Vec3,
    acceleration: Vec3,
    attitude: Quaternion<f64>,
    rate: Vec3,
    wheel_momentum: Vec3,
}

#[derive(Clone)]
pub struct Simulation {
    pub scenario: Scenario,
    pub state: State,
    /// Güç sisteminin şu anki gerçek hâli: `scenario.power` ile etkin bozulmalar.
    power: PowerSystem,
    /// `power`'da hesaba katılmış arıza sayısı.
    active_faults: usize,
    /// Isı sisteminin gerçek hâli.
    thermal: ThermalSystem,
    inertia: Matrix3<f64>,
    inertia_inv: Matrix3<f64>,
    magnetic: MagneticField,
    /// Hava yoğunluğu (kg/m³) ve yeniden hesaplanacağı an.
    air: (f64, f64),
    mag_rng: Rng,
    power_rng: Rng,
    gyro_rng: Rng,
    sun_rng: Rng,
    gps_rng: Rng,
    thermal_rng: Rng,
}

impl Simulation {
    pub fn new(scenario: Scenario) -> Self {
        let r = EARTH_RADIUS + scenario.altitude;
        let speed = (EARTH_MU / r).sqrt();
        let sun = environment::sun_direction(scenario.epoch_days);
        let raan = sun.y.atan2(sun.x) + scenario.raan_from_sun;
        let plane = UnitQuaternion::from_axis_angle(&Vec3::z_axis(), raan)
            * UnitQuaternion::from_axis_angle(&Vec3::x_axis(), scenario.inclination);
        let inertia = Matrix3::from_diagonal(&scenario.inertia);
        Self {
            state: State {
                time: 0.0,
                position: plane * Vec3::new(r, 0.0, 0.0),
                velocity: plane * Vec3::new(0.0, speed, 0.0),
                attitude: UnitQuaternion::identity(),
                rate: scenario.initial_rate,
                wheel_momentum: Vec3::zeros(),
                power: scenario.power.initial(),
                thermal: scenario.thermal.initial(),
            },
            power: scenario.power.clone(),
            active_faults: 0,
            thermal: scenario.mismatch.thermal(&scenario.thermal),
            inertia,
            inertia_inv: inertia
                .try_inverse()
                .expect("eylemsizlik momentleri pozitif olmalı"),
            magnetic: MagneticField::new(scenario.epoch_days),
            air: (0.0, 0.0),
            mag_rng: Rng::new(scenario.seed),
            // Ayrı diziler: yeni bir sensör öncekilerin gürültüsünü değiştirmez.
            power_rng: Rng::new(scenario.seed ^ 0x504F_5745_5200_0000),
            gyro_rng: Rng::new(scenario.seed ^ 0x4759_524F_0000_0000),
            sun_rng: Rng::new(scenario.seed ^ 0x5355_4E00_0000_0000),
            gps_rng: Rng::new(scenario.seed ^ 0x4750_5300_0000_0000),
            thermal_rng: Rng::new(scenario.seed ^ 0x5448_524D_0000_0000),
            scenario,
        }
    }

    pub fn days(&self) -> f64 {
        self.scenario.epoch_days + self.state.time / 86_400.0
    }

    /// Uydunun bulunduğu yerde manyetik alan (ECI), tesla.
    pub fn field_eci(&self) -> Vec3 {
        self.field_at(self.state.position, self.days())
    }

    fn field_at(&self, position: Vec3, days: f64) -> Vec3 {
        let turn = environment::earth_to_eci(days);
        turn * self.magnetic.at(turn.inverse() * position)
    }

    pub fn in_eclipse(&self) -> bool {
        environment::in_eclipse(self.state.position, environment::sun_direction(self.days()))
    }

    /// Verilen arıza şu anda etkin mi?
    pub fn has_fault(&self, kind: FaultKind) -> bool {
        self.scenario
            .faults
            .iter()
            .any(|f| f.kind == kind && self.state.time >= f.at)
    }

    /// Gürültülü manyetometre ölçümü (gövde), tesla. Tork çubukları ölçüm anında kapalı sayılır.
    pub fn measure_magnetic_field(&mut self) -> Vec3 {
        let truth = self.state.attitude.inverse() * self.field_eci();
        let noise = Vec3::from_fn(|_, _| self.mag_rng.normal());
        if self.has_fault(FaultKind::MagnetometerLoss) {
            return Vec3::repeat(f64::NAN);
        }
        truth + self.scenario.mag_bias + noise * self.scenario.mag_noise
    }

    /// Jiroskop ölçümü (gövde), rad/s.
    pub fn measure_rate(&mut self) -> Vec3 {
        let s = &self.scenario.sensors;
        let noise = Vec3::from_fn(|_, _| self.gyro_rng.normal()) * s.gyro_noise;
        let faults: Vec3 = self
            .scenario
            .faults
            .iter()
            .filter(|f| self.state.time >= f.at)
            .filter_map(|f| match f.kind {
                FaultKind::GyroBias(bias) => Some(bias),
                _ => None,
            })
            .sum();
        self.state.rate + s.gyro_bias + faults + noise
    }

    /// Güneş yönü ölçümü (gövde, birim vektör); gölgede yoktur.
    pub fn measure_sun(&mut self) -> Option<Vec3> {
        let noise = Vec3::from_fn(|_, _| self.sun_rng.normal()) * self.scenario.sensors.sun_noise;
        let sun = self.sun_body()?;
        Some((sun + noise).normalize())
    }

    /// GPS konumu (m) ve hızı (m/s), ECI.
    pub fn measure_orbit(&mut self) -> (Vec3, Vec3) {
        let s = &self.scenario.sensors;
        let mut noise = || Vec3::from_fn(|_, _| self.gps_rng.normal());
        (
            self.state.position + noise() * s.gps_position_noise,
            self.state.velocity + noise() * s.gps_velocity_noise,
        )
    }

    /// Tekerlerin dönüş hızı, rad/s. Takometre hatasız kabul edilir.
    pub fn wheel_speed(&self) -> Vec3 {
        self.state.wheel_momentum / self.scenario.wheels.inertia
    }

    /// Gövde ekseninde Güneş yönü, gölgede `None`.
    fn sun_body(&self) -> Option<Vec3> {
        let sun = environment::sun_direction(self.days());
        let lit = !environment::in_eclipse(self.state.position, sun);
        lit.then(|| self.state.attitude.inverse() * sun)
    }

    /// Gürültülü batarya gerilimi (V) ve akımı (A, şarjda pozitif).
    pub fn measure_battery(&mut self) -> (f64, f64) {
        let (p, s) = (&self.scenario.power, &self.state.power);
        let m = &self.scenario.mismatch;
        (
            s.battery_voltage + self.power_rng.normal() * p.voltage_noise + m.voltage_offset,
            s.battery_current * (1.0 + m.current_scale)
                + self.power_rng.normal() * p.current_noise
                + m.current_offset,
        )
    }

    /// Hava yoğunluğu, kg/m³.
    pub fn air_density(&self) -> f64 {
        let days = self.days();
        let position = environment::earth_to_eci(days).inverse() * self.state.position;
        atmosphere::density(position, days, &self.scenario.sun)
    }

    /// Gürültülü gövde ve batarya sıcaklığı, °C.
    pub fn measure_temperature(&mut self) -> (f64, f64) {
        let noise = self.scenario.thermal.noise;
        let body = self.state.thermal.body + self.thermal_rng.normal() * noise;
        let battery = self.state.thermal.battery + self.thermal_rng.normal() * noise;
        if self.has_fault(FaultKind::ThermometerLoss) {
            return (body, f64::NAN);
        }
        (body, battery)
    }

    /// Komutlar sabitken `dt` saniye ilerler. Hareket RK4, batarya ve ısı adım başındaki güçle.
    pub fn step(&mut self, dt: f64, command: &Actuation) {
        // Model pahalıdır; yoğunluk bir saniyede binde birden az değişir.
        if self.state.time >= self.air.1 {
            self.air = (self.air_density(), self.state.time + 1.0 - dt / 2.0);
        }
        self.apply_degradation();
        let s = self.state;
        let dipole = command.dipole;
        let wheel = self.wheel_torque(dt, command.wheel_torque);
        let (power, thermal) = self.power_and_heat_after(dt, command);
        let k1 = self.derivative(&s, dipole, wheel);
        let k2 = self.derivative(&advance(&s, &k1, dt / 2.0), dipole, wheel);
        let k3 = self.derivative(&advance(&s, &k2, dt / 2.0), dipole, wheel);
        let k4 = self.derivative(&advance(&s, &k3, dt), dipole, wheel);
        let mean = Derivative {
            velocity: (k1.velocity + 2.0 * (k2.velocity + k3.velocity) + k4.velocity) / 6.0,
            acceleration: (k1.acceleration
                + 2.0 * (k2.acceleration + k3.acceleration)
                + k4.acceleration)
                / 6.0,
            attitude: (k1.attitude + (k2.attitude + k3.attitude) * 2.0 + k4.attitude) / 6.0,
            rate: (k1.rate + 2.0 * (k2.rate + k3.rate) + k4.rate) / 6.0,
            wheel_momentum: wheel,
        };
        self.state = State {
            power,
            thermal,
            ..advance(&s, &mean, dt)
        };
    }

    fn apply_degradation(&mut self) {
        let active = |f: &&Fault| self.state.time >= f.at;
        let count = self.scenario.faults.iter().filter(active).count();
        if count == self.active_faults {
            return;
        }
        let mut power = self.scenario.power.clone();
        for fault in self.scenario.faults.iter().filter(active) {
            match fault.kind {
                FaultKind::BatteryAging {
                    capacity_loss,
                    resistance_rise,
                } => {
                    power.capacity_ah *= 1.0 - capacity_loss;
                    power.resistance *= 1.0 + resistance_rise;
                }
                FaultKind::SolarDegradation(loss) => power.cell_efficiency *= 1.0 - loss,
                FaultKind::ExtraLoad(watts) => power.bus_load += watts,
                _ => {}
            }
        }
        (self.power, self.active_faults) = (power, count);
    }

    /// Tekerlerin en büyük hıza göre toplam kullanımı, 0–3.
    fn wheel_use(&self) -> f64 {
        self.state.wheel_momentum.abs().sum() / self.scenario.wheels.max_momentum
    }

    fn power_and_heat_after(&self, dt: f64, command: &Actuation) -> (PowerState, ThermalState) {
        let (system, thermal) = (&self.power, &self.thermal);
        let mismatch = &self.scenario.mismatch;
        let now = &self.state.thermal;
        let lost = |i| self.has_fault(FaultKind::PanelLoss(i));
        let sun = self.sun_body();
        let r = self.state.position.norm();
        let up = self.state.position / r;
        let around = Surroundings {
            sun,
            nadir: self.state.attitude.inverse() * -up,
            sun_height: up.dot(&environment::sun_direction(self.days())),
            distance: r / EARTH_RADIUS,
        };
        let mut generation = system.generation(sun, lost, now);
        if mismatch.albedo > 0.0 {
            let reflected = system.reflected(|normal| around.reflected(normal), lost);
            for (part, extra) in generation.iter_mut().zip(reflected) {
                *part += mismatch.albedo * extra;
            }
        }
        let available: f64 = generation.iter().sum();
        let heater = if command.heater_on && !self.has_fault(FaultKind::HeaterLoss) {
            thermal.heater_power
        } else {
            0.0
        };
        let load = system.load(command, self.wheel_use()) + heater;
        let before = &self.state.power;
        let cell = mismatch.cell(system, before.soc, before.polarization, now.battery);
        let mut power = system.advance(before.soc, cell, available, load, now.battery, dt);
        power.polarization = mismatch.polarize(before.polarization, power.battery_current, dt);

        // Kullanılan elektrik panelden ısı olarak eksilir, harcandığı yerde geri çıkar.
        let drawn = |part: f64| {
            let used = 1.0 - power.unused / available.max(f64::MIN_POSITIVE);
            part * used / system.converter_efficiency
        };
        let [from_body, from_wings] = generation.map(drawn);
        let converter_loss = (from_body + from_wings) * (1.0 - system.converter_efficiency);
        let served = 1.0 - power.unserved / load.max(f64::MIN_POSITIVE);
        let heat = InternalHeat {
            body: (load - heater) * served + converter_loss - from_body,
            wings: -from_wings,
            battery: heater * served + cell.resistance * power.battery_current.powi(2),
        };
        let panels = system.panels.iter().enumerate();
        let wings = panels.filter(|(i, p)| p.is_wing() && !lost(*i));
        let thermal = thermal.advance(
            now,
            &around,
            self.scenario.aerodynamics.body_area,
            wings.map(|(_, panel)| panel),
            heat,
            dt,
        );
        (power, thermal)
    }

    /// Tekerlerin adım boyunca gerçekten gördüğü tork.
    fn wheel_torque(&self, dt: f64, command: Vec3) -> Vec3 {
        let w = &self.scenario.wheels;
        Vec3::from_fn(|i, _| {
            let h = self.state.wheel_momentum[i];
            if self.has_fault(FaultKind::WheelStuck(i)) {
                // Sürtünme tekeri yaklaşık 2 saniyede durdurur.
                return -h / 2.0;
            }
            command[i]
                .clamp(-w.max_torque, w.max_torque)
                .clamp((-w.max_momentum - h) / dt, (w.max_momentum - h) / dt)
        })
    }

    fn derivative(&self, s: &State, dipole: Vec3, wheel: Vec3) -> Derivative {
        let days = self.scenario.epoch_days + s.time / 86_400.0;
        let to_body = s.attitude.inverse();
        let field_body = to_body * self.field_at(s.position, days);
        let wind = to_body * atmosphere::wind(s.position, s.velocity);
        let panels = self.scenario.power.panels.iter().enumerate();
        let panels = panels.filter(|(i, _)| !self.has_fault(FaultKind::PanelLoss(*i)));
        let (drag, drag_torque) = self.scenario.aerodynamics.force_and_torque(
            self.air.0,
            wind,
            panels.map(|(_, panel)| panel),
        );
        let torque = (dipole + self.scenario.residual_dipole).cross(&field_body) + drag_torque;
        Derivative {
            velocity: s.velocity,
            acceleration: gravity(s.position) + s.attitude * drag / self.scenario.mass,
            attitude: s.attitude.quaternion() * Quaternion::from_imag(s.rate * 0.5),
            rate: self.inertia_inv
                * (torque - wheel - s.rate.cross(&(self.inertia * s.rate + s.wheel_momentum))),
            wheel_momentum: wheel,
        }
    }

    /// ECI'de toplam açısal momentum (gövde ve tekerler), N·m·s.
    pub fn angular_momentum(&self) -> Vec3 {
        self.state.attitude * (self.inertia * self.state.rate + self.state.wheel_momentum)
    }

    pub fn rotational_energy(&self) -> f64 {
        0.5 * self.state.rate.dot(&(self.inertia * self.state.rate))
    }
}

fn advance(s: &State, d: &Derivative, dt: f64) -> State {
    State {
        time: s.time + dt,
        position: s.position + d.velocity * dt,
        velocity: s.velocity + d.acceleration * dt,
        attitude: UnitQuaternion::from_quaternion(s.attitude.quaternion() + d.attitude * dt),
        rate: s.rate + d.rate * dt,
        wheel_momentum: s.wheel_momentum + d.wheel_momentum * dt,
        power: s.power,
        thermal: s.thermal,
    }
}

/// Merkezi çekim ve Dünya'nın basıklığı (J2).
fn gravity(p: Vec3) -> Vec3 {
    let r2 = p.norm_squared();
    let r = r2.sqrt();
    let central = -EARTH_MU / (r2 * r);
    let k = 1.5 * EARTH_J2 * EARTH_RADIUS * EARTH_RADIUS / r2;
    let z2 = 5.0 * p.z * p.z / r2;
    Vec3::new(
        central * p.x * (1.0 + k * (1.0 - z2)),
        central * p.y * (1.0 + k * (1.0 - z2)),
        central * p.z * (1.0 + k * (3.0 - z2)),
    )
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Çekim dışında dış kuvvet ve tork yok.
    fn torque_free() -> Scenario {
        Scenario {
            residual_dipole: Vec3::zeros(),
            aerodynamics: Aerodynamics {
                drag_coefficient: 0.0,
                ..Aerodynamics::default()
            },
            ..Scenario::default()
        }
    }

    #[test]
    fn torque_free_rotation_conserves_momentum_and_energy() {
        let mut sim = Simulation::new(torque_free());
        let (h0, e0) = (sim.angular_momentum(), sim.rotational_energy());
        for _ in 0..57_000 {
            sim.step(0.1, &Actuation::default());
        }
        let dh = (sim.angular_momentum() - h0).norm() / h0.norm();
        let de = (sim.rotational_energy() / e0 - 1.0).abs();
        println!("bir yörüngede: dH/H = {dh:.2e}, dE/E = {de:.2e}");
        assert!(dh < 1e-8 && de < 1e-8, "dH/H = {dh:.2e}, dE/E = {de:.2e}");
    }

    /// Tekerler iç torktur: gövdeyi döndürür ama toplam momentumu değiştiremez.
    #[test]
    fn wheels_turn_the_body_without_changing_total_momentum() {
        let mut sim = Simulation::new(torque_free());
        let (h0, w0) = (sim.angular_momentum(), sim.state.rate);
        // İnce adım: 0,1 s'de RK4'ün kendi hatası (8e-7) denklem hatasını gizlerdi.
        for k in 0..24_000 {
            let phase = f64::from(k) * 0.0025;
            let command = Actuation {
                wheel_torque: Vec3::new(phase.sin(), 0.5, -phase.cos()) * 1e-4,
                ..Actuation::default()
            };
            sim.step(0.025, &command);
        }
        assert!((sim.angular_momentum() - h0).norm() / h0.norm() < 1e-8);
        assert!((sim.state.rate - w0).norm() > 0.05);
        // Y tekeri sınırında durur.
        assert!((sim.state.wheel_momentum.y - 0.01).abs() < 1e-12);
    }

    #[test]
    fn stuck_wheel_gives_its_momentum_back_and_ignores_commands() {
        let mut sim = Simulation::new(Scenario {
            initial_rate: Vec3::zeros(),
            faults: vec![Fault {
                at: 60.0,
                kind: FaultKind::WheelStuck(0),
            }],
            ..torque_free()
        });
        let command = Actuation {
            wheel_torque: Vec3::new(5e-5, 0.0, 0.0),
            ..Actuation::default()
        };
        for _ in 0..600 {
            sim.step(0.1, &command);
        }
        assert!((sim.state.wheel_momentum.x - 3e-3).abs() < 1e-6);
        assert!(sim.state.rate.x < -0.08);
        for _ in 0..600 {
            sim.step(0.1, &command);
        }
        assert!(sim.state.wheel_momentum.x.abs() < 1e-9 && sim.state.rate.norm() < 1e-6);
    }

    #[test]
    fn orbit_conserves_energy_including_j2() {
        let energy = |s: &State| {
            let r = s.position.norm();
            let sin2 = (s.position.z / r).powi(2);
            let j2 = EARTH_J2 * (EARTH_RADIUS / r).powi(2) * (1.5 * sin2 - 0.5);
            0.5 * s.velocity.norm_squared() - EARTH_MU / r * (1.0 - j2)
        };
        let mut sim = Simulation::new(torque_free());
        let e0 = energy(&sim.state);
        for _ in 0..57_000 {
            sim.step(0.1, &Actuation::default());
        }
        assert!((energy(&sim.state) / e0 - 1.0).abs() < 1e-10);
    }

    /// Yükselen düğümün kayması analitik J2 formülüyle ve güneş eşzamanlılıkla uyuşmalı.
    #[test]
    fn node_precesses_at_the_sun_synchronous_rate() {
        let mut sim = Simulation::new(torque_free());
        let node = |s: &State| {
            let h = s.position.cross(&s.velocity);
            h.x.atan2(-h.y)
        };
        let start = node(&sim.state);
        for _ in 0..86_400 {
            sim.step(1.0, &Actuation::default());
        }
        let deg_per_day = (node(&sim.state) - start).to_degrees();
        println!("düğüm kayması {deg_per_day:.4}°/gün");
        assert!((deg_per_day - 0.9856).abs() < 0.03, "{deg_per_day}");
    }

    /// Işıma kapalıyken düğümlerin ısısı, bataryanın kimyasal enerjisi kadar değişir: üretilen
    /// ve harcanan elektriğin hiçbiri kaybolmaz veya iki kez sayılmaz.
    #[test]
    fn electricity_turns_into_exactly_as_much_heat() {
        for (initial_soc, heater_on) in [(0.5, true), (1.0, false), (0.0, true)] {
            let mut scenario = torque_free();
            scenario.power.initial_soc = initial_soc;
            scenario.thermal = ThermalSystem {
                body_absorptivity: 0.0,
                body_emissivity: 0.0,
                wing_absorptivity: 0.0,
                wing_emissivity: 0.0,
                ..ThermalSystem::default()
            };
            let t = scenario.thermal.clone();
            let mut sim = Simulation::new(scenario);
            let heat = |s: &ThermalState| {
                s.body * t.body_heat_capacity
                    + s.wings * t.wing_heat_capacity * 0.128
                    + s.battery * t.battery_heat_capacity
            };
            let (before, mut stored, mut moved) = (heat(&sim.state.thermal), 0.0, 0.0);
            let command = Actuation {
                payload_on: true,
                heater_on,
                ..Actuation::default()
            };
            for _ in 0..30_000 {
                let ocv = power::open_circuit_voltage(sim.state.power.soc);
                sim.step(0.1, &command);
                let p = ocv * sim.state.power.battery_current * 0.1;
                stored += p;
                moved += p.abs();
            }
            let change = heat(&sim.state.thermal) - before;
            println!("depolanan {stored:.1} J, ısı {change:.1} J, dolaşan {moved:.0} J");
            assert!((change + stored).abs() < 1e-6 * moved, "{change} {stored}");
        }
    }

    #[test]
    fn same_seed_gives_identical_measurements() {
        let run = |seed| {
            let mut sim = Simulation::new(Scenario {
                seed,
                ..Scenario::default()
            });
            (0..100)
                .map(|_| {
                    sim.step(0.1, &Actuation::default());
                    sim.measure_magnetic_field()
                })
                .collect::<Vec<_>>()
        };
        assert_eq!(run(5), run(5));
        assert_ne!(run(5), run(6));
    }
}
