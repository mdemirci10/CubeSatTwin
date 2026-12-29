//! Görev dosyası (`missions/*.toml`): simüle edilen uydu, yörünge ve başlangıç durumu.

use std::path::{Path, PathBuf};
use std::{env, fmt, fs};

use serde::Deserialize;
use sim_core::atmosphere::{Aerodynamics, SolarActivity};
use sim_core::mismatch::Mismatch;
use sim_core::power::{Panel, PowerSystem};
use sim_core::radio::{Channel, GroundStation, RadioSystem};
use sim_core::thermal::ThermalSystem;
use sim_core::{Fault, FaultKind, Scenario, Sensors, Vec3, Wheels};
use toml::value::{Datetime, Offset};

const DEFAULT: &str = include_str!("../../../missions/donus-sondurme.toml");

#[derive(Clone, Debug)]
pub struct Mission {
    pub name: String,
    pub scenario: Scenario,
    /// Dosyanın kendisi; oturum kaydına olduğu gibi girer.
    pub text: String,
}

#[derive(Debug)]
pub struct MissionError {
    path: Option<PathBuf>,
    reason: String,
}

impl fmt::Display for MissionError {
    fn fmt(&self, f: &mut fmt::Formatter) -> fmt::Result {
        match &self.path {
            Some(path) => write!(f, "görev dosyası {}: {}", path.display(), self.reason),
            None => write!(f, "görev dosyası: {}", self.reason),
        }
    }
}

impl std::error::Error for MissionError {}

/// Dosyadaki değerler okunur birimlerdedir; SI'ye yalnızca burada çevrilir.
#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct File {
    name: String,
    seed: u64,
    epoch: Datetime,
    orbit: Orbit,
    atmosphere: Atmosphere,
    spacecraft: Spacecraft,
    separation: Separation,
    magnetometer: Magnetometer,
    gyro: Gyro,
    sun_sensor: SunSensor,
    gps: Gps,
    wheels: WheelSet,
    solar: Solar,
    battery: Battery,
    loads: Loads,
    thermal: Thermal,
    ground_station: Station,
    radio: RadioTable,
    #[serde(default)]
    mismatch: MismatchTable,
    #[serde(default, rename = "fault")]
    faults: Vec<FaultEntry>,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct Orbit {
    altitude_km: f64,
    inclination_deg: f64,
    raan_from_sun_deg: f64,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct Atmosphere {
    f107_sfu: f64,
    ap: f64,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct Spacecraft {
    mass_kg: f64,
    inertia_kg_m2: [f64; 3],
    area_m2: [f64; 3],
    pressure_centre_m: [f64; 3],
    drag_coefficient: f64,
    residual_dipole_am2: [f64; 3],
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct Separation {
    rate_deg_s: f64,
    axis: [f64; 3],
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct Magnetometer {
    noise_nt: f64,
    bias_nt: [f64; 3],
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct Gyro {
    noise_deg_s: f64,
    bias_deg_s: [f64; 3],
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct SunSensor {
    noise_deg: f64,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct Gps {
    position_noise_m: f64,
    velocity_noise_m_s: f64,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct WheelSet {
    inertia_kg_m2: f64,
    max_momentum_nms: f64,
    max_torque_nm: f64,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct Solar {
    cell_efficiency: f64,
    cell_temperature_coefficient_per_k: f64,
    converter_efficiency: f64,
    #[serde(rename = "panel")]
    panels: Vec<PanelEntry>,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct PanelEntry {
    name: String,
    normal: [f64; 3],
    cell_area_m2: f64,
    #[serde(default)]
    exposed_area_m2: f64,
    #[serde(default)]
    centre_m: [f64; 3],
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct Battery {
    capacity_ah: f64,
    resistance_ohm: f64,
    charge_minimum_c: f64,
    initial_soc: f64,
    voltage_noise_v: f64,
    current_noise_a: f64,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct Loads {
    bus_w: f64,
    payload_w: f64,
    rod_w_per_am2: f64,
    wheel_w_at_max_speed: f64,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct Thermal {
    initial_c: f64,
    noise_c: f64,
    body_heat_capacity_j_k: f64,
    body_absorptivity: f64,
    body_emissivity: f64,
    wing_heat_capacity_j_m2_k: f64,
    wing_absorptivity: f64,
    wing_emissivity: f64,
    wing_conductance_w_k: f64,
    battery_heat_capacity_j_k: f64,
    battery_conductance_w_k: f64,
    heater_w: f64,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct Station {
    name: String,
    latitude_deg: f64,
    longitude_deg: f64,
    altitude_m: f64,
    minimum_elevation_deg: f64,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct RadioTable {
    framing_bytes: usize,
    downlink: ChannelTable,
    uplink: ChannelTable,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct ChannelTable {
    frequency_mhz: f64,
    eirp_dbw: f64,
    gain_to_temperature_db_k: f64,
    losses_db: f64,
    bit_rate: f64,
}

/// Gerçeğin modelden farkı; yazılmayan değerlerde fark yoktur.
#[derive(Default, Deserialize)]
#[serde(default, deny_unknown_fields)]
struct MismatchTable {
    current_offset_a: f64,
    current_scale: f64,
    voltage_offset_v: f64,
    voltage_curve_v: f64,
    cold_resistance_per_k: f64,
    polarization_ohm: f64,
    polarization_s: f64,
    albedo_generation: f64,
    wing_heat_capacity: f64,
    wing_emissivity: f64,
    body_absorptivity: f64,
    battery_conductance: f64,
}

#[derive(Deserialize)]
#[serde(tag = "kind", rename_all = "snake_case", deny_unknown_fields)]
enum FaultEntry {
    PanelLoss {
        at_s: f64,
        panel: String,
    },
    MagnetometerLoss {
        at_s: f64,
    },
    WheelStuck {
        at_s: f64,
        axis: Axis,
    },
    GyroBias {
        at_s: f64,
        add_deg_s: [f64; 3],
    },
    HeaterLoss {
        at_s: f64,
    },
    ThermometerLoss {
        at_s: f64,
    },
    BatteryAging {
        at_s: f64,
        capacity_loss: f64,
        resistance_rise: f64,
    },
    SolarDegradation {
        at_s: f64,
        loss: f64,
    },
    ExtraLoad {
        at_s: f64,
        watts: f64,
    },
}

#[derive(Clone, Copy, Deserialize)]
enum Axis {
    X,
    Y,
    Z,
}

impl Default for Mission {
    /// `missions/donus-sondurme.toml`; programa derleme sırasında gömülür.
    fn default() -> Self {
        Self::parse(DEFAULT).expect("gömülü görev dosyası geçerlidir")
    }
}

impl Mission {
    /// Komut satırındaki `--mission DOSYA` seçeneği; verilmezse varsayılan görev.
    pub fn from_args() -> Result<Self, MissionError> {
        let args: Vec<String> = env::args().collect();
        match args.iter().position(|a| a == "--mission") {
            None => Ok(Self::default()),
            Some(i) => match args.get(i + 1) {
                Some(path) => Self::load(Path::new(path)),
                None => Err(error("--mission bir dosya ister")),
            },
        }
    }

    pub fn load(path: &Path) -> Result<Self, MissionError> {
        fs::read_to_string(path)
            .map_err(|e| error(format!("okunamadı: {e}")))
            .and_then(|text| Self::parse(&text))
            .map_err(|e| MissionError {
                path: Some(path.to_owned()),
                ..e
            })
    }

    pub fn parse(text: &str) -> Result<Self, MissionError> {
        let file: File = toml::from_str(text).map_err(|e| error(e.to_string()))?;
        let (orbit, craft) = (&file.orbit, &file.spacecraft);
        let (sep, mag) = (&file.separation, &file.magnetometer);

        // TOML `nan` ve `inf` değerlerini kabul eder; fizik etmez.
        let numbers = [
            orbit.altitude_km,
            orbit.inclination_deg,
            orbit.raan_from_sun_deg,
            sep.rate_deg_s,
            mag.noise_nt,
            file.gyro.noise_deg_s,
            file.sun_sensor.noise_deg,
            file.gps.position_noise_m,
            file.gps.velocity_noise_m_s,
        ];
        let vectors = [
            craft.inertia_kg_m2,
            craft.residual_dipole_am2,
            craft.pressure_centre_m,
            sep.axis,
            mag.bias_nt,
            file.gyro.bias_deg_s,
        ];
        require(
            numbers
                .iter()
                .chain(vectors.iter().flatten())
                .all(|v| v.is_finite()),
            "tüm sayılar sonlu olmalı",
        )?;
        require(
            (150.0..=2_000.0).contains(&orbit.altitude_km),
            "orbit.altitude_km 150 ile 2000 arasında olmalı",
        )?;
        require(
            (0.0..=180.0).contains(&orbit.inclination_deg),
            "orbit.inclination_deg 0 ile 180 arasında olmalı",
        )?;
        // Atmosfer modelinin kurulduğu ölçüm aralığı.
        require(
            (60.0..=400.0).contains(&file.atmosphere.f107_sfu),
            "atmosphere.f107_sfu 60 ile 400 arasında olmalı",
        )?;
        require(
            (0.0..=400.0).contains(&file.atmosphere.ap),
            "atmosphere.ap 0 ile 400 arasında olmalı",
        )?;
        require(
            craft.mass_kg.is_finite() && craft.mass_kg > 0.0,
            "spacecraft.mass_kg pozitif olmalı",
        )?;
        require(
            craft
                .area_m2
                .iter()
                .chain([&craft.drag_coefficient])
                .all(|v| v.is_finite() && *v >= 0.0),
            "spacecraft.area_m2 ve drag_coefficient negatif olamaz",
        )?;
        let [a, b, c] = craft.inertia_kg_m2;
        require(
            a > 0.0 && b > 0.0 && c > 0.0 && a <= b + c && b <= a + c && c <= a + b,
            "spacecraft.inertia_kg_m2 pozitif olmalı ve hiçbiri diğer ikisinin toplamını aşmamalı",
        )?;
        let axis = Vec3::from(sep.axis);
        require(axis.norm() > 0.0, "separation.axis sıfır olamaz")?;
        require(
            [
                mag.noise_nt,
                file.gyro.noise_deg_s,
                file.sun_sensor.noise_deg,
                file.gps.position_noise_m,
                file.gps.velocity_noise_m_s,
            ]
            .iter()
            .all(|n| *n >= 0.0),
            "sensör gürültüleri (noise) negatif olamaz",
        )?;
        let wheels = &file.wheels;
        require(
            [
                wheels.inertia_kg_m2,
                wheels.max_momentum_nms,
                wheels.max_torque_nm,
            ]
            .iter()
            .all(|w| w.is_finite() && *w > 0.0),
            "wheels değerleri pozitif olmalı",
        )?;
        let power = power_system(&file)?;
        let thermal = thermal_system(&file.thermal)?;
        let station = ground_station(&file.ground_station)?;
        let radio = radio_system(&file.radio)?;
        let mismatch = mismatch(&file.mismatch)?;
        let faults = file
            .faults
            .iter()
            .map(|f| fault(f, &power.panels))
            .collect::<Result<_, _>>()?;

        Ok(Self {
            name: file.name,
            text: text.to_owned(),
            scenario: Scenario {
                seed: file.seed,
                epoch_days: days_since_j2000(&file.epoch)?,
                altitude: orbit.altitude_km * 1e3,
                inclination: orbit.inclination_deg.to_radians(),
                raan_from_sun: orbit.raan_from_sun_deg.to_radians(),
                sun: SolarActivity {
                    f107: file.atmosphere.f107_sfu,
                    ap: file.atmosphere.ap,
                },
                mass: craft.mass_kg,
                inertia: craft.inertia_kg_m2.into(),
                aerodynamics: Aerodynamics {
                    drag_coefficient: craft.drag_coefficient,
                    body_area: craft.area_m2.into(),
                    pressure_centre: craft.pressure_centre_m.into(),
                },
                initial_rate: axis.normalize() * sep.rate_deg_s.to_radians(),
                mag_noise: mag.noise_nt / 1e9,
                mag_bias: Vec3::from(mag.bias_nt) / 1e9,
                residual_dipole: craft.residual_dipole_am2.into(),
                sensors: Sensors {
                    gyro_noise: file.gyro.noise_deg_s.to_radians(),
                    gyro_bias: file.gyro.bias_deg_s.map(f64::to_radians).into(),
                    sun_noise: file.sun_sensor.noise_deg.to_radians(),
                    gps_position_noise: file.gps.position_noise_m,
                    gps_velocity_noise: file.gps.velocity_noise_m_s,
                },
                wheels: Wheels {
                    inertia: wheels.inertia_kg_m2,
                    max_momentum: wheels.max_momentum_nms,
                    max_torque: wheels.max_torque_nm,
                },
                power,
                thermal,
                station,
                radio,
                mismatch,
                faults,
            },
        })
    }
}

fn mismatch(m: &MismatchTable) -> Result<Mismatch, MissionError> {
    let within = |values: &[f64], limit: f64| values.iter().all(|v| v.abs() <= limit);
    // Aralık denetimleri NaN için de yanlıştır.
    require(
        within(
            &[m.current_offset_a, m.voltage_offset_v, m.voltage_curve_v],
            0.2,
        ),
        "mismatch içindeki akım ve gerilim farkları -0.2 ile 0.2 arasında olmalı",
    )?;
    let ratios = [
        m.current_scale,
        m.wing_heat_capacity,
        m.wing_emissivity,
        m.body_absorptivity,
        m.battery_conductance,
    ];
    require(
        within(&ratios, 0.5),
        "mismatch içindeki göreli farklar -0.5 ile 0.5 arasında olmalı",
    )?;
    require(
        (0.0..=0.1).contains(&m.cold_resistance_per_k)
            && (0.0..=1.0).contains(&m.polarization_ohm)
            && (0.0..=1e5).contains(&m.polarization_s)
            && (0.0..=1.0).contains(&m.albedo_generation),
        "mismatch: direnç artışı 0–0.1, kutuplanma 0–1 ohm ve 0–100000 s, albedo 0–1 olmalı",
    )?;
    require(
        m.polarization_ohm == 0.0 || m.polarization_s >= 1.0,
        "mismatch.polarization_s en az 1 olmalı",
    )?;
    Ok(Mismatch {
        current_offset: m.current_offset_a,
        current_scale: m.current_scale,
        voltage_offset: m.voltage_offset_v,
        curve: m.voltage_curve_v,
        cold_resistance: m.cold_resistance_per_k,
        polarization_resistance: m.polarization_ohm,
        polarization_time: m.polarization_s,
        albedo: m.albedo_generation,
        wing_heat_capacity: m.wing_heat_capacity,
        wing_emissivity: m.wing_emissivity,
        body_absorptivity: m.body_absorptivity,
        battery_conductance: m.battery_conductance,
    })
}

fn power_system(file: &File) -> Result<PowerSystem, MissionError> {
    let (solar, battery, loads) = (&file.solar, &file.battery, &file.loads);
    // `contains` NaN için yanlıştır.
    let fraction = |v: f64| (0.0..=1.0).contains(&v);
    let amount = |v: f64| (0.0..f64::INFINITY).contains(&v);
    require(
        fraction(solar.cell_efficiency) && fraction(solar.converter_efficiency),
        "solar verimleri 0 ile 1 arasında olmalı",
    )?;
    // %5/K'nin üstü hiçbir hücrede yoktur; 0 etkiyi kapatır.
    require(
        solar.cell_temperature_coefficient_per_k.abs() <= 0.05,
        "solar.cell_temperature_coefficient_per_k -0.05 ile 0.05 arasında olmalı",
    )?;
    require(
        battery.charge_minimum_c.is_finite(),
        "battery.charge_minimum_c sonlu olmalı",
    )?;
    require(
        fraction(battery.initial_soc),
        "battery.initial_soc 0 ile 1 arasında olmalı",
    )?;
    require(
        amount(battery.capacity_ah) && battery.capacity_ah > 0.0,
        "battery.capacity_ah pozitif olmalı",
    )?;
    require(
        amount(battery.resistance_ohm) && battery.resistance_ohm > 0.0,
        "battery.resistance_ohm pozitif olmalı",
    )?;
    require(
        amount(battery.voltage_noise_v) && amount(battery.current_noise_a),
        "battery gürültüleri negatif olamaz",
    )?;
    require(
        amount(loads.bus_w)
            && amount(loads.payload_w)
            && amount(loads.rod_w_per_am2)
            && amount(loads.wheel_w_at_max_speed),
        "loads değerleri negatif olamaz",
    )?;
    let panels = solar
        .panels
        .iter()
        .map(|p| {
            let normal = Vec3::from(p.normal);
            require(
                amount(p.cell_area_m2)
                    && amount(p.exposed_area_m2)
                    && p.centre_m.iter().all(|v| v.is_finite())
                    && normal.norm() > 0.0
                    && normal.norm().is_finite(),
                &format!(
                    "solar.panel \"{}\": alan, merkez veya normal geçersiz",
                    p.name
                ),
            )?;
            require(
                solar.panels.iter().filter(|q| q.name == p.name).count() == 1,
                &format!("solar.panel \"{}\": ad iki kez kullanılmış", p.name),
            )?;
            Ok(Panel {
                name: p.name.clone(),
                normal: normal.normalize(),
                cell_area: p.cell_area_m2,
                exposed_area: p.exposed_area_m2,
                centre: p.centre_m.into(),
            })
        })
        .collect::<Result<_, _>>()?;
    Ok(PowerSystem {
        panels,
        cell_efficiency: solar.cell_efficiency,
        cell_temperature_coefficient: solar.cell_temperature_coefficient_per_k,
        converter_efficiency: solar.converter_efficiency,
        capacity_ah: battery.capacity_ah,
        resistance: battery.resistance_ohm,
        charge_minimum: battery.charge_minimum_c,
        initial_soc: battery.initial_soc,
        bus_load: loads.bus_w,
        payload_load: loads.payload_w,
        rod_load: loads.rod_w_per_am2,
        wheel_load: loads.wheel_w_at_max_speed,
        voltage_noise: battery.voltage_noise_v,
        current_noise: battery.current_noise_a,
    })
}

fn ground_station(s: &Station) -> Result<GroundStation, MissionError> {
    require(
        s.latitude_deg.abs() <= 90.0 && s.longitude_deg.abs() <= 180.0,
        "ground_station.latitude_deg -90 ile 90, longitude_deg -180 ile 180 arasında olmalı",
    )?;
    require(
        (-500.0..=9_000.0).contains(&s.altitude_m),
        "ground_station.altitude_m -500 ile 9000 arasında olmalı",
    )?;
    require(
        (0.0..90.0).contains(&s.minimum_elevation_deg),
        "ground_station.minimum_elevation_deg 0 ile 90 arasında olmalı",
    )?;
    Ok(GroundStation {
        name: s.name.clone(),
        latitude: s.latitude_deg.to_radians(),
        longitude: s.longitude_deg.to_radians(),
        altitude: s.altitude_m,
        minimum_elevation: s.minimum_elevation_deg.to_radians(),
    })
}

fn radio_system(r: &RadioTable) -> Result<RadioSystem, MissionError> {
    let channel = |c: &ChannelTable| {
        require(
            c.frequency_mhz > 0.0 && c.frequency_mhz.is_finite(),
            "radio frequency_mhz pozitif olmalı",
        )?;
        // Durum telemetrisi saniyede yaklaşık 1.000 bittir.
        require(
            (100.0..=1e9).contains(&c.bit_rate),
            "radio bit_rate 100 ile 1e9 arasında olmalı",
        )?;
        require(
            [c.eirp_dbw, c.gain_to_temperature_db_k, c.losses_db]
                .iter()
                .all(|v| v.abs() <= 200.0),
            "radio eirp_dbw, gain_to_temperature_db_k ve losses_db -200 ile 200 arasında olmalı",
        )?;
        Ok(Channel {
            frequency: c.frequency_mhz * 1e6,
            transmit_power: c.eirp_dbw,
            receiver_quality: c.gain_to_temperature_db_k,
            losses: c.losses_db,
            bit_rate: c.bit_rate,
        })
    };
    Ok(RadioSystem {
        downlink: channel(&r.downlink)?,
        uplink: channel(&r.uplink)?,
        framing_bytes: r.framing_bytes,
    })
}

fn thermal_system(t: &Thermal) -> Result<ThermalSystem, MissionError> {
    require(
        [
            t.body_absorptivity,
            t.body_emissivity,
            t.wing_absorptivity,
            t.wing_emissivity,
        ]
        .iter()
        .all(|v| (0.0..=1.0).contains(v)),
        "thermal soğurma ve yaymaları (absorptivity, emissivity) 0 ile 1 arasında olmalı",
    )?;
    // Daha küçük sığada sıcaklık, 0,1 s'lik adımın izleyemeyeceği kadar hızlı değişir.
    require(
        [
            t.body_heat_capacity_j_k,
            t.wing_heat_capacity_j_m2_k,
            t.battery_heat_capacity_j_k,
        ]
        .iter()
        .all(|v| (10.0..f64::INFINITY).contains(v)),
        "thermal ısı sığaları (heat_capacity) en az 10 olmalı",
    )?;
    require(
        [
            t.noise_c,
            t.wing_conductance_w_k,
            t.battery_conductance_w_k,
            t.heater_w,
        ]
        .iter()
        .all(|v| (0.0..=100.0).contains(v)),
        "thermal gürültü, iletim ve ısıtıcı değerleri 0 ile 100 arasında olmalı",
    )?;
    require(
        (-100.0..=100.0).contains(&t.initial_c),
        "thermal.initial_c -100 ile 100 arasında olmalı",
    )?;
    Ok(ThermalSystem {
        body_heat_capacity: t.body_heat_capacity_j_k,
        body_absorptivity: t.body_absorptivity,
        body_emissivity: t.body_emissivity,
        wing_heat_capacity: t.wing_heat_capacity_j_m2_k,
        wing_absorptivity: t.wing_absorptivity,
        wing_emissivity: t.wing_emissivity,
        wing_conductance: t.wing_conductance_w_k,
        battery_heat_capacity: t.battery_heat_capacity_j_k,
        battery_conductance: t.battery_conductance_w_k,
        heater_power: t.heater_w,
        initial: t.initial_c,
        noise: t.noise_c,
    })
}

fn fault(entry: &FaultEntry, panels: &[Panel]) -> Result<Fault, MissionError> {
    let (at, kind) = match entry {
        FaultEntry::PanelLoss { at_s, panel } => {
            let index = panels.iter().position(|p| p.name == *panel);
            let index = index.ok_or_else(|| error(format!("fault: \"{panel}\" adlı panel yok")))?;
            (*at_s, FaultKind::PanelLoss(index))
        }
        FaultEntry::MagnetometerLoss { at_s } => (*at_s, FaultKind::MagnetometerLoss),
        FaultEntry::HeaterLoss { at_s } => (*at_s, FaultKind::HeaterLoss),
        FaultEntry::ThermometerLoss { at_s } => (*at_s, FaultKind::ThermometerLoss),
        FaultEntry::WheelStuck { at_s, axis } => (*at_s, FaultKind::WheelStuck(*axis as usize)),
        FaultEntry::GyroBias { at_s, add_deg_s } => {
            require(
                add_deg_s.iter().all(|v| v.is_finite()),
                "fault.add_deg_s sonlu olmalı",
            )?;
            let bias = Vec3::from(add_deg_s.map(f64::to_radians));
            (*at_s, FaultKind::GyroBias(bias))
        }
        FaultEntry::BatteryAging {
            at_s,
            capacity_loss,
            resistance_rise,
        } => {
            require(
                (0.0..1.0).contains(capacity_loss) && (0.0..=10.0).contains(resistance_rise),
                "fault.capacity_loss 0 ile 1, resistance_rise 0 ile 10 arasında olmalı",
            )?;
            let kind = FaultKind::BatteryAging {
                capacity_loss: *capacity_loss,
                resistance_rise: *resistance_rise,
            };
            (*at_s, kind)
        }
        FaultEntry::SolarDegradation { at_s, loss } => {
            require(
                (0.0..=1.0).contains(loss),
                "fault.loss 0 ile 1 arasında olmalı",
            )?;
            (*at_s, FaultKind::SolarDegradation(*loss))
        }
        FaultEntry::ExtraLoad { at_s, watts } => {
            require(
                (0.0..=100.0).contains(watts),
                "fault.watts 0 ile 100 arasında olmalı",
            )?;
            (*at_s, FaultKind::ExtraLoad(*watts))
        }
    };
    require(
        (0.0..f64::INFINITY).contains(&at),
        "fault.at_s negatif olamaz",
    )?;
    Ok(Fault { at, kind })
}

fn error(reason: impl Into<String>) -> MissionError {
    MissionError {
        path: None,
        reason: reason.into(),
    }
}

fn require(ok: bool, reason: &str) -> Result<(), MissionError> {
    if ok { Ok(()) } else { Err(error(reason)) }
}

/// J2000 = 2000-01-01 12:00.
fn days_since_j2000(epoch: &Datetime) -> Result<f64, MissionError> {
    let (Some(date), Some(time), Some(offset)) = (epoch.date, epoch.time, epoch.offset) else {
        return Err(error(
            "epoch tarih, saat ve dilim içermeli, örneğin 2026-12-28T12:00:00Z",
        ));
    };
    let offset_minutes = match offset {
        Offset::Z => 0,
        Offset::Custom { minutes } => minutes,
    };
    // Yıl marttan başlatılınca artık gün yılın sonuna düşer (Gregoryen takvim).
    let (y, m) = match i64::from(date.month) {
        m @ 1..=2 => (i64::from(date.year) - 1, m + 9),
        m => (i64::from(date.year), m - 3),
    };
    let day = 365 * y + y / 4 - y / 100 + y / 400 + (153 * m + 2) / 5 + i64::from(date.day);
    const J2000_DAY: i64 = 730_426;
    let seconds = f64::from(time.hour) * 3600.0
        + f64::from(time.minute) * 60.0
        + f64::from(time.second.unwrap_or(0))
        + f64::from(time.nanosecond.unwrap_or(0)) / 1e9
        - f64::from(offset_minutes) * 60.0;
    Ok((day - J2000_DAY) as f64 + (seconds - 43_200.0) / 86_400.0)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn with(from: &str, to: &str) -> Result<Mission, MissionError> {
        assert_eq!(DEFAULT.matches(from).count(), 1, "{from}");
        Mission::parse(&DEFAULT.replace(from, to))
    }

    fn epoch(text: &str) -> f64 {
        with("2026-12-28T12:00:00Z", text)
            .unwrap()
            .scenario
            .epoch_days
    }

    /// Fizik testleri `Scenario::default()` kullanır; ikisi aynı uydu olmalı.
    #[test]
    fn default_mission_is_exactly_the_default_scenario() {
        assert_eq!(Mission::default().scenario, Scenario::default());
    }

    #[test]
    fn every_mission_in_the_repository_loads() {
        let dir = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../missions");
        let mut count = 0;
        for entry in fs::read_dir(dir).unwrap() {
            Mission::load(&entry.unwrap().path()).unwrap();
            count += 1;
        }
        assert!(count > 0);
    }

    #[test]
    fn epoch_counts_days_from_j2000() {
        assert_eq!(epoch("2000-01-01T12:00:00Z"), 0.0);
        assert_eq!(epoch("2000-02-29T12:00:00Z"), 59.0);
        assert_eq!(epoch("2000-03-01T12:00:00Z"), 60.0);
        assert_eq!(epoch("2001-01-01T00:00:00Z"), 365.5);
        // Unix saatinin başı.
        assert_eq!(epoch("1970-01-01T00:00:00Z"), -10_957.5);
        assert_eq!(epoch("2026-12-28T15:00:00+03:00"), 9_858.0);
    }

    #[test]
    fn mistakes_are_reported_with_the_field_name() {
        for (from, to, expected) in [
            ("altitude_km = 500.0", "altitude_km = 50.0", "altitude_km"),
            ("altitude_km = 500.0", "altitude = 500.0", "altitude"),
            ("seed = 1\n", "", "seed"),
            ("noise_nt = 100.0", "noise_nt = nan", "sonlu"),
            (
                "[0.036, 0.036, 0.0067]",
                "[0.036, 0.036, 0.1]",
                "inertia_kg_m2",
            ),
            ("[0.6, -0.65, 0.4663]", "[0.0, 0.0, 0.0]", "axis"),
            ("2026-12-28T12:00:00Z", "2026-12-28", "epoch"),
            ("initial_soc = 0.8", "initial_soc = 80.0", "initial_soc"),
            ("name = \"-X kanat\"", "name = \"+X kanat\"", "iki kez"),
            (
                "[loads]",
                "[[fault]]\nat_s = 1.0\nkind = \"panel_loss\"\npanel = \"yok\"\n[loads]",
                "adlı panel yok",
            ),
            (
                "[loads]",
                "[[fault]]\nat_s = 1.0\nkind = \"wheel_stuck\"\naxis = \"W\"\n[loads]",
                "`W`",
            ),
            ("max_torque_nm = 0.001", "max_torque_nm = 0.0", "wheels"),
            ("mass_kg = 4.0", "mass_kg = 0.0", "mass_kg"),
            ("f107_sfu = 150.0", "f107_sfu = 15.0", "f107_sfu"),
            (
                "body_emissivity = 0.7",
                "body_emissivity = 7.0",
                "emissivity",
            ),
            ("heater_w = 1.5", "heater_w = nan", "ısıtıcı"),
            ("latitude_deg = 39.9", "latitude_deg = 399.0", "latitude"),
            ("bit_rate = 1200.0", "bit_rate = 0.0", "bit_rate"),
        ] {
            let message = with(from, to).unwrap_err().to_string();
            assert!(message.contains(expected), "{to}: {message}");
        }
    }
}
