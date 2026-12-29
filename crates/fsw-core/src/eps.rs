//! `EPS`, 1 Hz: batarya doluluğu kestirimi, yük atma ve batarya ısıtıcısı.

use twin_protocol::{Fault, Mode};

use crate::Config;

/// Batarya ölçümünün arıza sayılması ve arızanın kalkması için art arda çalışma sayısı (1 Hz).
const INVALID_LIMIT: u32 = 5;
const CLEAR_AFTER: u32 = 10;
const FILTER: f64 = 0.1;
/// Görevin periyodu, s.
const PERIOD: f64 = 1.0;

#[derive(Clone, Copy, Debug)]
pub struct EpsInput {
    pub battery_v: f32,
    /// Şarjda pozitif.
    pub battery_a: f32,
    /// Batarya ve gövde sıcaklığı, °C.
    pub battery_c: f32,
    pub body_c: f32,
    pub mode: Mode,
    /// ADCS'nin kestirdiği yönelme sapması, rad.
    pub pointing_error: Option<f64>,
}

#[derive(Clone, Copy, Debug)]
pub struct EpsOutput {
    /// Kestirilen doluluk, 0–1.
    pub soc: f64,
    pub payload_on: bool,
    pub heater_on: bool,
    /// Batarya donmak üzere: faydalı yük ısısı için çalışmalı.
    pub warm_up: bool,
    /// Ölçülen gerilim (V), akım (A) ve açılıştan beri giren net yük (Ah).
    pub battery_v: f32,
    pub battery_a: f32,
    pub charge_ah: f64,
    /// Süzülmüş batarya sıcaklığı, °C; termometre bozuksa yoktur.
    pub battery_c: Option<f64>,
    /// Yükler atıldı: paneller Güneş'e dönmeli.
    pub charge: bool,
    pub fault: Option<Fault>,
    pub runs: u32,
}

#[derive(Clone)]
pub struct Eps {
    cfg: Config,
    /// Süzülmüş doluluk; ilk geçerli ölçümle başlatılır.
    soc: Option<f64>,
    charge_ah: f64,
    shed: bool,
    critical: bool,
    sensor_lost: bool,
    /// Batarya ve gövde sıcaklığının süzülmüş ölçümleri.
    battery: Thermometer,
    body: Thermometer,
    heater: bool,
    warm_up: bool,
    out_of_range: bool,
    invalid: u32,
    valid: u32,
    runs: u32,
}

impl Eps {
    pub fn new(cfg: Config) -> Self {
        Self {
            cfg,
            soc: None,
            charge_ah: 0.0,
            shed: false,
            critical: false,
            sensor_lost: false,
            battery: Thermometer::default(),
            body: Thermometer::default(),
            heater: false,
            warm_up: false,
            out_of_range: false,
            invalid: 0,
            valid: 0,
            runs: 0,
        }
    }

    pub fn run(&mut self, input: &EpsInput) -> EpsOutput {
        let c = self.cfg;
        self.runs = self.runs.wrapping_add(1);
        let (volts, amps) = (f64::from(input.battery_v), f64::from(input.battery_a));
        // Aralık denetimi NaN için de yanlıştır. Üst sınır yaşlanmış bataryaya da yer bırakır: iç
        // direnci artınca şarjda gerilim 9 V'u aşar.
        if (4.0..=10.0).contains(&volts) && amps.abs() <= 20.0 {
            (self.valid, self.invalid) = (self.valid.saturating_add(1), 0);
            self.charge_ah += amps * PERIOD / 3_600.0;
            // Akımın iç dirençte düşürdüğü gerilim çıkarılınca yüksüz gerilim kalır.
            let raw = soc_from_voltage(volts - c.battery_resistance * amps);
            let previous = self.soc.unwrap_or(raw);
            let soc = previous + FILTER * (raw - previous);
            self.soc = Some(soc);
            self.shed = hysteresis(self.shed, soc, c.shed_soc, c.restore_soc);
            self.critical = hysteresis(self.critical, soc, c.critical_soc, c.recover_soc);
        } else {
            (self.valid, self.invalid) = (0, self.invalid.saturating_add(1));
        }
        self.sensor_lost = if self.sensor_lost {
            self.valid < CLEAR_AFTER
        } else {
            self.invalid >= INVALID_LIMIT
        };
        let battery_c = self.control_temperature(input);
        let fault = if self.sensor_lost {
            Some(Fault::BatterySensor)
        } else if self.critical {
            Some(Fault::LowBattery)
        } else if self.out_of_range {
            Some(Fault::BatteryTemperature)
        } else {
            None
        };
        EpsOutput {
            soc: self.soc.unwrap_or(0.0),
            battery_v: input.battery_v,
            battery_a: input.battery_a,
            charge_ah: self.charge_ah,
            // Faydalı yük yalnızca kamera Dünya'ya bakarken ve batarya ölçülebiliyorken çalışır.
            payload_on: input.mode == Mode::Nadir
                && input.pointing_error.is_some_and(|e| e < c.pointing_limit)
                && !self.shed
                && self.invalid == 0,
            heater_on: self.heater,
            // Donmuş batarya dolmaz; boşalmakta olan ise bu yükü kaldıramaz.
            warm_up: self.warm_up && !self.shed && self.invalid == 0,
            battery_c,
            charge: self.shed,
            fault,
            runs: self.runs,
        }
    }

    /// Isıtıcıyı ve sıcaklık sınırını yönetir; batarya sıcaklığını döner.
    fn control_temperature(&mut self, input: &EpsInput) -> Option<f64> {
        let c = self.cfg;
        let battery = self.battery.update(input.battery_c);
        // Batarya yavaşça gövdenin sıcaklığına gider; termometresi susarsa ısıtıcı ona bakar.
        self.heater = match battery.or(self.body.update(input.body_c)) {
            Some(celsius) => hysteresis(self.heater, celsius, c.heater_on_c, c.heater_off_c),
            // Kör ısıtma bataryayı bozabilir.
            None => false,
        };
        self.warm_up = battery
            .is_some_and(|celsius| hysteresis(self.warm_up, celsius, c.warm_up_c, c.heater_on_c));
        // Yalnızca bataryanın kendi ölçümü arıza sayılır.
        self.out_of_range = battery.is_some_and(|celsius| {
            let margin = if self.out_of_range {
                c.temperature_margin
            } else {
                0.0
            };
            let allowed = c.battery_min_c + margin..=c.battery_max_c - margin;
            !allowed.contains(&celsius)
        });
        battery
    }
}

/// Süzülmüş sıcaklık. Art arda [`INVALID_LIMIT`] geçersiz ölçümde değer düşer.
#[derive(Default, Clone)]
struct Thermometer {
    celsius: Option<f64>,
    invalid: u32,
}

impl Thermometer {
    fn update(&mut self, measured: f32) -> Option<f64> {
        let raw = f64::from(measured);
        // Aralık denetimi NaN için de yanlıştır.
        if (-60.0..=100.0).contains(&raw) {
            self.invalid = 0;
            let previous = self.celsius.unwrap_or(raw);
            self.celsius = Some(previous + FILTER * (raw - previous));
        } else {
            self.invalid = self.invalid.saturating_add(1);
            if self.invalid >= INVALID_LIMIT {
                self.celsius = None;
            }
        }
        self.celsius
    }
}

/// `low` altında devreye girer, `high` üstünde çıkar.
fn hysteresis(active: bool, value: f64, low: f64, high: f64) -> bool {
    if active { value < high } else { value < low }
}

/// Batarya veri sayfasındaki yüksüz gerilim eğrisinin tersi (2S lityum iyon).
fn soc_from_voltage(volts: f64) -> f64 {
    const CELL: [(f64, f64); 8] = [
        (0.0, 3.00),
        (0.05, 3.30),
        (0.1, 3.45),
        (0.2, 3.58),
        (0.4, 3.70),
        (0.6, 3.85),
        (0.8, 4.00),
        (1.0, 4.18),
    ];
    let v = volts / 2.0;
    if v <= CELL[0].1 {
        return 0.0;
    }
    for pair in CELL.windows(2) {
        let ((s0, v0), (s1, v1)) = (pair[0], pair[1]);
        if v <= v1 {
            return s0 + (s1 - s0) * (v - v0) / (v1 - v0);
        }
    }
    1.0
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Yüksüz gerilimden ölçüm üretir ve süzgeç oturana dek çalıştırır.
    fn settle(eps: &mut Eps, volts: f32, mode: Mode) -> EpsOutput {
        let input = EpsInput {
            battery_v: volts,
            battery_a: 0.0,
            battery_c: 20.0,
            body_c: 20.0,
            mode,
            pointing_error: Some(0.01),
        };
        (0..100).map(|_| eps.run(&input)).last().unwrap()
    }

    #[test]
    fn soc_accounts_for_the_voltage_drop() {
        for current in [-1.0, 0.0, 4.0] {
            let mut eps = Eps::new(Config::default());
            let out = eps.run(&EpsInput {
                battery_v: 7.7 + 0.1 * current,
                battery_a: current,
                battery_c: 20.0,
                body_c: 20.0,
                mode: Mode::Nadir,
                pointing_error: None,
            });
            assert!((out.soc - 0.6).abs() < 1e-6, "{}", out.soc);
        }
        assert_eq!(soc_from_voltage(5.0), 0.0);
        assert_eq!(soc_from_voltage(9.0), 1.0);
    }

    #[test]
    fn charge_is_counted_and_survives_bad_measurements() {
        let mut eps = Eps::new(Config::default());
        let mut run = |battery_a, seconds| {
            let input = EpsInput {
                battery_v: 8.0,
                battery_a,
                battery_c: 20.0,
                body_c: 20.0,
                mode: Mode::Nadir,
                pointing_error: None,
            };
            let runs = (0..seconds).map(|_| eps.run(&input).charge_ah);
            runs.last().unwrap()
        };
        assert!((run(2.0, 1_800) - 1.0).abs() < 1e-9);
        assert!((run(f32::NAN, 60) - 1.0).abs() < 1e-9);
        assert!((run(-0.5, 3_600) - 0.5).abs() < 1e-9);
    }

    #[test]
    fn loads_are_shed_in_order_and_restored_with_hysteresis() {
        let mut eps = Eps::new(Config::default());
        let mut at = |volts| {
            let out = settle(&mut eps, volts, Mode::Nadir);
            assert_ne!(out.payload_on, out.charge);
            (out.payload_on, out.fault)
        };
        assert_eq!(at(8.0), (true, None)); // %80
        assert_eq!(at(7.475), (false, None)); // %45
        assert_eq!(at(7.7), (false, None)); // %60: henüz geri açılmaz
        assert_eq!(at(7.85), (true, None)); // %70
        assert_eq!(at(7.16), (false, Some(Fault::LowBattery))); // %20
        assert_eq!(at(7.34), (false, Some(Fault::LowBattery))); // %35: arıza sürer
        assert_eq!(at(7.475), (false, None)); // %45
    }

    #[test]
    fn payload_stays_off_until_the_camera_points_at_the_earth() {
        let mut eps = Eps::new(Config::default());
        for mode in [Mode::Boot, Mode::Detumble, Mode::Sun, Mode::Safe] {
            assert!(!settle(&mut eps, 8.0, mode).payload_on);
        }
        for (pointing_error, on) in [(None, false), (Some(0.2), false), (Some(0.05), true)] {
            let input = EpsInput {
                battery_v: 8.0,
                battery_a: 0.0,
                battery_c: 20.0,
                body_c: 20.0,
                mode: Mode::Nadir,
                pointing_error,
            };
            assert_eq!(eps.run(&input).payload_on, on);
        }
    }

    #[test]
    fn missing_battery_measurement_is_a_fault_until_it_returns() {
        let mut eps = Eps::new(Config::default());
        let soc = settle(&mut eps, 8.0, Mode::Nadir).soc;
        for bad in [f32::NAN, 0.0, 12.0] {
            let input = EpsInput {
                battery_v: bad,
                battery_a: 0.0,
                battery_c: 20.0,
                body_c: 20.0,
                mode: Mode::Nadir,
                pointing_error: Some(0.0),
            };
            let outputs: [EpsOutput; 5] = core::array::from_fn(|_| eps.run(&input));
            assert!(outputs.iter().all(|o| !o.payload_on && o.soc == soc));
            assert_eq!(outputs[3].fault, None);
            assert_eq!(outputs[4].fault, Some(Fault::BatterySensor));
            assert_eq!(settle(&mut eps, 8.0, Mode::Nadir).fault, None);
        }
    }

    /// Verilen sıcaklıklarda süzgeç oturana dek çalıştırır.
    fn at(eps: &mut Eps, battery_c: f32, body_c: f32) -> EpsOutput {
        let input = EpsInput {
            battery_v: 8.0,
            battery_a: 0.0,
            battery_c,
            body_c,
            mode: Mode::Nadir,
            pointing_error: Some(0.01),
        };
        (0..100).map(|_| eps.run(&input)).last().unwrap()
    }

    #[test]
    fn heater_follows_the_battery_with_hysteresis() {
        let mut eps = Eps::new(Config::default());
        for (celsius, on) in [
            (20.0, false),
            (6.0, false),
            (4.0, true),
            (7.0, true),
            (9.0, false),
        ] {
            assert_eq!(at(&mut eps, celsius, -30.0).heater_on, on, "{celsius}");
        }
    }

    #[test]
    fn payload_heats_a_freezing_battery_unless_it_is_nearly_empty() {
        let mut eps = Eps::new(Config::default());
        for (celsius, on) in [(4.0, false), (1.0, true), (4.0, true), (6.0, false)] {
            assert_eq!(at(&mut eps, celsius, -30.0).warm_up, on, "{celsius}");
        }
        at(&mut eps, -5.0, -30.0);
        let empty = EpsInput {
            battery_v: 7.4,
            battery_a: 0.0,
            battery_c: -5.0,
            body_c: -30.0,
            mode: Mode::Safe,
            pointing_error: None,
        };
        let out = (0..100).map(|_| eps.run(&empty)).last().unwrap();
        assert!(!out.warm_up && out.heater_on);
    }

    #[test]
    fn a_silent_thermometer_leaves_the_heater_to_the_body_temperature() {
        let mut eps = Eps::new(Config::default());
        at(&mut eps, 20.0, 20.0);
        for (body_c, on) in [(20.0, false), (-5.0, true), (f32::NAN, false)] {
            let out = at(&mut eps, f32::NAN, body_c);
            assert_eq!((out.heater_on, out.battery_c), (on, None), "{body_c}");
            // Soğuk gövde bataryanın donduğunu kanıtlamaz.
            assert_eq!(out.fault, None);
        }
    }

    #[test]
    fn a_battery_outside_its_range_is_a_fault_until_it_is_well_inside() {
        let mut eps = Eps::new(Config::default());
        let fault = Some(Fault::BatteryTemperature);
        for (celsius, expected) in [
            (1.0, None),
            (-1.0, fault),
            (1.0, fault),
            (4.0, None),
            (46.0, fault),
            (43.0, fault),
            (40.0, None),
        ] {
            assert_eq!(at(&mut eps, celsius, 20.0).fault, expected, "{celsius}");
        }
    }
}
