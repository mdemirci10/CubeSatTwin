//! Görev dosyaları kapalı çevrimde, süreç içi uçuş yazılımıyla: yönelme, güç ve arızalar.

use std::path::Path;

use sim_core::{Fault as Injected, FaultKind, Scenario, Vec3};
use twin_runner::{Backend, Fault, Mission, Mode, Sample, Twin};

const HOUR: usize = 3_600;

fn mission(file: &str) -> Scenario {
    let dir = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../missions");
    Mission::load(&dir.join(file)).unwrap().scenario
}

/// Görevi yürütür ve her saniyeden bir örnek döner.
fn run(scenario: Scenario, seconds: usize) -> Vec<Sample> {
    let mut twin = Twin::new(scenario, Backend::Host.connect().unwrap());
    (0..seconds * 10)
        .map(|_| twin.step().unwrap())
        .step_by(10)
        .collect()
}

fn fault(s: &Sample) -> Option<Fault> {
    s.housekeeping.unwrap().fault
}

fn largest(samples: &[Sample], value: impl Fn(&Sample) -> Option<f64>) -> f64 {
    samples.iter().filter_map(value).fold(0.0, f64::max)
}

fn lowest_soc(samples: &[Sample]) -> f64 {
    let soc = samples.iter().map(|s| s.state.power.soc);
    soc.fold(1.0, f64::min)
}

/// Bataryanın gördüğü en düşük ve en yüksek sıcaklık, °C.
fn battery_range(samples: &[Sample]) -> (f64, f64) {
    let celsius = samples.iter().map(|s| s.state.thermal.battery);
    celsius.fold((f64::MAX, f64::MIN), |(low, high), c| {
        (low.min(c), high.max(c))
    })
}

/// `f`'yi her girdi için ayrı iş parçacığında çalıştırır.
fn each<T: Send>(items: impl IntoIterator<Item = T>, f: impl Fn(T) + Sync) {
    std::thread::scope(|scope| {
        for item in items {
            let f = &f;
            scope.spawn(move || f(item));
        }
    });
}

#[test]
fn nominal_mission_points_at_the_earth_and_keeps_its_power_budget() {
    each(1..=4, |seed| {
        let scenario = Scenario {
            seed,
            ..Scenario::default()
        };
        let samples = run(scenario, 40 * HOUR);
        assert!(samples.iter().all(|s| fault(s).is_none()));
        let soc = lowest_soc(&samples);
        // İlk saat dönüş söndürme ve ilk yönelmedir.
        let later = &samples[HOUR..];
        assert!(
            later
                .iter()
                .all(|s| s.fsw.mode == Mode::Nadir && s.fsw.payload_on)
        );
        let pointing = largest(later, |s| s.pointing_error).to_degrees();
        let attitude = largest(later, |s| s.attitude_error).to_degrees();
        let wheel = largest(later, |s| Some(s.state.wheel_momentum.amax())) / 0.01;
        let soc_error = largest(later, |s| {
            let estimate = f64::from(s.housekeeping.unwrap().battery_soc);
            Some((estimate - s.state.power.soc).abs())
        });
        println!(
            "tohum {seed}: yönelme en çok {pointing:.2}°, kestirim {attitude:.2}°, teker %{:.1}, \
             doluluk en az %{:.0}, doluluk kestirimi %{:.1}",
            wheel * 100.0,
            soc * 100.0,
            soc_error * 100.0
        );
        // Kestirim, alanın zayıf olduğu ve Güneş'e yakın yön aldığı yerde bozulur; hata çoğunlukla
        // yönelinen eksenin çevresindedir.
        assert!(pointing < 1.0 && attitude < 1.5);
        assert!(wheel < 0.1, "tork çubukları tekerleri boşaltamıyor");
        assert!(soc > 0.70 && soc_error < 0.08);
        let (coldest, warmest) = battery_range(&samples);
        println!("tohum {seed}: batarya {coldest:.1}..{warmest:.1} °C");
        assert!(coldest > 3.0 && warmest < 40.0);
    });
}

/// Güneş tam tepeden geçerken paneller için tek doğru yön kalmaz; kamera yine de kaymamalı.
#[test]
fn camera_stays_on_the_earth_for_other_orbits() {
    let deg = f64::to_radians;
    let orbits = [
        ("ISS", 415e3, 51.6, -22.5),
        ("öğle", 500e3, 23.0, 0.0),
        ("şafak", 500e3, 97.4, 90.0),
    ];
    each(orbits, |(name, altitude, inclination, raan)| {
        let scenario = Scenario {
            altitude,
            inclination: deg(inclination),
            raan_from_sun: deg(raan),
            ..Scenario::default()
        };
        let samples = run(scenario, 24 * HOUR);
        let later = &samples[4 * HOUR..];
        let worst = largest(later, |s| s.pointing_error).to_degrees();
        println!("{name}: yönelme en çok {worst:.2}°");
        assert!(later.iter().all(|s| s.fsw.mode == Mode::Nadir));
        assert!(worst < 2.0, "{name}: {worst:.2}°");
        let (coldest, warmest) = battery_range(&samples);
        println!("{name}: batarya {coldest:.1}..{warmest:.1} °C");
        assert!(coldest > 3.0 && warmest < 40.0, "{name}");
    });
}

/// Yönelim arızaları, yörüngenin farklı yerlerinde. Güvenli modda uydu Güneş'e dönebilmeli:
/// yalnızca sönümleme yapıldığında alana kilitlenip bataryası boşalabiliyordu.
#[test]
fn attitude_faults_end_in_a_power_positive_safe_mode() {
    let gyro = |x: f64, y: f64, z: f64| FaultKind::GyroBias(Vec3::new(x, y, z) * 1f64.to_radians());
    let faults = [
        (gyro(0.0, 0.5, 0.0), Fault::Gyro, 30),
        (gyro(-0.3, 0.0, 0.0), Fault::Gyro, 30),
        (gyro(0.0, 0.0, 2.0), Fault::Gyro, 30),
        // Küçük arızalar ancak etkileri birikince görünür.
        (gyro(0.1, 0.0, 0.0), Fault::Gyro, 120),
        (gyro(0.0, 0.0, 0.1), Fault::Gyro, 120),
        (FaultKind::WheelStuck(0), Fault::Wheel, 1_800),
        (FaultKind::WheelStuck(1), Fault::Wheel, 1_800),
        (FaultKind::WheelStuck(2), Fault::Wheel, 1_800),
        (FaultKind::MagnetometerLoss, Fault::Magnetometer, 3),
    ];
    each(faults, |(kind, expected, limit)| {
        for start in [4 * HOUR, 4 * HOUR + 1_900, 4 * HOUR + 3_800] {
            let scenario = Scenario {
                faults: vec![Injected {
                    at: start as f64,
                    kind,
                }],
                ..Scenario::default()
            };
            let samples = run(scenario, start + 16 * HOUR);
            let (before, after) = samples.split_at(start);
            assert!(before.iter().all(|s| fault(s).is_none()));
            let found = after.iter().position(|s| s.fsw.mode == Mode::Safe);
            let found = found.unwrap_or_else(|| panic!("{kind:?}: fark edilmedi"));
            let astray = largest(&after[..found], |s| s.pointing_error).to_degrees();
            let safe = &after[found..];
            let mean = safe.iter().map(|s| s.state.power.generation).sum::<f64>();
            let mean = mean / safe.len() as f64;
            println!(
                "{expected:?} {start}. s: {found} s'de bulundu, o ana dek {astray:.1}°, \
                 güvenli modda {mean:.1} W, doluluk en az %{:.0}",
                lowest_soc(safe) * 100.0
            );
            assert!(found <= limit, "{kind:?}: {found} s sürdü");
            assert!(astray < 10.0, "{kind:?}: {astray:.1}° saptı");
            assert!(
                safe.iter()
                    .all(|s| s.fsw.mode == Mode::Safe && !s.fsw.payload_on)
            );
            assert_eq!(fault(safe.last().unwrap()), Some(expected));
            // Güvenli modun yükü yaklaşık 3 W.
            assert!(mean > 10.0, "{kind:?}: ortalama üretim {mean:.1} W");
            assert!(lowest_soc(safe) > 0.70);
        }
    });
}

#[test]
fn every_attitude_fault_mission_ends_in_safe_mode() {
    let missions = [
        ("manyetometre-kaybi.toml", Fault::Magnetometer),
        ("teker-takilmasi.toml", Fault::Wheel),
        ("jiroskop-sapmasi.toml", Fault::Gyro),
    ];
    each(missions, |(file, expected)| {
        let samples = run(mission(file), 12 * HOUR);
        let last = samples.last().unwrap();
        assert_eq!((last.fsw.mode, fault(last)), (Mode::Safe, Some(expected)));
        assert!(lowest_soc(&samples) > 0.70, "{file}");
    });
}

/// Kanatlar koparsa kalan panel faydalı yüke yetmez ama temel yüke yeter: uydu Güneş'e
/// dönüp dolar, sonra göreve döner. Güvenli mod gerekmez. Artan gücün çoğu, kanatlarla birlikte
/// ısısını da yitiren uydunun batarya ısıtıcısına gider.
#[test]
fn losing_the_wings_alternates_between_charging_and_the_mission() {
    let samples = run(mission("kanat-kaybi.toml"), 48 * HOUR);
    assert!(samples.iter().all(|s| fault(s).is_none()));
    let soc = lowest_soc(&samples);
    let later = &samples[12 * HOUR..];
    let on = later.iter().filter(|s| s.fsw.payload_on).count() as f64 / later.len() as f64;
    let charging = later.iter().filter(|s| s.fsw.mode == Mode::Sun).count();
    println!(
        "kanatsız: doluluk en az %{:.0}, faydalı yük %{:.0}",
        soc * 100.0,
        on * 100.0
    );
    assert!(soc > 0.35, "{soc:.2}");
    assert!(charging > HOUR && on > 0.08);
    assert!(battery_range(&samples).0 > 0.0);
}

/// Tek kanat kalınca sürükleme dengesizleşir ve uyduyu sürekli döndürmeye çalışır.
#[test]
fn a_single_wing_does_not_disturb_pointing() {
    let scenario = Scenario {
        faults: vec![Injected {
            at: 2.0 * HOUR as f64,
            kind: FaultKind::PanelLoss(0),
        }],
        ..Scenario::default()
    };
    let samples = run(scenario, 24 * HOUR);
    let later = &samples[2 * HOUR..];
    let worst = largest(later, |s| s.pointing_error).to_degrees();
    let wheel = largest(later, |s| Some(s.state.wheel_momentum.amax())) / 0.01;
    println!(
        "tek kanat: yönelme en çok {worst:.2}°, teker %{:.1}, doluluk en az %{:.0}",
        wheel * 100.0,
        lowest_soc(later) * 100.0
    );
    assert!(later.iter().all(|s| s.fsw.mode == Mode::Nadir));
    assert!(worst < 1.0 && wheel < 0.1);
}

/// Batarya kritik düzeydeyken güvenli moda geçilir, dolunca görev kendiliğinden başlar.
#[test]
fn a_critical_battery_recovers_through_safe_mode() {
    let mut scenario = Scenario::default();
    scenario.power.initial_soc = 0.2;
    let samples = run(scenario, 12 * HOUR);
    let safe = |s: &&Sample| s.fsw.mode == Mode::Safe && fault(s) == Some(Fault::LowBattery);
    assert!(samples.iter().filter(safe).count() > 60);
    assert_eq!(samples.last().unwrap().fsw.mode, Mode::Nadir);
    assert!(lowest_soc(&samples) > 0.1);
}

/// Isıtıcı bozulunca faydalı yükün ısısı bataryayı donma sınırında tutar; sınır aşılırsa
/// güvenli moda geçilir, ısınınca göreve dönülür. Batarya hiçbir zaman boşalmaz.
#[test]
fn a_failed_heater_is_replaced_by_the_payload() {
    let samples = run(mission("isitici-kaybi.toml"), 48 * HOUR);
    let expected = [None, Some(Fault::BatteryTemperature)];
    assert!(samples.iter().all(|s| expected.contains(&fault(s))));
    let later = &samples[4 * HOUR..];
    let share =
        |f: fn(&Sample) -> bool| later.iter().filter(|s| f(s)).count() as f64 / later.len() as f64;
    let safe = share(|s| s.fsw.mode == Mode::Safe);
    let warming = share(|s| s.fsw.mode == Mode::Safe && s.fsw.payload_on);
    let (coldest, _) = battery_range(&samples);
    println!(
        "ısıtıcısız: batarya en az {coldest:.1} °C, güvenli mod %{:.0}, doluluk en az %{:.0}",
        safe * 100.0,
        lowest_soc(&samples) * 100.0
    );
    assert!(safe > 0.0 && safe < 0.25 && warming > 0.0);
    assert!(coldest > -1.0 && lowest_soc(&samples) > 0.70);
}

/// Batarya termometresi susunca ısıtıcı gövde sıcaklığına bakar; görev sürer.
#[test]
fn a_silent_battery_thermometer_does_not_stop_the_mission() {
    let start = 4 * HOUR;
    let scenario = Scenario {
        faults: vec![Injected {
            at: start as f64,
            kind: FaultKind::ThermometerLoss,
        }],
        ..Scenario::default()
    };
    let samples = run(scenario, 24 * HOUR);
    let later = &samples[start + 60..];
    assert!(
        later
            .iter()
            .all(|s| s.fsw.mode == Mode::Nadir && s.housekeeping.unwrap().battery_c.is_none())
    );
    let (coldest, warmest) = battery_range(&samples);
    println!("termometresiz: batarya {coldest:.1}..{warmest:.1} °C");
    assert!(coldest > 3.0 && warmest < 40.0);
}
