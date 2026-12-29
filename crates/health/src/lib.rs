//! Yerdeki ikiz: uydunun güç sistemini telemetriden kestirir ve tasarımdan sapmayı bulur.
//!
//! Uydunun bildirdiği gerilim, akım, yük, konum ve yönelim, tasarımın aynı koşulda vereceği
//! değerlerle karşılaştırılır. Telemetri yörünge boyu dilimlere bölünür ve her dilim kendi
//! başına çözülür; böylece bir değerin ne zaman değiştiği de görülür.
#![forbid(unsafe_code)]

use std::ops::Range;

mod battery;
mod panels;
mod state;

pub use state::{Known, Unknown, known_state};

use sim_core::mismatch::Mismatch;
use sim_core::power::PowerSystem;
use sim_core::thermal::ThermalSystem;
use sim_core::{EARTH_RADIUS, Scenario, Sensors, Vec3, environment};
use twin_protocol::{Housekeeping, Mode};

/// Dilimlerin uzunluğu, s: yaklaşık bir yörünge.
const SPAN: f64 = 5_700.0;
/// Dilimde bundan az kullanılabilir ölçüm varsa değer kestirilmez.
const FEWEST: usize = 12;
/// Canlı telemetri kayıtlardan sıktır; sık ölçümler dilimin geri kalanını bastırmasın, s.
const SPACING: f64 = 10.0;
/// Sapma, art arda bu kadar kestirimde görülünce bulgu sayılır.
const CONFIRM: usize = 2;
/// Güncel değer en çok bu kadar son kestirimin ortalamasıdır.
const AVERAGE: usize = 6;
/// Uydu bu süre içinde sağlam sayılır, s; ilk [`CONFIRM`] kestirim başvuru değerini verir.
const COMMISSIONING: f64 = 3.0 * SPAN;
/// Devreye alma sırasında tasarımdan bu kadar kabul payı uzaklık model farkı sayılabilir; ötesi
/// arızadır.
const WIDEST: f64 = 3.0;
/// Kestirimin belirsizliği bunun kadar kabul payını aşarsa karar verilmez.
const USABLE: f64 = 0.5;

/// Uydunun üretildiği hâliyle bilinen değerleri. Gerçek uydunun bunlardan farkı bilinmez.
#[derive(Clone, Debug)]
pub struct Design {
    power: PowerSystem,
    thermal: ThermalSystem,
    body_area: Vec3,
    /// Görevin geri kalanı: gizli arızalar ve ölçülmeyen kusurlar olmadan.
    nominal: Scenario,
}

impl Design {
    /// Görevin arızaları ve sensör hataları bilerek dışarıda bırakılır.
    pub fn of(scenario: &Scenario) -> Self {
        Self {
            power: scenario.power.clone(),
            thermal: scenario.thermal.clone(),
            body_area: scenario.aerodynamics.body_area,
            nominal: Scenario {
                // Gerçek uydunun gürültüsü bilinemez; öngörü başka bir diziyle koşar.
                seed: scenario.seed ^ 0x4652_4F4D_4752_4E44,
                mag_bias: Vec3::zeros(),
                residual_dipole: Vec3::zeros(),
                sensors: Sensors {
                    gyro_bias: Vec3::zeros(),
                    ..scenario.sensors.clone()
                },
                mismatch: Mismatch::default(),
                faults: Vec::new(),
                ..scenario.clone()
            },
        }
    }

    /// Kestirilen değerlerle güncellenmiş hâli; kestirilemeyenler tasarımdaki gibi kalır.
    pub fn updated(&self, found: &Assessment) -> Self {
        self.with(found, |trend| trend.current.map(|(value, _)| value))
    }

    /// Uydunun devreye alındığı günkü hâli.
    pub fn commissioned(&self, found: &Assessment) -> Self {
        self.with(found, |trend| Some(trend.reference))
    }

    fn with(&self, found: &Assessment, value: impl Fn(&Trend) -> Option<f64>) -> Self {
        let mut design = self.clone();
        design.nominal.mismatch = Mismatch {
            current_offset: found.quirks.current_offset,
            polarization_resistance: found.quirks.polarization,
            polarization_time: found.quirks.polarization_time,
            ..Mismatch::default()
        };
        let power = &mut design.power;
        for trend in &found.trends {
            let Some(value) = value(trend) else {
                continue;
            };
            match trend.parameter {
                Parameter::Capacity => power.capacity_ah = value,
                Parameter::Resistance => power.resistance = value.max(0.0),
                Parameter::ExtraLoad => power.bus_load = (power.bus_load + value).max(0.0),
                Parameter::Heater => design.thermal.heater_power = value.max(0.0),
                Parameter::Panels => power.cell_efficiency *= value.max(0.0),
            }
        }
        design
    }

    /// Bu değerlerdeki uydunun, yerin bildiği kadarıyla senaryosu.
    pub fn scenario(&self) -> Scenario {
        Scenario {
            power: self.power.clone(),
            thermal: self.thermal.clone(),
            ..self.nominal.clone()
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Parameter {
    /// Batarya sığası, Ah.
    Capacity,
    /// Bataryanın iç direnci, Ω.
    Resistance,
    /// Anahtarların açıklamadığı tüketim, W. Tasarımda sıfırdır.
    ExtraLoad,
    /// Isıtıcı anahtarı açıkken ısıtıcının çektiği güç, W.
    Heater,
    /// Panellerin üretiminin tasarıma oranı.
    Panels,
}

impl Parameter {
    pub const ALL: [Self; 5] = [
        Self::Capacity,
        Self::Resistance,
        Self::ExtraLoad,
        Self::Heater,
        Self::Panels,
    ];

    fn design(self, design: &Design) -> f64 {
        match self {
            Self::Capacity => design.power.capacity_ah,
            Self::Resistance => design.power.resistance,
            Self::ExtraLoad => 0.0,
            Self::Heater => design.thermal.heater_power,
            Self::Panels => 1.0,
        }
    }

    /// Tasarımdan bu kadar sapma olağandır: üretim farkı ve modelin kendi hatası.
    fn tolerance(self, design: &Design) -> f64 {
        match self {
            Self::Capacity => 0.05 * design.power.capacity_ah,
            Self::Resistance => 0.15 * design.power.resistance,
            Self::ExtraLoad => 0.3,
            Self::Heater => 0.25 * design.thermal.heater_power,
            Self::Panels => 0.05,
        }
    }
}

/// Bir dilimin kestirimi.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Estimate {
    /// Dilimin başı ve sonu, uydunun saatiyle.
    pub start_us: u64,
    pub end_us: u64,
    pub value: f64,
    /// Ölçüm gürültüsünden gelen belirsizlik, 1σ.
    pub sigma: f64,
}

/// Telemetrinin değerlendirmesi.
#[derive(Clone, Debug, Default)]
pub struct Assessment {
    /// [`Parameter::ALL`] sırasıyla.
    pub trends: Vec<Trend>,
    pub quirks: Quirks,
}

/// Tasarımda bulunmayan ama ölçülüp hesaba katılan özellikler; sapma sayılmazlar.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Quirks {
    /// Akım sensörünün sabit sapması, A.
    pub current_offset: f64,
    /// Akım sürdükçe biriken gerilimin direnci (Ω) ve zaman sabiti (s).
    pub polarization: f64,
    pub polarization_time: f64,
}

/// Bir değerin geçmişi ve bugünkü hâli.
#[derive(Clone, Debug)]
pub struct Trend {
    pub parameter: Parameter,
    pub design: f64,
    /// Sapmanın arandığı değer: uydunun devreye alınırken ölçülen kendi değeri. O sırada
    /// ölçülemediyse ya da tasarımdan çok uzaksa tasarım değeri.
    pub reference: f64,
    pub tolerance: f64,
    pub estimates: Vec<Estimate>,
    /// Son kestirimlerin ağırlıklı ortalaması ve belirsizliği; hiç kestirim yoksa yoktur.
    pub current: Option<(f64, f64)>,
    /// Sapmanın görüldüğü ilk dilimin başı; şu anda sapma yoksa yoktur.
    pub deviates_since_us: Option<u64>,
}

impl Trend {
    fn new(
        parameter: Parameter,
        design: &Design,
        estimates: Vec<Estimate>,
        commissioned_us: u64,
    ) -> Self {
        let (nominal, tolerance) = (parameter.design(design), parameter.tolerance(design));
        // Model ile gerçek arasındaki değişmeyen fark (eğri, soğukta direnç) böylece elenir.
        let early = estimates.iter().take(CONFIRM);
        let early = early.filter(|e| e.end_us <= commissioned_us);
        let reference = weighted_mean(early.map(|e| (e.value, e.sigma)))
            .filter(|(value, _)| (value - nominal).abs() < WIDEST * tolerance)
            .map_or(nominal, |(value, _)| value);
        let deviates = |e: &Estimate| (e.value - reference).abs() > tolerance + 3.0 * e.sigma;
        let healthy = estimates.iter().rposition(|e| !deviates(e));
        let run = &estimates[healthy.map_or(0, |i| i + 1)..];
        let confirmed = run.len() >= CONFIRM;
        // Sapmadan önceki değerler bugünkü değeri çekmesin.
        let recent = if confirmed { run } else { &estimates[..] };
        let recent = &recent[recent.len().saturating_sub(AVERAGE)..];
        Self {
            parameter,
            design: nominal,
            reference,
            tolerance,
            current: weighted_mean(recent.iter().map(|e| (e.value, e.sigma))),
            deviates_since_us: confirmed.then(|| run[0].start_us),
            estimates,
        }
    }
}

/// Değer ve 1σ belirsizlik çiftlerinin ağırlıklı ortalaması ve belirsizliği.
fn weighted_mean(values: impl Iterator<Item = (f64, f64)>) -> Option<(f64, f64)> {
    let (mut total, mut sum) = (0.0, 0.0);
    for (value, sigma) in values {
        let weight = 1.0 / (sigma * sigma);
        total += weight;
        sum += weight * value;
    }
    (total > 0.0).then(|| (sum / total, total.sqrt().recip()))
}

/// Bir durum telemetrisinden kullanılanlar.
#[derive(Clone, Copy, Debug)]
struct Sample {
    time: f64,
    volts: f64,
    amps: f64,
    charge_ah: f64,
    /// Kutuplanmanın zaman sabitiyle süzülmüş akım, A.
    slow_amps: f64,
    position: Vec3,
    /// Gövdeden ECI'ye.
    attitude: Option<sim_core::Rotation>,
    battery_c: Option<f64>,
    payload_on: bool,
    heater_on: bool,
    pointed: bool,
    /// Dönüş söndürülmüş.
    steady: bool,
    light: Light,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Light {
    Sun,
    Eclipse,
    /// Gölgenin sınırında: akım ölçümden önceki aydınlanmaya ait olabilir.
    Edge,
}

impl Sample {
    fn new(time_us: u64, hk: &Housekeeping) -> Option<Self> {
        let (volts, amps) = (f64::from(hk.battery_v), f64::from(hk.battery_a));
        // Aralık denetimleri NaN için de yanlıştır.
        if !(4.0..=10.0).contains(&volts) || amps.is_nan() || amps.abs() > 20.0 {
            return None;
        }
        let position = Vec3::from(hk.position.map(f64::from));
        if !(EARTH_RADIUS..10.0 * EARTH_RADIUS).contains(&position.norm()) {
            return None;
        }
        let time = time_us as f64 / 1e6;
        Some(Self {
            time,
            volts,
            amps,
            charge_ah: f64::from(hk.battery_charge_ah),
            slow_amps: amps,
            position,
            attitude: hk.attitude.map(|q| {
                let [x, y, z, w] = q.map(f64::from);
                sim_core::Rotation::from_quaternion([x, y, z, w].into())
            }),
            battery_c: hk.battery_c.map(f64::from),
            payload_on: hk.payload_on,
            heater_on: hk.heater_on,
            pointed: matches!(hk.mode, Mode::Sun | Mode::Nadir),
            steady: !matches!(hk.mode, Mode::Boot | Mode::Detumble),
            light: light(position, sun_at(time)),
        })
    }

    /// Bataryaya giren güç, W.
    fn battery_power(&self) -> f64 {
        self.volts * self.amps
    }
}

fn sun_at(time: f64) -> Vec3 {
    environment::sun_direction(time / 86_400.0)
}

fn light(position: Vec3, sun: Vec3) -> Light {
    // Gölgenin kenarı saniyede yaklaşık 3–7 km geçilir.
    const EDGE: f64 = 10_000.0;
    let along = position.dot(&sun);
    let from_axis = (position - along * sun).norm();
    if along < 0.0 && (from_axis - EARTH_RADIUS).abs() < EDGE {
        Light::Edge
    } else if environment::in_eclipse(position, sun) {
        Light::Eclipse
    } else {
        Light::Sun
    }
}

/// Kullanılabilir ölçümler, en az [`SPACING`] arayla.
fn thinned<'a>(statuses: impl Iterator<Item = (u64, &'a Housekeeping)>) -> Vec<Sample> {
    let mut samples: Vec<Sample> = Vec::new();
    for sample in statuses.filter_map(|(time_us, hk)| Sample::new(time_us, hk)) {
        if samples
            .last()
            .is_none_or(|s| sample.time - s.time >= SPACING)
        {
            samples.push(sample);
        }
    }
    samples
}

/// Telemetrinin tamamından her değerin geçmişi. `statuses` zaman sırasında olmalıdır.
pub fn assess<'a>(
    design: &Design,
    statuses: impl Iterator<Item = (u64, &'a Housekeeping)>,
) -> Assessment {
    let mut samples = thinned(statuses);
    let mut spans = Vec::new();
    for span in samples.chunk_by(|a, b| (a.time / SPAN).floor() == (b.time / SPAN).floor()) {
        let start = spans.last().map_or(0, |r: &Range<usize>| r.end);
        spans.push(start..start + span.len());
    }
    let current_offset = remove_current_offset(design, &mut samples, &spans);
    let (polarization, polarization_time) = battery::polarization(design, &mut samples);
    let quirks = Quirks {
        current_offset,
        polarization,
        polarization_time,
    };

    let mut estimates: [Vec<Estimate>; 5] = Default::default();
    let mut add = |parameter: Parameter, span: &[Sample], (value, sigma): (f64, f64)| {
        if sigma < USABLE * parameter.tolerance(design) {
            estimates[parameter as usize].push(Estimate {
                start_us: (span[0].time * 1e6) as u64,
                end_us: (span[span.len() - 1].time * 1e6) as u64,
                value,
                sigma,
            });
        }
    };
    let wings = panels::wing_temperatures(design, &samples);
    // Yükler bir kez öğrenilince, ölçülemedikleri dilimlerde de geçerli sayılır.
    let mut known = Loads {
        extra: 0.0,
        heater: design.thermal.heater_power,
    };
    for range in spans {
        let (span, wings) = (&samples[range.clone()], &wings[range]);
        let resistance = match battery::fit(design, span, &quirks) {
            Some(fit) => {
                add(Parameter::Capacity, span, fit.capacity);
                add(Parameter::Resistance, span, fit.resistance);
                fit.resistance.0
            }
            None => design.power.resistance,
        };
        if let Some(extra) = known.fit_extra(design, span) {
            add(Parameter::ExtraLoad, span, extra);
            known.extra = extra.0;
        }
        if let Some(heater) = known.fit_heater(design, span) {
            add(Parameter::Heater, span, heater);
            known.heater = heater.0;
        }
        let open_volts = |s: &Sample| quirks.open_volts(s, resistance);
        if let Some(scale) = panels::fit(design, span, wings, &known, open_volts) {
            add(Parameter::Panels, span, scale);
        }
    }
    let commissioned_us = samples.first().map_or(0.0, |s| s.time + COMMISSIONING) * 1e6;
    let mut trends = Vec::new();
    for (parameter, estimates) in Parameter::ALL.into_iter().zip(estimates) {
        trends.push(Trend::new(
            parameter,
            design,
            estimates,
            commissioned_us as u64,
        ));
    }
    Assessment { trends, quirks }
}

/// Akımı ve sayılan yükü değişmeyen bir sapmadan arındırır.
fn remove_offset(samples: &mut [Sample], offset: f64) {
    let start = samples.first().map_or(0.0, |s| s.time);
    for s in samples {
        s.amps -= offset;
        s.charge_ah -= offset * (s.time - start) / 3_600.0;
    }
}

/// Her dilimin akımını ve sayılan yükünü sensörün sapmasından arındırır; son sapmayı (A) döner.
/// Bataryanın dolmadığı dilimlerde en yakın önceki, o da yoksa ilk ölçülen sapma geçerlidir.
fn remove_current_offset(design: &Design, samples: &mut [Sample], spans: &[Range<usize>]) -> f64 {
    let measured: Vec<_> = spans
        .iter()
        .map(|r| battery::current_offset(design, &samples[r.clone()]))
        .collect();
    let mut offset = measured.iter().flatten().next().copied().unwrap_or(0.0);
    let mut false_charge = 0.0;
    let mut previous = None;
    for (range, measured) in spans.iter().zip(measured) {
        offset = measured.unwrap_or(offset);
        for s in &mut samples[range.clone()] {
            false_charge += offset * (s.time - previous.unwrap_or(s.time)) / 3_600.0;
            previous = Some(s.time);
            s.amps -= offset;
            s.charge_ah -= false_charge;
        }
    }
    offset
}

/// Ölçülen tüketim.
struct Loads {
    extra: f64,
    heater: f64,
}

impl Loads {
    /// Anahtarların durumuna göre tüketim, W.
    fn at(&self, design: &Design, s: &Sample) -> f64 {
        let p = &design.power;
        let payload = if s.payload_on { p.payload_load } else { 0.0 };
        let heater = if s.heater_on { self.heater } else { 0.0 };
        p.bus_load + payload + heater + self.extra
    }

    /// Gölgede üretim yoktur: bataryadan çekilen güç tüketimdir. Isıtıcı kapalıyken ölçülen,
    /// beklenenden farkı verir.
    fn fit_extra(&self, design: &Design, span: &[Sample]) -> Option<(f64, f64)> {
        let known = Self {
            extra: 0.0,
            ..*self
        };
        mean(dark(span, false).map(|s| -s.battery_power() - known.at(design, s)))
    }

    /// Isıtıcı açıkken çekilen güçten ötekiler çıkarılır.
    fn fit_heater(&self, design: &Design, span: &[Sample]) -> Option<(f64, f64)> {
        let known = Self {
            heater: 0.0,
            ..*self
        };
        mean(dark(span, true).map(|s| -s.battery_power() - known.at(design, s)))
    }
}

fn dark(span: &[Sample], heater_on: bool) -> impl Iterator<Item = &Sample> {
    span.iter()
        .filter(move |s| s.light == Light::Eclipse && s.pointed && s.heater_on == heater_on)
}

/// Uçtaki değerlerden etkilenmeyen ortalama ve belirsizliği: anahtar tam ölçüm sırasında
/// değişmişse o ölçüm yanıltır.
fn mean(values: impl Iterator<Item = f64>) -> Option<(f64, f64)> {
    let mut values: Vec<f64> = values.collect();
    if values.len() < FEWEST {
        return None;
    }
    values.sort_by(f64::total_cmp);
    let cut = values.len() / 10;
    let kept = &values[cut..values.len() - cut];
    let n = kept.len() as f64;
    let mean = kept.iter().sum::<f64>() / n;
    let variance = kept.iter().map(|v| (v - mean).powi(2)).sum::<f64>() / (n - 1.0);
    Some((mean, (variance / n).sqrt().max(1e-6)))
}
