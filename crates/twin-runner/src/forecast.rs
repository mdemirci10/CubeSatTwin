//! "Ya şöyle olsaydı": uydunun bugünkü hâlinden dallanan hızlı koşular.
//!
//! Dallar yalnızca yerin bildiğinden başlar: durum ve güç sisteminin değerleri telemetriden
//! kestirilir, gerisi tasarımdaki gibidir. Uçuş yazılımı her dalda süreç içinde baştan açılır ve
//! güneşte birkaç dakikada uydunun bulunduğu moda döner.

use std::collections::VecDeque;
use std::sync::mpsc::{self, Receiver, TryRecvError};
use std::sync::{Arc, Mutex, Weak};
use std::thread;

use health::{Assessment, Design, Known, Unknown, known_state};
use sim_core::FaultKind;
use twin_protocol::Fault;

use crate::{Backend, CommandState, MissionControl, Mode, Sample, Telecommand, Twin};

/// Öngörülerin uzunluğu, s.
pub const FORECAST_HORIZON: f64 = 86_400.0;
/// Eğri noktalarının arası, çevrim (1 dk).
const POINT_EVERY: u32 = 600;

/// Bir dalın ötekilerden farkı.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum WhatIf {
    /// Hiçbir şey değişmezse.
    Continue,
    /// Faydalı yükün izni sıradaki geçişte değiştirilirse.
    TogglePayload { on: bool },
    /// Güvenli mod sıradaki geçişte istenirse ya da bırakılırsa.
    ToggleSafeMode { on: bool },
    /// Batarya ısıtıcısı şimdi bozulursa.
    HeaterLoss,
    /// Kanatlardan biri şimdi koparsa.
    WingLoss,
    /// Bataryanın bugünkü sığasının yarısı şimdi giderse.
    HalfBattery,
    /// Uydu devreye alındığı günkü gibi olsaydı: bulunan bozulmaların bedelini gösterir.
    Undamaged,
}

/// Dalın bir anı; doluluk ve sıcaklık uydunun bildireceği değerlerdir.
#[derive(Clone, Copy, Debug)]
pub struct ForecastPoint {
    /// Dallanmadan sonra geçen süre, s.
    pub time: f64,
    pub soc: f64,
    /// Ölçülemiyorsa NaN, °C.
    pub battery_c: f64,
}

#[derive(Clone, Debug)]
pub struct Branch {
    /// Dallanma anı, ikizin süresiyle, s.
    start: f64,
    pub points: Vec<ForecastPoint>,
    pub lowest_soc: f64,
    /// °C
    pub lowest_battery_c: f64,
    /// Faydalı yükün ve ısıtıcının açık kaldığı süreler, s.
    pub payload_time: f64,
    pub heater_time: f64,
    /// Güvenli modda geçen süre, s; ilk geçişin anı ve nedeni.
    pub safe_time: f64,
    pub first_safe: Option<(f64, Fault)>,
    /// Batarya boşalıp yük karşılanamadıysa ilk anı, s.
    pub blackout: Option<f64>,
}

impl Branch {
    /// `twin`'in şimdiki hâlinden başlar. Öngörüyü gerçekleşenle karşılaştırmak için gerçek
    /// uyduya da uygulanabilir.
    pub fn new(twin: &Twin) -> Self {
        Self {
            start: twin.sim.state.time,
            points: Vec::new(),
            lowest_soc: f64::INFINITY,
            lowest_battery_c: f64::INFINITY,
            payload_time: 0.0,
            heater_time: 0.0,
            safe_time: 0.0,
            first_safe: None,
            blackout: None,
        }
    }

    /// Bir çevrim ilerlemiş ikizi ekler.
    fn add(&mut self, twin: &Twin, sample: &Sample) {
        let time = sample.state.time - self.start;
        let dt = twin.dt;
        self.payload_time += if sample.fsw.payload_on { dt } else { 0.0 };
        self.heater_time += if sample.fsw.heater_on { dt } else { 0.0 };
        if sample.state.power.unserved > 0.0 {
            self.blackout.get_or_insert(time);
        }
        let Some(hk) = sample.housekeeping else {
            return;
        };
        if hk.mode == Mode::Safe {
            self.safe_time += dt;
            let reason = hk.fault.unwrap_or(Fault::GroundCommand);
            self.first_safe.get_or_insert((time, reason));
        }
        let soc = f64::from(hk.battery_soc);
        let battery_c = hk.battery_c.map_or(f64::NAN, f64::from);
        self.lowest_soc = self.lowest_soc.min(soc);
        self.lowest_battery_c = self.lowest_battery_c.min(battery_c);
        if twin.cycle().is_multiple_of(POINT_EVERY) {
            self.points.push(ForecastPoint {
                time,
                soc,
                battery_c,
            });
        }
    }

    /// `twin`'i `duration` saniye ilerletip olanları toplar. `go_on` arada bir sorulur;
    /// yanlışsa koşu bırakılır.
    pub fn follow(
        &mut self,
        twin: &mut Twin,
        duration: f64,
        go_on: impl Fn() -> bool,
    ) -> Option<()> {
        for k in 0..(duration / twin.dt).round() as u32 {
            if k.is_multiple_of(1_000) && !go_on() {
                return None;
            }
            // Süreç içi uçuş yazılımının hattı kopmaz.
            let sample = twin.step().ok()?;
            self.add(twin, &sample);
        }
        Some(())
    }
}

/// Dalların ortak başlangıcı.
#[derive(Clone, Debug)]
pub struct Outset {
    commissioned: Design,
    found: Design,
    known: Known,
    /// Bilinen hâlin yaşı, s. Operatör daha erken komut veremez.
    age: f64,
    /// Operatörün verdiği ama henüz gönderilmemiş komutlar.
    waiting: Vec<Telecommand>,
}

impl Outset {
    /// Yalnızca yere ulaşan telemetriden. `found` aynı telemetrinin değerlendirmesi, `now_us`
    /// yerin saatidir.
    pub fn new(
        design: &Design,
        found: &Assessment,
        control: &MissionControl,
        now_us: u64,
    ) -> Result<Self, Unknown> {
        let waiting = control.commands();
        let waiting = waiting.filter(|c| c.state == CommandState::Waiting);
        let known = known_state(design, found, control.archive().statuses())?;
        Ok(Self {
            commissioned: design.commissioned(found),
            found: design.updated(found),
            age: now_us.saturating_sub(known.time_us) as f64 / 1e6,
            known,
            waiting: waiting.map(|c| c.command).collect(),
        })
    }

    pub fn known(&self) -> &Known {
        &self.known
    }

    /// Koşulacak dallar; komutlar uydunun şimdiki hâlini değiştirenlerdir.
    pub fn options(&self) -> Vec<WhatIf> {
        let commanded = self.known.fault == Some(Fault::GroundCommand);
        vec![
            WhatIf::Continue,
            WhatIf::TogglePayload {
                on: !self.known.payload_enabled,
            },
            WhatIf::ToggleSafeMode { on: !commanded },
            WhatIf::HeaterLoss,
            WhatIf::WingLoss,
            WhatIf::HalfBattery,
            WhatIf::Undamaged,
        ]
    }

    /// Dalın ikizi: uydu son telemetrideki hâlinde, uçuş yazılımı yeni açılıyor.
    fn twin(&self, what: WhatIf) -> Twin {
        let design = match what {
            WhatIf::Undamaged => &self.commissioned,
            _ => &self.found,
        };
        let known = &self.known;
        let mut scenario = design.scenario();
        scenario.epoch_days = known.time_us as f64 / 86_400e6;
        scenario.sensors.gyro_bias = known.gyro_bias;
        let mut presets = VecDeque::new();
        let mut fault = |kind| scenario.faults.push(sim_core::Fault { at: 0.0, kind });
        match known.fault {
            Some(Fault::Magnetometer) => fault(FaultKind::MagnetometerLoss),
            // Bataryanın durumundan kendiliğinden yeniden doğar.
            Some(Fault::LowBattery | Fault::BatteryTemperature) | None => {}
            // Arızanın kendisi modellenmez, sonucu modellenir: uydu güvenli modda kalır.
            Some(
                Fault::GroundCommand
                | Fault::Control
                | Fault::BatterySensor
                | Fault::Wheel
                | Fault::Gyro,
            ) => presets.push_back(Telecommand::EnterSafeMode),
        }
        if known.thermometer_lost {
            fault(FaultKind::ThermometerLoss);
        }
        match what {
            WhatIf::HeaterLoss => fault(FaultKind::HeaterLoss),
            WhatIf::WingLoss => {
                let panels = &design.scenario().power.panels;
                if let Some(wing) = panels.iter().position(|p| p.is_wing()) {
                    fault(FaultKind::PanelLoss(wing));
                }
            }
            WhatIf::HalfBattery => fault(FaultKind::BatteryAging {
                capacity_loss: 0.5,
                resistance_rise: 0.0,
            }),
            _ => {}
        }
        if !known.payload_enabled {
            presets.push_back(Telecommand::DisablePayload);
        }
        let link = Backend::Host.connect().expect("süreç içi hat hep kurulur");
        let mut twin = Twin::new(scenario, link);
        twin.sim.state = known.state;
        // Sıra numaraları görev kontrolün vereceklerinden uzaktır.
        let encode = |(i, command): (usize, Telecommand)| command.encode(0x3F00 + i as u16);
        twin.presets = presets.into_iter().enumerate().map(encode).collect();
        twin
    }

    /// Dalı `duration` saniye koşar; `go_on` yanlış olursa bırakır.
    fn run(&self, what: WhatIf, duration: f64, go_on: impl Fn() -> bool) -> Option<Branch> {
        let mut twin = self.twin(what);
        let mut branch = Branch::new(&twin);
        let age = self.age.min(duration);
        branch.follow(&mut twin, age, &go_on)?;
        let command = match what {
            WhatIf::TogglePayload { on: true } => Some(Telecommand::EnablePayload),
            WhatIf::TogglePayload { on: false } => Some(Telecommand::DisablePayload),
            WhatIf::ToggleSafeMode { on: true } => Some(Telecommand::EnterSafeMode),
            WhatIf::ToggleSafeMode { on: false } => Some(Telecommand::LeaveSafeMode),
            _ => None,
        };
        for command in self.waiting.iter().copied().chain(command) {
            twin.control.command(command);
        }
        branch.follow(&mut twin, duration - age, go_on)?;
        Some(branch)
    }
}

/// Bir andan dallanan koşular; bitmemiş olan yoktur.
#[derive(Clone, Debug)]
pub struct Forecast {
    /// Dallanma anı: bilinen hâlin telemetrisi, uydunun saatiyle.
    pub from_us: u64,
    pub duration: f64,
    pub branches: Vec<(WhatIf, Option<Branch>)>,
}

impl Forecast {
    pub fn is_complete(&self) -> bool {
        self.branches.iter().all(|(_, b)| b.is_some())
    }

    pub fn branch(&self, what: WhatIf) -> Option<&Branch> {
        let found = self.branches.iter().find(|(w, _)| *w == what);
        found.and_then(|(_, branch)| branch.as_ref())
    }
}

/// Arka planda koşan dallar; bırakılınca iş parçacıkları da durur.
pub struct Forecaster {
    forecast: Forecast,
    results: Receiver<(usize, Branch)>,
    _alive: Arc<()>,
}

impl Forecaster {
    pub fn spawn(outset: Outset, duration: f64) -> Self {
        let options = outset.options();
        let queue: VecDeque<_> = options.iter().copied().enumerate().collect();
        let queue = Arc::new(Mutex::new(queue));
        let outset = Arc::new(outset);
        let alive = Arc::new(());
        let (sender, results) = mpsc::channel();
        // Çekirdeklerin yarısı canlı koşuya ve arayüze kalır.
        let cores = thread::available_parallelism().map_or(2, |n| n.get());
        for _ in 0..(cores / 2).clamp(1, options.len()) {
            let (queue, outset, sender) = (queue.clone(), outset.clone(), sender.clone());
            let alive: Weak<()> = Arc::downgrade(&alive);
            thread::spawn(move || {
                loop {
                    let next = queue.lock().unwrap().pop_front();
                    let Some((i, what)) = next else { return };
                    let go_on = || alive.strong_count() > 0;
                    let Some(branch) = outset.run(what, duration, go_on) else {
                        return;
                    };
                    if sender.send((i, branch)).is_err() {
                        return;
                    }
                }
            });
        }
        Self {
            forecast: Forecast {
                from_us: outset.known.time_us,
                duration,
                branches: options.into_iter().map(|what| (what, None)).collect(),
            },
            results,
            _alive: alive,
        }
    }

    pub fn forecast(&self) -> &Forecast {
        &self.forecast
    }

    /// Biten dalları alır; yeni bir şey geldiyse doğrudur.
    pub fn poll(&mut self) -> bool {
        let mut changed = false;
        loop {
            match self.results.try_recv() {
                Ok((i, branch)) => {
                    self.forecast.branches[i].1 = Some(branch);
                    changed = true;
                }
                Err(TryRecvError::Empty | TryRecvError::Disconnected) => return changed,
            }
        }
    }

    /// Bütün dalların bitmesini bekler.
    pub fn wait(mut self) -> Forecast {
        while let Ok((i, branch)) = self.results.recv() {
            self.forecast.branches[i].1 = Some(branch);
        }
        self.forecast
    }
}
