//! Simülasyonu ayrı bir iş parçacığında duvar saatine göre yürütür; arayüz anlık durumu okur.

use std::path::PathBuf;
use std::sync::mpsc::{self, Receiver, Sender, TryRecvError};
use std::sync::{Arc, Mutex};
use std::thread;
use std::time::{Duration, Instant};

use sim_core::radio::Pass;
use sim_core::{FaultKind, Vec3};

use crate::{
    Action, Alarm, Assessment, Backend, Design, FORECAST_HORIZON, Fault, Forecast, Forecaster,
    MissionControl, Mode, Outset, Recording, Sample, Segment, Session, Source, Unknown, assess,
};

pub enum Command {
    SetSpeed(f64),
    SetPaused(bool),
    /// Uyduyu ve uçuş yazılımını baştan başlatır. Kaydedilen koşu yeni bir dosyaya geçer.
    Reset,
    /// Operatörün işlemi; oynatmada yok sayılır.
    Act(Action),
    /// Oynatmada bu simülasyon süresine (s) gider; canlı koşuda yok sayılır.
    Seek(f64),
    /// Yerin bildiği son hâlden bir günlük öngörü ister. Telemetri yetmiyorsa yetene dek
    /// beklenir; koşan bir öngörü varken yok sayılır.
    Forecast,
}

/// Koşunun kayıtla ilişkisi.
#[derive(Clone)]
pub enum Log {
    None,
    Recording(PathBuf),
    Replay {
        recording: Arc<Recording>,
        /// Gidilmekte olan an, s.
        seeking: Option<f64>,
        /// Oynatmanın kayıttan ayrıldığının görüldüğü an, s.
        diverged: Option<f64>,
    },
}

/// Yer istasyonunun bildikleri ve onlardan çıkardığı geçmiş.
pub struct GroundView {
    pub control: MissionControl,
    pub alarms: Vec<Alarm>,
    pub modes: Vec<Segment<Mode>>,
    pub faults: Vec<Segment<Option<Fault>>>,
    pub payload: Vec<Segment<bool>>,
    /// Yerdeki ikizin uydu hakkında bulduğu değerler.
    pub health: Arc<Assessment>,
}

/// Öngörünün durumu.
#[derive(Clone, Default)]
pub struct Outlook {
    /// Koşanlar bittikçe dolar.
    pub forecast: Option<Arc<Forecast>>,
    /// İstendi ama henüz başlayamadı; nedeni bir sonraki telemetride değişebilir.
    pub waiting: Option<Unknown>,
    /// İstendi ve bitmedi.
    pub pending: bool,
}

/// Canlı koşudan bağımsız ilerleyen öngörü.
#[derive(Default)]
struct Forecasts {
    outlook: Outlook,
    running: Option<Forecaster>,
    /// Başlatmanın son denendiği andaki durum sayısı.
    tried: Option<usize>,
}

impl Forecasts {
    fn request(&mut self) {
        if !self.outlook.pending {
            self.outlook.pending = true;
            (self.running, self.tried) = (None, None);
        }
    }

    fn advance(&mut self, views: &Views, control: &MissionControl, now_us: u64) {
        if let Some(running) = &mut self.running {
            if running.poll() {
                let forecast = running.forecast().clone();
                self.outlook.pending = !forecast.is_complete();
                self.outlook.forecast = Some(Arc::new(forecast));
            }
        } else if self.outlook.pending && self.tried != Some(views.statuses) {
            self.tried = Some(views.statuses);
            match Outset::new(&views.design, &views.health, control, now_us) {
                Ok(outset) => {
                    let running = Forecaster::spawn(outset, FORECAST_HORIZON);
                    self.outlook.waiting = None;
                    self.outlook.forecast = Some(Arc::new(running.forecast().clone()));
                    self.running = Some(running);
                }
                Err(unknown) => self.outlook.waiting = Some(unknown),
            }
        }
    }
}

/// İkizin değerlendirmesini yalnızca yeni telemetri gelince yineler.
struct Views {
    design: Design,
    health: Arc<Assessment>,
    /// Değerlendirilen durum sayısı ve değerlendirme anı.
    statuses: usize,
    at: Instant,
}

impl Views {
    fn new(design: Design) -> Self {
        Self {
            design,
            health: Arc::default(),
            statuses: 0,
            at: Instant::now(),
        }
    }

    /// `now` değilse değerlendirme en çok saniyede bir yenilenir.
    fn look(&mut self, control: &MissionControl, now: bool) -> GroundView {
        const PERIOD: Duration = Duration::from_secs(1);
        let archive = control.archive();
        let statuses = archive.statuses().count();
        if statuses != self.statuses && (now || self.at.elapsed() > PERIOD) {
            self.health = Arc::new(assess(&self.design, archive.statuses()));
            (self.statuses, self.at) = (statuses, Instant::now());
        }
        GroundView {
            health: self.health.clone(),
            alarms: archive.alarms(),
            modes: archive.modes(),
            faults: archive.faults(),
            payload: archive.payload(),
            control: control.clone(),
        }
    }
}

#[derive(Clone)]
pub struct Snapshot {
    pub sample: Sample,
    /// `sample`'ın yayımlandığı an; arayüz aradaki kareleri buna göre tamamlar.
    pub at: Instant,
    pub days: f64,
    pub sun: Vec3,
    pub field_eci: Vec3,
    pub eclipse: bool,
    /// Kopan paneller, `PowerSystem::panels` sırasıyla.
    pub lost_panels: Vec<bool>,
    /// Batarya ısıtıcısı bozuk; uçuş yazılımı bunu bilmez, yalnızca komut verir.
    pub heater_lost: bool,
    /// Bir tekerin taşıyabildiği en büyük momentum, N·m·s.
    pub max_wheel_momentum: f64,
    /// İstenen hızlandırma; duraklatılmışsa veya kayıt bittiyse 0.
    pub speed: f64,
    /// Gerçekte ulaşılan hızlandırma.
    pub achieved_speed: f64,
    /// `sample`'daki gerçek durumdan bağımsızdır; saniyede on kez yenilenir.
    pub ground: Arc<GroundView>,
    pub outlook: Outlook,
    pub station_name: String,
    pub station_eci: Vec3,
    /// Süren ve öngörülen geçişler, simülasyon süresiyle.
    pub passes: Vec<Pass>,
    pub log: Log,
}

/// Grafikler için seyrek kayıt.
#[derive(Clone, Copy)]
pub struct HistoryPoint {
    /// Simülasyon süresi, s.
    pub time: f64,
    /// Gerçek ve kestirilen dönüş hızı, rad/s.
    pub rate: [f64; 2],
    /// Gerçek ve kestirilen batarya doluluğu, 0–1.
    pub soc: [f64; 2],
    /// Gerçek ve kestirilen yönelme sapması, rad; yönelme yoksa NaN.
    pub pointing: [f64; 2],
    /// Gövde, kanat ve batarya sıcaklığı, °C.
    pub body_c: f64,
    pub wings_c: f64,
    /// Gerçek ve ölçülen (süzülmüş); ölçülemiyorsa NaN.
    pub battery_c: [f64; 2],
}

#[derive(Default)]
struct Shared {
    snapshot: Option<Snapshot>,
    history: Vec<HistoryPoint>,
    error: Option<String>,
}

/// Grafik noktalarının arası, s.
const HISTORY_PERIOD: f64 = 10.0;

pub struct LiveTwin {
    pub backend: Backend,
    shared: Arc<Mutex<Shared>>,
    commands: Sender<Command>,
}

impl LiveTwin {
    pub fn spawn(backend: Backend, mut source: Source, speed: f64) -> Self {
        let shared = Arc::new(Mutex::new(Shared::default()));
        let (commands, rx) = mpsc::channel();
        let worker = shared.clone();
        thread::spawn(move || {
            while let Err(e) = run(backend, &mut source, speed, &worker, &rx) {
                worker.lock().unwrap().error = Some(e);
                // Hatadan sonra kullanıcı sıfırlayana kadar beklenir.
                loop {
                    match rx.recv() {
                        Ok(Command::Reset) => {
                            source.use_next_file();
                            break;
                        }
                        Ok(_) => {}
                        Err(_) => return,
                    }
                }
            }
        });
        Self {
            backend,
            shared,
            commands,
        }
    }

    pub fn send(&self, command: Command) {
        // Yalnızca kapanışta başarısız olur.
        let _ = self.commands.send(command);
    }

    pub fn snapshot(&self) -> Option<Snapshot> {
        self.shared.lock().unwrap().snapshot.clone()
    }

    pub fn error(&self) -> Option<String> {
        self.shared.lock().unwrap().error.clone()
    }

    pub fn with_history<R>(&self, f: impl FnOnce(&[HistoryPoint]) -> R) -> R {
        f(&self.shared.lock().unwrap().history)
    }
}

/// Bir sonraki grafik noktasının zamanı, s.
fn next_history(shared: &Mutex<Shared>) -> f64 {
    let shared = shared.lock().unwrap();
    shared
        .history
        .last()
        .map_or(0.0, |p| p.time + HISTORY_PERIOD)
}

/// Arayüz kapanınca `Ok`, uçuş yazılımı hattı kopunca `Err` döner.
fn run(
    backend: Backend,
    source: &mut Source,
    mut speed: f64,
    shared: &Mutex<Shared>,
    commands: &Receiver<Command>,
) -> Result<(), String> {
    const TICK: Duration = Duration::from_millis(8);
    /// Oynatmada geri dönülebilecek ara noktaların arası, çevrim (30 dk).
    const KEYFRAME_EVERY: u32 = 18_000;
    // Arşiv binlerce durum taşır; her adımda kopyalanmaz.
    const GROUND_PERIOD: Duration = Duration::from_millis(100);
    let mut paused = false;
    'restart: loop {
        *shared.lock().unwrap() = Shared::default();
        let link = backend.connect().map_err(|e| e.to_string())?;
        let mut session = source.start(backend, link).map_err(|e| e.to_string())?;
        let mut last = session.step().map_err(|e| e.to_string())?;
        // Her biri, tuttuğu çevrim tamamlandıktan hemen sonraki hâldir.
        let mut keyframes: Vec<(Session, Sample)> = Vec::new();
        keyframes.extend(session.fork().map(|s| (s, last)));
        let mut seeking: Option<u32> = None;
        // Yürütülmesi gereken ama henüz yürütülmemiş simülasyon süresi.
        let mut debt = 0.0;
        let mut previous = Instant::now();
        let mut history_at = 0.0;
        let (mut window_start, mut window_time) = (Instant::now(), 0.0);
        let mut achieved_speed = 0.0;
        let mut views = Views::new(Design::of(&session.twin.sim.scenario));
        let mut ground = Arc::new(views.look(&session.twin.control, true));
        let mut ground_at = Instant::now();
        let mut forecasts = Forecasts::default();
        loop {
            loop {
                match commands.try_recv() {
                    Ok(Command::SetSpeed(s)) => speed = s,
                    Ok(Command::SetPaused(p)) => paused = p,
                    Ok(Command::Reset) if session.recording().is_some() => seeking = Some(1),
                    Ok(Command::Reset) => {
                        session.finish().map_err(|e| e.to_string())?;
                        source.use_next_file();
                        continue 'restart;
                    }
                    Ok(Command::Act(action)) => session.act(action).map_err(|e| e.to_string())?,
                    Ok(Command::Forecast) => forecasts.request(),
                    Ok(Command::Seek(time)) => {
                        let end = session.recording().map(|r| r.cycles());
                        seeking = end.map(|end| ((time * 10.0).round() as u32).clamp(1, end));
                    }
                    Err(TryRecvError::Empty) => break,
                    Err(TryRecvError::Disconnected) => {
                        return session.finish().map_err(|e| e.to_string());
                    }
                }
            }
            if let Some(target) = seeking
                && target < session.twin.cycle()
            {
                let next = keyframes.partition_point(|(s, _)| s.twin.cycle() <= target);
                let restored = next.checked_sub(1).and_then(|i| {
                    let (session, sample) = &keyframes[i];
                    Some((session.fork()?, *sample))
                });
                (session, last) = match restored {
                    Some(restored) => restored,
                    // Kopyalanamayan uçuş yazılımı baştan başlatılır.
                    None => {
                        let link = backend.connect().map_err(|e| e.to_string())?;
                        let mut session = source.start(backend, link).map_err(|e| e.to_string())?;
                        let first = session.step().map_err(|e| e.to_string())?;
                        (session, first)
                    }
                };
                let time = last.state.time;
                shared.lock().unwrap().history.retain(|p| p.time <= time);
                history_at = next_history(shared);
                // Eski yer görünümü ve öngörü artık gelecekten bilgi taşır.
                forecasts = Forecasts::default();
                ground = Arc::new(views.look(&session.twin.control, true));
                (window_start, window_time) = (Instant::now(), time);
            }
            let now = Instant::now();
            let elapsed = (now - previous).as_secs_f64();
            previous = now;
            debt = if paused { 0.0 } else { debt + elapsed * speed };
            let deadline = now + TICK;
            let mut points = Vec::new();
            loop {
                match seeking {
                    Some(target) if session.twin.cycle() < target => {}
                    Some(_) => {
                        (seeking, debt) = (None, 0.0);
                        ground = Arc::new(views.look(&session.twin.control, true));
                        break;
                    }
                    None if session.finished() => {
                        debt = 0.0;
                        break;
                    }
                    None if debt < 0.1 => break,
                    None => {}
                }
                // Yetişilemiyorsa borç silinir: arayüz donmaz, hız düşer.
                if Instant::now() > deadline {
                    debt = 0.0;
                    break;
                }
                last = session.step().map_err(|e| e.to_string())?;
                debt = (debt - 0.1).max(0.0);
                let cycle = session.twin.cycle();
                let newest = keyframes.last().map_or(0, |(s, _)| s.twin.cycle());
                if cycle.is_multiple_of(KEYFRAME_EVERY) && cycle > newest {
                    keyframes.extend(session.fork().map(|s| (s, last)));
                }
                if last.state.time >= history_at {
                    let soc = last.state.power.soc;
                    points.push(HistoryPoint {
                        time: last.state.time,
                        rate: [last.state.rate.norm(), f64::from(last.fsw.rate_estimate)],
                        soc: [
                            soc,
                            last.housekeeping
                                .map_or(soc, |hk| f64::from(hk.battery_soc)),
                        ],
                        pointing: [
                            last.pointing_error.unwrap_or(f64::NAN),
                            last.housekeeping
                                .and_then(|hk| hk.pointing_error)
                                .map_or(f64::NAN, f64::from),
                        ],
                        body_c: last.state.thermal.body,
                        wings_c: last.state.thermal.wings,
                        battery_c: [
                            last.state.thermal.battery,
                            last.housekeeping
                                .and_then(|hk| hk.battery_c)
                                .map_or(f64::NAN, f64::from),
                        ],
                    });
                    history_at = last.state.time + HISTORY_PERIOD;
                }
            }
            let window = window_start.elapsed().as_secs_f64();
            if window > 0.5 {
                achieved_speed = (last.state.time - window_time) / window;
                (window_start, window_time) = (Instant::now(), last.state.time);
            }
            if ground_at.elapsed() > GROUND_PERIOD {
                ground = Arc::new(views.look(&session.twin.control, false));
                ground_at = Instant::now();
            }
            if seeking.is_none() {
                let now_us = (session.twin.sim.days() * 86_400e6) as u64;
                forecasts.advance(&views, &session.twin.control, now_us);
            }
            let twin = &session.twin;
            let scenario = &twin.sim.scenario;
            let snapshot = Snapshot {
                sample: last,
                at: Instant::now() - Duration::from_secs_f64(debt.min(0.1) / speed.max(1e-3)),
                days: twin.sim.days(),
                sun: sim_core::environment::sun_direction(twin.sim.days()),
                field_eci: twin.sim.field_eci(),
                eclipse: twin.sim.in_eclipse(),
                lost_panels: (0..scenario.power.panels.len())
                    .map(|i| twin.sim.has_fault(FaultKind::PanelLoss(i)))
                    .collect(),
                heater_lost: twin.sim.has_fault(FaultKind::HeaterLoss),
                max_wheel_momentum: scenario.wheels.max_momentum,
                speed: if paused || seeking.is_some() || session.finished() {
                    0.0
                } else {
                    speed
                },
                achieved_speed,
                ground: ground.clone(),
                outlook: forecasts.outlook.clone(),
                station_name: scenario.station.name.clone(),
                station_eci: sim_core::environment::earth_to_eci(twin.sim.days())
                    * scenario.station.position(),
                passes: twin.passes().to_vec(),
                log: match (session.recording(), session.recording_to()) {
                    (Some(recording), _) => Log::Replay {
                        recording: recording.clone(),
                        seeking: seeking.map(|cycle| f64::from(cycle) / 10.0),
                        diverged: session.diverged(),
                    },
                    (None, Some(path)) => Log::Recording(path.to_owned()),
                    (None, None) => Log::None,
                },
            };
            {
                let mut s = shared.lock().unwrap();
                s.snapshot = Some(snapshot);
                s.history.extend(points);
            }
            if let Some(rest) = TICK.checked_sub(now.elapsed()) {
                thread::sleep(rest);
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::Telecommand;

    fn wait_for(what: &str, mut done: impl FnMut() -> bool) {
        let start = Instant::now();
        while !done() {
            assert!(
                start.elapsed() < Duration::from_secs(5),
                "beklenen olmadı: {what}"
            );
            thread::sleep(Duration::from_millis(5));
        }
    }

    fn mission(record: Option<PathBuf>) -> Source {
        Source::Mission {
            mission: Box::default(),
            record,
        }
    }

    fn time(twin: &LiveTwin) -> f64 {
        twin.snapshot().map_or(0.0, |s| s.sample.state.time)
    }

    #[test]
    fn speed_pause_and_reset_take_effect() {
        let twin = LiveTwin::spawn(Backend::Host, mission(None), 1.0);
        twin.send(Command::SetSpeed(1_000.0));
        wait_for("hızlanma", || time(&twin) > 300.0);
        assert!(twin.with_history(|h| h.len()) > 10);

        twin.send(Command::SetPaused(true));
        wait_for("duraklama", || {
            twin.snapshot().is_some_and(|s| s.speed == 0.0)
        });
        let frozen = time(&twin);
        thread::sleep(Duration::from_millis(100));
        assert_eq!(time(&twin), frozen);

        // Baştan başlatma duraklatmayı korur; geçmiş de sıfırlanır.
        twin.send(Command::Reset);
        wait_for("sıfırlama", || {
            twin.snapshot().is_some_and(|s| s.sample.state.time < 1.0)
        });
        assert!(twin.with_history(|h| h.is_empty()));
        twin.send(Command::SetPaused(false));
        wait_for("devam", || time(&twin) > 10.0);
    }

    /// Komut duraklatılmışken de sıraya girer; görüş olmadığı için beklemede kalır.
    #[test]
    fn telecommands_wait_in_the_ground_queue() {
        let twin = LiveTwin::spawn(Backend::Host, mission(None), 1.0);
        twin.send(Command::SetPaused(true));
        twin.send(Command::Act(Action::Telecommand(Telecommand::Ping)));
        let queued = || {
            twin.snapshot()
                .map_or(0, |s| s.ground.control.commands().count())
        };
        wait_for("sıraya girme", || queued() == 1);
        twin.send(Command::Act(Action::CancelWaiting));
        wait_for("vazgeçme", || queued() == 0);
    }

    /// İlk geçişten önce yer hiçbir şey bilmez: öngörü hata vermez, telemetriyi bekler.
    #[test]
    fn a_forecast_waits_for_telemetry() {
        let source = Source::Mission {
            mission: Box::default(),
            record: None,
        };
        let live = LiveTwin::spawn(Backend::Host, source, 1.0);
        live.send(Command::Forecast);
        wait_for("öngörünün beklemesi", || {
            live.snapshot().is_some_and(|s| {
                let waits = s.outlook.waiting == Some(Unknown::TooLittleTelemetry);
                waits && s.outlook.pending && s.outlook.forecast.is_none()
            })
        });
    }
}
