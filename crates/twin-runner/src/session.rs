//! Oturum kaydı ve geri oynatma.
//!
//! Koşu baştan sona belirlenimcidir. Bu yüzden ölçümler değil, koşuyu belirleyenler saklanır:
//! görev dosyası ve operatörün işlemleri, yapıldıkları çevrimle. Oynatma her şeyi yeniden
//! hesaplar; kayıttaki özetler sonucun aynı olduğunu bit düzeyinde sınar.
//!
//! Dosya yalnızca sona eklenen TOML'dur: koşu yarıda kesilse de o ana kadarki bölümü oynar.

use std::fs::{self, File, OpenOptions};
use std::io::{self, Write};
use std::path::{Path, PathBuf};
use std::sync::Arc;
use std::{env, fmt};

use serde::{Deserialize, Serialize};
use twin_protocol::pus::Telecommand;

use crate::{Backend, FswLink, LinkError, Mission, Sample, Twin, command_name};

const FORMAT: u32 = 1;
/// Özetler bu kadar çevrimde bir yazılır (10 s).
const CHECK_EVERY: u32 = 100;
/// Bir çevrimin süresi, s.
const PERIOD: f64 = 0.1;

/// Operatörün koşuyu değiştiren işlemleri. Hız ve duraklatma sonucu değiştirmez, kaydedilmez.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Action {
    /// Görev kontrolün sırasına bir komut ekler.
    Telecommand(Telecommand),
    /// Henüz gönderilmemiş komutlardan vazgeçer.
    CancelWaiting,
    /// Bilinen alarmları görüldü sayar.
    AcknowledgeAlarms,
}

impl Action {
    fn name(self) -> &'static str {
        match self {
            Self::Telecommand(command) => command_name(command),
            Self::CancelWaiting => "bekleyenlerden-vazgec",
            Self::AcknowledgeAlarms => "alarmlari-gordum",
        }
    }

    fn from_name(name: &str) -> Option<Self> {
        let commands = Telecommand::ALL.into_iter().map(Self::Telecommand);
        commands
            .chain([Self::CancelWaiting, Self::AcknowledgeAlarms])
            .find(|a| a.name() == name)
    }
}

#[derive(Debug)]
pub enum SessionError {
    Link(LinkError),
    File(PathBuf, String),
}

impl From<LinkError> for SessionError {
    fn from(e: LinkError) -> Self {
        Self::Link(e)
    }
}

impl fmt::Display for SessionError {
    fn fmt(&self, f: &mut fmt::Formatter) -> fmt::Result {
        match self {
            Self::Link(e) => e.fmt(f),
            Self::File(path, reason) => write!(f, "oturum kaydı {}: {reason}", path.display()),
        }
    }
}

impl std::error::Error for SessionError {}

#[derive(Serialize, Deserialize)]
struct Contents {
    format: u32,
    backend: String,
    mission: String,
    #[serde(default, rename = "action", skip_serializing_if = "Vec::is_empty")]
    actions: Vec<ActionEntry>,
    #[serde(default, rename = "check", skip_serializing_if = "Vec::is_empty")]
    checks: Vec<CheckEntry>,
}

/// `cycle` numaralı çevrimden hemen önce yapılan işlem.
#[derive(Serialize, Deserialize)]
struct ActionEntry {
    cycle: u32,
    name: String,
}

/// İlk `cycle` çevrimin özeti, onaltılık.
#[derive(Serialize, Deserialize)]
struct CheckEntry {
    cycle: u32,
    digest: String,
}

/// Dosyadan okunmuş oturum.
#[derive(Clone, Debug)]
pub struct Recording {
    pub mission: Mission,
    /// Kaydın alındığı uçuş yazılımı; oynatma başkasıyla da yapılabilir.
    pub backend: Backend,
    pub actions: Vec<(u32, Action)>,
    checks: Vec<(u32, u64)>,
}

impl Recording {
    pub fn load(path: &Path) -> Result<Self, SessionError> {
        fs::read_to_string(path)
            .map_err(|e| format!("okunamadı: {e}"))
            .and_then(|text| Self::parse(&text))
            .map_err(|reason| SessionError::File(path.to_owned(), reason))
    }

    fn parse(text: &str) -> Result<Self, String> {
        let file: Contents = toml::from_str(text).map_err(|e| e.to_string())?;
        if file.format != FORMAT {
            return Err(format!("biçim {} desteklenmiyor", file.format));
        }
        let action = |e: &ActionEntry| {
            let action = Action::from_name(&e.name);
            let action = action.ok_or_else(|| format!("bilinmeyen işlem: {:?}", e.name))?;
            Ok::<_, String>((e.cycle, action))
        };
        let check = |e: &CheckEntry| {
            let digest = u64::from_str_radix(&e.digest, 16);
            let digest = digest.map_err(|_| format!("geçersiz özet: {:?}", e.digest))?;
            Ok::<_, String>((e.cycle, digest))
        };
        let recording = Self {
            mission: Mission::parse(&file.mission).map_err(|e| e.to_string())?,
            backend: Backend::from_name(&file.backend)
                .ok_or_else(|| format!("bilinmeyen uçuş yazılımı: {:?}", file.backend))?,
            actions: file.actions.iter().map(action).collect::<Result<_, _>>()?,
            checks: file.checks.iter().map(check).collect::<Result<_, _>>()?,
        };
        if !recording.actions.is_sorted_by_key(|a| a.0)
            || !recording.checks.is_sorted_by(|a, b| a.0 < b.0)
        {
            return Err("çevrimler sırasız".into());
        }
        if recording.cycles() == 0 {
            return Err("kayıt boş".into());
        }
        Ok(recording)
    }

    /// Kaydın uzunluğu, çevrim.
    pub fn cycles(&self) -> u32 {
        let action = self.actions.last().map_or(0, |a| a.0 + 1);
        self.checks.last().map_or(0, |c| c.0).max(action)
    }

    /// Kaydın uzunluğu, s.
    pub fn duration(&self) -> f64 {
        f64::from(self.cycles()) * PERIOD
    }

    fn actions_at(&self, cycle: u32) -> impl Iterator<Item = Action> {
        let first = self.actions.partition_point(|a| a.0 < cycle);
        let rest = self.actions[first..].iter();
        rest.take_while(move |a| a.0 == cycle).map(|a| a.1)
    }

    fn digest_at(&self, cycle: u32) -> Option<u64> {
        let found = self.checks.binary_search_by_key(&cycle, |c| c.0);
        found.ok().map(|i| self.checks[i].1)
    }
}

struct Recorder {
    path: PathBuf,
    file: File,
}

impl Recorder {
    /// Var olan bir kaydın üstüne yazmaz.
    fn create(path: &Path, backend: Backend, mission: &Mission) -> Result<Self, SessionError> {
        let error = |reason: String| SessionError::File(path.to_owned(), reason);
        let file = OpenOptions::new().write(true).create_new(true).open(path);
        let file = file.map_err(|e| {
            error(match e.kind() {
                io::ErrorKind::AlreadyExists => "zaten var, üstüne yazılmadı".into(),
                _ => format!("oluşturulamadı: {e}"),
            })
        })?;
        let mut recorder = Self {
            path: path.to_owned(),
            file,
        };
        recorder.append(&Contents {
            format: FORMAT,
            backend: backend.name().into(),
            mission: mission.text.clone(),
            actions: Vec::new(),
            checks: Vec::new(),
        })?;
        Ok(recorder)
    }

    fn append(&mut self, entry: &impl Serialize) -> Result<(), SessionError> {
        let text = toml::to_string_pretty(entry).map_err(|e| e.to_string());
        // Tek yazma: süreç zorla kapatılırsa yarım girdi kalmaz.
        text.and_then(|t| {
            let written = self.file.write_all(format!("{t}\n").as_bytes());
            written.map_err(|e| format!("yazılamadı: {e}"))
        })
        .map_err(|reason| SessionError::File(self.path.clone(), reason))
    }

    fn action(&mut self, cycle: u32, action: Action) -> Result<(), SessionError> {
        #[derive(Serialize)]
        struct Entry {
            action: [ActionEntry; 1],
        }
        let name = action.name().into();
        self.append(&Entry {
            action: [ActionEntry { cycle, name }],
        })
    }

    fn check(&mut self, cycle: u32, digest: u64) -> Result<(), SessionError> {
        #[derive(Serialize)]
        struct Entry {
            check: [CheckEntry; 1],
        }
        let digest = format!("{digest:016x}");
        self.append(&Entry {
            check: [CheckEntry { cycle, digest }],
        })
    }
}

enum Log {
    None,
    Record(Recorder),
    Replay(Arc<Recording>),
}

/// Bir ikizi yürütür; istenirse kaydeder veya bir kaydı izler.
pub struct Session {
    pub twin: Twin,
    log: Log,
    /// Oynatmanın kayıttan ayrıldığının görüldüğü ilk an, s.
    diverged: Option<f64>,
}

impl Session {
    /// Operatörün işlemi. Oynatmada yok sayılır: işlemler kayıttan gelir.
    pub fn act(&mut self, action: Action) -> Result<(), SessionError> {
        match &mut self.log {
            Log::Replay(_) => return Ok(()),
            Log::Record(recorder) => recorder.action(self.twin.cycle(), action)?,
            Log::None => {}
        }
        apply(&mut self.twin, action);
        Ok(())
    }

    pub fn step(&mut self) -> Result<Sample, SessionError> {
        if let Log::Replay(recording) = &self.log {
            for action in recording.actions_at(self.twin.cycle()) {
                apply(&mut self.twin, action);
            }
        }
        let sample = self.twin.step()?;
        let (cycle, digest) = (self.twin.cycle(), self.twin.digest());
        match &mut self.log {
            Log::Record(recorder) if cycle.is_multiple_of(CHECK_EVERY) => {
                recorder.check(cycle, digest)?;
            }
            Log::Replay(recording) if self.diverged.is_none() => {
                let expected = recording.digest_at(cycle);
                if expected.is_some_and(|e| e != digest) {
                    self.diverged = Some(f64::from(cycle) * PERIOD);
                }
            }
            _ => {}
        }
        Ok(sample)
    }

    /// Kaydın sonuna gelindi mi? Canlı koşu bitmez.
    pub fn finished(&self) -> bool {
        let recording = self.recording();
        recording.is_some_and(|r| self.twin.cycle() >= r.cycles())
    }

    /// Oynatılan kayıt.
    pub fn recording(&self) -> Option<&Arc<Recording>> {
        match &self.log {
            Log::Replay(recording) => Some(recording),
            _ => None,
        }
    }

    /// Yazılan dosya.
    pub fn recording_to(&self) -> Option<&Path> {
        match &self.log {
            Log::Record(recorder) => Some(&recorder.path),
            _ => None,
        }
    }

    /// Oynatmanın kayıttan ayrıldığının görüldüğü ilk an, s. Fark bundan önceki 10 saniyededir.
    pub fn diverged(&self) -> Option<f64> {
        self.diverged
    }

    /// Oynatmanın şu anki hâlinin kopyası. Yalnızca süreç içi uçuş yazılımı kopyalanabilir.
    pub fn fork(&self) -> Option<Self> {
        Some(Self {
            log: Log::Replay(self.recording()?.clone()),
            twin: self.twin.fork()?,
            diverged: self.diverged,
        })
    }

    /// Son özetten sonrasını da kayda geçirir.
    pub fn finish(mut self) -> Result<(), SessionError> {
        let (cycle, digest) = (self.twin.cycle(), self.twin.digest());
        match &mut self.log {
            Log::Record(recorder) if !cycle.is_multiple_of(CHECK_EVERY) => {
                recorder.check(cycle, digest)
            }
            _ => Ok(()),
        }
    }
}

fn apply(twin: &mut Twin, action: Action) {
    match action {
        Action::Telecommand(command) => twin.control.command(command),
        Action::CancelWaiting => twin.control.cancel_waiting(),
        Action::AcknowledgeAlarms => twin.control.acknowledge_alarms(),
    }
}

/// Ne çalıştırılacağı: yeni bir koşu ya da bir kaydın oynatılması.
pub enum Source {
    Mission {
        mission: Box<Mission>,
        record: Option<PathBuf>,
    },
    Replay(Arc<Recording>),
}

impl Source {
    /// `--mission DOSYA`, `--record DOSYA` ve `--replay DOSYA` seçenekleri.
    pub fn from_args() -> Result<Self, Box<dyn std::error::Error>> {
        let args: Vec<String> = env::args().collect();
        let has = |name: &str| args.iter().any(|a| a == name);
        let file = |name: &str| match args.iter().position(|a| a == name) {
            None => Ok(None),
            Some(i) => args
                .get(i + 1)
                .map(|path| Some(PathBuf::from(path)))
                .ok_or_else(|| format!("{name} bir dosya ister")),
        };
        let Some(path) = file("--replay")? else {
            return Ok(Self::Mission {
                mission: Box::new(Mission::from_args()?),
                record: file("--record")?,
            });
        };
        for other in ["--mission", "--record", "--command"] {
            if has(other) {
                return Err(format!("--replay ile {other} birlikte verilemez").into());
            }
        }
        Ok(Self::Replay(Arc::new(Recording::load(&path)?)))
    }

    pub fn mission(&self) -> &Mission {
        match self {
            Self::Mission { mission, .. } => mission,
            Self::Replay(recording) => &recording.mission,
        }
    }

    /// Koşuyu baştan başlatır.
    pub fn start(&self, backend: Backend, link: Box<dyn FswLink>) -> Result<Session, SessionError> {
        let log = match self {
            Self::Mission { record: None, .. } => Log::None,
            Self::Mission {
                mission,
                record: Some(path),
            } => Log::Record(Recorder::create(path, backend, mission)?),
            Self::Replay(recording) => Log::Replay(recording.clone()),
        };
        Ok(Session {
            twin: Twin::new(self.mission().scenario.clone(), link),
            log,
            diverged: None,
        })
    }

    /// Yeniden başlatılan koşu, öncekinin kaydını korumak için boştaki sıradaki ada yazar:
    /// `oturum.toml`, `oturum-2.toml`, …
    pub fn use_next_file(&mut self) {
        let Self::Mission {
            record: Some(path), ..
        } = self
        else {
            return;
        };
        let (stem, number) = {
            let stem = path.file_stem().unwrap_or_default().to_string_lossy();
            match stem.rsplit_once('-').map(|(s, n)| (s, n.parse::<u32>())) {
                Some((s, Ok(n))) => (s.to_owned(), n),
                _ => (stem.into_owned(), 1),
            }
        };
        let extension = path.extension().map(|e| e.to_string_lossy().into_owned());
        let extension = extension.map_or(String::new(), |e| format!(".{e}"));
        let next = (number + 1..)
            .map(|n| path.with_file_name(format!("{stem}-{n}{extension}")))
            .find(|p| !p.exists());
        *path = next.expect("boş bir ad vardır");
    }
}

/// Akan bir özet (FNV-1a, 64 bit). Rust sürümüne bağlı değildir.
#[derive(Clone, Copy)]
pub(crate) struct Digest(pub u64);

impl Digest {
    pub fn new() -> Self {
        Self(0xcbf2_9ce4_8422_2325)
    }

    pub fn bytes(&mut self, bytes: &[u8]) {
        for &byte in bytes {
            self.0 = (self.0 ^ u64::from(byte)).wrapping_mul(0x0100_0000_01b3);
        }
    }

    pub fn numbers(&mut self, values: &[f64]) {
        for value in values {
            self.bytes(&value.to_bits().to_le_bytes());
        }
    }
}
