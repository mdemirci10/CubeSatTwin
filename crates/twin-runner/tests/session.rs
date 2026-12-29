//! Kaydedilen oturum aynı şekilde geri oynar.

use std::path::{Path, PathBuf};
use std::sync::Arc;
use std::time::{Duration, Instant};
use std::{fs, process, thread};

use twin_runner::{
    Action, Backend, Command, LiveTwin, Log, Mission, Recording, Sample, Session, Source,
    Telecommand,
};

/// Test bitince silinen klasör.
struct Folder(PathBuf);

impl Folder {
    fn new(name: &str) -> Self {
        let path = std::env::temp_dir().join(format!("cubesat-{name}-{}", process::id()));
        fs::create_dir(&path).unwrap();
        Self(path)
    }

    fn file(&self, name: &str) -> PathBuf {
        self.0.join(name)
    }
}

impl Drop for Folder {
    fn drop(&mut self) {
        let _ = fs::remove_dir_all(&self.0);
    }
}

fn start(source: &Source, backend: Backend) -> Session {
    source.start(backend, backend.connect().unwrap()).unwrap()
}

fn heater_loss(record: &Path) -> Source {
    let missions = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../missions");
    Source::Mission {
        mission: Box::new(Mission::load(&missions.join("isitici-kaybi.toml")).unwrap()),
        record: Some(record.to_owned()),
    }
}

fn replay(path: &Path) -> Source {
    Source::Replay(Arc::new(Recording::load(path).unwrap()))
}

fn same(a: &Sample, b: &Sample) -> bool {
    // `Debug` bütün alanları, kayan noktaları da kayıpsız yazar.
    format!("{a:?}") == format!("{b:?}")
}

/// Arıza, iki geçiş, operatörün komutları ve alarm onayı: hepsi aynen yinelenir.
#[test]
fn a_recorded_session_replays_identically() {
    let folder = Folder::new("kayit");
    let path = folder.file("oturum.toml");
    let mut live = start(&heater_loss(&path), Backend::Host);
    let mut samples = Vec::new();
    for cycle in 0..370_003 {
        match cycle {
            0 | 1_234 => live.act(Action::Telecommand(Telecommand::Ping)).unwrap(),
            2_000 => live.act(Action::CancelWaiting).unwrap(),
            // İlk geçişin ortası.
            305_000 => {
                let command = Action::Telecommand(Telecommand::DisablePayload);
                live.act(command).unwrap();
                live.act(Action::AcknowledgeAlarms).unwrap();
            }
            _ => {}
        }
        let sample = live.step().unwrap();
        if cycle % 50 == 0 {
            samples.push(sample);
        }
    }
    let alarms = live.twin.control.archive().alarms();
    let digest = live.twin.digest();
    assert!(alarms.iter().any(|a| a.acknowledged));
    live.finish().unwrap();
    println!("{} bayt", fs::metadata(&path).unwrap().len());

    let source = replay(&path);
    let mut again = start(&source, Backend::Host);
    let mut cycle = 0;
    while !again.finished() {
        let sample = again.step().unwrap();
        if cycle % 50 == 0 {
            assert!(
                same(&sample, &samples[cycle / 50]),
                "{cycle}. çevrim farklı"
            );
        }
        cycle += 1;
    }
    assert_eq!(cycle, 370_003);
    assert_eq!(again.diverged(), None);
    assert_eq!(again.twin.digest(), digest);
    assert_eq!(again.twin.control.archive().alarms(), alarms);
}

/// Kayıtla oynatma arasındaki en küçük fark yeriyle bulunur.
#[test]
fn a_changed_recording_is_noticed() {
    let folder = Folder::new("fark");
    let path = folder.file("oturum.toml");
    let mut live = start(&heater_loss(&path), Backend::Host);
    for cycle in 0..3_000 {
        // Komut görüş yokken sırada bekler; uyduya da yere de etkisi yoktur.
        if cycle == 1_000 {
            live.act(Action::Telecommand(Telecommand::Ping)).unwrap();
        }
        live.step().unwrap();
    }
    live.finish().unwrap();
    let text = fs::read_to_string(&path).unwrap();

    let diverged = |text: &str| {
        let changed = folder.file("degisik.toml");
        fs::write(&changed, text).unwrap();
        let mut session = start(&replay(&changed), Backend::Host);
        while !session.finished() {
            session.step().unwrap();
        }
        session.diverged()
    };
    assert_eq!(diverged(&text), None);
    // Başlangıç gürültüsünün tohumu ilk özette görünür.
    let seed = text.replacen("seed = ", "seed = 1", 1);
    assert_ne!(seed, text);
    assert_eq!(diverged(&seed), Some(10.0));
    // Yalnızca 200. saniyenin özeti bozuk.
    let at = text.find("cycle = 2000\n").unwrap() + "cycle = 2000\ndigest = \"".len();
    let mut broken = text.clone();
    let digit = if &text[at..=at] == "0" { "1" } else { "0" };
    broken.replace_range(at..=at, digit);
    assert_eq!(diverged(&broken), Some(200.0));
    // Yarıda kesilen koşunun kaydı son özete kadar oynar.
    let cut = &text[..text.find("[[check]]\ncycle = 2000").unwrap()];
    assert_eq!(diverged(cut), None);
}

#[test]
fn unusable_recordings_are_refused() {
    let folder = Folder::new("ret");
    let path = folder.file("oturum.toml");
    let error = |text: &str| {
        let path = folder.file("bozuk.toml");
        fs::write(&path, text).unwrap();
        Recording::load(&path).unwrap_err().to_string()
    };
    let source = heater_loss(&path);
    let mut live = start(&source, Backend::Host);
    let empty = fs::read_to_string(&path).unwrap();
    assert!(error(&empty).contains("kayıt boş"));
    live.step().unwrap();
    live.finish().unwrap();
    let text = fs::read_to_string(&path).unwrap();
    assert!(error(&text.replacen("format = 1", "format = 2", 1)).contains("biçim 2"));
    let unknown = format!("{text}\n[[action]]\ncycle = 1\nname = \"patlat\"\n");
    assert!(error(&unknown).contains("patlat"));

    // Var olan kaydın üstüne yazılmaz.
    let refused = source.start(Backend::Host, Backend::Host.connect().unwrap());
    assert!(refused.err().unwrap().to_string().contains("zaten var"));
    assert_eq!(fs::read_to_string(&path).unwrap(), text);
}

fn wait_for(what: &str, mut done: impl FnMut() -> bool) {
    let start = Instant::now();
    while !done() {
        assert!(start.elapsed() < Duration::from_secs(20), "olmadı: {what}");
        thread::sleep(Duration::from_millis(5));
    }
}

/// Zamanda ileri ve geri gidilen yer, kaydın o andaki hâlidir.
#[test]
fn seeking_lands_on_the_recorded_moment() {
    let folder = Folder::new("gezinme");
    let path = folder.file("oturum.toml");
    let mut live = start(&heater_loss(&path), Backend::Host);
    let mut samples = Vec::new();
    for _ in 0..50_000 {
        samples.push(live.step().unwrap());
    }
    live.finish().unwrap();

    let twin = LiveTwin::spawn(Backend::Host, replay(&path), 1.0);
    twin.send(Command::SetPaused(true));
    let seek = |seconds: usize| {
        twin.send(Command::Seek(seconds as f64));
        let expected = &samples[seconds * 10 - 1];
        wait_for("gezinme", || {
            twin.snapshot().is_some_and(|s| {
                let Log::Replay { seeking, .. } = s.log else {
                    panic!("oynatma beklenirdi");
                };
                seeking.is_none() && s.sample.state.time == expected.state.time
            })
        });
        let snapshot = twin.snapshot().unwrap();
        assert!(same(&snapshot.sample, expected), "{seconds}. s farklı");
        assert!(matches!(snapshot.log, Log::Replay { diverged: None, .. }));
        // Grafik geçmişi de o ana aittir ve boşluksuzdur.
        twin.with_history(|h| {
            assert!(h.last().unwrap().time <= expected.state.time);
            assert!(
                h.windows(2)
                    .all(|w| (w[1].time - w[0].time - 10.0).abs() < 0.2)
            );
            assert!(expected.state.time - h.last().unwrap().time < 10.2);
        });
    };
    for seconds in [4_321, 100, 4_000, 3_900, 1_801, 1_800, 5_000] {
        seek(seconds);
    }
    // Sonda durur; duraklatma kalksa da ilerlemez.
    twin.send(Command::SetPaused(false));
    thread::sleep(Duration::from_millis(100));
    let end = twin.snapshot().unwrap().sample.state.time;
    assert_eq!(end, samples.last().unwrap().state.time);
}

/// Baştan başlatma önceki kaydı korur.
#[test]
fn restarting_records_into_a_new_file() {
    let folder = Folder::new("yeniden");
    let path = folder.file("oturum.toml");
    let twin = LiveTwin::spawn(Backend::Host, heater_loss(&path), 1_000.0);
    let recorded_to = |name: &str| {
        twin.snapshot().is_some_and(|s| {
            let Log::Recording(path) = &s.log else {
                panic!("kayıt beklenirdi");
            };
            s.sample.state.time > 50.0 && path.ends_with(name)
        })
    };
    wait_for("ilk kayıt", || recorded_to("oturum.toml"));
    twin.send(Command::Act(Action::Telecommand(Telecommand::Ping)));
    twin.send(Command::Reset);
    wait_for("ikinci kayıt", || recorded_to("oturum-2.toml"));
    twin.send(Command::Reset);
    wait_for("üçüncü kayıt", || recorded_to("oturum-3.toml"));
    drop(twin);
    let first = Recording::load(&path).unwrap();
    assert_eq!(first.actions.len(), 1);
    assert!(first.duration() > 50.0);
}
