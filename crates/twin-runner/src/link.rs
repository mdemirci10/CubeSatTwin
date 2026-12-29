//! Uçuş yazılımına giden hat: süreç içi veya QEMU'daki RTEMS.

use std::io::{self, Read, Write};
use std::os::unix::net::{UnixListener, UnixStream};
use std::path::{Path, PathBuf};
use std::process::{Child, Command, Stdio};
use std::time::{Duration, Instant};
use std::{env, fmt, fs, process};

use fsw_core::{Config, CycleOutput, FlightSoftware, Store};
use twin_protocol::pus::Packets;
use twin_protocol::{CycleInput, Decoder, Downlink, MAX_FRAME, encode};

const REPLY_TIMEOUT: Duration = Duration::from_secs(5);
/// RTEMS'in açılıp ilk çerçeveye yanıt vermesi için tanınan süre.
const BOOT_TIMEOUT: Duration = Duration::from_secs(20);

#[derive(Debug)]
pub enum LinkError {
    Io(io::Error),
    MissingImage(PathBuf),
    Timeout { console: String },
    OutOfStep { sent: u32, received: u32 },
}

impl From<io::Error> for LinkError {
    fn from(e: io::Error) -> Self {
        Self::Io(e)
    }
}

impl fmt::Display for LinkError {
    fn fmt(&self, f: &mut fmt::Formatter) -> fmt::Result {
        match self {
            Self::Io(e) => write!(f, "hat hatası: {e}"),
            Self::MissingImage(p) => write!(
                f,
                "RTEMS uçuş yazılımı bulunamadı: {}. Önce fsw/rtems/build.sh çalıştırın.",
                p.display()
            ),
            Self::Timeout { console } => {
                write!(f, "uçuş yazılımı yanıt vermedi. Konsol çıktısı:\n{console}")
            }
            Self::OutOfStep { sent, received } => {
                write!(f, "adım kaydı: {sent} gönderildi, {received} yanıtlandı")
            }
        }
    }
}

impl std::error::Error for LinkError {}

/// Bir çevrimin girdisini gönderip çıktısını bekler.
pub trait FswLink: Send {
    fn exchange(&mut self, input: &CycleInput) -> Result<CycleOutput, LinkError>;

    /// Uçuş yazılımının şu anki hâlinin kopyası; yalnızca süreç içinde olanağı vardır.
    fn fork(&self) -> Option<Box<dyn FswLink>> {
        None
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Backend {
    /// `fsw-core` bu süreçte çalışır; RTEMS yoktur.
    Host,
    /// `fsw-core` QEMU'daki Cortex-A72 üzerinde, RTEMS içinde çalışır.
    Qemu,
}

impl Backend {
    /// Komut satırındaki `--fsw host|qemu` seçeneği; verilmezse `Host`.
    pub fn from_args() -> Result<Self, String> {
        let args: Vec<String> = env::args().collect();
        let Some(i) = args.iter().position(|a| a == "--fsw") else {
            return Ok(Self::Host);
        };
        let name = args.get(i + 1).map_or("", String::as_str);
        Self::from_name(name)
            .ok_or_else(|| format!("--fsw için host veya qemu beklenir, gelen: {name:?}"))
    }

    pub fn name(self) -> &'static str {
        match self {
            Self::Host => "host",
            Self::Qemu => "qemu",
        }
    }

    pub fn from_name(name: &str) -> Option<Self> {
        [Self::Host, Self::Qemu]
            .into_iter()
            .find(|b| b.name() == name)
    }

    /// Uçuş yazılımını sıfırdan başlatır.
    pub fn connect(self) -> Result<Box<dyn FswLink>, LinkError> {
        Ok(match self {
            Self::Host => Box::new(HostLink(FlightSoftware::new(
                Config::default(),
                Box::default(),
            ))),
            Self::Qemu => Box::new(QemuLink::start(&rtems_image())?),
        })
    }
}

fn rtems_image() -> PathBuf {
    env::var_os("CUBESAT_FSW_IMAGE")
        .map(PathBuf::from)
        .unwrap_or_else(|| {
            Path::new(env!("CARGO_MANIFEST_DIR")).join("../../fsw/rtems/build/fsw.img")
        })
}

struct HostLink(FlightSoftware<Box<Store>>);

impl FswLink for HostLink {
    fn exchange(&mut self, input: &CycleInput) -> Result<CycleOutput, LinkError> {
        Ok(self.0.step(input))
    }

    fn fork(&self) -> Option<Box<dyn FswLink>> {
        Some(Box::new(Self(self.0.clone())))
    }
}

struct QemuLink {
    child: Child,
    watchdog: Child,
    stream: UnixStream,
    decoder: Decoder,
    /// Son geçerli çerçeveden sonra gelen baytlar. Uçuş yazılımı çökerse nedeni buradadır.
    console: Vec<u8>,
    booted: bool,
}

impl QemuLink {
    fn start(image: &Path) -> Result<Self, LinkError> {
        if !image.exists() {
            return Err(LinkError::MissingImage(image.to_owned()));
        }
        // Soketi biz dinleriz, QEMU bağlanır: böylece başlangıçta yarış oluşmaz.
        static NEXT: std::sync::atomic::AtomicU32 = std::sync::atomic::AtomicU32::new(0);
        let n = NEXT.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
        let path = env::temp_dir().join(format!("cubesat-{}-{n}.sock", process::id()));
        let listener = UnixListener::bind(&path)?;
        let child = Command::new("qemu-system-aarch64")
            .args(["-machine", "raspi4b"])
            .args([
                "-no-reboot",
                "-display",
                "none",
                "-monitor",
                "none",
                "-serial",
                "chardev:fsw",
            ])
            .arg("-chardev")
            .arg(format!("socket,id=fsw,path={}", path.display()))
            .arg("-kernel")
            .arg(image)
            .stdin(Stdio::null())
            .spawn();
        let accepted = child.and_then(|mut child| match accept(&listener, &mut child) {
            Ok(stream) => Ok((child, stream)),
            Err(e) => {
                let _ = child.kill();
                let _ = child.wait();
                Err(e)
            }
        });
        let _ = fs::remove_file(&path);
        let (mut child, stream) = accepted?;
        let watchdog = match watch(&child) {
            Ok(watchdog) => watchdog,
            Err(e) => {
                let _ = child.kill();
                let _ = child.wait();
                return Err(e.into());
            }
        };
        Ok(Self {
            child,
            watchdog,
            stream,
            decoder: Decoder::new(),
            console: Vec::new(),
            booted: false,
        })
    }

    fn timeout(&self) -> LinkError {
        LinkError::Timeout {
            console: String::from_utf8_lossy(&self.console).into_owned(),
        }
    }
}

/// İkiz zorla kapatılırsa `Drop` çalışmaz ve QEMU geride kalır. Gözcünün girdisi bu sürece
/// bağlıdır: süreç nasıl biterse bitsin boru kapanır ve gözcü QEMU'yu durdurur.
fn watch(qemu: &Child) -> io::Result<Child> {
    Command::new("/bin/sh")
        .args(["-c", "trap '' INT HUP TERM; read _; kill -9 \"$0\""])
        .arg(qemu.id().to_string())
        .stdin(Stdio::piped())
        .stdout(Stdio::null())
        .stderr(Stdio::null())
        .spawn()
}

fn accept(listener: &UnixListener, child: &mut Child) -> io::Result<UnixStream> {
    listener.set_nonblocking(true)?;
    let start = Instant::now();
    loop {
        match listener.accept() {
            Ok((stream, _)) => {
                stream.set_nonblocking(false)?;
                return Ok(stream);
            }
            Err(e) if e.kind() != io::ErrorKind::WouldBlock => return Err(e),
            Err(_) => {}
        }
        if let Some(status) = child.try_wait()? {
            return Err(io::Error::other(format!("QEMU erken kapandı: {status}")));
        }
        if start.elapsed() > REPLY_TIMEOUT {
            return Err(io::Error::other("QEMU seri hatta bağlanmadı"));
        }
        std::thread::sleep(Duration::from_millis(5));
    }
}

impl FswLink for QemuLink {
    fn exchange(&mut self, input: &CycleInput) -> Result<CycleOutput, LinkError> {
        let mut frame = [0; MAX_FRAME];
        let n = encode(input, &mut frame).expect("çevrim girdisi MAX_FRAME'e sığar");
        // Açılışta UART henüz dinlenmiyor olabilir; ilk çerçeve yanıt gelene dek yinelenir.
        // Uçuş yazılımı aynı seq'i ikinci kez işlemez, yalnızca son yanıtını tekrarlar.
        let resend = if self.booted {
            REPLY_TIMEOUT
        } else {
            Duration::from_millis(250)
        };
        let mut telemetry = Packets::new();
        let deadline = Instant::now()
            + if self.booted {
                REPLY_TIMEOUT
            } else {
                BOOT_TIMEOUT
            };
        while Instant::now() < deadline {
            self.stream.write_all(&frame[..n])?;
            let resend_at = Instant::now() + resend;
            while let Some(left) = resend_at.checked_duration_since(Instant::now()) {
                self.stream
                    .set_read_timeout(Some(left.max(Duration::from_millis(1))))?;
                let mut buf = [0; 512];
                let got = match self.stream.read(&mut buf) {
                    Ok(0) => return Err(self.timeout()),
                    Ok(got) => got,
                    Err(e)
                        if matches!(
                            e.kind(),
                            io::ErrorKind::WouldBlock | io::ErrorKind::TimedOut
                        ) =>
                    {
                        break;
                    }
                    Err(e) => return Err(e.into()),
                };
                if self.console.len() < 16_384 {
                    self.console.extend_from_slice(&buf[..got]);
                }
                for (i, &byte) in buf[..got].iter().enumerate() {
                    // Çözülemeyen parçalar RTEMS'in düz metnidir; eski yanıtlar yineleme artığıdır.
                    let message = self.decoder.push(byte);
                    if let Some(Ok(_)) = message {
                        self.console.clear();
                        self.console.extend_from_slice(&buf[i + 1..got]);
                    }
                    match message {
                        Some(Ok(Downlink::Telemetry(packet))) => {
                            telemetry.push(packet);
                        }
                        Some(Ok(Downlink::Actuator(actuator)))
                            if actuator.seq == input.sensors.seq =>
                        {
                            self.booted = true;
                            return Ok(CycleOutput {
                                actuator,
                                telemetry,
                            });
                        }
                        // Eski yanıt: önünde gelen telemetri de eskidir.
                        Some(Ok(Downlink::Actuator(_))) => telemetry = Packets::new(),
                        _ => {}
                    }
                }
            }
        }
        Err(self.timeout())
    }
}

impl Drop for QemuLink {
    fn drop(&mut self) {
        // Önce gözcü: QEMU'nun numarası boşa çıktıktan sonra başka bir sürece dokunmasın.
        let _ = self.watchdog.kill();
        let _ = self.watchdog.wait();
        let _ = self.child.kill();
        let _ = self.child.wait();
    }
}
