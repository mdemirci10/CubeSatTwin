//! `fsw-core`'un RTEMS kabuğu. Projedeki tüm `unsafe` kod burada ve `init.c`'dedir.
#![no_std]

use core::ffi::{c_int, c_void};
use core::fmt::Write;
use core::marker::PhantomData;
use core::mem::MaybeUninit;

use fsw_core::{
    Adcs, AdcsInput, AdcsOutput, Config, CycleOutput, Eps, EpsInput, EpsOutput, Fdir, FdirInput,
    FdirOutput, Schedule, Store, Tasks, Tmtc, TmtcInput, TmtcOutput,
};
use twin_protocol::{CycleInput, Decoder, Downlink, MAX_FRAME, encode};

unsafe extern "C" {
    fn read(fd: c_int, buf: *mut c_void, count: usize) -> isize;
    fn write(fd: c_int, buf: *const c_void, count: usize) -> isize;
    // `init.c`. Hepsi hatada RTEMS'in ölümcül hata yoluna girer.
    fn fsw_fatal(text: *const u8, len: usize) -> !;
    fn fsw_send(queue: u32, message: *const c_void, size: usize);
    fn fsw_receive(queue: u32, message: *mut c_void, size: usize, timeout_ms: u32);
}

// `init.c` ile aynı olmalı.
const QUEUE_COUNT: u32 = 8;
const MESSAGE_SIZE: usize = 1024;
/// LINK bir görevin yanıtını en çok bu kadar bekler; aşılırsa görev takılmış demektir.
const REPLY_TIMEOUT_MS: u32 = 1_000;

/// Bir iletilik RTEMS kuyruğu. İletiler değer olarak kopyalanır, görevler bellek paylaşmaz.
struct Queue<T> {
    index: u32,
    message: PhantomData<fn(T) -> T>,
}

impl<T: Copy> Queue<T> {
    /// # Safety
    /// Aynı `index` ile başka tipte bir kuyruk oluşturulmamalı.
    const unsafe fn new(index: u32) -> Self {
        assert!(index < QUEUE_COUNT && size_of::<T>() <= MESSAGE_SIZE);
        Self {
            index,
            message: PhantomData,
        }
    }

    fn send(&self, message: &T) {
        // SAFETY: işaretçi ve boy `message`'a aittir; RTEMS iletiyi kopyalar.
        unsafe { fsw_send(self.index, (&raw const *message).cast(), size_of::<T>()) }
    }

    /// `timeout_ms` 0 ise süresiz bekler.
    fn receive(&self, timeout_ms: u32) -> T {
        let mut message = MaybeUninit::<T>::uninit();
        // SAFETY: bu kuyruğa yalnızca `send` ile, aynı tipten ve aynı boyda ileti yazılır
        // (`new` sözleşmesi). `fsw_receive` ancak iletinin tamamı kopyalanınca döner.
        unsafe {
            fsw_receive(
                self.index,
                message.as_mut_ptr().cast(),
                size_of::<T>(),
                timeout_ms,
            );
            message.assume_init()
        }
    }
}

/// Ayrı bir RTEMS görevinde çalışan iş: girdi ve çıktı kuyruğu.
struct Worker<I, O> {
    input: Queue<I>,
    output: Queue<O>,
}

impl<I: Copy, O: Copy> Worker<I, O> {
    /// # Safety
    /// Her `n` yalnızca bir kez kullanılmalı.
    const unsafe fn new(n: u32) -> Self {
        // SAFETY: `n` tek olduğundan `2n` ve `2n + 1` de tektir.
        unsafe {
            Self {
                input: Queue::new(2 * n),
                output: Queue::new(2 * n + 1),
            }
        }
    }

    /// LINK tarafı: işi verir ve bitmesini bekler.
    fn call(&self, input: I) -> O {
        self.input.send(&input);
        self.output.receive(REPLY_TIMEOUT_MS)
    }

    /// Görev tarafı: iş geldikçe çalışır.
    fn serve(&self, mut run: impl FnMut(&I) -> O) -> ! {
        loop {
            let input = self.input.receive(0);
            self.output.send(&run(&input));
        }
    }
}

// SAFETY: 0, 1, 2 ve 3 birer kez kullanılır.
static ADCS: Worker<AdcsInput, AdcsOutput> = unsafe { Worker::new(0) };
static FDIR: Worker<FdirInput, FdirOutput> = unsafe { Worker::new(1) };
static EPS: Worker<EpsInput, EpsOutput> = unsafe { Worker::new(2) };
static TMTC: Worker<TmtcInput, TmtcOutput> = unsafe { Worker::new(3) };

struct RtemsTasks;

impl Tasks for RtemsTasks {
    fn adcs(&mut self, input: AdcsInput) -> AdcsOutput {
        ADCS.call(input)
    }

    fn eps(&mut self, input: EpsInput) -> EpsOutput {
        EPS.call(input)
    }

    fn fdir(&mut self, input: FdirInput) -> FdirOutput {
        FDIR.call(input)
    }

    fn tmtc(&mut self, input: TmtcInput) -> TmtcOutput {
        TMTC.call(input)
    }
}

// Görev gövdeleri. C sınırından yalnızca tamsayı geçer.

#[unsafe(no_mangle)]
pub extern "C" fn fsw_adcs(_: usize) -> ! {
    let mut adcs = Adcs::new(Config::default());
    ADCS.serve(|input| adcs.run(input))
}

#[unsafe(no_mangle)]
pub extern "C" fn fsw_fdir(_: usize) -> ! {
    let mut fdir = Fdir::new(Config::default());
    FDIR.serve(|input| fdir.run(input))
}

#[unsafe(no_mangle)]
pub extern "C" fn fsw_eps(_: usize) -> ! {
    let mut eps = Eps::new(Config::default());
    EPS.serve(|input| eps.run(input))
}

#[unsafe(no_mangle)]
pub extern "C" fn fsw_tmtc(_: usize) -> ! {
    static mut STORE: Store = Store::new();
    let store = &raw mut STORE;
    // SAFETY: `init.c` bu görevi bir kez başlatır ve bellek yalnızca bu işlevde görünür.
    let mut tmtc = Tmtc::new(unsafe { &mut *store });
    TMTC.serve(|input| tmtc.run(input))
}

/// Çerçeve alır, çevrimi yürütür, yanıtı gönderir.
#[unsafe(no_mangle)]
pub extern "C" fn fsw_link(fd: usize) -> ! {
    let fd = c_int::try_from(fd).expect("geçersiz dosya numarası");
    let mut schedule = Schedule::new();
    let mut decoder = Decoder::new();
    let mut last: Option<CycleOutput> = None;
    let mut buf = [0u8; MAX_FRAME];
    loop {
        // SAFETY: `buf` yazılabilir ve uzunluğu doğrudur.
        let n = unsafe { read(fd, buf.as_mut_ptr().cast(), buf.len()) };
        let n = usize::try_from(n).expect("seri hat okunamadı");
        for &byte in &buf[..n] {
            // Bozuk çerçeve atlanır; karşı taraf yanıt gelmezse yineler.
            let Some(Ok(input)) = decoder.push::<CycleInput>(byte) else {
                continue;
            };
            // Yinelenen çerçeve ikinci kez işlenmez: süzgeç durumu kayar, telekomut yinelenirdi.
            let output = match last {
                Some(l) if l.actuator.seq == input.sensors.seq => l,
                _ => schedule.run(&input, &mut RtemsTasks),
            };
            last = Some(output);
            for packet in output.telemetry.iter() {
                send(fd, &Downlink::Telemetry(*packet));
            }
            send(fd, &Downlink::Actuator(output.actuator));
        }
    }
}

fn send(fd: c_int, message: &Downlink) {
    let mut out = [0u8; MAX_FRAME];
    let n = encode(message, &mut out).expect("ileti MAX_FRAME'e sığar");
    let mut rest = &out[..n];
    while !rest.is_empty() {
        // SAFETY: `rest` geçerli bir dilimdir.
        let written = unsafe { write(fd, rest.as_ptr().cast(), rest.len()) };
        rest = &rest[usize::try_from(written).expect("seri hatta yazılamadı")..];
    }
}

/// Panik iletisini bellek ayırmadan biriktirir; sığmayan kısım kesilir.
struct Message {
    buf: [u8; 200],
    len: usize,
}

impl Write for Message {
    fn write_str(&mut self, s: &str) -> core::fmt::Result {
        let n = s.len().min(self.buf.len() - self.len);
        self.buf[self.len..self.len + n].copy_from_slice(&s.as_bytes()[..n]);
        self.len += n;
        Ok(())
    }
}

#[panic_handler]
fn panic(info: &core::panic::PanicInfo) -> ! {
    let mut msg = Message {
        buf: [0; 200],
        len: 0,
    };
    let _ = write!(msg, "{info}");
    // SAFETY: `msg` çağrı boyunca yaşar.
    unsafe { fsw_fatal(msg.buf.as_ptr(), msg.len) }
}
