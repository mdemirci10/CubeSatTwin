//! Simülasyon ile uçuş yazılımı arasındaki hat ve telsizden geçen paketler ([`pus`]).
//!
//! Çerçeve: `0x00 | COBS(postcard(mesaj) + CRC16) | 0x00`. Baştaki sıfır, RTEMS'in aynı
//! UART'a yazdığı düz metni çerçeveden ayırır; böylece tek hat hem veri hem log taşır.
#![no_std]
#![forbid(unsafe_code)]

pub mod pus;

use pus::Packet;

use crc::{CRC_16_IBM_3740, Crc};
use serde::{Deserialize, Serialize, de::DeserializeOwned};

/// Kodlanmış bir çerçevenin (sınır baytları dahil) en büyük boyu.
pub const MAX_FRAME: usize = 320;
/// Kodlama her 254 baytta bir bayt ekler; iki sınır baytıyla birlikte `MAX_FRAME`'e sığar.
const MAX_PAYLOAD: usize = 300;
const CRC: Crc<u16> = Crc::<u16>::new(&CRC_16_IBM_3740);

/// Uydunun ölçebildiği her şey. Gerçek durum bilinçli olarak burada yoktur.
///
/// Ölçümler f32'dir: gerçek sensörlerin çözünürlüğünden incedir ve hattı kısaltır.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct SensorFrame {
    pub seq: u32,
    /// GPS zamanı: J2000'den (2000-01-01 12:00 UTC) beri geçen mikrosaniye.
    pub time_us: u64,
    /// Gövde ekseninde manyetik alan, tesla.
    pub mag_t: [f32; 3],
    /// Jiroskop (gövde), rad/s.
    pub gyro: [f32; 3],
    /// Gövde ekseninde Güneş yönü; gölgede yoktur.
    pub sun: Option<[f32; 3]>,
    /// GPS konumu (m) ve hızı (m/s), ECI.
    pub position: [f32; 3],
    pub velocity: [f32; 3],
    /// Tepki tekerlerinin hızı, rad/s.
    pub wheel_speed: [f32; 3],
    pub battery_v: f32,
    /// Batarya akımı, A; şarjda pozitif.
    pub battery_a: f32,
    /// Batarya ve gövde sıcaklığı, °C.
    pub battery_c: f32,
    pub body_c: f32,
    /// Telsizin gönderme tamponunda bekleyen bayt.
    pub radio_backlog: u16,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum Mode {
    Boot,
    /// Manyetik tork çubuklarıyla dönüş söndürme.
    Detumble,
    /// Paneller Güneş'e; batarya doldurulur.
    Sun,
    /// Kamera Dünya'ya, paneller olabildiğince Güneş'e; faydalı yük çalışır.
    Nadir,
    /// Arıza var; faydalı yük kapalı.
    Safe,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum Fault {
    /// Manyetometre bir süredir geçerli ölçüm vermiyor.
    Magnetometer,
    /// Kontrolcünün çıktısı sınır dışı veya sayı değil.
    Control,
    /// Batarya kritik düzeyin altında.
    LowBattery,
    /// Bataryanın gerilimi veya akımı bir süredir ölçülemiyor.
    BatterySensor,
    /// Batarya izin verilen sıcaklık aralığının dışında.
    BatteryTemperature,
    /// Teker komutu izlemiyor.
    Wheel,
    /// Jiroskop, Güneş ve manyetik alan ölçümleriyle çelişiyor.
    Gyro,
    /// Arıza değil: güvenli modu yer istasyonu istedi.
    GroundCommand,
}

#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct ActuatorFrame {
    /// Yanıtlanan [`SensorFrame::seq`].
    pub seq: u32,
    pub mode: Mode,
    /// Gövde ekseninde istenen manyetik moment, A·m².
    pub dipole_am2: [f32; 3],
    /// Tekerlere verilecek motor torku, N·m.
    pub wheel_torque_nm: [f32; 3],
    /// Faydalı yükün güç anahtarı.
    pub payload_on: bool,
    /// Batarya ısıtıcısının güç anahtarı.
    pub heater_on: bool,
    /// Uçuş yazılımının kestirdiği dönüş hızı, rad/s.
    pub rate_estimate: f32,
}

/// 1 Hz durum telemetrisi; telsizden PUS 3/25 paketinde gider.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct Housekeeping {
    /// Üretildiği kontrol çevrimi, 0'dan başlar.
    pub cycle: u32,
    pub mode: Mode,
    pub fault: Option<Fault>,
    /// Açılıştan beri gelen geçersiz manyetometre ölçümü sayısı.
    pub invalid_measurements: u32,
    /// Uçuş yazılımının kestirdiği batarya doluluğu, 0–1.
    pub battery_soc: f32,
    /// Bataryanın ölçülen gerilimi (V) ve akımı (A, şarjda pozitif).
    pub battery_v: f32,
    pub battery_a: f32,
    /// Açılıştan beri bataryaya giren net yük, Ah: akımın saniyede bir toplanması.
    pub battery_charge_ah: f32,
    /// Süzülmüş batarya sıcaklığı, °C; ölçülemiyorsa yoktur.
    pub battery_c: Option<f32>,
    /// Batarya ısıtıcısının anahtarı; ısıtıcının gerçekten çalıştığını göstermez.
    pub heater_on: bool,
    /// GPS konumu (ECI), m.
    pub position: [f32; 3],
    /// Kestirilen yönelim: gövdeden ECI'ye kuaterniyon `[x, y, z, w]`. Başlatılmadıysa yoktur.
    pub attitude: Option<[f32; 4]>,
    /// Yönelinen hedeften kestirilen sapma, rad; yönelme yoksa yoktur.
    pub pointing_error: Option<f32>,
    /// Jiroskopun Güneş ve manyetik alan ölçümleriyle uyumsuzluğu; büyürse arıza sayılır.
    pub sensor_disagreement: f32,
    /// Kestirilen jiroskop sapması, rad/s.
    pub gyro_bias: [f32; 3],
    /// Faydalı yük şu anda açık mı; yer istasyonu çalışmasına izin veriyor mu?
    pub payload_on: bool,
    pub payload_enabled: bool,
    /// Açılıştan beri kabul edilen ve reddedilen telekomut sayısı.
    pub accepted_commands: u16,
    pub rejected_commands: u16,
    /// Açılıştan beri belleğe yazılan ve hâlâ bellekte olan kayıt sayısı.
    pub records: u32,
    pub stored_records: u16,
    pub runs: TaskRuns,
}

/// Görevlerin açılıştan beri kaç kez çalıştığı; her görev kendi sayacını tutar.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct TaskRuns {
    pub adcs: u32,
    pub fdir: u32,
    pub eps: u32,
    pub tmtc: u32,
}

/// Bir çevrimin girdisi: ölçümler ve varsa telsizin o arada aldığı telekomut.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct CycleInput {
    pub sensors: SensorFrame,
    pub telecommand: Option<Packet>,
}

/// Uçuş yazılımından gelen her şey. `Actuator` çevrimin son çerçevesidir.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub enum Downlink {
    Actuator(ActuatorFrame),
    /// Telsize verilen telemetri paketi.
    Telemetry(Packet),
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum FrameError {
    TooLong,
    Corrupt,
}

/// `msg` çerçevesini `out` içine yazar ve uzunluğunu döner.
pub fn encode<T: Serialize>(msg: &T, out: &mut [u8; MAX_FRAME]) -> Result<usize, FrameError> {
    let mut raw = [0u8; MAX_PAYLOAD];
    let n = postcard::to_slice(msg, &mut raw[..MAX_PAYLOAD - 2])
        .map_err(|_| FrameError::TooLong)?
        .len();
    let crc = CRC.checksum(&raw[..n]).to_le_bytes();
    raw[n..n + 2].copy_from_slice(&crc);
    out[0] = 0;
    let len = cobs::encode(&raw[..n + 2], &mut out[1..MAX_FRAME - 1]);
    out[len + 1] = 0;
    Ok(len + 2)
}

/// Bayt bayt beslenen çözücü. Bozuk girdi hata döner, asla panik yaratmaz.
pub struct Decoder {
    buf: [u8; MAX_FRAME],
    len: usize,
    overflow: bool,
}

impl Default for Decoder {
    fn default() -> Self {
        Self::new()
    }
}

impl Decoder {
    pub const fn new() -> Self {
        Self {
            buf: [0; MAX_FRAME],
            len: 0,
            overflow: false,
        }
    }

    /// Çerçeve tamamlanınca `Some` döner. Boş çerçeveler (art arda sıfırlar) atlanır.
    pub fn push<T: DeserializeOwned>(&mut self, byte: u8) -> Option<Result<T, FrameError>> {
        if byte != 0 {
            if self.len < MAX_FRAME {
                self.buf[self.len] = byte;
                self.len += 1;
            } else {
                self.overflow = true;
            }
            return None;
        }
        let len = core::mem::take(&mut self.len);
        if core::mem::take(&mut self.overflow) {
            return Some(Err(FrameError::TooLong));
        }
        (len > 0).then(|| parse(&self.buf[..len]))
    }
}

fn parse<T: DeserializeOwned>(frame: &[u8]) -> Result<T, FrameError> {
    let mut raw = [0u8; MAX_FRAME];
    let n = cobs::decode(frame, &mut raw)
        .map_err(|_| FrameError::Corrupt)?
        .frame_size();
    let (body, crc) = raw[..n]
        .split_last_chunk::<2>()
        .ok_or(FrameError::Corrupt)?;
    if CRC.checksum(body) != u16::from_le_bytes(*crc) {
        return Err(FrameError::Corrupt);
    }
    postcard::from_bytes(body).map_err(|_| FrameError::Corrupt)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn sample(seq: u32) -> SensorFrame {
        SensorFrame {
            seq,
            time_us: seq as u64 * 100_000,
            mag_t: [2.5e-5, -1e-9, 0.0],
            gyro: [0.01, -0.02, 0.0],
            sun: Some([0.0, 1.0, 0.0]),
            position: [6.8e6, -1.0e5, 3.0],
            velocity: [1.0, 7.6e3, -20.0],
            wheel_speed: [100.0, -3.0, 0.5],
            battery_v: 7.6,
            battery_a: -0.4,
            battery_c: 12.5,
            body_c: -3.0,
            radio_backlog: 300,
        }
    }

    #[test]
    fn frame_survives_surrounding_console_text() {
        let mut out = [0; MAX_FRAME];
        let mut dec = Decoder::new();
        let mut good = 0;
        for seq in 0..500 {
            for b in b"RTEMS 6.3 *** boot\r\n" {
                assert!(dec.push::<SensorFrame>(*b).is_none());
            }
            let n = encode(&sample(seq), &mut out).unwrap();
            for b in &out[..n] {
                if let Some(Ok(m)) = dec.push::<SensorFrame>(*b) {
                    assert_eq!(m, sample(seq));
                    good += 1;
                }
            }
        }
        assert_eq!(good, 500);
    }

    /// Sayaçlar büyüdükçe ileti uzar; uzun bir görevin sonunda da çerçeveye sığmalı.
    #[test]
    fn the_longest_messages_fit_in_a_frame() {
        let mut out = [0; MAX_FRAME];
        let sensors = SensorFrame {
            time_us: u64::MAX,
            radio_backlog: u16::MAX,
            ..sample(u32::MAX)
        };
        let input = CycleInput {
            sensors,
            telecommand: Packet::new(&[0x55; pus::MAX_PACKET]),
        };
        encode(&input, &mut out).unwrap();
        let telemetry = Downlink::Telemetry(input.telecommand.unwrap());
        encode(&telemetry, &mut out).unwrap();
    }

    #[test]
    fn every_single_byte_corruption_is_rejected() {
        let mut out = [0; MAX_FRAME];
        let n = encode(&sample(7), &mut out).unwrap();
        for i in 1..n - 1 {
            for flip in 1..=255u8 {
                let mut bad = out;
                bad[i] ^= flip;
                let mut dec = Decoder::new();
                for b in &bad[..n] {
                    assert!(
                        !matches!(dec.push::<SensorFrame>(*b), Some(Ok(_))),
                        "bayt {i}"
                    );
                }
            }
        }
    }

    #[test]
    fn random_garbage_never_panics_and_decoder_recovers() {
        let mut dec = Decoder::new();
        let mut x = 0x1234_5678u32;
        for _ in 0..300_000 {
            x ^= x << 13;
            x ^= x >> 17;
            x ^= x << 5;
            let _ = dec.push::<ActuatorFrame>(x as u8);
        }
        let mut out = [0; MAX_FRAME];
        let n = encode(&sample(1), &mut out).unwrap();
        let ok = out[..n]
            .iter()
            .any(|b| matches!(dec.push::<SensorFrame>(*b), Some(Ok(_))));
        assert!(ok);
    }
}
