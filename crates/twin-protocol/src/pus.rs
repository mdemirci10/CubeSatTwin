//! Telsizden geçen CCSDS uzay paketleri: ECSS PUS-C (ECSS-E-ST-70-41C) servislerinin alt kümesi.
//!
//! | Servis | Telekomut | Telemetri |
//! |---|---|---|
//! | 1 Doğrulama | | 1/1 kabul, 1/2 ret, 1/7 tamamlandı |
//! | 3 Durum | | 3/25 periyodik durum |
//! | 5 Olay | | 5/1 bilgi, 5/4 ağır |
//! | 8 İşlev | 8/1 işlevi çalıştır | |
//! | 15 Saklama | 15/9 zaman aralığındaki kayıtları indir | saklanan 3/25 ve 5/x paketleri |
//! | 17 Deneme | 17/1 orada mısın | 17/2 buradayım |
//!
//! Başlıklar ve sağlama standarttır. Durum ve olay verisinin içi `postcard` ile yazılır; bu
//! kısım göreve özgüdür, hazır bir yer yazılımı onu ayrıca tanımadan çözemez.
//!
//! Saklanan paketler ayrı bir kimlik ([`RECORD_APID`]) ve kesintisiz sıra sayısı taşır: canlı
//! akışla karışmazlar ve yer, hangi kaydın eksik olduğunu sıra sayısından bilir.

use core::fmt;

use arbitrary_int::{u11, u14};
use serde::de::Visitor;
use serde::{Deserialize, Deserializer, Serialize, Serializer};
use spacepackets::ecss::tc::{
    AckFlags, GenericPusTcSecondaryHeader, PusTcCreator, PusTcReader, PusTcSecondaryHeader,
};
use spacepackets::ecss::tm::{PusTmCreator, PusTmReader, PusTmSecondaryHeader};
use spacepackets::ecss::{CreatorConfig, MessageTypeId, PusPacket};
use spacepackets::time::cds::{CdsBase, CdsTime};
use spacepackets::{CcsdsPacket, SpHeader};

use crate::{Fault, Housekeeping, Mode};

/// Uydunun paketlerdeki kimliği (APID).
pub const APID: u16 = 0x2A;
/// Bellekten indirilen kayıtların kimliği.
pub const RECORD_APID: u16 = 0x2B;
/// En büyük paket boyu; en uzun durum telemetrisi sığar.
pub const MAX_PACKET: usize = 148;
/// Bir TMTC çalışmasının üretebileceği en çok paket: durum, iki olay ve bir komutun üç yanıtı.
pub const MAX_PACKETS: usize = 6;
/// Durum telemetrisindeki yapı numarası (SID).
const HOUSEKEEPING_ID: u8 = 1;
/// Uydudaki tek kayıt belleğinin numarası.
const STORE_ID: u8 = 1;
/// CDS zaman damgası: 1958'den beri gün (16 bit) ve günün milisaniyesi.
const TIME_LEN: usize = 7;
/// Verisiz paketler: başlıklar ve sağlama.
const SHORTEST_TELECOMMAND: usize = 6 + 5 + 2;
const SHORTEST_TELEMETRY: usize = 6 + 7 + TIME_LEN + 2;
/// 1958-01-01 ile 2000-01-01 arası gün.
const DAYS_1958_TO_2000: u64 = 15_340;
const DAY_MS: u64 = 86_400_000;

/// Telsizden geçen bir paketin baytları.
#[derive(Clone, Copy, PartialEq, Eq)]
pub struct Packet {
    len: u8,
    bytes: [u8; MAX_PACKET],
}

impl Packet {
    pub const EMPTY: Self = Self {
        len: 0,
        bytes: [0; MAX_PACKET],
    };

    /// Paket çok uzunsa `None`.
    pub fn new(data: &[u8]) -> Option<Self> {
        let mut bytes = [0; MAX_PACKET];
        bytes.get_mut(..data.len())?.copy_from_slice(data);
        Some(Self {
            len: data.len() as u8,
            bytes,
        })
    }

    pub fn as_bytes(&self) -> &[u8] {
        &self.bytes[..usize::from(self.len)]
    }

    /// `write`, paketi tampona yazıp uzunluğunu döner.
    fn write_with<E: fmt::Debug>(write: impl FnOnce(&mut [u8]) -> Result<usize, E>) -> Self {
        let mut bytes = [0; MAX_PACKET];
        let len = write(&mut bytes).expect("paket MAX_PACKET'e sığar");
        Self {
            len: len as u8,
            bytes,
        }
    }
}

impl fmt::Debug for Packet {
    fn fmt(&self, f: &mut fmt::Formatter) -> fmt::Result {
        f.write_str("Packet(")?;
        for b in self.as_bytes() {
            write!(f, "{b:02x}")?;
        }
        f.write_str(")")
    }
}

impl Serialize for Packet {
    fn serialize<S: Serializer>(&self, s: S) -> Result<S::Ok, S::Error> {
        s.serialize_bytes(self.as_bytes())
    }
}

impl<'de> Deserialize<'de> for Packet {
    fn deserialize<D: Deserializer<'de>>(d: D) -> Result<Self, D::Error> {
        struct Bytes;
        impl<'de> Visitor<'de> for Bytes {
            type Value = Packet;

            fn expecting(&self, f: &mut fmt::Formatter) -> fmt::Result {
                write!(f, "en çok {MAX_PACKET} bayt")
            }

            fn visit_bytes<E: serde::de::Error>(self, v: &[u8]) -> Result<Packet, E> {
                Packet::new(v).ok_or_else(|| E::invalid_length(v.len(), &self))
            }
        }
        d.deserialize_bytes(Bytes)
    }
}

/// Bir çevrimde üretilen paketler, gönderilme sırasıyla.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Packets([Option<Packet>; MAX_PACKETS]);

impl Packets {
    /// Yer kalmadıysa paket atılır ve `false` döner.
    pub fn push(&mut self, packet: Packet) -> bool {
        let free = self.0.iter_mut().find(|slot| slot.is_none());
        free.map(|slot| *slot = Some(packet)).is_some()
    }

    pub fn iter(&self) -> impl Iterator<Item = &Packet> {
        self.0.iter().flatten()
    }

    pub const fn new() -> Self {
        Self([None; MAX_PACKETS])
    }

    pub fn is_empty(&self) -> bool {
        self.0[0].is_none()
    }
}

/// Uydunun anladığı komutlar. 8/1 işlevlerinin numarası [`Telecommand::function`]'dadır.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Telecommand {
    /// 17/1: hattı dener.
    Ping,
    /// Yeni komuta kadar güvenli modda kal.
    EnterSafeMode,
    /// Yerin istediği güvenli modu bitir; arıza varsa uydu yine güvenli modda kalır.
    LeaveSafeMode,
    EnablePayload,
    DisablePayload,
    /// Kendiliğinden kalkmayan arızaları sil. Arıza sürüyorsa yeniden bulunur.
    ClearFaults,
    /// 15/9: bu aralıktaki (uçlar dahil) kayıtları indir. J2000'den beri mikrosaniye,
    /// milisaniye çözünürlükle. Süren bir indirmenin yerine geçer.
    Retrieve {
        from_us: u64,
        to_us: u64,
    },
}

impl Telecommand {
    /// Operatörün verdiği komutlar; indirmeyi yer yazılımı kendisi ister.
    pub const ALL: [Self; 6] = [
        Self::Ping,
        Self::EnterSafeMode,
        Self::LeaveSafeMode,
        Self::EnablePayload,
        Self::DisablePayload,
        Self::ClearFaults,
    ];

    fn function(self) -> Option<u8> {
        match self {
            Self::Ping | Self::Retrieve { .. } => None,
            Self::EnterSafeMode => Some(1),
            Self::LeaveSafeMode => Some(2),
            Self::EnablePayload => Some(3),
            Self::DisablePayload => Some(4),
            Self::ClearFaults => Some(5),
        }
    }

    /// `sequence` paketin 14 bitlik sıra sayısıdır; yanıtlar onunla eşleşir.
    pub fn encode(self, sequence: u16) -> Packet {
        let mut data = [0; 1 + 2 * TIME_LEN];
        let (service, subtype, len) = if let Self::Retrieve { from_us, to_us } = self {
            data[0] = STORE_ID;
            data[1..=TIME_LEN].copy_from_slice(&stamp(from_us));
            data[1 + TIME_LEN..].copy_from_slice(&stamp(to_us));
            (15, 9, data.len())
        } else if let Some(function) = self.function() {
            data[0] = function;
            (8, 1, 1)
        } else {
            (17, 1, 0)
        };
        let ack = AckFlags::builder()
            .with_acceptance(true)
            .with_start(false)
            .with_progress(false)
            .with_completion(true)
            .build();
        let creator = PusTcCreator::new(
            header(APID, sequence),
            PusTcSecondaryHeader::new(MessageTypeId::new(service, subtype), ack, 0),
            &data[..len],
            CreatorConfig::default(),
        );
        Packet::write_with(|buf| creator.write_to_slice(buf))
    }
}

/// Bir telekomutun kimliği: paketin ilk dört baytı. Yanıtlar bunu geri gönderir.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct RequestId([u8; 4]);

impl RequestId {
    /// Paket başlığı okunamayacak kadar kısaysa `None`.
    pub fn of(packet: &Packet) -> Option<Self> {
        packet.as_bytes().first_chunk().copied().map(Self)
    }
}

/// Reddedilme nedeni; 1/2 paketinde numarasıyla gider.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Rejection {
    /// Uzunluk, sürüm veya sağlama hatalı.
    Malformed = 1,
    WrongApid = 2,
    UnknownService = 3,
    UnknownFunction = 4,
    /// Kayıt belleği veya zaman aralığı geçersiz.
    InvalidRange = 5,
}

/// Çözülmüş telekomut ve istediği yanıtlar.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Request {
    pub command: Telecommand,
    pub report_acceptance: bool,
    pub report_completion: bool,
}

/// Uydu tarafı: gelen telekomutu denetler ve çözer.
pub fn decode_telecommand(packet: &Packet) -> Result<Request, Rejection> {
    if !has_declared_length(packet.as_bytes(), SHORTEST_TELECOMMAND) {
        return Err(Rejection::Malformed);
    }
    let tc = PusTcReader::new(packet.as_bytes()).map_err(|_| Rejection::Malformed)?;
    if !tc.is_tc() {
        return Err(Rejection::Malformed);
    }
    if tc.apid().value() != APID {
        return Err(Rejection::WrongApid);
    }
    let command = match (
        PusPacket::service_type_id(&tc),
        PusPacket::message_subtype_id(&tc),
    ) {
        (17, 1) if tc.user_data().is_empty() => Telecommand::Ping,
        (8, 1) => {
            let known = |c: &Telecommand| c.function().is_some_and(|f| tc.user_data() == [f]);
            let command = Telecommand::ALL.into_iter().find(known);
            command.ok_or(Rejection::UnknownFunction)?
        }
        (15, 9) => retrieval(tc.user_data()).ok_or(Rejection::InvalidRange)?,
        _ => return Err(Rejection::UnknownService),
    };
    Ok(Request {
        command,
        report_acceptance: tc.ack_flags().acceptance(),
        report_completion: tc.ack_flags().completion(),
    })
}

fn retrieval(data: &[u8]) -> Option<Telecommand> {
    let (store, range) = data.split_first()?;
    let (from, to) = range.split_at_checked(TIME_LEN)?;
    let (from_us, to_us) = (time_of(from)?, time_of(to)?);
    let valid = *store == STORE_ID && to.len() == TIME_LEN && from_us <= to_us;
    valid.then_some(Telecommand::Retrieve { from_us, to_us })
}

/// J2000'den beri mikrosaniyenin CDS damgası.
fn stamp(time_us: u64) -> [u8; TIME_LEN] {
    // J2000 öğlen başlar.
    let ms = time_us / 1_000 + DAY_MS / 2;
    let days = DAYS_1958_TO_2000 + ms / DAY_MS;
    let mut stamp = [0; TIME_LEN];
    CdsTime::new_with_u16_days(days as u16, (ms % DAY_MS) as u32)
        .write_to_slice(&mut stamp)
        .expect("zaman damgası 7 bayttır");
    stamp
}

fn time_of(stamp: &[u8]) -> Option<u64> {
    let stamp = CdsTime::from_bytes_with_u16_days(stamp).ok()?;
    let days = u64::from(stamp.ccsds_days()).checked_sub(DAYS_1958_TO_2000)?;
    let ms = (days * DAY_MS + u64::from(stamp.ms_of_day())).checked_sub(DAY_MS / 2)?;
    Some(ms * 1_000)
}

/// Uydunun kendiliğinden bildirdiği değişiklikler.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum Event {
    ModeChanged { from: Mode, to: Mode },
    FaultRaised(Fault),
    FaultCleared(Fault),
}

impl Event {
    /// Operatörün bakması gereken olay mı?
    pub fn is_severe(self) -> bool {
        matches!(self, Self::FaultRaised(f) if f != Fault::GroundCommand)
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Telemetry {
    Accepted(RequestId),
    Rejected(RequestId, Rejection),
    Completed(RequestId),
    Housekeeping(Housekeeping),
    Event(Event),
    Pong,
}

/// Çözülmüş telemetri paketi.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Report {
    /// Bellekten indirilmiş kayıt mı, canlı telemetri mi?
    pub recorded: bool,
    /// 14 bitlik sıra sayısı; aradaki boşluk kayıp paket demektir. Kayıtlar ayrı sayılır.
    pub sequence: u16,
    /// Uydunun saati, J2000'den beri mikrosaniye (milisaniye çözünürlükle).
    pub time_us: u64,
    pub telemetry: Telemetry,
}

impl Telemetry {
    fn message_type(&self) -> (u8, u8) {
        match self {
            Self::Accepted(_) => (1, 1),
            Self::Rejected(..) => (1, 2),
            Self::Completed(_) => (1, 7),
            Self::Housekeeping(_) => (3, 25),
            Self::Event(e) if e.is_severe() => (5, 4),
            Self::Event(_) => (5, 1),
            Self::Pong => (17, 2),
        }
    }
}

/// Uydu tarafı: paketleri numaralandırarak yazar.
#[derive(Clone, Copy, Debug)]
pub struct TelemetryWriter {
    apid: u16,
    sequence: u16,
    /// PUS, her ileti türünü ayrıca sayar.
    counters: [((u8, u8), u16); 7],
}

impl Default for TelemetryWriter {
    fn default() -> Self {
        Self {
            apid: APID,
            sequence: 0,
            counters: [((0, 0), 0); 7],
        }
    }
}

impl TelemetryWriter {
    /// Belleğe yazılacak paketler için.
    pub fn for_records() -> Self {
        Self {
            apid: RECORD_APID,
            ..Self::default()
        }
    }

    pub fn write(&mut self, telemetry: &Telemetry, time_us: u64) -> Packet {
        let kind = telemetry.message_type();
        let mut data = [0u8; MAX_PACKET];
        let used = match telemetry {
            Telemetry::Accepted(id) | Telemetry::Completed(id) => {
                data[..4].copy_from_slice(&id.0);
                4
            }
            Telemetry::Rejected(id, reason) => {
                data[..4].copy_from_slice(&id.0);
                data[4] = *reason as u8;
                5
            }
            Telemetry::Housekeeping(hk) => {
                data[0] = HOUSEKEEPING_ID;
                1 + body(hk, &mut data[1..])
            }
            Telemetry::Event(event) => body(event, &mut data),
            Telemetry::Pong => 0,
        };
        let stamp = stamp(time_us);
        let creator = PusTmCreator::new(
            header(self.apid, self.sequence),
            PusTmSecondaryHeader::new(
                MessageTypeId::new(kind.0, kind.1),
                self.count(kind),
                0,
                &stamp,
            ),
            &data[..used],
            CreatorConfig::default(),
        );
        self.sequence = next_sequence(self.sequence);
        Packet::write_with(|buf| creator.write_to_slice(buf))
    }

    fn count(&mut self, kind: (u8, u8)) -> u16 {
        // Boş yerlerin türü (0, 0)'dır; yedi türe yedi yer yeter.
        let mut slots = self.counters.iter_mut();
        let slot = slots
            .find(|(k, _)| *k == kind || *k == (0, 0))
            .expect("her ileti türüne bir sayaç düşer");
        let count = slot.1;
        *slot = (kind, count.wrapping_add(1));
        count
    }
}

/// Yer tarafı: telemetri paketini denetler ve çözer. Bozuk veya tanınmayan pakette `None`.
pub fn decode_telemetry(packet: &[u8]) -> Option<Report> {
    // `spacepackets` 0.19, zaman damgası sığmayan pakette panik yaratır.
    if !has_declared_length(packet, SHORTEST_TELEMETRY) {
        return None;
    }
    let tm = PusTmReader::new(packet, TIME_LEN).ok()?;
    if tm.is_tc() {
        return None;
    }
    let recorded = match tm.apid().value() {
        APID => false,
        RECORD_APID => true,
        _ => return None,
    };
    let data = tm.source_data();
    let id = || data.first_chunk().copied().map(RequestId);
    let telemetry = match (tm.service_type_id(), tm.message_subtype_id()) {
        (1, 1) => Telemetry::Accepted(id()?),
        (1, 2) => {
            let reason = match data.get(4)? {
                1 => Rejection::Malformed,
                2 => Rejection::WrongApid,
                3 => Rejection::UnknownService,
                4 => Rejection::UnknownFunction,
                5 => Rejection::InvalidRange,
                _ => return None,
            };
            Telemetry::Rejected(id()?, reason)
        }
        (1, 7) => Telemetry::Completed(id()?),
        (3, 25) => {
            let (structure, body) = data.split_first()?;
            if *structure != HOUSEKEEPING_ID {
                return None;
            }
            Telemetry::Housekeeping(postcard::from_bytes(body).ok()?)
        }
        (5, 1 | 4) => Telemetry::Event(postcard::from_bytes(data).ok()?),
        (17, 2) => Telemetry::Pong,
        _ => return None,
    };
    Some(Report {
        recorded,
        sequence: tm.psc().seq_count.value(),
        time_us: time_of(tm.timestamp())?,
        telemetry,
    })
}

/// Paket, birincil başlığında yazan boyda ve en az `shortest` bayt mı?
fn has_declared_length(packet: &[u8], shortest: usize) -> bool {
    packet.len() >= shortest
        && usize::from(u16::from_be_bytes([packet[4], packet[5]])) + 7 == packet.len()
}

/// 14 bitlik sıra sayısının bir sonrası.
pub fn next_sequence(sequence: u16) -> u16 {
    (sequence + 1) & 0x3FFF
}

fn header(apid: u16, sequence: u16) -> SpHeader {
    SpHeader::new_for_unseg_tc(u11::new(apid), u14::new(sequence & 0x3FFF), 0)
}

fn body<T: Serialize>(value: &T, out: &mut [u8]) -> usize {
    postcard::to_slice(value, out)
        .expect("veri pakete sığar")
        .len()
}

#[cfg(test)]
mod tests {
    extern crate std;
    use std::vec::Vec;
    use std::{format, vec};

    use super::*;
    use crate::TaskRuns;

    fn hex(text: &str) -> Vec<u8> {
        let byte = |i| u8::from_str_radix(&text[i..i + 2], 16).unwrap();
        (0..text.len()).step_by(2).map(byte).collect()
    }

    /// Standartlardaki alanlardan elle dizilmiş, sağlaması ayrı bir programla bulunmuş baytlar.
    #[test]
    fn packets_match_hand_assembled_bytes() {
        let ping = Telecommand::Ping.encode(5);
        assert_eq!(ping.as_bytes(), hex("182ac0050006291101000051af"));
        let safe = Telecommand::EnterSafeMode.encode(0x3FFF);
        assert_eq!(safe.as_bytes(), hex("182affff0007290801000001e169"));
        // 2026-12-28 12:00:00,5 UTC
        let time_us = 9_858 * 86_400_000_000 + 500_000;
        let pong = TelemetryWriter::default().write(&Telemetry::Pong, time_us);
        assert_eq!(
            pong.as_bytes(),
            hex("082ac000000f2011020000000040626e02932ff436b8")
        );
        let report = decode_telemetry(pong.as_bytes()).unwrap();
        assert_eq!((report.sequence, report.time_us), (0, time_us));
    }

    #[test]
    fn telecommands_survive_the_radio_and_damage_is_rejected() {
        let retrieve = Telecommand::Retrieve {
            from_us: 851_731_200_000_000,
            to_us: 851_731_200_001_000,
        };
        for command in Telecommand::ALL.into_iter().chain([retrieve]) {
            let packet = command.encode(77);
            let request = decode_telecommand(&packet).unwrap();
            assert_eq!(request.command, command);
            assert!(request.report_acceptance && request.report_completion);
            for i in 0..packet.as_bytes().len() {
                for flip in 1..=255u8 {
                    let mut bad = packet;
                    bad.bytes[i] ^= flip;
                    assert!(decode_telecommand(&bad).is_err(), "{command:?} bayt {i}");
                }
            }
            // Kısalan veya uzayan paket.
            for len in 0..MAX_PACKET as u8 {
                let bad = Packet { len, ..packet };
                assert_eq!(decode_telecommand(&bad).is_ok(), len == packet.len);
            }
        }
    }

    #[test]
    fn unknown_requests_are_rejected_with_a_reason() {
        let build = |apid: u16, service, subtype, data: &[u8]| {
            let creator = PusTcCreator::new(
                SpHeader::new_for_unseg_tc(u11::new(apid), u14::new(0), 0),
                PusTcSecondaryHeader::new_simple(MessageTypeId::new(service, subtype)),
                data,
                CreatorConfig::default(),
            );
            decode_telecommand(&Packet::write_with(|b| creator.write_to_slice(b))).unwrap_err()
        };
        assert_eq!(build(APID + 1, 17, 1, &[]), Rejection::WrongApid);
        assert_eq!(build(APID, 6, 2, &[]), Rejection::UnknownService);
        assert_eq!(build(APID, 8, 1, &[99]), Rejection::UnknownFunction);
        assert_eq!(build(APID, 8, 1, &[]), Rejection::UnknownFunction);
        assert_eq!(build(APID, 8, 1, &[1, 0]), Rejection::UnknownFunction);
        // Ters aralık, yanlış bellek ve eksik veri.
        let time = |us| stamp(us).to_vec();
        for data in [
            [vec![1], time(2_000), time(1_000)].concat(),
            [vec![2], time(1_000), time(2_000)].concat(),
            [vec![1], time(1_000)].concat(),
            vec![],
        ] {
            assert_eq!(build(APID, 15, 9, &data), Rejection::InvalidRange);
        }
        // Telemetri paketi telekomut sayılmaz.
        let pong = TelemetryWriter::default().write(&Telemetry::Pong, 0);
        assert!(decode_telecommand(&pong).is_err());
    }

    /// En uzun durum telemetrisi: bütün alanlar dolu, bütün sayaçlar en büyük.
    pub fn longest_housekeeping() -> Housekeeping {
        Housekeeping {
            cycle: u32::MAX,
            mode: Mode::Safe,
            fault: Some(Fault::BatteryTemperature),
            invalid_measurements: u32::MAX,
            battery_soc: 0.5,
            battery_v: 8.0,
            battery_a: -1.0,
            battery_charge_ah: 0.5,
            battery_c: Some(1.0),
            heater_on: true,
            position: [7e6; 3],
            attitude: Some([0.5; 4]),
            pointing_error: Some(0.1),
            sensor_disagreement: 1.0,
            gyro_bias: [0.1; 3],
            payload_on: true,
            payload_enabled: true,
            accepted_commands: u16::MAX,
            rejected_commands: u16::MAX,
            records: u32::MAX,
            stored_records: u16::MAX,
            runs: TaskRuns {
                adcs: u32::MAX,
                fdir: u32::MAX,
                eps: u32::MAX,
                tmtc: u32::MAX,
            },
        }
    }

    #[test]
    fn every_telemetry_kind_round_trips_and_is_counted() {
        let id = RequestId::of(&Telecommand::Ping.encode(9)).unwrap();
        let all = [
            Telemetry::Accepted(id),
            Telemetry::Rejected(id, Rejection::UnknownService),
            Telemetry::Completed(id),
            Telemetry::Housekeeping(longest_housekeeping()),
            Telemetry::Event(Event::ModeChanged {
                from: Mode::Sun,
                to: Mode::Nadir,
            }),
            Telemetry::Event(Event::FaultRaised(Fault::Gyro)),
            Telemetry::Pong,
        ];
        let mut writer = TelemetryWriter {
            sequence: 0x3FFC,
            ..TelemetryWriter::default()
        };
        for round in 0..3u16 {
            for (i, telemetry) in all.iter().enumerate() {
                let packet = writer.write(telemetry, 123_456_000);
                let report = decode_telemetry(packet.as_bytes()).unwrap();
                assert!(!report.recorded);
                assert_eq!(report.telemetry, *telemetry);
                assert_eq!(report.time_us, 123_456_000);
                let sent = usize::from(round) * all.len() + i;
                assert_eq!(usize::from(report.sequence), (0x3FFC + sent) & 0x3FFF);
                // İleti sayacı ikincil başlığın 4. ve 5. baytıdır.
                assert_eq!(packet.as_bytes()[9..11], round.to_be_bytes());
            }
        }
    }

    /// Rastgele ve bozulmuş baytlar çözücüyü çökertmemeli.
    #[test]
    fn garbage_never_panics() {
        let valid = [
            TelemetryWriter::default().write(&Telemetry::Housekeeping(longest_housekeeping()), 1),
            TelemetryWriter::default().write(&Telemetry::Pong, 1),
            TelemetryWriter::for_records().write(&Telemetry::Pong, 1),
            Telecommand::ClearFaults.encode(3),
            Telecommand::Retrieve {
                from_us: 0,
                to_us: 9,
            }
            .encode(4),
        ];
        let mut x = 7u32;
        let mut next = move || {
            x ^= x << 13;
            x ^= x >> 17;
            x ^= x << 5;
            x
        };
        for _ in 0..200_000 {
            let mut packet = valid[next() as usize % valid.len()];
            for _ in 0..next() % 4 {
                packet.bytes[next() as usize % 32] = next() as u8;
            }
            packet.len = (next() as usize % (MAX_PACKET + 1)) as u8;
            if packet.len >= 6 && next() % 2 == 0 {
                let declared = u16::from(packet.len).saturating_sub(7);
                packet.bytes[4..6].copy_from_slice(&declared.to_be_bytes());
            }
            // Sağlama da düzeltilir ki içerideki denetimler sınansın.
            if let Some(end) = usize::from(packet.len).checked_sub(2) {
                let crc = crate::CRC.checksum(&packet.bytes[..end]).to_be_bytes();
                packet.bytes[end..end + 2].copy_from_slice(&crc);
            }
            let _ = decode_telemetry(packet.as_bytes());
            let _ = decode_telecommand(&packet);
        }
    }

    #[test]
    fn debug_output_is_hexadecimal() {
        let packet = Packet::new(&[0x18, 0x2A]).unwrap();
        assert_eq!(format!("{packet:?}"), "Packet(182a)");
        assert!(Packet::new(&[0; MAX_PACKET + 1]).is_none());
    }
}
