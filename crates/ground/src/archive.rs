//! Uydunun geçmişi: canlı telemetri ile bellekten indirilen kayıtlar tek zaman çizgisinde.

use std::collections::BTreeMap;

use twin_protocol::pus::Event;
use twin_protocol::{Fault, Housekeeping, Mode};

/// Saklanan en çok durum ve olay; günde yaklaşık 5.000 durum birikir.
const CAPACITY: usize = 20_000;
/// Durum bundan uzun süre bilinmiyorsa çizelgede boşluk kalır. Uydu 30 saniyede bir kayıt tutar.
const LONGEST_SILENCE_US: u64 = 65_000_000;
/// Araları bu kadar kayıttan kısa olan eksikler tek istekle indirilir; ikinci bir istek ve
/// yanıtını beklemek bu kadar kaydı yeniden almaktan uzun sürer.
const MERGE: u32 = 8;

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct EventRecord {
    /// Uydunun saati, J2000'den beri mikrosaniye.
    pub time_us: u64,
    pub event: Event,
}

/// Bir değerin değişmeden sürdüğü aralık, uydunun saatiyle.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Segment<T> {
    pub start_us: u64,
    pub end_us: u64,
    pub value: T,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum AlarmKind {
    /// Uydunun kendi bulduğu arıza.
    Fault(Fault),
    /// Yerin sınırları uydununkilerden dardır: operatör arızadan önce uyarılır.
    BatteryCharge,
    BatteryTemperature,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Alarm {
    pub kind: AlarmKind,
    pub start_us: u64,
    /// Sürüyorsa yoktur.
    pub end_us: Option<u64>,
    /// Operatör gördü.
    pub acknowledged: bool,
}

#[derive(Clone, Debug, Default)]
pub struct Archive {
    statuses: BTreeMap<u64, Housekeeping>,
    /// Zaman sırasıyla.
    events: Vec<EventRecord>,
    /// Alınan kayıtların sırası (açılıştan beri kaçıncı) ve zamanı.
    records: BTreeMap<u32, u64>,
    /// Operatörün gördüğü alarmların türü ve içlerinden bir an.
    acknowledged: Vec<(AlarmKind, u64)>,
}

impl Archive {
    pub(crate) fn add_status(&mut self, time_us: u64, housekeeping: Housekeeping) {
        self.statuses.insert(time_us, housekeeping);
        if self.statuses.len() > CAPACITY {
            self.statuses.pop_first();
        }
    }

    /// Aynı olay hem canlı hem kayıttan gelebilir; bir kez saklanır.
    pub(crate) fn add_event(&mut self, time_us: u64, event: Event) {
        let record = EventRecord { time_us, event };
        let end = self.events.partition_point(|e| e.time_us <= time_us);
        let same_time = self.events[..end].iter().rev();
        if same_time
            .take_while(|e| e.time_us == time_us)
            .any(|e| *e == record)
        {
            return;
        }
        self.events.insert(end, record);
        if self.events.len() > CAPACITY {
            self.events.remove(0);
        }
    }

    /// `sequence` paketin 14 bitlik sırasıdır; `total` uydunun son bildirdiği kayıt sayısı.
    pub(crate) fn add_record(&mut self, sequence: u16, total: u32, time_us: u64) {
        // Bellek 14 bitin yarısından küçük olduğundan toplama en yakın sayı doğru olandır.
        let ahead = (u32::from(sequence).wrapping_sub(total) & 0x3FFF) as i32;
        let ahead = if ahead >= 0x2000 {
            ahead - 0x4000
        } else {
            ahead
        };
        if let Some(n) = total.checked_add_signed(ahead) {
            self.records.insert(n, time_us);
        }
    }

    /// Uydunun belleğindeki [`first`, `end`) kayıtlarından alınmış olanların sayısı.
    pub(crate) fn received(&self, first: u32, end: u32) -> u32 {
        self.records.range(first..end).count() as u32
    }

    /// [`first`, `end`) kayıtları içindeki ilk eksik bölümün zaman aralığı. `end_us`, son kaydın
    /// en geç yazılmış olabileceği andır.
    pub(crate) fn first_gap(&self, first: u32, end: u32, end_us: u64) -> Option<(u64, u64)> {
        let mut gap: Option<(u64, u64)> = None;
        let (mut expected, mut previous, mut run) = (first, 0, 0);
        for (&n, &time) in self.records.range(first..end) {
            if n != expected {
                gap = Some((gap.map_or(previous, |g| g.0), time));
                run = 0;
            } else if gap.is_some() {
                run += 1;
                if run > MERGE {
                    return gap;
                }
            }
            (expected, previous) = (n + 1, time);
        }
        if expected < end {
            gap = Some((gap.map_or(previous, |g| g.0), end_us.max(previous)));
        }
        gap
    }

    pub fn events(&self) -> &[EventRecord] {
        &self.events
    }

    pub fn statuses(&self) -> impl DoubleEndedIterator<Item = (u64, &Housekeeping)> + Clone {
        self.statuses.iter().map(|(t, hk)| (*t, hk))
    }

    pub fn modes(&self) -> Vec<Segment<Mode>> {
        let changes = self.merged(
            |hk| hk.mode,
            |e| match e {
                Event::ModeChanged { to, .. } => Some(to),
                _ => None,
            },
        );
        segments(changes, LONGEST_SILENCE_US)
    }

    pub fn faults(&self) -> Vec<Segment<Option<Fault>>> {
        segments(self.fault_changes(), LONGEST_SILENCE_US)
    }

    pub fn payload(&self) -> Vec<Segment<bool>> {
        let states = self.statuses().map(|(t, hk)| (t, hk.payload_on));
        segments(states, LONGEST_SILENCE_US)
    }

    /// Başlangıç sırasıyla bütün alarmlar. Geçmişten hesaplanır: iki geçiş arasında başlayıp
    /// biten alarm da kayıtlar inince görünür.
    pub fn alarms(&self) -> Vec<Alarm> {
        // Durumun bilinmediği aralık alarmı bölmez.
        let faults = segments(self.fault_changes(), u64::MAX);
        let mut alarms = open_when(faults, |fault| {
            let real = fault.filter(|f| *f != Fault::GroundCommand);
            real.map(AlarmKind::Fault)
        });
        alarms.extend(self.limit(
            AlarmKind::BatteryCharge,
            |hk| hk.battery_soc < 0.50,
            |hk| hk.battery_soc > 0.55,
        ));
        alarms.extend(self.limit(
            AlarmKind::BatteryTemperature,
            |hk| hk.battery_c.is_some_and(|c| !(3.0..=42.0).contains(&c)),
            |hk| hk.battery_c.is_none_or(|c| (4.0..=41.0).contains(&c)),
        ));
        alarms.sort_by_key(|a| a.start_us);
        for a in &mut alarms {
            let covers = |t: u64| a.start_us <= t && a.end_us.is_none_or(|end| t <= end);
            let mut seen = self.acknowledged.iter();
            a.acknowledged = seen.any(|(kind, t)| *kind == a.kind && covers(*t));
        }
        alarms
    }

    /// Şu ana dek bilinen alarmlar görüldü sayılır; sonradan ortaya çıkanlar yine uyarır.
    pub(crate) fn acknowledge_alarms(&mut self) {
        let new = self.alarms().into_iter().filter(|a| !a.acknowledged);
        let new: Vec<_> = new.map(|a| (a.kind, a.start_us)).collect();
        self.acknowledged.extend(new);
    }

    /// Eşikte gidip gelmesin diye `raise` ile başlayan alarm ancak `clear` ile biter.
    fn limit(
        &self,
        kind: AlarmKind,
        raise: fn(&Housekeeping) -> bool,
        clear: fn(&Housekeeping) -> bool,
    ) -> Vec<Alarm> {
        let states = self.statuses().scan(false, |active, (t, hk)| {
            *active = if *active { !clear(hk) } else { raise(hk) };
            Some((t, *active))
        });
        open_when(segments(states, u64::MAX), |active| active.then_some(kind))
    }

    fn fault_changes(&self) -> impl Iterator<Item = (u64, Option<Fault>)> {
        self.merged(
            |hk| hk.fault,
            |e| match e {
                Event::FaultRaised(f) => Some(Some(f)),
                Event::FaultCleared(_) => Some(None),
                Event::ModeChanged { .. } => None,
            },
        )
    }

    /// Durumlardan ve olaylardan aynı bilgiyi zaman sırasıyla toplar. Olaylar anı, durumlar
    /// olayı kaybolmuş değişiklikleri verir.
    fn merged<T: Copy>(
        &self,
        status: fn(&Housekeeping) -> T,
        event: fn(Event) -> Option<T>,
    ) -> impl Iterator<Item = (u64, T)> {
        let events = self.events.iter();
        let mut all: Vec<(u64, T)> = events
            .filter_map(|e| Some((e.time_us, event(e.event)?)))
            .chain(self.statuses().map(|(t, hk)| (t, status(hk))))
            .collect();
        // Sıralama kararlıdır: aynı anda olay önce, durum sonra gelir.
        all.sort_by_key(|(t, _)| *t);
        all.into_iter()
    }
}

/// `states` zaman sıralıdır. Aralık, değer değişince veya `silence`'tan uzun boşlukta biter.
fn segments<T: Copy + PartialEq>(
    states: impl Iterator<Item = (u64, T)>,
    silence: u64,
) -> Vec<Segment<T>> {
    let mut all: Vec<Segment<T>> = Vec::new();
    for (time, value) in states {
        if let Some(last) = all.last_mut()
            && time - last.end_us <= silence
        {
            last.end_us = time;
            if last.value == value {
                continue;
            }
        }
        all.push(Segment {
            start_us: time,
            end_us: time,
            value,
        });
    }
    all
}

/// Alarm sayılan aralıklar; sonuncu aralık hâlâ sürüyordur.
fn open_when<T: Copy>(all: Vec<Segment<T>>, kind: impl Fn(T) -> Option<AlarmKind>) -> Vec<Alarm> {
    let last = all.len().saturating_sub(1);
    let alarm = |(i, s): (usize, &Segment<T>)| {
        Some(Alarm {
            kind: kind(s.value)?,
            start_us: s.start_us,
            end_us: (i != last).then_some(s.end_us),
            acknowledged: false,
        })
    };
    all.iter().enumerate().filter_map(alarm).collect()
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::tests::housekeeping;

    const S: u64 = 1_000_000;

    #[test]
    fn gaps_are_found_and_nearby_ones_merged() {
        let mut a = Archive::default();
        assert_eq!(a.first_gap(0, 0, 9), None);
        assert_eq!(a.first_gap(0, 5, 9), Some((0, 9)));
        let has = |a: &mut Archive, range: std::ops::Range<u32>| {
            for n in range {
                a.add_record((n & 0x3FFF) as u16, 100, u64::from(n) * S);
            }
        };
        has(&mut a, 0..10);
        has(&mut a, 12..15);
        has(&mut a, 17..40);
        has(&mut a, 50..100);
        // 10–11 ve 15–16 birlikte istenir; uçlardaki bilinen kayıtlar aralığı sınırlar.
        assert_eq!(a.first_gap(0, 100, 0), Some((9 * S, 17 * S)));
        has(&mut a, 10..17);
        assert_eq!(a.first_gap(0, 100, 0), Some((39 * S, 50 * S)));
        assert_eq!(a.received(0, 100), 90);
        // Uydunun sildiği kayıtlar eksik sayılmaz.
        assert_eq!(a.first_gap(45, 100, 0), Some((0, 50 * S)));
        assert_eq!(a.first_gap(50, 100, 0), None);
        assert_eq!(a.first_gap(50, 103, 102 * S), Some((99 * S, 102 * S)));
    }

    #[test]
    fn record_numbers_survive_the_wrap_of_the_sequence() {
        let mut a = Archive::default();
        for n in 16_380..16_390u32 {
            a.add_record((n & 0x3FFF) as u16, 16_388, 0);
        }
        assert_eq!(a.received(16_380, 16_390), 10);
        // Başlangıçtan önceye düşen sıra yok sayılır.
        a.add_record(0x3FFF, 3, 0);
        assert_eq!(a.records.len(), 10);
    }

    #[test]
    fn an_alarm_between_passes_appears_when_its_records_arrive() {
        let mut a = Archive::default();
        a.add_status(0, housekeeping(Mode::Nadir, None));
        a.add_status(1_000 * S, housekeeping(Mode::Nadir, None));
        assert!(a.alarms().is_empty());
        // Aradaki 1.000 saniye bilinmiyor.
        assert_eq!(a.modes().len(), 2);

        a.add_event(400 * S, Event::FaultRaised(Fault::Magnetometer));
        a.add_status(420 * S, housekeeping(Mode::Safe, Some(Fault::Magnetometer)));
        let open = a.alarms();
        assert_eq!(
            (open[0].start_us, open[0].end_us),
            (400 * S, Some(1_000 * S))
        );
        // Kalkma anı kesinleşir; aynı olay iki yoldan gelse de bir kez sayılır.
        for _ in 0..2 {
            a.add_event(450 * S, Event::FaultCleared(Fault::Magnetometer));
        }
        assert_eq!(a.events().len(), 2);
        assert_eq!(a.alarms()[0].end_us, Some(450 * S));

        a.acknowledge_alarms();
        assert!(a.alarms()[0].acknowledged);
        // Başlangıcı geriye kaysa da aynı alarmdır; daha eski başka bir alarm yenidir.
        a.add_status(390 * S, housekeeping(Mode::Safe, Some(Fault::Magnetometer)));
        a.add_status(100 * S, housekeeping(Mode::Safe, Some(Fault::Magnetometer)));
        a.add_status(130 * S, housekeeping(Mode::Nadir, None));
        let seen: Vec<bool> = a.alarms().iter().map(|a| a.acknowledged).collect();
        assert_eq!(seen, [false, true]);
    }

    #[test]
    fn limits_have_hysteresis_and_commanded_safe_mode_is_no_alarm() {
        let mut a = Archive::default();
        for (t, soc) in [0.6, 0.49, 0.52, 0.49, 0.56, 0.52].into_iter().enumerate() {
            let hk = Housekeeping {
                battery_soc: soc,
                ..housekeeping(Mode::Safe, Some(Fault::GroundCommand))
            };
            a.add_status(t as u64 * S, hk);
        }
        let expected = Alarm {
            kind: AlarmKind::BatteryCharge,
            start_us: S,
            end_us: Some(4 * S),
            acknowledged: false,
        };
        assert_eq!(a.alarms(), [expected]);
        // Son durum da kötüyse alarm sürer.
        let cold = Housekeeping {
            battery_c: Some(1.0),
            ..housekeeping(Mode::Safe, None)
        };
        a.add_status(9 * S, cold);
        assert_eq!(a.alarms()[1].end_us, None);
    }
}
