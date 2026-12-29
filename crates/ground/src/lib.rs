//! Görev kontrol: uyduyu yalnızca telsizden gelen telemetriyle tanır, yalnızca telekomutla
//! etkiler. Simülasyona bağımlı değildir; gerçek durumu bilemez.
//!
//! Süreler saniyedir ve yer istasyonunun saatine göredir.
#![forbid(unsafe_code)]

mod archive;

use std::collections::VecDeque;

pub use archive::{Alarm, AlarmKind, Archive, EventRecord, Segment};

use twin_protocol::Housekeeping;
use twin_protocol::pus::{
    Packet, Rejection, RequestId, Telecommand, Telemetry, decode_telemetry, next_sequence,
};

/// Bu süre içinde yanıt gelmezse komutun ya da yanıtının yolda kaybolduğu varsayılır.
const REPLY_TIMEOUT: f64 = 5.0;
/// Bir komutun en çok gönderilme sayısı.
const ATTEMPTS: u8 = 3;
/// Saklanan komut ve görüş sayısı.
const HISTORY: usize = 200;

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum CommandState {
    /// Uydu görüş alanına girince gönderilecek.
    Waiting,
    Sent {
        at: f64,
    },
    /// Uydu komutu aldı, henüz bitirdiğini bildirmedi.
    Accepted {
        at: f64,
    },
    Completed,
    Rejected(Rejection),
    /// Yanıt gelmedi: komut uygulanmış da olabilir, uyduya ulaşmamış da.
    NoReply,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CommandRecord {
    pub command: Telecommand,
    pub state: CommandState,
    /// Kaç kez gönderildi.
    pub attempts: u8,
    id: RequestId,
    packet: Packet,
}

impl CommandRecord {
    fn transmit(&mut self, now: f64) -> Packet {
        self.attempts += 1;
        self.state = CommandState::Sent { at: now };
        self.packet
    }
}

/// Bir geçişte veya bütün görevde gelen paketler.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Counts {
    /// Canlı telemetri.
    pub received: u32,
    /// Canlı telemetrinin sıra sayısındaki boşluklardan bulunan kayıplar.
    pub lost: u32,
    /// Uydunun belleğinden inen kayıtlar; yinelenenler dahil.
    pub records: u32,
}

/// Süren kayıt indirme isteği.
#[derive(Clone, Copy, Debug)]
struct Retrieval {
    id: RequestId,
    /// İsteğin gönderildiği veya son kaydın geldiği an.
    active_at: f64,
}

/// Son durum telemetrisi ve alındığı an.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct LastStatus {
    pub received_at: f64,
    /// Uydunun saati, J2000'den beri mikrosaniye.
    pub time_us: u64,
    pub housekeeping: Housekeeping,
}

#[derive(Clone, Debug, Default)]
pub struct MissionControl {
    commands: VecDeque<CommandRecord>,
    archive: Archive,
    retrieval: Option<Retrieval>,
    /// Görüşün başı ve sonu.
    contacts: VecDeque<(f64, f64)>,
    status: Option<LastStatus>,
    pass: Counts,
    total: Counts,
    next_command: u16,
    last_sequence: Option<u16>,
    in_contact: bool,
}

impl MissionControl {
    pub fn new() -> Self {
        Self::default()
    }

    /// Komutu sıraya koyar; uydu görüşteyse hemen, değilse bir sonraki geçişte gönderilir.
    pub fn command(&mut self, command: Telecommand) {
        let (id, packet) = self.encode(command);
        push(
            &mut self.commands,
            CommandRecord {
                command,
                state: CommandState::Waiting,
                attempts: 0,
                id,
                packet,
            },
        );
    }

    fn encode(&mut self, command: Telecommand) -> (RequestId, Packet) {
        let packet = command.encode(self.next_command);
        self.next_command = next_sequence(self.next_command);
        let id = RequestId::of(&packet).expect("telekomutun başlığı vardır");
        (id, packet)
    }

    /// Bekleyen komutlardan vazgeçer; gönderilmiş olan geri alınamaz.
    pub fn cancel_waiting(&mut self) {
        self.commands.retain(|c| c.state != CommandState::Waiting);
    }

    /// Her adımda çağrılır; `in_contact` antenin uyduyu izleyip izlemediğidir. Yayımlanacak
    /// telekomutu döner. Operatörün komutları kayıt indirme isteklerinden önce gelir.
    pub fn update(&mut self, now: f64, in_contact: bool) -> Option<Packet> {
        if in_contact && !self.in_contact {
            // Uydu görüş dışındayken de yayımlar; aradaki boşluk kayıp sayılmaz.
            self.last_sequence = None;
            self.pass = Counts::default();
            push(&mut self.contacts, (now, now));
        }
        if let Some(contact) = self.contacts.back_mut().filter(|_| in_contact) {
            contact.1 = now;
        }
        self.in_contact = in_contact;
        // Ufukta önce uydunun sesi beklenir: o duyulmuyorsa yanıtı da duyulmaz.
        let heard = in_contact && self.last_sequence.is_some();
        self.next_command(now, heard)
            .or_else(|| self.next_retrieval(now, heard))
    }

    /// Komutlar teker teker gider: öncekinin sonucu bilinmeden sıradaki yollanmaz. Yanıtsız
    /// kalan aynı paketle yinelenir; komutların hiçbiri iki kez uygulanınca başka sonuç vermez.
    fn next_command(&mut self, now: f64, heard: bool) -> Option<Packet> {
        for c in &mut self.commands {
            let (CommandState::Sent { at } | CommandState::Accepted { at }) = c.state else {
                continue;
            };
            if now - at <= REPLY_TIMEOUT {
                return None;
            }
            // Geçiş bittiyse yinelenmez: komut saatler sonra beklenmedik anda uygulanmasın.
            if !heard || c.attempts == ATTEMPTS {
                c.state = CommandState::NoReply;
                continue;
            }
            return Some(c.transmit(now));
        }
        let waiting = |c: &&mut CommandRecord| c.state == CommandState::Waiting;
        let next = self.commands.iter_mut().find(waiting);
        next.filter(|_| heard).map(|c| c.transmit(now))
    }

    /// Uydunun belleğinde olup yerde olmayan kayıtları ister, en eskiden başlayarak. Yolda
    /// kaybolanlar bir sonraki istekle tamamlanır.
    fn next_retrieval(&mut self, now: f64, heard: bool) -> Option<Packet> {
        if !heard {
            self.retrieval = None;
            return None;
        }
        if self
            .retrieval
            .is_some_and(|r| now - r.active_at <= REPLY_TIMEOUT)
        {
            return None;
        }
        self.retrieval = None;
        let status = self.status?;
        let (first, end) = stored_records(&status.housekeeping);
        let (from_us, to_us) = self.archive.first_gap(first, end, status.time_us)?;
        let (id, packet) = self.encode(Telecommand::Retrieve { from_us, to_us });
        self.retrieval = Some(Retrieval { id, active_at: now });
        Some(packet)
    }

    /// Telsizden gelen bir paket.
    pub fn receive(&mut self, now: f64, bytes: &[u8]) {
        let Some(report) = decode_telemetry(bytes) else {
            return;
        };
        match report.telemetry {
            Telemetry::Event(event) => self.archive.add_event(report.time_us, event),
            Telemetry::Housekeeping(hk) => self.archive.add_status(report.time_us, hk),
            _ => {}
        }
        if report.recorded {
            self.pass.records += 1;
            self.total.records += 1;
            // Kayıt ancak durum telemetrisi duyulduktan sonra istenir.
            if let Some(s) = self.status {
                let total = s.housekeeping.records;
                self.archive
                    .add_record(report.sequence, total, report.time_us);
            }
            if let Some(r) = &mut self.retrieval {
                r.active_at = now;
            }
            return;
        }
        let lost = self.last_sequence.map_or(0, |last| {
            report.sequence.wrapping_sub(next_sequence(last)) & 0x3FFF
        });
        self.last_sequence = Some(report.sequence);
        for counts in [&mut self.pass, &mut self.total] {
            counts.received += 1;
            counts.lost += u32::from(lost);
        }
        match report.telemetry {
            Telemetry::Accepted(id) => self.answer(id, CommandState::Accepted { at: now }),
            Telemetry::Completed(id) => self.answer(id, CommandState::Completed),
            Telemetry::Rejected(id, reason) => self.answer(id, CommandState::Rejected(reason)),
            Telemetry::Housekeeping(housekeeping) => {
                self.status = Some(LastStatus {
                    received_at: now,
                    time_us: report.time_us,
                    housekeeping,
                });
            }
            Telemetry::Event(_) | Telemetry::Pong => {}
        }
    }

    fn answer(&mut self, id: RequestId, state: CommandState) {
        // Reddedilen istek hemen yinelenmez, süresinin dolması beklenir.
        if self.retrieval.is_some_and(|r| r.id == id) && state == CommandState::Completed {
            self.retrieval = None;
        }
        // Sıra sayısı başa döndüğünde en yeni komut kastedilir. Geç gelen yanıt da geçerlidir.
        if let Some(c) = self.commands.iter_mut().rev().find(|c| c.id == id) {
            c.state = state;
        }
    }

    /// Eskiden yeniye.
    pub fn commands(&self) -> impl DoubleEndedIterator<Item = &CommandRecord> {
        self.commands.iter()
    }

    /// Uydunun bilinen geçmişi.
    pub fn archive(&self) -> &Archive {
        &self.archive
    }

    pub fn acknowledge_alarms(&mut self) {
        self.archive.acknowledge_alarms();
    }

    /// Uydunun son bildirdiğine göre belleğindeki kayıtlardan yerde olanlar ve hepsi.
    pub fn records(&self) -> (u32, u32) {
        self.status.map_or((0, 0), |s| {
            let (first, end) = stored_records(&s.housekeeping);
            (self.archive.received(first, end), end - first)
        })
    }

    /// Kayıt indiriliyor mu?
    pub fn is_retrieving(&self) -> bool {
        self.retrieval.is_some()
    }

    /// Geçmiş görüşlerin başı ve sonu, eskiden yeniye; süren görüş dahil.
    pub fn contacts(&self) -> impl DoubleEndedIterator<Item = (f64, f64)> {
        self.contacts.iter().copied()
    }

    pub fn status(&self) -> Option<&LastStatus> {
        self.status.as_ref()
    }

    /// Bu (veya en son) geçişte gelenler.
    pub fn pass(&self) -> Counts {
        self.pass
    }

    pub fn total(&self) -> Counts {
        self.total
    }
}

/// Uydunun belleğindeki kayıtlar: ilkinin sırası ve sonuncunun bir sonrası.
fn stored_records(hk: &Housekeeping) -> (u32, u32) {
    let first = hk.records.saturating_sub(u32::from(hk.stored_records));
    (first, hk.records)
}

fn push<T>(list: &mut VecDeque<T>, item: T) {
    if list.len() == HISTORY {
        list.pop_front();
    }
    list.push_back(item);
}

#[cfg(test)]
mod tests {
    use super::*;
    use twin_protocol::pus::{Event, TelemetryWriter, decode_telecommand};
    use twin_protocol::{Fault, Mode, TaskRuns};

    pub fn housekeeping(mode: Mode, fault: Option<Fault>) -> Housekeeping {
        Housekeeping {
            cycle: 0,
            mode,
            fault,
            invalid_measurements: 0,
            battery_soc: 0.9,
            battery_v: 8.2,
            battery_a: 0.0,
            battery_charge_ah: 0.0,
            battery_c: Some(15.0),
            heater_on: false,
            position: [0.0; 3],
            attitude: None,
            pointing_error: None,
            sensor_disagreement: 0.0,
            gyro_bias: [0.0; 3],
            payload_on: false,
            payload_enabled: true,
            accepted_commands: 0,
            rejected_commands: 0,
            records: 0,
            stored_records: 0,
            runs: TaskRuns::default(),
        }
    }

    fn states(control: &MissionControl) -> Vec<CommandState> {
        control.commands().map(|c| c.state).collect()
    }

    /// Uydunun `telemetry` göndermesi ve yerin onu `now`'da alması.
    fn hear(
        control: &mut MissionControl,
        satellite: &mut TelemetryWriter,
        now: f64,
        telemetry: Telemetry,
    ) {
        control.receive(now, satellite.write(&telemetry, 0).as_bytes());
    }

    #[test]
    fn commands_wait_for_the_satellite_and_go_one_at_a_time() {
        use CommandState::{Accepted, Completed, Rejected, Sent, Waiting};
        let mut control = MissionControl::new();
        let mut satellite = TelemetryWriter::default();
        for command in [Telecommand::Ping, Telecommand::EnterSafeMode] {
            control.command(command);
        }
        assert_eq!(control.update(0.0, false), None);
        // Görüş başladı ama uydudan henüz ses yok.
        assert_eq!(control.update(99.0, true), None);
        assert_eq!(states(&control), [Waiting; 2]);
        hear(&mut control, &mut satellite, 99.5, Telemetry::Pong);

        let ping = control.update(100.0, true).unwrap();
        assert_eq!(ping, Telecommand::Ping.encode(0));
        assert_eq!(control.update(100.1, true), None);
        let id = RequestId::of(&ping).unwrap();
        hear(&mut control, &mut satellite, 100.5, Telemetry::Accepted(id));
        assert_eq!(states(&control), [Accepted { at: 100.5 }, Waiting]);
        assert_eq!(control.update(100.6, true), None);
        hear(
            &mut control,
            &mut satellite,
            100.6,
            Telemetry::Completed(id),
        );

        let safe = control.update(100.7, true).unwrap();
        assert_eq!(states(&control), [Completed, Sent { at: 100.7 }]);
        let id = RequestId::of(&safe).unwrap();
        let refused = Telemetry::Rejected(id, Rejection::Malformed);
        hear(&mut control, &mut satellite, 101.0, refused);
        assert_eq!(states(&control)[1], Rejected(Rejection::Malformed));

        control.command(Telecommand::Ping);
        control.cancel_waiting();
        assert_eq!(control.commands().count(), 2);
    }

    #[test]
    fn an_unanswered_command_is_repeated_only_within_the_pass() {
        let mut control = MissionControl::new();
        let mut satellite = TelemetryWriter::default();
        control.command(Telecommand::EnterSafeMode);
        control.command(Telecommand::Ping);
        control.update(0.0, true);
        hear(&mut control, &mut satellite, 0.0, Telemetry::Pong);
        let sent: Vec<(u32, Packet)> = (0..200)
            .filter_map(|k| Some((k, control.update(f64::from(k) / 10.0, true)?)))
            .collect();
        // Üç deneme, sonra sıradaki komut.
        let (safe, ping) = (
            Telecommand::EnterSafeMode.encode(0),
            Telecommand::Ping.encode(1),
        );
        let packets: Vec<Packet> = sent.iter().map(|(_, p)| *p).collect();
        assert_eq!(packets, [safe, safe, safe, ping]);
        assert_eq!(states(&control)[0], CommandState::NoReply);
        // Geç gelen yanıt yine de geçerlidir.
        let id = RequestId::of(&safe).unwrap();
        hear(&mut control, &mut satellite, 20.0, Telemetry::Completed(id));
        assert_eq!(states(&control)[0], CommandState::Completed);

        // Geçiş bitti: yanıtsız komut bir sonraki geçişte kendiliğinden gitmez.
        assert_eq!(control.update(30.0, false), None);
        assert_eq!(states(&control)[1], CommandState::NoReply);
        control.update(6_000.0, true);
        hear(&mut control, &mut satellite, 6_000.0, Telemetry::Pong);
        assert_eq!(control.update(6_001.0, true), None);
    }

    #[test]
    fn gaps_count_as_losses_only_within_a_pass() {
        let mut control = MissionControl::new();
        let mut satellite = TelemetryWriter::default();
        let packets: Vec<Packet> = (0..20)
            .map(|_| satellite.write(&Telemetry::Pong, 0))
            .collect();
        let counts = |received, lost| Counts {
            received,
            lost,
            records: 0,
        };
        control.update(0.0, true);
        for k in [3, 4, 7, 8] {
            control.receive(1.0, packets[k].as_bytes());
        }
        assert_eq!(control.pass(), counts(4, 2));
        control.update(2.0, false);
        control.update(3.0, true);
        control.receive(4.0, packets[15].as_bytes());
        control.receive(4.0, &packets[16].as_bytes()[..10]);
        control.receive(4.0, packets[17].as_bytes());
        assert_eq!(control.pass(), counts(2, 1));
        assert_eq!(control.total(), counts(6, 3));
    }

    #[test]
    fn events_keep_the_satellite_time() {
        let mut control = MissionControl::new();
        let event = Event::ModeChanged {
            from: Mode::Sun,
            to: Mode::Nadir,
        };
        let packet = TelemetryWriter::default().write(&Telemetry::Event(event), 5_000_000);
        control.receive(9.0, packet.as_bytes());
        let expected = EventRecord {
            time_us: 5_000_000,
            event,
        };
        assert_eq!(control.archive().events(), [expected]);
    }

    /// Kaybolan kayıtlar yeniden istenir, bitince istek kesilir.
    #[test]
    fn missing_records_are_requested_until_complete() {
        const S: u64 = 1_000_000;
        let mut control = MissionControl::new();
        let mut live = TelemetryWriter::default();
        let mut recorder = TelemetryWriter::for_records();
        let status = Housekeeping {
            records: 40,
            stored_records: 30,
            ..housekeeping(Mode::Nadir, None)
        };
        // İlk 10 kaydın üstüne yazılmış; kayıtlar 30 saniyede bir.
        let time = |n: usize| n as u64 * 30 * S;
        let records: Vec<Packet> = (0..40)
            .map(|n| recorder.write(&Telemetry::Housekeeping(status), time(n)))
            .collect();
        assert_eq!(control.update(0.0, true), None);
        let packet = live.write(&Telemetry::Housekeeping(status), time(40));
        control.receive(0.5, packet.as_bytes());
        assert_eq!(control.records(), (0, 30));

        // Uydu: istenen aralığı yollar, her yedinci kayıt ilk seferde kaybolur.
        let (mut now, mut requests) = (1.0, 0);
        while let Some(request) = control.update(now, true) {
            requests += 1;
            let command = decode_telecommand(&request).unwrap().command;
            let Telecommand::Retrieve { from_us, to_us } = command else {
                panic!("beklenmeyen komut: {command:?}");
            };
            // İstek sürerken yenisi gitmez.
            assert_eq!(control.update(now + 0.1, true), None);
            for (n, record) in records.iter().enumerate().skip(10) {
                let wanted = (from_us..=to_us).contains(&time(n));
                if wanted && (requests > 1 || n % 7 != 0) {
                    control.receive(now + 0.2, record.as_bytes());
                }
            }
            let id = RequestId::of(&request).unwrap();
            hear(&mut control, &mut live, now + 0.3, Telemetry::Completed(id));
            now += 1.0;
        }
        assert_eq!(control.records(), (30, 30));
        assert!((2..=6).contains(&requests), "{requests} istek");
        // Otomatik istekler operatörün komut listesinde görünmez.
        assert_eq!(control.commands().count(), 0);

        // Yanıtsız istek süresi dolunca yinelenir; görüş bitince bırakılır.
        let status = Housekeeping {
            records: 41,
            ..status
        };
        let packet = live.write(&Telemetry::Housekeeping(status), time(41));
        control.receive(now, packet.as_bytes());
        assert!(control.update(now, true).is_some());
        assert_eq!(control.update(now + 4.0, true), None);
        assert!(control.update(now + 6.0, true).is_some());
        assert_eq!(control.update(now + 7.0, false), None);
        assert!(!control.is_retrieving());
    }
}
