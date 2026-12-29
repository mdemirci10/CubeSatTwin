//! `TMTC`, 1 Hz, her telekomutta ve kayıt indirilirken her çevrimde: telemetri, telekomutlar ve
//! kayıt belleği.

use core::ops::DerefMut;

use twin_protocol::pus::{
    self, Event, Packet, Packets, Rejection, RequestId, Telecommand, Telemetry, TelemetryWriter,
};
use twin_protocol::{Fault, Housekeeping, Mode, TaskRuns};

use crate::math::narrow;
use crate::store::Store;
use crate::{AdcsOutput, EpsOutput, FdirOutput};

/// Durum telemetrisi bu kadar çevrimde bir belleğe de yazılır (30 s). Olayların hepsi yazılır.
const RECORD_EVERY: u32 = 300;
/// Telsizde bundan çok bayt bekliyorsa kayıt gönderilmez: tampon hiç boşalmaz ama canlı
/// telemetri de arkada beklemez.
const BACKLOG_LIMIT: u16 = 200;

#[derive(Clone, Copy, Debug)]
pub struct TmtcInput {
    pub cycle: u32,
    /// GPS zamanı, J2000'den beri mikrosaniye.
    pub time_us: u64,
    /// GPS konumu (ECI), m.
    pub position: [f32; 3],
    pub adcs: AdcsOutput,
    pub fdir: FdirOutput,
    pub eps: EpsOutput,
    pub payload_on: bool,
    /// Durum telemetrisinin sırası geldi mi? Değilse görev yalnızca telekomut için çalışıyordur.
    pub report: bool,
    /// Telsizin gönderme tamponunda bekleyen bayt.
    pub radio_backlog: u16,
    pub telecommand: Option<Packet>,
}

/// Yer istasyonunun kalıcı istekleri. Olay değil durum oldukları için hiçbir görev kaçırmaz.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Directives {
    pub safe_mode: bool,
    pub payload_enabled: bool,
    /// Arızaları silme isteklerinin sayısı; her artış bir istektir.
    pub fault_resets: u32,
}

impl Directives {
    pub const fn new() -> Self {
        Self {
            safe_mode: false,
            payload_enabled: true,
            fault_resets: 0,
        }
    }
}

impl Default for Directives {
    fn default() -> Self {
        Self::new()
    }
}

#[derive(Clone, Copy, Debug)]
pub struct TmtcOutput {
    pub packets: Packets,
    pub directives: Directives,
    /// Kayıt indiriliyor: görev bir sonraki çevrimde de çalışmalı.
    pub retrieving: bool,
}

/// Süren kayıt indirme.
#[derive(Clone)]
struct Retrieval {
    /// Sıradaki aday kayıt.
    next: u32,
    from_ms: u64,
    to_ms: u64,
    /// Bitince tamamlandığı bildirilecek istek.
    report_to: Option<RequestId>,
}

/// `S`, kayıt belleğine giden işaretçidir: bellek görevin yığınına sığmaz.
#[derive(Clone)]
pub struct Tmtc<S> {
    writer: TelemetryWriter,
    recorder: TelemetryWriter,
    store: S,
    retrieval: Option<Retrieval>,
    directives: Directives,
    /// En son bildirilen mod ve arıza.
    mode: Mode,
    fault: Option<Fault>,
    accepted: u16,
    rejected: u16,
    runs: u32,
}

impl<S: DerefMut<Target = Store>> Tmtc<S> {
    pub fn new(store: S) -> Self {
        Self {
            writer: TelemetryWriter::default(),
            recorder: TelemetryWriter::for_records(),
            store,
            retrieval: None,
            directives: Directives::new(),
            mode: Mode::Boot,
            fault: None,
            accepted: 0,
            rejected: 0,
            runs: 0,
        }
    }

    pub fn run(&mut self, input: &TmtcInput) -> TmtcOutput {
        self.runs = self.runs.wrapping_add(1);
        let mut packets = Packets::new();
        let mut send = |writer: &mut TelemetryWriter, telemetry| {
            packets.push(writer.write(&telemetry, input.time_us));
        };
        if let Some(packet) = &input.telecommand {
            match pus::decode_telecommand(packet) {
                Ok(request) => {
                    self.accepted = self.accepted.wrapping_add(1);
                    // Çözülen paketin başlığı tamdır.
                    let id = RequestId::of(packet);
                    if let Some(id) = id.filter(|_| request.report_acceptance) {
                        send(&mut self.writer, Telemetry::Accepted(id));
                    }
                    self.execute(request.command);
                    if request.command == Telecommand::Ping {
                        send(&mut self.writer, Telemetry::Pong);
                    }
                    let completed = id.filter(|_| request.report_completion);
                    if let Telecommand::Retrieve { from_us, to_us } = request.command {
                        self.retrieval = Some(Retrieval {
                            next: 0,
                            from_ms: from_us / 1_000,
                            to_ms: to_us / 1_000,
                            report_to: completed,
                        });
                    } else if let Some(id) = completed {
                        send(&mut self.writer, Telemetry::Completed(id));
                    }
                }
                Err(reason) => {
                    self.rejected = self.rejected.wrapping_add(1);
                    // Başkasına giden pakete yanıt verilmez.
                    let id = RequestId::of(packet).filter(|_| reason != Rejection::WrongApid);
                    if let Some(id) = id {
                        send(&mut self.writer, Telemetry::Rejected(id, reason));
                    }
                }
            }
        }

        let (mode, fault) = (input.adcs.mode, input.fdir.fault);
        // Arıza moddan önce: güvenli modun nedeni önce okunur.
        if fault != self.fault {
            let event = match (self.fault, fault) {
                (_, Some(now)) => Event::FaultRaised(now),
                (Some(before), None) => Event::FaultCleared(before),
                (None, None) => unreachable!("arıza değişti"),
            };
            send(&mut self.writer, Telemetry::Event(event));
            self.record(input, Telemetry::Event(event));
            self.fault = fault;
        }
        if mode != self.mode {
            let event = Event::ModeChanged {
                from: self.mode,
                to: mode,
            };
            send(&mut self.writer, Telemetry::Event(event));
            self.record(input, Telemetry::Event(event));
            self.mode = mode;
        }
        if input.report {
            let housekeeping = self.housekeeping(input);
            send(&mut self.writer, Telemetry::Housekeeping(housekeeping));
            if input.cycle.is_multiple_of(RECORD_EVERY) {
                self.record(input, Telemetry::Housekeeping(housekeeping));
            }
        }
        // Canlı telemetri önce gelir; kayıtlar boş çevrimleri doldurur.
        if packets.is_empty()
            && input.radio_backlog <= BACKLOG_LIMIT
            && let Some(packet) = self.next_record(input.time_us)
        {
            packets.push(packet);
        }
        TmtcOutput {
            packets,
            directives: self.directives,
            retrieving: self.retrieval.is_some(),
        }
    }

    fn record(&mut self, input: &TmtcInput, telemetry: Telemetry) {
        let packet = self.recorder.write(&telemetry, input.time_us);
        self.store.push(input.time_us, packet);
    }

    /// İndirilecek sıradaki kayıt; kalmadıysa isteğin tamamlandı bildirimi.
    fn next_record(&mut self, time_us: u64) -> Option<Packet> {
        let r = self.retrieval.as_mut()?;
        if let Some((n, packet)) = self.store.find(r.next, r.from_ms, r.to_ms) {
            r.next = n + 1;
            return Some(packet);
        }
        let id = self.retrieval.take()?.report_to?;
        Some(self.writer.write(&Telemetry::Completed(id), time_us))
    }

    fn execute(&mut self, command: Telecommand) {
        let d = &mut self.directives;
        match command {
            Telecommand::Ping | Telecommand::Retrieve { .. } => {}
            Telecommand::EnterSafeMode => d.safe_mode = true,
            Telecommand::LeaveSafeMode => d.safe_mode = false,
            Telecommand::EnablePayload => d.payload_enabled = true,
            Telecommand::DisablePayload => d.payload_enabled = false,
            Telecommand::ClearFaults => d.fault_resets = d.fault_resets.wrapping_add(1),
        }
    }

    fn housekeeping(&self, input: &TmtcInput) -> Housekeeping {
        Housekeeping {
            cycle: input.cycle,
            mode: input.adcs.mode,
            fault: input.fdir.fault,
            invalid_measurements: input.adcs.invalid_total,
            battery_soc: input.eps.soc as f32,
            battery_v: input.eps.battery_v,
            battery_a: input.eps.battery_a,
            battery_charge_ah: input.eps.charge_ah as f32,
            battery_c: input.eps.battery_c.map(|c| c as f32),
            heater_on: input.eps.heater_on,
            position: input.position,
            attitude: input.adcs.attitude.map(|q| q.map(|x| x as f32)),
            pointing_error: input.adcs.pointing_error.map(|e| e as f32),
            sensor_disagreement: input.adcs.disagreement as f32,
            gyro_bias: narrow(input.adcs.gyro_bias),
            payload_on: input.payload_on,
            payload_enabled: self.directives.payload_enabled,
            accepted_commands: self.accepted,
            rejected_commands: self.rejected,
            records: self.store.total(),
            stored_records: self.store.len() as u16,
            runs: TaskRuns {
                adcs: input.adcs.runs,
                fdir: input.fdir.runs,
                eps: input.eps.runs,
                tmtc: self.runs,
            },
        }
    }
}
