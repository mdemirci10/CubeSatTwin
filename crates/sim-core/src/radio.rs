//! Yer istasyonu: görüş geometrisi, geçişler ve telsiz hattı.
//!
//! Sadeleştirmeler: antenler her yöne aynı kazançla bakar (uydunun yönelimi hattı etkilemez),
//! hava ve yağmur sabit bir kayıptır, iki yön birbirini bozmaz, uydu Doppler'i sorunsuz izler.

use std::collections::VecDeque;

use crate::atmosphere::EARTH_FLATTENING;
use crate::rng::Rng;
use crate::{EARTH_RADIUS, Vec3, environment, gravity};

const SPEED_OF_LIGHT: f64 = 299_792_458.0;
/// 1/k, dB·K·Hz/W.
const INVERSE_BOLTZMANN: f64 = 228.599;

#[derive(Clone, Debug, PartialEq)]
pub struct GroundStation {
    pub name: String,
    /// WGS-84 enlem ve boylam (rad), elipsoitten yükseklik (m).
    pub latitude: f64,
    pub longitude: f64,
    pub altitude: f64,
    /// Bunun altında hat kurulmaz, rad.
    pub minimum_elevation: f64,
}

impl Default for GroundStation {
    fn default() -> Self {
        Self {
            name: "Ankara".into(),
            latitude: 39.9_f64.to_radians(),
            longitude: 32.8_f64.to_radians(),
            altitude: 900.0,
            minimum_elevation: 5.0_f64.to_radians(),
        }
    }
}

/// İstasyondan uyduya bakış.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Look {
    /// Ufuktan yükseklik, rad.
    pub elevation: f64,
    /// Kuzeyden doğuya, 0–2π rad.
    pub azimuth: f64,
    /// m
    pub range: f64,
}

/// Uydunun istasyondan görüldüğü bir aralık; süreler verilen andan itibaren, s.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Pass {
    pub start: f64,
    pub end: f64,
    pub maximum_elevation: f64,
}

impl GroundStation {
    /// Dünya ile dönen eksende konum, m.
    pub fn position(&self) -> Vec3 {
        let e2 = EARTH_FLATTENING * (2.0 - EARTH_FLATTENING);
        let (s, c) = self.latitude.sin_cos();
        let n = EARTH_RADIUS / (1.0 - e2 * s * s).sqrt();
        let side = (n + self.altitude) * c;
        let (east, north) = self.longitude.sin_cos();
        Vec3::new(
            side * north,
            side * east,
            (n * (1.0 - e2) + self.altitude) * s,
        )
    }

    /// `position`: uydunun ECI konumu.
    pub fn look(&self, position: Vec3, days: f64) -> Look {
        let line = environment::earth_to_eci(days).inverse() * position - self.position();
        let ((sin_lat, cos_lat), (sin_lon, cos_lon)) =
            (self.latitude.sin_cos(), self.longitude.sin_cos());
        let up = Vec3::new(cos_lat * cos_lon, cos_lat * sin_lon, sin_lat);
        let east = Vec3::new(-sin_lon, cos_lon, 0.0);
        let north = up.cross(&east);
        let range = line.norm();
        Look {
            elevation: (line.dot(&up) / range).asin(),
            azimuth: line
                .dot(&east)
                .atan2(line.dot(&north))
                .rem_euclid(std::f64::consts::TAU),
            range,
        }
    }

    pub fn sees(&self, look: &Look) -> bool {
        look.elevation >= self.minimum_elevation
    }

    /// Önümüzdeki `duration` saniyedeki geçişler. Yörünge yalnızca çekimle ilerletilir;
    /// sürükleme bir günde uyduyu yaklaşık iki saniye öne geçirir.
    pub fn passes(&self, position: Vec3, velocity: Vec3, days: f64, duration: f64) -> Vec<Pass> {
        let mut passes = Vec::new();
        let mut current: Option<Pass> = None;
        let (mut p, mut v, mut t) = (position, velocity, 0.0);
        while t < duration {
            let elevation = self.look(p, days + t / 86_400.0).elevation;
            if elevation >= self.minimum_elevation {
                let pass = current.get_or_insert(Pass {
                    start: t,
                    end: t,
                    maximum_elevation: elevation,
                });
                pass.end = t;
                pass.maximum_elevation = pass.maximum_elevation.max(elevation);
            } else {
                passes.extend(current.take());
            }
            // Ufka uzakken 10 saniyede 10° yükselemez.
            let near = elevation > self.minimum_elevation - 10_f64.to_radians();
            let dt = if near { 1.0 } else { 10.0 };
            (p, v) = coast(p, v, dt);
            t += dt;
        }
        passes.extend(current);
        passes
    }
}

/// Konum ve hızı yalnızca çekimle `dt` saniye ilerletir (RK4); `dt` negatif olabilir.
pub fn coast(p: Vec3, v: Vec3, dt: f64) -> (Vec3, Vec3) {
    let half = dt / 2.0;
    let (v1, a1) = (v, gravity(p));
    let (v2, a2) = (v + a1 * half, gravity(p + v1 * half));
    let (v3, a3) = (v + a2 * half, gravity(p + v2 * half));
    let (v4, a4) = (v + a3 * dt, gravity(p + v3 * dt));
    (
        p + (v1 + 2.0 * (v2 + v3) + v4) * (dt / 6.0),
        v + (a1 + 2.0 * (a2 + a3) + a4) * (dt / 6.0),
    )
}

/// Hattın bir yönü.
#[derive(Clone, Debug, PartialEq)]
pub struct Channel {
    /// Hz
    pub frequency: f64,
    /// Vericinin eşdeğer yayın gücü (EIRP), dBW.
    pub transmit_power: f64,
    /// Alıcının kazanç / gürültü sıcaklığı oranı (G/T), dB/K.
    pub receiver_quality: f64,
    /// Kutuplanma, yöneltme, hava ve gerçekleme kayıplarının toplamı, dB.
    pub losses: f64,
    /// bit/s
    pub bit_rate: f64,
}

impl Channel {
    /// Bit enerjisi / gürültü yoğunluğu (Eb/N0), dB.
    pub fn signal_to_noise(&self, range: f64) -> f64 {
        let wavelength = SPEED_OF_LIGHT / self.frequency;
        let spreading = 20.0 * (4.0 * std::f64::consts::PI * range / wavelength).log10();
        self.transmit_power - spreading - self.losses + self.receiver_quality + INVERSE_BOLTZMANN
            - 10.0 * self.bit_rate.log10()
    }

    /// `bytes` baytlık çerçevede en az bir bitin bozulma olasılığı (evre uyumsuz FSK).
    /// Hata düzeltme kodu yoktur: tek bozuk bit paketi kaybettirir.
    pub fn frame_loss(&self, range: f64, bytes: usize) -> f64 {
        let ratio = 10f64.powf(self.signal_to_noise(range) / 10.0);
        let bit_error = 0.5 * (-ratio / 2.0).exp();
        1.0 - (1.0 - bit_error).powf(8.0 * bytes as f64)
    }
}

#[derive(Clone, Debug, PartialEq)]
pub struct RadioSystem {
    pub downlink: Channel,
    pub uplink: Channel,
    /// Her paketin önüne ve arkasına eklenen eşzamanlama ve adres baytları.
    pub framing_bytes: usize,
}

impl Default for RadioSystem {
    fn default() -> Self {
        Self {
            // 0,5 W, yönsüz uydu anteni; yerde 12 dBi'lik anten.
            downlink: Channel {
                frequency: 437e6,
                transmit_power: -4.0,
                receiver_quality: -15.0,
                losses: 7.0,
                bit_rate: 9_600.0,
            },
            // 10 W, aynı anten; uyduda gürültülü alıcı.
            uplink: Channel {
                frequency: 145.9e6,
                transmit_power: 21.0,
                receiver_quality: -30.0,
                losses: 7.0,
                bit_rate: 1_200.0,
            },
            framing_bytes: 20,
        }
    }
}

/// Hattın bir yönü: sırayla yayımlanan paketler.
#[derive(Clone)]
struct Line {
    channel: Channel,
    framing_bytes: usize,
    /// Yayının biteceği an ve paket.
    queue: VecDeque<(f64, Vec<u8>)>,
    free_at: f64,
    rng: Rng,
}

impl Line {
    fn new(channel: Channel, framing_bytes: usize, seed: u64) -> Self {
        Self {
            channel,
            framing_bytes,
            queue: VecDeque::new(),
            free_at: 0.0,
            rng: Rng::new(seed),
        }
    }

    fn send(&mut self, now: f64, bytes: &[u8]) {
        let bits = 8.0 * (bytes.len() + self.framing_bytes) as f64;
        self.free_at = self.free_at.max(now) + bits / self.channel.bit_rate;
        self.queue.push_back((self.free_at, bytes.to_vec()));
    }

    fn receive(&mut self, now: f64, range: f64, visible: bool) -> Option<Vec<u8>> {
        let delay = range / SPEED_OF_LIGHT;
        while let Some((_, bytes)) = self.queue.pop_front_if(|(end, _)| *end + delay <= now) {
            let loss = self
                .channel
                .frame_loss(range, bytes.len() + self.framing_bytes);
            if visible && self.rng.uniform() > loss {
                return Some(bytes);
            }
        }
        None
    }
}

/// Uydu ile istasyon arasındaki telsiz: paketler sırayla yayımlanır, yolda gecikir ve kaybolur.
/// Görüş dışında yayımlanan paket hiçbir yere ulaşmaz.
#[derive(Clone)]
pub struct Radio {
    station: GroundStation,
    down: Line,
    up: Line,
}

impl Radio {
    pub fn new(station: GroundStation, system: RadioSystem, seed: u64) -> Self {
        let line = |channel, tag| Line::new(channel, system.framing_bytes, seed ^ tag);
        Self {
            station,
            down: line(system.downlink.clone(), 0x444F_574E_0000_0000),
            up: line(system.uplink.clone(), 0x5550_0000_0000_0000),
        }
    }

    pub fn send_down(&mut self, now: f64, bytes: &[u8]) {
        self.down.send(now, bytes);
    }

    pub fn send_up(&mut self, now: f64, bytes: &[u8]) {
        self.up.send(now, bytes);
    }

    /// Uydunun gönderme tamponunda bekleyen bayt.
    pub fn down_backlog(&self, now: f64) -> f64 {
        let waiting = (self.down.free_at - now).max(0.0);
        (waiting * self.down.channel.bit_rate / 8.0).round()
    }

    /// Yere ulaşan sıradaki paket.
    pub fn receive_down(&mut self, now: f64, look: &Look) -> Option<Vec<u8>> {
        let visible = self.station.sees(look);
        self.down.receive(now, look.range, visible)
    }

    /// Uyduya ulaşan sıradaki paket.
    pub fn receive_up(&mut self, now: f64, look: &Look) -> Option<Vec<u8>> {
        let visible = self.station.sees(look);
        self.up.receive(now, look.range, visible)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{Actuation, Scenario, Simulation};

    fn overhead(range: f64) -> Look {
        Look {
            elevation: 1.0,
            azimuth: 0.0,
            range,
        }
    }

    /// Elle hesaplanan bütçe: 437 MHz'te 2.078 km'nin yayılma kaybı 151,6 dB'dir.
    #[test]
    fn link_budget_matches_a_hand_calculation() {
        let system = RadioSystem::default();
        let ratio = system.downlink.signal_to_noise(2_078e3);
        let expected = -4.0 - 151.61 - 7.0 - 15.0 + 228.6 - 39.82;
        assert!((ratio - expected).abs() < 0.02, "{ratio}");
        // Ufukta paketlerin bir bölümü kaybolur, tepede hiçbiri.
        let low = system.downlink.frame_loss(2_078e3, 129);
        let high = system.downlink.frame_loss(500e3, 129);
        println!("Eb/N0 {ratio:.1} dB; kayıp ufukta %{:.0}", low * 100.0);
        assert!((0.2..0.8).contains(&low) && high < 1e-9);
        assert!(system.uplink.frame_loss(2_078e3, 35) < 1e-9);
    }

    #[test]
    fn packets_queue_behind_each_other_and_arrive_late() {
        let station = GroundStation::default();
        let mut radio = Radio::new(station, RadioSystem::default(), 1);
        let look = overhead(600e3);
        for k in 0..3u8 {
            radio.send_down(10.0, &[k; 100]);
        }
        assert_eq!(radio.down_backlog(10.0), 360.0);
        assert_eq!(radio.down_backlog(10.25), 60.0);
        assert_eq!(radio.down_backlog(11.0), 0.0);
        // 120 bayt 9.600 bit/s'te 0,1 s sürer; ışık 600 km'yi 2 ms'de alır.
        assert_eq!(radio.receive_down(10.1, &look), None);
        for k in 0..3u8 {
            let at = 10.1 + 0.1 * f64::from(k) + 600e3 / SPEED_OF_LIGHT;
            assert_eq!(radio.receive_down(at - 1e-6, &look), None);
            let got = radio.receive_down(at + 1e-6, &look).unwrap();
            assert_eq!(got, [k; 100]);
            assert_eq!(radio.receive_down(at + 1e-6, &look), None);
        }
    }

    #[test]
    fn nothing_arrives_below_the_horizon_and_losses_match_the_budget() {
        let mut radio = Radio::new(GroundStation::default(), RadioSystem::default(), 1);
        let hidden = Look {
            elevation: 0.05,
            ..overhead(500e3)
        };
        radio.send_down(0.0, &[0; 10]);
        radio.send_up(0.0, &[0; 10]);
        assert_eq!(radio.receive_down(1.0, &hidden), None);
        assert_eq!(radio.receive_up(1.0, &hidden), None);
        // Görüş dışında yayımlanan paket sonradan da gelmez.
        assert_eq!(radio.receive_down(2.0, &overhead(500e3)), None);

        let look = overhead(2_078e3);
        let sent = 20_000;
        let arrived = (0..sent)
            .filter(|k| {
                let now = 10.0 + f64::from(*k);
                radio.send_down(now, &[0; 109]);
                radio.receive_down(now + 0.9, &look).is_some()
            })
            .count();
        let loss = 1.0 - arrived as f64 / f64::from(sent);
        let expected = RadioSystem::default().downlink.frame_loss(2_078e3, 129);
        assert!((loss - expected).abs() < 0.02, "{loss} {expected}");
    }

    /// Öngörülen geçişler, sürüklemeli tam simülasyonun gördükleriyle aynı olmalı.
    #[test]
    fn predicted_passes_match_the_simulation() {
        let mut sim = Simulation::new(Scenario::default());
        let station = GroundStation::default();
        let (p, v) = (sim.state.position, sim.state.velocity);
        let predicted = station.passes(p, v, sim.days(), 86_400.0);
        let mut seen: Vec<Pass> = Vec::new();
        let mut inside = false;
        while sim.state.time < 86_400.0 {
            let t = sim.state.time;
            let look = station.look(sim.state.position, sim.days());
            if station.sees(&look) {
                if !inside {
                    seen.push(Pass {
                        start: t,
                        end: t,
                        maximum_elevation: 0.0,
                    });
                }
                let pass = seen.last_mut().unwrap();
                pass.end = t;
                pass.maximum_elevation = pass.maximum_elevation.max(look.elevation);
            }
            inside = station.sees(&look);
            sim.step(0.1, &Actuation::default());
        }
        assert_eq!(predicted.len(), seen.len());
        assert!((4..=8).contains(&seen.len()), "{} geçiş", seen.len());
        for (a, b) in predicted.iter().zip(&seen) {
            println!(
                "{:.0}. s: {:.0} s sürüyor, en çok {:.1}°; öngörü farkı {:+.1} s",
                b.start,
                b.end - b.start,
                b.maximum_elevation.to_degrees(),
                a.start - b.start
            );
            assert!((a.start - b.start).abs() < 5.0 && (a.end - b.end).abs() < 5.0);
            assert!((a.maximum_elevation - b.maximum_elevation).abs() < 0.03);
        }
    }
}
