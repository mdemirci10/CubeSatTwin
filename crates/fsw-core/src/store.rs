//! Görüş dışındayken üretilen telemetrinin saklandığı bellek.

use twin_protocol::pus::Packet;

/// 30 saniyede bir durum kaydıyla yaklaşık 25 saat; en uzun geçiş arası bunun yarısından kısadır.
const CAPACITY: usize = 3_000;

#[derive(Clone, Copy)]
struct Record {
    time_ms: u64,
    packet: Packet,
}

/// Halka bellek: dolunca en eski kaydın üstüne yazılır. Kayıtlar açılıştan beri kaçıncı
/// olduklarıyla anılır.
#[derive(Clone)]
pub struct Store {
    records: [Record; CAPACITY],
    total: u32,
}

impl Default for Store {
    fn default() -> Self {
        Self::new()
    }
}

impl Store {
    pub const fn new() -> Self {
        let empty = Record {
            time_ms: 0,
            packet: Packet::EMPTY,
        };
        Self {
            records: [empty; CAPACITY],
            total: 0,
        }
    }

    /// Açılıştan beri yazılan kayıt sayısı.
    pub fn total(&self) -> u32 {
        self.total
    }

    /// Hâlâ bellekte olan kayıt sayısı.
    pub fn len(&self) -> u32 {
        self.total.min(CAPACITY as u32)
    }

    pub fn is_empty(&self) -> bool {
        self.total == 0
    }

    pub(crate) fn push(&mut self, time_us: u64, packet: Packet) {
        self.records[self.total as usize % CAPACITY] = Record {
            time_ms: time_us / 1_000,
            packet,
        };
        self.total += 1;
    }

    /// `from`'uncu veya bellekteki ondan sonraki ilk kayıt; zamanı [`from_ms`, `to_ms`] içinde
    /// olmalı. Sırası ve paketi döner.
    pub(crate) fn find(&self, from: u32, from_ms: u64, to_ms: u64) -> Option<(u32, Packet)> {
        let oldest = self.total - self.len();
        (from.max(oldest)..self.total)
            .map(|n| (n, &self.records[n as usize % CAPACITY]))
            .find(|(_, r)| r.time_ms >= from_ms)
            .filter(|(_, r)| r.time_ms <= to_ms)
            .map(|(n, r)| (n, r.packet))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_oldest_records_are_overwritten() {
        let mut store = Store::new();
        assert!(store.is_empty() && store.find(0, 0, u64::MAX).is_none());
        let packet = |n: u32| Packet::new(&n.to_be_bytes()).unwrap();
        let count = CAPACITY as u32 + 10;
        for n in 0..count {
            store.push(u64::from(n) * 1_000_000, packet(n));
        }
        assert_eq!((store.total(), store.len()), (count, CAPACITY as u32));
        // Silinmiş kayıt istenirse en eski olan gelir.
        assert_eq!(store.find(0, 0, u64::MAX), Some((10, packet(10))));
        // Uçlar aralığa dahildir.
        assert_eq!(store.find(0, 50_000, 50_000), Some((50, packet(50))));
        assert_eq!(store.find(51, 50_000, 50_000), None);
        assert_eq!(store.find(0, 50_001, 50_999), None);
        assert_eq!(store.find(count, 0, u64::MAX), None);
    }
}
