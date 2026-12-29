//! Uçuş yazılımının bildiği dünya: saatten Güneş'in, konumdan manyetik alan.
//!
//! Simülasyondan ayrı yazılmıştır. Manyetik alan modeli bilerek ondan kabadır ([`crate::igrf`]);
//! Güneş ve Dünya'nın dönüşü ise aynı formüllere dayanır.

use crate::igrf;
use crate::math::{V3, norm, scale};

const DEG: f64 = core::f64::consts::PI / 180.0;

/// Protokoldeki GPS zamanından J2000'den beri geçen güne.
pub fn days(time_us: u64) -> f64 {
    time_us as f64 / 86_400e6
}

/// Dünya'dan Güneş'e birim vektör, ECI.
pub fn sun_direction(days: f64) -> V3 {
    let g = (357.528 + 0.985_600_3 * days) * DEG;
    let mean = 280.460 + 0.985_647_4 * days;
    let longitude = (mean + 1.915 * libm::sin(g) + 0.020 * libm::sin(2.0 * g)) * DEG;
    let tilt = (23.439 - 4e-7 * days) * DEG;
    let (sin, cos) = (libm::sin(longitude), libm::cos(longitude));
    [cos, libm::cos(tilt) * sin, libm::sin(tilt) * sin]
}

/// Manyetik alan, ECI, tesla. Konum sıfır olamaz.
pub fn field(position: V3, days: f64) -> V3 {
    let theta = (280.460_618_37 + 360.985_647_366_29 * days) * DEG;
    let (sin, cos) = (libm::sin(theta), libm::cos(theta));
    let [x, y, z] = position;
    let [bx, by, bz] = igrf::field([cos * x + sin * y, cos * y - sin * x, z], days);
    scale([cos * bx - sin * by, sin * bx + cos * by, bz], 1e-9)
}

/// GPS konumu alçak yörüngeye uymuyorsa kullanılmaz.
pub fn plausible_position(position: V3) -> bool {
    (6.45e6..9.0e6).contains(&norm(position))
}
