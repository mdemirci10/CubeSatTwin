//! Uçuş yazılımının manyetik alan modeli: IGRF-14'ün ilk 8 derecesi.
//!
//! Simülasyondaki alan 13. dereceye gider; aradaki fark 500 km'de yönde ortalama 0,09°, en çok
//! 0,3°'dir ve manyetometrenin kendi hatasından küçüktür. Katsayılar aynı resmî dosyadandır:
//! <https://www.ngdc.noaa.gov/IAGA/vmod/coeffs/igrf14coeffs.txt>.

use crate::math::{V3, dot, scale};

const DEGREE: usize = 8;
const TERMS: usize = (DEGREE + 1) * (DEGREE + 2) / 2 - 1;
const REFERENCE_RADIUS: f64 = 6_371_200.0;

/// Dünya ile dönen eksende konumdan (m, sıfır olamaz) aynı eksende alana, nT. 2025–2030 dışında
/// en yakın yılın katsayıları kullanılır.
pub fn field(position: V3, days: f64) -> V3 {
    // Kartezyen özyineleme (Cunningham; Montenbruck ve Gill, bölüm 3.2).
    const N: usize = DEGREE + 2;
    let r2 = dot(position, position);
    let [x, y, z] = scale(position, REFERENCE_RADIUS / r2);
    let rho = REFERENCE_RADIUS * REFERENCE_RADIUS / r2;
    let mut v = [[0.0; N]; N];
    let mut w = [[0.0; N]; N];
    v[0][0] = libm::sqrt(rho);
    for m in 0..N {
        if m > 0 {
            let k = (2 * m - 1) as f64;
            v[m][m] = k * (x * v[m - 1][m - 1] - y * w[m - 1][m - 1]);
            w[m][m] = k * (x * w[m - 1][m - 1] + y * v[m - 1][m - 1]);
        }
        for n in m + 1..N {
            let a = (2 * n - 1) as f64 * z;
            let b = (n + m - 1) as f64 * rho;
            let (v2, w2) = if n > m + 1 {
                (v[n - 2][m], w[n - 2][m])
            } else {
                (0.0, 0.0)
            };
            let d = (n - m) as f64;
            v[n][m] = (a * v[n - 1][m] - b * v2) / d;
            w[n][m] = (a * w[n - 1][m] - b * w2) / d;
        }
    }

    let years = ((days + 0.5) / 365.25 - 25.0).clamp(0.0, 5.0);
    let mut field = [0.0; 3];
    let mut row = IGRF14.iter();
    for n in 1..=DEGREE {
        let (v, w) = (&v[n + 1], &w[n + 1]);
        // Schmidt yarı normalleştirmesi: √((2 − δₘ₀)(n − m)!/(n + m)!)
        let mut schmidt = 1.0;
        for (m, &[g, h, g_rate, h_rate]) in row.by_ref().take(n + 1).enumerate() {
            if m > 0 {
                let first = if m == 1 { 2.0 } else { 1.0 };
                schmidt *= libm::sqrt(first / ((n + m) * (n - m + 1)) as f64);
            }
            let g = (g + years * g_rate) * schmidt;
            let h = (h + years * h_rate) * schmidt;
            if m == 0 {
                field[0] += g * v[1];
                field[1] += g * w[1];
            } else {
                let k = ((n - m + 2) * (n - m + 1)) as f64;
                field[0] += 0.5 * (g * v[m + 1] + h * w[m + 1] - k * (g * v[m - 1] + h * w[m - 1]));
                field[1] += 0.5 * (g * w[m + 1] - h * v[m + 1] + k * (g * w[m - 1] - h * v[m - 1]));
            }
            field[2] += (n - m + 1) as f64 * (g * v[m] + h * w[m]);
        }
    }
    field
}

/// Her satır `[g, h, ġ, ḣ]`, nT ve nT/yıl; sıra `m = 0..=n`.
#[rustfmt::skip]
const IGRF14: [[f64; 4]; TERMS] = [
    // n = 1
    [-29350.0, 0.0, 12.6, 0.0],
    [-1410.3, 4545.5, 10.0, -21.5],
    // n = 2
    [-2556.2, 0.0, -11.2, 0.0],
    [2950.9, -3133.6, -5.3, -27.3],
    [1648.7, -814.2, -8.3, -11.1],
    // n = 3
    [1360.9, 0.0, -1.5, 0.0],
    [-2404.2, -56.9, -4.4, 3.8],
    [1243.8, 237.6, 0.4, -0.2],
    [453.4, -549.6, -15.6, -3.9],
    // n = 4
    [894.7, 0.0, -1.7, 0.0],
    [799.6, 278.6, -2.3, -1.3],
    [55.8, -134.0, -5.8, 4.1],
    [-281.1, 212.0, 5.4, 1.6],
    [12.0, -375.4, -6.8, -4.1],
    // n = 5
    [-232.9, 0.0, 0.6, 0.0],
    [369.0, 45.3, 1.3, -0.5],
    [187.2, 220.0, 0.0, 2.1],
    [-138.7, -122.9, 0.7, 0.5],
    [-141.9, 42.9, 2.3, 1.7],
    [20.9, 106.2, 1.0, 1.9],
    // n = 6
    [64.3, 0.0, -0.2, 0.0],
    [63.8, -18.4, -0.3, 0.3],
    [76.7, 16.8, 0.8, -1.6],
    [-115.7, 48.9, 1.2, -0.4],
    [-40.9, -59.8, -0.8, 0.8],
    [14.9, 10.9, 0.4, 0.7],
    [-60.8, 72.8, 0.9, 0.9],
    // n = 7
    [79.6, 0.0, -0.1, 0.0],
    [-76.9, -48.9, -0.1, 0.6],
    [-8.8, -14.4, -0.1, 0.5],
    [59.3, -1.0, 0.5, -0.7],
    [15.8, 23.5, -0.1, 0.0],
    [2.5, -7.4, -0.8, -0.9],
    [-11.2, -25.1, -0.8, 0.5],
    [14.3, -2.2, 0.9, -0.3],
    // n = 8
    [23.1, 0.0, -0.1, 0.0],
    [10.9, 7.2, 0.2, -0.3],
    [-17.5, -12.6, 0.0, 0.4],
    [2.0, 11.5, 0.4, -0.3],
    [-21.8, -9.7, -0.1, 0.4],
    [16.9, 12.7, 0.3, -0.5],
    [14.9, 0.7, 0.1, -0.6],
    [-16.8, -5.2, 0.0, 0.3],
    [1.0, 3.9, 0.3, 0.2],
];
