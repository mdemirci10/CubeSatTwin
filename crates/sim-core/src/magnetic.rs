//! Dünya'nın ana manyetik alanı: IGRF-14, 13. dereceye kadar küresel harmonikler.
//!
//! Katsayılar IAGA'nın resmî `igrf14coeffs.txt` dosyasının 2025 sütunu ve 2025–2030 değişimidir
//! (<https://www.ngdc.noaa.gov/IAGA/vmod/coeffs/igrf14coeffs.txt>). Model yalnızca çekirdekten
//! gelen alanı verir; kabuk ve uzay kaynaklı alanlar (sakin günde onlarca nT) içinde değildir.

use crate::Vec3;

const DEGREE: usize = 13;
const TERMS: usize = (DEGREE + 1) * (DEGREE + 2) / 2 - 1;
const REFERENCE_RADIUS: f64 = 6_371_200.0;

/// Belirli bir tarihteki alan. Katsayılar bir kez hazırlanır; günler içinde değişmez sayılır
/// (en hızlı katsayı günde 0,1 nT'den az değişir).
#[derive(Clone, Debug)]
pub struct MagneticField {
    /// `n` ve `m` sırasıyla, normalleştirmesi açılmış `g` ve `h`, tesla.
    terms: [[f64; 2]; TERMS],
}

impl MagneticField {
    /// `days`: J2000'den beri. Modelin geçerli olduğu 2025–2030 dışında en yakın yıl kullanılır.
    pub fn new(days: f64) -> Self {
        let years = ((days + 0.5) / 365.25 - 25.0).clamp(0.0, 5.0);
        let mut terms = [[0.0; 2]; TERMS];
        let mut i = 0;
        for n in 1..=DEGREE {
            // Schmidt yarı normalleştirmesi: √((2 − δₘ₀)(n − m)!/(n + m)!)
            let mut schmidt = 1.0;
            for m in 0..=n {
                if m > 0 {
                    let first = if m == 1 { 2.0 } else { 1.0 };
                    schmidt *= (first / ((n + m) * (n - m + 1)) as f64).sqrt();
                }
                let [g, h, g_rate, h_rate] = IGRF14[i];
                terms[i] = [g + years * g_rate, h + years * h_rate].map(|nt| nt * 1e-9 * schmidt);
                i += 1;
            }
        }
        Self { terms }
    }

    /// Dünya ile dönen eksende konumdan (m) aynı eksende alana, tesla.
    ///
    /// Kartezyen özyineleme (Cunningham; Montenbruck ve Gill, bölüm 3.2) kutuplarda tekil
    /// değildir ve trigonometri istemez.
    pub fn at(&self, position: Vec3) -> Vec3 {
        const N: usize = DEGREE + 2;
        let r2 = position.norm_squared();
        let p = position * (REFERENCE_RADIUS / r2);
        let rho = REFERENCE_RADIUS * REFERENCE_RADIUS / r2;

        // V ve W: (a/r)ⁿ⁺¹ Pₙₘ(sin φ) cos mλ ve sin mλ.
        let mut v = [[0.0; N]; N];
        let mut w = [[0.0; N]; N];
        v[0][0] = rho.sqrt();
        for m in 0..N {
            if m > 0 {
                let k = (2 * m - 1) as f64;
                v[m][m] = k * (p.x * v[m - 1][m - 1] - p.y * w[m - 1][m - 1]);
                w[m][m] = k * (p.x * w[m - 1][m - 1] + p.y * v[m - 1][m - 1]);
            }
            for n in m + 1..N {
                let a = (2 * n - 1) as f64 * p.z;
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

        // B = −∇V
        let mut field = Vec3::zeros();
        let mut i = 0;
        for n in 1..=DEGREE {
            for m in 0..=n {
                let [g, h] = self.terms[i];
                i += 1;
                let (v, w) = (&v[n + 1], &w[n + 1]);
                if m == 0 {
                    field.x += g * v[1];
                    field.y += g * w[1];
                } else {
                    let k = ((n - m + 2) * (n - m + 1)) as f64;
                    field.x +=
                        0.5 * (g * v[m + 1] + h * w[m + 1] - k * (g * v[m - 1] + h * w[m - 1]));
                    field.y +=
                        0.5 * (g * w[m + 1] - h * v[m + 1] + k * (g * w[m - 1] - h * v[m - 1]));
                }
                field.z += (n - m + 1) as f64 * (g * v[m] + h * w[m]);
            }
        }
        field
    }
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
    // n = 9
    [4.7, 0.0, 0.0, 0.0],
    [8.0, -24.8, 0.0, 0.0],
    [3.0, 12.1, 0.0, 0.0],
    [-0.2, 8.3, 0.0, 0.0],
    [-2.5, -3.4, 0.0, 0.0],
    [-13.1, -5.3, 0.0, 0.0],
    [2.4, 7.2, 0.0, 0.0],
    [8.6, -0.6, 0.0, 0.0],
    [-8.7, 0.8, 0.0, 0.0],
    [-12.8, 9.8, 0.0, 0.0],
    // n = 10
    [-1.3, 0.0, 0.0, 0.0],
    [-6.4, 3.3, 0.0, 0.0],
    [0.2, 0.1, 0.0, 0.0],
    [2.0, 2.5, 0.0, 0.0],
    [-1.0, 5.4, 0.0, 0.0],
    [-0.5, -9.0, 0.0, 0.0],
    [-0.9, 0.4, 0.0, 0.0],
    [1.5, -4.2, 0.0, 0.0],
    [0.9, -3.8, 0.0, 0.0],
    [-2.6, 0.9, 0.0, 0.0],
    [-3.9, -9.0, 0.0, 0.0],
    // n = 11
    [3.0, 0.0, 0.0, 0.0],
    [-1.4, 0.0, 0.0, 0.0],
    [-2.5, 2.8, 0.0, 0.0],
    [2.4, -0.6, 0.0, 0.0],
    [-0.6, 0.1, 0.0, 0.0],
    [0.0, 0.5, 0.0, 0.0],
    [-0.6, -0.3, 0.0, 0.0],
    [-0.1, -1.2, 0.0, 0.0],
    [1.1, -1.7, 0.0, 0.0],
    [-1.0, -2.9, 0.0, 0.0],
    [-0.1, -1.8, 0.0, 0.0],
    [2.6, -2.3, 0.0, 0.0],
    // n = 12
    [-2.0, 0.0, 0.0, 0.0],
    [-0.1, -1.2, 0.0, 0.0],
    [0.4, 0.6, 0.0, 0.0],
    [1.2, 1.0, 0.0, 0.0],
    [-1.2, -1.5, 0.0, 0.0],
    [0.6, 0.0, 0.0, 0.0],
    [0.5, 0.6, 0.0, 0.0],
    [0.5, -0.2, 0.0, 0.0],
    [-0.1, 0.8, 0.0, 0.0],
    [-0.5, 0.1, 0.0, 0.0],
    [-0.2, -0.9, 0.0, 0.0],
    [-1.2, 0.1, 0.0, 0.0],
    [-0.7, 0.2, 0.0, 0.0],
    // n = 13
    [0.2, 0.0, 0.0, 0.0],
    [-0.9, -0.9, 0.0, 0.0],
    [0.6, 0.7, 0.0, 0.0],
    [0.7, 1.2, 0.0, 0.0],
    [-0.2, -0.3, 0.0, 0.0],
    [0.5, -1.3, 0.0, 0.0],
    [0.1, -0.1, 0.0, 0.0],
    [0.7, 0.2, 0.0, 0.0],
    [0.0, -0.2, 0.0, 0.0],
    [0.3, 0.5, 0.0, 0.0],
    [0.2, 0.6, 0.0, 0.0],
    [0.4, -0.6, 0.0, 0.0],
    [-0.5, -0.3, 0.0, 0.0],
    [-0.4, -0.5, 0.0, 0.0],
];
