//! Küçük vektör, matris ve kuaterniyon işlemleri.
//!
//! `nalgebra` bilerek kullanılmaz: Mac'te sistemin, RTEMS'te `libm`'in `sin`/`cos`'unu
//! çağırırdı ve iki koşu bit düzeyinde ayrılırdı.

pub type V3 = [f64; 3];
pub type M3 = [[f64; 3]; 3];
/// `[x, y, z, w]`, gövdeden ECI'ye dönüş.
pub type Quat = [f64; 4];

pub const IDENTITY: M3 = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];

pub fn widen(v: [f32; 3]) -> V3 {
    v.map(f64::from)
}

pub fn narrow(v: V3) -> [f32; 3] {
    v.map(|x| x as f32)
}

pub fn is_finite(v: V3) -> bool {
    v.iter().all(|x| x.is_finite())
}

pub fn add(a: V3, b: V3) -> V3 {
    [a[0] + b[0], a[1] + b[1], a[2] + b[2]]
}

pub fn sub(a: V3, b: V3) -> V3 {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

pub fn scale(a: V3, k: f64) -> V3 {
    a.map(|x| x * k)
}

pub fn dot(a: V3, b: V3) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

pub fn cross(a: V3, b: V3) -> V3 {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}

pub fn norm(a: V3) -> f64 {
    libm::sqrt(dot(a, a))
}

/// Sıfır veya sonlu olmayan vektörde `None`.
pub fn unit(a: V3) -> Option<V3> {
    let n = norm(a);
    (n.is_finite() && n > 0.0).then(|| scale(a, 1.0 / n))
}

/// Yönü koruyarak boyu sınırlar.
pub fn limit(a: V3, max: f64) -> V3 {
    let n = norm(a);
    if n > max { scale(a, max / n) } else { a }
}

/// İki birim vektör arasındaki açı, rad.
pub fn angle(a: V3, b: V3) -> f64 {
    libm::atan2(norm(cross(a, b)), dot(a, b))
}

/// `skew(a) · b = a × b`
pub fn skew(a: V3) -> M3 {
    [[0.0, -a[2], a[1]], [a[2], 0.0, -a[0]], [-a[1], a[0], 0.0]]
}

pub fn transpose(a: M3) -> M3 {
    core::array::from_fn(|i| core::array::from_fn(|j| a[j][i]))
}

pub fn mul(a: M3, b: M3) -> M3 {
    core::array::from_fn(|i| {
        core::array::from_fn(|j| a[i][0] * b[0][j] + a[i][1] * b[1][j] + a[i][2] * b[2][j])
    })
}

pub fn apply(a: M3, v: V3) -> V3 {
    a.map(|row| dot(row, v))
}

/// `a + k·b`
pub fn mix(a: M3, k: f64, b: M3) -> M3 {
    core::array::from_fn(|i| core::array::from_fn(|j| a[i][j] + k * b[i][j]))
}

pub fn symmetric(a: M3) -> M3 {
    core::array::from_fn(|i| core::array::from_fn(|j| 0.5 * (a[i][j] + a[j][i])))
}

/// Tersi yoksa `None`.
pub fn inverse(a: M3) -> Option<M3> {
    let [r0, r1, r2] = a;
    let (c0, c1, c2) = (cross(r1, r2), cross(r2, r0), cross(r0, r1));
    let det = dot(r0, c0);
    let k = 1.0 / det;
    k.is_finite()
        .then(|| core::array::from_fn(|i| [c0[i] * k, c1[i] * k, c2[i] * k]))
}

pub fn qmul(a: Quat, b: Quat) -> Quat {
    let (av, bv) = ([a[0], a[1], a[2]], [b[0], b[1], b[2]]);
    let v = add(add(scale(bv, a[3]), scale(av, b[3])), cross(av, bv));
    [v[0], v[1], v[2], a[3] * b[3] - dot(av, bv)]
}

pub fn conjugate(q: Quat) -> Quat {
    [-q[0], -q[1], -q[2], q[3]]
}

pub fn normalize(q: Quat) -> Quat {
    let k = 1.0 / libm::sqrt(q.iter().map(|x| x * x).sum::<f64>());
    q.map(|x| x * k)
}

/// Küçük dönüş vektöründen kuaterniyon; hatası açının küpüyle artar.
pub fn small_rotation(v: V3) -> Quat {
    normalize([0.5 * v[0], 0.5 * v[1], 0.5 * v[2], 1.0])
}

/// `q`'nun kısa yoldan dönüş vektörü; küçük açılarda tam, büyüklerde yönü doğrudur.
pub fn rotation_vector(q: Quat) -> V3 {
    let k = if q[3] < 0.0 { -2.0 } else { 2.0 };
    [k * q[0], k * q[1], k * q[2]]
}

pub fn rotate(q: Quat, v: V3) -> V3 {
    let u = [q[0], q[1], q[2]];
    let t = scale(cross(u, v), 2.0);
    add(add(v, scale(t, q[3])), cross(u, t))
}

/// `primary`'yi tam, `secondary`'yi olabildiğince hizalayan dönüş (TRIAD).
/// Çiftler `(gövde, ECI)` birim vektörleridir; iki yön paralele yakınsa `None`.
pub fn align(primary: (V3, V3), secondary: (V3, V3)) -> Option<Quat> {
    let axes = |p: V3, s: V3| {
        let side = cross(p, s);
        // 5°'den yakın yönler dönüşü belirlemeye yetmez.
        if norm(side) < 0.087 {
            return None;
        }
        let side = unit(side)?;
        Some([p, side, cross(p, side)])
    };
    let body = axes(primary.0, secondary.0)?;
    let eci = axes(primary.1, secondary.1)?;
    Some(from_matrix(mul(transpose(eci), body)))
}

fn from_matrix(m: M3) -> Quat {
    let trace = m[0][0] + m[1][1] + m[2][2];
    let q = if trace > 0.0 {
        [
            m[2][1] - m[1][2],
            m[0][2] - m[2][0],
            m[1][0] - m[0][1],
            1.0 + trace,
        ]
    } else if m[0][0] >= m[1][1] && m[0][0] >= m[2][2] {
        [
            1.0 + m[0][0] - m[1][1] - m[2][2],
            m[0][1] + m[1][0],
            m[0][2] + m[2][0],
            m[2][1] - m[1][2],
        ]
    } else if m[1][1] >= m[2][2] {
        [
            m[0][1] + m[1][0],
            1.0 - m[0][0] + m[1][1] - m[2][2],
            m[1][2] + m[2][1],
            m[0][2] - m[2][0],
        ]
    } else {
        [
            m[0][2] + m[2][0],
            m[1][2] + m[2][1],
            1.0 - m[0][0] - m[1][1] + m[2][2],
            m[1][0] - m[0][1],
        ]
    };
    normalize(q)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn close(a: V3, b: V3) -> bool {
        norm(sub(a, b)) < 1e-12
    }

    #[test]
    fn inverse_and_rotation_agree_with_their_definitions() {
        let a = [[4.0, 1.0, -2.0], [0.5, 3.0, 1.0], [2.0, -1.0, 5.0]];
        let id = mul(a, inverse(a).unwrap());
        for (row, expected) in id.iter().zip(IDENTITY) {
            assert!(close(*row, expected));
        }
        assert!(inverse([[1.0, 2.0, 3.0]; 3]).is_none());

        // z ekseninde +90°: x → y.
        let h = libm::sqrt(0.5);
        let q = [0.0, 0.0, h, h];
        assert!(close(rotate(q, [1.0, 0.0, 0.0]), [0.0, 1.0, 0.0]));
        let p = normalize([0.3, -0.2, 0.5, 0.7]);
        let v = [1.0, -2.0, 0.5];
        assert!(close(rotate(qmul(p, q), v), rotate(p, rotate(q, v))));
        assert!(close(rotate(conjugate(p), rotate(p, v)), v));
    }

    /// Matristen kuaterniyona geçişin dört dalı da denenir.
    #[test]
    fn align_recovers_known_rotations() {
        for q in [
            [0.1, 0.2, -0.1, 0.9],
            [0.9, 0.1, 0.2, 0.05],
            [0.1, -0.9, 0.2, 0.05],
            [0.2, 0.1, 0.9, -0.05],
        ] {
            let q = normalize(q);
            let (a, b) = ([0.0, 1.0, 0.0], unit([1.0, 0.3, 0.4]).unwrap());
            let found = align((a, rotate(q, a)), (b, rotate(q, b))).unwrap();
            for v in [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]] {
                assert!(close(rotate(found, v), rotate(q, v)));
            }
        }
        let x = [1.0, 0.0, 0.0];
        assert!(align((x, x), (x, [0.0, 1.0, 0.0])).is_none());
    }
}
