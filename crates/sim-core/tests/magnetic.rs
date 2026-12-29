//! Manyetik alan, bağımsız yazılmış bir IGRF-14 uygulamasıyla aynı sonucu vermeli.

use sim_core::Vec3;
use sim_core::magnetic::MagneticField;
use spacelab_geomagnetism::igrf::{field_ecef, field_geocentric};

#[test]
fn field_matches_an_independent_igrf14() {
    let mut worst: f64 = 0.0;
    for year in [2025.0, 2027.0, 2030.0] {
        let field = MagneticField::new((year - 2000.0) * 365.25 - 0.5);
        for i in 0..2_000 {
            // Küreye eşit dağılan noktalar; ilki tam kutuptadır.
            let z = 1.0 - f64::from(i) / 1_000.0;
            let lon = f64::from(i) * 2.399_963;
            let side = (1.0 - z * z).max(0.0).sqrt();
            let r = 6_671_200.0 + f64::from(i % 11) * 100e3;
            let p = Vec3::new(side * lon.cos(), side * lon.sin(), z) * r;
            let reference = Vec3::from(field_ecef(p.into(), year));
            worst = worst.max((field.at(p) - reference).norm() * 1e9);
        }
    }
    println!("en büyük fark {worst:.1e} nT");
    assert!(worst < 1e-6, "{worst} nT");
}

/// Karşılaştırılan kütüphanenin 40 basamakla hesaplanmış kendi denetim değeri.
#[test]
fn field_matches_a_published_reference_value() {
    let (colatitude, longitude, r) = (1.0_f64, 0.5_f64, 6_771_250.0);
    let (st, ct) = colatitude.sin_cos();
    let (sl, cl) = longitude.sin_cos();
    let (up, south, east) = (
        Vec3::new(st * cl, st * sl, ct),
        Vec3::new(ct * cl, ct * sl, -st),
        Vec3::new(-sl, cl, 0.0),
    );
    let b = MagneticField::new(25.0 * 365.25 - 0.5).at(up * r) * 1e9;
    let expected = [-27_456.913_016_326, -24_377.518_236_579, 1_810.361_034_813];
    for (axis, value) in [up, south, east].iter().zip(expected) {
        assert!(
            (b.dot(axis) - value).abs() < 1e-6,
            "{value}: {}",
            b.dot(axis)
        );
    }
    assert!((field_geocentric(1.0, 0.5, 6_771.25, 2025.0)[0] - expected[0]).abs() < 1e-6);
}
