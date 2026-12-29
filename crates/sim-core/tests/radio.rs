//! İstasyondan bakış açılarının bağımsız yazılmış `satkit` ile karşılaştırması.

use satkit::ITRFCoord;
use sim_core::radio::GroundStation;
use sim_core::{Vec3, environment};

#[test]
fn look_angles_match_satkit() {
    let days = 9_858.3;
    for (latitude, longitude, altitude) in [
        (39.9, 32.8, 900.0),
        (-33.9, 18.4, 0.0),
        (78.2, 15.4, 450.0),
        (0.0, -179.0, 10.0),
    ] {
        let station = GroundStation {
            latitude: f64::to_radians(latitude),
            longitude: f64::to_radians(longitude),
            altitude,
            ..GroundStation::default()
        };
        let reference = ITRFCoord::from_geodetic_deg(latitude, longitude, altitude);
        for k in 0..200 {
            let (a, b) = (f64::from(k) * 0.37, f64::from(k) * 0.11);
            let fixed = Vec3::new(a.cos() * b.cos(), a.sin() * b.cos(), b.sin()) * 6.88e6;
            let look = station.look(environment::earth_to_eci(days) * fixed, days);
            let enu = ITRFCoord::from([fixed.x, fixed.y, fixed.z]).to_enu(&reference);
            let (e, n, u) = (enu[0], enu[1], enu[2]);
            let range = (e * e + n * n + u * u).sqrt();
            assert!((look.range - range).abs() < 1e-3);
            assert!((look.elevation - (u / range).asin()).abs() < 1e-8);
            let turn = (look.azimuth - e.atan2(n)).rem_euclid(std::f64::consts::TAU);
            assert!(
                !(1e-7..=std::f64::consts::TAU - 1e-7).contains(&turn),
                "{turn}"
            );
        }
    }
}
