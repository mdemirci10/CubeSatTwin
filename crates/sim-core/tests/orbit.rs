//! Yörünge, `satkit` kütüphanesinin kuvvet modelleriyle karşılaştırılır.
//!
//! `satkit`'in kendi yayıcısı JPL gezegen dosyasını (en az 14 MB) ister. Burada dosya
//! gerektirmeyen parçaları kullanılır: IERS eksen dönüşümleri, EGM2008 çekimi, NRLMSISE-00 ve
//! analitik Güneş/Ay konumları. Zamanda ilerletme bu dosyadadır.

use satkit::earth_orientation_params::{EopRecord, set_table};
use satkit::earthgravity::{GravityModel, accel};
use satkit::frametransform::qgcrf2itrf;
use satkit::lpephem::{moon, sun};
use satkit::nrlmsise::nrlmsise;
use satkit::{Duration, ITRFCoord, Instant, Vector3, consts};
use sim_core::atmosphere::{Aerodynamics, SolarActivity};
use sim_core::environment::earth_to_eci;
use sim_core::{Actuation, Scenario, Simulation, Vec3};

const DAY: usize = 86_400;

#[derive(Clone, Copy)]
struct Forces {
    degree: usize,
    order: usize,
    drag: bool,
    sun_and_moon: bool,
}

/// Dönmeyen, torksuz ve kanatsız uydu: gövde ekseni ECI ile çakışık kalır, böylece havaya
/// gösterdiği alan referansta da hesaplanabilir. Güneş etkinliği `satkit`'in varsayılanıdır.
fn scenario(drag: bool) -> Scenario {
    let mut s = Scenario {
        initial_rate: Vec3::zeros(),
        residual_dipole: Vec3::zeros(),
        sun: SolarActivity {
            f107: 150.0,
            ap: 4.0,
        },
        aerodynamics: Aerodynamics {
            drag_coefficient: if drag { 2.2 } else { 0.0 },
            // İki kanadın alanı gövdeye eklenir.
            body_area: Vec3::new(0.034, 0.162, 0.01),
            pressure_centre: Vec3::zeros(),
        },
        ..Scenario::default()
    };
    for panel in &mut s.power.panels {
        panel.exposed_area = 0.0;
    }
    s
}

struct Reference {
    start: Instant,
    forces: Forces,
    scenario: Scenario,
}

impl Reference {
    fn new(scenario: &Scenario, forces: Forces) -> Self {
        // UT1 = UTC ve kutup hareketi yok; simülasyonun kabulü de budur.
        let row = |mjd_utc| EopRecord {
            mjd_utc,
            dut1: 0.0,
            xp: 0.0,
            yp: 0.0,
            lod: 0.0,
            dx: 0.0,
            dy: 0.0,
            observed: false,
        };
        set_table(&[row(61_000.0), row(62_000.0)]).unwrap();
        Self {
            start: Instant::from_datetime(2026, 12, 28, 12, 0, 0.0).unwrap(),
            forces,
            scenario: scenario.clone(),
        }
    }

    fn time(&self, t: f64) -> Instant {
        self.start + Duration::from_seconds(t)
    }

    /// Simülasyonun ECI'si günün ekvatorunu kullanır, `satkit`'in GCRF'si J2000'inkini. İkisi
    /// Dünya ile dönen eksen üzerinden bağlanır.
    fn gcrf_from_eci(&self, t: f64, v: Vec3) -> Vec3 {
        let days = self.scenario.epoch_days + t / DAY as f64;
        let fixed = earth_to_eci(days).inverse() * v;
        ours(qgcrf2itrf(&self.time(t)).conjugate() * theirs(fixed))
    }

    fn eci_from_gcrf(&self, t: f64, v: Vec3) -> Vec3 {
        let days = self.scenario.epoch_days + t / DAY as f64;
        earth_to_eci(days) * ours(qgcrf2itrf(&self.time(t)) * theirs(v))
    }

    fn acceleration(&self, t: f64, position: Vec3, velocity: Vec3) -> Vec3 {
        let time = self.time(t);
        let to_fixed = qgcrf2itrf(&time);
        let fixed = to_fixed * theirs(position);
        let f = self.forces;
        let pull = accel(&fixed, f.degree, f.order, GravityModel::EGM2008);
        let mut total = ours(to_fixed.conjugate() * pull);
        if f.sun_and_moon {
            for (body, mu) in [
                (ours(sun::pos_gcrf(&time)), consts::MU_SUN),
                (ours(moon::pos_gcrf(&time)), consts::MU_MOON),
            ] {
                let d = body - position;
                total += mu * (d / d.norm().powi(3) - body / body.norm().powi(3));
            }
        }
        if f.drag {
            let (latitude, longitude, height) = ITRFCoord::from_vector(&fixed).to_geodetic_deg();
            let (density, _) = nrlmsise(
                height / 1e3,
                Some(latitude),
                Some(longitude),
                Some(&time),
                false,
            );
            let axis = ours(to_fixed.conjugate() * theirs(Vec3::z()));
            let wind = velocity - consts::OMEGA_EARTH * axis.cross(&position);
            let aero = &self.scenario.aerodynamics;
            let along = self.eci_from_gcrf(t, wind).normalize().abs();
            let area = aero.body_area.dot(&along);
            let k = 0.5 * density * aero.drag_coefficient * area / self.scenario.mass;
            total -= k * wind.norm() * wind;
        }
        total
    }

    /// Simülasyonun ECI'sinde başlangıç durumundan `seconds` sonraki konum ve hız; RK4.
    fn propagate(&self, position: Vec3, velocity: Vec3, seconds: usize, h: f64) -> (Vec3, Vec3) {
        let (mut p, mut v) = (
            self.gcrf_from_eci(0.0, position),
            self.gcrf_from_eci(0.0, velocity),
        );
        let steps = (seconds as f64 / h).round() as usize;
        for i in 0..steps {
            let t = i as f64 * h;
            let (v1, a1) = (v, self.acceleration(t, p, v));
            let half = |dp: Vec3, dv: Vec3| (p + dp * (h / 2.0), v + dv * (h / 2.0));
            let (p2, v2) = half(v1, a1);
            let a2 = self.acceleration(t + h / 2.0, p2, v2);
            let (p3, v3) = half(v2, a2);
            let a3 = self.acceleration(t + h / 2.0, p3, v3);
            let (p4, v4) = (p + v3 * h, v + a3 * h);
            let a4 = self.acceleration(t + h, p4, v4);
            p += (v1 + 2.0 * (v2 + v3) + v4) * (h / 6.0);
            v += (a1 + 2.0 * (a2 + a3) + a4) * (h / 6.0);
        }
        let end = seconds as f64;
        (self.eci_from_gcrf(end, p), self.eci_from_gcrf(end, v))
    }
}

fn ours(v: Vector3) -> Vec3 {
    Vec3::new(v[0], v[1], v[2])
}

fn theirs(v: Vec3) -> Vector3 {
    Vector3::from_array([v.x, v.y, v.z])
}

/// Bir gün sonra simülasyonun durumu.
fn simulate(scenario: Scenario) -> (Vec3, Vec3) {
    let mut sim = Simulation::new(scenario);
    for _ in 0..DAY {
        sim.step(1.0, &Actuation::default());
    }
    (sim.state.position, sim.state.velocity)
}

/// `position`'ın referanstan farkı: `[radyal, yol boyunca, yanal]`, m.
fn difference(position: Vec3, (p, v): (Vec3, Vec3)) -> Vec3 {
    let radial = p.normalize();
    let cross = p.cross(&v).normalize();
    let d = position - p;
    Vec3::new(d.dot(&radial), d.dot(&cross.cross(&radial)), d.dot(&cross))
}

/// Aynı kuvvetlerle iki bağımsız hesap uyuşmalı; kalan fark modelde bırakılan kuvvetlerdir.
#[test]
fn a_day_in_orbit_agrees_with_satkit() {
    let same_forces = Forces {
        degree: 2,
        order: 0,
        drag: true,
        sun_and_moon: false,
    };
    let more_forces = Forces {
        degree: 20,
        order: 20,
        sun_and_moon: true,
        ..same_forces
    };
    let start = Simulation::new(scenario(true)).state;
    let reference = |forces| {
        let reference = Reference::new(&scenario(true), forces);
        // 5 saniyelik adımla fark yarım metrenin altındadır.
        reference.propagate(start.position, start.velocity, DAY, 10.0)
    };
    let (sim, without_drag, same, more) = std::thread::scope(|s| {
        let sim = s.spawn(|| simulate(scenario(true)));
        let without_drag = s.spawn(|| simulate(scenario(false)));
        let same = s.spawn(|| reference(same_forces));
        let more = s.spawn(|| reference(more_forces));
        (
            sim.join().unwrap(),
            without_drag.join().unwrap(),
            same.join().unwrap(),
            more.join().unwrap(),
        )
    });
    let drag = difference(sim.0, without_drag);
    let same = difference(sim.0, same);
    let more = difference(sim.0, more);
    let show = |name: &str, d: Vec3| {
        println!("{name:32} {:8.1} {:8.1} {:8.1} m", d.x, d.y, d.z);
    };
    println!("bir gün sonra                      radyal yol boyu    yanal");
    show("sürüklemenin etkisi", drag);
    show("satkit, aynı kuvvetler", same);
    show("satkit, 20x20 çekim, Güneş, Ay", more);
    assert!(same.norm() < 10.0);
    // Sürüklemenin kendisi, uyuşma payından çok büyük olmalı ki sınanmış sayılsın.
    assert!(drag.y > 500.0);
    assert!(more.norm() < 2_000.0);
}
