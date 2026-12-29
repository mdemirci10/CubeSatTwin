//! Birden çok test dosyasının ortak araçları.

use std::sync::Mutex;
use std::thread;

use health::{Design, Parameter, Trend, assess};
use sim_core::Scenario;
use twin_runner::{Backend, Twin};

pub const HOUR: f64 = 3_600.0;

/// Koşar ve yalnızca yere ulaşan telemetriyi değerlendirir. Bozulmalar tasarımda yoktur.
fn observe(scenario: Scenario, hours: f64) -> Vec<Trend> {
    let design = Design::of(&scenario);
    let mut twin = Twin::new(scenario, Backend::Host.connect().unwrap());
    while twin.sim.state.time < hours * HOUR {
        twin.step().unwrap();
    }
    assess(&design, twin.control.archive().statuses()).trends
}

/// Koşuları çekirdek sayısı kadar iş parçacığına dağıtır; sonuçlar girdi sırasındadır.
pub fn observe_all(scenarios: Vec<Scenario>, hours: f64) -> Vec<Vec<Trend>> {
    let count = scenarios.len();
    let queue = Mutex::new(scenarios.into_iter().enumerate());
    let results = Mutex::new(vec![None; count]);
    let workers = thread::available_parallelism().map_or(4, |n| n.get());
    thread::scope(|scope| {
        for _ in 0..workers.min(count) {
            scope.spawn(|| {
                loop {
                    let next = queue.lock().unwrap().next();
                    let Some((i, scenario)) = next else { return };
                    let trends = observe(scenario, hours);
                    results.lock().unwrap()[i] = Some(trends);
                }
            });
        }
    });
    let results = results.into_inner().unwrap();
    results.into_iter().map(Option::unwrap).collect()
}

pub fn found(trends: &[Trend]) -> Vec<Parameter> {
    let deviating = trends.iter().filter(|t| t.deviates_since_us.is_some());
    deviating.map(|t| t.parameter).collect()
}
