//! Grafiksiz koşu: CSV yazar.
//!
//! `twin-runner [--mission DOSYA] [--fsw host|qemu] [--seconds N] [--command AD]... [--record DOSYA]
//! [--forecast]`
//! Komutlar ilk geçişte uyduya gönderilir. `--forecast` koşunun sonunda, yere ulaşan telemetriden
//! dallanan bir günlük öngörüleri yazar.
//!
//! `twin-runner --replay DOSYA [--fsw host|qemu] [--seconds N]` kaydı oynatır ve aynı olduğunu
//! sınar; ayrılırsa hata koduyla çıkar.

use std::process::ExitCode;
use std::time::Instant;

use twin_runner::{
    Action, Backend, Design, FORECAST_HORIZON, Forecaster, Outset, Parameter, Source, Twin,
    Unknown, WhatIf, assess, commands_from_args,
};

fn main() -> ExitCode {
    match run() {
        Ok(()) => ExitCode::SUCCESS,
        Err(e) => {
            eprintln!("hata: {e}");
            ExitCode::FAILURE
        }
    }
}

fn run() -> Result<(), Box<dyn std::error::Error>> {
    let args: Vec<String> = std::env::args().collect();
    let backend = Backend::from_args()?;
    let source = Source::from_args()?;
    let seconds: f64 = match (args.iter().position(|a| a == "--seconds"), &source) {
        (Some(i), _) => args
            .get(i + 1)
            .ok_or("--seconds bir değer ister")?
            .parse()?,
        (None, Source::Replay(recording)) => recording.duration(),
        (None, _) => 6_000.0,
    };
    let commands = commands_from_args()?;
    let mut session = source.start(backend, backend.connect()?)?;
    for command in commands {
        session.act(Action::Telecommand(command))?;
    }
    println!(
        "sure_s,hiz_derece_s,kestirim_derece_s,mod,mx,my,mz,doluluk,uretim_w,yuk_w,faydali_yuk,ariza,\
         yonelme_derece,kestirim_hatasi_derece,teker_nms,\
         govde_c,kanat_c,batarya_c,isitici,yukseklik_derece,yere_ulasan_paket"
    );
    let start = Instant::now();
    let mut steps = (seconds / 0.1).round() as u64;
    if let Source::Replay(recording) = &source {
        steps = steps.min(recording.cycles().into());
    }
    for k in 0..steps {
        let s = session.step()?;
        if k % 100 == 0 || k + 1 == steps {
            let [x, y, z] = s.fsw.dipole_am2;
            println!(
                "{:.1},{:.17e},{:.17e},{:?},{x:.17e},{y:.17e},{z:.17e},{:.6},{:.3},{:.3},{},{},\
                 {:.4},{:.4},{:.3e},{:.2},{:.2},{:.2},{},{:.2},{}",
                s.state.time,
                s.state.rate.norm().to_degrees(),
                s.fsw.rate_estimate.to_degrees(),
                s.fsw.mode,
                s.state.power.soc,
                s.state.power.generation,
                s.state.power.load,
                u8::from(s.fsw.payload_on),
                s.housekeeping
                    .and_then(|hk| hk.fault)
                    .map_or(String::new(), |f| format!("{f:?}")),
                s.pointing_error.map_or(f64::NAN, f64::to_degrees),
                s.attitude_error.map_or(f64::NAN, f64::to_degrees),
                s.state.wheel_momentum.amax(),
                s.state.thermal.body,
                s.state.thermal.wings,
                s.state.thermal.battery,
                u8::from(s.fsw.heater_on),
                s.look.elevation.to_degrees(),
                session.twin.control.total().received,
            );
        }
    }
    let wall = start.elapsed().as_secs_f64();
    eprintln!(
        "{} ({backend:?}): {steps} çevrim, {wall:.2} s, gerçek zamanın {:.0} katı",
        source.mission().name,
        steps as f64 * 0.1 / wall,
    );
    print_health(&session.twin);
    if args.iter().any(|a| a == "--forecast") {
        print_forecast(&session.twin);
    }
    if let Some(path) = session.recording_to() {
        eprintln!("oturum kaydedildi: {}", path.display());
    }
    if let Source::Replay(recording) = &source {
        match session.diverged() {
            None => eprintln!("kayıtla bit bit aynı ({:?} kaydı)", recording.backend),
            Some(at) => {
                return Err(format!(
                    "oynatma {at:.0}. saniyeden önceki 10 saniyede kayıttan ayrıldı; kayıt \
                     yazılımın başka bir sürümüyle alınmış olabilir"
                )
                .into());
            }
        }
    }
    session.finish()?;
    Ok(())
}

/// Yerdeki ikizin yalnızca yere ulaşan telemetriden buldukları.
fn print_health(twin: &Twin) {
    let design = Design::of(&twin.sim.scenario);
    let found = assess(&design, twin.control.archive().statuses());
    let quirks = &found.quirks;
    eprintln!(
        "ikiz: hesaba katılan akım ölçümü sapması {:+.0} mA, kutuplanma {:.0} mΩ",
        quirks.current_offset * 1e3,
        quirks.polarization * 1e3
    );
    for t in &found.trends {
        let Some((value, sigma)) = t.current else {
            continue;
        };
        let name = match t.parameter {
            Parameter::Capacity => "batarya sığası (Ah)",
            Parameter::Resistance => "iç direnç (ohm)",
            Parameter::ExtraLoad => "fazla tüketim (W)",
            Parameter::Heater => "ısıtıcı gücü (W)",
            Parameter::Panels => "panel üretimi (oran)",
        };
        let state = if t.deviates_since_us.is_some() {
            "SAPMA"
        } else {
            "olağan"
        };
        eprintln!(
            "ikiz: {name}: tasarım {:.3}, başta {:.3}, bulunan {value:.3} ± {sigma:.3}, {state}",
            t.design, t.reference
        );
    }
}

/// Uydunun bundan sonraki günü, farklı seçimlerle.
fn print_forecast(twin: &Twin) {
    let design = Design::of(&twin.sim.scenario);
    let found = assess(&design, twin.control.archive().statuses());
    let now_us = (twin.sim.days() * 86_400e6) as u64;
    let outset = match Outset::new(&design, &found, &twin.control, now_us) {
        Ok(outset) => outset,
        Err(unknown) => {
            let reason = match unknown {
                Unknown::TooLittleTelemetry => "yeterli telemetri inmedi",
                Unknown::NotPointed => "uydu dönüyor, yönelimi izlenemiyor",
            };
            return eprintln!("öngörü yapılamadı: {reason}");
        }
    };
    let forecast = Forecaster::spawn(outset, FORECAST_HORIZON).wait();
    for (what, branch) in &forecast.branches {
        let name = match what {
            WhatIf::Continue => "aynen devam",
            WhatIf::TogglePayload { on: false } => "faydalı yük kapatılırsa",
            WhatIf::TogglePayload { on: true } => "faydalı yük açılırsa",
            WhatIf::ToggleSafeMode { on: true } => "güvenli moda alınırsa",
            WhatIf::ToggleSafeMode { on: false } => "göreve döndürülürse",
            WhatIf::HeaterLoss => "ısıtıcı bozulursa",
            WhatIf::WingLoss => "bir kanat koparsa",
            WhatIf::HalfBattery => "batarya yarıya inerse",
            WhatIf::Undamaged => "bozulma olmasaydı",
        };
        let Some(b) = branch else { continue };
        eprintln!(
            "öngörü: {name}: en düşük doluluk %{:.0}, en düşük batarya {:.1} °C, \
             faydalı yük {:.1} sa, güvenli mod {:.1} sa",
            b.lowest_soc * 100.0,
            b.lowest_battery_c,
            b.payload_time / 3_600.0,
            b.safe_time / 3_600.0,
        );
    }
}
