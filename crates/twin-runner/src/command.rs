//! Telekomutların komut satırındaki adları.

use std::env;

use twin_protocol::pus::Telecommand;

pub fn command_name(command: Telecommand) -> &'static str {
    match command {
        Telecommand::Ping => "ping",
        Telecommand::EnterSafeMode => "guvenli-mod",
        Telecommand::LeaveSafeMode => "goreve-don",
        Telecommand::EnablePayload => "yuk-ac",
        Telecommand::DisablePayload => "yuk-kapat",
        Telecommand::ClearFaults => "ariza-sil",
        Telecommand::Retrieve { .. } => "kayit-indir",
    }
}

/// `--command AD` seçenekleri; birden çok verilebilir. İlk geçişte sırayla gönderilirler.
pub fn commands_from_args() -> Result<Vec<Telecommand>, String> {
    let args: Vec<String> = env::args().collect();
    let options = args.iter().enumerate().filter(|(_, a)| *a == "--command");
    options
        .map(|(i, _)| parse(args.get(i + 1).map_or("", String::as_str)))
        .collect()
}

fn parse(name: &str) -> Result<Telecommand, String> {
    let known = Telecommand::ALL;
    let command = known.into_iter().find(|c| command_name(*c) == name);
    command.ok_or_else(|| {
        let names = known.map(command_name).join(", ");
        format!("--command için şunlardan biri beklenir: {names}; gelen: {name:?}")
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn every_command_has_a_distinct_name() {
        for command in Telecommand::ALL {
            assert_eq!(parse(command_name(command)), Ok(command));
        }
        assert!(parse("patlat").unwrap_err().contains("guvenli-mod"));
    }
}
