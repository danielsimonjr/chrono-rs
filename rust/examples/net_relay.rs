//! The relay of chrono_rs::net: a WebSocket server that connects the nodes of a
//! group. It binds to the loopback address unless `--bind` says otherwise.
//!
//! ```text
//! cargo run --example net_relay -- [--bind ADDR] [--max-message BYTES]
//!     [--max-clients N] [--max-rooms N] [--queue-frames N] [--queue-bytes N]
//!     [--idle-seconds N] [--origin URL]...
//! ```
//!
//! Every value that is not given keeps the default of `RelayConfig`. The
//! relay prints the address that it listens on and runs until it is stopped.
use chrono_rs::net::relay::{Relay, RelayConfig};
use std::time::Duration;
use std::{env, process, thread};

fn number<T: std::str::FromStr>(name: &str, value: Option<String>) -> T {
    value.and_then(|v| v.parse().ok()).unwrap_or_else(|| {
        eprintln!("{name} needs a number");
        process::exit(2);
    })
}

fn main() {
    let mut config = RelayConfig::default();
    let mut args = env::args().skip(1);
    while let Some(flag) = args.next() {
        let value = args.next();
        match flag.as_str() {
            "--bind" => config.bind = number("--bind", value),
            "--max-message" => config.max_message = number(&flag, value),
            "--max-clients" => config.max_clients = number(&flag, value),
            "--max-rooms" => config.max_rooms = number(&flag, value),
            "--queue-frames" => config.queue_frames = number(&flag, value),
            "--queue-bytes" => config.queue_bytes = number(&flag, value),
            "--idle-seconds" => config.idle_timeout = Duration::from_secs(number(&flag, value)),
            "--origin" => config.allowed_origins.push(value.unwrap_or_default()),
            _ => {
                eprintln!("unknown option {flag}");
                process::exit(2);
            }
        }
    }
    let relay = Relay::start(config).unwrap_or_else(|e| {
        eprintln!("cannot start the relay: {e}");
        process::exit(1);
    });
    println!("relay listening on {}", relay.addr());
    loop {
        thread::sleep(Duration::from_secs(3600));
    }
}
