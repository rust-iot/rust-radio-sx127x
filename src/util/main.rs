//! Sx127x command line utility
//!
//! Provides mechanisms for command line interaction with Sx127x devices using linux spidev and sysfs_gpio
//!
//! Copyright 2019-2026 Ryan Kurte

use tracing::{debug, error, info, trace};
use tracing_subscriber::FmtSubscriber;
use tracing_subscriber::filter::{EnvFilter, LevelFilter};

use clap::Parser;

use driver_pal::hal::{HalDelay, HalInst};

use radio_sx127x::prelude::*;

mod options;
use options::*;

mod operations;
use operations::*;

/// Build the log filter: `--log-level` sets the default level and `driver_pal` is silenced,
/// then any `RUST_LOG` directives are applied on top so they take precedence
fn log_filter(level: LevelFilter) -> EnvFilter {
    EnvFilter::from_default_env()
        .add_directive(level.into())
        .add_directive("driver_pal=off".parse().unwrap())
}

fn main() {
    // Load options
    let opts = Options::parse();

    // Setup logging
    let _ = FmtSubscriber::builder()
        .with_env_filter(log_filter(opts.log_level))
        .without_time()
        .try_init();

    debug!("Connecting to SPI device");

    // Connect to SPI peripheral
    debug!("Connecting to platform SPI");
    trace!("with config: {:?}", opts.spi_config);
    let HalInst { base: _, spi, pins } = match HalInst::load(&opts.spi_config) {
        Ok(v) => v,
        Err(e) => {
            error!("Error connecting to platform HAL: {:?}", e);
            return;
        }
    };

    // Generate configuration
    debug!("Generating configuration");
    let mut config = Config::default();
    match &opts.command {
        Command::LoRa(lora_config) => {
            let modem = LoRaConfig::default();
            let mut channel = LoRaChannel::default();

            if let Some(f) = lora_config.freq_mhz {
                channel.freq = f * 1_000_000;
            }

            config.modem = Modem::LoRa(modem);
            config.channel = Channel::LoRa(channel);
        }
        Command::Gfsk(gfsk_config) => {
            let modem = FskConfig::default();
            let mut channel = FskChannel::default();

            if let Some(f) = gfsk_config.freq_mhz {
                channel.freq = f * 1_000_000;
            }

            config.modem = Modem::FskOok(modem);
            config.channel = Channel::FskOok(channel);
        }
        _ => (),
    }

    debug!("Creating radio instance");
    let mut radio = Sx127x::spi(spi, pins.busy, pins.ready, pins.reset, HalDelay {}, &config)
        .expect("error creating device");

    debug!("Executing command");
    match opts.command {
        Command::SiliconVersion => {
            let version = radio
                .silicon_version()
                .expect("error fetching chip version");
            info!("Silicon version: 0x{:X}", version);
        }
        Command::LoRa(lora_config) => {
            do_command(radio, lora_config.operation).expect("error executing command");
        }
        Command::Gfsk(gfsk_config) => {
            do_command(radio, gfsk_config.operation).expect("error executing command");
        }
    }
}
