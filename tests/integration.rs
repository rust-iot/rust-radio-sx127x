//! Sx127x Integration testing
//!
//! Copyright 2019-2026 Ryan Kurte

use std::collections::HashMap;
use std::sync::{Mutex, MutexGuard};
use std::thread;
use std::time::Duration;

use driver_pal::hal::*;

use radio::{Receive, Transmit};
use radio_sx127x::{Sx127xSpi, prelude::*};

pub type Radio = Sx127xSpi<HalSpi, HalInputPin, HalInputPin, HalOutputPin, HalDelay>;

/// Tests share the same pair of radios so must not run concurrently
static RADIO_LOCK: Mutex<()> = Mutex::new(());

fn load_radio(rf_config: &Config, device_config: &DeviceConfig) -> Radio {
    let HalInst { base: _, spi, pins } =
        HalInst::load(device_config).expect("error connecting to HAL");

    Sx127x::spi(
        spi,
        pins.busy,
        pins.ready,
        pins.reset,
        HalDelay {},
        rf_config,
    )
    .expect("error creating radio")
}

fn load_radios(rf_config: &Config) -> (Radio, Radio) {
    // Fetch configuration file name
    let config_file = match std::env::var("SX127x_TEST_CONFIG") {
        Ok(v) => v,
        Err(_e) => "configs/pi-ci-sx127x.toml".to_owned(),
    };

    println!("Using configuration file: {}", config_file);

    // Load configurations from file
    let config_data = std::fs::read_to_string(&config_file).expect("error reading test config");
    let configs: HashMap<String, DeviceConfig> =
        toml::from_str(&config_data).expect("error parsing test config");

    let config1 = configs.get("radio-0").expect("Missing radio-0 object");
    let config2 = configs.get("radio-1").expect("Missing radio-1 object");

    let r1 = load_radio(rf_config, config1);
    let r2 = load_radio(rf_config, config2);

    (r1, r2)
}

fn test_tx_rx(radio1: &mut Radio, radio2: &mut Radio) {
    println!("Testing send/receive");

    let data = &[0x11, 0xaa, 0xbb, 0xcc, 0xdd, 0xee, 0xff, 0x00];

    // Poll on tx and rx complete
    let mut sent = false;
    let mut received = false;
    let mut buff = [0u8; 1024];
    let mut n = 0;

    // Configure receive
    radio1.start_receive().unwrap();

    thread::sleep(Duration::from_millis(500));

    // Start transmit
    radio2.start_transmit(data).unwrap();

    for i in 0..10 {
        // Check TX state
        if !sent && radio2.check_transmit().unwrap() {
            println!("TX complete ({})", i);
            sent = true;
        }

        // Check RX state
        if !received && radio1.check_receive(false).unwrap() {
            let (len, info) = radio1.get_received(&mut buff).unwrap();
            n = len;
            received = true;
            println!("RX complete ({:?} {:?}, {})", info, &buff[..n], i);
        }

        if sent && received {
            println!("Success!");
            break;
        }

        thread::sleep(Duration::from_millis(100));
    }

    assert!(sent, "Send not completed");
    assert!(received, "Receive not completed");
    assert_eq!(data, &buff[..n]);
}

fn lock_radios() -> MutexGuard<'static, ()> {
    // A failed test poisons the lock, this does not matter for following tests
    RADIO_LOCK.lock().unwrap_or_else(|e| e.into_inner())
}

#[test]
#[ignore]
fn lora_tx_rx() {
    let _lock = lock_radios();

    let config = Config {
        modem: Modem::LoRa(LoRaConfig::default()),
        channel: Channel::LoRa(LoRaChannel::default()),
        ..Default::default()
    };

    println!("Loading radios");
    let (mut radio1, mut radio2) = load_radios(&config);

    println!("Running test");
    test_tx_rx(&mut radio1, &mut radio2);
}

#[test]
#[ignore]
fn fsk_tx_rx() {
    let _lock = lock_radios();

    let config = Config {
        modem: Modem::FskOok(FskConfig::default()),
        channel: Channel::FskOok(FskChannel::default()),
        ..Default::default()
    };

    println!("Loading radios");
    let (mut radio1, mut radio2) = load_radios(&config);

    println!("Running test");
    test_tx_rx(&mut radio1, &mut radio2);
}
