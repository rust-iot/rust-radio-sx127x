//! Sx127x Integration testing
//!
//! Copyright 2019-2026 Ryan Kurte

use std::collections::HashMap;
use std::thread;
use std::time::Duration;

use driver_pal::hal::{DeviceConfig, HalDelay, HalInst};

use radio_sx127x::prelude::*;

use radio::{Receive, Transmit};

fn load_radio(device_config: &DeviceConfig) -> impl Receive<Info = PacketInfo> + Transmit + use<> {
    let HalInst { base: _, spi, pins } =
        HalInst::load(device_config).expect("error connecting to HAL");

    Sx127x::spi(
        spi,
        pins.busy,
        pins.ready,
        pins.reset,
        HalDelay {},
        &Config::default(),
    )
    .expect("error creating radio")
}

#[test]
#[ignore]
fn integration() {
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

    let mut radio1 = load_radio(config1);
    let mut radio2 = load_radio(config2);

    println!("Testing send/receive");

    let data = &[0xaa, 0xbb, 0xcc];

    // Configure receive
    radio1.start_receive().unwrap();

    // Start transmit
    radio2.start_transmit(data).unwrap();

    // Poll on tx and rx complete
    let mut sent = false;
    let mut received = false;
    let mut buff = [0u8; 1024];
    let mut n = 0;

    for _i in 0..10 {
        // Check TX state
        if radio2.check_transmit().unwrap() {
            println!("TX complete");
            sent = true;
        }

        // Check RX state
        if radio1.check_receive(false).unwrap() {
            let (len, info) = radio1.get_received(&mut buff).unwrap();
            n = len;
            received = true;
            println!("RX complete ({:?} {:?})", info, &buff[..n]);
        }

        thread::sleep(Duration::from_millis(100));
    }

    assert!(sent, "Send not completed");
    assert!(received, "Receive not completed");
    assert_eq!(data, &buff[..n]);
}
