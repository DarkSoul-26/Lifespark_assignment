//! ESP32-S3 + ICM-42688-P. Build from the project directory.
//! V1: cargo +esp build --release
//! V2: cargo +esp build --release --features v2
//! SPI2 SCLK 12, MOSI 11, MISO 13, CS 10. INT1 14. Active-high LED 4.
//! With no credentials, the device logs actual samples over UART at 921600.
//! Set WIFI_SSID and WIFI_PASSWORD at build time to enable the LAN status page.
//! For AWS set AWS_HOST (ATS hostname), add certs/device.pem and private.pem,
//! and set OTA_PREFIX=https://BUCKET.s3.REGION.amazonaws.com/releases/motion-v2.bin?
//! Flash the IDF rollback bootloader and partitions.csv along with V1.
//! Publish a short-lived S3 presigned GET URL as plain text to UPDATE, QoS 1,
//! retain=false. Upload the V2 application only, never the merged flash image.
//! Generated binaries contain secrets. Keep them private.

mod imu;
mod network;
use network::{mqtt, ota, server, wifi};
mod shared {
    use std::fmt::Write;
    pub const PERIOD_US: u64 = 2000;
    pub const BATCH: usize = 10;
    pub const fn led_hz(v2: bool) -> u32 {
        if v2 {
            1
        } else {
            5
        }
    }
    pub fn field_ticks(hz: u32) -> u16 {
        (1_000_000 / (40 * hz)) as u16
    }

    #[derive(Default, Clone, Copy, Debug)]
    pub struct Sample {
        pub seq: u32,
        pub us: u64,
        pub axes: [i16; 6],
    }
    impl Sample {
        pub fn decode(seq: u32, us: u64, raw: &[u8; 12]) -> Self {
            let axes = std::array::from_fn(|i| i16::from_be_bytes([raw[2 * i], raw[2 * i + 1]]));
            Self { seq, us, axes }
        }
    }
    pub fn csv(batch: &[Sample; BATCH]) -> String {
        let mut out = String::with_capacity(768);
        for s in batch {
            let [a, b, c, d, e, f] = s.axes;
            writeln!(out, "{},{},{a},{b},{c},{d},{e},{f}", s.seq, s.us).unwrap();
        }
        out
    }
}

mod config {
    const fn setting(value: Option<&str>) -> &str {
        match value {
            Some(text) => text,
            None => "",
        }
    }
    pub const V2: bool = cfg!(feature = "v2");
    pub const CLIENT: &str = "s3-01";
    pub const DATA: &str = "motion/s3-01/imu";
    pub const UPDATE: &str = "motion/s3-01/update";
    pub const SSID: &str = setting(option_env!("WIFI_SSID"));
    pub const PASSWORD: &str = setting(option_env!("WIFI_PASSWORD"));
    pub const HOST: &str = setting(option_env!("AWS_HOST"));
    pub const PREFIX: &str = setting(option_env!("OTA_PREFIX"));
    pub const CERT: &[u8] = concat!(include_str!("../certs/device.pem"), "\0").as_bytes();
    pub const KEY: &[u8] = concat!(include_str!("../certs/private.pem"), "\0").as_bytes();
}

mod led {
    use crate::{
        config::V2,
        shared::{field_ticks, led_hz},
    };
    use esp_idf_hal::{
        gpio::Gpio4,
        rmt::{
            config::{Loop, TransmitConfig},
            *,
        },
    };
    use esp_idf_svc::sys;

    pub fn start(channel: CHANNEL0, pin: Gpio4) -> anyhow::Result<TxRmtDriver<'static>> {
        let cfg = TransmitConfig::new()
            .clock_divider(80)
            .looping(Loop::Endless);
        let mut tx = TxRmtDriver::new(channel, pin, &cfg)?;
        anyhow::ensure!(tx.counter_clock()?.0 == 1_000_000, "Check RMT clock");
        let ticks = PulseTicks::new(field_ticks(led_hz(V2)))?;
        let mut signal = FixedLengthSignal::<20>::new();
        for index in 0..20 {
            let level = if index < 10 {
                PinState::High
            } else {
                PinState::Low
            };
            let pulse = Pulse::new(level, ticks);
            signal.set(index, &(pulse, pulse))?;
        }
        // Preserve the RMT output route and enable pad readback on GPIO4.
        sys::esp!(unsafe { sys::gpio_set_direction(4, sys::gpio_mode_t_GPIO_MODE_INPUT_OUTPUT) })?;
        tx.start(signal)?;
        Ok(tx)
    }
}

use esp_idf_hal::{
    prelude::*,
    spi::{
        config::{Config, DriverConfig},
        SpiDeviceDriver,
    },
};
use esp_idf_svc::{sntp::EspSntp, sys};
use std::{
    sync::{
        atomic::{AtomicBool, AtomicU32, Ordering::Relaxed},
        mpsc::sync_channel,
    },
    thread,
    time::Duration,
};
static READ: AtomicU32 = AtomicU32::new(0);
static DROPPED: AtomicU32 = AtomicU32::new(0);
static ONLINE: AtomicBool = AtomicBool::new(false);
fn main() -> anyhow::Result<()> {
    sys::link_patches();
    esp_idf_svc::log::EspLogger::initialize_default();
    let p = Peripherals::take()?;
    let _led = led::start(p.rmt.channel0, p.pins.gpio4)?;
    let (tx, rx) = sync_channel(16);
    // Only the acquisition thread touches SPI or the interrupt pin.
    let sensor = thread::Builder::new()
        .stack_size(8192)
        .spawn(move || -> anyhow::Result<()> {
            let spi = SpiDeviceDriver::new_single(
                p.spi2,
                p.pins.gpio12,
                p.pins.gpio11,
                Some(p.pins.gpio13),
                Some(p.pins.gpio10),
                &DriverConfig::new(),
                &Config::new().baudrate(8.MHz().into()),
            )?;
            imu::run(spi, p.pins.gpio14, tx)
        })?;

    // During the startup check drain the queue so it does not fill with stale data.
    let boot = std::time::Instant::now();
    while boot.elapsed() < Duration::from_secs(2) {
        if let Ok(batch) = rx.recv_timeout(Duration::from_millis(50)) {
            print!("{}", shared::csv(&batch));
        }
    }
    ota::confirm(READ.load(Relaxed))?;
    anyhow::ensure!(!sensor.is_finished(), "IMU task stopped");

    let cloud = !config::HOST.is_empty() && config::CERT.len() > 1 && config::KEY.len() > 1;
    let sender =
        thread::Builder::new()
            .stack_size(16384)
            .spawn(move || -> anyhow::Result<()> {
                if cloud && !config::SSID.is_empty() {
                    mqtt::run(rx)
                } else {
                    for batch in rx {
                        print!("{}", shared::csv(&batch));
                    }
                    Ok(())
                }
            })?;

    // Wi-Fi failure must never stop acquisition or the RMT waveform.
    if config::SSID.is_empty() {
        println!("# Serial logging only. Configure Wi-Fi for phone access.");
        return sender
            .join()
            .map_err(|_| anyhow::anyhow!("Logger stopped"))?;
    }
    let mut wifi = wifi::start(p.modem)?;
    let _web = server::start()?;
    let _time = if cloud {
        Some(EspSntp::new_default()?)
    } else {
        None
    };
    loop {
        anyhow::ensure!(
            !sender.is_finished() && !sensor.is_finished(),
            "Worker stopped"
        );
        if !wifi.is_connected().unwrap_or(false) {
            let _ = wifi.connect();
        }
        thread::sleep(Duration::from_secs(3));
    }
}
