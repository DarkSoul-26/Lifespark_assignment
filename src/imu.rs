// ICM-42688-P, bank 0. See TDK DS-000347 sections 6 and 12.7.
use crate::shared::{Sample, BATCH, PERIOD_US};
use crate::{DROPPED, READ};
use esp_idf_hal::{
    gpio::{Gpio14, InterruptType, PinDriver},
    spi::{SpiDeviceDriver, SpiDriver},
    task,
};
use esp_idf_svc::sys;
use std::{
    num::NonZeroU32,
    sync::{
        atomic::{AtomicU32, Ordering::Relaxed},
        mpsc::SyncSender,
    },
    thread::sleep,
    time::Duration,
};

type Bus = SpiDeviceDriver<'static, SpiDriver<'static>>;
pub static GAPS: AtomicU32 = AtomicU32::new(0);
pub static ERRORS: AtomicU32 = AtomicU32::new(0);
pub static MAX_ERROR: AtomicU32 = AtomicU32::new(0);
pub static RATE_MHZ: AtomicU32 = AtomicU32::new(0); // millihertz
const PACKET: usize = 16;

fn register(bus: &mut Bus, address: u8) -> anyhow::Result<u8> {
    let mut data = [address | 0x80, 0];
    bus.transfer_in_place(&mut data)?;
    Ok(data[1])
}

fn configure(bus: &mut Bus) -> anyhow::Result<()> {
    sleep(Duration::from_millis(20));
    bus.write(&[0x11, 1])?;
    sleep(Duration::from_millis(10));
    anyhow::ensure!(register(bus, 0x75)? == 0x47, "Expected ICM-42688-P");
    bus.write(&[0x4f, 0x0f])?; // Gyro ±2000 dps at 500 Hz
    bus.write(&[0x50, 0x0f])?; // Accel ±16 g at 500 Hz
    bus.write(&[0x14, 3])?; // INT1 active high, push-pull, pulsed
    let int_cfg = register(bus, 0x64)? & !0x10;
    bus.write(&[0x64, int_cfg])?;
    bus.write(&[0x4e, 0x0f])?; // Both sensors in low-noise mode
    sleep(Duration::from_millis(100));
    anyhow::ensure!(register(bus, 0x4f)? == 15 && register(bus, 0x50)? == 15);
    bus.write(&[0x54, 0x01])?; // Absolute ODR timestamp, internal clock
    bus.write(&[0x5f, 0x07])?; // Accel, gyro, temperature, 16-byte packet
    bus.write(&[0x4b, 0x02])?; // Flush FIFO
    sleep(Duration::from_millis(2));
    bus.write(&[0x16, 0x40])?; // Stream mode, default byte count, big endian
    register(bus, 0x2d)?;
    bus.write(&[0x65, 8])?; // Data-ready on INT1
    Ok(())
}

fn now() -> u64 {
    unsafe { sys::esp_timer_get_time() as u64 }
}

// Anchor the first measurement to ESP boot time. Use the sensor clock for
// successive measurements, including those read together after a task delay.
#[derive(Default)]
struct Clock {
    last: Option<u16>,
    us: u64,
    remainder: u64,
}
impl Clock {
    fn stamp(&mut self, raw: u16, anchor: u64) -> u64 {
        if let Some(previous) = self.last {
            // Internal oscillator, RTC_MODE=0, TMST_RES=0. Handle 16-bit wrap.
            let scaled = raw.wrapping_sub(previous) as u64 * 32 + self.remainder;
            let dt = scaled / 30;
            self.remainder = scaled % 30;
            self.us += dt;
            MAX_ERROR.fetch_max(dt.abs_diff(PERIOD_US) as u32, Relaxed);
            let periods = (dt + PERIOD_US / 2) / PERIOD_US;
            GAPS.fetch_add(periods.saturating_sub(1) as u32, Relaxed);
        } else {
            self.us = anchor;
        }
        self.last = Some(raw);
        self.us
    }
}

pub fn run(mut bus: Bus, pin: Gpio14, out: SyncSender<[Sample; BATCH]>) -> anyhow::Result<()> {
    let mut ready = PinDriver::input(pin)?;
    ready.set_interrupt_type(InterruptType::PosEdge)?;
    let id = task::current().unwrap() as usize;
    // The pin driver owns the callback and drops it before the task exits.
    unsafe {
        sys::vTaskPrioritySet(id as _, 20);
        ready.subscribe(move || {
            task::notify_and_yield(id as _, NonZeroU32::new(1).unwrap());
        })?;
    }
    let mut seq = 0u32;
    let mut batch = [Sample::default(); BATCH];
    let mut count = 0;
    loop {
        let mut clock = Clock::default();
        let mut start = now();
        let mut window = 0u64;
        let result: anyhow::Result<()> = (|| {
            configure(&mut bus)?;
            ready.enable_interrupt()?;
            let mut last_read = now();
            loop {
                // At 1,000 RTOS ticks/s, poll after 10 ms if an edge was missed.
                if task::wait_notification(10).is_some() {
                    ready.enable_interrupt()?;
                }
                let mut status = [0x2d | 0x80, 0, 0, 0]; // INT_STATUS, FIFO_COUNTH/L
                bus.transfer_in_place(&mut status)?;
                let bytes = u16::from_be_bytes([status[2], status[3]]) as usize;
                anyhow::ensure!(
                    status[1] & 2 == 0 && bytes <= 2048,
                    "FIFO full or invalid count"
                );
                anyhow::ensure!(now() - last_read < 250_000, "No valid IMU data");
                for _ in 0..bytes / PACKET {
                    let mut frame = [0u8; PACKET + 1];
                    frame[0] = 0x30 | 0x80;
                    bus.transfer_in_place(&mut frame)?;
                    let p = &frame[1..];
                    anyhow::ensure!(p[0] & 0xfc == 0x68, "Unexpected FIFO format");
                    seq = seq.wrapping_add(1);
                    let tick = u16::from_be_bytes([p[14], p[15]]);
                    last_read = now();
                    let us = clock.stamp(tick, last_read);
                    let sample = Sample::decode(seq, us, p[1..13].try_into()?);
                    if sample.axes.contains(&i16::MIN) {
                        ERRORS.fetch_add(1, Relaxed);
                        continue;
                    }
                    batch[count] = sample;
                    count += 1;
                    READ.fetch_add(1, Relaxed);
                    window += 1;
                    let elapsed = last_read - start;
                    if elapsed >= 1_000_000 {
                        RATE_MHZ.store((window * 1_000_000_000 / elapsed) as u32, Relaxed);
                        start = last_read;
                        window = 0;
                    }
                    if count == BATCH {
                        if out.try_send(batch).is_err() {
                            DROPPED.fetch_add(1, Relaxed);
                        }
                        count = 0;
                    }
                }
            }
        })();
        // After overflow the timer may have wrapped multiple times. Re-anchor
        // instead of inventing a timestamp or a precise lost-sample count.
        if let Err(e) = result {
            println!("IMU recovery: {e}");
        }
        ERRORS.fetch_add(1, Relaxed);
        RATE_MHZ.store(0, Relaxed);
        ready.disable_interrupt()?;
        sleep(Duration::from_millis(500));
    }
}
