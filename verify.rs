// From the project folder: rustc --edition=2021 verify.rs && ./verify
// Compile the firmware's portable functions without loading ESP-IDF.
use std::{env, fs, process::Command};

fn section<'a>(source: &'a str, start: &str, end: &str) -> &'a str {
    let from = source.find(start).expect("Firmware section changed: check start marker");
    let tail = &source[from..];
    &tail[..tail.find(end).expect("Firmware section changed: check end marker")]
}

fn main() -> std::io::Result<()> {
    let main_rs = fs::read_to_string("src/main.rs")?;
    let imu = fs::read_to_string("src/imu.rs")?.replace("\r\n", "\n");
    let shared = section(&main_rs, "mod shared {", "mod config {");
    let clock = section(&imu, "#[derive(Default)]\nstruct Clock", "pub fn run(");
    let dir = env::temp_dir().join(format!("imu_check_{}", std::process::id()));
    fs::create_dir(&dir)?;
    let src = dir.join("checks.rs");
    let exe = dir.join(format!("checks{}", env::consts::EXE_SUFFIX));
    fs::write(&src, format!("{shared}\n{clock}\n{TESTS}"))?;
    let compiled = Command::new("rustc").args(["--edition=2021", "--test"])
        .arg(&src).arg("-o").arg(&exe).status()?;
    let passed = compiled.success() && Command::new(&exe).status()?.success();
    fs::remove_dir_all(dir)?;
    if !passed {
        std::process::exit(1);
    }
    Ok(())
}

const TESTS: &str = r#"
use shared::*;
use std::sync::atomic::{AtomicU32, Ordering::Relaxed};
static MAX_ERROR: AtomicU32 = AtomicU32::new(0);
static GAPS: AtomicU32 = AtomicU32::new(0);

#[test]
fn sampling_period_500_hz() {
    assert_eq!(PERIOD_US * 500, 1_000_000);
}

// Firmware uses 20 RMT symbols, each with two fields at 1 MHz.
fn check_led(v2: bool, hz: u32, half_period_us: u32) {
    assert_eq!(led_hz(v2), hz);
    let ticks = u32::from(field_ticks(led_hz(v2)));
    assert!((1..=32767).contains(&ticks));
    assert_eq!(20 * ticks, half_period_us);
    assert_eq!(40 * ticks * hz, 1_000_000);
}

#[test]
fn v1_led_5_hz() { check_led(false, 5, 100_000); }

#[test]
fn v2_led_1_hz() { check_led(true, 1, 500_000); }

#[test]
fn timestamp_rollover_and_missing_sample() {
    let mut clock = Clock::default();
    let mut raw = 65000u16;
    assert_eq!(clock.stamp(raw, 12345), 12345);
    // 1875 ticks at 32/30 us per tick. Cross many 16-bit wraps.
    for i in 1..=30_000u64 {
        raw = raw.wrapping_add(1875);
        assert_eq!(clock.stamp(raw, 0), 12345 + i * 2000);
    }
    assert_eq!(GAPS.load(Relaxed), 0);
    assert_eq!(MAX_ERROR.load(Relaxed), 0);
    assert_eq!(clock.stamp(raw.wrapping_add(3750), 0), 60_016_345);
    assert_eq!(GAPS.load(Relaxed), 1);
    assert_eq!(MAX_ERROR.load(Relaxed), 2000);
}

#[test]
fn six_signed_axes() {
    let bytes = [0x80,0, 0xff,0xff, 0,0, 0,1, 0x12,0x34, 0x7f,0xff];
    let s = Sample::decode(42, 9000, &bytes);
    assert_eq!((s.seq, s.us), (42, 9000));
    assert_eq!(s.axes, [-32768, -1, 0, 1, 4660, 32767]);
}

#[test]
fn mqtt_csv_batch() {
    assert_eq!(BATCH, 10);
    let batch = std::array::from_fn(|i| Sample {
        seq: i as u32, us: i as u64 * 2000, axes: [1,-2,3,-4,5,-6],
    });
    let payload = csv(&batch);
    assert_eq!(payload.lines().count(), 10);
    for (i, line) in payload.lines().enumerate() {
        assert_eq!(line, format!("{i},{},1,-2,3,-4,5,-6", i * 2000));
    }
}
"#;
