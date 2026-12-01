//! Headless runner: boots the firmware, runs a driving scenario, prints statistics and writes screenshots.
//!   headless [--firmware DIR] [--seconds N] [--no-drive] [--out file.png] [--eeprom path] [--ambient C] [--battery V] [--distance] [--clock HH:MM] [--kmh N] [--strip] [--volume N]
use ipc::scenario::CarState;
use ipc::firmware::Firmware;
use ipc::System;
use std::time::Instant;

fn save_png(path: &str, rgba: &[u8]) {
    let f = std::fs::File::create(path).unwrap();
    let mut enc = png::Encoder::new(std::io::BufWriter::new(f), 400, 240);
    enc.set_color(png::ColorType::Rgba);
    enc.set_depth(png::BitDepth::Eight);
    enc.write_header().unwrap().write_image_data(rgba).unwrap();
}

fn main() {
    let args: Vec<String> = std::env::args().collect();
    let get = |k: &str| args.iter().position(|a| a == k).and_then(|i| args.get(i + 1)).cloned();
    let seconds: f64 = get("--seconds").and_then(|s| s.parse().ok()).unwrap_or(5.0);
    let out = get("--out").unwrap_or_else(|| "headless.png".into());
    let drive = !args.iter().any(|a| a == "--no-drive");
    let fw = Firmware::locate(get("--firmware").map(std::path::PathBuf::from).as_deref()).unwrap_or_else(|e| { eprintln!("{e}"); std::process::exit(2) });
    let eeprom = get("--eeprom").map(std::path::PathBuf::from);
    let mut sys = System::from_firmware(&fw, eeprom.as_deref()).unwrap();

    let t0 = Instant::now();
    sys.run_ms(500.0);
    let mut car = CarState::default();
    if drive {
        car.power_mode = 7;
        car.speed_kmh = 60.0;
        car.rpm_raw = 2500;
        car.fuel_raw = 512;
        car.coolant_c = 90;
        if let Some(k) = get("--kmh").and_then(|s| s.parse().ok()) { car.speed_kmh = k; }
        car.ambient_c = get("--ambient").and_then(|s| s.parse().ok());
        if let Some(v) = get("--battery").and_then(|s| s.parse().ok()) { car.battery_v = v; }
        car.distance = args.iter().any(|a| a == "--distance");
        if let Some(v) = get("--volume").and_then(|s| s.parse::<u8>().ok()) { car.media = true; car.radio.enabled = true; car.radio.volume = Some(v); }
        sys.apply_car(&car);
    }
    if let Some(c) = get("--clock") {
        let (h, m) = c.split_once(':').unwrap();
        sys.run_ms(1500.0);
        sys.set_clock(h.parse().unwrap(), m.parse().unwrap());
        sys.run_ms(seconds * 1000.0 - 2000.0);
    } else {
        sys.run_ms(seconds * 1000.0 - 500.0);
    }
    let wall = t0.elapsed().as_secs_f64();
    let emu = sys.now_ms() / 1000.0;
    println!(
        "emulated {:.2} s in {:.2} s wall -> x{:.2} real time | {:.1} M instr/s | {} instr, {} cycles",
        emu,
        wall,
        emu / wall,
        sys.cpu.instrs as f64 / wall / 1e6,
        sys.cpu.instrs,
        sys.cpu.cycles
    );
    println!("power state bytes {:02X?}  screen ptr {:08X}", (0..4).map(|i| sys.peek(0x4000_6A93 + i, 1) as u8).collect::<Vec<_>>(), sys.peek(0x4000_7FC8, 4));
    let g = |a: u32| sys.peek(a, 2) & 0x0FFF;
    let lamps: Vec<usize> = (0..26).filter(|i| sys.peek(0x4000_7A8E + *i as u32, 1) != 0).collect();
    println!("needles (stepper counts) speed {} tach {} fuel {} coolant {} | driver state {} | lamps on {:?}", g(0x4000_7992), g(0x4000_7990), g(0x4000_7984), g(0x4000_7982), sys.peek(0x4000_7978, 1), lamps);
    println!("trip raw {} odo raw {} flags {:02X}", sys.peek(0x4000_7900, 4), sys.peek(0x4000_7904, 4), sys.peek(0x4000_7908, 1));
    println!("CAN tx frames {}  feeder sent {} rejected {}  unmapped r/w {}/{}  flash writes {}", sys.bus.can_out.len(), sys.feeder.sent, sys.feeder.rejected, sys.bus.unmapped_reads, sys.bus.unmapped_writes, sys.bus.flash_writes);
    println!("undefined-instruction exceptions: {}", sys.cpu.halted_undefined);
    if !sys.bus.unmapped_log.is_empty() {
        println!("unmapped accesses (first): {:08X?}", &sys.bus.unmapped_log[..sys.bus.unmapped_log.len().min(6)]);
    }
    let mut rgba = Vec::new();
    sys.framebuffer_rgba(&mut rgba);
    save_png(&out, &rgba);
    println!("screenshot -> {out}");
}
