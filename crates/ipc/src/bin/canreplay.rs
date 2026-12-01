//! canreplay: self test of the CAN recorder / replay. Records a drive (HS-CAN vehicle state + MS-CAN radio traffic) from one emulator, writes it as a
//! candump -L file (examples/selftest.log), then replays the file into a second emulator that knows nothing about the car state. Run from the repository root; optional argument: firmware directory.
use ipc::canlog::CanLog;
use ipc::scenario::CarState;
use ipc::firmware::Firmware;
use ipc::System;
use std::sync::Arc;
fn msg(s: &System, slot: u32) -> u32 { s.peek(0x4000_7DD4 + 0x28 * slot + 0x1E, 2) }
fn car() -> CarState {
    let mut c = CarState::default();
    c.power_mode = 7; c.rpm_raw = 1800; c.fuel_raw = 512; c.coolant_c = 90; c.ambient_c = Some(20.0); c.distance = true; c.speed_kmh = 50.0;
    c.full_media = true; c.media = true; c.radio.enabled = true; c.radio.aux = 0; c.radio.cd_source = false;
    c
}
fn check(name: &str, ok: bool, detail: String, fails: &mut u32) { println!("{} {name}: {detail}", if ok { "PASS" } else { "FAIL" }); if !ok { *fails += 1; } }
fn main() {
    let fw = Firmware::locate(std::env::args().nth(1).as_deref().map(std::path::Path::new)).unwrap_or_else(|e| { eprintln!("{e}"); std::process::exit(2) });
    let gw = std::path::PathBuf::from("gateway");
    let mut fails = 0u32;
    // 1. record: cruise active for 3 s, then standby for 3 s
    let mut a = System::from_firmware(&fw, Some(&gw)).unwrap();
    let mut c = car();
    c.cruise_fitted = true; c.cruise = 2;
    a.apply_car(&c);
    a.run_ms(9000.0);
    a.record_start();
    a.run_ms(3000.0);
    c.cruise = 1;
    a.apply_car(&c);
    a.run_ms(3000.0);
    let log = a.record_stop();
    let (hs, ms) = (log.count(b'D'), log.count(b'A'));
    check("record: frames on both buses", hs > 100 && ms > 20, format!("HS-CAN {hs}, MS-CAN {ms}, {:.1} s, cluster-sent {}", log.duration_us() as f64 / 1e6, log.frames.iter().filter(|f| f.tx).count()), &mut fails);
    let text = log.to_text(true);
    let _ = std::fs::create_dir_all("examples");
    std::fs::write("examples/selftest.log", &text).unwrap();
    let back = CanLog::parse(&text, false).unwrap();
    check("log file round trip", back.frames == log.frames, format!("{} frames", back.frames.len()), &mut fails);
    // 2. replay into a fresh emulator (cruise as-built present, but state off in its own car state)
    let mut b = System::from_firmware(&fw, Some(&gw)).unwrap();
    let mut c0 = car();
    c0.cruise_fitted = true; c0.cruise = 0; c0.speed_kmh = 0.0;
    b.apply_car(&c0);
    b.run_ms(9000.0);
    let before = msg(&b, 0);
    check("replay target idle before", before == 8, format!("slot0 msg {before}"), &mut fails);
    b.replay_start(Arc::new(back), false, true);
    b.run_ms(2500.0);
    let m1 = msg(&b, 0);
    check("replay: cruise Active from the log", m1 == 959, format!("slot0 msg {m1} (want 959)"), &mut fails);
    b.run_ms(3000.0);
    let m2 = msg(&b, 0);
    check("replay: cruise Standby later in the log", m2 == 958, format!("slot0 msg {m2} (want 958)"), &mut fails);
    let r = b.replay.as_ref().unwrap();
    check("replay: both buses injected", r.injected_hs > 100 && r.injected_ms > 20, format!("HS {} MS {} rejected {}", r.injected_hs, r.injected_ms, r.rejected), &mut fails);
    b.run_ms(3000.0);
    check("replay finished, feeder resumes", b.replay.as_ref().unwrap().done && b.feeder.muted.is_empty(), format!("done {}", b.replay.as_ref().unwrap().done), &mut fails);
    b.run_ms(3000.0);
    let m3 = msg(&b, 0);
    check("after the log the own state returns (car pictogram)", m3 == 8 || m3 == 958, format!("slot0 msg {m3}"), &mut fails);
    // 3. seek into the second half, loop
    b.replay_start(Arc::new(CanLog::parse(&text, false).unwrap()), true, true);
    b.replay_seek(4_500_000);
    b.run_ms(1500.0);
    let m4 = msg(&b, 0);
    check("seek to 4.5 s (standby part)", m4 == 958, format!("slot0 msg {m4} (want 958)"), &mut fails);
    b.run_ms(2500.0);
    let m5 = msg(&b, 0);
    check("loop restarts from the beginning (active)", m5 == 959, format!("slot0 msg {m5} (want 959, log is 6 s)"), &mut fails);
    println!("{}", if fails == 0 { "ALL PASS" } else { "FAILED" });
}
