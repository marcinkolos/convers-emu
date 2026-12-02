//! review: regression checklist of the emulated features (PASS/FAIL per line); run from the repository root
use ipc::scenario::{CarState, WheelKey};
use ipc::firmware::Firmware;
use ipc::System;
fn msg(s: &System, slot: u32) -> u32 { s.peek(0x4000_7DD4 + 0x28 * slot + 0x1E, 2) }
fn press(s: &mut System, k: WheelKey) { s.set_wheel_key(Some(k)); s.run_ms(150.0); s.set_wheel_key(None); s.run_ms(1800.0); }
fn car(tpms: bool, lim: bool) -> CarState {
    let mut c = CarState::default();
    c.power_mode = 7; c.rpm_raw = 800; c.fuel_raw = 512; c.coolant_c = 90; c.ambient_c = Some(20.0); c.distance = true; c.tpms = tpms; c.speed_limiter_fitted = lim;
    c
}
fn check(name: &str, ok: bool, detail: String, fails: &mut u32) { println!("{} {name}: {detail}", if ok { "PASS" } else { "FAIL" }); if !ok { *fails += 1; } }
fn main() {
    let fw = Firmware::locate(std::env::args().nth(1).as_deref().map(std::path::Path::new)).unwrap_or_else(|e| { eprintln!("{e}"); std::process::exit(2) });
    let gw = std::path::PathBuf::from("gateway");
    let mut fails = 0u32;
    // 1. boot / normal driving screen
    {
        let mut sys = System::from_firmware(&fw, Some(&gw)).unwrap();
        let c = car(false, false);
        sys.apply_car(&c);
        sys.run_ms(9000.0);
        let m = (msg(&sys, 0), msg(&sys, 1), msg(&sys, 2));
        check("boot: normal screen, no warning popup", m == (8, 9, 12), format!("slots {m:?}"), &mut fails);
        let tx = sys.bus.can_out.len();
        check("boot: cluster transmits on CAN", tx > 0, format!("{tx} frames"), &mut fails);
    }
    // 2. TPMS warnings (as-built patch before boot)
    for (name, tyres, flags, want) in [("FL check", [1u8, 0, 0, 0], 0u8, 282u32), ("FR !", [0, 2, 0, 0], 0, 288), ("RR check", [0, 0, 1, 0], 0, 284), ("RL !", [0, 0, 0, 2], 0, 294), ("sensor invalid", [3, 0, 0, 0], 0, 12), ("check pressures", [0; 4], 1, 302), ("monitor malfunction", [0; 4], 2, 296), ("no sensors", [0; 4], 4, 300), ("inflate", [0; 4], 8, 298)] {
        let mut sys = System::from_firmware(&fw, Some(&gw)).unwrap();
        let mut c = car(true, false);
        c.tyres = tyres; c.tpms_flags = flags;
        sys.apply_car(&c);
        sys.run_ms(500.0);
        sys.set_port_e(0x0110);
        sys.run_ms(8500.0);
        let m = msg(&sys, 2);
        check(&format!("TPMS {name}"), m == want, format!("slot2 msg {m} (want {want})"), &mut fails);
    }
    // 3. speed limiter pages
    for (st, want) in [(1u8, 962u32), (2, 963)] {
        let mut sys = System::from_firmware(&fw, Some(&gw)).unwrap();
        let mut c = car(false, true);
        c.speed_limiter = st;
        sys.apply_car(&c);
        sys.run_ms(9000.0);
        let m = msg(&sys, 0);
        check(&format!("speed limiter state {st}"), m == want, format!("slot0 msg {m} (want {want})"), &mut fails);
    }
    // 3b. cruise control pages (50 km/h)
    for (st, want) in [(1u8, 958u32), (2, 959)] {
        let mut sys = System::from_firmware(&fw, Some(&gw)).unwrap();
        let mut c = car(false, false);
        c.cruise_fitted = true; c.cruise = st; c.speed_kmh = 50.0;
        sys.apply_car(&c);
        sys.run_ms(9000.0);
        let m = msg(&sys, 0);
        check(&format!("cruise control state {st}"), m == want, format!("slot0 msg {m} (want {want})"), &mut fails);
    }
    {
        // cruise control off after active: the pictogram must come back
        let mut sys = System::from_firmware(&fw, Some(&gw)).unwrap();
        let mut c = car(false, false);
        c.cruise_fitted = true; c.cruise = 2; c.speed_kmh = 50.0;
        sys.apply_car(&c);
        sys.run_ms(9000.0);
        c.cruise = 0;
        sys.apply_car(&c);
        sys.run_ms(3000.0);
        let m = msg(&sys, 0);
        check("cruise control off after active", m == 8, format!("slot0 msg {m} (want 8)"), &mut fails);
    }
    {
        let mut sys = System::from_firmware(&fw, Some(&gw)).unwrap();
        let mut c = car(false, true);
        c.speed_limiter = 2; c.speed_kmh = 50.0;
        sys.apply_car(&c);
        sys.run_ms(9000.0);
        c.speed_limiter = 0;
        sys.apply_car(&c);
        sys.run_ms(3000.0);
        let m = msg(&sys, 0);
        check("speed limiter off after active", m == 8, format!("slot0 msg {m} (want 8)"), &mut fails);
    }
    // 3c. adaptive cruise control (ACC) pages and Forward Alert warnings (50 km/h)
    for (name, st, gap, ov, coll, warn, slot, want) in [
        ("standby gap 3", 1u8, 3u8, false, false, 0u8, 0u32, 591u32), ("active gap 3", 2, 3, false, false, 0, 0, 581), ("active gap 1", 2, 1, false, false, 0, 0, 579), ("active gap 5", 2, 5, false, false, 0, 0, 583),
        ("override gap 3", 2, 3, true, false, 0, 0, 586), ("collision warning", 2, 3, false, true, 0, 0, 573),
        ("FA malfunction", 0, 3, false, false, 1, 2, 458), ("clean radar sensor", 0, 3, false, false, 2, 2, 459), ("FA malfunction (2)", 0, 3, false, false, 4, 2, 460),
        ("ACC malfunction", 0, 3, false, false, 8, 2, 461), ("ACC unavailable", 0, 3, false, false, 16, 2, 462), ("radar aligning", 0, 3, false, false, 32, 2, 463),
    ] {
        let mut sys = System::from_firmware(&fw, Some(&gw)).unwrap();
        let mut c = car(false, false);
        c.acc_fitted = true; c.cruise = st; c.acc_gap = gap; c.acc_override = ov; c.acc_collision = coll; c.acc_warn = warn; c.acc_set_kmh = 100.0; c.speed_kmh = 50.0;
        sys.apply_car(&c);
        sys.run_ms(12000.0);
        let m = msg(&sys, slot);
        check(&format!("ACC {name}"), m == want, format!("slot{slot} msg {m} (want {want})"), &mut fails);
    }
    {
        let mut sys = System::from_firmware(&fw, Some(&gw)).unwrap();
        let mut c = car(false, false);
        c.acc_fitted = true; c.cruise = 2; c.speed_kmh = 50.0;
        sys.apply_car(&c);
        sys.run_ms(10000.0);
        c.cruise = 0;
        sys.apply_car(&c);
        sys.run_ms(3000.0);
        let m = msg(&sys, 0);
        check("ACC off after active", m == 8, format!("slot0 msg {m} (want 8)"), &mut fails);
    }
    // 3d. alarm system and park heater (Webasto)
    for (name, trig, svc, heat, pm, slot, want) in [("alarm triggered", true, false, false, 7u8, 2u32, 89u32), ("alarm service required", false, true, false, 7, 2, 90), ("aux heater on", false, false, true, 6, 2, 278)] {
        let mut sys = System::from_firmware(&fw, Some(&gw)).unwrap();
        let mut c = car(false, false);
        c.alarm_fitted = true; c.heater_fitted = true; c.alarm_triggered = trig; c.alarm_service = svc; c.heater_on = heat; c.power_mode = pm;
        sys.apply_car(&c);
        sys.run_ms(11000.0);
        let m = msg(&sys, slot);
        check(name, m == want, format!("slot{slot} msg {m} (want {want})"), &mut fails);
    }
    {
        // Settings -> Setup -> Alarm -> Reduced: the cluster asks for the mode (TX 0x067), the vehicle state follows, the menu shows it
        let mut sys = System::from_firmware(&fw, Some(&gw)).unwrap();
        let mut c = car(false, false);
        c.alarm_fitted = true;
        sys.apply_car(&c);
        sys.run_ms(9000.0);
        for k in [WheelKey::Down, WheelKey::Down, WheelKey::Right, WheelKey::Down, WheelKey::Down, WheelKey::Down, WheelKey::Right, WheelKey::Down, WheelKey::Down, WheelKey::Right, WheelKey::Down, WheelKey::Ok] {
            press(&mut sys, k);
            if let Some(r) = sys.alarm_request.take() { c.alarm_reduced = r; sys.apply_car(&c); }
        }
        sys.run_ms(1500.0);
        if let Some(r) = sys.alarm_request.take() { c.alarm_reduced = r; sys.apply_car(&c); sys.run_ms(1500.0); }
        let dots = (sys.peek(0x4000_8D7A, 1), sys.peek(0x4000_18A6, 1));
        check("alarm menu: Reduced selected follows the request", c.alarm_reduced && dots == (0, 1), format!("reduced {} dots (full, reduced) {dots:?}", c.alarm_reduced), &mut fails);
    }
    // 4. phone menu lists (needs the media setup: full media menu + radio unit)
    for (down, name, first) in [(2usize, "Phone book", "Jan Kowalski"), (3, "Missed calls", "Jan Kowalski"), (4, "Last in calls", "Mama"), (5, "Last out calls", "Anna Nowak")] {
        let mut sys = System::from_firmware(&fw, Some(&gw)).unwrap();
        let mut c = car(false, false);
        c.full_media = true; c.media = true; c.radio.enabled = true; c.radio.aux = 0; c.radio.cd_source = false;
        sys.apply_car(&c);
        sys.run_ms(9000.0);
        // source menu: sixth item = Phone, then Right (menu), Down x n, Right (open list)
        for _ in 0..9 { press(&mut sys, WheelKey::Up); }
        for _ in 0..6 { press(&mut sys, WheelKey::Down); }
        press(&mut sys, WheelKey::Right);
        for _ in 0..down { press(&mut sys, WheelKey::Down); }
        press(&mut sys, WheelKey::Right);
        sys.run_ms(3000.0);
        let ram: Vec<u8> = (0x4000_9000u32..0x4000_A000).map(|a| sys.peek(a, 1) as u8).collect();
        let found = ram.windows(first.len()).any(|w| w == first.as_bytes());
        let got = format!("list page msg {}, '{first}' in RAM: {found}", msg(&sys, 3));
        check(&format!("phone: {name}"), found && msg(&sys, 3) == 28, got, &mut fails);
    }
    // 12. radio volume: "Volume N" replaces the range for about 3 s after the value changes (RAM: 0x40001A14 volume, 0x40008CFB selector status)
    {
        let mut sys = System::from_firmware(&fw, Some(&gw)).unwrap();
        let mut c = car(false, false);
        c.media = true; c.radio.enabled = true; c.radio.aux = 0; c.radio.cd_source = false;
        sys.apply_car(&c);
        sys.run_ms(6000.0);
        let before = (sys.peek(0x4000_1A14, 1), sys.peek(0x4000_8CFB, 1));
        check("volume: no volume popup without a volume", before.1 != 0x11, format!("volume {} status {:#04x}", before.0, before.1), &mut fails);
        c.radio.volume = Some(5);
        sys.apply_car(&c);
        sys.run_ms(1500.0);
        let shown = (sys.peek(0x4000_1A14, 1), sys.peek(0x4000_8CFB, 1));
        check("volume: 'Volume 5' shown after the change", shown == (5, 0x11), format!("volume {} status {:#04x}", shown.0, shown.1), &mut fails);
        sys.run_ms(4000.0);
        let later = sys.peek(0x4000_8CFB, 1);
        check("volume: popup gone after ~3 s (range again)", later != 0x11, format!("status {later:#04x}"), &mut fails);
        c.radio.volume = Some(6);
        sys.apply_car(&c);
        sys.run_ms(1500.0);
        let again = (sys.peek(0x4000_1A14, 1), sys.peek(0x4000_8CFB, 1));
        check("volume: a new value shows again", again == (6, 0x11), format!("volume {} status {:#04x}", again.0, again.1), &mut fails);
    }
    // 13. Polish language: EE 0x160 = 0x19 (language 8) before boot
    {
        let mut ee = fw.eeprom(Some(std::path::Path::new("gateway"))).unwrap();
        ee[0x160] = 0x19;
        let mut sys = System::new(&fw.main, &fw.flash, ee);
        sys.set_wheel_key(None);
        let mut c = car(false, false);
        c.media = true; c.radio.enabled = true; c.radio.volume = Some(5);
        sys.apply_car(&c);
        sys.run_ms(6000.0);
        sys.run_ms(1500.0);
        let lang = sys.peek(0x4000_7DC3, 1);
        check("Polish language: language index 8 after boot", lang == 8, format!("language RAM {lang}"), &mut fails);
    }
    // 14. engine fault: RX 0x220 B2 bits 2..3 = 0 -> "Engine malfunction" (message 115), valid again -> cleared
    {
        let mut sys = System::from_firmware(&fw, Some(&gw)).unwrap();
        let mut c = car(false, false);
        sys.apply_car(&c);
        sys.run_ms(6000.0);
        c.engine_fault = true;
        sys.apply_car(&c);
        sys.run_ms(3000.0);
        let m = msg(&sys, 2);
        check("engine fault: 'Engine malfunction' (115)", m == 115, format!("slot2 msg {m} (want 115)"), &mut fails);
        c.engine_fault = false;
        sys.apply_car(&c);
        sys.run_ms(3000.0);
        let m = msg(&sys, 2);
        check("engine fault cleared: back to the range line", m != 115, format!("slot2 msg {m}"), &mut fails);
    }
    println!("{}", if fails == 0 { "ALL PASS".to_string() } else { format!("{fails} FAILED") });
}
