//! Convers+ IPC emulator front-end (egui). The emulation runs in its own thread; the UI only talks to it through
//! commands and a shared status/framebuffer snapshot.
use eframe::egui;
use ipc::scenario::{CarState, WheelKey, CD_STATES, SIGNAL_BITS};
use ipc::firmware::Firmware;
use ipc::System;
use std::sync::{mpsc, Arc, Mutex};
use std::time::{Duration, Instant};

enum Cmd {
    Car(CarState),
    Paused(bool),
    /// real-time multiplier; 0 = unlimited
    Speed(f64),
    CanSend { bus: u8, id: u32, data: Vec<u8> },
    Feeder(bool),
    /// status-bar clock (hour, minute)
    Clock(u8, u8),
    /// steering-wheel key pressed (Some) / released (None)
    Key(Option<WheelKey>),
    Adc(usize, u16),
    Reset(Option<std::path::PathBuf>),
    Snapshot,
    Restore,
    /// load a CAN log file (candump -L / candump / SavvyCAN CSV / Vector ASC); `swap` inverts the numeric interface -> bus rule
    LogLoad { path: String, swap: bool },
    LogPlay { looped: bool, mute_radio: bool },
    LogStop,
    /// seek (seconds from the start of the log)
    LogSeek(f64),
    RecStart,
    RecStop { path: String, include_tx: bool },
}

#[derive(Default, Clone)]
struct LogStatus {
    loaded: bool,
    desc: String,
    dur_s: f64,
    pos_s: f64,
    playing: bool,
    injected: u64,
    rejected: u64,
    recording: bool,
    rec_frames: usize,
}

#[derive(Default, Clone)]
struct Status {
    rgba: Vec<u8>,
    emu_ms: f64,
    wall_s: f64,
    factor: f64,
    mips: f64,
    instrs: u64,
    can_tx_total: u64,
    can_log: Vec<String>,
    gauges: [u16; 4],     // speed, tach, fuel, coolant (stepper counts, low 12 bits)
    driver_state: u8,
    lamps: Vec<u8>,
    power_state: [u8; 4],
    screen: u32,
    backlight: u8,
    note: String,
    undefined: u64,
    nav_guid: bool,
    log: LogStatus,
    alarm_reduced: bool,
    alarm_seq: u32,
}

struct Shared {
    st: Mutex<Status>,
}

fn emu_thread(fw: Firmware, rx: mpsc::Receiver<Cmd>, shared: Arc<Shared>, ctx: egui::Context) {
    let mut sys = System::from_firmware(&fw, None).expect("EEPROM");
    let mut snap: Option<System> = None;
    let mut paused = false;
    // keys are held for at least MIN_PRESS_MS of emulated time (the firmware debounces for ~60 ms)
    const MIN_PRESS_MS: f64 = 150.0;
    let mut key_down_at = 0.0f64;
    let mut key_release_pending = false;
    let mut speed = 1.0f64;
    let mut car = CarState::default();
    let mut wall_start = Instant::now();
    let mut emu_start_ms = 0.0f64;
    let mut last_pub = Instant::now();
    let mut can_log: Vec<String> = Vec::new();
    let mut can_total = 0u64;
    let mut rgba = Vec::new();
    let mut note = String::new();
    let mut run_t0 = Instant::now();
    let mut run_i0 = 0u64;
    let mut alarm_seq = 0u32;
    let mut loaded: Option<std::sync::Arc<ipc::canlog::CanLog>> = None;
    let mut log_msg = String::new();
    let resolve = |p: &str| -> std::path::PathBuf {
        let p = std::path::PathBuf::from(p.trim());
        p
    };
    loop {
        while let Ok(c) = rx.try_recv() {
            match c {
                Cmd::Car(c) => {
                    car = c;
                    sys.apply_car(&car);
                }
                Cmd::Paused(p) => {
                    paused = p;
                    wall_start = Instant::now();
                    emu_start_ms = sys.now_ms();
                }
                Cmd::Speed(s) => {
                    speed = s;
                    wall_start = Instant::now();
                    emu_start_ms = sys.now_ms();
                }
                Cmd::CanSend { bus, id, data } => {
                    let idx = if bus == b'A' { 0 } else { 1 };
                    let now = sys.now_ips();
                    let ok = sys.bus.can[idx].rx_frame(id, &data, false, false, now);
                    sys.bus.update_irq(now);
                    note = format!("CAN {} 0x{:X} {} -> {}", bus as char, id, data.iter().map(|b| format!("{b:02X}")).collect::<String>(), if ok { "accepted" } else { "rejected (module frozen / no matching mailbox)" });
                }
                Cmd::Feeder(e) => sys.feeder.enabled = e,
                Cmd::Key(k) => {
                    if k.is_some() {
                        key_down_at = sys.now_ms();
                        key_release_pending = false;
                        sys.set_wheel_key(k);
                    } else if sys.now_ms() - key_down_at < MIN_PRESS_MS {
                        key_release_pending = true;
                    } else {
                        sys.set_wheel_key(None);
                    }
                }
                Cmd::Clock(h, m) => {
                    sys.set_clock(h, m);
                    note = format!("clock set to {h:02}:{m:02}");
                }
                Cmd::Adc(ch, v) => {
                    if ch < 16 {
                        sys.bus.adc[ch] = v
                    }
                }
                Cmd::Reset(eeprom) => {
                    match System::from_firmware(&fw, eeprom.as_deref()) {
                        Ok(s) => {
                            sys = s;
                            sys.apply_car(&car);
                            note = "reset".into();
                        }
                        Err(e) => note = format!("reset failed: {e}"),
                    }
                    can_log.clear();
                    wall_start = Instant::now();
                    emu_start_ms = 0.0;
                }
                Cmd::LogLoad { path, swap } => {
                    match std::fs::read(resolve(&path)) {
                        Ok(b) => match ipc::canlog::CanLog::parse_bytes_noted(&b, swap) {
                            Ok((l, note)) => {
                                log_msg = format!("loaded {} frames: HS-CAN {}, MS-CAN {}, {:.1} s, {} ids{}", l.frames.len(), l.count(b'D'), l.count(b'A'), l.duration_us() as f64 / 1e6, l.rx_ids().len(), if note.is_empty() { String::new() } else { format!(" | {note}") });
                                loaded = Some(std::sync::Arc::new(l));
                            }
                            Err(e) => log_msg = format!("log error: {e}"),
                        },
                        Err(e) => log_msg = format!("cannot read {path}: {e}"),
                    }
                    note = log_msg.clone();
                }
                Cmd::LogPlay { looped, mute_radio } => {
                    if let Some(l) = &loaded {
                        sys.replay_start(l.clone(), looped, mute_radio);
                        note = "CAN log replay started".into();
                    } else {
                        note = "no CAN log loaded".into();
                    }
                }
                Cmd::LogStop => {
                    sys.replay_stop();
                    note = "CAN log replay stopped".into();
                }
                Cmd::LogSeek(s) => sys.replay_seek((s.max(0.0) * 1e6) as u64),
                Cmd::RecStart => {
                    sys.record_start();
                    note = "CAN recording started".into();
                }
                Cmd::RecStop { path, include_tx } => {
                    let l = sys.record_stop();
                    let p = resolve(&path);
                    if let Some(d) = p.parent() {
                        let _ = std::fs::create_dir_all(d);
                    }
                    log_msg = match std::fs::write(&p, l.to_text(include_tx)) {
                        Ok(()) => format!("saved {} frames (HS-CAN {}, MS-CAN {}, {:.1} s) to {}", l.frames.len(), l.count(b'D'), l.count(b'A'), l.duration_us() as f64 / 1e6, p.display()),
                        Err(e) => format!("cannot write {}: {e}", p.display()),
                    };
                    note = log_msg.clone();
                }
                Cmd::Snapshot => {
                    snap = Some(sys.clone());
                    note = format!("snapshot saved at {:.0} ms", sys.now_ms());
                }
                Cmd::Restore => {
                    if let Some(s) = &snap {
                        sys = s.clone();
                        note = "snapshot restored".into();
                        wall_start = Instant::now();
                        emu_start_ms = sys.now_ms();
                    }
                }
            }
        }
        if key_release_pending && sys.now_ms() - key_down_at >= MIN_PRESS_MS {
            sys.set_wheel_key(None);
            key_release_pending = false;
        }
        if paused {
            std::thread::sleep(Duration::from_millis(20));
        } else {
            sys.run_ms(4.0);
            if let Some(r) = sys.alarm_request.take() {
                // the alarm mode chosen in the cluster's menu: a body module would confirm it on the bus
                car.alarm_reduced = r;
                sys.apply_car(&car);
                alarm_seq += 1;
                note = format!("alarm mode: {}", if r { "Reduced" } else { "Full guard" });
            }
            if speed > 0.0 {
                // pace to wall clock: emulated time / speed
                let target = Duration::from_secs_f64((sys.now_ms() - emu_start_ms) / 1000.0 / speed);
                let el = wall_start.elapsed();
                if target > el {
                    std::thread::sleep((target - el).min(Duration::from_millis(50)));
                }
            }
        }
        for f in sys.bus.can_out.drain(..) {
            can_total += 1;
            if can_log.len() >= 40 {
                can_log.remove(0);
            }
            can_log.push(format!("{:9.1} ms  {}  {:03X}  [{}] {}", f.t_ips as f64 / 24.0, f.bus as char, f.id, f.dlc, f.data[..f.dlc.min(8) as usize].iter().map(|b| format!("{b:02X}")).collect::<Vec<_>>().join(" ")));
        }
        if last_pub.elapsed() >= Duration::from_millis(33) {
            last_pub = Instant::now();
            sys.framebuffer_rgba(&mut rgba);
            let dt = run_t0.elapsed().as_secs_f64();
            let mips = if dt > 0.5 { (sys.cpu.instrs - run_i0) as f64 / dt / 1e6 } else { 0.0 };
            if dt > 2.0 {
                run_t0 = Instant::now();
                run_i0 = sys.cpu.instrs;
            }
            let g = |a: u32| (sys.peek(a, 2) & 0x0FFF) as u16;
            let st = Status {
                rgba: rgba.clone(),
                emu_ms: sys.now_ms(),
                wall_s: 0.0,
                factor: if paused { 0.0 } else { speed },
                mips,
                instrs: sys.cpu.instrs,
                can_tx_total: can_total,
                can_log: can_log.clone(),
                gauges: [g(0x4000_7992), g(0x4000_7990), g(0x4000_7984), g(0x4000_7982)],
                driver_state: sys.peek(0x4000_7978, 1) as u8,
                lamps: (0..26).map(|i| sys.peek(0x4000_7A8E + i, 1) as u8).collect(),
                power_state: [sys.peek(0x4000_6A93, 1) as u8, sys.peek(0x4000_6A94, 1) as u8, sys.peek(0x4000_6A95, 1) as u8, sys.peek(0x4000_6A96, 1) as u8],
                screen: sys.peek(0x4000_7FC8, 4),
                backlight: sys.peek(0x4000_8C25, 1) as u8,
                note: note.clone(),
                undefined: sys.cpu.halted_undefined,
                nav_guid: sys.radio.nav.guidance,
                alarm_reduced: car.alarm_reduced,
                alarm_seq,
                log: LogStatus {
                    loaded: loaded.is_some(),
                    desc: log_msg.clone(),
                    dur_s: loaded.as_ref().map_or(0.0, |l| l.duration_us() as f64 / 1e6),
                    pos_s: sys.replay.as_ref().map_or(0.0, |r| r.position_us(sys.now_ips()) as f64 / 1e6),
                    playing: sys.replay.as_ref().map_or(false, |r| !r.done),
                    injected: sys.replay.as_ref().map_or(0, |r| r.injected),
                    rejected: sys.replay.as_ref().map_or(0, |r| r.rejected),
                    recording: sys.recording(),
                    rec_frames: sys.record_count(),
                },
            };
            *shared.st.lock().unwrap() = st;
            ctx.request_repaint();
        }
    }
}

struct App {
    last_st_guid: bool,
    last_alarm_seq: u32,
    tx: mpsc::Sender<Cmd>,
    shared: Arc<Shared>,
    tex: Option<egui::TextureHandle>,
    car: CarState,
    scale: f32,
    paused: bool,
    speed_idx: usize,
    feeder: bool,
    clock_h: u8,
    clock_m: u8,
    clock_y: i32,
    clock_mo: u8,
    clock_d: u8,
    tz_hours: i32,
    clock_sent: bool,
    key: Option<WheelKey>,
    can_bus: usize,
    can_id: String,
    can_data: String,
    eeprom_path: String,
    full_scale: f32,
    radio_edit_band: usize,
    radio_text: [String; 6],
    cd_text: String,
    nav_text: [String; 3],
    ipod_text: String,
    usb_text: String,
    ph_text: [String; 4],
    log_path: String,
    rec_path: String,
    log_swap: bool,
    log_loop: bool,
    log_mute_radio: bool,
    rec_tx: bool,
}

const SPEEDS: [(&str, f64); 6] = [("x0.25", 0.25), ("x0.5", 0.5), ("x1 (real time)", 1.0), ("x2", 2.0), ("x4", 4.0), ("max", 0.0)];

impl App {
    fn new(cc: &eframe::CreationContext<'_>, tx: mpsc::Sender<Cmd>, shared: Arc<Shared>) -> Self {
        let _ = cc;
        App {
            tx,
            shared,
            tex: None,
            car: CarState::default(),
            scale: 2.0,
            paused: false,
            speed_idx: 2,
            feeder: true,
            clock_h: 12,
            clock_m: 0,
            clock_y: 2026,
            clock_mo: 11,
            clock_d: 26,
            tz_hours: 1,
            clock_sent: true,
            key: None,
            can_bus: 1,
            log_path: "examples/selftest.log".into(),
            rec_path: "recording.log".into(),
            log_swap: false,
            log_loop: false,
            log_mute_radio: true,
            rec_tx: true,
            can_id: "050".into(),
            can_data: "0000000000000080".into(),
            eeprom_path: String::new(),
            last_st_guid: false,
            last_alarm_seq: 0,
            ipod_text: CarState::default().radio.ipod_list.join("
"),
            usb_text: CarState::default().radio.usb_list.join("
"),
            ph_text: {
                let r = CarState::default().radio;
                [&r.phone_book, &r.calls_missed, &r.calls_in, &r.calls_out].map(|l| l.iter().map(|(n, t)| format!("{n};{t}")).collect::<Vec<_>>().join("
"))
            },
            full_scale: 3000.0,
            radio_edit_band: 0,
            radio_text: std::array::from_fn(|i| CarState::default().radio.stations[i].join("
")),
            cd_text: CarState::default().radio.cd.tracks.join("
"),
            nav_text: std::array::from_fn(|i| CarState::default().radio.nav.lists[i].join("
")),
        }
    }

    fn dial(ui: &mut egui::Ui, label: &str, counts: u16, full_scale: f32, size: f32) {
        let (rect, _) = ui.allocate_exact_size(egui::vec2(size, size * 0.8), egui::Sense::hover());
        let p = ui.painter();
        let c = egui::pos2(rect.center().x, rect.bottom() - size * 0.12);
        let r = size * 0.42;
        p.circle_stroke(c, r, egui::Stroke::new(2.0, egui::Color32::from_gray(120)));
        // sweep from 225 deg (lower-left) clockwise over 270 deg
        let frac = (counts as f32 / full_scale).clamp(0.0, 1.0);
        let ang = (225.0f32 - 270.0 * frac).to_radians();
        let tip = c + egui::vec2(ang.cos(), -ang.sin()) * (r * 0.9);
        p.line_segment([c, tip], egui::Stroke::new(3.0, egui::Color32::from_rgb(255, 120, 40)));
        p.circle_filled(c, 5.0, egui::Color32::from_gray(200));
        p.text(egui::pos2(c.x, c.y + 14.0), egui::Align2::CENTER_TOP, format!("{label}\n{counts}"), egui::FontId::monospace(12.0), egui::Color32::LIGHT_GRAY);
    }
}

impl eframe::App for App {
    fn ui(&mut self, ui: &mut egui::Ui, _frame: &mut eframe::Frame) {
        let ctx = ui.ctx().clone();
        let st = self.shared.st.lock().unwrap().clone();
        if st.nav_guid != self.last_st_guid {
            // guidance started / cancelled by OK in the cluster's Navigation menu
            self.last_st_guid = st.nav_guid;
            self.car.radio.nav.guidance = st.nav_guid;
        }
        if st.alarm_seq != self.last_alarm_seq {
            self.last_alarm_seq = st.alarm_seq;
            self.car.alarm_reduced = st.alarm_reduced;
        }
        if !st.rgba.is_empty() {
            let img = egui::ColorImage::from_rgba_unmultiplied([400, 240], &st.rgba);
            match &mut self.tex {
                Some(t) => t.set(img, egui::TextureOptions::NEAREST),
                None => self.tex = Some(ctx.load_texture("fb", img, egui::TextureOptions::NEAREST)),
            }
        }
        egui::Panel::right("controls").min_size(330.0).show(ui, |ui| {
            egui::ScrollArea::vertical().show(ui, |ui| {
                ui.heading("Vehicle (CAN bus D)");
                let mut changed = false;
                let mut pm = self.car.power_mode as i32;
                changed |= ui.add(egui::Slider::new(&mut pm, 0..=15).text("power mode (7 = RUN)")).changed();
                self.car.power_mode = pm as u8;
                changed |= ui.add(egui::Slider::new(&mut self.car.speed_kmh, 0.0..=260.0).text("speed km/h")).changed();
                let mut rpm = self.car.rpm_raw as i32;
                changed |= ui.add(egui::Slider::new(&mut rpm, 0..=8000).text("engine (raw)")).changed();
                self.car.rpm_raw = rpm as u16;
                let mut fuel = self.car.fuel_raw as i32;
                changed |= ui.add(egui::Slider::new(&mut fuel, 0..=1023).text("fuel (raw)")).changed();
                self.car.fuel_raw = fuel as u16;
                let mut cool = self.car.coolant_c as i32;
                changed |= ui.add(egui::Slider::new(&mut cool, -40..=130).text("coolant C")).changed();
                self.car.coolant_c = cool as i16;
                let mut mode = self.car.mode_110 as i32;
                changed |= ui.add(egui::Slider::new(&mut mode, 0..=7).text("vehicle mode (0 none, 7 normal)")).changed();
                self.car.mode_110 = mode as u8;
                ui.separator();
                ui.heading("Status bar data");
                let mut amb = self.car.ambient_c.unwrap_or(20.0);
                changed |= ui.add(egui::Slider::new(&mut amb, -40.0..=60.0).text("outside temp C")).on_hover_text("RX 0x220. The firmware filters it like the real car: drops are shown at once, rises only slowly and only while driving (heat-soak compensation)").changed();
                self.car.ambient_c = Some(amb);
                changed |= ui.add(egui::Slider::new(&mut self.car.battery_v, 6.0..=20.0).text("battery V").fixed_decimals(1)).on_hover_text("ADC channel 9 (supply sense)").changed();
                changed |= ui.checkbox(&mut self.car.distance, "distance input (trip/odo count with speed)").on_hover_text("RX 0x040 wheel pulses; the cluster integrates trip/odometer itself and keeps them in its own memory, they cannot be set here").changed();
                ui.horizontal(|ui| {
                    changed |= ui.checkbox(&mut self.car.boot_open, "boot open").on_hover_text("RX 0x06B B6 bit4 (0 = open -> 'Luggage comp. open' warning)").changed();
                    changed |= ui.checkbox(&mut self.car.bonnet_open, "bonnet open").on_hover_text("RX 0x06B B6 bit5").changed();
                });
                ui.horizontal(|ui| {
                    ui.label("doors open:");
                    for i in 0..4 {
                        changed |= ui.checkbox(&mut self.car.door_open[i], format!("{}", i + 1)).on_hover_text(format!("RX 0x06B B6 bit{i}")).changed();
                    }
                });
                ui.horizontal(|ui| {
                    ui.label("headlights:");
                    for (v, name) in [(0u8, "off"), (1, "position lights"), (2, "short beams"), (3, "long beams")] {
                        if ui.selectable_label(self.car.lights == v, name).on_hover_text("RX 0x040 B0 bits 0-1 (1 = position lights: the display dims, per user; 2/3 = beams; 0x050 B7.7 set automatically); beams not drawn while 'Front lights malfunction' is active").clicked() {
                            self.car.lights = v;
                            changed = true;
                        }
                    }
                });
                if ui.selectable_label(self.car.full_media, "FULL multimedia menu: CD, Changer, Navigation, SD, Radio, Phone, AUX (iPod, USB, BT Audio, Line In)").on_hover_text("Forces all entries visible and enabled by patching the menu predicates in the emulated firmware (the real handshakes with the units are not fully decoded). Switches to the radio-equipped EEPROM (EE163=2) and resets when needed.").clicked() {
                    self.car.full_media = !self.car.full_media;
                    changed = true;
                    if self.car.full_media && self.eeprom_path != "gateway" {
                        self.eeprom_path = "gateway".into();
                        let _ = self.tx.send(Cmd::Reset(Some(std::path::PathBuf::from(&self.eeprom_path))));
                    }
                }
                egui::CollapsingHeader::new("Radio volume / language").default_open(true).show(ui, |ui| {
                    let mut shown = self.car.radio.volume.is_some();
                    if ui.checkbox(&mut shown, "radio volume shown in the left panel (\"Volume N\")").on_hover_text("RX 0x2D8 B1[7:3] = volume (0..31), sent with the radio source (needs the multimedia unit). The cluster shows the volume where the range is shown, for about 3 s after the value changes.").changed() {
                        self.car.radio.volume = if shown { Some(5) } else { None };
                        changed = true;
                    }
                    if let Some(v) = self.car.radio.volume.as_mut() {
                        if ui.add(egui::Slider::new(v, 0..=31).text("volume")).changed() {
                            changed = true;
                        }
                    }
                    if ui.checkbox(&mut self.car.polish_language, "Polish language (as-built EE 0x160 = 0x19) - resets the emulator").on_hover_text("Patches the EEPROM image before boot (reset needed). All texts in Polish, e.g. \"Głośność 5\" with the volume.").changed() {
                        changed = true;
                        let p = if self.eeprom_path.trim().is_empty() { None } else { Some(std::path::PathBuf::from(self.eeprom_path.trim())) };
                        let _ = self.tx.send(Cmd::Car(self.car.clone()));
                        let _ = self.tx.send(Cmd::Reset(p));
                    }
                });
                egui::CollapsingHeader::new("Multimedia unit (bus A): source Radio / CD").default_open(true).show(ui, |ui| {
                    ui.horizontal(|ui| {
                        changed |= ui.checkbox(&mut self.car.media, "multimedia unit (bus A)").on_hover_text("RX 0x2E3 = 2, RX 0x4D0 B0 = 0x50: Radio + Auxiliary input in the main menu. Needs the gateway-enabled EEPROM: use the button below").changed();
                        for (v, name) in [(0u8, "no disc"), (2, "CD"), (3, "CD changer")] {
                            if ui.selectable_label(self.car.disc == v, name).on_hover_text("RX 0x4D0 B1 bits 6-7").clicked() {
                                self.car.disc = v;
                                changed = true;
                            }
                        }
                    });
                    ui.horizontal(|ui| {
                        ui.label("active source:");
                        let cur = if !self.car.radio.enabled { 0 } else if self.car.radio.phone { 7 } else if self.car.radio.changer { 3 } else if self.car.radio.aux == 4 { 8 } else if self.car.radio.aux == 5 { 9 } else if self.car.radio.aux == 6 { 10 } else if self.car.radio.aux != 0 { 3 + self.car.radio.aux } else if self.car.radio.cd_source { 2 } else { 1 };
                        let mut sel = cur;
                        ui.selectable_value(&mut sel, 0, "none").on_hover_text("the unit does not answer; the cluster sees only the menu handshake");
                        ui.selectable_value(&mut sel, 1, "Radio").on_hover_text("RX 0x1E6 B3 = 0x00, station list (TX 0x1F1 -> ISO-TP 0x3C), station name / preset");
                        ui.selectable_value(&mut sel, 2, "CD").on_hover_text("RX 0x1E6 B3 = 0x18, disc source CD, track list (TX 0x1F3 -> ISO-TP 0x37), metadata after OK (TX 0x1F0)");
                        ui.selectable_value(&mut sel, 3, "CD changer").on_hover_text("RX 0x1E6 B3 = 0x28, RX 0x4D5 = 0x10, RX 0x2E2: the cluster shows 'Changer - CD' (status page only so far)");
                        ui.selectable_value(&mut sel, 4, "BT Audio").on_hover_text("RX 0x1E6 B3 = 0xDB + RX 0x4DB/4DC...: page 'AUX - BT Audio' (status page)");
                        ui.selectable_value(&mut sel, 5, "iPod").on_hover_text("RX 0x1E6 B3 = 0xFB: page 'AUX - iPod' (status page; metadata not decoded yet)");
                        ui.selectable_value(&mut sel, 6, "Voice (nav)").on_hover_text("RX 0x1E6 B3 = 0xAC: voice command page of the Navigation");
                        ui.selectable_value(&mut sel, 9, "USB").on_hover_text("RX 0x1E6 B3 = 0xEB + RX 0x4DC + RX 0x2E5 (+ 0x2E8 track number, ISO-TP texts on RX 0x2B7): page 'AUX - USB'");
                        ui.selectable_value(&mut sel, 10, "Line In").on_hover_text("RX 0x1E6 B3 = 0x9B: page 'AUX - Line In' (msg 845; 846 = compact variant while the Nav. panel is shown)");
                        ui.selectable_value(&mut sel, 7, "Phone").on_hover_text("RX 0x1E6 B3 = 0x61 + RX 0x2D0 B3 (call state), 4D0 B0 = 0x60, 4D4 = 1: Phone pages (Incoming / Dialling / Connected ...)");
                        ui.selectable_value(&mut sel, 8, "Voice control").on_hover_text("RX 0x1E6 B3 = 0x44, 4D0 B0 = 0x60: 'Voice control' page with the face icon (Phone unit)");
                        if sel != cur {
                            self.car.radio.phone = sel == 7;
                            self.car.radio.aux = if sel == 8 { 4 } else if sel == 9 { 5 } else if sel == 10 { 6 } else if (4..=6).contains(&sel) { sel as u8 - 3 } else { 0 };
                            self.car.radio.enabled = sel != 0;
                            self.car.radio.cd_source = sel == 2;
                            self.car.radio.changer = sel == 3;
                            if sel != 0 {
                                self.car.media = true;
                                self.car.full_media = true;
                            }
                            if sel == 2 || sel == 3 {
                                self.car.disc = 2;
                            }
                            changed = true;
                        }
                    });
                    if self.car.radio.enabled && self.car.radio.phone {
                        ui.horizontal(|ui| {
                            ui.label("call state:");
                            egui::ComboBox::from_id_salt("phonestate").selected_text(ipc::radio::PHONE_STATES[self.car.radio.phone_state as usize].0).show_ui(ui, |ui| {
                                for (i, (n, _)) in ipc::radio::PHONE_STATES.iter().enumerate() {
                                    if ui.selectable_value(&mut self.car.radio.phone_state, i as u8, *n).clicked() {
                                        changed = true;
                                    }
                                }
                            });
                        }).response.on_hover_text("Only the incoming call opens the Phone page; other states are sent 1.5 s after an incoming call. Caller name / number are not shown yet (texts via ISO-TP RX 0x2B6, id 0x41).");
                    }
                    if self.car.radio.enabled && self.car.radio.aux == 4 {
                        ui.horizontal(|ui| {
                            ui.label("contact name");
                            changed |= ui.add(egui::TextEdit::singleline(&mut self.car.radio.phone_name).desired_width(170.0)).on_hover_text("Shown in the box of the Voice control page (empty: page without the box). Sent as ISO-TP 0x41 on RX 0x2B6 with RX 0x2D5 B6 = 2.").changed();
                        });
                        ui.horizontal(|ui| {
                            ui.label("number");
                            changed |= ui.add(egui::TextEdit::singleline(&mut self.car.radio.phone_number).desired_width(170.0)).changed();
                        });
                    }
                    changed |= ui.checkbox(&mut self.car.radio.phone_lists, "phone unit lists (Phone menu: Phone book, Missed / Last in / Last out calls)").on_hover_text("Sends ISO-TP 0x13 flags 0x0F on RX 0x2B6 and the 4D4 / 4DB / 4DC availability frames; the cluster then requests the lists on TX 0x4CE and the emulator answers on RX 0x4C6 (0x24 call lists one entry at a time, 0x48 phone book, circular).").changed();
                    if self.car.radio.phone_lists {
                        egui::CollapsingHeader::new("phone lists (one entry per line: name;number)").show(ui, |ui| {
                            for (i, title) in ["Phone book", "Missed calls", "Last in calls", "Last out calls"].iter().enumerate() {
                                ui.label(*title);
                                egui::ScrollArea::vertical().id_salt(("phscroll", i)).max_height(90.0).show(ui, |ui| {
                                    if ui.add(egui::TextEdit::multiline(&mut self.ph_text[i]).desired_rows(3).desired_width(260.0)).changed() {
                                        let v: Vec<(String, String)> = self.ph_text[i].lines().filter(|l| !l.trim().is_empty()).take(100).map(|l| match l.split_once(';') { Some((n, t)) => (n.trim().to_string(), t.trim().to_string()), None => (String::new(), l.trim().to_string()) }).collect();
                                        match i {
                                            0 => self.car.radio.phone_book = v,
                                            1 => self.car.radio.calls_missed = v,
                                            2 => self.car.radio.calls_in = v,
                                            _ => self.car.radio.calls_out = v,
                                        }
                                        changed = true;
                                    }
                                });
                            }
                        });
                    }
                    if self.car.radio.enabled && self.car.radio.changer && self.car.radio.changer_state == 2 {
                        let mut t = self.car.radio.changer_track as u32;
                        changed |= ui.add(egui::Slider::new(&mut t, 0..=999).text("track")).on_hover_text("RX 0x2E1 B4:B5 (decimal on the page). The changer page has no title / artist lines: they are not fed by the CD text messages (only the disc and track numbers).").changed();
                        self.car.radio.changer_track = t as u16;
                        let mut d = self.car.radio.changer_disc as u32;
                        changed |= ui.add(egui::Slider::new(&mut d, 0..=3).text("disc code (0 blank, 1 = '2', 2 = '4', 3 = '6')")).on_hover_text("RX 0x2E2 B1[4:3]; the cluster shows 2 / 4 / 6 for 1..3 (mapping not understood)").changed();
                        self.car.radio.changer_disc = d as u8;
                    }
                    if self.car.radio.enabled && self.car.radio.changer {
                        ui.horizontal(|ui| {
                            ui.label("changer page:");
                            egui::ComboBox::from_id_salt("chstate").selected_text(ipc::radio::CHANGER_STATES[self.car.radio.changer_state as usize].0).show_ui(ui, |ui| {
                                for (i, (n, _)) in ipc::radio::CHANGER_STATES.iter().enumerate() {
                                    if ui.selectable_value(&mut self.car.radio.changer_state, i as u8, *n).clicked() {
                                        changed = true;
                                    }
                                }
                            });
                        }).response.on_hover_text("RX 0x2E2 (5 bytes); the playing page's title / track text are not decoded yet");
                    }
                    if self.car.radio.enabled && self.car.radio.aux == 1 {
                        ui.horizontal(|ui| {
                            ui.label("BT page:");
                            egui::ComboBox::from_id_salt("btstate").selected_text(ipc::radio::BT_STATES[self.car.radio.bt_state as usize].0).show_ui(ui, |ui| {
                                for (i, (n, _, _, _)) in ipc::radio::BT_STATES.iter().enumerate() {
                                    if ui.selectable_value(&mut self.car.radio.bt_state, i as u8, *n).clicked() {
                                        changed = true;
                                    }
                                }
                            });
                        }).response.on_hover_text("RX 0x2EA B5..B7. The original unit rarely shows metadata for BT; none found");
                    }
                    if self.car.radio.enabled && self.car.radio.aux == 5 {
                        ui.horizontal(|ui| {
                            ui.label("USB page:");
                            egui::ComboBox::from_id_salt("usbstate").selected_text(ipc::radio::USB_STATES[self.car.radio.usb_state as usize].0).show_ui(ui, |ui| {
                                for (i, (n, _, _, _)) in ipc::radio::USB_STATES.iter().enumerate() {
                                    if ui.selectable_value(&mut self.car.radio.usb_state, i as u8, *n).clicked() {
                                        changed = true;
                                    }
                                }
                            });
                        }).response.on_hover_text("RX 0x2E5; 'connected' + track number > 0 = playing page (RX 0x2E8 B2:B3 + ISO-TP texts with b1 = 0x13)");
                    }
                    if self.car.radio.enabled && (self.car.radio.aux == 2 || self.car.radio.aux == 5) {
                        ui.horizontal(|ui| {
                            ui.label("track number (0 = none):");
                            let mut t = self.car.radio.ipod_track as i32;
                            if ui.add(egui::DragValue::new(&mut t).range(0..=255)).changed() {
                                self.car.radio.ipod_track = t as u16;
                                changed = true;
                            }
                        });
                        for (label, which) in [("Title (empty = track name from the list)", 0usize), ("Artist", 1), ("Album", 2)] {
                            ui.horizontal(|ui| {
                                ui.label(label);
                                let f = match which { 0 => &mut self.car.radio.cd.title, 1 => &mut self.car.radio.cd.artist, _ => &mut self.car.radio.cd.album };
                                changed |= ui.add(egui::TextEdit::singleline(f).desired_width(160.0)).changed();
                            });
                        }
                    }
                    if self.car.radio.enabled && self.car.radio.aux == 2 {
                        ui.horizontal(|ui| {
                            ui.label("iPod page:");
                            egui::ComboBox::from_id_salt("ipodstate").selected_text(ipc::radio::IPOD_STATES[self.car.radio.ipod_state as usize].0).show_ui(ui, |ui| {
                                for (i, (n, _, _)) in ipc::radio::IPOD_STATES.iter().enumerate() {
                                    if ui.selectable_value(&mut self.car.radio.ipod_state, i as u8, *n).clicked() {
                                        changed = true;
                                    }
                                }
                            });
                        }).response.on_hover_text("RX 0x2E5 B1[4:2] / B1[7:5] / B3[3:0]. 'connected' + track number > 0 = playing page (RX 0x2E9 B6:B7 + ISO-TP texts on RX 0x2B7)");
                    }
                    if self.car.radio.enabled && self.car.radio.aux == 5 {
                        ui.label("Right on the USB playing page opens the browse list (TX 0x1F9 answered with ISO-TP 0x3D). Tree: one entry per line, two spaces of indentation per level (3 levels shown by the cluster):");
                        egui::ScrollArea::vertical().id_salt("usbtext").max_height(110.0).show(ui, |ui| {
                            if ui.add(egui::TextEdit::multiline(&mut self.usb_text).desired_rows(4).desired_width(260.0)).changed() {
                                self.car.radio.usb_list = self.usb_text.lines().map(|l| l.trim_end().to_string()).take(250).collect();
                                changed = true;
                            }
                        });
                    }
                    if self.car.radio.enabled && self.car.radio.aux == 2 {
                        ui.label("Right on the iPod playing page opens the browse list (TX 0x1FC answered with ISO-TP 0x51). Library tree: top level = categories, one per line; children indented by two spaces (2 levels; Right on a category shows its children):");
                        if ui.add(egui::TextEdit::multiline(&mut self.ipod_text).desired_rows(4).desired_width(260.0)).changed() {
                            self.car.radio.ipod_list = self.ipod_text.lines().map(|l| l.trim_end().to_string()).filter(|l| !l.is_empty()).take(30).collect();
                            changed = true;
                        }
                    }
                    if self.car.radio.enabled && !self.car.radio.cd_source && !self.car.radio.changer && self.car.radio.aux == 0 && !self.car.radio.phone {
                        ui.separator();
                        ui.label("Right on Radio -> FM1 etc. shows the list below (one name per line = presets); OK on a list entry opens the station page: station name on top (first 8 characters of the tuned preset) and 'Preset N'.");
                        ui.horizontal(|ui| {
                            ui.label("tuned preset:");
                            let mut p = self.car.radio.preset as i32;
                            if ui.add(egui::DragValue::new(&mut p).range(1..=30)).changed() {
                                self.car.radio.preset = p as u8;
                                changed = true;
                            }
                            ui.label("band:");
                            egui::ComboBox::from_id_salt("radioband").selected_text(ipc::radio::BAND_NAMES[(self.car.radio.band.clamp(1, 6) - 1) as usize]).show_ui(ui, |ui| {
                                for (i, n) in ipc::radio::BAND_NAMES.iter().enumerate() {
                                    if ui.selectable_value(&mut self.car.radio.band, i as u8 + 1, *n).clicked() {
                                        changed = true;
                                    }
                                }
                            });
                            ui.label("MHz:");
                            let mut f = self.car.radio.freq_dmhz as f32 / 10.0;
                            if ui.add(egui::DragValue::new(&mut f).range(76.0..=108.0).speed(0.1)).changed() {
                                self.car.radio.freq_dmhz = (f * 10.0).round() as u16;
                                changed = true;
                            }
                        });
                        ui.horizontal(|ui| {
                            ui.label("edit list of band:");
                            egui::ComboBox::from_id_salt("radioeditband").selected_text(ipc::radio::BAND_NAMES[self.radio_edit_band]).show_ui(ui, |ui| {
                                for (i, n) in ipc::radio::BAND_NAMES.iter().enumerate() {
                                    ui.selectable_value(&mut self.radio_edit_band, i, *n);
                                }
                            });
                        });
                        let b = self.radio_edit_band;
                        if ui.add(egui::TextEdit::multiline(&mut self.radio_text[b]).desired_rows(6).desired_width(260.0)).changed() {
                            self.car.radio.stations[b] = self.radio_text[b].lines().map(|l| l.trim_end().to_string()).filter(|l| !l.is_empty()).take(30).collect();
                            changed = true;
                        }
                    } else if self.car.radio.enabled && self.car.radio.cd_source {
                        ui.separator();
                    ui.horizontal(|ui| {
                        ui.label("CD player state:");
                        egui::ComboBox::from_id_salt("cdstate").selected_text(CD_STATES[self.car.cd_state as usize].0).show_ui(ui, |ui| {
                            for (i, (n, _, _)) in CD_STATES.iter().enumerate() {
                                if ui.selectable_value(&mut self.car.cd_state, i as u8, *n).clicked() {
                                    changed = true;
                                }
                            }
                        });
                    }).response.on_hover_text("RX 0x2D8 B1 / 0x2DC B0 (bus A): what the CD pane shows after selecting CD. 'Loading data' makes the cluster ask for the track list; OK on a track opens the playing page.");
                        changed |= ui.checkbox(&mut self.car.radio.cd.mp3, "MP3 disc (MP3 label on the disc graphic; off = audio CD)").changed();
                        ui.label("track list (one name per line):");
                        if ui.add(egui::TextEdit::multiline(&mut self.cd_text).desired_rows(8).desired_width(260.0)).changed() {
                            self.car.radio.cd.tracks = self.cd_text.lines().map(|l| l.trim_end().to_string()).filter(|l| !l.is_empty()).take(200).collect();
                            changed = true;
                        }
                        ui.horizontal(|ui| {
                            ui.label("Title (empty = selected track)");
                            changed |= ui.add(egui::TextEdit::singleline(&mut self.car.radio.cd.title).desired_width(140.0)).changed();
                        });
                        ui.horizontal(|ui| {
                            ui.label("Artist");
                            changed |= ui.add(egui::TextEdit::singleline(&mut self.car.radio.cd.artist).desired_width(200.0)).changed();
                        });
                        ui.horizontal(|ui| {
                            ui.label("Album");
                            changed |= ui.add(egui::TextEdit::singleline(&mut self.car.radio.cd.album).desired_width(200.0)).changed();
                        });
                        ui.label("Select CD in the menu (Right) with state 'Loading data': the cluster requests the track list; OK on a track opens the disc page with the metadata (title = track, artist, album). Names longer than 15 characters are cut by the cluster.");
                    }
                });
                if ui.button("Load radio-equipped EEPROM (EE163=2, gateway on) + reset").clicked() {
                    self.eeprom_path = "gateway".into();
                    let _ = self.tx.send(Cmd::Reset(Some(std::path::PathBuf::from(&self.eeprom_path))));
                }
                egui::CollapsingHeader::new("Navigation unit (bus A: destination lists over ISO-TP)").show(ui, |ui| {
                    changed |= ui.checkbox(&mut self.car.radio.nav.enabled, "navigation unit answers the destination-list requests").on_hover_text("Navigation -> Destinat. mem. / A-Z / Last destinat.: the cluster asks with TX 0x1F1 (B4[7:5] = 2/3/4); the answer is ISO-TP 0x35 on RX 0x4C0 (FC 0x4C8). OK on an entry sends TX 0x1F2 with the entry number (guidance display not decoded yet).").changed();
                    for (k, name) in ["Destinat. mem.", "Destinat. A-Z", "Last destinat."].iter().enumerate() {
                        ui.label(format!("{name} (one entry per line)"));
                        if ui.add(egui::TextEdit::multiline(&mut self.nav_text[k]).desired_rows(4).desired_width(260.0)).changed() {
                            self.car.radio.nav.lists[k] = self.nav_text[k].lines().map(|l| l.trim_end().to_string()).filter(|l| !l.is_empty()).take(60).collect();
                            changed = true;
                        }
                    }
                    ui.separator();
                    changed |= ui.checkbox(&mut self.car.radio.nav.guidance, "route guidance: \"Nav.\" panel on the main screen").on_hover_text("The navigation sends the guidance message (id 0x22 on RX 0x4C0) every second and RX 0x2E4 / 0x4DB / 0x1E6 B4[5:4] = 2 are set. The cluster needs about 10 s before the panel appears (also needs 'multimedia unit' on).").changed();
                    if self.car.radio.nav.guidance {
                        const TYPES: [(u8, &str); 22] = [(0x03, "turn arrow (8 directions)"), (0x04, "U-turn (left)"), (0x05, "U-turn (right)"), (0x06, "lane change (left/right by direction)"), (0x07, "lane change + dot"), (0x08, "lane change + dot 2"), (0x09, "slight bend + dot"), (0x0A, "slight bend (left/right)"), (0x0B, "straight"), (0x0C, "roundabout A (direction = exit)"), (0x0D, "roundabout (direction = exit)"), (0x0E, "junction (left/right)"), (0x0F, "junction 2 (left/right)"), (0x10, "compass (no route)"), (0x11, "straight 2"), (0x12, "lane change 2"), (0x13, "destination flag"), (0x20, "position arrow 1"), (0x21, "position arrow 2"), (0x23, "hourglass"), (0x24, "position arrow 3"), (0x25, "hourglass 2")];
                        const DIRS: [(u8, &str); 8] = [(0x00, "straight"), (0x10, "slight left"), (0x40, "left"), (0x50, "sharp left"), (0x80, "back (U-turn)"), (0x90, "sharp right"), (0xC0, "right"), (0xD0, "slight right")];
                        let n = &mut self.car.radio.nav;
                        egui::ComboBox::from_label("pictogram type").selected_text(TYPES.iter().find(|t| t.0 == n.g_type).map(|t| t.1).unwrap_or("other")).show_ui(ui, |ui| {
                            for (v, name) in TYPES {
                                changed |= ui.selectable_value(&mut n.g_type, v, format!("0x{v:02X} {name}")).changed();
                            }
                        });
                        egui::ComboBox::from_label("direction").selected_text(DIRS.iter().find(|t| t.0 == n.g_dir).map(|t| t.1).unwrap_or("other")).show_ui(ui, |ui| {
                            for (v, name) in DIRS {
                                changed |= ui.selectable_value(&mut n.g_dir, v, format!("0x{v:02X} {name}")).changed();
                            }
                        });
                        let mut d = n.g_dist as u32;
                        changed |= ui.add(egui::Slider::new(&mut d, 0..=9999).text("distance (units of 10 m / 100 m)")).changed();
                        n.g_dist = d as u16;
                        changed |= ui.checkbox(&mut n.g_tmc, "TMC label (RX 0x1E6 B4[5:4] = 2)").changed();
                        changed |= ui.checkbox(&mut n.g_marker, "extra dot above the pictogram (item type 1)").changed();
                        let mut b100 = n.g_flags & 1 != 0;
                        let mut imp = n.g_flags & 2 != 0;
                        ui.horizontal(|ui| {
                            changed |= ui.checkbox(&mut b100, "unit 100 m (else 10 m)").changed();
                            changed |= ui.checkbox(&mut imp, "miles / yards").changed();
                        });
                        n.g_flags = (b100 as u8) | ((imp as u8) << 1);
                        let mut bar = n.g_bar as u32;
                        changed |= ui.add(egui::Slider::new(&mut bar, 0..=255).text("distance bar")).changed();
                        n.g_bar = bar as u8;
                    }
                });
                let mut ptc = self.car.ptc as i32;
                changed |= ui.add(egui::Slider::new(&mut ptc, 0..=15).text("PTC heater power")).on_hover_text("RX 0x078 B2 low nibble; 0 hides the icon").changed();
                self.car.ptc = ptc as u8;
                egui::CollapsingHeader::new("Parking mode (RX 0x131)").show(ui, |ui| {
                    changed |= ui.checkbox(&mut self.car.parking, "parking assistant active").changed();
                    ui.label("proximity per sensor, 0 = none, 1..7 green, 8..17 yellow, 18..31 red (left to right as drawn)");
                    for (name, arr) in [("front", &mut self.car.pdc_front), ("rear", &mut self.car.pdc_rear)] {
                        ui.horizontal(|ui| {
                            ui.label(name);
                            for v in arr.iter_mut() {
                                let mut x = *v as i32;
                                if ui.add(egui::DragValue::new(&mut x).range(0..=31)).changed() {
                                    *v = x as u8;
                                    changed = true;
                                }
                            }
                        });
                    }
                });
                egui::CollapsingHeader::new("Lamps (CAN bits)").default_open(true).show(ui, |ui| {
                    ui.horizontal_wrapped(|ui| {
                        for (n, (label, id, byte, bit)) in SIGNAL_BITS.iter().enumerate() {
                            if !label.starts_with("lamp") {
                                continue;
                            }
                            let on = self.car.bits >> n & 1 != 0;
                            if ui.selectable_label(on, *label).on_hover_text(format!("RX 0x{id:03X} B{byte} bit{bit}")).clicked() {
                                self.car.bits ^= 1 << n;
                                changed = true;
                            }
                        }
                    });
                });
                egui::CollapsingHeader::new("Tyre pressure monitor (TPMS)").show(ui, |ui| {
                    if ui.checkbox(&mut self.car.tpms, "TPMS fitted (as-built) - resets the emulator").on_hover_text("Patches the EEPROM image before boot (the cluster restores its RAM shadow of the EEPROM, so this needs a reset); unchecking resets with the original EEPROM. Warnings come from RX 0x280 B6/B7 (3 bits per wheel), B0 and RX 0x260 B6 b5 on bus D.").changed() {
                        changed = true;
                        let p = if self.eeprom_path.trim().is_empty() { None } else { Some(std::path::PathBuf::from(self.eeprom_path.trim())) };
                        let _ = self.tx.send(Cmd::Car(self.car.clone())); // the reset boots with this car state (as-built EEPROM patch before boot)
                        let _ = self.tx.send(Cmd::Reset(p));
                    }
                    if self.car.tpms {
                        for (i, name) in ["front left", "front right", "rear right", "rear left"].iter().enumerate() {
                            ui.horizontal(|ui| {
                                ui.label(format!("{name}:"));
                                for (v, t) in [(0u8, "OK"), (1, "check tyre"), (2, "check tyre ! (popup)"), (3, "sensor invalid")] {
                                    if ui.selectable_value(&mut self.car.tyres[i], v, t).clicked() {
                                        changed = true;
                                    }
                                }
                            });
                        }
                        ui.horizontal_wrapped(|ui| {
                            for (i, name) in ["FL", "FR", "RR", "RL"].iter().enumerate() {
                                changed |= ui.add(egui::DragValue::new(&mut self.car.tyre_bar[i]).range(0.0..=3.3).speed(0.05).fixed_decimals(1).prefix(format!("{name} ")).suffix(" bar")).on_hover_text("RX 0x4E2, 10 bits per wheel (92.7 counts per bar); shown next to the wheels with a 'check tyre' warning; 0 = \"-.-\"").changed();
                            }
                        });
                        for (bit, t) in [(1u8, "Check Tyre Pressures (popup)"), (2, "Tyre monitor malfunction"), (4, "Tyre sensors not detected (popup)"), (8, "Inflate tyres for high speed")] {
                            let mut on = self.car.tpms_flags & bit != 0;
                            if ui.checkbox(&mut on, t).changed() {
                                if on { self.car.tpms_flags |= bit } else { self.car.tpms_flags &= !bit }
                                changed = true;
                            }
                        }
                    }
                });
                egui::CollapsingHeader::new("Speed limiter / cruise control").show(ui, |ui| {
                    if ui.checkbox(&mut self.car.speed_limiter_fitted, "speed limiter fitted (as-built) - resets the emulator").on_hover_text("Patches the EEPROM image before boot (reset needed). The left panel then shows the Speed Limiter page: RX 0x078 B7[7:6] = 2 Standby / 3 active, B3 b7, B1 b5. The set speed (\"SET km/h\" value) is not mapped yet.").changed() {
                        changed = true;
                        let p = if self.eeprom_path.trim().is_empty() { None } else { Some(std::path::PathBuf::from(self.eeprom_path.trim())) };
                        let _ = self.tx.send(Cmd::Car(self.car.clone())); // the reset boots with this car state (as-built EEPROM patch before boot)
                        let _ = self.tx.send(Cmd::Reset(p));
                    }
                    if self.car.speed_limiter_fitted {
                        ui.horizontal(|ui| {
                            for (v, t) in [(0u8, "off"), (1, "Standby"), (2, "active")] {
                                if ui.selectable_value(&mut self.car.speed_limiter, v, t).clicked() {
                                    changed = true;
                                }
                            }
                        });
                    }
                });
                egui::CollapsingHeader::new("Cruise control").show(ui, |ui| {
                    if ui.checkbox(&mut self.car.cruise_fitted, "cruise control fitted (as-built) - resets the emulator").on_hover_text("Patches the EEPROM image before boot (reset needed). The left panel then shows the Cruise Control page (speed + Standby / Active): RX 0x048 B2[7:6] = 2 Standby / 3 Active with B0[7:6] != 0. The real car only enables cruise control above ~30 km/h; set a speed of 50 km/h or more in the vehicle state.").changed() {
                        changed = true;
                        let p = if self.eeprom_path.trim().is_empty() { None } else { Some(std::path::PathBuf::from(self.eeprom_path.trim())) };
                        let _ = self.tx.send(Cmd::Car(self.car.clone()));
                        let _ = self.tx.send(Cmd::Reset(p));
                    }
                    if self.car.cruise_fitted && !self.car.acc_fitted {
                        ui.horizontal(|ui| {
                            for (v, t) in [(0u8, "off"), (1, "Standby"), (2, "Active")] {
                                if ui.selectable_value(&mut self.car.cruise, v, t).clicked() {
                                    changed = true;
                                }
                            }
                        });
                    }
                    ui.separator();
                    if ui.checkbox(&mut self.car.acc_fitted, "adaptive cruise control ACC / Forward Alert (as-built) - resets the emulator").on_hover_text("Patches the EEPROM image before boot (reset needed); replaces the plain cruise control. RX 0x048 B2[7:6] = state, the signals the ACC module needs are marked valid in RX 0x040 / 0x010 / 0x050 / 0x084.").changed() {
                        changed = true;
                        let p = if self.eeprom_path.trim().is_empty() { None } else { Some(std::path::PathBuf::from(self.eeprom_path.trim())) };
                        let _ = self.tx.send(Cmd::Car(self.car.clone()));
                        let _ = self.tx.send(Cmd::Reset(p));
                    }
                    if self.car.acc_fitted {
                        ui.horizontal(|ui| {
                            for (v, t) in [(0u8, "off"), (1, "Standby"), (2, "Active")] {
                                if ui.selectable_value(&mut self.car.cruise, v, t).clicked() {
                                    changed = true;
                                }
                            }
                        });
                        ui.horizontal(|ui| {
                            ui.label("set speed km/h (0 = none)");
                            if ui.add(egui::DragValue::new(&mut self.car.acc_set_kmh).range(0.0..=250.0).speed(1.0)).changed() {
                                changed = true;
                            }
                            ui.label("distance");
                            if ui.add(egui::Slider::new(&mut self.car.acc_gap, 1..=5)).changed() {
                                changed = true;
                            }
                        });
                        changed |= ui.checkbox(&mut self.car.acc_override, "driver override (active state)").changed();
                        changed |= ui.checkbox(&mut self.car.acc_collision, "Forward Alert collision warning (red page)").changed();
                        for (bit, t) in [(0u8, "Forward Alert malfunction"), (1, "Clean radar sensor"), (2, "Forward Alert malfunction (2)"), (3, "ACC malfunction"), (4, "ACC unavailable"), (5, "ACC radar aligning (OK popup)")] {
                            let mut on = self.car.acc_warn & (1 << bit) != 0;
                            if ui.checkbox(&mut on, t).changed() {
                                if on { self.car.acc_warn |= 1 << bit } else { self.car.acc_warn &= !(1 << bit) }
                                changed = true;
                            }
                        }
                    }
                });
                egui::CollapsingHeader::new("Alarm / park heater (Webasto)").show(ui, |ui| {
                    if ui.checkbox(&mut self.car.alarm_fitted, "alarm system fitted (as-built) - resets the emulator").on_hover_text("Patches the EEPROM image before boot (reset needed). Adds Settings -> Setup -> Alarm: Full guard / Reduced (radio buttons) and Ask on exit (check box, stored in the cluster's own EEPROM).").changed() {
                        changed = true;
                        let p = if self.eeprom_path.trim().is_empty() { None } else { Some(std::path::PathBuf::from(self.eeprom_path.trim())) };
                        let _ = self.tx.send(Cmd::Car(self.car.clone()));
                        let _ = self.tx.send(Cmd::Reset(p));
                    }
                    if self.car.alarm_fitted {
                        changed |= ui.checkbox(&mut self.car.alarm_reduced, "guard mode Reduced (interior scan off); off = Full guard").on_hover_text("RX 0x4E2 B6[4:2] bit 0. A mode picked in the cluster's menu is confirmed by the emulator (request seen in TX 0x067 B0 bit7 pulse, B0[6:5] = 1 Reduced / 2 Full) and this box follows it.").changed();
                        changed |= ui.checkbox(&mut self.car.alarm_triggered, "warning: Alarm triggered").on_hover_text("RX 0x110 B7[3:1] != 0 (msg 89 / 141)").changed();
                        changed |= ui.checkbox(&mut self.car.alarm_service, "warning: Alarm system service required").on_hover_text("RX 0x110 B7[7:4] != 0 (msg 90 / 142)").changed();
                    }
                    ui.separator();
                    if ui.checkbox(&mut self.car.heater_fitted, "park heater / Webasto fitted (as-built) - resets the emulator").on_hover_text("Patches the EEPROM image before boot (reset needed). Adds Settings -> Park heater (Time 1, Time 2, Once, Active now; only in power mode 6) and Setup -> Aux. heater. The timers and check marks are the cluster's own state; its requests go out in TX 0x230.").changed() {
                        changed = true;
                        let p = if self.eeprom_path.trim().is_empty() { None } else { Some(std::path::PathBuf::from(self.eeprom_path.trim())) };
                        let _ = self.tx.send(Cmd::Car(self.car.clone()));
                        let _ = self.tx.send(Cmd::Reset(p));
                    }
                    if self.car.heater_fitted {
                        changed |= ui.checkbox(&mut self.car.heater_on, "heater running (message \"Aux. Heater on\")").on_hover_text("RX 0x200 B1[6:4] != 0 (msg 278 / 279 / 450). The park heater functions need power mode 6 (RUN, engine not started): the Park heater menu entry is disabled in mode 7.").changed();
                        if ui.button("set power mode 6 (park heater menu usable)").clicked() {
                            self.car.power_mode = 6;
                            changed = true;
                        }
                    }
                });
                egui::CollapsingHeader::new("Engine status").default_open(true).show(ui, |ui| {
                    if ui.checkbox(&mut self.car.engine_fault, "engine fault: 'Engine malfunction' (RX 0x220 B2 bits 2-3 = 0)").on_hover_text("The engine status part of RX 0x220 is marked invalid; the cluster shows the Engine malfunction popup (message 115).").changed() {
                        changed = true;
                    }
                });
                egui::CollapsingHeader::new("Warnings / popups (CAN bits)").show(ui, |ui| {
                    for (n, (label, id, byte, bit)) in SIGNAL_BITS.iter().enumerate() {
                        if label.starts_with("lamp") {
                            continue;
                        }
                        let mut on = self.car.bits >> n & 1 != 0;
                        if ui.checkbox(&mut on, *label).on_hover_text(format!("RX 0x{id:03X} B{byte} bit{bit}")).changed() {
                            if on { self.car.bits |= 1 << n } else { self.car.bits &= !(1 << n) }
                            changed = true;
                        }
                    }
                });
                ui.horizontal_wrapped(|ui| {
                    ui.label("date/time (CAN 0x080):");
                    ui.add(egui::DragValue::new(&mut self.clock_y).range(2000..=2099));
                    ui.add(egui::DragValue::new(&mut self.clock_mo).range(1..=12).prefix("-"));
                    ui.add(egui::DragValue::new(&mut self.clock_d).range(1..=31).prefix("-"));
                    ui.add(egui::DragValue::new(&mut self.clock_h).range(0..=23).suffix(" h"));
                    ui.add(egui::DragValue::new(&mut self.clock_m).range(0..=59).suffix(" min"));
                    if ui.button("Set").clicked() {
                        let days = ipc::scenario::days_from_civil(self.clock_y as i64, self.clock_mo as u32, self.clock_d as u32);
                        self.car.clock = Some(days * 86400 + self.clock_h as i64 * 3600 + self.clock_m as i64 * 60);
                        self.car.clock_serial = self.car.clock_serial.wrapping_add(1);
                        changed = true;
                    }
                    if ui.button("PC time").on_hover_text("UTC from the PC clock + the offset on the right").clicked() {
                        let secs = std::time::SystemTime::now().duration_since(std::time::UNIX_EPOCH).map(|d| d.as_secs() as i64).unwrap_or(0) + self.tz_hours as i64 * 3600;
                        let (y, mo, d) = ipc::scenario::civil_from_days(secs.div_euclid(86400));
                        let sod = secs.rem_euclid(86400);
                        self.clock_y = y as i32;
                        self.clock_mo = mo as u8;
                        self.clock_d = d as u8;
                        self.clock_h = (sod / 3600) as u8;
                        self.clock_m = (sod % 3600 / 60) as u8;
                        self.car.clock = Some(secs);
                        self.car.clock_serial = self.car.clock_serial.wrapping_add(1);
                        changed = true;
                    }
                    ui.add(egui::DragValue::new(&mut self.tz_hours).range(-12..=14).prefix("UTC").suffix(" h"));
                    changed |= ui.checkbox(&mut self.car.clock_run, "running").changed();
                    if ui.checkbox(&mut self.clock_sent, "send").on_hover_text("off: no time frames -> the status bar shows --:-- after about 10 s").changed() {
                        self.car.clock = if self.clock_sent {
                            self.car.clock_serial = self.car.clock_serial.wrapping_add(1);
                            let days = ipc::scenario::days_from_civil(self.clock_y as i64, self.clock_mo as u32, self.clock_d as u32);
                            Some(days * 86400 + self.clock_h as i64 * 3600 + self.clock_m as i64 * 60)
                        } else {
                            None
                        };
                        changed = true;
                    }
                });
                if changed {
                    let _ = self.tx.send(Cmd::Car(self.car.clone()));
                }
                ui.horizontal(|ui| {
                    if ui.button("Ignition RUN preset").clicked() {
                        self.car.power_mode = 7;
                        self.car.rpm_raw = 800;
                        self.car.fuel_raw = 512;
                        self.car.coolant_c = 90;
                        self.car.ambient_c = Some(20.0);
                        self.car.battery_v = 13.8;
                        self.car.distance = true;
                        let _ = self.tx.send(Cmd::Car(self.car.clone()));
                    }
                    if ui.button("Off").clicked() {
                        self.car = CarState::default();
                        let _ = self.tx.send(Cmd::Car(self.car.clone()));
                    }
                });
                ui.separator();
                ui.heading("Steering wheel (keys: arrows + Enter)");
                let mut want: Option<WheelKey> = None;
                let kb = !ctx.egui_wants_keyboard_input();
                ui.vertical_centered(|ui| {
                    let size = egui::vec2(58.0, 30.0);
                    let mut pad = |ui: &mut egui::Ui, label: &str, key: WheelKey, shortcut: egui::Key| {
                        let r = ui.add_sized(size, egui::Button::new(label));
                        if r.is_pointer_button_down_on() || (kb && ctx.input(|i| i.key_down(shortcut))) {
                            want = Some(key);
                        }
                    };
                    pad(ui, "\u{25B2}", WheelKey::Up, egui::Key::ArrowUp);
                    ui.horizontal(|ui| {
                        ui.add_space((ui.available_width() - 3.0 * 62.0).max(0.0) / 2.0);
                        pad(ui, "\u{25C0}", WheelKey::Left, egui::Key::ArrowLeft);
                        pad(ui, "OK", WheelKey::Ok, egui::Key::Enter);
                        pad(ui, "\u{25B6}", WheelKey::Right, egui::Key::ArrowRight);
                    });
                    pad(ui, "\u{25BC}", WheelKey::Down, egui::Key::ArrowDown);
                });
                if want != self.key {
                    self.key = want;
                    let _ = self.tx.send(Cmd::Key(want));
                }
                ui.separator();
                ui.heading("Simulation");
                ui.horizontal(|ui| {
                    if ui.button(if self.paused { "Resume" } else { "Pause" }).clicked() {
                        self.paused = !self.paused;
                        let _ = self.tx.send(Cmd::Paused(self.paused));
                    }
                    egui::ComboBox::from_id_salt("speed").selected_text(SPEEDS[self.speed_idx].0).show_ui(ui, |ui| {
                        for (i, (n, v)) in SPEEDS.iter().enumerate() {
                            if ui.selectable_value(&mut self.speed_idx, i, *n).clicked() {
                                let _ = self.tx.send(Cmd::Speed(*v));
                            }
                        }
                    });
                });
                if ui.checkbox(&mut self.feeder, "keep supervised CAN frames alive (100 ms)").changed() {
                    let _ = self.tx.send(Cmd::Feeder(self.feeder));
                }
                ui.horizontal(|ui| {
                    if ui.button("Snapshot").clicked() {
                        let _ = self.tx.send(Cmd::Snapshot);
                    }
                    if ui.button("Restore").clicked() {
                        let _ = self.tx.send(Cmd::Restore);
                    }
                    if ui.button("Reset").clicked() {
                        let p = if self.eeprom_path.trim().is_empty() { None } else { Some(std::path::PathBuf::from(self.eeprom_path.trim())) };
                        let _ = self.tx.send(Cmd::Reset(p));
                    }
                });
                ui.horizontal(|ui| {
                    ui.label("EEPROM image:");
                    ui.text_edit_singleline(&mut self.eeprom_path).on_hover_text("empty / default = the firmware's factory EEPROM; gateway = factory image with the gateway enabled (bus A / MS-CAN); or a path to a 2048-byte EEPROM file; applied on Reset");
                });
                ui.add(egui::Slider::new(&mut self.scale, 1.0..=4.0).text("display scale"));
                ui.separator();
                ui.heading("Raw CAN frame");
                ui.horizontal(|ui| {
                    ui.radio_value(&mut self.can_bus, 1, "D");
                    ui.radio_value(&mut self.can_bus, 0, "A");
                    ui.add(egui::TextEdit::singleline(&mut self.can_id).desired_width(50.0));
                    ui.add(egui::TextEdit::singleline(&mut self.can_data).desired_width(150.0));
                    if ui.button("Send").clicked() {
                        if let (Ok(id), Some(data)) = (u32::from_str_radix(self.can_id.trim(), 16), parse_hex(&self.can_data)) {
                            let _ = self.tx.send(Cmd::CanSend { bus: if self.can_bus == 0 { b'A' } else { b'D' }, id, data });
                        }
                    }
                });
                ui.separator();
                ui.heading("CAN log (HS-CAN + MS-CAN)");
                ui.label("Replay a recorded drive: every frame is fed into the cluster at its recorded time (HS-CAN = bus D, MS-CAN = bus A). MS-CAN needs the gateway EEPROM image (bus A is only serviced with it).");
                ui.horizontal(|ui| {
                    ui.label("log file:");
                    ui.add(egui::TextEdit::singleline(&mut self.log_path).desired_width(190.0)).on_hover_text("candump -L / candump -t a, SavvyCAN CSV, Vector ASC or the logger text format (H: id bytes Timer: ms, UTF-8 or UTF-16). Timer format: H = MS-CAN, L = HS-CAN unless swap is set. Interface names containing ms = MS-CAN, hs = HS-CAN; otherwise the first interface (can0 / bus 0 / channel 1) = HS-CAN, the second = MS-CAN.");
                    if ui.button("Load").clicked() {
                        let _ = self.tx.send(Cmd::LogLoad { path: self.log_path.clone(), swap: self.log_swap });
                    }
                });
                ui.horizontal(|ui| {
                    ui.checkbox(&mut self.log_swap, "swap HS/MS").on_hover_text("inverts the numeric rule for logs whose interfaces are not named hs / ms (applies on Load)");
                    ui.checkbox(&mut self.log_loop, "loop");
                    ui.checkbox(&mut self.log_mute_radio, "pause built-in radio").on_hover_text("while the log plays, the built-in radio / multimedia emulation (answers to the cluster's list requests) is paused, the log supplies that traffic. Frames the log does not contain keep being fed from the vehicle state.");
                });
                ui.horizontal(|ui| {
                    if ui.add_enabled(st.log.loaded, egui::Button::new("Play")).clicked() {
                        let _ = self.tx.send(Cmd::LogPlay { looped: self.log_loop, mute_radio: self.log_mute_radio });
                    }
                    if ui.add_enabled(st.log.playing, egui::Button::new("Stop")).clicked() {
                        let _ = self.tx.send(Cmd::LogStop);
                    }
                    if st.log.loaded {
                        ui.monospace(format!("{} {:.1} / {:.1} s | injected {} rejected {}", if st.log.playing { "playing" } else { "idle" }, st.log.pos_s, st.log.dur_s, st.log.injected, st.log.rejected));
                    }
                });
                if st.log.loaded && st.log.playing && st.log.dur_s > 0.0 {
                    let mut pos = st.log.pos_s as f32;
                    let r = ui.add(egui::Slider::new(&mut pos, 0.0..=st.log.dur_s as f32).text("s"));
                    if r.drag_stopped() || (r.changed() && !r.dragged()) {
                        let _ = self.tx.send(Cmd::LogSeek(pos as f64));
                    }
                }
                if !st.log.desc.is_empty() {
                    ui.label(&st.log.desc);
                }
                ui.horizontal(|ui| {
                    ui.label("record to:");
                    ui.add(egui::TextEdit::singleline(&mut self.rec_path).desired_width(190.0));
                    ui.checkbox(&mut self.rec_tx, "cluster tx").on_hover_text("also record the frames the cluster transmits (written as interface hs_tx / ms_tx, not replayed)");
                });
                ui.horizontal(|ui| {
                    if st.log.recording {
                        if ui.button("Stop and save").clicked() {
                            let _ = self.tx.send(Cmd::RecStop { path: self.rec_path.clone(), include_tx: self.rec_tx });
                        }
                        ui.monospace(format!("recording: {} frames", st.log.rec_frames));
                    } else if ui.button("Record").clicked() {
                        let _ = self.tx.send(Cmd::RecStart);
                    }
                });
                ui.separator();
                ui.heading("Cluster transmit log");
                egui::ScrollArea::vertical().max_height(150.0).stick_to_bottom(true).show(ui, |ui| {
                    for l in &st.can_log {
                        ui.monospace(l);
                    }
                });
            });
        });
        egui::Panel::bottom("status").show(ui, |ui| {
            ui.horizontal(|ui| {
                ui.monospace(format!(
                    "emu {:9.1} ms | {:.0} M instr/s | CAN tx {} | state {:02X?} screen {:08X} | undefined-instr {}",
                    st.emu_ms, st.mips, st.can_tx_total, st.power_state, st.screen, st.undefined
                ));
                if !st.note.is_empty() {
                    ui.label(&st.note);
                }
            });
        });
        egui::CentralPanel::default().show(ui, |ui| {
            if let Some(t) = &self.tex {
                ui.add(egui::Image::new(t).fit_to_exact_size(egui::vec2(400.0 * self.scale, 240.0 * self.scale)));
            }
            ui.separator();
            ui.horizontal(|ui| {
                ui.add(egui::Slider::new(&mut self.full_scale, 500.0..=4095.0).text("dial full scale (counts, uncalibrated)"));
            });
            ui.horizontal(|ui| {
                App::dial(ui, "speed", st.gauges[0], self.full_scale, 150.0);
                App::dial(ui, "tach", st.gauges[1], self.full_scale, 150.0);
                App::dial(ui, "fuel", st.gauges[2], self.full_scale, 150.0);
                App::dial(ui, "coolant", st.gauges[3], self.full_scale, 150.0);
            });
            ui.label(format!("pointer driver state {} (9 = running) | backlight byte {}", st.driver_state, st.backlight));
            ui.label("telltales (index: on/off; 0-14 LEDs, 15-25 LCD icons):");
            ui.horizontal_wrapped(|ui| {
                for (i, v) in st.lamps.iter().enumerate() {
                    let col = if *v != 0 { egui::Color32::from_rgb(255, 170, 30) } else { egui::Color32::from_gray(60) };
                    ui.label(egui::RichText::new(format!(" {i:02} ")).background_color(col).color(egui::Color32::BLACK).monospace());
                }
            });
        });
    }
}

fn parse_hex(s: &str) -> Option<Vec<u8>> {
    let t: String = s.chars().filter(|c| !c.is_whitespace()).collect();
    if t.len() % 2 != 0 || t.len() > 16 {
        return None;
    }
    (0..t.len() / 2).map(|i| u8::from_str_radix(&t[2 * i..2 * i + 2], 16).ok()).collect()
}

fn main() -> eframe::Result<()> {
    let args: Vec<String> = std::env::args().collect();
    let dir = args.iter().position(|a| a == "--firmware").and_then(|i| args.get(i + 1)).map(std::path::PathBuf::from);
    let fw = match Firmware::locate(dir.as_deref()) {
        Ok(f) => f,
        Err(e) => {
            eprintln!("convers-emu: {e}");
            std::process::exit(2);
        }
    };
    let (tx, rx) = mpsc::channel();
    let shared = Arc::new(Shared { st: Mutex::new(Status::default()) });
    let options = eframe::NativeOptions { viewport: egui::ViewportBuilder::default().with_inner_size([1250.0, 760.0]).with_title("Convers+ IPC emulator (MAC7100 / ROM 11.22.01)"), ..Default::default() };
    let sh2 = shared.clone();
    eframe::run_native(
        "Convers+ IPC emulator",
        options,
        Box::new(move |cc| {
            let ctx = cc.egui_ctx.clone();
            let f2 = fw.clone();
            std::thread::spawn(move || emu_thread(f2, rx, sh2, ctx));
            Ok(Box::new(App::new(cc, tx, shared)))
        }),
    )
}
