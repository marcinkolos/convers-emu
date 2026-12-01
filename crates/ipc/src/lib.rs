//! Visteon IPC (MAC7100) system model: memory map, peripherals, CAN feeder, display read-out.
//!
//! Clocking: the CPU runs at fsys (48 MHz assumed: 8 MHz crystal x PLL 6); peripherals run at fIPS = fsys / 2.
//! Every bus access carries the exact CPU cycle count, so device events have cycle-accurate timing and
//! interrupts are sampled before every instruction.

pub mod canlog;
pub mod devices;
pub mod firmware;
pub mod radio;
const PHONE_STATES_VAL: [u8; 12] = [0, 6, 2, 3, 13, 1, 4, 5, 8, 9, 10, 12];
pub mod scenario;

use arm7::{Bus, Cpu, F_F, F_I, MODE_SVC};
use devices::*;
use std::path::Path;

pub const FSYS_HZ: u64 = 48_000_000;
pub const RESET_ENTRY: u32 = 0x5348;
pub const APP_VECTORS: u32 = 0x5304;

const FLASH_SIZE: usize = 0x10_0000;
const SRAM_SIZE: usize = 0x1_0000;
const CS1_SIZE: usize = 0x40_0000;
const CS0_SIZE: usize = 0x20_0000;

const SLOT_EIM: usize = 2;
const SLOT_INTC: usize = 18;
const SLOT_CRG: usize = 34;
const SLOT_PIT: usize = 35;
const SLOT_CAN_A: usize = 37;
const SLOT_CAN_D: usize = 40;
const SLOT_I2C: usize = 43;
const SLOT_DSPI: usize = 45;
const SLOT_ATD: usize = 56;

/// Tunable timing assumptions (not measured on hardware; documented in docs/RUST_CORE.md).
#[derive(Clone, Copy, Debug)]
pub struct Timing {
    pub flash_n: u32,
    pub flash_s: u32,
    pub ips_wait: u32,
}
impl Default for Timing {
    fn default() -> Self {
        Timing { flash_n: 1, flash_s: 0, ips_wait: 2 }
    }
}

const FRAME_PAGE: usize = 0x0020_0000;

#[derive(Clone)]
pub struct SysBus {
    pub flash: Vec<u8>,
    pub sram: Vec<u8>,
    pub cs1: Vec<u8>,
    pub cs0: Vec<u8>,
    pub crg: Crg,
    pub pit: Pit,
    pub intc: Intc,
    pub atd: Atd,
    pub can: [FlexCan; 2],
    pub dspi: Dspi,
    pub i2c: I2c,
    pub eim: Eim,
    pub banks: Vec<Option<Box<RegBank>>>,
    pub adc: [u16; 16],
    pub can_out: Vec<CanFrame>,
    pub fiq_line: bool,
    pub irq_line: bool,
    pub next_event: u64,
    pub timing: Timing,
    pub unmapped_reads: u64,
    pub unmapped_writes: u64,
    pub flash_writes: u64,
    pub unmapped_log: Vec<(u32, bool)>,
    /// diagnostic: accesses to the display-controller registers 0x20000000..0xA3: (cycle, offset, is_write, value, size)
    pub disp_reg_log: Vec<(u64, u32, bool, u32, usize)>,
    pub disp_reg_log_on: bool,
    /// diagnostic: time (fIPS cycles) of the last write into the VRAM pages and the number of VRAM writes
    pub last_vram_write: u64,
    pub vram_writes: u64,
    /// diagnostic: CS1 write counts by region: [regs<0xA4, 0xA4..0x200000, page0, page1, page2, beyond page2]
    pub cs1_region_writes: [u64; 6],
}

impl SysBus {
    fn new(eeprom: Vec<u8>) -> Self {
        let mut can_d = FlexCan::new(b'D', [33, 34, 35]);
        let can_a = FlexCan::new(b'A', [24, 25, 26]);
        can_d.running = false;
        SysBus {
            flash: vec![0xEF; FLASH_SIZE],
            sram: vec![0; SRAM_SIZE],
            cs1: vec![0; CS1_SIZE],
            cs0: vec![0xEF; CS0_SIZE],
            crg: Crg::new(),
            pit: Pit::new(),
            intc: Intc::new(),
            atd: Atd::new(),
            can: [can_a, can_d],
            dspi: Dspi::new(),
            i2c: I2c::new(eeprom),
            eim: Eim::new(),
            banks: (0..1024).map(|_| None).collect(),
            adc: [512; 16],
            can_out: Vec::new(),
            fiq_line: false,
            irq_line: false,
            next_event: u64::MAX,
            timing: Timing::default(),
            unmapped_reads: 0,
            unmapped_writes: 0,
            flash_writes: 0,
            unmapped_log: Vec::new(),
            disp_reg_log: Vec::new(),
            disp_reg_log_on: false,
            last_vram_write: 0,
            vram_writes: 0,
            cs1_region_writes: [0; 6],
        }
    }

    /// Recompute interrupt lines and the time of the next autonomous device event. `now` is in fIPS cycles.
    pub fn update_irq(&mut self, now: u64) {
        let mut ipr = 0u64;
        ipr |= self.crg.irq(now);
        ipr |= self.pit.irq(now);
        ipr |= self.atd.irq(now, &self.adc);
        let mut out = std::mem::take(&mut self.can_out);
        ipr |= self.can[0].irq(now, &mut out);
        ipr |= self.can[1].irq(now, &mut out);
        self.can_out = out;
        ipr |= self.i2c.irq(now);
        ipr |= self.dspi.irq();
        self.intc.ipr = ipr;
        self.fiq_line = self.intc.fiq_pending();
        self.irq_line = self.intc.irq_pending();
        let mut ne = u64::MAX;
        for e in [self.crg.next_event(), self.pit.next_event(now), self.atd.next_event(), self.can[0].next_event(), self.can[1].next_event(), self.i2c.next_event()].into_iter().flatten() {
            ne = ne.min(e);
        }
        self.next_event = ne;
    }

    #[inline]
    fn models_irq(slot: usize) -> bool {
        matches!(slot, SLOT_INTC | SLOT_CRG | SLOT_PIT | SLOT_ATD | SLOT_CAN_A | SLOT_CAN_D | SLOT_I2C | SLOT_DSPI)
    }

    #[inline]
    fn periph_read(&mut self, addr: u32, size: usize, now: u64) -> u32 {
        let off = (addr - 0xFC00_0000) as usize;
        let slot = off >> 14;
        let o = off & 0x3FFF;
        let v = match slot {
            SLOT_INTC => self.intc.read(o, size),
            SLOT_CRG => self.crg.read(o, size, now),
            SLOT_PIT => self.pit.read(o, size, now),
            SLOT_ATD => self.atd.read(o, size, now, &self.adc),
            SLOT_CAN_A => {
                let mut out = std::mem::take(&mut self.can_out);
                let v = self.can[0].read(o, size, now, &mut out);
                self.can_out = out;
                v
            }
            SLOT_CAN_D => {
                let mut out = std::mem::take(&mut self.can_out);
                let v = self.can[1].read(o, size, now, &mut out);
                self.can_out = out;
                v
            }
            SLOT_I2C => self.i2c.read(o, size, now),
            SLOT_DSPI => self.dspi.read(o, size),
            SLOT_EIM => self.eim.read(o, size),
            _ => {
                if slot >= 1024 {
                    return 0;
                }
                self.banks[slot].get_or_insert_with(|| Box::new(RegBank::new())).read(o, size)
            }
        };
        if Self::models_irq(slot) {
            self.update_irq(now);
        }
        v
    }

    #[inline]
    fn periph_write(&mut self, addr: u32, size: usize, val: u32, now: u64) {
        let off = (addr - 0xFC00_0000) as usize;
        let slot = off >> 14;
        let o = off & 0x3FFF;
        match slot {
            SLOT_INTC => self.intc.write(o, size, val),
            SLOT_CRG => self.crg.write(o, size, val, now),
            SLOT_PIT => self.pit.write(o, size, val, now),
            SLOT_ATD => {
                let adc = self.adc;
                self.atd.write(o, size, val, now, &adc)
            }
            SLOT_CAN_A => {
                let mut out = std::mem::take(&mut self.can_out);
                self.can[0].write(o, size, val, now, &mut out);
                self.can_out = out;
            }
            SLOT_CAN_D => {
                let mut out = std::mem::take(&mut self.can_out);
                self.can[1].write(o, size, val, now, &mut out);
                self.can_out = out;
            }
            SLOT_I2C => self.i2c.write(o, size, val, now),
            SLOT_DSPI => self.dspi.write(o, size, val, now),
            SLOT_EIM => self.eim.write(o, size, val),
            _ => {
                if slot < 1024 {
                    self.banks[slot].get_or_insert_with(|| Box::new(RegBank::new())).write(o, size, val)
                }
            }
        }
        if Self::models_irq(slot) {
            self.update_irq(now);
        }
    }

    fn read_region(&mut self, addr: u32, size: usize, now: u64) -> u32 {
        let a = addr as usize;
        match addr >> 28 {
            0 if a < FLASH_SIZE => bytes_be(&self.flash, a, size),
            2 if a - 0x2000_0000 < CS1_SIZE => {
                if self.disp_reg_log_on && a - 0x2000_0000 < 0xA4 && self.disp_reg_log.len() < 200_000 {
                    let v = bytes_be(&self.cs1, a - 0x2000_0000, size);
                    self.disp_reg_log.push((now, (a - 0x2000_0000) as u32, false, v, size));
                }
                bytes_be(&self.cs1, a - 0x2000_0000, size)
            }
            3 if a - 0x3000_0000 < CS0_SIZE => bytes_be(&self.cs0, a - 0x3000_0000, size),
            4 if a - 0x4000_0000 < SRAM_SIZE => bytes_be(&self.sram, a - 0x4000_0000, size),
            0xF if addr >= 0xFC00_0000 && addr < 0xFD00_0000 => self.periph_read(addr, size, now),
            _ => {
                self.unmapped_reads += 1;
                if self.unmapped_log.len() < 64 {
                    self.unmapped_log.push((addr, false));
                }
                0
            }
        }
    }

    fn write_region(&mut self, addr: u32, size: usize, val: u32, now: u64) {
        let a = addr as usize;
        match addr >> 28 {
            0 if a < FLASH_SIZE => self.flash_writes += 1,
            2 if a - 0x2000_0000 < CS1_SIZE => {
                let off = a - 0x2000_0000;
                if self.disp_reg_log_on && off < 0xA4 && self.disp_reg_log.len() < 200_000 {
                    self.disp_reg_log.push((now, off as u32, true, val, size));
                }
                {
                    let r = if off < 0xA4 { 0 } else if off < 0x20_0000 { 1 } else if off < 0x21_7700 { 2 } else if off < 0x22_EE00 { 3 } else if off < 0x24_6500 { 4 } else { 5 };
                    self.cs1_region_writes[r] += 1;
                }
                if off >= 0x20_0000 {
                    self.last_vram_write = now;
                    self.vram_writes += 1;
                }
                put_be(&mut self.cs1, off, size, val);
            }
            3 if a - 0x3000_0000 < CS0_SIZE => self.flash_writes += 1,
            4 if a - 0x4000_0000 < SRAM_SIZE => put_be(&mut self.sram, a - 0x4000_0000, size, val),
            0xF if addr >= 0xFC00_0000 && addr < 0xFD00_0000 => self.periph_write(addr, size, val, now),
            _ => {
                self.unmapped_writes += 1;
                if self.unmapped_log.len() < 64 {
                    self.unmapped_log.push((addr, true));
                }
            }
        }
    }
}

#[inline]
fn bytes_be(b: &[u8], off: usize, size: usize) -> u32 {
    match size {
        1 => b[off] as u32,
        2 => u16::from_be_bytes([b[off], b[off + 1]]) as u32,
        _ => u32::from_be_bytes([b[off], b[off + 1], b[off + 2], b[off + 3]]),
    }
}
#[inline]
fn put_be(b: &mut [u8], off: usize, size: usize, v: u32) {
    match size {
        1 => b[off] = v as u8,
        2 => b[off..off + 2].copy_from_slice(&(v as u16).to_be_bytes()),
        _ => b[off..off + 4].copy_from_slice(&v.to_be_bytes()),
    }
}

impl Bus for SysBus {
    #[inline]
    fn read8(&mut self, a: u32, now: u64) -> u32 {
        self.read_region(a, 1, now >> 1)
    }
    #[inline]
    fn read16(&mut self, a: u32, now: u64) -> u32 {
        self.read_region(a, 2, now >> 1)
    }
    #[inline]
    fn read32(&mut self, a: u32, now: u64) -> u32 {
        self.read_region(a, 4, now >> 1)
    }
    #[inline]
    fn write8(&mut self, a: u32, v: u32, now: u64) {
        self.write_region(a, 1, v, now >> 1)
    }
    #[inline]
    fn write16(&mut self, a: u32, v: u32, now: u64) {
        self.write_region(a, 2, v, now >> 1)
    }
    #[inline]
    fn write32(&mut self, a: u32, v: u32, now: u64) {
        self.write_region(a, 4, v, now >> 1)
    }
    #[inline]
    fn waits(&self, addr: u32, size: u8, seq: bool) -> u32 {
        match addr >> 28 {
            0 => {
                if seq {
                    self.timing.flash_s
                } else {
                    self.timing.flash_n
                }
            }
            2 | 3 => self.eim.waits(addr, size),
            0xF => self.timing.ips_wait,
            _ => 0,
        }
    }
    #[inline]
    fn irq(&self) -> bool {
        self.irq_line
    }
    #[inline]
    fn fiq(&self) -> bool {
        self.fiq_line
    }
}

/// Complete emulated cluster: CPU + bus + CAN feeder.
#[derive(Clone)]
pub struct System {
    pub cpu: Cpu,
    pub bus: SysBus,
    pub feeder: scenario::Feeder,
    /// original code bytes saved while the 'full multimedia menu' patch is active
    media_patch: Option<Vec<(usize, [u8; 4])>>,
    /// emulated radio (bus A): state + ISO-TP sender
    pub radio: radio::RadioState,
    pub radio_link: radio::RadioLink,
    radio_gui_band: u8,
    radio_gui_preset: u8,
    /// band / cursor of the station list while it is on screen (sampled; the cluster rewrites them when the station page opens)
    list_seen: Option<(u8, usize)>,
    ipod_page_seen: bool,
    phone_seq_ms: f64,
    nav_guid_ms: f64,
    nav_gui_last: bool,
    voice_sent: Option<(String, String)>,
    voice_ms: f64,
    usb_info_sent: bool,
    phone_flags_sent: Option<bool>,
    asbuilt_saved: Vec<(usize, u8)>,
    asbuilt_applied: (bool, bool, bool, bool, bool, bool),
    cd_bits: (u8, u8),
    last_key_ms: f64,
    /// CAN log replay (HS-CAN + MS-CAN) and whether the built-in radio / multimedia emulation is paused while it plays
    pub replay: Option<canlog::Replay>,
    pub replay_mute_radio: bool,
    /// alarm mode requested from the menu (cluster TX 0x067 B0[6:5]): Some(true) = Reduced, Some(false) = Full guard; the GUI takes it and updates the vehicle state
    pub alarm_request: Option<bool>,
    alarm_067: u8,
}

impl System {
    pub fn new(main: &[u8], flash: &[u8], eeprom: Vec<u8>) -> Self {
        let mut bus = SysBus::new(eeprom);
        bus.flash[0x5000..0x5000 + main.len()].copy_from_slice(main);
        bus.cs0[..flash.len().min(CS0_SIZE)].copy_from_slice(&flash[..flash.len().min(CS0_SIZE)]);
        // bootloader stand-in: vector i -> branch to the application's table entry
        for i in 0..8u32 {
            let a = 4 * i;
            let tgt = APP_VECTORS + 4 * i;
            let off = ((tgt - (a + 8)) >> 2) & 0x00FF_FFFF;
            bus.flash[a as usize..a as usize + 4].copy_from_slice(&(0xEA00_0000u32 | off).to_be_bytes());
        }
        let mut cpu = Cpu::new();
        cpu.cpsr = MODE_SVC | F_I | F_F;
        cpu.pc = RESET_ENTRY;
        let feeder = scenario::Feeder::new();
        let mut s = System { cpu, bus, feeder, media_patch: None, radio: radio::RadioState::default(), radio_link: radio::RadioLink::default(), radio_gui_band: 0, radio_gui_preset: 0, list_seen: None, ipod_page_seen: false, phone_seq_ms: -1.0, nav_guid_ms: -1e9, nav_gui_last: false, voice_sent: None, voice_ms: -1e9, usb_info_sent: false, phone_flags_sent: None, asbuilt_saved: vec![], asbuilt_applied: (false, false, false, false, false, false), cd_bits: (0, 0), last_key_ms: -1e9, replay: None, replay_mute_radio: true, alarm_request: None, alarm_067: 0 };
        s.bus.update_irq(0);
        s
    }

    /// Boot image from a firmware set. `eeprom`: None / "default" / "gateway" (built from the firmware) or a path to a 2048-byte EEPROM image.
    pub fn from_firmware(fw: &firmware::Firmware, eeprom: Option<&Path>) -> std::io::Result<Self> {
        let ee = fw.eeprom(eeprom)?;
        let mut sys = System::new(&fw.main, &fw.flash, ee);
        sys.set_wheel_key(None); // keys released: ladder idle, PE4/PE8 pulled high
        Ok(sys)
    }

    /// Current time in fIPS cycles.
    #[inline]
    pub fn now_ips(&self) -> u64 {
        self.cpu.cycles >> 1
    }
    pub fn now_ms(&self) -> f64 {
        self.cpu.cycles as f64 * 1000.0 / FSYS_HZ as f64
    }

    /// time (fIPS cycles) of the next device / CAN event
    fn next_event_ips(&self) -> u64 {
        let r = self.replay.as_ref().map_or(u64::MAX, |r| r.next_due());
        self.bus.next_event.min(self.feeder.next_due()).min(r)
    }
    fn inject_can(&mut self, now: u64) {
        self.feeder.inject_due(now, &mut self.bus);
        if let Some(r) = self.replay.as_mut() {
            r.inject_due(now, &mut self.bus);
            if r.done {
                self.feeder.muted.clear();
            }
        }
    }

    /// Run until the CPU cycle counter reaches `target`.
    pub fn run_until(&mut self, target: u64) {
        while self.cpu.cycles < target {
            let ev = self.next_event_ips().saturating_mul(2);
            if self.cpu.cycles >= ev {
                let now = self.cpu.cycles >> 1;
                self.inject_can(now);
                self.bus.update_irq(now);
                if self.bus.next_event <= now {
                    self.bus.next_event = now + 1; // never spin on an event that stays in the past
                }
            }
            let ev = self.next_event_ips().saturating_mul(2);
            let stop = ev.min(target);
            // instructions are atomic, so a slice may overshoot by one instruction
            while self.cpu.cycles < stop {
                self.cpu.step(&mut self.bus);
            }
        }
    }
    /// Execute exactly one instruction (servicing due device events first). Used by tracing tools.
    pub fn step_one(&mut self) {
        let ev = self.next_event_ips().saturating_mul(2);
        if self.cpu.cycles >= ev {
            let now = self.cpu.cycles >> 1;
            self.inject_can(now);
            self.bus.update_irq(now);
            if self.bus.next_event <= now {
                self.bus.next_event = now + 1;
            }
        }
        self.cpu.step(&mut self.bus);
    }

    /// Apply the vehicle state: CAN payloads (feeder) + battery sense ADC.
    /// As-built options that need an EEPROM change before boot (the cluster restores its RAM shadow of the EEPROM, so the change only takes effect after a reset):
    /// * tyre pressure monitor: EE 0x162 = 3 (FUN_0002FF16), EE 0x137 b1, EE 0x138 = 0xFF (warning enables: b0/b1 FL/FR severe, b2/b3/b4 RR/FL/FR soft, b5..b7 system),
    ///   EE 0x139 b3..5 (RR severe, RL severe, RL soft), EE 0x126 b1 (Check Tyre Pressures)
    /// * speed limiter page: EE 0x169 = 2 (FUN_0003000C), EE 0x131 b1
    /// * cruise control pages: EE 0x154 = 2, EE 0x131 b2; adaptive cruise (ACC) pages: EE 0x154 = 3
    /// * alarm menu: EE 0x150 = 2, EE 0x15A = 2; park heater (Webasto): EE 0x153 = 3
    /// The original bytes are restored when an option is switched off.
    pub fn set_asbuilt(&mut self, tpms: bool, limiter: bool, cruise: bool, acc: bool, alarm: bool, heater: bool) {
        if (tpms, limiter, cruise, acc, alarm, heater) == self.asbuilt_applied {
            return;
        }
        let saved = std::mem::take(&mut self.asbuilt_saved);
        for (a, v) in saved.into_iter().rev() {
            self.bus.i2c.eeprom[a] = v;
            self.poke(0x4000_0024 + a as u32, 1, v as u32);
        }
        let mut patches: Vec<(usize, u8, u8)> = vec![]; // (EE address, bits to set, value mask: 0xFF = replace)
        if tpms {
            patches.extend([(0x162, 3, 0xFF), (0x137, 0x02, 0), (0x138, 0xFF, 0xFF), (0x139, 0x38, 0), (0x126, 0x02, 0)]);
        }
        if limiter {
            patches.extend([(0x169, 2, 0xFF), (0x131, 0x02, 0)]);
        }
        if cruise {
            patches.extend([(0x154, 2, 0xFF), (0x131, 0x04, 0)]);
        }
        if acc {
            // adaptive cruise: EE 0x154 = 3 (FUN_0002FE6A) replaces the plain cruise control value
            patches.extend([(0x154, 3, 0xFF), (0x131, 0x04, 0)]);
        }
        if alarm {
            // alarm menu: EE 0x150 in {2,3,4} and EE 0x15A = 2 (FUN_0002FCF0), EE 0x136 b0
            patches.extend([(0x150, 2, 0xFF), (0x15A, 2, 0xFF), (0x136, 0x01, 0)]);
        }
        if heater {
            // park heater: EE 0x153 = 3 (FUN_0002FE32), EE 0x135 b3
            patches.extend([(0x153, 3, 0xFF), (0x135, 0x08, 0)]);
        }
        for (a, v, replace) in patches {
            let old = self.bus.i2c.eeprom[a];
            self.asbuilt_saved.push((a, old));
            let new = if replace == 0xFF { v } else { old | v };
            self.bus.i2c.eeprom[a] = new;
            self.poke(0x4000_0024 + a as u32, 1, new as u32);
        }
        self.asbuilt_applied = (tpms, limiter, cruise, acc, alarm, heater);
    }

    pub fn apply_car(&mut self, car: &scenario::CarState) {
        self.set_asbuilt(car.tpms, car.speed_limiter_fitted, car.cruise_fitted, car.acc_fitted, car.alarm_fitted, car.heater_fitted);
        car.push(&mut self.feeder);
        // radio: the cluster's list requests switch the band, so the GUI band only takes effect when the GUI changed it
        let band = self.radio.band;
        let preset = self.radio.preset;
        let playing = self.radio.cd.playing;
        let old_ipod = (self.radio.aux, self.radio.ipod_state + self.radio.usb_state, self.radio.ipod_track, self.radio.cd.title.clone(), self.radio.cd.artist.clone(), self.radio.cd.album.clone());
        let old = (self.radio.cd.title.clone(), self.radio.cd.artist.clone(), self.radio.cd.album.clone(), self.radio.cd.mp3, self.radio.cd.tracks.clone());
        let nav_chosen = self.radio.nav.chosen;
        let nav_guid = self.radio.nav.guidance;
        self.radio = car.radio.clone();
        self.radio.nav.chosen = nav_chosen;
        // guidance started / cancelled from the cluster's menu survives until the GUI value is edited
        if car.radio.nav.guidance == self.nav_gui_last {
            self.radio.nav.guidance = nav_guid;
        }
        self.nav_gui_last = car.radio.nav.guidance;
        self.radio.cd.playing = if car.radio.cd_source { playing } else { None };
        {
            let r = &self.radio;
            let new_ipod = (r.aux, r.ipod_state + r.usb_state, r.ipod_track, r.cd.title.clone(), r.cd.artist.clone(), r.cd.album.clone());
            if r.enabled && (r.aux == 2 || r.aux == 5) && r.ipod_state == 0 && r.usb_state == 0 && r.ipod_track > 0 && new_ipod != old_ipod {
                let msgs = r.ipod_messages();
                self.radio_link.queue_messages_on((0x2B7, 0x2BF), msgs);
            }
        }
        if let Some(t) = self.radio.cd.playing {
            let c = &self.radio.cd;
            if old != (c.title.clone(), c.artist.clone(), c.album.clone(), c.mp3, c.tracks.clone()) {
                // the GUI edited the metadata while a track is shown: send the texts again
                let msgs = c.playing_messages(t);
                self.radio_link.queue_messages(msgs);
            }
        }
        // same for the tuned preset: the cluster's station selection survives until the GUI value is edited
        if car.radio.preset != self.radio_gui_preset {
            self.radio_gui_preset = car.radio.preset;
        } else {
            self.radio.preset = preset;
        }
        if car.radio.band != self.radio_gui_band {
            self.radio_gui_band = car.radio.band;
        } else {
            self.radio.band = band;
        }
        self.cd_bits = car.cd_bits();
        self.radio.push(&mut self.feeder, self.cd_bits.0, self.cd_bits.1);
        self.feeder.clock_on = car.clock.is_some();
        self.feeder.clock_run = car.clock_run;
        if let Some(t) = car.clock {
            if self.feeder.clock_serial != car.clock_serial {
                self.feeder.clock_serial = car.clock_serial;
                self.feeder.clock_base = t;
                self.feeder.clock_base_ips = self.now_ips();
            }
        }
        self.set_full_media_menu(car.full_media);
        self.bus.adc[scenario::ADC_BATTERY] = car.battery_raw();
    }

    /// Set the status-bar clock by writing the firmware's software-RTC fields (minute 0x40008E11, hour 0x40008E12).
    /// This is the display clock only (the cluster keeps its own persisted time base in NVM; see docs/NVM_MAP.md).
    pub fn set_clock(&mut self, hour: u8, minute: u8) {
        self.poke(0x4000_8E11, 1, minute as u32 % 60);
        self.poke(0x4000_8E12, 1, hour as u32 % 24);
    }

    /// Force every multimedia menu entry visible and enabled (CD, CD Changer, Navigation, SD card, Radio, Auxiliary input, Phone and the four
    /// Auxiliary sub-items iPod, USB, BT Audio, Line In) by patching the firmware's visibility / disabled predicate functions to constant results
    /// (`movs r0,#1 ; bx lr` / `movs r0,#0 ; bx lr`).  The real conditions (unit handshakes over bus A) are only partly decoded, see docs/CAN_SIGNALS.md.
    pub fn set_full_media_menu(&mut self, on: bool) {
        if on == self.media_patch.is_some() {
            return;
        }
        if !on {
            if let Some(saved) = self.media_patch.take() {
                for (a, o) in saved {
                    self.bus.flash[a..a + 4].copy_from_slice(&o);
                }
            }
            return;
        }
        // (menu object, first item that is left alone): main list + its icon column (items 7.. = Trip computer, Settings, duplicate Aux are
        // already correct), Navigation sub menu, Auxiliary sub menu
        let menus: [(usize, usize); 4] = [(0x7B9FC, 7), (0x7C048, 7), (0x7BDC8, 99), (0xC0FDC, 99)];
        let mut saved: Vec<(usize, [u8; 4])> = vec![];
        for (m, skip_from) in menus {
            let n = u16::from_be_bytes([self.bus.flash[m + 8], self.bus.flash[m + 9]]) as usize;
            for i in 0..n.min(skip_from) {
                let it = m + 0x48 + i * 0x48;
                for (field, one) in [(0x30usize, true), (0x34, false)] {
                    let ptr = u32::from_be_bytes([self.bus.flash[it + field], self.bus.flash[it + field + 1], self.bus.flash[it + field + 2], self.bus.flash[it + field + 3]]);
                    let a = (ptr & !1) as usize;
                    if a < 0x5000 || a + 4 > 0x10_0000 {
                        continue;
                    }
                    let mut o = [0u8; 4];
                    o.copy_from_slice(&self.bus.flash[a..a + 4]);
                    saved.push((a, o));
                    self.bus.flash[a..a + 4].copy_from_slice(&[0x20, if one { 1 } else { 0 }, 0x47, 0x70]);
                }
            }
        }
        self.media_patch = Some(saved);
    }

    /// Press (Some) or release (None) a steering-wheel key. Up/Down/Left/Right drive the ladder on ADC7 (idle 512 = no key; ADC6 stays at its
    /// 512 reference), OK pulls PE8 low (idle: PE4 and PE8 high).
    pub fn set_wheel_key(&mut self, key: Option<scenario::WheelKey>) {
        use scenario::WheelKey::*;
        if key.is_some() {
            self.last_key_ms = self.now_ms();
        }
        self.bus.adc[7] = match key {
            Some(Up) => 96,
            Some(Down) => 180,
            Some(Left) => 276,
            Some(Right) => 376,
            _ => 512,
        };
        self.set_port_e(if key == Some(Ok) { 0x0010 } else { 0x0110 });
    }

    /// Set the level of the digital input pins PE0..PE15 (PIM PORTIR_E, 0xFC0E8126): bit n = PEn high.  Unwired inputs default to 0.
    pub fn set_port_e(&mut self, bits: u16) {
        use arm7::Bus;
        let now = self.cpu.cycles;
        self.bus.write16(0xFC0E_8126, bits as u32, now);
    }

    /// Start replaying a CAN log (HS-CAN + MS-CAN frames at their recorded times). The frames of the log replace the built-in feeder for the same
    /// (bus, id); everything else the log does not contain keeps being fed from the vehicle state.
    pub fn replay_start(&mut self, log: std::sync::Arc<canlog::CanLog>, looped: bool, mute_radio: bool) {
        self.feeder.muted = log.rx_ids();
        self.replay_mute_radio = mute_radio;
        self.replay = Some(canlog::Replay::start(log, self.now_ips(), looped));
        let now = self.now_ips();
        self.bus.update_irq(now);
    }
    pub fn replay_stop(&mut self) {
        self.replay = None;
        self.feeder.muted.clear();
    }
    /// jump to `us` microseconds from the start of the log (catching up the latest value of every frame before it)
    pub fn replay_seek(&mut self, us: u64) {
        let now = self.now_ips();
        if let Some(r) = self.replay.as_mut() {
            r.seek(us, now, &mut self.bus);
            self.feeder.muted = r.log.rx_ids();
            self.bus.update_irq(now);
        }
    }
    /// start / stop recording every frame on both buses (frames received by the cluster and frames it transmits)
    pub fn record_start(&mut self) {
        for c in self.bus.can.iter_mut() {
            c.tap.clear();
            c.tap_on = true;
        }
    }
    pub fn recording(&self) -> bool {
        self.bus.can[0].tap_on
    }
    pub fn record_count(&self) -> usize {
        self.bus.can[0].tap.len() + self.bus.can[1].tap.len()
    }
    pub fn record_stop(&mut self) -> canlog::CanLog {
        let mut taps = Vec::new();
        for c in self.bus.can.iter_mut() {
            c.tap_on = false;
            taps.append(&mut c.tap);
        }
        canlog::CanLog::from_taps(taps)
    }

    /// Watch the cluster's alarm mode request (TX 0x067: B0 bit7 = request pulse, B0[6:5] settles to 1 = Reduced, 2 = Full guard) so the vehicle state can follow it like a body module would.
    fn service_alarm(&mut self) {
        for f in self.bus.can_out.iter().filter(|f| f.bus == b'D' && f.id == 0x067) {
            if f.data[0] & 0x80 != 0 {
                continue; // request pulse in progress
            }
            let v = (f.data[0] >> 5) & 3;
            if v == 1 || v == 2 {
                if (self.alarm_067 == 1 || self.alarm_067 == 2) && v != self.alarm_067 {
                    self.alarm_request = Some(v == 1);
                }
                self.alarm_067 = v;
            }
        }
    }

    pub fn run_ms(&mut self, ms: f64) {
        let target = self.cpu.cycles + (ms * FSYS_HZ as f64 / 1000.0) as u64;
        let chunk = (2.0 * FSYS_HZ as f64 / 1000.0) as u64;
        while self.cpu.cycles < target {
            let t = (self.cpu.cycles + chunk).min(target);
            self.run_until(t);
            self.service_alarm();
            self.service_radio();
        }
    }

    /// React to the cluster's transmissions on bus A: answer station-list requests with ISO-TP messages (see radio.rs).
    pub fn list_seen_dbg(&self) -> Option<(u8, usize)> {
        self.list_seen
    }

    pub fn service_radio(&mut self) {
        if self.replay_mute_radio && self.replay.as_ref().map_or(false, |r| !r.done) {
            return; // a recorded drive supplies the radio / multimedia traffic
        }
        if !self.radio.enabled && !self.radio.nav.enabled && !self.radio.nav.guidance && self.radio_link.requests == 0 {
            return;
        }
        if self.peek(0x4000_7DD4 + 0x28 * 3 + 0x1E, 2) == 28 {
            // radio station list on screen: band from 0x4000197F (1 FM2, 2 FM3, 3 FM-AST, 5 FM1, 6 MW, 7 LW), cursor (1-based) from 0x40009A53
            let band = match self.peek(0x4000_197F, 1) { 5 => 1, 1 => 2, 2 => 3, 3 => 4, 7 => 5, 6 => 6, _ => 0 };
            if band != 0 {
                self.list_seen = Some((band, self.peek(0x4000_9A53, 1) as usize));
            }
        }
        {
            // iPod playing page (msg 910) just opened: its texts are cleared by the cluster after about a second, so send them now
            let page = if self.radio.aux == 5 { 812 } else { 910 };
            let on = self.radio.enabled && (self.radio.aux == 2 || self.radio.aux == 5) && self.radio.ipod_state == 0 && self.radio.usb_state == 0 && self.radio.ipod_track > 0 && self.peek(0x4000_7DD4 + 0x28 * 3 + 0x1E, 2) == page;
            if on && !self.ipod_page_seen {
                let msgs = self.radio.ipod_messages();
                self.radio_link.queue_messages_on((0x2B7, 0x2BF), msgs);
            }
            self.ipod_page_seen = on;
        }
        {
            // phone: only an incoming call opens the Phone page; other states are shown after it (1.5 s later)
            let now = self.now_ms();
            let r = &mut self.radio;
            let mut changed = false;
            if r.enabled && r.phone {
                let target = PHONE_STATES_VAL[(r.phone_state as usize).min(PHONE_STATES_VAL.len() - 1)];
                if r.phone_out != target {
                    if target == 0 || target == 6 || r.phone_out != 0 {
                        if !(r.phone_out == 6 && target != 0 && target != 6 && self.phone_seq_ms >= 0.0 && now - self.phone_seq_ms < 1500.0) {
                            r.phone_out = target;
                            self.phone_seq_ms = -1.0;
                            changed = true;
                        }
                    } else {
                        r.phone_out = 6;
                        self.phone_seq_ms = now;
                        changed = true;
                    }
                }
            } else if r.phone_out != 0 {
                r.phone_out = 0;
                self.phone_seq_ms = -1.0;
            }
            if changed {
                let (b0, b1) = self.cd_bits;
                self.radio.push(&mut self.feeder, b0, b1);
            }
        }
        let now_ms = self.now_ms();
        if self.radio.nav.guidance && now_ms - self.nav_guid_ms >= 1000.0 {
            // navigation guidance: the 0x22 message every second
            self.nav_guid_ms = now_ms;
            let m = self.radio.nav.guidance_message();
            self.radio_link.enqueue_on((0x4C0, 0x4C8), m);
        }
        if self.phone_flags_sent != Some(self.radio.phone_lists) && now_ms > 3000.0 {
            // phone unit present: ISO-TP 0x13 flags (0x0F) unlock the Phone menu items (phone book, call lists)
            self.phone_flags_sent = Some(self.radio.phone_lists);
            self.radio_link.enqueue_on((0x2B6, 0x2BE), vec![0x13, if self.radio.phone_lists { 0x0F } else { 0x00 }]);
        }
        if self.radio.enabled && self.radio.aux == 5 {
            // USB: library sizes of the browse levels (ISO-TP 0x3E) once the source is active
            if !self.usb_info_sent && now_ms > 3000.0 {
                self.usb_info_sent = true;
                let m = self.radio.usb_info_message();
                self.radio_link.enqueue_on((0x2B7, 0x2BF), m);
            }
        } else {
            self.usb_info_sent = false;
        }
        if self.radio.enabled && self.radio.aux == 4 && !self.radio.phone_name.trim().is_empty() {
            // Voice control page: contact name / number (stay in the cluster's memory until the call ends)
            let cur = (self.radio.phone_name.clone(), self.radio.phone_number.clone());
            // the plain page (msg 373) only switches to the one with the name box when the texts arrive while it is open: repeat every 2 s until it does
            let plain_page = self.peek(0x4000_7DD4 + 0x28 * 3 + 0x1E, 2) == 373 && now_ms - self.voice_ms >= 2000.0;
            if self.voice_sent.as_ref() != Some(&cur) || plain_page {
                self.voice_sent = Some(cur);
                self.voice_ms = now_ms;
                let m = self.radio.voice_message();
                self.radio_link.enqueue_on((0x2B6, 0x2BE), m);
            }
        } else {
            self.voice_sent = None;
        }
        self.radio_link.hint_code = self.peek(0x4000_6004, 2) as u16;
        self.radio_link.hint_cursor = self.peek(0x4000_A764, 4);
        let before = (self.radio.band, self.radio.preset, self.radio.cd.playing, self.radio.nav.guidance);
        let user_active = now_ms - self.last_key_ms < 4000.0;
        let out = self.radio_link.service(&self.bus.can_out, now_ms, &mut self.radio, user_active);
        if std::mem::take(&mut self.radio_link.select_pending) {
            // OK on a station in the cluster's list: the cluster does not report the entry, so read its list cursor (1-based)
            if let Some((b, cur)) = self.list_seen {
                self.radio.band = b;
                self.radio.preset = cur.clamp(1, 255) as u8;
            }
            let cur = self.radio.preset as usize;
            let n = self.radio.stations[(self.radio.band.clamp(1, 6) - 1) as usize].len();
            if cur < 1 || cur > n {
                self.radio.preset = 1;
            }
        }
        if before != (self.radio.band, self.radio.preset, self.radio.cd.playing, self.radio.nav.guidance) {
            self.radio.push(&mut self.feeder, self.cd_bits.0, self.cd_bits.1);
        }
        for (id, d) in out {
            let now = self.now_ips();
            self.bus.can[0].rx_frame(id, &d, false, false, now);
            self.bus.update_irq(now);
        }
    }

    // ------------------------------------------------------------------------ inspection helpers (no side effects)
    pub fn peek(&self, addr: u32, size: usize) -> u32 {
        let a = addr as usize;
        let b = &self.bus;
        match addr >> 28 {
            0 if a + size <= FLASH_SIZE => bytes_be(&b.flash, a, size),
            2 if a - 0x2000_0000 + size <= CS1_SIZE => bytes_be(&b.cs1, a - 0x2000_0000, size),
            3 if a - 0x3000_0000 + size <= CS0_SIZE => bytes_be(&b.cs0, a - 0x3000_0000, size),
            4 if a - 0x4000_0000 + size <= SRAM_SIZE => bytes_be(&b.sram, a - 0x4000_0000, size),
            _ => 0,
        }
    }
    pub fn poke(&mut self, addr: u32, size: usize, val: u32) {
        let a = addr as usize;
        match addr >> 28 {
            2 if a - 0x2000_0000 + size <= CS1_SIZE => put_be(&mut self.bus.cs1, a - 0x2000_0000, size, val),
            4 if a - 0x4000_0000 + size <= SRAM_SIZE => put_be(&mut self.bus.sram, a - 0x4000_0000, size, val),
            _ => {}
        }
    }

    /// The display as RGBA (400x240): the front buffer = page 0 (0x20200000; page 1 at 0x20217700 is the back buffer the firmware composes in),
    /// rotated 180 degrees, palette = emWin GUI_COLOR 0x00BBGGRR at 0x400013F4.
    pub fn framebuffer_rgba(&self, out: &mut Vec<u8>) {
        const W: usize = 400;
        const H: usize = 240;
        let page: &[u8] = &self.bus.cs1[FRAME_PAGE..FRAME_PAGE + 96000];
        let mut lut = [[0u8; 3]; 256];
        for (i, e) in lut.iter_mut().enumerate() {
            let c = bytes_be(&self.bus.sram, 0x13F4 + 4 * i, 4);
            *e = [(c & 0xFF) as u8, ((c >> 8) & 0xFF) as u8, ((c >> 16) & 0xFF) as u8];
        }
        out.clear();
        out.reserve(W * H * 4);
        for y in 0..H {
            for x in 0..W {
                let idx = page[(H - 1 - y) * W + (W - 1 - x)] as usize;
                let c = lut[idx];
                out.extend_from_slice(&[c[0], c[1], c[2], 255]);
            }
        }
    }
}
