//! CAN feeder (keeps the supervised RX frames alive) and the vehicle-signal layer (bit layouts found by fuzzing).

use crate::SysBus;
use std::collections::HashMap;

#[derive(Clone, Debug)]
pub struct Msg {
    pub bus: u8,
    pub id: u32,
    pub dlc: usize,
    pub data: [u8; 8],
    pub next_due: u64,
}

/// days since 1970-01-01 -> (year, month, day)  (Howard Hinnant's civil_from_days)
pub fn civil_from_days(z: i64) -> (i64, u32, u32) {
    let z = z + 719468;
    let era = z.div_euclid(146097);
    let doe = z.rem_euclid(146097);
    let yoe = (doe - doe / 1460 + doe / 36524 - doe / 146096) / 365;
    let y = yoe + era * 400;
    let doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
    let mp = (5 * doy + 2) / 153;
    let d = (doy - (153 * mp + 2) / 5 + 1) as u32;
    let m = if mp < 10 { mp + 3 } else { mp - 9 } as u32;
    (if m <= 2 { y + 1 } else { y }, m, d)
}
/// (year, month, day) -> days since 1970-01-01
pub fn days_from_civil(y: i64, m: u32, d: u32) -> i64 {
    let y = if m <= 2 { y - 1 } else { y };
    let era = y.div_euclid(400);
    let yoe = y.rem_euclid(400);
    let mp = if m > 2 { m - 3 } else { m + 9 } as i64;
    let doy = (153 * mp + 2) / 5 + d as i64 - 1;
    let doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;
    era * 146097 + doe - 719468
}

#[derive(Clone)]
pub struct Feeder {
    pub msgs: Vec<Msg>,
    /// Repeat period of every frame, in fIPS cycles (default 100 ms).
    pub period_ips: u64,
    pub enabled: bool,
    pub sent: u64,
    pub rejected: u64,
    /// Simulated distance input (RX 0x040: B0 = 0xE0 valid, B1 = 8-bit wheel-pulse counter).  0 pulses/s with `pulses_on` keeps the
    /// data valid but the counter still.  The cluster converts counter deltas to trip/odometer itself (its own persisted counters).
    pub pulses_on: bool,
    pub pulses_per_s: f64,
    pulse_acc: f64,
    pulse_cnt: u8,
    /// date/time broadcast (RX 0x080 on bus D: B0 year-2000, B1 month, B2 day, B3 hour, B4 minute, B5 second): seconds since 1970 at `clock_base_ips`
    pub clock_on: bool,
    pub clock_run: bool,
    pub clock_base: i64,
    pub clock_base_ips: u64,
    pub clock_serial: u32,
    /// (bus, id) pairs that a CAN log replay supplies. Hybrid rule: the feeder stays silent for such an id only while the log sent it
    /// within `HOLD_IPS`; before the first log frame and in longer gaps the feeder's own frame fills in, so the cluster's timeouts are not hit.
    pub muted: std::collections::HashSet<(u8, u32)>,
}

/// log silence after which the feeder takes over an id (fIPS cycles; 300 ms)
pub const HOLD_IPS: u64 = 300_000 * 24;

impl Default for Feeder {
    fn default() -> Self {
        Self::new()
    }
}

impl Feeder {
    pub fn new() -> Self {
        let list = include_str!("../data/rx_list.txt");
        let period_ips = 100 * 24_000;
        let rows: Vec<(u8, u32, usize)> = list
            .lines()
            .filter_map(|l| {
                let mut it = l.split_whitespace();
                Some((it.next()?.as_bytes()[0], u32::from_str_radix(it.next()?, 16).ok()?, it.next()?.parse().ok()?))
            })
            .collect();
        let n = rows.len().max(1) as u64;
        let msgs = rows
            .into_iter()
            .enumerate()
            .map(|(i, (bus, id, dlc))| Msg { bus, id, dlc, data: [0; 8], next_due: i as u64 * period_ips / n })
            .collect();
        Feeder { msgs, period_ips, enabled: true, sent: 0, rejected: 0, pulses_on: false, pulses_per_s: 0.0, pulse_acc: 0.0, pulse_cnt: 0, clock_on: false, clock_run: true, clock_base: 0, clock_base_ips: 0, clock_serial: 0, muted: Default::default() }
    }

    pub fn next_due(&self) -> u64 {
        if !self.enabled {
            return u64::MAX;
        }
        self.msgs.iter().map(|m| m.next_due).min().unwrap_or(u64::MAX)
    }

    pub fn inject_due(&mut self, now: u64, bus: &mut SysBus) {
        self.inject_due_hybrid(now, bus, &HashMap::new());
    }

    /// `seen`: last time the replayed log supplied each (bus, id)
    pub fn inject_due_hybrid(&mut self, now: u64, bus: &mut SysBus, seen: &HashMap<(u8, u32), u64>) {
        if !self.enabled {
            return;
        }
        for m in self.msgs.iter_mut() {
            let key = (m.bus, m.id);
            let muted = self.muted.contains(&key) && seen.get(&key).map_or(false, |&t| now.saturating_sub(t) < HOLD_IPS);
            while m.next_due <= now {
                if muted {
                    m.next_due += self.period_ips;
                    continue;
                }
                if self.clock_on && m.bus == b'D' && m.id == 0x080 {
                    let t = self.clock_base + if self.clock_run { ((m.next_due.saturating_sub(self.clock_base_ips)) / 24_000_000) as i64 } else { 0 };
                    let days = t.div_euclid(86400);
                    let sod = t.rem_euclid(86400);
                    let (y, mo, d) = civil_from_days(days);
                    m.data[0] = (y - 2000).clamp(0, 254) as u8;
                    m.data[1] = mo as u8;
                    m.data[2] = d as u8;
                    m.data[3] = (sod / 3600) as u8;
                    m.data[4] = (sod % 3600 / 60) as u8;
                    m.data[5] = (sod % 60) as u8;
                }
                if self.pulses_on && m.bus == b'D' && m.id == 0x040 {
                    self.pulse_acc += self.pulses_per_s * (self.period_ips as f64 / 24_000_000.0);
                    let n = self.pulse_acc.floor();
                    self.pulse_acc -= n;
                    self.pulse_cnt = self.pulse_cnt.wrapping_add(n as u64 as u8);
                    m.data[0] = 0xE0 | (m.data[0] & 0x1F);
                    m.data[1] = self.pulse_cnt;
                }
                let idx = if m.bus == b'A' { 0 } else { 1 };
                let ok = bus.can[idx].rx_frame(m.id, &m.data[..m.dlc], false, false, now);
                self.sent += 1;
                if !ok {
                    self.rejected += 1;
                }
                m.next_due += self.period_ips;
            }
        }
    }

    pub fn get_payload(&self, bus: u8, id: u32) -> Option<Vec<u8>> {
        self.msgs.iter().find(|m| m.bus == bus && m.id == id).map(|m| m.data[..m.dlc].to_vec())
    }

    pub fn set_payload(&mut self, bus: u8, id: u32, data: &[u8]) -> bool {
        for m in self.msgs.iter_mut() {
            if m.bus == bus && m.id == id {
                let n = data.len().min(m.dlc);
                m.data[..n].copy_from_slice(&data[..n]);
                return true;
            }
        }
        false
    }
}

/// Vehicle signals -> CAN payloads (bus D). Call `push` after changing a field.
#[derive(Clone, Debug)]
pub struct CarState {
    pub power_mode: u8,
    pub speed_kmh: f32,
    pub rpm_raw: u16,
    pub fuel_raw: u16,
    pub coolant_c: i16,
    pub mode_110: u8,
    /// outside temperature, degC (None = signal invalid -> "---")
    pub ambient_c: Option<f32>,
    /// battery voltage at the cluster's supply sense input (ADC channel 9)
    pub battery_v: f32,
    /// feed the distance (wheel pulse) input so that trip/odometer are shown and count while the car "drives"
    pub distance: bool,
    /// luggage compartment / bonnet open (RX 0x06B byte 6: bit4 = boot closed, bit5 = bonnet closed; verified by the popup sequence)
    pub boot_open: bool,
    pub bonnet_open: bool,
    /// four doors (RX 0x06B byte 6 bits 0..3, 0 = open); which physical door is which was not mapped
    pub door_open: [bool; 4],
    /// enabled entries of SIGNAL_BITS (bit n = entry n)
    pub bits: u64,
    /// PTC heater power level 0..15 (RX 0x078 B2 low nibble; 0 = icon hidden)
    pub ptc: u8,
    /// RX 0x040 B0 bits 0..1 (2-bit value; value >= 2 makes the car pictogram draw the light beams when no front-light error is active)
    pub lights: u8,
    /// date/time sent in RX 0x080 (seconds since 1970-01-01 local, None = not sent -> clock shows --:-- after ~10 s); `clock_serial` changes when the user sets it
    pub clock: Option<i64>,
    pub clock_run: bool,
    pub clock_serial: u32,
    /// multimedia unit present (bus A, needs the gateway-enabled EEPROM (`gateway`)):
    /// RX 0x2E3 = 2 and RX 0x4D0 B0 high nibble = 5 enable the Radio and Auxiliary input items of the main menu
    pub media: bool,
    /// show every multimedia menu entry (forced by patching the firmware's visibility predicates, see System::set_full_media_menu); implies `media`
    pub full_media: bool,
    /// disc source announced in RX 0x4D0 B1 bits 6-7: 0/1 none, 2 = CD, 3 = CD changer (greyed)
    pub disc: u8,
    /// CD player state shown in the right pane after selecting CD (RX 0x2D8 B1 / 0x2DC B0 on bus A), index into CD_STATES
    pub cd_state: u8,
    /// parking assistant (RX 0x131): active flag and per-sensor proximity 0 (nothing) .. 31, order as drawn: [left outer, left centre, right centre, right outer]
    pub parking: bool,
    pub pdc_rear: [u8; 4],
    pub pdc_front: [u8; 4],
    /// Polish language (as-built: EE 0x160 = 0x19 selects language 8; needs a reset)
    pub polish_language: bool,
    /// engine status invalid (RX 0x220 B2 bits 2..3 = 0): the cluster shows 'Engine malfunction' (message 115)
    pub engine_fault: bool,
    /// tyre pressure monitor fitted (as-built, set by `System::set_asbuilt`)
    pub tpms: bool,
    /// per wheel [front left, front right, rear right, rear left] (RX 0x280 B6/B7, 3 bits each): 0 OK, 1 "Check .. tyre", 2 "Check .. tyre !" (OK popup), 3 sensor invalid (no warning)
    pub tyres: [u8; 4],
    /// bit0 "Check Tyre Pressures" popup (0x280 B6 b6), bit1 "Tyre monitor malfunction" (B0 b3), bit2 "Tyre sensors not detected" popup (B0 b7), bit3 "Inflate tyres for high speed" (0x280 B0 b5 + 0x260 B6 b5)
    pub tpms_flags: u8,
    /// speed limiter / cruise page fitted (as-built; needs a reset) and its state: 0 off, 1 "Speed Limiter / Standby" page, 2 "Speed Limiter" page (RX 0x078 B7[7:6] = 2 / 3, B3 b7, B1 b5)
    pub speed_limiter_fitted: bool,
    pub speed_limiter: u8,
    /// cruise control fitted (as-built; needs a reset) and its state: 0 off, 1 "Cruise Control / Standby", 2 "Cruise Control / Active" (RX 0x048 B2[7:6] = 2 / 3 with B0[7:6] != 0; the page only appears above ~30 km/h in the real car, here at any speed)
    pub cruise_fitted: bool,
    pub cruise: u8,
    /// adaptive cruise control (ACC) fitted (as-built; needs a reset). `cruise` is then the ACC state (0 off, 1 Standby, 2 Active).
    /// Valid-signal bits: RX 0x048 B0[7:6], 0x040 B0[3:2], 0x010 B5, 0x050 B3 b2 + B6 b4, 0x084 B4 b0.
    pub acc_fitted: bool,
    /// ACC set speed as shown on the page (km/h, 0 = none): RX 0x040 B3 b0 + B4 = round(2 * (km/h - 2) / 1.03)
    pub acc_set_kmh: f32,
    /// ACC distance setting 1..5 (RX 0x010 B3[6:4]; selects pages 579-583 active / 589-593 standby / 584-588 override)
    pub acc_gap: u8,
    /// driver override (accelerating): RX 0x084 B5 b1 -> page "ACC override" (active state only)
    pub acc_override: bool,
    /// Forward Alert collision warning (red page, msg 573): RX 0x040 B2 b3
    pub acc_collision: bool,
    /// ACC / Forward Alert warnings: bit0 Forward Alert malfunction (458), bit1 Clean radar sensor (459), bit2 Forward Alert malfunction (460),
    /// bit3 ACC malfunction (461), bit4 ACC unavailable (462), bit5 ACC radar aligning (463)
    pub acc_warn: u8,
    /// alarm system fitted (as-built; needs a reset): Settings -> Setup -> Alarm menu (Full guard / Reduced / Ask on exit)
    pub alarm_fitted: bool,
    /// alarm guard mode "Reduced" (interior scan off) instead of "Full guard": RX 0x4E2 B6[4:2] bit 0 (the cluster's menu follows it; selecting a mode in the menu
    /// makes the emulator follow the request the cluster sends in RX/TX 0x067 B0[6:5] = 1 reduced / 2 full)
    pub alarm_reduced: bool,
    /// alarm triggered warning (msg 89 / 141): RX 0x110 B7[3:1] != 0
    pub alarm_triggered: bool,
    /// alarm system service required warning (msg 90 / 142): RX 0x110 B7[7:4] != 0
    pub alarm_service: bool,
    /// auxiliary / park heater (Webasto) fitted (as-built; needs a reset): Settings -> Park heater (Time 1, Time 2, Once, Active now) and Setup -> Aux. heater.
    /// The park heater functions only work in power mode 6 (RUN with engine not started, i.e. not power mode 7)
    pub heater_fitted: bool,
    /// heater running ("Aux. Heater on" message 278/279/450): RX 0x200 B1[6:4] != 0
    pub heater_on: bool,
    /// tyre pressure in bar [front left, front right, rear right, rear left]: RX 0x4E2 (10 bits per wheel, 92.7 counts per bar, max 3.3 bar; shown next to the wheels that have an active "check tyre" warning, 0 = "-.-")
    pub tyre_bar: [f32; 4],
    /// emulated radio unit on bus A (station list over ISO-TP, station frames)
    pub radio: crate::radio::RadioState,
}

/// Steering-wheel / menu keys.  Up/Down/Left/Right are four levels of a resistor ladder on ADC channel 7 (ratio to channel 6),
/// OK is a digital input on PE8 (active low). Levels verified in the emulator: the cluster decodes the ladder into states 2/4/6/8.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum WheelKey {
    Up,
    Down,
    Left,
    Right,
    Ok,
}

/// CAN bits found by fuzzing: (label, bus-D id, byte, bit).  `desc` is what is certain; unknown meanings are labelled as such.
pub const SIGNAL_BITS: &[(&str, u32, usize, u8)] = &[
    ("warning: Water detected in fuel", 0x200, 5, 6),
    ("warning: Front lights malfunction", 0x200, 6, 3),
    ("warning: Service oil", 0x280, 5, 4),
    ("popup: Service oil reset complete", 0x280, 5, 5),
    ("popup: Brake Module Misbuilt", 0x010, 0, 7),
    ("popup: Key battery low", 0x050, 7, 6),
    ("lamp 25: eco - shift up (green, optional)", 0x050, 7, 0),
    ("lamp 24: eco - shift up now (red)", 0x050, 7, 1),
    ("lamp 1 (LED, name unknown)", 0x050, 7, 7),
    ("lamp 3 (LED, name unknown)", 0x06B, 2, 6),
    ("lamp 0 (LED, name unknown)", 0x06B, 5, 2),
    ("lamp 12 (LED, name unknown)", 0x06B, 7, 0),
    ("lamp 13 (LED, name unknown)", 0x06B, 7, 1),
    ("lamp 5 (LED, name unknown)", 0x220, 0, 2),
    ("lamp 16: red seat-belt icon", 0x120, 3, 0),
    ("lamp 8 OFF (on by default; name unknown)", 0x120, 3, 1),
    ("lamp 6 OFF (on by default; name unknown)", 0x08B, 7, 4),
];

/// CD player states the cluster can display (label, RX 0x2D8 B1, RX 0x2DC B0).  Verified on screen; the PLAYING page with the disc
/// graphic and track information is not reachable yet.
pub const CD_STATES: &[(&str, u8, u8)] = &[
    ("CD (title only)", 0x00, 0x00),
    ("Reading CD", 0x02, 0x20),
    ("Loading CD", 0x02, 0x40),
    ("Loading data", 0x02, 0x60),
    ("Insert CD", 0x02, 0x80),
    ("Ejecting CD", 0x02, 0xA0),
    ("Remove CD", 0x02, 0xE0),
    ("No CD", 0x04, 0x00),
    ("CD not readable", 0x06, 0x00),
];

/// ADC channel that senses the supply voltage: tenths of volt = raw*200/1024 + 7
pub const ADC_BATTERY: usize = 9;
/// Wheel pulses per km seen by the cluster. Calibrated on the default EEPROM (4000 pulses -> +8 trip counts).
pub const PULSES_PER_KM: f64 = 50_000.0;

impl Default for CarState {
    fn default() -> Self {
        CarState { power_mode: 0, speed_kmh: 0.0, rpm_raw: 0, fuel_raw: 0x200, coolant_c: 80, mode_110: 0, ambient_c: Some(20.0), battery_v: 12.6, distance: false, boot_open: false, bonnet_open: false, door_open: [false; 4], bits: 0, ptc: 0, lights: 0, clock: Some(days_from_civil(2026, 11, 26) * 86400 + 12 * 3600), clock_run: true, clock_serial: 1, media: false, full_media: false, disc: 0, cd_state: 3, parking: false, pdc_rear: [0; 4], pdc_front: [0; 4], tpms: false, tyres: [0; 4], tpms_flags: 0, speed_limiter_fitted: false, speed_limiter: 0, cruise_fitted: false, cruise: 0, acc_fitted: false, acc_set_kmh: 0.0, acc_gap: 3, acc_override: false, acc_collision: false, acc_warn: 0, alarm_fitted: false, alarm_reduced: false, alarm_triggered: false, alarm_service: false, heater_fitted: false, heater_on: false, polish_language: false, engine_fault: false, tyre_bar: [2.4, 2.4, 2.2, 2.2], radio: crate::radio::RadioState::default() }
    }
}

impl CarState {
    /// (RX 0x2DC B0, RX 0x2D8 B1) of the selected CD player state
    pub fn cd_bits(&self) -> (u8, u8) {
        let (_, b1, b0) = CD_STATES[(self.cd_state as usize).min(CD_STATES.len() - 1)];
        (b0, b1)
    }
    pub fn push(&self, f: &mut Feeder) {
        // RX 0x048: power mode B4&0x1F, valid when B6>>6 == 3
        f.set_payload(b'D', 0x048, &[0, 0, 0, 0, self.power_mode & 0x1F, 0, 0xC0, 0]);
        // RX 0x084: speed B1:B2 (0.01 km/h), validity B0 bit1 and B3 bit7
        let sp = (self.speed_kmh * 100.0) as u32 as u16;
        f.set_payload(b'D', 0x084, &[0x02, (sp >> 8) as u8, sp as u8, 0x80, 0, 0, 0, 0]);
        // RX 0x078: engine speed (B5&0x1F)<<8|B6, valid when B7&0x18 == 0x18
        let r = self.rpm_raw & 0x1FFF;
        f.set_payload(b'D', 0x078, &[0, 0, self.ptc & 0x0F, 0, 0, (r >> 8) as u8, r as u8, 0x18]);
        // RX 0x08B: fuel (B5&3)<<8|B6, valid when B5&0x0C == 0x0C
        let fl = self.fuel_raw & 0x3FF;
        f.set_payload(b'D', 0x08B, &[0, 0, 0, 0, 0, 0x0C | (fl >> 8) as u8, fl as u8, 0]);
        // RX 0x260: coolant B7 = degC+60, valid when B6&3 == 3
        f.set_payload(b'D', 0x260, &[0, 0, 0, 0, 0, 0, 0x03, (self.coolant_c + 60) as u8]);
        // RX 0x110: vehicle mode (0 = none, 7 = normal)
        f.set_payload(b'D', 0x110, &[0, 0, 0, 0, 0, 0, self.mode_110, 0]);
        // RX 0x220 B2 bits 2 and 3 = signal-valid flags of the engine-status part of this message: if they are missing (or the message times out)
        // the cluster raises 'Engine malfunction' (warning entry 13), verified on screen.
        // RX 0x220: outside temperature, raw10 = (B6&3)<<8 | B7, degC = raw/4 - 128, valid when B6 bit5 is set (verified on screen)
        let b2 = if self.engine_fault { 0x00 } else { 0x0C };
        match self.ambient_c {
            Some(t) => {
                let raw = (((t + 128.0) * 4.0).round() as i32).clamp(0, 1023) as u16;
                f.set_payload(b'D', 0x220, &[0, 0, b2, 0, 0, 0, 0xE0 | (raw >> 8) as u8, raw as u8]);
            }
            None => {
                f.set_payload(b'D', 0x220, &[0, 0, b2, 0, 0, 0, 0, 0]);
            }
        }
        // RX 0x06B byte 6: bits 0..3 = doors closed, bit4 = luggage compartment closed, bit5 = bonnet closed (0 = open -> pictogram/warning)
        let mut b6 = (if self.boot_open { 0 } else { 0x10 }) | (if self.bonnet_open { 0 } else { 0x20 });
        for (i, open) in self.door_open.iter().enumerate() {
            if !*open {
                b6 |= 1 << i;
            }
        }
        f.set_payload(b'D', 0x06B, &[0, 0, 0, 0, 0, 0, b6, 0]);
        // RX 0x131 parking assistant: B1 = 3 starts 'Parking mode'; B0 bit0 = rear, bit1 = front sensors shown; eight 5-bit proximity fields
        // (rear in B2..B4, front in B5..B7; bit order verified on screen: arcs grow monotonically green -> yellow -> red with the value)
        let mut pdc = [0u8; 8];
        if self.parking {
            pdc[0] = 0x03;
            pdc[1] = 0x03;
            let put = |pdc: &mut [u8; 8], base: usize, vals: &[u8; 4]| {
                // each field: LSB-first list of (byte offset from base, bit)
                const FIELDS: [[(usize, u8); 5]; 4] = [
                    [(2, 0), (2, 1), (2, 2), (2, 3), (2, 4)],                 // left outer
                    [(2, 5), (2, 6), (2, 7), (1, 0), (1, 1)],                 // left centre
                    [(1, 2), (1, 3), (1, 4), (1, 5), (1, 6)],                 // right centre
                    [(1, 7), (0, 0), (0, 1), (0, 2), (0, 3)],                 // right outer
                ];
                for (k, v) in vals.iter().enumerate() {
                    for (i, (off, bit)) in FIELDS[k].iter().enumerate() {
                        if v >> i & 1 != 0 {
                            pdc[base + off] |= 1 << bit;
                        }
                    }
                }
            };
            put(&mut pdc, 2, &self.pdc_rear);
            put(&mut pdc, 5, &self.pdc_front);
        }
        f.set_payload(b'D', 0x131, &pdc);
        // single CAN bits from SIGNAL_BITS (OR-ed on top of the payloads above)
        for (n, (_, id, byte, bit)) in SIGNAL_BITS.iter().enumerate() {
            if self.bits >> n & 1 != 0 {
                if let Some(m) = f.msgs.iter().find(|m| m.bus == b'D' && m.id == *id) {
                    let mut d = m.data;
                    d[*byte] |= 1 << bit;
                    let dlc = m.dlc;
                    f.set_payload(b'D', *id, &d[..dlc]);
                }
            }
        }
        if self.tpms {
            // tyre pressure monitor: wheel codes x0 x1 x2 in RX 0x280 B6:B7 (bit 0 of B7 = front left x0 ... bit 3 of B6 = rear left x2)
            let mut s: u16 = 0;
            for (i, st) in self.tyres.iter().enumerate() {
                let code: u16 = match st { 1 => 0b001, 2 => 0b011, 3 => 0b100, _ => 0 };
                s |= code << (3 * i);
            }
            if self.tpms_flags & 1 != 0 {
                s |= 0x4000;
            }
            let mut b0 = 0u8;
            if self.tpms_flags & 2 != 0 { b0 |= 0x08; }
            if self.tpms_flags & 4 != 0 { b0 |= 0x80; }
            if self.tpms_flags & 8 != 0 { b0 |= 0x20; }
            if let Some(m) = f.msgs.iter().find(|m| m.bus == b'D' && m.id == 0x280) {
                let mut d = m.data;
                let dlc = m.dlc;
                d[0] |= b0;
                d[6] |= (s >> 8) as u8;
                d[7] |= s as u8;
                f.set_payload(b'D', 0x280, &d[..dlc]);
            }
            {
                // RX 0x4E2: front left B6:B7, front right B4:B5, rear left B2:B3, rear right B0:B1 (low 2 bits of the high byte + the low byte = 10 bits)
                // the cluster shows round((raw >> 1) * 21.5686 / 100) / 10 bar, i.e. 92.73 counts per bar; above raw 310 (3.3 bar) it shows 3.3 (overload)
                let raw = |bar: f32| -> u16 { ((bar.clamp(0.0, 3.3) * 92.727).round() as u16).min(0x3FF) };
                let (fl, fr, rr, rl) = (raw(self.tyre_bar[0]), raw(self.tyre_bar[1]), raw(self.tyre_bar[2]), raw(self.tyre_bar[3]));
                f.set_payload(b'D', 0x4E2, &[(rr >> 8) as u8, rr as u8, (rl >> 8) as u8, rl as u8, (fr >> 8) as u8, fr as u8, (fl >> 8) as u8, fl as u8]);
            }
            if self.tpms_flags & 8 != 0 {
                if let Some(m) = f.msgs.iter().find(|m| m.bus == b'D' && m.id == 0x260) {
                    let mut d = m.data;
                    let dlc = m.dlc;
                    d[6] |= 0x20;
                    f.set_payload(b'D', 0x260, &d[..dlc]);
                }
            }
        }
        if self.cruise_fitted || self.acc_fitted {
            if let Some(m) = f.msgs.iter().find(|m| m.bus == b'D' && m.id == 0x048) {
                let mut d = m.data;
                let dlc = m.dlc;
                d[0] |= 0xC0;
                // the cluster latches the last valid value: "off" must be sent as a valid frame with B2[7:6] = 0
                d[2] |= match self.cruise { 0 => 0, 1 => 0x80, _ => 0xC0 };
                f.set_payload(b'D', 0x048, &d[..dlc]);
            }
        }
        if self.speed_limiter_fitted {
            if let Some(m) = f.msgs.iter().find(|m| m.bus == b'D' && m.id == 0x078) {
                let mut d = m.data;
                let dlc = m.dlc;
                d[1] |= 0x20;
                d[3] |= 0x80;
                // "off" is a valid frame with B7[7:6] = 0 (the cluster latches the last valid value)
                d[7] |= match self.speed_limiter { 0 => 0, 1 => 0x80, _ => 0xC0 };
                f.set_payload(b'D', 0x078, &d[..dlc]);
            }
        }
        // multimedia unit on bus A (radio/aux, optional disc)
        if self.media || self.full_media {
            f.set_payload(b'A', 0x2E3, &[0x02]);
            f.set_payload(b'A', 0x4D0, &[0x50, (self.disc & 3) << 6, 0, 0]);
            let (_, b1, b0) = CD_STATES[(self.cd_state as usize).min(CD_STATES.len() - 1)];
            f.set_payload(b'A', 0x2D8, &[0, b1, 0]);
            f.set_payload(b'A', 0x2DC, &[b0, 0, 0]);
        } else {
            f.set_payload(b'A', 0x2E3, &[0x00]);
            f.set_payload(b'A', 0x4D0, &[0, 0, 0, 0]);
        }
        // headlights: the pictogram draws the beams (bitmap 205) only if RX 0x050 B7 bit7 is set, RX 0x040 B0[1:0] >= 2 and no
        // front-light fault is active; value 2 = short beams, 3 = long beams
        if self.lights != 0 {
            if let Some(m) = f.msgs.iter().find(|m| m.bus == b'D' && m.id == 0x050) {
                let mut d = m.data;
                d[7] |= 0x80;
                let dlc = m.dlc;
                f.set_payload(b'D', 0x050, &d[..dlc]);
            }
        }
        // RX 0x040: distance pulses (trip/odometer input)
        f.pulses_on = self.distance;
        f.pulses_per_s = self.speed_kmh as f64 / 3600.0 * PULSES_PER_KM;
        if !self.distance {
            let b0 = if self.lights != 0 { 0xE0 | (self.lights & 3) } else { 0 };
            f.set_payload(b'D', 0x040, &[b0, 0, 0, 0, 0, 0, 0, 0]);
        } else if let Some(m) = f.msgs.iter_mut().find(|m| m.bus == b'D' && m.id == 0x040) {
            m.data[0] = 0xE0 | (self.lights & 3);
        }
        if self.alarm_fitted || self.heater_fitted {
            let edit = |f: &mut Feeder, id: u32, g: &dyn Fn(&mut [u8; 8])| {
                if let Some(m) = f.msgs.iter().find(|m| m.bus == b'D' && m.id == id) {
                    let mut d = m.data;
                    let dlc = m.dlc;
                    g(&mut d);
                    f.set_payload(b'D', id, &d[..dlc]);
                }
            };
            let (red, trig, svc, heat) = (self.alarm_reduced, self.alarm_triggered, self.alarm_service, self.heater_on);
            if self.alarm_fitted {
                edit(f, 0x4E2, &|d| d[6] = (d[6] & !0x1C) | if red { 0x04 } else { 0 });
                edit(f, 0x110, &|d| d[7] = (d[7] & 0x01) | if trig { 0x02 } else { 0 } | if svc { 0x10 } else { 0 });
            }
            if self.heater_fitted {
                edit(f, 0x200, &|d| d[1] = (d[1] & !0x70) | if heat { 0x10 } else { 0 });
            }
        }
        if self.acc_fitted {
            let edit = |f: &mut Feeder, id: u32, g: &dyn Fn(&mut [u8; 8])| {
                if let Some(m) = f.msgs.iter().find(|m| m.bus == b'D' && m.id == id) {
                    let mut d = m.data;
                    let dlc = m.dlc;
                    g(&mut d);
                    f.set_payload(b'D', id, &d[..dlc]);
                }
            };
            let raw = if self.acc_set_kmh > 0.0 { ((2.0 * (self.acc_set_kmh - 2.0) / 1.03 + 0.5).round().clamp(0.0, 511.0)) as u16 } else { 0 };
            let (gap, coll, w) = (self.acc_gap.clamp(1, 5), self.acc_collision, self.acc_warn);
            // 0x040: B0 b3/b2 = ACC signals valid, B2 b3 = collision warning, B3 b0 + B4 = set speed
            edit(f, 0x040, &|d| {
                d[0] |= 0x0C;
                d[2] = (d[2] & !0x08) | if coll { 0x08 } else { 0 };
                d[3] = (d[3] & !0x01) | (raw >> 8) as u8;
                d[4] = raw as u8;
            });
            // 0x010: B5 valid, B3[6:4] = distance setting
            edit(f, 0x010, &|d| {
                d[5] |= 0x03;
                d[3] = (d[3] & 0x8F) | (gap << 4);
            });
            // 0x050: valid bits
            edit(f, 0x050, &|d| {
                d[3] |= 0x04;
                d[6] |= 0x10;
            });
            // 0x084: B4 b0 valid, B5 b1 override, B6 b2 / B7 b0..b5 warnings
            let ov = self.acc_override;
            edit(f, 0x084, &|d| {
                d[4] |= 0x01;
                d[5] = (d[5] & !0x02) | if ov { 0x02 } else { 0 };
                d[6] = (d[6] & !0x04) | if w & 0x08 != 0 { 0x04 } else { 0 };
                d[7] = (d[7] & !0x2F) | (w & 0x01) | (w & 0x02) | (w & 0x04) | if w & 0x20 != 0 { 0x08 } else { 0 } | if w & 0x10 != 0 { 0x20 } else { 0 };
            });
        }
    }

    /// ADC raw value (10 bit) for the battery voltage
    pub fn battery_raw(&self) -> u16 {
        (((self.battery_v * 10.0 - 7.0) * 1024.0 / 200.0).round() as i32).clamp(0, 1023) as u16
    }
}
