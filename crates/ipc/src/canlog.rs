//! CAN bus log: parsing / writing of common log formats, a recorder and a replay engine that feeds a recorded drive into the cluster.
//!
//! Bus naming: bus `D` = **HS-CAN** (FlexCAN_D, diagnostic / vehicle side, 0x048 / 0x078 / 0x280 ...), bus `A` = **MS-CAN** (FlexCAN_A, radio / multimedia side).
//! Log interface names are mapped as follows: a name containing `ms` -> MS-CAN, containing `hs` -> HS-CAN; otherwise the interface number
//! (`can0`, `vcan1`, SavvyCAN bus 0/1, ASC channel 1/2) decides: even index (first interface) = HS-CAN, odd = MS-CAN. `swap` inverts the numeric rule.
//!
//! Formats read (detected automatically): can-utils `candump -L` (`(1234.567890) can0 123#1122`), classic `candump -t a`
//! (`(1234.567890)  can0  123   [3]  11 22 33`), SavvyCAN CSV (`Time Stamp,ID,Extended,Dir,Bus,LEN,D1..D8`) and Vector ASC
//! (`  0.016000 1  123  Rx  d 3 11 22 33`).  Written format: `candump -L` with the interface names `hs` / `ms`; frames sent by the cluster
//! itself get the suffix `_tx` (`hs_tx`, `ms_tx`) and are not replayed into it.
//! Timer format (logger text, UTF-16 or UTF-8): `H: 364 7F 00 00 00 00 00 03 00	Timer: 53` with the timer in ms; `H:` = MS-CAN and `L:` = HS-CAN by default.

use crate::devices::TapFrame;
use crate::SysBus;
use std::collections::{HashMap, HashSet};
use std::sync::Arc;

/// fIPS cycles per microsecond (the CAN / device clock runs at 24 MHz)
const IPS_PER_US: u64 = 24;

#[derive(Clone, Debug, PartialEq)]
pub struct LogFrame {
    /// microseconds from the first frame of the log
    pub t_us: u64,
    /// b'D' = HS-CAN, b'A' = MS-CAN
    pub bus: u8,
    pub id: u32,
    pub ext: bool,
    /// sent by the cluster itself (only known for logs this program wrote)
    pub tx: bool,
    pub data: Vec<u8>,
}

#[derive(Clone, Debug, Default)]
pub struct CanLog {
    pub frames: Vec<LogFrame>,
}

pub fn bus_name(bus: u8) -> &'static str {
    if bus == b'A' { "MS-CAN" } else { "HS-CAN" }
}

fn bus_from_index(i: u32, swap: bool) -> u8 {
    if (i % 2 == 0) != swap { b'D' } else { b'A' }
}

/// interface name (`can0`, `hs`, `ms_tx` ...) -> (bus, sent by the cluster)
fn bus_from_name(name: &str, swap: bool) -> (u8, bool) {
    let l = name.to_ascii_lowercase();
    let tx = l.ends_with("_tx");
    let l = l.trim_end_matches("_tx");
    if l.contains("ms") {
        return (b'A', tx);
    }
    if l.contains("hs") {
        return (b'D', tx);
    }
    let digits: String = l.chars().rev().take_while(|c| c.is_ascii_digit()).collect::<Vec<_>>().into_iter().rev().collect();
    let idx = digits.parse::<u32>().unwrap_or(0);
    (bus_from_index(idx, swap), tx)
}

fn parse_hex_bytes(s: &str) -> Option<Vec<u8>> {
    let s: String = s.chars().filter(|c| !c.is_whitespace() && *c != '.').collect();
    if s.len() % 2 != 0 || s.len() > 16 {
        return None;
    }
    (0..s.len() / 2).map(|i| u8::from_str_radix(&s[2 * i..2 * i + 2], 16).ok()).collect()
}

impl CanLog {
    pub fn count(&self, bus: u8) -> usize {
        self.frames.iter().filter(|f| f.bus == bus).count()
    }
    pub fn duration_us(&self) -> u64 {
        self.frames.last().map(|f| f.t_us).unwrap_or(0)
    }
    /// (bus, id) pairs the cluster receives in this log (frames it sent itself are left out)
    pub fn rx_ids(&self) -> HashSet<(u8, u32)> {
        self.frames.iter().filter(|f| !f.tx).map(|f| (f.bus, f.id)).collect()
    }

    /// Parse a log in any supported format. `swap` inverts the numeric interface rule (see the module docs).
    pub fn parse(text: &str, swap: bool) -> Result<CanLog, String> {
        let mut frames: Vec<(f64, LogFrame)> = Vec::new(); // (time in seconds, frame)
        let mut format = "";
        let mut csv_cols: Vec<String> = Vec::new();
        let mut skipped = 0usize;
        for (ln, raw) in text.lines().enumerate() {
            let line = raw.trim().trim_start_matches('\u{feff}');
            if line.is_empty() || line.starts_with('#') || line.starts_with("//") {
                continue;
            }
            if format.is_empty() {
                format = if line.starts_with('(') {
                    if line.split_whitespace().nth(2).map_or(false, |t| t.contains('#')) { "candump-l" } else { "candump" }
                } else if line.to_ascii_lowercase().starts_with("time stamp") {
                    csv_cols = line.split(',').map(|c| c.trim().to_ascii_lowercase()).collect();
                    "savvy"
                } else if line.split_whitespace().next().map_or(false, |t| t.parse::<f64>().is_ok()) && line.split_whitespace().nth(1).map_or(false, |t| t.parse::<u32>().is_ok()) {
                    "asc"
                } else {
                    // header lines of ASC files ("date ...", "base hex ...", "Begin Triggerblock") are skipped until a data line shows up
                    continue;
                };
                if format == "savvy" {
                    continue;
                }
            }
            let r: Option<(f64, LogFrame)> = match format {
                "candump-l" => parse_candump_l(line, swap),
                "candump" => parse_candump(line, swap),
                "savvy" => parse_savvy(line, &csv_cols, swap),
                _ => parse_asc(line, swap),
            };
            match r {
                Some(f) => frames.push(f),
                None => {
                    skipped += 1;
                    if format != "asc" && skipped > 50 && frames.is_empty() {
                        return Err(format!("line {}: not a recognised CAN log line: {raw}", ln + 1));
                    }
                }
            }
        }
        if frames.is_empty() {
            return Err(if format.is_empty() { "no CAN frames found (supported: candump -L / candump, SavvyCAN CSV, Vector ASC)".into() } else { format!("no frames parsed ({format} format, {skipped} lines skipped)") });
        }
        frames.sort_by(|a, b| a.0.partial_cmp(&b.0).unwrap_or(std::cmp::Ordering::Equal));
        let t0 = frames[0].0;
        let frames = frames.into_iter().map(|(t, mut f)| { f.t_us = ((t - t0) * 1e6).round().max(0.0) as u64; f }).collect();
        Ok(CanLog { frames })
    }

    /// `candump -L` text; `include_tx` also writes the frames sent by the cluster (interface `hs_tx` / `ms_tx`).
    pub fn to_text(&self, include_tx: bool) -> String {
        let mut s = String::with_capacity(self.frames.len() * 40);
        for f in &self.frames {
            if f.tx && !include_tx {
                continue;
            }
            let iface = format!("{}{}", if f.bus == b'A' { "ms" } else { "hs" }, if f.tx { "_tx" } else { "" });
            let id = if f.ext { format!("{:08X}", f.id) } else { format!("{:03X}", f.id) };
            let data: String = f.data.iter().map(|b| format!("{b:02X}")).collect();
            s.push_str(&format!("({}.{:06}) {iface} {id}#{data}\n", f.t_us / 1_000_000, f.t_us % 1_000_000));
        }
        s
    }

    /// Build a log from the recorder taps of both controllers.
    pub fn from_taps(mut taps: Vec<TapFrame>) -> CanLog {
        taps.sort_by_key(|f| f.t_ips);
        let t0 = taps.first().map(|f| f.t_ips).unwrap_or(0);
        CanLog { frames: taps.into_iter().map(|f| LogFrame { t_us: (f.t_ips - t0) / IPS_PER_US, bus: f.bus, id: f.id, ext: f.ext, tx: f.tx, data: f.data[..f.dlc.min(8) as usize].to_vec() }).collect() }
    }
}

fn parse_id(t: &str) -> Option<(u32, bool)> {
    let t = t.trim_start_matches("0x").trim_end_matches(['x', 'X']);
    let id = u32::from_str_radix(t, 16).ok()?;
    Some((id & 0x1FFF_FFFF, t.len() > 3 || id > 0x7FF))
}

fn parse_ts(t: &str) -> Option<f64> {
    t.trim_start_matches('(').trim_end_matches(')').parse::<f64>().ok()
}

fn parse_candump_l(line: &str, swap: bool) -> Option<(f64, LogFrame)> {
    let mut it = line.split_whitespace();
    let t = parse_ts(it.next()?)?;
    let (bus, tx) = bus_from_name(it.next()?, swap);
    let frame = it.next()?;
    if frame.contains("##") {
        return None; // CAN FD
    }
    let (id, data) = frame.split_once('#')?;
    if data.starts_with('R') || data.starts_with('r') {
        return None;
    }
    let (id, ext) = parse_id(id)?;
    let data = parse_hex_bytes(data.split_once('#').map_or(data, |x| x.0))?;
    Some((t, LogFrame { t_us: 0, bus, id, ext, tx, data }))
}

fn parse_candump(line: &str, swap: bool) -> Option<(f64, LogFrame)> {
    // (ts)  can0  123   [3]  11 22 33
    let mut it = line.split_whitespace();
    let t = parse_ts(it.next()?)?;
    let (bus, tx) = bus_from_name(it.next()?, swap);
    let id = it.next()?;
    let (id, ext) = parse_id(id)?;
    let n: usize = it.next()?.trim_matches(|c| c == '[' || c == ']').parse().ok()?;
    let data: Vec<u8> = it.take(n).map(|b| u8::from_str_radix(b, 16).ok()).collect::<Option<_>>()?;
    Some((t, LogFrame { t_us: 0, bus, id, ext, tx, data }))
}

fn parse_savvy(line: &str, cols: &[String], swap: bool) -> Option<(f64, LogFrame)> {
    let f: Vec<&str> = line.split(',').map(|c| c.trim()).collect();
    let col = |name: &str| cols.iter().position(|c| c == name);
    let t: f64 = f.get(col("time stamp")?)?.parse().ok()?;
    let (id, ext_from_id) = parse_id(f.get(col("id")?)?)?;
    let ext = col("extended").and_then(|i| f.get(i)).map_or(ext_from_id, |v| v.eq_ignore_ascii_case("true"));
    let bus_idx: u32 = col("bus").and_then(|i| f.get(i)).and_then(|v| v.parse().ok()).unwrap_or(0);
    let len: usize = col("len").and_then(|i| f.get(i)).and_then(|v| v.parse().ok())?;
    let d0 = col("d1")?;
    let data: Vec<u8> = (0..len.min(8)).map(|k| f.get(d0 + k).and_then(|v| u8::from_str_radix(v.trim_start_matches("0x"), 16).ok())).collect::<Option<_>>()?;
    // SavvyCAN time stamps are microseconds
    Some((t / 1e6, LogFrame { t_us: 0, bus: bus_from_index(bus_idx, swap), id, ext, tx: false, data }))
}

fn parse_asc(line: &str, swap: bool) -> Option<(f64, LogFrame)> {
    // "0.016000 1  123  Rx  d 3 11 22 33"
    let t: Vec<&str> = line.split_whitespace().collect();
    if t.len() < 6 {
        return None;
    }
    let ts: f64 = t[0].parse().ok()?;
    let ch: u32 = t[1].parse().ok()?;
    let (id, ext) = parse_id(t[2])?;
    if !t[3].eq_ignore_ascii_case("rx") && !t[3].eq_ignore_ascii_case("tx") {
        return None;
    }
    if !t[4].eq_ignore_ascii_case("d") {
        return None; // remote frame
    }
    let n: usize = t[5].parse().ok()?;
    let data: Vec<u8> = t[6..].iter().take(n.min(8)).map(|b| u8::from_str_radix(b, 16).ok()).collect::<Option<_>>()?;
    Some((ts, LogFrame { t_us: 0, bus: bus_from_index(ch.saturating_sub(1), swap), id, ext, tx: false, data }))
}

// ------------------------------------------------------------------------------------------------- replay

/// Plays a log into the cluster in (emulated) real time: every frame is injected into the FlexCAN controller of its bus at `t0 + t_us`.
#[derive(Clone)]
pub struct Replay {
    pub log: Arc<CanLog>,
    idx: usize,
    t0_ips: u64,
    pub looped: bool,
    pub done: bool,
    pub injected: u64,
    pub rejected: u64,
    /// per-bus injected frame counters (A = MS-CAN, D = HS-CAN)
    pub injected_ms: u64,
    pub injected_hs: u64,
    /// time (fIPS cycles) of the last frame the log supplied for each (bus, id); the feeder fills the gaps (see `scenario::Feeder`)
    pub last_seen: HashMap<(u8, u32), u64>,
}

impl Replay {
    pub fn start(log: Arc<CanLog>, now_ips: u64, looped: bool) -> Replay {
        Replay { log, idx: 0, t0_ips: now_ips, looped, done: false, injected: 0, rejected: 0, injected_ms: 0, injected_hs: 0, last_seen: HashMap::new() }
    }
    fn due_ips(&self, i: usize) -> u64 {
        self.t0_ips.saturating_add(self.log.frames[i].t_us.saturating_mul(IPS_PER_US))
    }
    /// time (fIPS cycles) of the next frame, u64::MAX when finished
    pub fn next_due(&self) -> u64 {
        if self.done || self.idx >= self.log.frames.len() { u64::MAX } else { self.due_ips(self.idx) }
    }
    pub fn position_us(&self, now_ips: u64) -> u64 {
        (now_ips.saturating_sub(self.t0_ips) / IPS_PER_US).min(self.log.duration_us())
    }
    fn inject(&mut self, i: usize, now: u64, bus: &mut SysBus) {
        let f = &self.log.frames[i];
        if f.tx {
            return;
        }
        let idx = if f.bus == b'A' { 0 } else { 1 };
        let ok = bus.can[idx].rx_frame(f.id, &f.data, f.ext, false, now);
        self.last_seen.insert((f.bus, f.id), now);
        self.injected += 1;
        if f.bus == b'A' { self.injected_ms += 1 } else { self.injected_hs += 1 }
        if !ok {
            self.rejected += 1;
        }
    }
    pub fn inject_due(&mut self, now: u64, bus: &mut SysBus) {
        while !self.done {
            if self.idx >= self.log.frames.len() {
                if self.looped {
                    // restart after the last frame (+ a short gap)
                    self.t0_ips = self.t0_ips.saturating_add((self.log.duration_us() + 20_000) * IPS_PER_US);
                    self.idx = 0;
                    if self.due_ips(0) > now {
                        break;
                    }
                } else {
                    self.done = true;
                    break;
                }
            }
            if self.due_ips(self.idx) > now {
                break;
            }
            self.inject(self.idx, now, bus);
            self.idx += 1;
        }
    }
    /// Jump to `us` from the start of the log. The latest frame of every (bus, id) before that point is injected at once, so the cluster has the
    /// vehicle state of that moment.
    pub fn seek(&mut self, us: u64, now: u64, bus: &mut SysBus) {
        self.done = false;
        self.idx = self.log.frames.partition_point(|f| f.t_us < us);
        self.t0_ips = now.saturating_sub(us.saturating_mul(IPS_PER_US));
        let mut last: HashMap<(u8, u32), usize> = HashMap::new();
        for (i, f) in self.log.frames[..self.idx].iter().enumerate() {
            if !f.tx {
                last.insert((f.bus, f.id), i);
            }
        }
        let mut order: Vec<usize> = last.into_values().collect();
        order.sort_unstable();
        for i in order {
            self.inject(i, now, bus);
        }
    }
}

/// Decode the bytes of a log file: UTF-16 (BOM FF FE or FE FF) or UTF-8 (optional BOM).
pub fn decode_text(bytes: &[u8]) -> String {
    let utf16 = |b: &[u8], be: bool| -> String {
        let units: Vec<u16> = b.chunks_exact(2).map(|c| if be { u16::from_be_bytes([c[0], c[1]]) } else { u16::from_le_bytes([c[0], c[1]]) }).collect();
        String::from_utf16_lossy(&units)
    };
    if bytes.starts_with(&[0xFF, 0xFE]) {
        utf16(&bytes[2..], false)
    } else if bytes.starts_with(&[0xFE, 0xFF]) {
        utf16(&bytes[2..], true)
    } else {
        String::from_utf8_lossy(bytes.strip_prefix(&[0xEF, 0xBB, 0xBF]).unwrap_or(bytes)).into_owned()
    }
}

/// Bus of a line prefix in the timer format: `H:` / `L:`. Default: `H` = MS-CAN, `L` = HS-CAN (`L` carries the cluster's HS-CAN
/// messages, e.g. 0x048 / 0x078 / 0x084); `swap` inverts it.
fn timer_bus(prefix: u8, swap: bool) -> Option<u8> {
    let bus = match prefix.to_ascii_uppercase() {
        b'H' => b'A',
        b'L' => b'D',
        _ => return None,
    };
    Some(if swap { if bus == b'A' { b'D' } else { b'A' } } else { bus })
}

/// Timer format: `H: 364 7F 00 00 00 00 00 03 00\tTimer: 53` (one line per frame, timer in ms, blank lines between bursts).
/// A timer that goes backwards starts a new recording segment: it is appended after the previous one (100 ms gap).
/// A frame without a timer keeps the time of the previous frame. Returns the log and a short note about what was found.
fn parse_timer(text: &str, swap: bool) -> Result<(CanLog, String), String> {
    let mut frames: Vec<LogFrame> = Vec::new();
    let (mut seg_offset_us, mut seg_end_us, mut last_ms): (u64, u64, Option<u64>) = (0, 0, None);
    let (mut cur_us, mut untimed, mut restarts, mut bad) = (0u64, 0usize, 0usize, 0usize);
    for raw in text.lines() {
        let line = raw.trim().trim_start_matches('\u{feff}');
        if line.is_empty() {
            continue;
        }
        let bytes = line.as_bytes();
        let bus = match (bytes.get(1), timer_bus(bytes[0], swap)) {
            (Some(b':'), Some(bus)) => bus,
            _ => {
                bad += 1;
                continue;
            }
        };
        let (head, timer) = match line.split_once("Timer:") {
            Some((h, t)) => (h, t.trim().parse::<u64>().ok()),
            None => (line, None),
        };
        let mut it = head[2..].split_whitespace();
        let (id_tok, data_toks) = (it.next(), it.collect::<Vec<_>>());
        let Some((id, ext)) = id_tok.and_then(parse_id) else {
            bad += 1;
            continue;
        };
        let Some(data) = parse_hex_bytes(&data_toks.concat()) else {
            bad += 1;
            continue;
        };
        match timer {
            Some(ms) => {
                if last_ms.map_or(false, |l| ms < l) {
                    restarts += 1;
                    seg_offset_us = seg_end_us + 100_000;
                }
                last_ms = Some(ms);
                cur_us = seg_offset_us + ms * 1000;
                seg_end_us = seg_end_us.max(cur_us);
            }
            None => untimed += 1,
        }
        frames.push(LogFrame { t_us: cur_us, bus, id, ext, tx: false, data });
    }
    if frames.is_empty() {
        return Err("no frames parsed (timer format)".into());
    }
    let (hs, ms) = (frames.iter().filter(|f| f.bus == b'D').count(), frames.iter().filter(|f| f.bus == b'A').count());
    let note = format!(
        "timer format: {} frames (HS-CAN {hs}, MS-CAN {ms}), {} untimed (kept at the previous time), {} timer restart(s) joined as new segments, {bad} lines skipped",
        frames.len(),
        untimed,
        restarts
    );
    Ok((CanLog { frames }, note))
}

impl CanLog {
    /// Parse the raw bytes of a log file (any supported encoding, see `decode_text`).
    pub fn parse_bytes(bytes: &[u8], swap: bool) -> Result<CanLog, String> {
        Self::parse(&decode_text(bytes), swap)
    }

    /// Like `parse_bytes`, also returning a note for the timer format (empty for the other formats).
    pub fn parse_bytes_noted(bytes: &[u8], swap: bool) -> Result<(CanLog, String), String> {
        let text = decode_text(bytes);
        let first = text.lines().map(|l| l.trim().trim_start_matches('\u{feff}')).find(|l| !l.is_empty());
        if first.map_or(false, |l| l.len() > 1 && l.as_bytes()[1] == b':' && timer_bus(l.as_bytes()[0], swap).is_some()) {
            return parse_timer(&text, swap);
        }
        Ok((Self::parse(&text, swap)?, String::new()))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn candump_l_two_buses() {
        let t = "(100.000000) can0 048#0000000007000000\n(100.010000) can1 2E3#02\n(100.020000) can0 1ABCDE12#11\n";
        let l = CanLog::parse(t, false).unwrap();
        assert_eq!(l.frames.len(), 3);
        assert_eq!((l.frames[0].bus, l.frames[0].id, l.frames[0].t_us), (b'D', 0x048, 0));
        assert_eq!((l.frames[1].bus, l.frames[1].t_us), (b'A', 10_000));
        assert!(l.frames[2].ext);
        let l2 = CanLog::parse(t, true).unwrap();
        assert_eq!(l2.frames[0].bus, b'A');
    }

    #[test]
    fn names_and_roundtrip() {
        let t = "(0.000000) hs 048#00\n(0.001000) ms 2E3#02\n(0.002000) ms_tx 4CE#0E\n";
        let l = CanLog::parse(t, false).unwrap();
        assert_eq!((l.frames[1].bus, l.frames[2].bus, l.frames[2].tx), (b'A', b'A', true));
        assert_eq!(l.to_text(true), t);
        assert_eq!(l.rx_ids().len(), 2);
    }

    #[test]
    fn classic_savvy_asc() {
        let c = CanLog::parse("(1.000000)  can0  123   [3]  11 22 33\n(1.5)  can1  2E3   [1]  02\n", false).unwrap();
        assert_eq!((c.frames[0].data.clone(), c.frames[1].bus, c.frames[1].t_us), (vec![0x11, 0x22, 0x33], b'A', 500_000));
        let s = "Time Stamp,ID,Extended,Dir,Bus,LEN,D1,D2,D3,D4,D5,D6,D7,D8\n1000000,00000048,false,Rx,0,2,AA,BB,,,,,,\n1010000,000002E3,false,Rx,1,1,02,,,,,,,\n";
        let s = CanLog::parse(s, false).unwrap();
        assert_eq!((s.frames[0].id, s.frames[0].data.clone(), s.frames[1].bus, s.frames[1].t_us), (0x48, vec![0xAA, 0xBB], b'A', 10_000));
        let a = "date Thu Jan 1 2026\nbase hex  timestamps absolute\n   0.000000 1  48  Rx   d 2 AA BB\n   0.010000 2  2E3  Rx   d 1 02  Length = 0\n";
        let a = CanLog::parse(a, false).unwrap();
        assert_eq!((a.frames[0].bus, a.frames[1].bus, a.frames[1].t_us), (b'D', b'A', 10_000));
    }

    #[test]
    fn errors() {
        assert!(CanLog::parse("hello\nworld\n", false).is_err());
    }

    #[test]
    fn timer_format_both_encodings_restart_and_untimed() {
        let text = "H: 364 7F 00 00 00 00 00 03 00	Timer: 53
L: 048 00 00 00 07 00 00 00 00	Timer: 84

L: 06B 03 D1 00 03 81 40 3F 00
H: 2ED 00 B7 40 84 FC 25 00 00	Timer: 90
H: 2ED 00 B7 40 84 FC 25 00 00	Timer: 35
";
        let mut bytes = vec![0xFF, 0xFE];
        for u in text.encode_utf16() { bytes.extend_from_slice(&u.to_le_bytes()); }
        let (l, note) = CanLog::parse_bytes_noted(&bytes, false).unwrap();
        assert_eq!(l.frames.len(), 5, "{note}");
        // H = MS-CAN, L = HS-CAN by default
        assert_eq!((l.frames[0].bus, l.frames[0].id, l.frames[0].t_us), (b'A', 0x364, 53_000));
        assert_eq!((l.frames[1].bus, l.frames[1].id, l.frames[1].t_us), (b'D', 0x048, 84_000));
        // the untimed frame keeps the previous time
        assert_eq!(l.frames[2].t_us, 84_000);
        assert_eq!(l.frames[3].t_us, 90_000);
        // the timer went back to 35 ms: new segment after the old end (90 ms) + 100 ms gap
        assert_eq!(l.frames[4].t_us, 90_000 + 100_000 + 35_000);
        assert!(note.contains("1 untimed") && note.contains("1 timer restart"), "{note}");
        // UTF-8 with BOM, swap inverts the buses
        let mut b8 = vec![0xEF, 0xBB, 0xBF];
        b8.extend_from_slice(text.as_bytes());
        let (l8, _) = CanLog::parse_bytes_noted(&b8, true).unwrap();
        assert_eq!(l8.frames[0].bus, b'D');
        assert_eq!(l8.frames.len(), 5);
    }
}
