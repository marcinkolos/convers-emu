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
}

impl Replay {
    pub fn start(log: Arc<CanLog>, now_ips: u64, looped: bool) -> Replay {
        Replay { log, idx: 0, t0_ips: now_ips, looped, done: false, injected: 0, rejected: 0, injected_ms: 0, injected_hs: 0 }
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
}
