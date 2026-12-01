//! MAC7100 peripheral models (register level), ported from the validated Python models (emu/ipc/devices.py).
//! All times are in fIPS cycles (fsys / 2). Register values are logical big-endian values.

pub const SRC_CRG: usize = 18;
pub const SRC_ATD: usize = 59;
pub const SRC_I2C: usize = 36;
pub const SRC_DSPI_A: usize = 37;

#[inline]
fn bytes_read(b: &[u8], off: usize, size: usize) -> u32 {
    let mut v = 0u32;
    for i in 0..size {
        v = (v << 8) | *b.get(off + i).unwrap_or(&0) as u32;
    }
    v
}
#[inline]
fn bytes_write(b: &mut [u8], off: usize, size: usize, val: u32) {
    for i in 0..size {
        if let Some(x) = b.get_mut(off + i) {
            *x = (val >> (8 * (size - 1 - i))) as u8;
        }
    }
}

// ------------------------------------------------------------------------------------------------- RegBank
/// Fallback for modules without a model: plain memory (accesses are counted so hot spots can be found).
#[derive(Clone)]
pub struct RegBank {
    pub mem: Vec<u8>,
    pub reads: u64,
    pub writes: u64,
}
impl RegBank {
    pub fn new() -> Self {
        RegBank { mem: vec![0; 0x4000], reads: 0, writes: 0 }
    }
    pub fn read(&mut self, off: usize, size: usize) -> u32 {
        self.reads += 1;
        bytes_read(&self.mem, off, size)
    }
    pub fn write(&mut self, off: usize, size: usize, val: u32) {
        self.writes += 1;
        bytes_write(&mut self.mem, off, size, val)
    }
}

// ------------------------------------------------------------------------------------------------- CRG
#[derive(Clone)]
pub struct Crg {
    pub r: [u8; 16],
    lock_at: Option<u64>,
}
impl Crg {
    pub const LOCK_DELAY: u64 = 200;
    pub fn new() -> Self {
        let mut r = [0u8; 16];
        r[3] = 0x40; // PORF
        r[6] = 0xF1; // PLLCTL
        Crg { r, lock_at: None }
    }
    fn update_lock(&mut self, now: u64) {
        if let Some(t) = self.lock_at {
            if now >= t && self.r[3] & 0x08 == 0 {
                self.r[3] |= 0x08 | 0x04 | 0x10; // LOCK | TRACK | LOCKIF
            }
        }
    }
    fn rb(&mut self, off: usize, now: u64) -> u8 {
        if off == 3 {
            self.update_lock(now);
        }
        *self.r.get(off).unwrap_or(&0)
    }
    fn wb(&mut self, off: usize, v: u8, now: u64) {
        match off {
            0 | 1 | 6 => {
                self.r[off] = v;
                self.r[3] &= !0x0C;
                self.lock_at = Some(now + Self::LOCK_DELAY);
            }
            3 => self.r[3] &= !(v & 0xF2),
            5 => {
                self.update_lock(now);
                let mut v = v;
                if v & 0x80 != 0 && self.r[3] & 0x08 == 0 {
                    v &= 0x7F;
                }
                self.r[5] = v;
            }
            _ => {
                if off < 16 {
                    self.r[off] = v
                }
            }
        }
    }
    pub fn read(&mut self, off: usize, size: usize, now: u64) -> u32 {
        let mut v = 0;
        for i in 0..size {
            v = (v << 8) | self.rb(off + i, now) as u32;
        }
        v
    }
    pub fn write(&mut self, off: usize, size: usize, val: u32, now: u64) {
        for i in 0..size {
            self.wb(off + i, (val >> (8 * (size - 1 - i))) as u8, now);
        }
    }
    pub fn next_event(&self) -> Option<u64> {
        match self.lock_at {
            Some(t) if self.r[3] & 0x08 == 0 => Some(t),
            _ => None,
        }
    }
    pub fn irq(&mut self, now: u64) -> u64 {
        self.update_lock(now);
        let mut m = 0;
        if self.r[3] & 0x10 != 0 && self.r[4] & 0x10 != 0 {
            m |= 1 << SRC_CRG;
        }
        if self.r[3] & 0x02 != 0 && self.r[4] & 0x02 != 0 {
            m |= 1 << SRC_CRG;
        }
        m
    }
}

// ------------------------------------------------------------------------------------------------- PIT
#[derive(Clone)]
pub struct Pit {
    pub tlval: [u32; 11],
    start: [u64; 11],
    period: [u64; 11],
    pub flags: u32,
    pub inten: u32,
    pub intsel: u32,
    pub pien: u32,
    pub ctrl: u32,
    last_sync: u64,
}
impl Pit {
    pub fn new() -> Self {
        Pit { tlval: [0; 11], start: [0; 11], period: [1; 11], flags: 0, inten: 0, intsel: 1, pien: 0, ctrl: 0x0100_0000, last_sync: u64::MAX }
    }
    fn sync(&mut self, now: u64) {
        if self.ctrl & 0x0100_0000 != 0 || now == self.last_sync {
            return;
        }
        self.last_sync = now;
        for n in 1..11 {
            if self.pien & (1 << n) != 0 {
                let p = self.period[n];
                if now >= self.start[n] && now - self.start[n] >= p {
                    let k = (now - self.start[n]) / p;
                    self.start[n] += k * p;
                    if n <= 4 {
                        self.flags |= 1 << n;
                    }
                }
            }
        }
        // RTI (timer 0)
        if self.pien & 1 != 0 {
            let p = self.period[0];
            if now >= self.start[0] && now - self.start[0] >= p {
                let k = (now - self.start[0]) / p;
                self.start[0] += k * p;
                self.flags |= 1;
            }
        }
    }
    fn rd32(&mut self, o: usize, now: u64) -> u32 {
        match o {
            0..=0x2B => self.tlval[o / 4],
            0x80..=0xAB => {
                let n = (o - 0x80) / 4;
                if self.pien & (1 << n) != 0 && self.ctrl & 0x0100_0000 == 0 {
                    let p = self.period[n];
                    let el = now.saturating_sub(self.start[n]) % p;
                    (p.saturating_sub(1 + el)) as u32 & 0xFF_FFFF
                } else {
                    self.tlval[n]
                }
            }
            0x100 => self.flags,
            0x104 => self.inten,
            0x108 => self.intsel,
            0x10C => self.pien,
            0x110 => self.ctrl,
            _ => 0,
        }
    }
    pub fn read(&mut self, off: usize, size: usize, now: u64) -> u32 {
        self.sync(now);
        let v = self.rd32(off & !3, now);
        let shift = 8 * (4 - size - (off & 3));
        (v >> shift) & if size == 4 { u32::MAX } else { (1u32 << (8 * size)) - 1 }
    }
    pub fn write(&mut self, off: usize, size: usize, val: u32, now: u64) {
        self.sync(now);
        let o = off & !3;
        let shift = 8 * (4 - size - (off & 3));
        let mask: u32 = (if size == 4 { u32::MAX } else { (1u32 << (8 * size)) - 1 }) << shift;
        let cur = self.rd32(o, now);
        let new = (cur & !mask) | ((val << shift) & mask);
        match o {
            0..=0x2B => {
                let n = o / 4;
                self.tlval[n] = new & 0xFF_FFFF;
                self.period[n] = (self.tlval[n] as u64 + 1).max(1);
            }
            0x100 => self.flags &= !(val << shift) & 0x1F,
            0x104 => self.inten = new & 0x1F,
            0x108 => self.intsel = new & 0x1F,
            0x10C => {
                let old = self.pien;
                self.pien = new & 0x7FF;
                for n in 0..11 {
                    if self.pien & (1 << n) != 0 && old & (1 << n) == 0 {
                        self.start[n] = now;
                        self.period[n] = (self.tlval[n] as u64 + 1).max(1);
                    }
                }
            }
            0x110 => {
                let was_off = self.ctrl & 0x0100_0000 != 0;
                self.ctrl = new;
                if was_off && new & 0x0100_0000 == 0 {
                    for n in 1..11 {
                        if self.pien & (1 << n) != 0 {
                            self.start[n] = now;
                        }
                    }
                }
            }
            _ => {}
        }
    }
    pub fn next_event(&self, now: u64) -> Option<u64> {
        if self.ctrl & 0x0100_0000 != 0 {
            return None;
        }
        let mut best: Option<u64> = None;
        for n in 0..5 {
            if self.pien & (1 << n) != 0 && (self.inten >> n) & 1 != 0 {
                let p = self.period[n];
                let mut t = self.start[n] + p;
                if t <= now {
                    t += ((now - t) / p + 1) * p;
                }
                best = Some(best.map_or(t, |b| b.min(t)));
            }
        }
        best
    }
    pub fn irq(&mut self, now: u64) -> u64 {
        self.sync(now);
        let mut m = 0;
        for n in 1..5 {
            if (self.flags >> n) & 1 != 0 && (self.inten >> n) & 1 != 0 && (self.intsel >> n) & 1 != 0 {
                m |= 1 << (18 + n);
            }
        }
        if self.flags & 1 != 0 && self.inten & 1 != 0 {
            m |= 1 << 22;
        }
        m
    }
}

// ------------------------------------------------------------------------------------------------- INTC
#[derive(Clone)]
pub struct Intc {
    pub imr: u64,
    pub frc: u64,
    pub iconfig: u8,
    pub clmask: u8,
    pub slmask: u8,
    pub icr: [u8; 64],
    pub ipr: u64,
}
impl Intc {
    pub fn new() -> Self {
        Intc { imr: u64::MAX, frc: 0, iconfig: 0xA0, clmask: 0x1F, slmask: 0x1F, icr: [0; 64], ipr: 0 }
    }
    fn pick(&self, want_fiq: bool) -> Option<(u8, usize)> {
        let cl = self.clmask & 0x1F;
        let thr: i32 = if cl == 0x1F {
            -1
        } else if cl <= 0xE {
            cl as i32
        } else {
            return None;
        };
        let req = (self.ipr & !self.imr) | self.frc;
        if req == 0 {
            return None;
        }
        let fdef = (self.iconfig & 0x1F) as i32;
        let mut best: Option<(u8, usize)> = None;
        for s in 0..64usize {
            if (req >> s) & 1 != 0 {
                let lvl = self.icr[s] & 0xF;
                if lvl as i32 > thr {
                    let is_fiq = fdef <= 0xF && lvl as i32 >= fdef;
                    if is_fiq == want_fiq && best.map_or(true, |b| (lvl, s) > b) {
                        best = Some((lvl, s));
                    }
                }
            }
        }
        best
    }
    pub fn fiq_pending(&self) -> bool {
        self.pick(true).is_some()
    }
    pub fn irq_pending(&self) -> bool {
        self.pick(false).is_some()
    }
    fn iack(&mut self, fiq: bool) -> u8 {
        match self.pick(fiq) {
            None => 63,
            Some((lvl, s)) => {
                if self.iconfig & 0x20 != 0 {
                    self.slmask = self.clmask;
                    self.clmask = lvl;
                }
                (64 + s) as u8
            }
        }
    }
    fn rb(&mut self, off: usize) -> u8 {
        let (w, b) = (off & !3, off & 3);
        let word64 = |v: u64, hi: bool| -> u8 { (((if hi { v >> 32 } else { v & 0xFFFF_FFFF }) as u32) >> (8 * (3 - b))) as u8 };
        match w {
            0x0 => word64(self.ipr, true),
            0x4 => word64(self.ipr, false),
            0x8 => word64(self.imr, true),
            0xC => word64(self.imr, false),
            0x10 => word64(self.frc, true),
            0x14 => word64(self.frc, false),
            _ => match off {
                0x1B => self.iconfig,
                0x1E => self.clmask,
                0x1F => self.slmask,
                0x40..=0x7F => self.icr[off - 0x40],
                0xEC => self.iack(false),
                0xF0 => self.iack(true),
                _ => 0,
            },
        }
    }
    fn wb(&mut self, off: usize, v: u8) {
        let (w, b) = (off & !3, off & 3);
        match w {
            0x8 | 0xC | 0x10 | 0x14 => {
                let hi = w == 0x8 || w == 0x10;
                let sh = (if hi { 32 } else { 0 }) + 8 * (3 - b);
                let tgt = if w <= 0xC { &mut self.imr } else { &mut self.frc };
                *tgt = (*tgt & !(0xFFu64 << sh)) | ((v as u64) << sh);
            }
            _ => match off {
                0x1B => self.iconfig = v,
                0x1C => {
                    if v & 0x40 != 0 {
                        self.imr = u64::MAX
                    } else {
                        self.imr |= 1u64 << (v & 0x3F)
                    }
                }
                0x1D => {
                    if v & 0x40 != 0 {
                        self.imr = 0
                    } else {
                        self.imr &= !(1u64 << (v & 0x3F))
                    }
                }
                0x1E => self.clmask = v & 0x1F,
                0x1F => self.slmask = v & 0x1F,
                0x40..=0x7F => self.icr[off - 0x40] = v & 0xF,
                _ => {}
            },
        }
    }
    pub fn read(&mut self, off: usize, size: usize) -> u32 {
        if size == 1 {
            match off {
                0x1F => return self.slmask as u32,
                0x1E => return self.clmask as u32,
                _ => {}
            }
        }
        let mut v = 0;
        for i in 0..size {
            v = (v << 8) | self.rb(off + i) as u32;
        }
        v
    }
    pub fn write(&mut self, off: usize, size: usize, val: u32) {
        if size == 1 && off == 0x1E {
            self.clmask = (val & 0x1F) as u8;
            return;
        }
        for i in 0..size {
            self.wb(off + i, (val >> (8 * (size - 1 - i))) as u8);
        }
    }
}

// ------------------------------------------------------------------------------------------------- ATD
#[derive(Clone)]
pub struct Atd {
    pub r: [u8; 16],
    mode: u8,
    intr: u8,
    flag: u8,
    cw: u32,
    rr: u32,
    busy_until: Option<u64>,
    running_cw: Option<u32>,
    queued_cw: Option<u32>,
}
impl Atd {
    pub fn new() -> Self {
        Atd { r: [0; 16], mode: 0x80, intr: 0, flag: 0x10, cw: 0, rr: 0, busy_until: None, running_cw: None, queued_cw: None }
    }
    fn conv_cycles(&self, cw: u32) -> u64 {
        let pres = (self.r[2] & 0x7F) as u64;
        let div = (2 * (pres + 1)).max(2);
        let sample = [2u64, 4, 8, 16][((cw >> 25) & 3) as usize];
        let bits = if (cw >> 23) & 1 != 0 { 8 } else { 10 };
        div * (2 + sample + bits)
    }
    fn finish(&mut self, adc: &[u16; 16], now_done: u64) {
        let cw = self.running_cw.unwrap();
        let ch = ((cw >> 16) & 0xF) as usize;
        let mut raw: u32 = if (cw >> 30) & 1 != 0 {
            match ch {
                4 => 1023,
                5 => 0,
                6 => 512,
                _ => 0,
            }
        } else {
            adc[ch] as u32
        };
        if (cw >> 23) & 1 != 0 {
            raw >>= 2;
        }
        let mut res = raw & 0x3FF;
        if ((cw >> 21) & 3) >= 2 {
            res = (res << 6) & 0xFFFF;
        }
        self.rr = (cw & 0xFFFF_0000) | res;
        if (cw >> 29) & 1 != 0 {
            self.flag |= 0x01;
        }
        if ((cw >> 27) & 3) == 1 {
            self.flag |= 0x02;
        }
        self.running_cw = None;
        self.busy_until = None;
        if let Some(nxt) = self.queued_cw {
            if ((cw >> 27) & 3) != 1 {
                self.queued_cw = None;
                self.begin(nxt, now_done);
            }
        }
        self.flags_dynamic();
    }
    fn begin(&mut self, cw: u32, t: u64) {
        if ((cw >> 27) & 3) == 0 {
            self.running_cw = None;
            self.busy_until = None;
            self.queued_cw = None;
            return;
        }
        self.running_cw = Some(cw);
        self.busy_until = Some(t + self.conv_cycles(cw));
    }
    fn flags_dynamic(&mut self) {
        self.flag &= !0x30;
        if self.queued_cw.is_some() {
            self.flag |= 0x20;
        }
        if self.running_cw.is_none() && self.queued_cw.is_none() {
            self.flag |= 0x10;
        }
    }
    pub fn sync(&mut self, now: u64, adc: &[u16; 16]) {
        while let Some(t) = self.busy_until {
            if now < t {
                break;
            }
            self.finish(adc, t);
        }
    }
    fn submit(&mut self, cw: u32, now: u64) {
        if self.mode & 0x80 != 0 {
            return;
        }
        if ((cw >> 27) & 3) == 0 || self.running_cw.is_none() {
            self.begin(cw, now);
        } else {
            self.queued_cw = Some(cw);
        }
        self.flags_dynamic();
    }
    fn rb(&mut self, off: usize) -> u8 {
        match off {
            3 => self.mode,
            0xE => self.intr,
            0xF => {
                self.flags_dynamic();
                let v = self.flag;
                if self.mode & 0x30 == 0 {
                    self.flag &= 0x30;
                }
                v
            }
            0x10..=0x13 => (self.cw >> (8 * (0x13 - off))) as u8,
            0x14..=0x17 => (self.rr >> (8 * (0x17 - off))) as u8,
            _ => *self.r.get(off).unwrap_or(&0),
        }
    }
    pub fn read(&mut self, off: usize, size: usize, now: u64, adc: &[u16; 16]) -> u32 {
        self.sync(now, adc);
        let mut v = 0;
        for i in 0..size {
            v = (v << 8) | self.rb(off + i) as u32;
        }
        v
    }
    pub fn write(&mut self, off: usize, size: usize, val: u32, now: u64, adc: &[u16; 16]) {
        self.sync(now, adc);
        if off == 0x10 && size == 4 {
            self.cw = val;
            self.submit(val, now);
            return;
        }
        for i in 0..size {
            let o = off + i;
            let v = (val >> (8 * (size - 1 - i))) as u8;
            match o {
                3 => self.mode = v,
                0xE => self.intr = v & 0x3F,
                0x10..=0x13 => {
                    let sh = 8 * (0x13 - o);
                    self.cw = (self.cw & !(0xFFu32 << sh)) | ((v as u32) << sh);
                    if o == 0x13 {
                        let cw = self.cw;
                        self.submit(cw, now);
                    }
                }
                _ => {
                    if o < 16 {
                        self.r[o] = v
                    }
                }
            }
        }
    }
    pub fn next_event(&self) -> Option<u64> {
        self.busy_until
    }
    pub fn irq(&mut self, now: u64, adc: &[u16; 16]) -> u64 {
        self.sync(now, adc);
        self.flags_dynamic();
        if (self.flag & self.intr & 0x0F) != 0 || ((self.flag & 0x30) & (self.intr & 0x30)) != 0 {
            1 << SRC_ATD
        } else {
            0
        }
    }
}

// ------------------------------------------------------------------------------------------------- FlexCAN
#[derive(Clone, Debug)]
pub struct CanFrame {
    pub bus: u8, // b'A' / b'D'
    pub id: u32,
    pub ext: bool,
    pub rtr: bool,
    pub dlc: u8,
    pub data: [u8; 8],
    pub mb: u8,
    pub t_ips: u64,
}

/// A frame seen on the bus (for the CAN recorder): `tx` = sent by the cluster, otherwise received by it.
#[derive(Clone, Debug)]
pub struct TapFrame {
    pub t_ips: u64,
    pub bus: u8,
    pub id: u32,
    pub ext: bool,
    pub tx: bool,
    pub dlc: u8,
    pub data: [u8; 8],
}

#[derive(Clone)]
pub struct FlexCan {
    pub bus: u8,
    /// CAN recorder: when on, every frame received (also when no mailbox accepts it) or transmitted is appended to `tap`
    pub tap_on: bool,
    pub tap: Vec<TapFrame>,
    srcs: [usize; 3],
    pub regs: [u32; 0x34 / 4 + 1], // 0:MCR 1:CTRL 2:TIMER 4:RXGMASK 5:RX14 6:RX15 7:ECR 8:ESR 10:IMASK 12:IFLAG
    pub mb: [u8; 0x200],
    tx_due: [Option<u64>; 32],
    timer_off: u32,
    pub running: bool,
}
const CAN_MCR_RESET: u32 = 0xD890_000F;
impl FlexCan {
    pub const TX_DELAY: u64 = 400;
    pub const CYC_PER_TICK: u64 = 4;
    pub fn new(bus: u8, srcs: [usize; 3]) -> Self {
        let mut c = FlexCan { bus, tap_on: false, tap: Vec::new(), srcs, regs: [0; 14], mb: [0; 0x200], tx_due: [None; 32], timer_off: 0, running: false };
        c.reset_regs(true);
        c
    }
    fn reset_regs(&mut self, full: bool) {
        let mdis = self.regs[0] & 0x8000_0000;
        self.regs = [0; 14];
        self.regs[0] = if full { CAN_MCR_RESET } else { (CAN_MCR_RESET & 0x7FFF_FFFF) | mdis };
        self.regs[8] = 0x80; // ESR.IDLE
        self.mcr_update();
    }
    fn mcr_update(&mut self) {
        let mcr = self.regs[0];
        let (mdis, frz, halt) = (mcr & 0x8000_0000 != 0, mcr & 0x4000_0000 != 0, mcr & 0x1000_0000 != 0);
        let frozen = !mdis && frz && halt;
        let notrdy = mdis || frozen;
        let mut m = mcr & !0x0800_0000 & !0x0100_0000;
        if notrdy {
            m |= 0x0800_0000;
        }
        if frozen {
            m |= 0x0100_0000;
        }
        self.regs[0] = m;
        self.running = !notrdy;
    }
    fn timer(&self, now: u64) -> u32 {
        ((now / Self::CYC_PER_TICK) as u32).wrapping_add(self.timer_off) & 0xFFFF
    }
    fn mbw(&self, n: usize, w: usize) -> u32 {
        let o = n * 16 + 4 * w;
        u32::from_be_bytes(self.mb[o..o + 4].try_into().unwrap())
    }
    fn set_mbw(&mut self, n: usize, w: usize, v: u32) {
        let o = n * 16 + 4 * w;
        self.mb[o..o + 4].copy_from_slice(&v.to_be_bytes());
    }
    pub fn sync(&mut self, now: u64, out: &mut Vec<CanFrame>) {
        if !self.running {
            return;
        }
        for n in 0..32 {
            if let Some(t) = self.tx_due[n] {
                if now >= t {
                    self.tx_due[n] = None;
                    self.transmit(n, now, out);
                }
            }
        }
    }
    fn transmit(&mut self, n: usize, now: u64, out: &mut Vec<CanFrame>) {
        let cs = self.mbw(n, 0);
        let code = (cs >> 24) & 0xF;
        if !matches!(code, 0xC | 0xD | 0xE) {
            return;
        }
        let ide = (cs >> 21) & 1 != 0;
        let rtr = (cs >> 20) & 1 != 0;
        let dlc = ((cs >> 16) & 0xF) as u8;
        let idw = self.mbw(n, 1) & 0x1FFF_FFFF;
        let id = if ide { idw } else { (idw >> 18) & 0x7FF };
        let mut data = [0u8; 8];
        data.copy_from_slice(&self.mb[n * 16 + 8..n * 16 + 16]);
        if self.tap_on && !rtr {
            self.tap.push(TapFrame { t_ips: now, bus: self.bus, id, ext: ide, tx: true, dlc: dlc.min(8), data });
        }
        out.push(CanFrame { bus: self.bus, id, ext: ide, rtr, dlc, data, mb: n as u8, t_ips: now });
        let ncode = if code == 0xC && !rtr { 0x8 } else if code == 0xC { 0x4 } else { 0xA };
        let ncs = (cs & !0x0F00_0000) | (ncode << 24);
        let ncs = (ncs & 0xFFFF_0000) | self.timer(now);
        self.set_mbw(n, 0, ncs);
        self.regs[12] |= 1 << n;
    }
    /// A frame arrives from the bus. Returns true when a message buffer accepted it.
    pub fn rx_frame(&mut self, id: u32, data: &[u8], ext: bool, rtr: bool, now: u64) -> bool {
        if self.tap_on && !rtr {
            let mut d = [0u8; 8];
            let n = data.len().min(8);
            d[..n].copy_from_slice(&data[..n]);
            self.tap.push(TapFrame { t_ips: now, bus: self.bus, id, ext, tx: false, dlc: n as u8, data: d });
        }
        if !self.running {
            return false;
        }
        let maxmb = (((self.regs[0] & 0x3F) + 1) as usize).min(32);
        let fidw = if ext { id } else { (id & 0x7FF) << 18 };
        for n in 0..maxmb {
            let cs = self.mbw(n, 0);
            let code = (cs >> 24) & 0xF;
            if !matches!(code, 0x4 | 0x2 | 0x6) {
                continue;
            }
            if ((cs >> 21) & 1 != 0) != ext {
                continue;
            }
            let mask = if n < 14 || n > 15 { self.regs[4] } else if n == 14 { self.regs[5] } else { self.regs[6] };
            let cmp: u32 = if ext { 0x1FFF_FFFF } else { 0x1FFC_0000 };
            if (self.mbw(n, 1) ^ fidw) & mask & cmp != 0 {
                continue;
            }
            let ncode = if code == 0x4 { 0x2 } else { 0x6 };
            let dlc = data.len().min(8) as u32;
            let ncs = (ncode << 24) | ((ext as u32) << 21) | ((rtr as u32) << 20) | (dlc << 16) | self.timer(now);
            self.set_mbw(n, 0, ncs);
            let idw = (self.mbw(n, 1) & !0x1FFF_FFFF) | (fidw & 0x1FFF_FFFF);
            self.set_mbw(n, 1, idw);
            let mut d = [0u8; 8];
            d[..data.len().min(8)].copy_from_slice(&data[..data.len().min(8)]);
            self.mb[n * 16 + 8..n * 16 + 16].copy_from_slice(&d);
            self.regs[12] |= 1 << n;
            return true;
        }
        false
    }
    pub fn read(&mut self, off: usize, size: usize, now: u64, out: &mut Vec<CanFrame>) -> u32 {
        self.sync(now, out);
        if off >= 0x80 {
            let o = off - 0x80;
            if o + size > self.mb.len() {
                return 0;
            }
            return bytes_read(&self.mb, o, size);
        }
        let w = (off & !3) / 4;
        let v = if w == 2 {
            if self.running { self.timer(now) } else { self.regs[2] & 0xFFFF }
        } else {
            let v = *self.regs.get(w).unwrap_or(&0);
            if w == 8 {
                self.regs[8] &= !0xFC00;
            }
            v
        };
        let shift = 8 * (4 - size - (off & 3));
        (v >> shift) & if size == 4 { u32::MAX } else { (1u32 << (8 * size)) - 1 }
    }
    pub fn write(&mut self, off: usize, size: usize, val: u32, now: u64, out: &mut Vec<CanFrame>) {
        self.sync(now, out);
        if off >= 0x80 {
            let o = off - 0x80;
            if o + size <= self.mb.len() {
                bytes_write(&mut self.mb, o, size, val);
                let n = o / 16;
                if o % 16 < 4 {
                    let code = (self.mbw(n, 0) >> 24) & 0xF;
                    if matches!(code, 0xC | 0xD | 0xE) {
                        self.tx_due[n] = Some(now + Self::TX_DELAY);
                    } else {
                        self.tx_due[n] = None;
                    }
                }
            }
            return;
        }
        let w = (off & !3) / 4;
        let shift = 8 * (4 - size - (off & 3));
        let mask: u32 = (if size == 4 { u32::MAX } else { (1u32 << (8 * size)) - 1 }) << shift;
        let cur = *self.regs.get(w).unwrap_or(&0);
        let new = (cur & !mask) | ((val << shift) & mask);
        match w {
            0 => {
                let ro = 0x0800_0000 | 0x0100_0000;
                self.regs[0] = (new & !ro) | (cur & ro);
                if new & 0x0200_0000 != 0 {
                    self.reset_regs(false);
                    self.regs[0] &= !0x0200_0000;
                }
                self.mcr_update();
            }
            2 => {
                self.timer_off = (new.wrapping_sub((now / Self::CYC_PER_TICK) as u32)) & 0xFFFF;
                self.regs[2] = new & 0xFFFF;
            }
            12 => self.regs[12] &= !new,
            8 => self.regs[8] &= !(new & 0x7),
            7 => {}
            _ => {
                if w < self.regs.len() {
                    self.regs[w] = new
                }
            }
        }
    }
    pub fn next_event(&self) -> Option<u64> {
        if !self.running {
            return None;
        }
        self.tx_due.iter().flatten().copied().min()
    }
    pub fn irq(&mut self, now: u64, out: &mut Vec<CanFrame>) -> u64 {
        self.sync(now, out);
        let act = self.regs[12] & self.regs[10];
        let mut m = 0;
        if act & !(1 << 14) != 0 {
            m |= 1u64 << self.srcs[0];
        }
        if act & (1 << 14) != 0 {
            m |= 1u64 << self.srcs[1];
        }
        m
    }
}

// ------------------------------------------------------------------------------------------------- DSPI
#[derive(Clone)]
pub struct Dspi {
    mcr: u32,
    tcr: u32,
    ctar: [u32; 6],
    sr_flags: u32,
    rser: u32,
    rx: Vec<u16>,
    tx: Vec<u32>,
    last_pushr: u32,
    pub log: Vec<(u64, u8, u16, u16)>,
}
impl Dspi {
    pub fn new() -> Self {
        Dspi { mcr: 0x4001, tcr: 0, ctar: [0x7800_0000; 6], sr_flags: 0x0200_0000, rser: 0, rx: vec![], tx: vec![], last_pushr: 0, log: vec![] }
    }
    fn sr(&self) -> u32 {
        let mut v = self.sr_flags & 0xFFFF_0000;
        if self.mcr & 1 == 0 {
            v |= 0x4000_0000;
        }
        if !self.rx.is_empty() {
            v |= 0x0002_0000;
        } else {
            v &= !0x0002_0000;
        }
        v | ((self.tx.len().min(4) as u32) << 12) | ((self.rx.len().min(4) as u32) << 4)
    }
    fn rd32(&mut self, o: usize) -> u32 {
        match o {
            0 => self.mcr,
            8 => self.tcr,
            0xC..=0x20 => self.ctar[(o - 0xC) / 4],
            0x2C => self.sr(),
            0x30 => self.rser,
            0x34 => self.last_pushr & 0xFFFF,
            0x38 => {
                if self.rx.is_empty() {
                    0
                } else {
                    self.rx.remove(0) as u32
                }
            }
            _ => 0,
        }
    }
    pub fn read(&mut self, off: usize, size: usize) -> u32 {
        let v = self.rd32(off & !3);
        let shift = 8 * (4 - size - (off & 3));
        (v >> shift) & if size == 4 { u32::MAX } else { (1u32 << (8 * size)) - 1 }
    }
    pub fn write(&mut self, off: usize, size: usize, val: u32, now: u64) {
        let o = off & !3;
        let shift = 8 * (4 - size - (off & 3));
        let mask: u32 = (if size == 4 { u32::MAX } else { (1u32 << (8 * size)) - 1 }) << shift;
        if o == 0x2C {
            self.sr_flags &= !(val << shift);
            return;
        }
        if o == 0x34 {
            let w = if size < 4 { (val << shift) & mask } else { val };
            self.last_pushr = w;
            if self.mcr & 1 != 0 {
                if self.tx.len() < 4 {
                    self.tx.push(w);
                }
            } else {
                self.xfer(w, now);
            }
            return;
        }
        let cur = if o == 0x38 { 0 } else { self.rd32(o) };
        let new = (cur & !mask) | ((val << shift) & mask);
        match o {
            0 => {
                self.mcr = new;
                if new & 0x400 != 0 {
                    self.rx.clear();
                }
                if new & 0x800 != 0 {
                    self.tx.clear();
                }
                if new & 1 == 0 {
                    while !self.tx.is_empty() {
                        let w = self.tx.remove(0);
                        self.xfer(w, now);
                    }
                }
            }
            8 => self.tcr = new,
            0xC..=0x20 => self.ctar[(o - 0xC) / 4] = new,
            0x30 => self.rser = new,
            _ => {}
        }
    }
    fn xfer(&mut self, w: u32, now: u64) {
        let pcs = ((w >> 16) & 0x3F) as u8;
        let data = (w & 0xFFFF) as u16;
        let rxd = 0u16; // gauge-driver stub: status 0 = no busy/fault bits (same as the Python GaugeDriverSlave)
        if self.log.len() < 4096 {
            self.log.push((now, pcs, data, rxd));
        }
        if self.rx.len() < 4 {
            self.rx.push(rxd);
        }
        self.sr_flags |= 0x8000_0000;
        if w & 0x0800_0000 != 0 {
            self.sr_flags |= 0x1000_0000;
        }
    }
    pub fn irq(&self) -> u64 {
        if self.sr() & self.rser & 0x9A02_0000 != 0 { 1 << SRC_DSPI_A } else { 0 }
    }
}

// ------------------------------------------------------------------------------------------------- I2C + 24C16
#[derive(Clone)]
pub struct I2c {
    ibad: u8,
    ibfd: u8,
    ibcr: u8,
    tcf: u8,
    ibb: u8,
    ibif: u8,
    ibal: u8,
    rxak: u8,
    state: u8, // 0 idle 1 addr 2 word 3 write 4 read
    slave_ok: bool,
    blk: u32,
    ptr: usize,
    rxbyte: u8,
    done_at: Option<u64>,
    pending_rxak: u8,
    pub eeprom: Vec<u8>,
    pub writes: Vec<(usize, u8)>,
}
impl I2c {
    pub fn new(eeprom: Vec<u8>) -> Self {
        I2c { ibad: 0, ibfd: 0, ibcr: 0x80, tcf: 1, ibb: 0, ibif: 0, ibal: 0, rxak: 0, state: 0, slave_ok: false, blk: 0, ptr: 0, rxbyte: 0xFF, done_at: None, pending_rxak: 0, eeprom, writes: vec![] }
    }
    fn scl_divider(&self) -> u64 {
        let ibc = self.ibfd as u64;
        let mul = [1u64, 2, 4, 4][(ibc >> 6) as usize];
        let pre = ((ibc >> 3) & 7) as usize;
        let scl2tap = [4u64, 4, 6, 6, 14, 30, 62, 126][pre];
        let tap2tap = [1u64, 2, 4, 8, 16, 32, 64, 128][pre];
        let scl_tap = [5u64, 6, 7, 8, 9, 10, 12, 15][(ibc & 7) as usize];
        mul * 2 * (scl2tap + (scl_tap - 1) * tap2tap + 2)
    }
    fn begin_byte(&mut self, rxak: u8, now: u64) {
        self.tcf = 0;
        self.pending_rxak = rxak;
        self.done_at = Some(now + 9 * self.scl_divider());
    }
    fn sync(&mut self, now: u64) {
        if let Some(t) = self.done_at {
            if now >= t {
                self.done_at = None;
                self.tcf = 1;
                self.ibif = 1;
                self.rxak = self.pending_rxak;
            }
        }
    }
    fn ibsr(&self) -> u8 {
        (self.tcf << 7) | (self.ibb << 5) | (self.ibal << 4) | (self.ibif << 1) | self.rxak
    }
    fn rb(&mut self, off: usize, now: u64) -> u8 {
        match off {
            0 => self.ibad,
            1 => self.ibfd,
            2 => self.ibcr,
            3 => self.ibsr(),
            4 => {
                let v = self.rxbyte;
                if self.state == 4 && self.slave_ok && self.tcf != 0 {
                    self.rxbyte = self.eeprom[self.ptr % 2048];
                    self.ptr = (self.ptr + 1) % 2048;
                    self.begin_byte(0, now);
                }
                v
            }
            _ => 0,
        }
    }
    fn wb(&mut self, off: usize, v: u8, now: u64) {
        match off {
            0 => self.ibad = v,
            1 => self.ibfd = v,
            2 => {
                let old = self.ibcr;
                self.ibcr = v & !0x04;
                if v & 0x80 != 0 {
                    self.ibb = 0;
                    self.state = 0;
                    self.tcf = 1;
                    self.done_at = None;
                    return;
                }
                if v & 0x20 != 0 && old & 0x20 == 0 {
                    self.ibb = 1;
                    self.state = 1;
                    self.tcf = 1;
                } else if v & 0x20 == 0 && old & 0x20 != 0 {
                    self.ibb = 0;
                    self.state = 0;
                }
                if v & 0x04 != 0 && self.ibb != 0 {
                    self.state = 1;
                }
            }
            3 => {
                if v & 0x02 != 0 {
                    self.ibif = 0;
                }
                if v & 0x10 != 0 {
                    self.ibal = 0;
                }
            }
            4 => self.write_data(v, now),
            _ => {}
        }
    }
    fn write_data(&mut self, v: u8, now: u64) {
        let mut rxak = 1u8;
        match self.state {
            1 => {
                self.slave_ok = v & 0xF0 == 0xA0;
                self.blk = ((v >> 1) & 7) as u32;
                rxak = if self.slave_ok { 0 } else { 1 };
                if self.slave_ok {
                    self.state = if v & 1 != 0 { 4 } else { 2 };
                    if v & 1 != 0 {
                        self.ptr = ((self.blk as usize) << 8) | (self.ptr & 0xFF);
                        self.rxbyte = v; // first IBDR read after the address byte is a dummy read
                    }
                }
            }
            2 if self.slave_ok => {
                self.ptr = ((self.blk as usize) << 8) | v as usize;
                self.state = 3;
                rxak = 0;
            }
            3 if self.slave_ok => {
                let a = self.ptr % 2048;
                self.eeprom[a] = v;
                self.writes.push((a, v));
                self.ptr = (self.ptr & !0xF) | ((self.ptr + 1) & 0xF);
                rxak = 0;
            }
            _ => {}
        }
        self.begin_byte(rxak, now);
    }
    pub fn read(&mut self, off: usize, size: usize, now: u64) -> u32 {
        self.sync(now);
        let mut v = 0;
        for i in 0..size {
            v = (v << 8) | self.rb(off + i, now) as u32;
        }
        v
    }
    pub fn write(&mut self, off: usize, size: usize, val: u32, now: u64) {
        self.sync(now);
        for i in 0..size {
            self.wb(off + i, (val >> (8 * (size - 1 - i))) as u8, now);
        }
    }
    pub fn next_event(&self) -> Option<u64> {
        self.done_at
    }
    pub fn irq(&mut self, now: u64) -> u64 {
        self.sync(now);
        if self.ibif != 0 && self.ibcr & 0x40 != 0 { 1 << SRC_I2C } else { 0 }
    }
}

// ------------------------------------------------------------------------------------------------- EIM
/// Chip-select configuration: gives the bus wait states of the external memories.
#[derive(Clone)]
pub struct Eim {
    pub regs: [u32; 0x40],
    /// Cycles per external halfword when the chip select has AA = 0 (the external device terminates the cycle with TA, so WS is not
    /// used).  None = old behaviour (use WS).
    pub ext_ta_cycles: Option<u32>,
}
impl Eim {
    pub fn new() -> Self {
        Eim { regs: [0; 0x40], ext_ta_cycles: None }
    }
    pub fn read(&self, off: usize, size: usize) -> u32 {
        let w = (off & !3) / 4;
        let v = *self.regs.get(w).unwrap_or(&0);
        let shift = 8 * (4 - size - (off & 3));
        (v >> shift) & if size == 4 { u32::MAX } else { (1u32 << (8 * size)) - 1 }
    }
    pub fn write(&mut self, off: usize, size: usize, val: u32) {
        let w = (off & !3) / 4;
        if w < self.regs.len() {
            let shift = 8 * (4 - size - (off & 3));
            let mask: u32 = (if size == 4 { u32::MAX } else { (1u32 << (8 * size)) - 1 }) << shift;
            self.regs[w] = (self.regs[w] & !mask) | ((val << shift) & mask);
        }
    }
    /// Extra cycles (beyond 1) for an external access: 16-bit port => one bus cycle per halfword, each 2 + WS clocks.
    pub fn waits(&self, addr: u32, size: u8) -> u32 {
        for n in 0..3usize {
            let csar = self.regs[0x80 / 4 + 3 * n];
            let csmr = self.regs[0x84 / 4 + 3 * n];
            let cscr = self.regs[0x88 / 4 + 3 * n];
            if csmr & 1 == 0 {
                continue;
            }
            let bam = csmr >> 16;
            let base = csar >> 16;
            if ((addr >> 16) ^ base) & !bam & 0xFFFF == 0 {
                let ws = (cscr >> 10) & 0xF;
                let halves = ((size as u32) + 1) / 2;
                let aa = (cscr >> 8) & 1;
                if aa == 0 {
                    if let Some(c) = self.ext_ta_cycles {
                        return halves * c - 1;
                    }
                }
                return halves * (2 + ws) - 1;
            }
        }
        // unconfigured external space: conservative 16-bit bus, 15 wait states would be absurd; use a modest default
        let halves = ((size as u32) + 1) / 2;
        halves * 4 - 1
    }
}
