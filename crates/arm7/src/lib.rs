//! ARM7TDMI (ARMv4T) interpreter: ARM + Thumb, big-endian memory, banked registers, exceptions, cycle counting.
//!
//! Design goals (see docs/RUST_CORE.md):
//!  * exact ARM7TDMI semantics (no ARMv5 instructions: BLX/CLZ/LDRD... are UNDEFINED, as on the real core),
//!  * every bus access passes the CPU cycle counter so peripherals see precise time,
//!  * interrupts are sampled before each instruction (FIQ/IRQ latency is one instruction, like the real core),
//!  * cycle accounting follows the ARM7TDMI S/N/I rules; wait states come from the `Bus`.
//!
//! Memory is big-endian ("BIGEND" pin high): a word at A is bytes A..A+3 most significant first, instructions too.


/// Memory/peripheral bus seen by the core. Values are logical (already big-endian decoded).
pub trait Bus {
    fn read8(&mut self, addr: u32, now: u64) -> u32;
    fn read16(&mut self, addr: u32, now: u64) -> u32; // addr is 2-aligned
    fn read32(&mut self, addr: u32, now: u64) -> u32; // addr is 4-aligned
    fn write8(&mut self, addr: u32, val: u32, now: u64);
    fn write16(&mut self, addr: u32, val: u32, now: u64);
    fn write32(&mut self, addr: u32, val: u32, now: u64);
    /// Extra wait-state cycles for an access (0 = zero-wait). `seq` = sequential to the previous access.
    fn waits(&self, _addr: u32, _size: u8, _seq: bool) -> u32 {
        0
    }
    /// Interrupt request lines (level), sampled before every instruction.
    fn irq(&self) -> bool {
        false
    }
    fn fiq(&self) -> bool {
        false
    }
}

pub const MODE_USR: u32 = 0x10;
pub const MODE_FIQ: u32 = 0x11;
pub const MODE_IRQ: u32 = 0x12;
pub const MODE_SVC: u32 = 0x13;
pub const MODE_ABT: u32 = 0x17;
pub const MODE_UND: u32 = 0x1B;
pub const MODE_SYS: u32 = 0x1F;

pub const F_N: u32 = 1 << 31;
pub const F_Z: u32 = 1 << 30;
pub const F_C: u32 = 1 << 29;
pub const F_V: u32 = 1 << 28;
pub const F_I: u32 = 1 << 7;
pub const F_F: u32 = 1 << 6;
pub const F_T: u32 = 1 << 5;

fn bank_of(mode: u32) -> usize {
    match mode & 0x1F {
        MODE_FIQ => 1,
        MODE_IRQ => 2,
        MODE_SVC => 3,
        MODE_ABT => 4,
        MODE_UND => 5,
        _ => 0, // USR / SYS
    }
}

#[derive(Clone, Debug)]
pub struct Cpu {
    /// Visible registers of the current mode; r[15] is unused (see `pc`).
    pub r: [u32; 16],
    /// Address of the instruction that will execute next.
    pub pc: u32,
    pub cpsr: u32,
    spsr: [u32; 6],
    /// Banked r13/r14 per mode bank; for FIQ r8..r12 are in `fiq_hi`.
    bank_sp: [u32; 6],
    bank_lr: [u32; 6],
    fiq_hi: [u32; 5],
    usr_hi: [u32; 5],
    pub cycles: u64,
    last_fetch_end: u32,
    /// experiment: divide every instruction's cycle cost by this (rounded up) = a CPU `speedup` times faster relative to the peripherals
    pub speedup: u64,
    pub instrs: u64,
    pub halted_undefined: u64,
}

impl Default for Cpu {
    fn default() -> Self {
        Self::new()
    }
}

#[inline]
fn ror(v: u32, n: u32) -> u32 {
    v.rotate_right(n & 31)
}

impl Cpu {
    pub fn new() -> Self {
        Cpu {
            r: [0; 16],
            pc: 0,
            cpsr: MODE_SVC | F_I | F_F,
            spsr: [0; 6],
            bank_sp: [0; 6],
            bank_lr: [0; 6],
            fiq_hi: [0; 5],
            usr_hi: [0; 5],
            cycles: 0,
            last_fetch_end: 0xFFFF_FFFF,
            speedup: 1,
            instrs: 0,
            halted_undefined: 0,
        }
    }

    // ---------------------------------------------------------------- state helpers
    #[inline]
    pub fn mode(&self) -> u32 {
        self.cpsr & 0x1F
    }
    #[inline]
    pub fn thumb(&self) -> bool {
        self.cpsr & F_T != 0
    }
    #[inline]
    fn flag(&self, f: u32) -> bool {
        self.cpsr & f != 0
    }
    #[inline]
    fn set_flag(&mut self, f: u32, v: bool) {
        if v {
            self.cpsr |= f
        } else {
            self.cpsr &= !f
        }
    }
    fn set_nz(&mut self, v: u32) {
        self.set_flag(F_N, v >> 31 != 0);
        self.set_flag(F_Z, v == 0);
    }

    /// Switch register banks to `new` mode (does not touch CPSR).
    fn switch_bank(&mut self, new: u32) {
        let old = self.cpsr & 0x1F;
        let (ob, nb) = (bank_of(old), bank_of(new));
        if ob == nb {
            return;
        }
        // save current
        self.bank_sp[ob] = self.r[13];
        self.bank_lr[ob] = self.r[14];
        if old == MODE_FIQ {
            self.fiq_hi.copy_from_slice(&self.r[8..13]);
        } else if new == MODE_FIQ {
            self.usr_hi.copy_from_slice(&self.r[8..13]);
        }
        // load new
        if new == MODE_FIQ {
            let hi = self.fiq_hi;
            self.r[8..13].copy_from_slice(&hi);
        } else if old == MODE_FIQ {
            let hi = self.usr_hi;
            self.r[8..13].copy_from_slice(&hi);
        }
        self.r[13] = self.bank_sp[nb];
        self.r[14] = self.bank_lr[nb];
    }

    /// Write CPSR with mode-bank handling.
    pub fn set_cpsr(&mut self, v: u32) {
        let newmode = v & 0x1F;
        self.switch_bank(newmode);
        self.cpsr = v;
    }

    fn has_spsr(&self) -> bool {
        !matches!(self.mode(), MODE_USR | MODE_SYS)
    }
    fn spsr_get(&self) -> u32 {
        if self.has_spsr() {
            self.spsr[bank_of(self.mode())]
        } else {
            self.cpsr
        }
    }
    fn spsr_set(&mut self, v: u32) {
        if self.has_spsr() {
            let b = bank_of(self.mode());
            self.spsr[b] = v;
        }
    }
    /// Read register in "user view" (for LDM/STM with S bit): r13/r14 (and r8-r12 in FIQ) of the USR bank.
    fn user_reg(&self, n: usize) -> u32 {
        let m = self.mode();
        if m == MODE_USR || m == MODE_SYS {
            return self.r[n];
        }
        match n {
            8..=12 if m == MODE_FIQ => self.usr_hi[n - 8],
            13 => self.bank_sp[0],
            14 => self.bank_lr[0],
            _ => self.r[n],
        }
    }
    fn set_user_reg(&mut self, n: usize, v: u32) {
        let m = self.mode();
        if m == MODE_USR || m == MODE_SYS {
            self.r[n] = v;
            return;
        }
        match n {
            8..=12 if m == MODE_FIQ => self.usr_hi[n - 8] = v,
            13 => self.bank_sp[0] = v,
            14 => self.bank_lr[0] = v,
            _ => self.r[n] = v,
        }
    }

    // ---------------------------------------------------------------- exceptions
    fn enter_exception(&mut self, mode: u32, vector: u32, lr: u32, mask_f: bool) {
        let old = self.cpsr;
        self.switch_bank(mode);
        let b = bank_of(mode);
        self.spsr[b] = old;
        self.cpsr = (old & !0x3F) | mode | F_I | if mask_f { F_F } else { old & F_F };
        self.cpsr = (self.cpsr & !F_T) | 0; // ARM state
        self.r[14] = lr;
        self.pc = vector;
        self.last_fetch_end = 0xFFFF_FFFF;
        self.cycles += 3;
    }

    pub fn reset(&mut self) {
        self.cpsr = MODE_SVC | F_I | F_F;
        self.pc = 0;
        self.last_fetch_end = 0xFFFF_FFFF;
    }

    // ---------------------------------------------------------------- bus helpers (cycle accounting)
    #[inline]
    fn rd32<B: Bus>(&mut self, bus: &mut B, a: u32, seq: bool) -> u32 {
        self.cycles += 1 + bus.waits(a, 4, seq) as u64;
        let v = bus.read32(a & !3, self.cycles);
        ror(v, (a & 3) * 8)
    }
    #[inline]
    fn rd16<B: Bus>(&mut self, bus: &mut B, a: u32, seq: bool) -> u32 {
        self.cycles += 1 + bus.waits(a, 2, seq) as u64;
        let v = bus.read16(a & !1, self.cycles);
        if a & 1 != 0 {
            ror(v, 8)
        } else {
            v
        }
    }
    #[inline]
    fn rd8<B: Bus>(&mut self, bus: &mut B, a: u32, seq: bool) -> u32 {
        self.cycles += 1 + bus.waits(a, 1, seq) as u64;
        bus.read8(a, self.cycles)
    }
    #[inline]
    fn wr32<B: Bus>(&mut self, bus: &mut B, a: u32, v: u32, seq: bool) {
        self.cycles += 1 + bus.waits(a, 4, seq) as u64;
        bus.write32(a & !3, v, self.cycles);
    }
    #[inline]
    fn wr16<B: Bus>(&mut self, bus: &mut B, a: u32, v: u32, seq: bool) {
        self.cycles += 1 + bus.waits(a, 2, seq) as u64;
        bus.write16(a & !1, v & 0xFFFF, self.cycles);
    }
    #[inline]
    fn wr8<B: Bus>(&mut self, bus: &mut B, a: u32, v: u32, seq: bool) {
        self.cycles += 1 + bus.waits(a, 1, seq) as u64;
        bus.write8(a, v & 0xFF, self.cycles);
    }

    // ---------------------------------------------------------------- run
    /// Execute one instruction (or take one exception). Returns cycles consumed.
    pub fn step<B: Bus>(&mut self, bus: &mut B) -> u64 {
        let start = self.cycles;
        if bus.fiq() && !self.flag(F_F) {
            let ret = self.pc.wrapping_add(4);
            self.enter_exception(MODE_FIQ, 0x1C, ret, true);
            return self.cycles - start;
        }
        if bus.irq() && !self.flag(F_I) {
            let ret = self.pc.wrapping_add(4);
            self.enter_exception(MODE_IRQ, 0x18, ret, false);
            return self.cycles - start;
        }
        self.instrs += 1;
        if self.thumb() {
            let pc = self.pc;
            let seq = pc == self.last_fetch_end;
            self.cycles += 1 + bus.waits(pc, 2, seq) as u64;
            let op = bus.read16(pc & !1, self.cycles) as u16;
            self.last_fetch_end = pc.wrapping_add(2);
            self.pc = pc.wrapping_add(2);
            self.exec_thumb(bus, op, pc);
        } else {
            let pc = self.pc;
            let seq = pc == self.last_fetch_end;
            self.cycles += 1 + bus.waits(pc, 4, seq) as u64;
            let op = bus.read32(pc & !3, self.cycles);
            self.last_fetch_end = pc.wrapping_add(4);
            self.pc = pc.wrapping_add(4);
            self.exec_arm(bus, op, pc);
        }
        if self.speedup > 1 {
            let d = self.cycles - start;
            self.cycles = start + (d + self.speedup - 1) / self.speedup;
        }
        self.cycles - start
    }

    /// Branch refill penalty: one N + one S fetch (wait states of the target region).
    fn refill<B: Bus>(&mut self, bus: &B) {
        let t = self.pc;
        let size = if self.thumb() { 2 } else { 4 };
        self.cycles += 2 + bus.waits(t, size, false) as u64 + bus.waits(t.wrapping_add(size as u32), size, true) as u64;
        self.last_fetch_end = 0xFFFF_FFFF;
    }

    fn cond_ok(&self, cond: u32) -> bool {
        let (n, z, c, v) = (self.flag(F_N), self.flag(F_Z), self.flag(F_C), self.flag(F_V));
        match cond {
            0 => z,
            1 => !z,
            2 => c,
            3 => !c,
            4 => n,
            5 => !n,
            6 => v,
            7 => !v,
            8 => c && !z,
            9 => !c || z,
            10 => n == v,
            11 => n != v,
            12 => !z && n == v,
            13 => z || n != v,
            14 => true,
            _ => false, // 0xF: never (ARMv4)
        }
    }

    fn undefined(&mut self, size: u32) {
        self.halted_undefined += 1;
        let lr = self.pc; // pc already points past the instruction
        let _ = size;
        self.enter_exception(MODE_UND, 0x04, lr, false);
    }

    // ---------------------------------------------------------------- ARM
    #[inline]
    fn areg(&self, n: u32, pc_extra: u32, cur: u32) -> u32 {
        if n == 15 {
            cur.wrapping_add(pc_extra)
        } else {
            self.r[n as usize]
        }
    }

    /// Barrel shifter. Returns (value, carry_out).
    fn shift(&self, ty: u32, v: u32, amt: u32, imm_form: bool) -> (u32, bool) {
        let c = self.flag(F_C);
        match ty {
            0 => {
                // LSL
                if amt == 0 {
                    (v, c)
                } else if amt < 32 {
                    (v << amt, (v >> (32 - amt)) & 1 != 0)
                } else if amt == 32 {
                    (0, v & 1 != 0)
                } else {
                    (0, false)
                }
            }
            1 => {
                // LSR
                let amt = if imm_form && amt == 0 { 32 } else { amt };
                if amt == 0 {
                    (v, c)
                } else if amt < 32 {
                    (v >> amt, (v >> (amt - 1)) & 1 != 0)
                } else if amt == 32 {
                    (0, v >> 31 != 0)
                } else {
                    (0, false)
                }
            }
            2 => {
                // ASR
                let amt = if imm_form && amt == 0 { 32 } else { amt };
                if amt == 0 {
                    (v, c)
                } else if amt < 32 {
                    (((v as i32) >> amt) as u32, (v >> (amt - 1)) & 1 != 0)
                } else {
                    let s = (v as i32) >> 31;
                    (s as u32, s != 0)
                }
            }
            _ => {
                // ROR / RRX
                if imm_form && amt == 0 {
                    (((c as u32) << 31) | (v >> 1), v & 1 != 0) // RRX
                } else if amt == 0 {
                    (v, c)
                } else {
                    let a = amt & 31;
                    if a == 0 {
                        (v, v >> 31 != 0)
                    } else {
                        (ror(v, a), (v >> (a - 1)) & 1 != 0)
                    }
                }
            }
        }
    }

    fn alu(&mut self, op: u32, a: u32, b: u32, s: bool, shc: bool) -> Option<u32> {
        let cin = self.flag(F_C) as u32;
        let (res, c, v, arith, write) = match op {
            0x0 => (a & b, shc, false, false, true),   // AND
            0x1 => (a ^ b, shc, false, false, true),   // EOR
            0x2 => sub(a, b, 1),                       // SUB
            0x3 => sub(b, a, 1),                       // RSB
            0x4 => add(a, b, 0),                       // ADD
            0x5 => add(a, b, cin),                     // ADC
            0x6 => sub(a, b, cin),                     // SBC
            0x7 => sub(b, a, cin),                     // RSC
            0x8 => (a & b, shc, false, false, false),  // TST
            0x9 => (a ^ b, shc, false, false, false),  // TEQ
            0xA => {
                let r = sub(a, b, 1);
                (r.0, r.1, r.2, r.3, false)
            } // CMP
            0xB => {
                let r = add(a, b, 0);
                (r.0, r.1, r.2, r.3, false)
            } // CMN
            0xC => (a | b, shc, false, false, true),   // ORR
            0xD => (b, shc, false, false, true),       // MOV
            0xE => (a & !b, shc, false, false, true),  // BIC
            _ => (!b, shc, false, false, true),        // MVN
        };
        if s {
            self.set_nz(res);
            self.set_flag(F_C, c);
            if arith {
                self.set_flag(F_V, v);
            }
        }
        if write { Some(res) } else { None }
    }

    fn exec_arm<B: Bus>(&mut self, bus: &mut B, op: u32, cur: u32) {
        let cond = op >> 28;
        if !self.cond_ok(cond) {
            return;
        }
        match (op >> 25) & 7 {
            0b000 => {
                if op & 0x0FFF_FFF0 == 0x012F_FF10 {
                    // BX
                    let t = self.r_or_pc(op & 15, cur, 8);
                    if t & 1 != 0 {
                        self.cpsr |= F_T;
                        self.pc = t & !1;
                    } else {
                        self.cpsr &= !F_T;
                        self.pc = t & !3;
                    }
                    self.refill(bus);
                } else if op & 0x0FC0_00F0 == 0x0000_0090 {
                    self.arm_mul(op, cur)
                } else if op & 0x0F80_00F0 == 0x0080_0090 {
                    self.arm_mull(op, cur)
                } else if op & 0x0FB0_0FF0 == 0x0100_0090 {
                    self.arm_swp(bus, op, cur)
                } else if op & 0x0E00_0090 == 0x0000_0090 && op & 0x60 != 0 {
                    self.arm_half(bus, op, cur)
                } else if op & 0x0FBF_0FFF == 0x010F_0000 {
                    // MRS
                    let rd = ((op >> 12) & 15) as usize;
                    self.r[rd] = if op & (1 << 22) != 0 { self.spsr_get() } else { self.cpsr };
                } else if op & 0x0DB0_F000 == 0x0120_F000 {
                    self.arm_msr(op, cur)
                } else if (0x8..=0xB).contains(&((op >> 21) & 15)) && op & (1 << 20) == 0 {
                    self.undefined(4);
                } else {
                    self.arm_dp(bus, op, cur)
                }
            }
            0b001 => {
                if op & 0x0DB0_F000 == 0x0120_F000 {
                    self.arm_msr(op, cur)
                } else if (0x8..=0xB).contains(&((op >> 21) & 15)) && op & (1 << 20) == 0 {
                    self.undefined(4);
                } else {
                    self.arm_dp(bus, op, cur)
                }
            }
            0b010 => self.arm_ldst(bus, op, cur),
            0b011 => {
                if op & 0x10 != 0 {
                    self.undefined(4)
                } else {
                    self.arm_ldst(bus, op, cur)
                }
            }
            0b100 => self.arm_ldm(bus, op, cur),
            0b101 => {
                let off = (((op & 0x00FF_FFFF) << 8) as i32 >> 6) as u32;
                if op & (1 << 24) != 0 {
                    self.r[14] = cur.wrapping_add(4);
                }
                self.pc = cur.wrapping_add(8).wrapping_add(off);
                self.refill(bus);
            }
            0b110 => self.undefined(4),
            _ => {
                if op & (1 << 24) != 0 {
                    // SWI
                    let lr = self.pc;
                    self.enter_exception(MODE_SVC, 0x08, lr, false);
                } else {
                    self.undefined(4)
                }
            }
        }
    }

    #[inline]
    fn r_or_pc(&self, n: u32, cur: u32, extra: u32) -> u32 {
        self.areg(n, extra, cur)
    }

    fn arm_dp<B: Bus>(&mut self, bus: &mut B, op: u32, cur: u32) {
        let opc = (op >> 21) & 15;
        let s = op & (1 << 20) != 0;
        let rn = (op >> 16) & 15;
        let rd = (op >> 12) & 15;
        let (b, shc, reg_shift);
        if op & (1 << 25) != 0 {
            let imm = op & 0xFF;
            let rot = ((op >> 8) & 15) * 2;
            b = ror(imm, rot);
            shc = if rot == 0 { self.flag(F_C) } else { b >> 31 != 0 };
            reg_shift = false;
        } else {
            let rm = op & 15;
            let ty = (op >> 5) & 3;
            if op & 0x10 != 0 {
                // shift by register
                let rs = (op >> 8) & 15;
                let amt = self.areg(rs, 12, cur) & 0xFF;
                let v = self.areg(rm, 12, cur);
                let (r, c) = self.shift(ty, v, amt, false);
                b = r;
                shc = c;
                reg_shift = true;
                self.cycles += 1; // internal cycle
            } else {
                let amt = (op >> 7) & 31;
                let v = self.areg(rm, 8, cur);
                let (r, c) = self.shift(ty, v, amt, true);
                b = r;
                shc = c;
                reg_shift = false;
            }
        }
        let a = self.areg(rn, if reg_shift { 12 } else { 8 }, cur);
        let restore = s && rd == 15 && !(0x8..=0xB).contains(&opc);
        let res = self.alu(opc, a, b, s && !restore, shc);
        if let Some(v) = res {
            if rd == 15 {
                if restore {
                    let sp = self.spsr_get();
                    self.set_cpsr(sp);
                }
                self.pc = if self.thumb() { v & !1 } else { v & !3 };
                self.refill(bus);
            } else {
                self.r[rd as usize] = v;
            }
        } else if s && rd == 15 {
            // TSTP/TEQP/CMPP/CMNP forms are not used on ARM7 (undefined in v4); ignore
        }
    }

    fn arm_msr(&mut self, op: u32, cur: u32) {
        let val = if op & (1 << 25) != 0 {
            ror(op & 0xFF, ((op >> 8) & 15) * 2)
        } else {
            self.areg(op & 15, 8, cur)
        };
        let mut mask = 0u32;
        if op & (1 << 16) != 0 {
            mask |= 0x0000_00FF;
        }
        if op & (1 << 17) != 0 {
            mask |= 0x0000_FF00;
        }
        if op & (1 << 18) != 0 {
            mask |= 0x00FF_0000;
        }
        if op & (1 << 19) != 0 {
            mask |= 0xFF00_0000;
        }
        if op & (1 << 22) != 0 {
            if self.has_spsr() {
                let old = self.spsr_get();
                self.spsr_set((old & !mask) | (val & mask));
            }
        } else {
            if self.mode() == MODE_USR {
                mask &= 0xFF00_0000;
            }
            let new = (self.cpsr & !mask) | (val & mask);
            self.set_cpsr(new);
        }
    }

    fn arm_mul(&mut self, op: u32, cur: u32) {
        let rd = (op >> 16) & 15;
        let rn = (op >> 12) & 15;
        let rs = (op >> 8) & 15;
        let rm = op & 15;
        let s = self.areg(rs, 8, cur);
        let mut res = self.areg(rm, 8, cur).wrapping_mul(s);
        self.cycles += mul_cycles(s);
        if op & (1 << 21) != 0 {
            res = res.wrapping_add(self.areg(rn, 8, cur));
            self.cycles += 1;
        }
        if op & (1 << 20) != 0 {
            self.set_nz(res);
        }
        self.r[rd as usize] = res;
    }

    fn arm_mull(&mut self, op: u32, cur: u32) {
        let rdhi = ((op >> 16) & 15) as usize;
        let rdlo = ((op >> 12) & 15) as usize;
        let rs = (op >> 8) & 15;
        let rm = op & 15;
        let a = self.areg(rm, 8, cur);
        let b = self.areg(rs, 8, cur);
        let signed = op & (1 << 22) != 0;
        let acc = op & (1 << 21) != 0;
        let mut r: u64 = if signed { ((a as i32 as i64) * (b as i32 as i64)) as u64 } else { (a as u64) * (b as u64) };
        if acc {
            r = r.wrapping_add(((self.r[rdhi] as u64) << 32) | self.r[rdlo] as u64);
        }
        self.cycles += mul_cycles(b) + 1 + acc as u64;
        if op & (1 << 20) != 0 {
            self.set_flag(F_N, r >> 63 != 0);
            self.set_flag(F_Z, r == 0);
        }
        self.r[rdlo] = r as u32;
        self.r[rdhi] = (r >> 32) as u32;
    }

    fn arm_swp<B: Bus>(&mut self, bus: &mut B, op: u32, cur: u32) {
        let rn = (op >> 16) & 15;
        let rd = ((op >> 12) & 15) as usize;
        let rm = op & 15;
        let addr = self.areg(rn, 8, cur);
        let val = self.areg(rm, 8, cur);
        if op & (1 << 22) != 0 {
            let old = self.rd8(bus, addr, false);
            self.wr8(bus, addr, val, false);
            self.r[rd] = old;
        } else {
            let old = self.rd32(bus, addr, false);
            self.wr32(bus, addr, val, false);
            self.r[rd] = old;
        }
        self.cycles += 1;
    }

    fn arm_half<B: Bus>(&mut self, bus: &mut B, op: u32, cur: u32) {
        let pre = op & (1 << 24) != 0;
        let up = op & (1 << 23) != 0;
        let imm = op & (1 << 22) != 0;
        let wb = op & (1 << 21) != 0;
        let load = op & (1 << 20) != 0;
        let rn = (op >> 16) & 15;
        let rd = ((op >> 12) & 15) as usize;
        let sh = (op >> 5) & 3;
        let off = if imm { ((op >> 4) & 0xF0) | (op & 15) } else { self.areg(op & 15, 8, cur) };
        let base = self.areg(rn, 8, cur);
        let eff = if up { base.wrapping_add(off) } else { base.wrapping_sub(off) };
        let addr = if pre { eff } else { base };
        if load {
            let v = match sh {
                1 => self.rd16(bus, addr, false),
                2 => self.rd8(bus, addr, false) as i8 as i32 as u32,
                _ => {
                    // LDRSH; unaligned behaves like LDRSB on ARM7TDMI
                    if addr & 1 != 0 {
                        self.rd8(bus, addr, false) as i8 as i32 as u32
                    } else {
                        self.rd16(bus, addr, false) as i16 as i32 as u32
                    }
                }
            };
            self.cycles += 1;
            if !pre || wb {
                if rn as usize != rd || !load {
                    self.r[rn as usize] = eff;
                }
            }
            if rd == 15 {
                self.pc = v & !3;
                self.refill(bus);
            } else {
                self.r[rd] = v;
            }
        } else {
            let v = self.areg(rd as u32, 12, cur);
            if sh == 1 {
                self.wr16(bus, addr, v, false);
            }
            if !pre || wb {
                self.r[rn as usize] = eff;
            }
        }
    }

    fn arm_ldst<B: Bus>(&mut self, bus: &mut B, op: u32, cur: u32) {
        let reg_off = op & (1 << 25) != 0;
        let pre = op & (1 << 24) != 0;
        let up = op & (1 << 23) != 0;
        let byte = op & (1 << 22) != 0;
        let wb = op & (1 << 21) != 0;
        let load = op & (1 << 20) != 0;
        let rn = (op >> 16) & 15;
        let rd = ((op >> 12) & 15) as usize;
        let off = if reg_off {
            let rm = op & 15;
            let ty = (op >> 5) & 3;
            let amt = (op >> 7) & 31;
            self.shift(ty, self.areg(rm, 8, cur), amt, true).0
        } else {
            op & 0xFFF
        };
        let base = self.areg(rn, 8, cur);
        let eff = if up { base.wrapping_add(off) } else { base.wrapping_sub(off) };
        let addr = if pre { eff } else { base };
        if load {
            let v = if byte { self.rd8(bus, addr, false) } else { self.rd32(bus, addr, false) };
            self.cycles += 1;
            if (!pre || wb) && rn as usize != rd {
                self.r[rn as usize] = eff;
            }
            if rd == 15 {
                self.pc = v & !3;
                self.refill(bus);
            } else {
                self.r[rd] = v;
            }
        } else {
            let v = self.areg(rd as u32, 12, cur);
            if byte {
                self.wr8(bus, addr, v, false);
            } else {
                self.wr32(bus, addr, v, false);
            }
            if !pre || wb {
                self.r[rn as usize] = eff;
            }
        }
    }

    fn arm_ldm<B: Bus>(&mut self, bus: &mut B, op: u32, cur: u32) {
        let pre = op & (1 << 24) != 0;
        let up = op & (1 << 23) != 0;
        let s = op & (1 << 22) != 0;
        let wb = op & (1 << 21) != 0;
        let load = op & (1 << 20) != 0;
        let rn = ((op >> 16) & 15) as usize;
        let mut list = op & 0xFFFF;
        let mut n = list.count_ones();
        let mut empty = false;
        if list == 0 {
            list = 1 << 15;
            n = 16;
            empty = true;
        }
        let base = self.areg(rn as u32, 8, cur);
        let (start, wbval) = {
            let bytes = if empty { 0x40 } else { n * 4 };
            if up {
                (if pre { base.wrapping_add(4) } else { base }, base.wrapping_add(bytes))
            } else {
                (if pre { base.wrapping_sub(bytes) } else { base.wrapping_sub(bytes).wrapping_add(4) }, base.wrapping_sub(bytes))
            }
        };
        let mut addr = start;
        let user_bank = s && !(load && list & (1 << 15) != 0);
        if load {
            let mut first = true;
            for i in 0..16usize {
                if list & (1 << i) == 0 {
                    continue;
                }
                let v = self.rd32(bus, addr & !3, !first);
                first = false;
                if i == 15 {
                    if s {
                        let sp = self.spsr_get();
                        self.set_cpsr(sp);
                    }
                    self.pc = if self.thumb() { v & !1 } else { v & !3 };
                    self.refill(bus);
                } else if user_bank {
                    self.set_user_reg(i, v);
                } else {
                    self.r[i] = v;
                }
                addr = addr.wrapping_add(4);
            }
            self.cycles += 1;
            if wb && list & (1 << rn) == 0 {
                self.r[rn] = wbval;
            }
        } else {
            let mut first = true;
            let lowest = list.trailing_zeros() as usize;
            for i in 0..16usize {
                if list & (1 << i) == 0 {
                    continue;
                }
                let mut v = if i == 15 { cur.wrapping_add(12) } else if user_bank { self.user_reg(i) } else { self.r[i] };
                if i == rn && wb && i != lowest {
                    v = wbval;
                }
                self.wr32(bus, addr & !3, v, !first);
                first = false;
                addr = addr.wrapping_add(4);
            }
            if wb {
                self.r[rn] = wbval;
            }
        }
    }

    // ---------------------------------------------------------------- Thumb
    #[inline]
    fn treg(&self, n: u32, cur: u32) -> u32 {
        if n == 15 {
            cur.wrapping_add(4)
        } else {
            self.r[n as usize]
        }
    }

    fn exec_thumb<B: Bus>(&mut self, bus: &mut B, op: u16, cur: u32) {
        let op = op as u32;
        match op >> 13 {
            0b000 => {
                if (op >> 11) & 3 == 3 {
                    // format 2: add/subtract
                    let rd = (op & 7) as usize;
                    let rs = self.r[((op >> 3) & 7) as usize];
                    let rn = if op & (1 << 10) != 0 { (op >> 6) & 7 } else { self.r[((op >> 6) & 7) as usize] };
                    let r = if op & (1 << 9) != 0 { self.alu(0x2, rs, rn, true, false) } else { self.alu(0x4, rs, rn, true, false) };
                    self.r[rd] = r.unwrap();
                } else {
                    let ty = (op >> 11) & 3;
                    let amt = (op >> 6) & 31;
                    let rs = self.r[((op >> 3) & 7) as usize];
                    let (v, c) = self.shift(ty, rs, amt, true);
                    self.set_nz(v);
                    self.set_flag(F_C, c);
                    self.r[(op & 7) as usize] = v;
                }
            }
            0b001 => {
                let rd = ((op >> 8) & 7) as usize;
                let imm = op & 0xFF;
                match (op >> 11) & 3 {
                    0 => {
                        self.set_nz(imm);
                        self.r[rd] = imm;
                    }
                    1 => {
                        self.alu(0xA, self.r[rd], imm, true, false);
                    }
                    2 => self.r[rd] = self.alu(0x4, self.r[rd], imm, true, false).unwrap(),
                    _ => self.r[rd] = self.alu(0x2, self.r[rd], imm, true, false).unwrap(),
                }
            }
            0b010 => self.thumb_010(bus, op, cur),
            0b011 => {
                let byte = op & (1 << 12) != 0;
                let load = op & (1 << 11) != 0;
                let off = (op >> 6) & 31;
                let rb = self.r[((op >> 3) & 7) as usize];
                let rd = (op & 7) as usize;
                if byte {
                    let a = rb.wrapping_add(off);
                    if load {
                        self.r[rd] = self.rd8(bus, a, false);
                        self.cycles += 1;
                    } else {
                        let v = self.r[rd];
                        self.wr8(bus, a, v, false);
                    }
                } else {
                    let a = rb.wrapping_add(off << 2);
                    if load {
                        self.r[rd] = self.rd32(bus, a, false);
                        self.cycles += 1;
                    } else {
                        let v = self.r[rd];
                        self.wr32(bus, a, v, false);
                    }
                }
            }
            0b100 => {
                if op & (1 << 12) == 0 {
                    // halfword imm
                    let load = op & (1 << 11) != 0;
                    let off = ((op >> 6) & 31) << 1;
                    let a = self.r[((op >> 3) & 7) as usize].wrapping_add(off);
                    let rd = (op & 7) as usize;
                    if load {
                        self.r[rd] = self.rd16(bus, a, false);
                        self.cycles += 1;
                    } else {
                        let v = self.r[rd];
                        self.wr16(bus, a, v, false);
                    }
                } else {
                    // SP-relative
                    let load = op & (1 << 11) != 0;
                    let rd = ((op >> 8) & 7) as usize;
                    let a = self.r[13].wrapping_add((op & 0xFF) << 2);
                    if load {
                        self.r[rd] = self.rd32(bus, a, false);
                        self.cycles += 1;
                    } else {
                        let v = self.r[rd];
                        self.wr32(bus, a, v, false);
                    }
                }
            }
            0b101 => {
                if op & (1 << 12) == 0 {
                    // load address
                    let rd = ((op >> 8) & 7) as usize;
                    let imm = (op & 0xFF) << 2;
                    self.r[rd] = if op & (1 << 11) != 0 { self.r[13].wrapping_add(imm) } else { (cur.wrapping_add(4) & !3).wrapping_add(imm) };
                } else if (op >> 8) & 0xF == 0 {
                    // add offset to SP
                    let imm = (op & 0x7F) << 2;
                    self.r[13] = if op & 0x80 != 0 { self.r[13].wrapping_sub(imm) } else { self.r[13].wrapping_add(imm) };
                } else if (op >> 9) & 3 == 2 {
                    self.thumb_pushpop(bus, op, cur)
                } else {
                    self.undefined(2)
                }
            }
            0b110 => {
                if op & (1 << 12) == 0 {
                    // LDMIA/STMIA
                    let load = op & (1 << 11) != 0;
                    let rb = ((op >> 8) & 7) as usize;
                    let list = op & 0xFF;
                    let mut addr = self.r[rb];
                    let n = list.count_ones();
                    let mut first = true;
                    if load {
                        for i in 0..8usize {
                            if list & (1 << i) != 0 {
                                self.r[i] = self.rd32(bus, addr, !first);
                                first = false;
                                addr = addr.wrapping_add(4);
                            }
                        }
                        self.cycles += 1;
                        if list & (1 << rb) == 0 {
                            self.r[rb] = addr;
                        }
                    } else {
                        let lowest = if list == 0 { 99 } else { list.trailing_zeros() as usize };
                        let wbv = self.r[rb].wrapping_add(n * 4);
                        for i in 0..8usize {
                            if list & (1 << i) != 0 {
                                let v = if i == rb && i != lowest { wbv } else { self.r[i] };
                                self.wr32(bus, addr, v, !first);
                                first = false;
                                addr = addr.wrapping_add(4);
                            }
                        }
                        self.r[rb] = addr;
                    }
                } else {
                    let c = (op >> 8) & 15;
                    if c == 15 {
                        let lr = self.pc;
                        self.enter_exception(MODE_SVC, 0x08, lr, false);
                    } else if c == 14 {
                        self.undefined(2);
                    } else if self.cond_ok(c) {
                        let off = ((op & 0xFF) as i8 as i32) << 1;
                        self.pc = cur.wrapping_add(4).wrapping_add(off as u32);
                        self.refill(bus);
                    }
                }
            }
            _ => {
                // 111xx
                match (op >> 11) & 3 {
                    0 => {
                        let off = (((op & 0x7FF) << 21) as i32 >> 20) as u32;
                        self.pc = cur.wrapping_add(4).wrapping_add(off);
                        self.refill(bus);
                    }
                    2 => {
                        let off = (((op & 0x7FF) << 21) as i32 >> 9) as u32;
                        self.r[14] = cur.wrapping_add(4).wrapping_add(off);
                    }
                    3 => {
                        let t = self.r[14].wrapping_add((op & 0x7FF) << 1);
                        self.r[14] = cur.wrapping_add(2) | 1;
                        self.pc = t;
                        self.refill(bus);
                    }
                    _ => self.undefined(2), // 11101 = BLX suffix (ARMv5): undefined on ARM7TDMI
                }
            }
        }
    }

    fn thumb_pushpop<B: Bus>(&mut self, bus: &mut B, op: u32, _cur: u32) {
        let load = op & (1 << 11) != 0;
        let r = op & (1 << 8) != 0;
        let list = op & 0xFF;
        if load {
            let mut addr = self.r[13];
            let mut first = true;
            for i in 0..8usize {
                if list & (1 << i) != 0 {
                    self.r[i] = self.rd32(bus, addr, !first);
                    first = false;
                    addr = addr.wrapping_add(4);
                }
            }
            if r {
                let v = self.rd32(bus, addr, !first);
                addr = addr.wrapping_add(4);
                self.pc = v & !1;
                self.cycles += 1;
                self.r[13] = addr;
                self.refill(bus);
                return;
            }
            self.cycles += 1;
            self.r[13] = addr;
        } else {
            let n = list.count_ones() + r as u32;
            let mut addr = self.r[13].wrapping_sub(n * 4);
            self.r[13] = addr;
            let mut first = true;
            for i in 0..8usize {
                if list & (1 << i) != 0 {
                    let v = self.r[i];
                    self.wr32(bus, addr, v, !first);
                    first = false;
                    addr = addr.wrapping_add(4);
                }
            }
            if r {
                let v = self.r[14];
                self.wr32(bus, addr, v, !first);
            }
        }
    }

    fn thumb_010<B: Bus>(&mut self, bus: &mut B, op: u32, cur: u32) {
        if op & (1 << 12) == 0 {
            if op & (1 << 11) == 0 {
                if op & (1 << 10) == 0 {
                    // format 4: ALU
                    let rd = (op & 7) as usize;
                    let rs = self.r[((op >> 3) & 7) as usize];
                    let rdv = self.r[rd];
                    let code = (op >> 6) & 15;
                    match code {
                        0x2 | 0x3 | 0x4 | 0x7 => {
                            // LSL LSR ASR ROR by register
                            let ty = match code {
                                0x2 => 0,
                                0x3 => 1,
                                0x4 => 2,
                                _ => 3,
                            };
                            let (v, c) = self.shift(ty, rdv, rs & 0xFF, false);
                            self.set_nz(v);
                            self.set_flag(F_C, c);
                            self.r[rd] = v;
                            self.cycles += 1;
                        }
                        0x9 => {
                            // NEG
                            self.r[rd] = self.alu(0x3, rs, 0, true, false).unwrap();
                        }
                        0xD => {
                            let v = rdv.wrapping_mul(rs);
                            self.set_nz(v);
                            self.cycles += mul_cycles(rdv);
                            self.r[rd] = v;
                        }
                        _ => {
                            let aluop = match code {
                                0x0 => 0x0,
                                0x1 => 0x1,
                                0x5 => 0x5,
                                0x6 => 0x6,
                                0x8 => 0x8,
                                0xA => 0xA,
                                0xB => 0xB,
                                0xC => 0xC,
                                0xE => 0xE,
                                _ => 0xF,
                            };
                            let shc = self.flag(F_C);
                            if let Some(v) = self.alu(aluop, rdv, rs, true, shc) {
                                self.r[rd] = v;
                            }
                        }
                    }
                } else {
                    // format 5: hi-register ops / BX
                    let h1 = op & 0x80 != 0;
                    let rs = ((op >> 3) & 15) as u32;
                    let rd = (op & 7) | if h1 { 8 } else { 0 };
                    let sv = self.treg(rs, cur);
                    match (op >> 8) & 3 {
                        0 => {
                            let r = self.treg(rd, cur).wrapping_add(sv);
                            if rd == 15 {
                                self.pc = r & !1;
                                self.refill(bus);
                            } else {
                                self.r[rd as usize] = r;
                            }
                        }
                        1 => {
                            let dv = self.treg(rd, cur);
                            self.alu(0xA, dv, sv, true, false);
                        }
                        2 => {
                            if rd == 15 {
                                self.pc = sv & !1;
                                self.refill(bus);
                            } else {
                                self.r[rd as usize] = sv;
                            }
                        }
                        _ => {
                            // BX
                            if sv & 1 != 0 {
                                self.pc = sv & !1;
                            } else {
                                self.cpsr &= !F_T;
                                self.pc = sv & !3;
                            }
                            self.refill(bus);
                        }
                    }
                }
            } else {
                // format 6: PC-relative load
                let rd = ((op >> 8) & 7) as usize;
                let a = (cur.wrapping_add(4) & !3).wrapping_add((op & 0xFF) << 2);
                self.r[rd] = self.rd32(bus, a, false);
                self.cycles += 1;
            }
        } else {
            let ro = self.r[((op >> 6) & 7) as usize];
            let rb = self.r[((op >> 3) & 7) as usize];
            let rd = (op & 7) as usize;
            let a = rb.wrapping_add(ro);
            if op & (1 << 9) == 0 {
                // format 7: load/store register offset
                let l = op & (1 << 11) != 0;
                let b = op & (1 << 10) != 0;
                if l {
                    self.r[rd] = if b { self.rd8(bus, a, false) } else { self.rd32(bus, a, false) };
                    self.cycles += 1;
                } else {
                    let v = self.r[rd];
                    if b {
                        self.wr8(bus, a, v, false);
                    } else {
                        self.wr32(bus, a, v, false);
                    }
                }
            } else {
                // format 8: halfword / sign-extended
                let h = op & (1 << 11) != 0;
                let s = op & (1 << 10) != 0;
                match (s, h) {
                    (false, false) => {
                        let v = self.r[rd];
                        self.wr16(bus, a, v, false);
                    }
                    (false, true) => {
                        self.r[rd] = self.rd16(bus, a, false);
                        self.cycles += 1;
                    }
                    (true, false) => {
                        self.r[rd] = self.rd8(bus, a, false) as i8 as i32 as u32;
                        self.cycles += 1;
                    }
                    (true, true) => {
                        self.r[rd] = if a & 1 != 0 { self.rd8(bus, a, false) as i8 as i32 as u32 } else { self.rd16(bus, a, false) as i16 as i32 as u32 };
                        self.cycles += 1;
                    }
                }
            }
        }
    }
}

fn add(a: u32, b: u32, c: u32) -> (u32, bool, bool, bool, bool) {
    let r = a as u64 + b as u64 + c as u64;
    let res = r as u32;
    let carry = r >> 32 != 0;
    let v = (!(a ^ b) & (a ^ res)) >> 31 != 0;
    (res, carry, v, true, true)
}

fn sub(a: u32, b: u32, c: u32) -> (u32, bool, bool, bool, bool) {
    // a - b - (1-c)  ==  a + !b + c
    let nb = !b;
    let r = a as u64 + nb as u64 + c as u64;
    let res = r as u32;
    let carry = r >> 32 != 0;
    let v = ((a ^ b) & (a ^ res)) >> 31 != 0;
    (res, carry, v, true, true)
}

/// ARM7TDMI early-termination multiplier: m = 1..4 internal cycles from the multiplier operand.
fn mul_cycles(rs: u32) -> u64 {
    if rs & 0xFFFF_FF00 == 0 || rs & 0xFFFF_FF00 == 0xFFFF_FF00 {
        1
    } else if rs & 0xFFFF_0000 == 0 || rs & 0xFFFF_0000 == 0xFFFF_0000 {
        2
    } else if rs & 0xFF00_0000 == 0 || rs & 0xFF00_0000 == 0xFF00_0000 {
        3
    } else {
        4
    }
}

#[cfg(test)]
mod tests;
