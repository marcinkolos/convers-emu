//! Differential-test runner: executes test cases written by the (removed) Python script emu/tests/diff_arm7.py and writes the final states.
//!
//! input : u32 BE ncases, then per case:
//!         thumb, nsteps, cpsr, pc, r0..r14 (15 words), ncode, code words (ARM word / Thumb halfword in a u32)
//! memory: 0x0000..0x2000 data window, byte i = (i*37+11)&0xFF ; code at 0x2000 ; total 0x3000 bytes (big-endian)
//! output: per case 18 words: r0..r14, pc, cpsr, memory checksum
use arm7::{Bus, Cpu};
use std::io::{Read, Write};

const MEM: usize = 0x3000;

struct Ram {
    m: Vec<u8>,
}
impl Bus for Ram {
    fn read8(&mut self, a: u32, _: u64) -> u32 {
        *self.m.get(a as usize).unwrap_or(&0) as u32
    }
    fn read16(&mut self, a: u32, _: u64) -> u32 {
        let a = a as usize;
        if a + 2 <= MEM { u16::from_be_bytes([self.m[a], self.m[a + 1]]) as u32 } else { 0 }
    }
    fn read32(&mut self, a: u32, _: u64) -> u32 {
        let a = a as usize;
        if a + 4 <= MEM { u32::from_be_bytes(self.m[a..a + 4].try_into().unwrap()) } else { 0 }
    }
    fn write8(&mut self, a: u32, v: u32, _: u64) {
        if let Some(x) = self.m.get_mut(a as usize) {
            *x = v as u8;
        }
    }
    fn write16(&mut self, a: u32, v: u32, _: u64) {
        let a = a as usize;
        if a + 2 <= MEM {
            self.m[a..a + 2].copy_from_slice(&(v as u16).to_be_bytes());
        }
    }
    fn write32(&mut self, a: u32, v: u32, _: u64) {
        let a = a as usize;
        if a + 4 <= MEM {
            self.m[a..a + 4].copy_from_slice(&v.to_be_bytes());
        }
    }
}

fn checksum(m: &[u8]) -> u32 {
    let mut s: u32 = 0;
    for (i, b) in m[..0x2000].iter().enumerate() {
        s = s.wrapping_add((*b as u32).wrapping_mul((i as u32).wrapping_mul(2654435761) | 1));
    }
    s
}

fn main() {
    let args: Vec<String> = std::env::args().collect();
    let mut data = Vec::new();
    std::fs::File::open(&args[1]).unwrap().read_to_end(&mut data).unwrap();
    let mut p = 0usize;
    let mut rd = || {
        let v = u32::from_be_bytes(data[p..p + 4].try_into().unwrap());
        p += 4;
        v
    };
    let n = rd();
    let mut out = Vec::new();
    for _ in 0..n {
        let thumb = rd();
        let nsteps = rd();
        let cpsr = rd();
        let pc = rd();
        let mut regs = [0u32; 15];
        for r in regs.iter_mut() {
            *r = rd();
        }
        let ncode = rd();
        let mut ram = Ram { m: vec![0; MEM] };
        for i in 0..0x2000usize {
            ram.m[i] = ((i * 37 + 11) & 0xFF) as u8;
        }
        for i in 0..ncode as usize {
            let w = rd();
            if thumb != 0 {
                ram.m[0x2000 + i * 2..0x2000 + i * 2 + 2].copy_from_slice(&(w as u16).to_be_bytes());
            } else {
                ram.m[0x2000 + i * 4..0x2000 + i * 4 + 4].copy_from_slice(&w.to_be_bytes());
            }
        }
        let mut cpu = Cpu::new();
        cpu.set_cpsr(cpsr & 0xF000_00FF);
        cpu.r[..15].copy_from_slice(&regs);
        cpu.pc = pc;
        for _ in 0..nsteps {
            cpu.step(&mut ram);
        }
        for i in 0..15 {
            out.extend_from_slice(&cpu.r[i].to_be_bytes());
        }
        out.extend_from_slice(&cpu.pc.to_be_bytes());
        out.extend_from_slice(&cpu.cpsr.to_be_bytes());
        out.extend_from_slice(&checksum(&ram.m).to_be_bytes());
    }
    std::fs::File::create(&args[2]).unwrap().write_all(&out).unwrap();
}
