use super::*;

/// Flat big-endian RAM for unit tests.
struct Flat {
    m: Vec<u8>,
    fiq: bool,
    irq: bool,
}
impl Flat {
    fn new() -> Self {
        Flat { m: vec![0; 0x10000], fiq: false, irq: false }
    }
    fn put32(&mut self, a: u32, v: u32) {
        self.m[a as usize..a as usize + 4].copy_from_slice(&v.to_be_bytes());
    }
    fn put16(&mut self, a: u32, v: u16) {
        self.m[a as usize..a as usize + 2].copy_from_slice(&v.to_be_bytes());
    }
    fn get32(&self, a: u32) -> u32 {
        u32::from_be_bytes(self.m[a as usize..a as usize + 4].try_into().unwrap())
    }
}
impl Bus for Flat {
    fn read8(&mut self, a: u32, _n: u64) -> u32 {
        self.m[a as usize] as u32
    }
    fn read16(&mut self, a: u32, _n: u64) -> u32 {
        u16::from_be_bytes(self.m[a as usize..a as usize + 2].try_into().unwrap()) as u32
    }
    fn read32(&mut self, a: u32, _n: u64) -> u32 {
        self.get32(a)
    }
    fn write8(&mut self, a: u32, v: u32, _n: u64) {
        self.m[a as usize] = v as u8;
    }
    fn write16(&mut self, a: u32, v: u32, _n: u64) {
        self.put16(a, v as u16);
    }
    fn write32(&mut self, a: u32, v: u32, _n: u64) {
        self.put32(a, v);
    }
    fn irq(&self) -> bool {
        self.irq
    }
    fn fiq(&self) -> bool {
        self.fiq
    }
}

fn run(cpu: &mut Cpu, bus: &mut Flat, n: usize) {
    for _ in 0..n {
        cpu.step(bus);
    }
}

#[test]
fn arm_mov_add() {
    let mut b = Flat::new();
    b.put32(0x100, 0xE3A0_0005); // mov r0,#5
    b.put32(0x104, 0xE280_1003); // add r1,r0,#3
    let mut c = Cpu::new();
    c.pc = 0x100;
    run(&mut c, &mut b, 2);
    assert_eq!(c.r[0], 5);
    assert_eq!(c.r[1], 8);
}

#[test]
fn arm_flags_and_conditional() {
    let mut b = Flat::new();
    b.put32(0x100, 0xE3A0_0001); // mov r0,#1
    b.put32(0x104, 0xE250_0001); // subs r0,r0,#1   -> Z=1,C=1
    b.put32(0x108, 0x03A0_1007); // moveq r1,#7
    b.put32(0x10C, 0x13A0_2009); // movne r2,#9
    let mut c = Cpu::new();
    c.pc = 0x100;
    run(&mut c, &mut b, 4);
    assert_eq!(c.r[1], 7);
    assert_eq!(c.r[2], 0);
    assert!(c.cpsr & F_Z != 0 && c.cpsr & F_C != 0);
}

#[test]
fn big_endian_load_store() {
    let mut b = Flat::new();
    b.put32(0x100, 0xE3A0_0C02); // mov r0,#0x200
    b.put32(0x104, 0xE59F_1010); // ldr r1,[pc,#0x10] -> 0x11C
    b.put32(0x108, 0xE580_1000); // str r1,[r0]
    b.put32(0x10C, 0xE5D0_2000); // ldrb r2,[r0]
    b.put32(0x110, 0xE5D0_3003); // ldrb r3,[r0,#3]
    b.put32(0x11C, 0x1122_3344);
    let mut c = Cpu::new();
    c.pc = 0x100;
    run(&mut c, &mut b, 5);
    assert_eq!(b.get32(0x200), 0x1122_3344);
    assert_eq!(c.r[2], 0x11, "byte at lowest address is the most significant one");
    assert_eq!(c.r[3], 0x44);
}

#[test]
fn unaligned_ldr_rotates() {
    let mut b = Flat::new();
    b.put32(0x200, 0x1122_3344);
    b.put32(0x100, 0xE3A0_0C02); // mov r0,#0x200
    b.put32(0x104, 0xE590_1001); // ldr r1,[r0,#1]
    let mut c = Cpu::new();
    c.pc = 0x100;
    run(&mut c, &mut b, 2);
    assert_eq!(c.r[1], 0x4411_2233);
}

#[test]
fn ldr_costs_three_cycles_str_two() {
    let mut b = Flat::new();
    b.put32(0x100, 0xE3A0_0C02);
    b.put32(0x104, 0xE590_1000); // ldr
    b.put32(0x108, 0xE580_1000); // str
    let mut c = Cpu::new();
    c.pc = 0x100;
    c.step(&mut b);
    assert_eq!(c.step(&mut b), 3);
    assert_eq!(c.step(&mut b), 2);
}

#[test]
fn thumb_basic_and_bx() {
    let mut b = Flat::new();
    b.put32(0x100, 0xE3A0_0F41); // mov r0,#0x104
    b.put32(0x104, 0xE380_0001); // orr r0,r0,#1
    b.put32(0x108, 0xE12F_FF10); // bx r0   (-> 0x104|1: but 0x104 is ARM code; place thumb at 0x200)
    // overwrite: use a clean layout
    let mut b = Flat::new();
    b.put32(0x100, 0xE3A0_0C02); // mov r0,#0x200
    b.put32(0x104, 0xE380_0001); // orr r0,r0,#1
    b.put32(0x108, 0xE12F_FF10); // bx r0
    b.put16(0x200, 0x2107); // movs r1,#7
    b.put16(0x202, 0x3101); // adds r1,#1
    let mut c = Cpu::new();
    c.pc = 0x100;
    run(&mut c, &mut b, 5);
    assert!(c.thumb());
    assert_eq!(c.r[1], 8);
}

#[test]
fn fiq_entry_uses_banked_registers() {
    let mut b = Flat::new();
    b.put32(0x100, 0xE3A0_8001); // mov r8,#1
    b.put32(0x104, 0xE320_F000); // nop
    b.put32(0x1C, 0xE3A0_8009); // vector: mov r8,#9  (FIQ bank)
    let mut c = Cpu::new();
    c.set_cpsr(MODE_SYS); // F and I cleared
    c.pc = 0x100;
    c.step(&mut b); // r8 = 1 (user bank)
    b.fiq = true;
    c.step(&mut b); // enters FIQ
    assert_eq!(c.mode(), MODE_FIQ);
    assert_eq!(c.pc, 0x1C);
    assert_eq!(c.r[14], 0x104 + 4, "LR_fiq = next instruction + 4");
    b.fiq = false;
    c.step(&mut b); // mov r8,#9 in FIQ bank
    assert_eq!(c.r[8], 9);
    // return: subs pc,lr,#4 restores the user bank
    b.put32(0x20, 0xE25E_F004);
    c.step(&mut b);
    assert_eq!(c.mode(), MODE_SYS);
    assert_eq!(c.r[8], 1, "user r8 untouched by FIQ");
    assert_eq!(c.pc, 0x104);
}

#[test]
fn ldm_stm_roundtrip() {
    let mut b = Flat::new();
    b.put32(0x100, 0xE3A0_0C03); // mov r0,#0x300
    b.put32(0x104, 0xE3A0_1011); // mov r1,#0x11
    b.put32(0x108, 0xE3A0_2022); // mov r2,#0x22
    b.put32(0x10C, 0xE880_0006); // stmia r0,{r1,r2}
    b.put32(0x110, 0xE3A0_1000); // mov r1,#0
    b.put32(0x114, 0xE3A0_2000); // mov r2,#0
    b.put32(0x118, 0xE890_0006); // ldmia r0,{r1,r2}
    let mut c = Cpu::new();
    c.pc = 0x100;
    run(&mut c, &mut b, 7);
    assert_eq!((c.r[1], c.r[2]), (0x11, 0x22));
    assert_eq!(b.get32(0x300), 0x11);
    assert_eq!(b.get32(0x304), 0x22);
}

#[test]
fn armv5_instructions_are_undefined() {
    // CLZ r0,r1 (ARMv5) must raise UND on an ARM7TDMI
    let mut b = Flat::new();
    b.put32(0x100, 0xE16F_0F11);
    let mut c = Cpu::new();
    c.pc = 0x100;
    c.step(&mut b);
    assert_eq!(c.mode(), MODE_UND);
    assert_eq!(c.pc, 0x04);
}
