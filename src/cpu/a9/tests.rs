use super::*;

/// Flat RAM for exercising the core.
struct Ram(Vec<u8>);

impl A9Mem for Ram {
    fn read(&mut self, addr: u32, size: u32) -> u32 {
        let a = addr as usize;
        (0..size as usize).fold(0u32, |v, i| v | (self.0.get(a + i).copied().unwrap_or(0) as u32) << (8 * i))
    }
    fn write(&mut self, addr: u32, size: u32, val: u32) {
        let a = addr as usize;
        for i in 0..size as usize {
            if let Some(b) = self.0.get_mut(a + i) {
                *b = (val >> (8 * i)) as u8;
            }
        }
    }
}

fn run_arm(code: &[u32]) -> A9 {
    let mut ram = Ram(vec![0; 0x1000]);
    for (i, w) in code.iter().enumerate() {
        ram.write((i * 4) as u32, 4, *w);
    }
    let mut c = A9::new();
    c.reset(0);
    for _ in 0..code.len() {
        c.step(&mut ram);
    }
    c
}

#[test]
fn data_processing_and_branch() {
    // mov r0, #5 ; add r1, r0, #3 ; movs r2, r1, lsl #1
    let c = run_arm(&[0xe3a0_0005, 0xe280_1003, 0xe1b0_2081]);
    assert_eq!(c.r[0], 5);
    assert_eq!(c.r[1], 8);
    assert_eq!(c.r[2], 16);
}

#[test]
fn ldr_str_roundtrip() {
    // mov r0,#0x100 ; mov r1,#0xab ; str r1,[r0] ; ldr r2,[r0]
    let c = run_arm(&[0xe3a0_0c01, 0xe3a0_10ab, 0xe580_1000, 0xe590_2000]);
    assert_eq!(c.r[2], 0xab);
}

#[test]
fn thumb_add_and_branch() {
    let mut ram = Ram(vec![0; 0x1000]);
    // movs r0,#1 ; adds r0,#2  (Thumb)
    ram.write(0, 2, 0x2001);
    ram.write(2, 2, 0x3002);
    let mut c = A9::new();
    c.reset(1); // thumb bit via BX would set T; here set manually
    c.cpsr |= FLAG_T;
    c.r[15] = 0;
    c.step(&mut ram);
    c.step(&mut ram);
    assert_eq!(c.r[0], 3);
}

#[test]
fn vfp_add_single() {
    let mut c = A9::new();
    c.reset(0);
    c.cpacr = 0xf << 20;
    // s0 = 1.5 (low word of d0), s1 = 2.25 (high word of d0).
    c.vfp.d[0] = (2.25f32.to_bits() as u64) << 32 | 1.5f32.to_bits() as u64;
    // vadd.f32 s2, s0, s1
    c.exec_arm(&mut Ram(vec![0; 16]), 0xee30_1a20);
    assert_eq!(f32::from_bits(c.vfp.d[1] as u32), 3.75);
}
