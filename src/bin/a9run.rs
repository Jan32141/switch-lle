//! Runs the ADSP's Cortex-A9 core on a flat RAM image and prints the final
//! state, for differential testing against another ARM implementation
//! (see `tools/a9diff.py`).
//!
//! Input on stdin, one item per line (numbers in hex):
//!   mem <addr> <bytes>   load bytes
//!   r <n> <value>        set a core register (r15 = start PC)
//!   cpsr <value>         set CPSR (T bit selects Thumb)
//!   d <n> <value>        set a VFP/NEON doubleword
//!   steps <n>            instructions to execute
//!   dump <addr> <len>    memory to print at the end
//! Output: `r0..r15`, `cpsr`, `d0..d31` and the dumped memory.

use std::io::Read;
use switch_lle::cpu::a9::{A9Mem, A9};

struct Ram(Vec<u8>);

impl A9Mem for Ram {
    fn read(&mut self, addr: u32, size: u32) -> u32 {
        (0..size).fold(0, |v, i| v | (*self.0.get((addr + i) as usize).unwrap_or(&0) as u32) << (8 * i))
    }
    fn write(&mut self, addr: u32, size: u32, val: u32) {
        for i in 0..size {
            if let Some(b) = self.0.get_mut((addr + i) as usize) {
                *b = (val >> (8 * i)) as u8;
            }
        }
    }
}

fn hex(s: &str) -> u64 {
    u64::from_str_radix(s.trim_start_matches("0x"), 16).expect("hex number")
}

fn main() {
    let mut input = String::new();
    std::io::stdin().read_to_string(&mut input).unwrap();
    let mut ram = Ram(vec![0; 0x20000]);
    let mut c = A9::new();
    c.reset(0);
    c.enable_fpu();
    let mut steps = 1;
    let mut dumps = Vec::new();
    for line in input.lines() {
        let f: Vec<&str> = line.split_whitespace().collect();
        match f.as_slice() {
            ["mem", a, bytes] => {
                let a = hex(a) as usize;
                for i in 0..bytes.len() / 2 {
                    ram.0[a + i] = u8::from_str_radix(&bytes[2 * i..2 * i + 2], 16).unwrap();
                }
            }
            ["r", n, v] => c.r[hex(n) as usize] = hex(v) as u32,
            ["cpsr", v] => c.cpsr = hex(v) as u32,
            ["d", n, v] => c.vfp.d[hex(n) as usize] = hex(v),
            ["steps", n] => steps = hex(n),
            ["dump", a, n] => dumps.push((hex(a) as usize, hex(n) as usize)),
            [] => {}
            _ => panic!("bad input line: {}", line),
        }
    }
    for _ in 0..steps {
        c.step(&mut ram);
    }
    for i in 0..16 {
        println!("r{} {:08x}", i, c.r[i]);
    }
    println!("cpsr {:08x}", c.cpsr);
    for i in 0..32 {
        println!("d{} {:016x}", i, c.vfp.d[i]);
    }
    for (a, n) in dumps {
        let bytes: String = ram.0[a..a + n].iter().map(|b| format!("{:02x}", b)).collect();
        println!("mem {:x} {}", a, bytes);
    }
}
