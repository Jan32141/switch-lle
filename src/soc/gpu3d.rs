//! Software execution of Maxwell 3D draws.
//!
//! So far: on each draw, the enabled shader programs are read from GPU
//! memory and surveyed (opcode names logged once per program, and the
//! code saved under $SL_SHADER_DUMP if set), as the first step towards
//! running them. Register layout as in yuzu / Eden's maxwell_3d.h.

use super::gpu::gpu_read;
use super::maxwell_ops::opcode;
use super::Ctx;
use std::collections::HashSet;

/// Word offsets of the 3D registers used here.
const PROGRAM_REGION: usize = 0x582;
const PIPELINES: usize = 0x800;
const PIPELINE_STRIDE: usize = 0x10;
/// Shader program header (SPH) size before the code.
const SPH_SIZE: u64 = 0x50;
const MAX_CODE: usize = 0x4000;

#[derive(Default)]
pub struct Renderer {
    /// Programs already surveyed (GPU VA).
    seen: HashSet<u64>,
    pub draws: u64,
}

/// Instructions of a program up to its end: words at multiples of 4 are
/// scheduling control and skipped. Ends at an unconditional EXIT that no
/// earlier branch jumps past.
pub fn program_code(code: &[u8]) -> Vec<(usize, u64)> {
    let mut out = Vec::new();
    let mut furthest = 0usize;
    for (i, w) in code.chunks_exact(8).enumerate() {
        if i % 4 == 0 {
            continue;
        }
        let insn = u64::from_le_bytes(w.try_into().unwrap());
        let pc = i * 8;
        out.push((pc, insn));
        match opcode(insn) {
            Some("BRA") | Some("SSY") | Some("PBK") | Some("CAL") => {
                let off = ((insn >> 20) & 0xff_ffff) as u32;
                let off = ((off << 8) as i32 >> 8) as i64;
                let target = pc as i64 + 8 + off;
                if target > 0 {
                    furthest = furthest.max(target as usize);
                }
            }
            Some("EXIT") if (insn >> 16) & 0xf == 7 && pc >= furthest => break,
            _ => {}
        }
    }
    out
}

impl Renderer {
    /// A draw with the 3D registers `regs` of the channel (instance block
    /// `inst`).
    pub fn draw(&mut self, ctx: &mut Ctx, inst: u64, regs: &[u32]) {
        self.draws += 1;
        let base = (regs[PROGRAM_REGION] as u64) << 32 | regs[PROGRAM_REGION + 1] as u64;
        for stage in 0..6 {
            let p = &regs[PIPELINES + stage * PIPELINE_STRIDE..];
            // VertexB (stage 1) is always enabled.
            if p[0] & 1 == 0 && stage != 1 {
                continue;
            }
            let va = base + p[1] as u64;
            if !self.seen.insert(va) {
                continue;
            }
            let mut raw = vec![0u8; SPH_SIZE as usize + MAX_CODE];
            gpu_read(ctx, inst, va, &mut raw);
            let code = program_code(&raw[SPH_SIZE as usize..]);
            let mut names: Vec<&str> = code.iter().map(|&(_, i)| opcode(i).unwrap_or("?")).collect();
            if let Ok(dir) = std::env::var("SL_SHADER_DUMP") {
                let len = SPH_SIZE as usize + code.last().map_or(0, |c| c.0 + 8);
                let _ = std::fs::write(format!("{}/shader_{:x}_s{}.bin", dir, va, stage), &raw[..len]);
            }
            let n = names.len();
            names.sort();
            names.dedup();
            crate::info!(
                "GPU: shader stage {} at {:#x} (type {}): {} instructions, {}",
                stage,
                va,
                (p[0] >> 4) & 0xf,
                n,
                names.join(" ")
            );
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn program_ends_at_exit() {
        // control word, MOV32I, EXIT (predicate PT), then garbage.
        let words: [u64; 4] = [0, 0x0103_f800_0000_0007, 0xe300_0000_0007_000f, 0xffff_ffff_ffff_ffff];
        let raw: Vec<u8> = words.iter().flat_map(|w| w.to_le_bytes()).collect();
        let code = program_code(&raw);
        assert_eq!(code.len(), 2);
        assert_eq!(opcode(code[1].1), Some("EXIT"));
    }
}
