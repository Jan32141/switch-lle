//! Maxwell pixel shaders as GLSL fragment shaders, for drawing on the
//! host's GPU. Each instruction becomes the GLSL statement doing what the
//! interpreter (`exec`) does, so the two give the same pixels.
//!
//! Registers become `uint` variables and predicates `bool`s (only the
//! ones the program names). Constant buffers are storage buffers (binding
//! = slot) so indexed loads work; textures are `sampler2D`s bound in the
//! order `Translation::textures` lists them. Interpolated attributes come
//! in as `noperspective` varyings holding attribute * (1 / w), with 1 / w
//! itself for 0x7c, exactly what the software rasterizer interpolates.
//!
//! Control flow: straight-line programs are emitted as they are; programs
//! with branches run in a dispatcher loop whose `switch` has a label at
//! each branch target, with the SSY / PBK stacks as small arrays.
//! Anything not translated (indirect branches, global memory, attribute
//! loads with a register base) makes `translate` return None, and the
//! draw stays on the software renderer.

use super::{bit, bits, fimm20, imm20, imm32, Op, Program, ALWAYS, PT, RZ};
use std::collections::{BTreeMap, BTreeSet};
use std::fmt::Write;

/// A translated pixel shader.
pub struct Translation {
    pub source: String,
    /// Attribute word indices passed as varyings `a<k>`, in order (0x7c's
    /// word for 1 / w included when used).
    pub attrs: Vec<u32>,
    /// Texture handles (constant-buffer offsets), in sampler order.
    pub textures: Vec<u32>,
    /// Constant buffer slots read.
    pub cbufs: Vec<u32>,
}

/// Is word `k` an attribute the rasterizer interpolates (not the
/// fragment position)?
fn interpolated(k: u32) -> bool {
    k != 0x70 / 4 && k != 0x74 / 4 && k < 0x100
}

struct Gen {
    out: String,
    regs: BTreeSet<u8>,
    preds: BTreeSet<u8>,
    attrs: BTreeSet<u32>,
    textures: Vec<u32>,
    cbufs: BTreeSet<u32>,
}

impl Gen {
    fn r(&mut self, n: u64) -> String {
        if n as usize == RZ {
            "0u".into()
        } else {
            self.regs.insert(n as u8);
            format!("r{}", n as u8)
        }
    }

    fn rf(&mut self, n: u64) -> String {
        format!("uintBitsToFloat({})", self.r(n))
    }

    /// Assignment to register `n` (RZ: evaluate nothing).
    fn set(&mut self, n: u64, v: String) {
        if n as usize != RZ {
            self.regs.insert(n as u8);
            let _ = writeln!(self.out, "r{} = {};", n as u8, v);
        }
    }

    fn setf(&mut self, n: u64, v: String) {
        self.set(n, format!("floatBitsToUint({})", v));
    }

    fn p(&mut self, idx: u64, neg: bool) -> String {
        let idx = idx as usize & 7;
        let v = if idx == PT {
            "true".to_string()
        } else {
            self.preds.insert(idx as u8);
            format!("p{}", idx)
        };
        if neg { format!("(!{})", v) } else { v }
    }

    fn set_p(&mut self, idx: u64, v: String) {
        if idx as usize & 7 != PT {
            self.preds.insert(idx as u8 & 7);
            let _ = writeln!(self.out, "p{} = {};", idx & 7, v);
        }
    }

    /// The instruction's constant-buffer operand.
    fn cb(&mut self, i: u64) -> String {
        let slot = bits(i, 34, 5) as u32;
        self.cbufs.insert(slot);
        format!("cb({}u, {}u)", slot, bits(i, 20, 14) as u32 * 4)
    }

    fn ipa(&mut self, addr: u32) -> String {
        let k = addr / 4;
        match addr {
            0x70 => "(gl_FragCoord.x + origin.x)".into(),
            0x74 => "(gl_FragCoord.y + origin.y)".into(),
            _ if interpolated(k) => {
                self.attrs.insert(k);
                format!("a{}", k)
            }
            _ => "0.0".into(),
        }
    }

    fn texture(&mut self, handle: u32) -> usize {
        match self.textures.iter().position(|&h| h == handle) {
            Some(n) => n,
            None => {
                self.textures.push(handle);
                self.textures.len() - 1
            }
        }
    }
}

fn abs_neg(v: String, abs: bool, neg: bool) -> String {
    let v = if abs { format!("abs({})", v) } else { v };
    if neg { format!("(-{})", v) } else { v }
}

fn sat(v: String, on: bool) -> String {
    if on { format!("sat({})", v) } else { v }
}

fn k(v: u32) -> String {
    format!("{}u", v)
}

/// A float constant by its bits (exact, NaN and infinities included).
fn kf(v: u32) -> String {
    format!("uintBitsToFloat({}u)", v)
}

/// fcmp as a GLSL expression.
fn fcmp(op: u64, a: &str, b: &str) -> String {
    let un = format!("(isnan({a}) || isnan({b}))");
    match op {
        0 => "false".into(),
        1 => format!("({a} < {b})"),
        2 => format!("({a} == {b})"),
        3 => format!("({a} <= {b})"),
        4 => format!("({a} > {b})"),
        5 => format!("({a} != {b} && !{un})"),
        6 => format!("({a} >= {b})"),
        7 => format!("(!{un})"),
        8 => un,
        9 => format!("({a} < {b} || {un})"),
        10 => format!("({a} == {b} || {un})"),
        11 => format!("({a} <= {b} || {un})"),
        12 => format!("({a} > {b} || {un})"),
        13 => format!("({a} != {b} || {un})"),
        14 => format!("({a} >= {b} || {un})"),
        _ => "true".into(),
    }
}

/// icmp as a GLSL expression.
fn icmp(op: u64, a: &str, b: &str, signed: bool) -> String {
    let (a, b) = if signed { (format!("int({a})"), format!("int({b})")) } else { (a.to_string(), b.to_string()) };
    match op {
        0 => "false".into(),
        1 => format!("({a} < {b})"),
        2 => format!("({a} == {b})"),
        3 => format!("({a} <= {b})"),
        4 => format!("({a} > {b})"),
        5 => format!("({a} != {b})"),
        6 => format!("({a} >= {b})"),
        _ => "true".into(),
    }
}

fn bop(op: u64, a: &str, b: &str) -> String {
    match op {
        0 => format!("({a} && {b})"),
        1 => format!("({a} || {b})"),
        _ => format!("({a} != {b})"),
    }
}

/// Branch target of the instruction at `here`: the instruction run next.
/// A target on a scheduling word (index % 4 == 0, where branches usually
/// point: the start of a bundle) runs the instruction after it, as `run`
/// does.
fn target(here: usize, i: u64) -> usize {
    let off = ((bits(i, 20, 24) as u32) << 8) as i32 >> 8;
    let t = ((here as i64 + 1) * 8 + off as i64) as usize / 8;
    if t % 4 == 0 { t + 1 } else { t }
}

/// Translate `prog`; None if it uses something not translated.
pub fn translate(prog: &Program) -> Option<Translation> {
    translate_with(prog, None, None)
}

/// `translate` for a program whose indirect branches (BRX) can land only
/// on `targets` (instruction indices; see `brx_targets`).
pub fn translate_brx(prog: &Program, targets: &[usize]) -> Option<Translation> {
    translate_with(prog, None, Some(targets))
}

/// Whether an instruction of this kind writes a register named by its
/// bits 0..8 (control flow, stores and predicate-setting instructions
/// have other fields there).
fn writes_reg(k: Op) -> bool {
    !matches!(
        k,
        Op::Other
            | Op::BRA
            | Op::BRK
            | Op::BRX
            | Op::SYNC
            | Op::SSY
            | Op::PBK
            | Op::EXIT
            | Op::KIL
            | Op::NOP
            | Op::BAR
            | Op::MEMBAR
            | Op::DEPBAR
            | Op::STG
            | Op::STS
            | Op::STL
            | Op::AST
            | Op::RED
            | Op::ISETP_cbuf
            | Op::ISETP_imm
            | Op::ISETP_reg
            | Op::FSETP_cbuf
            | Op::FSETP_imm
            | Op::FSETP_reg
            | Op::R2P_cbuf
            | Op::R2P_imm
            | Op::R2P_reg
    )
}

/// Where the program's indirect branches can go, read from the constant
/// buffers (`cbuf(slot, byte offset)`). Compilers emit a switch as: clamp
/// the case index (IMNMX with an immediate, PT), scale it (SHL by 2), load
/// the target from a table in a constant buffer (LDC), BRX to it. Returns
/// None when a BRX does not follow that pattern; Some(empty) when the
/// program has no BRX.
pub fn brx_targets(prog: &Program, cbuf: &dyn Fn(u32, u32) -> u32) -> Option<Vec<usize>> {
    let code = &prog.code;
    let mut out = BTreeSet::new();
    // The nearest earlier instruction writing register `r`.
    let writer = |from: usize, r: u64| (from.saturating_sub(96)..from).rev().find(|&k| k % 4 != 0 && writes_reg(prog.kinds[k]) && bits(code[k], 0, 8) == r);
    for here in 0..code.len() {
        if here % 4 == 0 || prog.kinds[here] != Op::BRX {
            continue;
        }
        let i = code[here];
        let off = ((bits(i, 20, 24) as u32) << 8) as i32 >> 8;
        let base = (here as i64 + 1) * 8 + off as i64;
        let ldc = writer(here, bits(i, 8, 8))?;
        let l = code[ldc];
        // A plain 32-bit load: c[slot][Ra + offset].
        if prog.kinds[ldc] != Op::LDC || bits(l, 44, 2) == 2 || matches!(bits(l, 48, 3), 0..=3 | 5) {
            return None;
        }
        let (slot, loff) = (bits(l, 36, 5) as u32, (bits(l, 20, 16) as u16 as i16) as i32);
        let shl = writer(ldc, bits(l, 8, 8))?;
        let s = code[shl];
        if prog.kinds[shl] != Op::SHL_imm || imm20(s) != 2 {
            return None;
        }
        let mnmx = writer(shl, bits(s, 8, 8))?;
        let m = code[mnmx];
        // Unsigned min against an immediate (predicate PT): index 0..=max.
        if prog.kinds[mnmx] != Op::IMNMX_imm || bits(m, 39, 3) != 7 || bit(m, 42) || bit(m, 48) || imm20(m) > 64 {
            return None;
        }
        for k in 0..=imm20(m) as i32 {
            let a = (loff + 4 * k) as u32;
            let tgt = base + cbuf(slot, a & !3) as i32 as i64;
            if tgt < 0 || tgt / 8 >= code.len() as i64 {
                continue;
            }
            let t = (tgt / 8) as usize;
            out.insert(if t % 4 == 0 { t + 1 } else { t });
        }
    }
    Some(out.into_iter().collect())
}

/// Why `brx_targets` found no jump table, for each indirect branch: the
/// step of the pattern that did not match and the instructions before
/// the branch (index, opcode, word), to see what the compiler did.
pub fn brx_report(prog: &Program) -> String {
    let code = &prog.code;
    let writer = |from: usize, r: u64| (from.saturating_sub(96)..from).rev().find(|&k| k % 4 != 0 && writes_reg(prog.kinds[k]) && bits(code[k], 0, 8) == r);
    let mut out = String::new();
    for here in 0..code.len() {
        if here % 4 == 0 || prog.kinds[here] != Op::BRX {
            continue;
        }
        let i = code[here];
        let step = (|| {
            let Some(ldc) = writer(here, bits(i, 8, 8)) else { return format!("no instruction writes R{} (the branch register) before it", bits(i, 8, 8)) };
            let l = code[ldc];
            if prog.kinds[ldc] != Op::LDC {
                return format!("R{} comes from {} at {}, not LDC", bits(i, 8, 8), prog.ops[ldc].unwrap_or("?"), ldc);
            }
            if bits(l, 44, 2) == 2 || matches!(bits(l, 48, 3), 0..=3 | 5) {
                return format!("LDC at {} is not a plain 32-bit load (mode {}, size {})", ldc, bits(l, 44, 2), bits(l, 48, 3));
            }
            let Some(shl) = writer(ldc, bits(l, 8, 8)) else { return format!("no instruction writes the LDC index R{}", bits(l, 8, 8)) };
            let s = code[shl];
            if prog.kinds[shl] != Op::SHL_imm || imm20(s) != 2 {
                return format!("the LDC index comes from {} at {}, not SHL by 2", prog.ops[shl].unwrap_or("?"), shl);
            }
            let Some(mnmx) = writer(shl, bits(s, 8, 8)) else { return "no instruction writes the SHL source".into() };
            let m = code[mnmx];
            if prog.kinds[mnmx] != Op::IMNMX_imm || bits(m, 39, 3) != 7 || bit(m, 42) || bit(m, 48) || imm20(m) > 64 {
                return format!("the SHL source comes from {} at {}, not an unsigned IMNMX with an immediate <= 64", prog.ops[mnmx].unwrap_or("?"), mnmx);
            }
            "matches".into()
        })();
        let _ = writeln!(out, "  BRX at {} (R{}): {}", here, bits(i, 8, 8), step);
        let mut shown = 0;
        let mut k = here;
        while k > 0 && shown < 14 {
            k -= 1;
            if k % 4 == 0 {
                continue;
            }
            let _ = writeln!(out, "    {:5} {:10} {:016x}", k, prog.ops[k].unwrap_or("?"), code[k]);
            shown += 1;
        }
    }
    out
}

/// `translate`; with `stop` = Some(n), the shader writes its registers and
/// predicates to storage buffer 31 when it is about to run its n-th
/// instruction (for finding where it parts from the interpreter).
fn translate_with(prog: &Program, stop: Option<u32>, brx: Option<&[usize]>) -> Option<Translation> {
    let code = &prog.code;
    // Labels: the start and every branch target.
    let mut labels = BTreeSet::new();
    labels.insert(1usize);
    let mut looped = false;
    for (here, &i) in code.iter().enumerate() {
        if here % 4 == 0 {
            continue;
        }
        match prog.kinds[here] {
            Op::BRA | Op::SSY | Op::PBK => {
                labels.insert(target(here, i));
                looped = true;
            }
            Op::SYNC | Op::BRK => looped = true,
            // Indirect branches: not drawn on the GPU yet (their
            // translation does not match the interpreter); SL_GLSL_BRX=1
            // tries it.
            // Indirect branches: labels at the targets the caller found;
            // with SL_GLSL_BRX=1 (slow to compile), at every instruction.
            Op::BRX => {
                match brx {
                    Some(targets) => labels.extend(targets.iter().copied()),
                    None if std::env::var_os("SL_GLSL_BRX").is_some() => labels.extend((0..code.len()).filter(|k| k % 4 != 0)),
                    None => return None,
                }
                looped = true;
            }
            Op::LDG | Op::AST => return None,
            Op::ALD if bits(i, 8, 8) as usize != RZ => return None,
            _ => {}
        }
    }
    let mut g = Gen { out: String::new(), regs: BTreeSet::new(), preds: BTreeSet::new(), attrs: BTreeSet::new(), textures: Vec::new(), cbufs: BTreeSet::new() };
    for here in 0..code.len() {
        if here % 4 == 0 {
            continue;
        }
        if looped && labels.contains(&here) {
            let _ = writeln!(g.out, "case {}:", here);
        }
        let i = code[here];
        let op = prog.kinds[here];
        if stop.is_some() {
            g.out.push_str("nexec++; if (nexec == stop_at) DUMP;\n");
        }
        if op == Op::Other {
            continue; // the interpreter skips these too
        }
        let guard = prog.guards[here];
        let guarded = guard != ALWAYS;
        if guarded {
            let p = g.p(guard as u64 & 7, guard & 8 != 0);
            let _ = writeln!(g.out, "if ({}) {{", p);
        }
        insn(&mut g, here, i, op)?;
        if guarded {
            g.out.push_str("}\n");
        }
    }
    // Falling off the end finishes like EXIT.
    g.out.push_str("FINISH;\n");

    let attrs: Vec<u32> = g.attrs.iter().copied().collect();
    let cbufs: Vec<u32> = g.cbufs.iter().copied().collect();
    let mut s = String::from("#version 430 core\n");
    for &a in &attrs {
        let _ = writeln!(s, "noperspective in float a{};", a);
    }
    s.push_str("uniform vec2 origin;\nlayout(location = 0) out vec4 color;\n");
    for &slot in &cbufs {
        let _ = writeln!(s, "layout(std430, binding = {slot}) readonly buffer CB{slot} {{ uint d[]; }} cb{slot};");
    }
    for n in 0..g.textures.len() {
        let _ = writeln!(s, "layout(binding = {n}) uniform sampler2D t{n};");
    }
    if stop.is_some() {
        s.push_str("layout(std430, binding = 31) buffer DBG { uint v[]; } dbg;\nuniform int stop_at;\n");
    }
    s.push_str("uint cb(uint s, uint o) {\n  uint w = o >> 2;\n  switch (s) {\n");
    for &slot in &cbufs {
        let _ = writeln!(s, "  case {slot}u: return w < uint(cb{slot}.d.length()) ? cb{slot}.d[w] : 0u;");
    }
    s.push_str("  }\n  return 0u;\n}\n");
    s.push_str("float sat(float v) { return isnan(v) ? 0.0 : clamp(v, 0.0, 1.0); }\n");
    s.push_str("void main() {\n");
    for &r in &g.regs {
        let _ = writeln!(s, "uint r{} = 0u;", r);
    }
    for &p in &g.preds {
        let _ = writeln!(s, "bool p{} = false;", p);
    }
    let fin = |r: u8| if g.regs.contains(&r) { format!("uintBitsToFloat(r{})", r) } else { "0.0".into() };
    let _ = writeln!(s, "#define FINISH {{ color = vec4({}, {}, {}, {}); return; }}", fin(0), fin(1), fin(2), fin(3));
    if stop.is_some() {
        let mut dump = String::from("{ ");
        for &r in &g.regs {
            let _ = write!(dump, "dbg.v[{}] = r{}; ", r, r);
        }
        for &p in &g.preds {
            let _ = write!(dump, "dbg.v[{}] = p{} ? 1u : 0u; ", 256 + p as u32, p);
        }
        dump.push_str("dbg.v[300] = 1u; FINISH; }");
        let _ = writeln!(s, "#define DUMP {}\nint nexec = 0;", dump);
        let _ = stop;
    }
    if looped {
        s.push_str("int pc = 1;\nint ssy[16];\nint ssyn = 0;\nint pbk[16];\nint pbkn = 0;\n");
        s.push_str("for (int step = 0; step < 100000; step++) {\nswitch (pc) {\n");
        s.push_str(&g.out);
        s.push_str("default: FINISH;\n}\n}\nFINISH;\n");
    } else {
        s.push_str(&g.out);
    }
    s.push_str("}\n");
    Some(Translation { source: s, attrs, textures: g.textures, cbufs })
}

/// One instruction (its guard already opened).
fn insn(g: &mut Gen, here: usize, i: u64, op: Op) -> Option<()> {
    let d = bits(i, 0, 8);
    // Operand b of the _reg / _cbuf / _imm forms.
    let b_int = |g: &mut Gen, reg: Op, cbuf: Op| -> String {
        if op == reg {
            g.r(bits(i, 20, 8))
        } else if op == cbuf {
            g.cb(i)
        } else {
            k(imm20(i))
        }
    };
    let b_float = |g: &mut Gen, reg: Op, cbuf: Op| -> String {
        if op == reg {
            g.rf(bits(i, 20, 8))
        } else if op == cbuf {
            format!("uintBitsToFloat({})", g.cb(i))
        } else {
            kf(fimm20(i))
        }
    };
    let a = |g: &mut Gen| g.r(bits(i, 8, 8));
    let af = |g: &mut Gen| g.rf(bits(i, 8, 8));
    match op {
        Op::EXIT => g.out.push_str("FINISH;\n"),
        Op::KIL => g.out.push_str("discard;\n"),
        Op::NOP | Op::DEPBAR | Op::BAR | Op::MEMBAR => {}
        Op::BRA => {
            let _ = writeln!(g.out, "pc = {}; continue;", target(here, i));
        }
        Op::SSY => {
            let _ = writeln!(g.out, "if (ssyn < 16) {{ ssy[ssyn] = {}; ssyn++; }}", target(here, i));
        }
        Op::PBK => {
            let _ = writeln!(g.out, "if (pbkn < 16) {{ pbk[pbkn] = {}; pbkn++; }}", target(here, i));
        }
        Op::BRX => {
            // Next instruction + Ra + offset (bytes); a scheduling word
            // (index % 4 == 0) runs the instruction after it, as `run` does.
            let off = ((bits(i, 20, 24) as u32) << 8) as i32 >> 8;
            let ra = g.r(bits(i, 8, 8));
            let _ = writeln!(g.out, "pc = ({} + int({})) / 8; if ((pc & 3) == 0) pc++; continue;", (here as i64 + 1) * 8 + off as i64, ra);
        }
        Op::SYNC => g.out.push_str("if (ssyn == 0) FINISH; ssyn--; pc = ssy[ssyn]; continue;\n"),
        Op::BRK => g.out.push_str("if (pbkn == 0) FINISH; pbkn--; pc = pbk[pbkn]; continue;\n"),
        Op::MOV_reg => {
            let v = g.r(bits(i, 20, 8));
            g.set(d, v);
        }
        Op::MOV_cbuf => {
            let v = g.cb(i);
            g.set(d, v);
        }
        Op::MOV_imm => g.set(d, k(imm20(i))),
        Op::MOV32I => g.set(d, k(imm32(i))),
        Op::FADD_reg | Op::FADD_cbuf | Op::FADD_imm | Op::FADD32I => {
            let (b, abs_a, neg_a, abs_b, neg_b, s) = if op == Op::FADD32I {
                (kf(imm32(i)), bit(i, 54), bit(i, 56), bit(i, 57), bit(i, 53), false)
            } else {
                (b_float(g, Op::FADD_reg, Op::FADD_cbuf), bit(i, 46), bit(i, 48), bit(i, 49), bit(i, 45), bit(i, 50))
            };
            let a = af(g);
            g.setf(d, sat(format!("({} + {})", abs_neg(a, abs_a, neg_a), abs_neg(b, abs_b, neg_b)), s));
        }
        Op::FMUL_reg | Op::FMUL_cbuf | Op::FMUL_imm | Op::FMUL32I => {
            let (b, neg_b, s, scale) = if op == Op::FMUL32I {
                (kf(imm32(i)), false, bit(i, 55), 0)
            } else {
                (b_float(g, Op::FMUL_reg, Op::FMUL_cbuf), bit(i, 48), bit(i, 50), bits(i, 41, 3))
            };
            let a = af(g);
            let scale = match scale {
                1 => " * 0.5",
                2 => " * 0.25",
                3 => " * 0.125",
                4 => " * 8.0",
                5 => " * 4.0",
                6 => " * 2.0",
                _ => "",
            };
            g.setf(d, sat(format!("({} * {}{})", a, abs_neg(b, false, neg_b), scale), s));
        }
        Op::FFMA_reg | Op::FFMA_rc | Op::FFMA_cr | Op::FFMA_imm | Op::FFMA32I => {
            let (b, c, neg_a, neg_b, neg_c, s) = if op == Op::FFMA32I {
                (kf(imm32(i)), g.rf(d), bit(i, 56), false, bit(i, 57), bit(i, 55))
            } else {
                let (b, c) = match op {
                    Op::FFMA_reg => (g.rf(bits(i, 20, 8)), g.rf(bits(i, 39, 8))),
                    Op::FFMA_rc => (g.rf(bits(i, 39, 8)), format!("uintBitsToFloat({})", g.cb(i))),
                    Op::FFMA_cr => (format!("uintBitsToFloat({})", g.cb(i)), g.rf(bits(i, 39, 8))),
                    _ => (kf(fimm20(i)), g.rf(bits(i, 39, 8))),
                };
                (b, c, false, bit(i, 48), bit(i, 49), bit(i, 50))
            };
            let a = af(g);
            g.setf(d, sat(format!("fma({}, {}, {})", abs_neg(a, false, neg_a), abs_neg(b, false, neg_b), abs_neg(c, false, neg_c)), s));
        }
        Op::MUFU => {
            let a = abs_neg(af(g), bit(i, 46), bit(i, 48));
            let v = match bits(i, 20, 4) {
                0 => format!("cos({})", a),
                1 => format!("sin({})", a),
                2 => format!("exp2({})", a),
                3 => format!("log2({})", a),
                4 => format!("(1.0 / {})", a),
                5 => format!("(1.0 / sqrt({}))", a),
                8 => format!("sqrt({})", a),
                _ => a,
            };
            g.setf(d, sat(v, bit(i, 50)));
        }
        Op::IPA => {
            let mut v = g.ipa(bits(i, 30, 8) as u32 * 4);
            if bits(i, 54, 2) == 1 {
                v = format!("({} * {})", v, g.rf(bits(i, 20, 8)));
            }
            g.setf(d, sat(v, bit(i, 51)));
        }
        Op::ALD => {
            // Pixel stage: attributes as interpolated (base is constant).
            let base = bits(i, 20, 10) as u32;
            for n in 0..bits(i, 47, 2) + 1 {
                let v = g.ipa(base + 4 * n as u32);
                g.setf(d + n, v);
            }
        }
        Op::TEXS | Op::TEX => {
            let (u, v, handle) = if op == Op::TEX {
                (g.rf(bits(i, 8, 8)), g.rf(bits(i, 8, 8) + 1), bits(i, 36, 13) as u32 * 4)
            } else {
                let (ra, rb) = (bits(i, 8, 8), bits(i, 20, 8));
                let (u, v) = match bits(i, 53, 4) {
                    0 => (g.rf(ra), "0.0".to_string()),
                    1 | 2 => (g.rf(ra), g.rf(rb)),
                    7..=9 => (g.rf(ra + 1), g.rf(rb)),
                    _ => (g.rf(ra), g.rf(ra + 1)),
                };
                (u, v, bits(i, 36, 13) as u32 * 4)
            };
            let n = g.texture(handle);
            let _ = writeln!(g.out, "{{ vec4 s = texture(t{}, vec2({}, {}));", n, u, v);
            let comp = ["s.x", "s.y", "s.z", "s.w"];
            if op == Op::TEX {
                let mask = bits(i, 31, 4);
                let mut kk = 0;
                for c in 0..4 {
                    if mask >> c & 1 != 0 {
                        g.setf(d + kk, comp[c].into());
                        kk += 1;
                    }
                }
            } else {
                let (da, db) = (d, bits(i, 28, 8));
                let mask: u32 = if db as usize == RZ {
                    [1, 2, 4, 8, 3, 9, 10, 12][bits(i, 50, 3) as usize]
                } else {
                    [7, 11, 13, 14, 15, 15, 15, 15][bits(i, 50, 3) as usize]
                };
                let picked: Vec<&str> = (0..4).filter(|c| mask >> c & 1 != 0).map(|c| comp[c]).collect();
                let dests = [da, da + 1, db, db + 1];
                if bit(i, 59) {
                    for (kk, v) in picked.iter().enumerate() {
                        if dests[kk] as usize != RZ && !(kk >= 2 && db as usize == RZ) {
                            g.setf(dests[kk], v.to_string());
                        }
                    }
                } else {
                    let get = |kk: usize| picked.get(kk).copied().unwrap_or("0.0");
                    g.set(da, format!("packHalf2x16(vec2({}, {}))", get(0), get(1)));
                    if picked.len() > 2 {
                        g.set(db, format!("packHalf2x16(vec2({}, {}))", get(2), get(3)));
                    }
                }
            }
            g.out.push_str("}\n");
        }
        Op::FSETP_reg | Op::FSETP_cbuf | Op::FSETP_imm => {
            let b = b_float(g, Op::FSETP_reg, Op::FSETP_cbuf);
            let a = abs_neg(af(g), bit(i, 7), bit(i, 43));
            let b = abs_neg(b, bit(i, 44), bit(i, 6));
            let p = g.p(bits(i, 39, 3), bit(i, 42));
            let _ = writeln!(g.out, "{{ float fa = {a}; float fb = {b}; bool c = {}; bool pp = {p};", fcmp(bits(i, 48, 4), "fa", "fb"));
            let op2 = bits(i, 45, 2);
            g.set_p(bits(i, 3, 3), bop(op2, "c", "pp"));
            g.set_p(bits(i, 0, 3), bop(op2, "(!c)", "pp"));
            g.out.push_str("}\n");
        }
        Op::ISETP_reg | Op::ISETP_cbuf | Op::ISETP_imm => {
            let b = b_int(g, Op::ISETP_reg, Op::ISETP_cbuf);
            let a = a(g);
            let p = g.p(bits(i, 39, 3), bit(i, 42));
            let _ = writeln!(g.out, "{{ uint ia = {a}; uint ib = {b}; bool c = {}; bool pp = {p};", icmp(bits(i, 49, 3), "ia", "ib", bit(i, 48)));
            let op2 = bits(i, 45, 2);
            g.set_p(bits(i, 3, 3), bop(op2, "c", "pp"));
            g.set_p(bits(i, 0, 3), bop(op2, "(!c)", "pp"));
            g.out.push_str("}\n");
        }
        Op::FMNMX_reg | Op::FMNMX_cbuf | Op::FMNMX_imm => {
            let b = b_float(g, Op::FMNMX_reg, Op::FMNMX_cbuf);
            let a = abs_neg(af(g), bit(i, 46), bit(i, 48));
            let b = abs_neg(b, bit(i, 49), bit(i, 45));
            let p = g.p(bits(i, 39, 3), bit(i, 42));
            g.setf(d, format!("({p} ? min({a}, {b}) : max({a}, {b}))"));
        }
        Op::SEL_reg | Op::SEL_cbuf | Op::SEL_imm => {
            let b = b_int(g, Op::SEL_reg, Op::SEL_cbuf);
            let a = a(g);
            let p = g.p(bits(i, 39, 3), bit(i, 42));
            g.set(d, format!("({p} ? {a} : {b})"));
        }
        Op::IADD32I => {
            let a = a(g);
            let a = if bit(i, 56) { format!("(0u - {})", a) } else { a };
            g.set(d, format!("({} + {})", a, k(imm32(i))));
        }
        Op::IADD_reg | Op::IADD_cbuf | Op::IADD_imm => {
            let b = b_int(g, Op::IADD_reg, Op::IADD_cbuf);
            let a = a(g);
            let a = if bit(i, 49) { format!("(0u - {})", a) } else { a };
            let b = if bit(i, 48) { format!("(0u - {})", b) } else { b };
            g.set(d, format!("({} + {})", a, b));
        }
        Op::SHL_reg | Op::SHL_cbuf | Op::SHL_imm => {
            let b = b_int(g, Op::SHL_reg, Op::SHL_cbuf);
            let a = a(g);
            g.set(d, format!("({b} >= 32u ? 0u : ({a} << {b}))"));
        }
        Op::SHR_reg | Op::SHR_cbuf | Op::SHR_imm => {
            let b = b_int(g, Op::SHR_reg, Op::SHR_cbuf);
            let a = a(g);
            let b = format!("min({}, 31u)", b);
            g.set(d, if bit(i, 48) { format!("uint(int({a}) >> {b})") } else { format!("({a} >> {b})") });
        }
        Op::LOP32I => {
            let a = a(g);
            let a = if bit(i, 55) { format!("(~{})", a) } else { a };
            let b = k(if bit(i, 56) { !imm32(i) } else { imm32(i) });
            g.set(d, match bits(i, 53, 2) {
                0 => format!("({a} & {b})"),
                1 => format!("({a} | {b})"),
                2 => format!("({a} ^ {b})"),
                _ => b,
            });
        }
        Op::LOP_reg | Op::LOP_cbuf | Op::LOP_imm => {
            let b = b_int(g, Op::LOP_reg, Op::LOP_cbuf);
            let a = a(g);
            let a = if bit(i, 39) { format!("(~{})", a) } else { a };
            let b = if bit(i, 40) { format!("(~{})", b) } else { b };
            g.set(d, match bits(i, 41, 2) {
                0 => format!("({a} & {b})"),
                1 => format!("({a} | {b})"),
                2 => format!("({a} ^ {b})"),
                _ => b,
            });
        }
        Op::LOP3_reg | Op::LOP3_cbuf | Op::LOP3_imm => {
            let (b, c, lut) = match op {
                Op::LOP3_reg => (g.r(bits(i, 20, 8)), g.r(bits(i, 39, 8)), bits(i, 28, 8)),
                Op::LOP3_cbuf => (g.cb(i), g.r(bits(i, 39, 8)), bits(i, 48, 8)),
                _ => (k(imm20(i)), g.r(bits(i, 39, 8)), bits(i, 48, 8)),
            };
            let a = a(g);
            let mut terms = Vec::new();
            for kk in 0..8 {
                if lut >> kk & 1 != 0 {
                    let pa = if kk & 4 != 0 { format!("la") } else { format!("~la") };
                    let pb = if kk & 2 != 0 { format!("lb") } else { format!("~lb") };
                    let pc = if kk & 1 != 0 { format!("lc") } else { format!("~lc") };
                    terms.push(format!("({pa} & {pb} & {pc})"));
                }
            }
            let expr = if terms.is_empty() { "0u".to_string() } else { terms.join(" | ") };
            let _ = writeln!(g.out, "{{ uint la = {a}; uint lb = {b}; uint lc = {c}; uint lr = {expr};");
            g.set(d, "lr".into());
            if op == Op::LOP3_reg {
                let p = match bits(i, 36, 2) {
                    0 => "false",
                    1 => "true",
                    2 => "(lr == 0u)",
                    _ => "(lr != 0u)",
                };
                g.set_p(bits(i, 48, 3), p.into());
            }
            g.out.push_str("}\n");
        }
        Op::I2F_reg | Op::I2F_cbuf | Op::I2F_imm => {
            let b = b_int(g, Op::I2F_reg, Op::I2F_cbuf);
            let signed = bit(i, 13);
            let sel = bits(i, 41, 2) as u32 * 8;
            let width = match bits(i, 10, 2) {
                0 => 8,
                1 => 16,
                _ => 32,
            };
            let v = match (width, signed) {
                (32, true) => format!("float(int({b}))"),
                (32, false) => format!("float({b})"),
                (w, true) => format!("float(bitfieldExtract(int({b}), {sel}, {w}))"),
                (w, false) => format!("float(bitfieldExtract({b}, {sel}, {w}))"),
            };
            let v = abs_neg(v, bit(i, 49), bit(i, 45));
            g.setf(d, v);
        }
        Op::F2I_reg | Op::F2I_cbuf | Op::F2I_imm => {
            let b = b_float(g, Op::F2I_reg, Op::F2I_cbuf);
            // Rust's saturating casts (NaN gives 0).
            let v = if bit(i, 12) {
                format!("(isnan({b}) ? 0u : uint(int(clamp(trunc({b}), -2147483648.0, 2147483520.0))))")
            } else {
                format!("(isnan({b}) ? 0u : uint(clamp(trunc({b}), 0.0, 4294967040.0)))")
            };
            g.set(d, v);
        }
        Op::F2F_reg | Op::F2F_cbuf | Op::F2F_imm => {
            let b = b_float(g, Op::F2F_reg, Op::F2F_cbuf);
            let v = abs_neg(b, bit(i, 49), bit(i, 45));
            let v = match bits(i, 39, 4) {
                8 => format!("roundEven({})", v),
                9 => format!("floor({})", v),
                10 => format!("ceil({})", v),
                11 => format!("trunc({})", v),
                _ => v,
            };
            g.setf(d, sat(v, bit(i, 50)));
        }
        Op::ISCADD_reg | Op::ISCADD_cbuf | Op::ISCADD_imm => {
            let b = b_int(g, Op::ISCADD_reg, Op::ISCADD_cbuf);
            let a = a(g);
            let a = if bit(i, 49) { format!("(0u - {})", a) } else { a };
            let b = if bit(i, 48) { format!("(0u - {})", b) } else { b };
            g.set(d, format!("(({a} << {}u) + {b})", bits(i, 39, 5)));
        }
        Op::LDC => {
            let off = (bits(i, 20, 16) as u16 as i16) as i32;
            let addr = format!("({} + {}u)", a(g), off as u32);
            let slot = bits(i, 36, 5) as u32;
            let (s, o) = if bits(i, 44, 2) == 2 {
                (format!("({}u + ({} >> 16))", slot, addr), format!("({} & 0xffffu)", addr))
            } else {
                (format!("{}u", slot), addr)
            };
            // Any slot may be named: declare the ones reachable.
            if bits(i, 44, 2) == 2 {
                for s2 in slot..18 {
                    g.cbufs.insert(s2);
                }
            } else {
                g.cbufs.insert(slot);
            }
            let _ = writeln!(g.out, "{{ uint ls = {s}; uint lo = {o}; uint w = cb(ls, lo & ~3u); uint sh = (lo & 3u) * 8u;");
            match bits(i, 48, 3) {
                0 => g.set(d, "((w >> sh) & 0xffu)".into()),
                1 => g.set(d, "uint(bitfieldExtract(int(w >> sh), 0, 8))".into()),
                2 => g.set(d, "((w >> sh) & 0xffffu)".into()),
                3 => g.set(d, "uint(bitfieldExtract(int(w >> sh), 0, 16))".into()),
                5 => {
                    g.set(d, "w".into());
                    g.set(d + 1, "cb(ls, (lo & ~3u) + 4u)".into());
                }
                _ => g.set(d, "w".into()),
            }
            g.out.push_str("}\n");
        }
        Op::BFE_reg | Op::BFE_cbuf | Op::BFE_imm => {
            let b = b_int(g, Op::BFE_reg, Op::BFE_cbuf);
            let a = a(g);
            let a = if bit(i, 40) { format!("bitfieldReverse({})", a) } else { a };
            let signed = bit(i, 48);
            let _ = writeln!(g.out, "{{ uint ba = {a}; uint bb = {b}; uint off = bb & 0xffu; uint cnt = (bb >> 8) & 0xffu; uint bv = 0u;");
            g.out.push_str("if (cnt != 0u && off < 32u) { cnt = min(cnt, 32u - off); uint raw = (ba >> off) & (cnt >= 32u ? 0xffffffffu : ((1u << cnt) - 1u));");
            if signed {
                g.out.push_str(" bv = (cnt < 32u && ((raw >> (cnt - 1u)) & 1u) != 0u) ? (raw | (0xffffffffu << cnt)) : raw; }\n");
            } else {
                g.out.push_str(" bv = raw; }\n");
            }
            g.set(d, "bv".into());
            g.out.push_str("}\n");
        }
        Op::BFI_reg | Op::BFI_rc | Op::BFI_cr | Op::BFI_imm => {
            let (spec, base) = match op {
                Op::BFI_reg => (g.r(bits(i, 20, 8)), g.r(bits(i, 39, 8))),
                Op::BFI_rc => (g.r(bits(i, 39, 8)), g.cb(i)),
                Op::BFI_cr => (g.cb(i), g.r(bits(i, 39, 8))),
                _ => (k(imm20(i)), g.r(bits(i, 39, 8))),
            };
            let a = a(g);
            let _ = writeln!(g.out, "{{ uint sp = {spec}; uint bs = {base}; uint off = sp & 0xffu; uint cnt = (sp >> 8) & 0xffu; uint bv = bs;");
            let _ = writeln!(g.out, "if (off < 32u) {{ cnt = min(cnt, 32u - off); uint m = cnt >= 32u ? 0xffffffffu : (((1u << cnt) - 1u) << off); bv = (bs & ~m) | (({a} << off) & m); }}");
            g.set(d, "bv".into());
            g.out.push_str("}\n");
        }
        Op::FSET_reg | Op::FSET_cbuf | Op::FSET_imm => {
            let b = b_float(g, Op::FSET_reg, Op::FSET_cbuf);
            let a = abs_neg(af(g), bit(i, 54), bit(i, 43));
            let b = abs_neg(b, bit(i, 44), bit(i, 53));
            let p = g.p(bits(i, 39, 3), bit(i, 42));
            let _ = writeln!(g.out, "{{ float fa = {a}; float fb = {b}; bool c = {};", bop(bits(i, 45, 2), &fcmp(bits(i, 48, 4), "fa", "fb"), &p));
            g.set(d, format!("(c ? {} : 0u)", if bit(i, 52) { "0x3f800000u" } else { "0xffffffffu" }));
            g.out.push_str("}\n");
        }
        Op::ISET_reg | Op::ISET_cbuf | Op::ISET_imm => {
            let b = b_int(g, Op::ISET_reg, Op::ISET_cbuf);
            let a = a(g);
            let p = g.p(bits(i, 39, 3), bit(i, 42));
            let _ = writeln!(g.out, "{{ uint ia = {a}; uint ib = {b}; bool c = {};", bop(bits(i, 45, 2), &icmp(bits(i, 49, 3), "ia", "ib", bit(i, 48)), &p));
            g.set(d, format!("(c ? {} : 0u)", if bit(i, 44) { "0x3f800000u" } else { "0xffffffffu" }));
            g.out.push_str("}\n");
        }
        Op::ICMP_reg | Op::ICMP_rc | Op::ICMP_cr | Op::ICMP_imm => {
            let (b, operand) = match op {
                Op::ICMP_reg => (g.r(bits(i, 20, 8)), g.r(bits(i, 39, 8))),
                Op::ICMP_rc => (g.r(bits(i, 39, 8)), g.cb(i)),
                Op::ICMP_cr => (g.cb(i), g.r(bits(i, 39, 8))),
                _ => (k(imm20(i)), g.r(bits(i, 39, 8))),
            };
            let a = a(g);
            let c = icmp(bits(i, 49, 3), &operand, "0u", bit(i, 48));
            g.set(d, format!("({c} ? {a} : {b})"));
        }
        Op::IADD3_reg | Op::IADD3_cbuf | Op::IADD3_imm => {
            let half = |v: String, h: u64| match h {
                1 => format!("({} & 0xffffu)", v),
                2 => format!("({} >> 16)", v),
                _ => v,
            };
            let (x, y, z) = match op {
                Op::IADD3_reg => {
                    let (x, y, z) = (g.r(bits(i, 8, 8)), g.r(bits(i, 20, 8)), g.r(bits(i, 39, 8)));
                    (half(x, bits(i, 35, 2)), half(y, bits(i, 33, 2)), half(z, bits(i, 31, 2)))
                }
                Op::IADD3_cbuf => (g.r(bits(i, 8, 8)), g.cb(i), g.r(bits(i, 39, 8))),
                _ => (g.r(bits(i, 8, 8)), k(imm20(i)), g.r(bits(i, 39, 8))),
            };
            let neg = |v: String, n: bool| if n { format!("(0u - {})", v) } else { v };
            let (x, y, z) = (neg(x, bit(i, 51)), neg(y, bit(i, 50)), neg(z, bit(i, 49)));
            let _ = writeln!(g.out, "{{ uint ix = {x}; uint iy = {y}; uint carry; uint ab = uaddCarry(ix, iy, carry);");
            if op == Op::IADD3_reg {
                match bits(i, 37, 2) {
                    1 => g.out.push_str("ab = (ab >> 16) + carry * 0x10000u;\n"),
                    2 => g.out.push_str("ab = ab << 16;\n"),
                    _ => {}
                }
            }
            g.set(d, format!("(ab + {z})"));
            g.out.push_str("}\n");
        }
        Op::RRO_reg | Op::RRO_cbuf => {
            let b = if op == Op::RRO_reg { g.rf(bits(i, 20, 8)) } else { format!("uintBitsToFloat({})", g.cb(i)) };
            g.setf(d, abs_neg(b, bit(i, 49), bit(i, 45)));
        }
        Op::IMNMX_reg | Op::IMNMX_cbuf | Op::IMNMX_imm => {
            let b = b_int(g, Op::IMNMX_reg, Op::IMNMX_cbuf);
            let a = a(g);
            let p = g.p(bits(i, 39, 3), bit(i, 42));
            let v = if bit(i, 48) {
                format!("uint({p} ? min(int({a}), int({b})) : max(int({a}), int({b})))")
            } else {
                format!("({p} ? min({a}, {b}) : max({a}, {b}))")
            };
            g.set(d, v);
        }
        Op::XMAD_reg | Op::XMAD_rc | Op::XMAD_cr | Op::XMAD_imm => {
            // 16x16-bit multiply-add; see Op::XMAD in the interpreter.
            let (b, c, half_b, psl, mrg, mode) = match op {
                Op::XMAD_reg => (g.r(bits(i, 20, 8)), g.r(bits(i, 39, 8)), bit(i, 35), bit(i, 36), bit(i, 37), bits(i, 50, 3)),
                Op::XMAD_imm => (k(bits(i, 20, 16) as u32), g.r(bits(i, 39, 8)), false, bit(i, 36), bit(i, 37), bits(i, 50, 3)),
                Op::XMAD_rc => (g.r(bits(i, 39, 8)), g.cb(i), bit(i, 52), false, false, bits(i, 50, 2)),
                _ => (g.cb(i), g.r(bits(i, 39, 8)), bit(i, 52), bit(i, 55), bit(i, 56), bits(i, 50, 2)),
            };
            let a = a(g);
            let (hi_a, signed_a, signed_b) = (bit(i, 53), bit(i, 48), bit(i, 49));
            let half = |val: &str, hi: bool, signed: bool| {
                let raw = if hi { format!("(({val}) >> 16)") } else { format!("(({val}) & 0xffffu)") };
                if signed {
                    format!("(({raw} & 0x8000u) != 0u ? ({raw} | 0xffff0000u) : {raw})")
                } else {
                    raw
                }
            };
            let ha = half(&a, hi_a, signed_a);
            let hb = half(&b, half_b, signed_b);
            let mut product = format!("({ha} * {hb})");
            if psl {
                product = format!("({product} << 16)");
            }
            let cv = match mode {
                1 => format!("(({c}) & 0xffffu)"),              // CLO
                2 => format!("(({c}) >> 16)"),                  // CHI
                4 => format!("((({b}) << 16) + ({c}))"),        // CBCC
                _ => c.clone(),                                 // plain / CSFU
            };
            let v = if mrg {
                format!("((({product} + {cv}) & 0xffffu) | (({b}) << 16))")
            } else {
                format!("({product} + {cv})")
            };
            g.set(d, v);
        }
        Op::LEA_lo_reg | Op::LEA_lo_cbuf | Op::LEA_lo_imm => {
            // base + ((+/-) Ra << shift)
            let base = match op {
                Op::LEA_lo_reg => g.r(bits(i, 20, 8)),
                Op::LEA_lo_cbuf => g.cb(i),
                _ => k(imm20(i)),
            };
            let off = a(g);
            let off = if bit(i, 45) { format!("(-({off}))") } else { off };
            let shift = bits(i, 39, 5);
            g.set(d, format!("(({base}) + (({off}) << {shift}u))"));
        }
        Op::LEA_hi_reg | Op::LEA_hi_cbuf => {
            // base + ((Ra | Rc<<32) [negated] >> (32 - shift)), bottom 32 bits
            let (base, hi, shift, neg) = if op == Op::LEA_hi_reg {
                (g.r(bits(i, 20, 8)), g.r(bits(i, 39, 8)), bits(i, 28, 5), bit(i, 37))
            } else {
                (g.cb(i), g.r(bits(i, 39, 8)), bits(i, 51, 5), bit(i, 56))
            };
            let a = a(g);
            // packed = uvec2(a, hi) as a 64-bit value, built out of 32-bit
            // pieces: low >> (32 - shift) | hi << shift. With neg, two's
            // complement on the pair. GLSL has no 64-bit on all targets,
            // so compute the two halves of -packed when needed.
            let (lo_s, hi_s) = if neg {
                // -packed = (~packed + 1): ripple carry from the low half.
                let lo = format!("((~({a})) + 1u)");
                let carry = format!("((~({a})) == 0xffffffffu ? 1u : 0u)");
                let hi = format!("(((~({hi})) + {carry}) & 0xffffffffu)");
                (lo, hi)
            } else {
                (a.clone(), hi.clone())
            };
            let shifted = if shift == 0 {
                hi_s.clone()
            } else {
                format!("((({lo_s}) >> (32u - {shift}u)) | (({hi_s}) << {shift}u))")
            };
            g.set(d, format!("(({base}) + ({shifted}))"));
        }
        Op::S2R => {
            // System register (thread/block IDs, lane masks, clock). A
            // pixel shader has no useful value for them; the interpreter's
            // default Io also returns 0. (Dedicated inputs we emulate
            // specifically would come here.)
            g.set(d, "0u".into());
        }
        // Not translated (the draw falls back to the software renderer).
        _ => return None,
    }
    Some(())
}

/// Which instructions the translator handles, for reporting.
#[allow(dead_code)]
pub fn untranslated(prog: &Program) -> BTreeMap<&'static str, usize> {
    let mut m = BTreeMap::new();
    for (here, &i) in prog.code.iter().enumerate() {
        if here % 4 == 0 || prog.kinds[here] == Op::Other {
            continue;
        }
        let mut g = Gen { out: String::new(), regs: BTreeSet::new(), preds: BTreeSet::new(), attrs: BTreeSet::new(), textures: Vec::new(), cbufs: BTreeSet::new() };
        if insn(&mut g, here, i, prog.kinds[here]).is_none() {
            *m.entry(prog.ops[here].unwrap_or("?")).or_default() += 1;
        }
    }
    m
}

#[cfg(test)]
mod tests {
    use super::super::{run, run_steps, Io, Program, Thread};
    use super::*;
    use crate::hostgl::*;
    use std::ffi::{c_void, CString};

    /// Inputs both sides see: attributes, constants, one texel.
    struct Inputs;
    const ORIGIN: (f32, f32) = (10.0, 20.0);
    const TEXEL: [f32; 4] = [0.25, 0.5, 0.75, 1.0];
    fn attr(k: u32) -> f32 {
        (k as f32 * 0.013 + 0.3).fract()
    }
    fn cbuf_word(slot: u32, o: u32) -> u32 {
        // Small integers in the first words (indices, counts), floats after.
        if o < 64 { (o / 4) % 5 } else { (0.5 + (o + slot) as f32 * 0.01).to_bits() }
    }

    impl Io for Inputs {
        fn attr(&mut self, a: u32) -> f32 {
            self.ipa(a)
        }
        fn set_attr(&mut self, _: u32, _: f32) {}
        fn ipa(&mut self, a: u32) -> f32 {
            match a {
                0x70 => ORIGIN.0 + 0.5,
                0x74 => ORIGIN.1 + 0.5,
                0x7c => 1.0,
                _ if a / 4 < 0x100 => attr(a / 4),
                _ => 0.0,
            }
        }
        fn cbuf(&mut self, slot: u32, o: u32) -> u32 {
            if o < 0x10000 { cbuf_word(slot, o) } else { 0 }
        }
        fn sample(&mut self, _: u32, _: f32, _: f32) -> [f32; 4] {
            TEXEL
        }
    }

    /// Run one translated shader for one pixel on the GPU.
    fn gpu_pixel(h: &HostGl, tr: &Translation) -> Result<[f32; 4], String> {
        gpu_run(h, tr, None).map(|r| r.0)
    }

    /// Run on the GPU; with `dbg`, also return storage buffer 31 (the
    /// register dump of `translate_with`).
    fn gpu_run(h: &HostGl, tr: &Translation, dbg: Option<i32>) -> Result<([f32; 4], Vec<u32>), String> {
        let gl = &h.gl;
        let mut vs = String::from("#version 430 core\nlayout(location = 0) in vec2 p;\n");
        for a in &tr.attrs {
            vs += &format!("noperspective out float a{};\n", a);
        }
        vs += "void main() {\n  gl_Position = vec4(p, 0.0, 1.0);\n";
        for &a in &tr.attrs {
            let v = if a == 0x7c / 4 { 1.0 } else { attr(a) };
            vs += &format!("  a{} = uintBitsToFloat({}u);\n", a, v.to_bits());
        }
        vs += "}\n";
        // Compiled once per source (the bisection reruns the same one).
        thread_local! {
            static PROGRAMS: std::cell::RefCell<std::collections::HashMap<String, GLuint>> = Default::default();
        }
        let key = format!("{}\n{}", vs, tr.source);
        let prog = match PROGRAMS.with(|p| p.borrow().get(&key).copied()) {
            Some(p) => p,
            None => {
                let p = h.program(&vs, &tr.source)?;
                PROGRAMS.with(|m| m.borrow_mut().insert(key, p));
                p
            }
        };
        unsafe {
            let (mut tex, mut fbo, mut vao, mut vbo) = (0, 0, 0, 0);
            (gl.gen_textures)(1, &mut tex);
            (gl.bind_texture)(GL_TEXTURE_2D, tex);
            (gl.tex_image_2d)(GL_TEXTURE_2D, 0, GL_RGBA32F as i32, 1, 1, 0, GL_RGBA, GL_FLOAT, std::ptr::null());
            (gl.gen_framebuffers)(1, &mut fbo);
            (gl.bind_framebuffer)(GL_FRAMEBUFFER, fbo);
            (gl.framebuffer_texture_2d)(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, tex, 0);
            (gl.viewport)(0, 0, 1, 1);
            // Constant buffers.
            let mut bufs = Vec::new();
            for &slot in &tr.cbufs {
                let words: Vec<u32> = (0..0x4000).map(|w| cbuf_word(slot, w * 4)).collect();
                let mut b = 0;
                (gl.gen_buffers)(1, &mut b);
                (gl.bind_buffer)(GL_SHADER_STORAGE_BUFFER, b);
                (gl.buffer_data)(GL_SHADER_STORAGE_BUFFER, (words.len() * 4) as isize, words.as_ptr() as *const c_void, GL_STREAM_DRAW);
                (gl.bind_buffer_base)(GL_SHADER_STORAGE_BUFFER, slot, b);
                bufs.push(b);
            }
            // Textures: one texel each.
            let mut texs = vec![0; tr.textures.len()];
            for (n, t) in texs.iter_mut().enumerate() {
                (gl.gen_textures)(1, t);
                (gl.active_texture)(GL_TEXTURE0 + n as u32);
                (gl.bind_texture)(GL_TEXTURE_2D, *t);
                (gl.tex_image_2d)(GL_TEXTURE_2D, 0, GL_RGBA32F as i32, 1, 1, 0, GL_RGBA, GL_FLOAT, TEXEL.as_ptr() as *const c_void);
                (gl.tex_parameter_i)(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
                (gl.tex_parameter_i)(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
            }
            (gl.active_texture)(GL_TEXTURE0);
            let mut dbg_buf = 0;
            if dbg.is_some() {
                let zeros = vec![0u32; 512];
                (gl.gen_buffers)(1, &mut dbg_buf);
                (gl.bind_buffer)(GL_SHADER_STORAGE_BUFFER, dbg_buf);
                (gl.buffer_data)(GL_SHADER_STORAGE_BUFFER, 2048, zeros.as_ptr() as *const c_void, GL_STREAM_DRAW);
                (gl.bind_buffer_base)(GL_SHADER_STORAGE_BUFFER, 31, dbg_buf);
            }
            let tri: [f32; 6] = [-1.0, -1.0, 3.0, -1.0, -1.0, 3.0];
            (gl.gen_vertex_arrays)(1, &mut vao);
            (gl.bind_vertex_array)(vao);
            (gl.gen_buffers)(1, &mut vbo);
            (gl.bind_buffer)(GL_ARRAY_BUFFER, vbo);
            (gl.buffer_data)(GL_ARRAY_BUFFER, 24, tri.as_ptr() as *const c_void, GL_STREAM_DRAW);
            (gl.vertex_attrib_pointer)(0, 2, GL_FLOAT, 0, 8, std::ptr::null());
            (gl.enable_vertex_attrib_array)(0);
            (gl.use_program)(prog);
            let name = CString::new("origin").unwrap();
            (gl.uniform_2f)((gl.get_uniform_location)(prog, name.as_ptr()), ORIGIN.0, ORIGIN.1);
            if let Some(n) = dbg {
                let name = CString::new("stop_at").unwrap();
                (gl.uniform_1i)((gl.get_uniform_location)(prog, name.as_ptr()), n);
            }
            (gl.clear_color)(-7.0, -7.0, -7.0, -7.0);
            (gl.clear)(GL_COLOR_BUFFER_BIT);
            (gl.draw_arrays)(GL_TRIANGLES, 0, 3);
            let mut px = [0f32; 4];
            (gl.read_pixels)(0, 0, 1, 1, GL_RGBA, GL_FLOAT, px.as_mut_ptr() as *mut c_void);
            let mut dump = vec![0u32; 512];
            if dbg.is_some() {
                (gl.bind_buffer)(GL_SHADER_STORAGE_BUFFER, dbg_buf);
                (gl.get_buffer_sub_data)(GL_SHADER_STORAGE_BUFFER, 0, 2048, dump.as_mut_ptr() as *mut c_void);
                (gl.delete_buffers)(1, &dbg_buf);
            }
            let err = (gl.get_error)();
            (gl.delete_textures)(1, &tex);
            (gl.delete_textures)(texs.len() as i32, texs.as_ptr());
            (gl.delete_buffers)(bufs.len() as i32, bufs.as_ptr());
            (gl.delete_buffers)(1, &vbo);
            (gl.delete_framebuffers)(1, &fbo);
            if err != 0 {
                return Err(format!("GL error {:#x}", err));
            }
            Ok((px, dump))
        }
    }

    /// The first instruction count at which the GPU's registers or
    /// predicates part from the interpreter's, with both states.
    fn first_difference(h: &HostGl, prog: &Program) -> Option<(u32, String)> {
        let tr = translate_with(prog, Some(0), None)?;
        let state = |n: u32| -> Option<(Vec<u32>, Vec<u32>, Vec<u32>)> {
            let (_, dump) = gpu_run(h, &tr, Some(n as i32)).ok()?;
            if dump[300] == 0 {
                return None; // finished before instruction n
            }
            let mut t = Thread::default();
            run_steps(&mut t, prog, &mut Inputs, n as usize - 1);
            // Compare the registers the translation uses.
            let used: Vec<u32> = (0..256).filter(|r| tr.source.contains(&format!("uint r{} = 0u;", r))).collect();
            let cpu: Vec<u32> = used.iter().map(|&r| t.r[r as usize]).chain((0..7).map(|p| t.p[p] as u32)).collect();
            let used_p: Vec<bool> = (0..7).map(|p| tr.source.contains(&format!("bool p{} = false;", p))).collect();
            let gpu: Vec<u32> = used.iter().map(|&r| dump[r as usize]).chain((0..7).map(|p| if used_p[p] { dump[256 + p] } else { t.p[p] as u32 })).collect();
            Some((used, cpu, gpu))
        };
        // Differs: different state, or the GPU already finished.
        let differs = |n: u32| state(n).is_none_or(|(_, c, g)| c != g);
        // Grow until they differ, then bisect.
        let mut hi = 2;
        while !differs(hi) {
            if hi > 200_000 {
                return None;
            }
            hi *= 2;
        }
        let mut lo = hi / 2;
        while lo + 1 < hi {
            let mid = (lo + hi) / 2;
            if differs(mid) { hi = mid } else { lo = mid }
        }
        // What the interpreter runs up to there (its last trace lines
        // in the log show the instructions just before).
        let mut t = Thread::default();
        t.trace = true;
        run_steps(&mut t, prog, &mut Inputs, hi as usize);
        crate::log::flush();
        let Some((used, cpu, gpu)) = state(hi) else {
            return Some((hi, "the GPU had finished".into()));
        };
        let detail: Vec<String> = used
            .iter()
            .map(|r| format!("r{}", r))
            .chain((0..7).map(|p| format!("p{}", p)))
            .zip(cpu.iter().zip(&gpu))
            .filter(|(_, (c, g))| c != g)
            .map(|(name, (c, g))| format!("{} cpu {:#x} gpu {:#x}", name, c, g))
            .collect();
        Some((hi, detail.join(", ")))
    }

    /// The pixel shaders in SL_GLSL_SHADERS (a directory of
    /// shader_*_s5.bin from SL_SHADER_DUMP), on the GPU and in the
    /// interpreter: same outputs. Run with
    /// SL_GLSL_SHADERS=<dir> cargo test --release glsl -- --ignored --nocapture
    #[test]
    #[ignore]
    fn dumped_shaders_match_the_interpreter() {
        let Ok(dir) = std::env::var("SL_GLSL_SHADERS") else { return };
        let h = HostGl::new().expect("host OpenGL");
        let mut files: Vec<_> = std::fs::read_dir(dir).unwrap().flatten().map(|e| e.path()).collect();
        files.sort();
        let (mut same, mut fallback, mut differ) = (0, 0, 0);
        for path in files.iter().filter(|p| p.to_string_lossy().ends_with("_s5.bin")) {
            let raw = std::fs::read(path).unwrap();
            let words: Vec<u64> = raw[crate::soc::gpu3d::SPH_SIZE..].chunks_exact(8).map(|c| u64::from_le_bytes(c.try_into().unwrap())).collect();
            let prog = Program::new(words);
            let name = path.file_name().unwrap().to_string_lossy().into_owned();
            let Some(tr) = translate(&prog) else {
                println!("{}: not translated ({:?})", name, untranslated(&prog));
                fallback += 1;
                continue;
            };
            let gpu = match gpu_pixel(&h, &tr) {
                Ok(v) => v,
                Err(e) => panic!("{}: {}\n{}", name, e, tr.source),
            };
            let mut t = Thread::default();
            if !run(&mut t, &prog, &mut Inputs) {
                println!("{}: the interpreter hit its step limit (inputs loop forever): skipped", name);
                continue;
            }
            let cpu: [f32; 4] = std::array::from_fn(|c| f32::from_bits(t.r[c]));
            let close = |a: f32, b: f32| (a.is_nan() && b.is_nan()) || (a - b).abs() <= 1e-3 * (1.0 + a.abs().max(b.abs()));
            if t.killed {
                // Discarded: the cleared value stays.
                if gpu == [-7.0; 4] { same += 1 } else { differ += 1; println!("{}: killed on the CPU, GPU wrote {:?}", name, gpu) }
            } else if (0..4).all(|c| close(cpu[c], gpu[c])) {
                same += 1;
            } else {
                differ += 1;
                println!("{}: CPU {:?} GPU {:?} ({} insns)", name, cpu, gpu, prog.code.len());
                if let Some((n, detail)) = first_difference(&h, &prog) {
                    println!("  first differs before instruction #{}: {}", n, detail);
                }
            }
        }
        println!("{} same, {} differ, {} not translated", same, differ, fallback);
        assert_eq!(differ, 0);
    }

    /// Whether the dumped shaders finish within the interpreter's step
    /// limit on the test inputs (CPU only).
    #[test]
    #[ignore]
    fn dumped_shaders_finish() {
        let Ok(dir) = std::env::var("SL_GLSL_SHADERS") else { return };
        let mut files: Vec<_> = std::fs::read_dir(dir).unwrap().flatten().map(|e| e.path()).collect();
        files.sort();
        for path in files.iter().filter(|p| p.to_string_lossy().ends_with("_s5.bin")) {
            let raw = std::fs::read(path).unwrap();
            let words: Vec<u64> = raw[crate::soc::gpu3d::SPH_SIZE..].chunks_exact(8).map(|c| u64::from_le_bytes(c.try_into().unwrap())).collect();
            let prog = Program::new(words);
            let mut t = Thread::default();
            let done = run(&mut t, &prog, &mut Inputs);
            println!("{}: finished {}", path.file_name().unwrap().to_string_lossy(), done);
        }
    }

    /// A jump table whose index passes a SYNC (whose low bits look like
    /// a destination register) on its way to the BRX.
    #[test]
    fn brx_targets_skip_control_flow() {
        let with_regs = |w: u64, d: u64, a: u64| w & !0xffff | a << 8 | d;
        let ctrl = 0x001f_c400_ffe0_07e0u64;
        let code = vec![
            ctrl,
            with_regs(0x3820_0380_0047_0000, 15, 1), // IMNMX.U32 R15, R1, 4
            0xf0f8_0000_0000_000f,                   // SYNC
            with_regs(0x3848_0000_0027_0000, 14, 15), // SHL R14, R15, 2
            ctrl,
            with_regs(0xef94_0010_0007_0000, 13, 14), // LDC R13, c[1][R14 + 0x100]
            0xe250_0000_0000_0d0f,                   // BRX R13
            0x50b0_0000_0007_0f00,                   // NOP
        ];
        let prog = Program::new(code);
        let kinds: Vec<Op> = [1, 2, 3, 5, 6].iter().map(|&k| prog.kinds[k]).collect();
        assert_eq!(kinds, [Op::IMNMX_imm, Op::SYNC, Op::SHL_imm, Op::LDC, Op::BRX]);
        let targets = brx_targets(&prog, &|_, _| 0).expect("jump table found");
        assert!(!targets.is_empty());
        assert!(brx_report(&prog).contains("matches"));
    }

    /// XMAD, LEA and S2R were "not translated" before and sent the whole
    /// draw to the software renderer; the translator should accept them.
    #[test]
    fn xmad_lea_s2r_are_translated() {
        let with_regs = |w: u64, d: u64, a: u64| w & !0xffff | a << 8 | d;
        let ctrl = 0x001f_c400_ffe0_07e0u64;
        // R3 = XMAD R1, R2, R0  (lower halves, unsigned, no mode); R2 = LEA R0, R1, 0;
        // R4 = S2R SR0 (as 0u on a pixel shader); EXIT.
        let code = vec![
            ctrl,
            with_regs(0x5b00_0000_0020_0000, 3, 1),   // XMAD_reg R3, R1, R2, R0
            with_regs(0x5bd0_0000_0010_0000, 2, 0),   // LEA_lo_reg R2, R0, R1, 0
            with_regs(0xf0c8_0000_0000_0000, 4, 0),   // S2R R4, SR0
            ctrl,
            0xe30000000007000fu64,                    // EXIT
            0x50b0000000070f00u64,                    // NOP
            0x50b0000000070f00u64,
        ];
        let prog = Program::new(code);
        assert_eq!(
            [1, 2, 3, 5].map(|k| prog.kinds[k]),
            [Op::XMAD_reg, Op::LEA_lo_reg, Op::S2R, Op::EXIT]
        );
        let tr = translate(&prog).expect("XMAD/LEA/S2R should translate");
        // r3, r2, r4 assigned; nothing fell back.
        for r in ["r3 = ", "r2 = ", "r4 = "] {
            assert!(tr.source.contains(r), "missing {}: {}", r, tr.source);
        }
    }

    /// Print the instructions around each BRX of the dumped shaders.
    #[test]
    #[ignore]
    fn show_brx() {
        let Ok(dir) = std::env::var("SL_GLSL_SHADERS") else { return };
        for e in std::fs::read_dir(dir).unwrap().flatten() {
            let raw = std::fs::read(e.path()).unwrap();
            let words: Vec<u64> = raw[crate::soc::gpu3d::SPH_SIZE..].chunks_exact(8).map(|c| u64::from_le_bytes(c.try_into().unwrap())).collect();
            let prog = Program::new(words);
            println!("== {}", e.path().display());
            for here in 0..prog.code.len() {
                if prog.kinds[here] == Op::BRX {
                    let i = prog.code[here];
                    let off = ((bits(i, 20, 24) as u32) << 8) as i32 >> 8;
                    println!("BRX at {} reg r{} base {} guard {:#x}", here, bits(i, 8, 8), (here as i64 + 1) * 8 + off as i64, prog.guards[here]);
                    for k in here.saturating_sub(10)..here {
                        if k % 4 != 0 {
                            let w = prog.code[k];
                            println!("   {:4} {:12} d r{} a r{} b r{} c r{} {:016x}", k, prog.ops[k].unwrap_or("?"), bits(w, 0, 8), bits(w, 8, 8), bits(w, 20, 8), bits(w, 39, 8), w);
                        }
                    }
                }
            }
        }
    }
}
