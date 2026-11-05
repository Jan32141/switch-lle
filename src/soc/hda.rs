//! HD Audio controller (Tegra HDA, 0x70030000) with the SoC's HDMI/DP
//! codec, as far as the audio sysmodule's bring-up needs it:
//!   +0x0000 IPFS and +0x1000 PCI-style configuration: plain registers.
//!   +0x8000 the Intel HDA controller: GCTL reset, STATESTS, the CORB
//!     (commands) and RIRB (responses) rings in memory, and their
//!     interrupt (Tegra interrupt 81). Stream DMA is not modelled.
//!
//! Codec commands are answered at once: each CORB entry the host adds
//! (CORBWP) is executed and its response appended to the RIRB. The codec
//! at address 0 is NVIDIA's HDMI/DP codec: root node 0, audio function
//! group 1, an output converter 2 and a pin 3 (nothing plugged in).

use super::{Ctx, Mmio, RegFile};

pub const BASE: u64 = 0x7003_0000;
pub const END: u64 = 0x7004_0000;
/// Tegra interrupt number of the HDA controller.
pub const HDA_IRQ: usize = 81;

const CTRL: u32 = 0x8000;
// Controller registers (offsets from CTRL).
const GCAP: u32 = 0x00;
const GCTL: u32 = 0x08;
const WAKEEN: u32 = 0x0c; // WAKEEN (16) | STATESTS (16, write 1 to clear)
const INTCTL: u32 = 0x20;
const INTSTS: u32 = 0x24;
const CORBLBASE: u32 = 0x40;
const CORBUBASE: u32 = 0x44;
const CORBWP: u32 = 0x48; // CORBWP (16) | CORBRP (16)
const CORBCTL: u32 = 0x4c; // CORBCTL | CORBSTS | CORBSIZE
const RIRBLBASE: u32 = 0x50;
const RIRBUBASE: u32 = 0x54;
const RIRBWP: u32 = 0x58; // RIRBWP (16) | RINTCNT (16)
const RIRBCTL: u32 = 0x5c; // RIRBCTL | RIRBSTS | RIRBSIZE

const GCTL_CRST: u32 = 1;
const RP_RESET: u32 = 1 << 15;
const CORBCTL_RUN: u32 = 1 << 1;
const RIRBCTL_INT: u32 = 1 << 0;
const RIRBCTL_RUN: u32 = 1 << 1;
const RIRBSTS_INTFL: u32 = 1 << 8; // RIRBSTS bit 0, in the RIRBCTL word
const INTCTL_GIE: u32 = 1 << 31;
const INTCTL_CIE: u32 = 1 << 30;

/// Codecs present: the HDMI/DP codec at address 0.
const CODEC_MASK: u32 = 1;

pub struct Hda {
    regs: RegFile,
    /// Ring positions (entries).
    corb_rp: u32,
    rirb_wp: u32,
    /// Responses since the last RIRB interrupt.
    pending: u32,
    verbs_logged: u32,
}

impl Default for Hda {
    fn default() -> Self {
        let mut regs = RegFile::default();
        // 4 output, 4 input streams, 64-bit addressing; version 1.0.
        regs.set(CTRL + GCAP, 0x0100_4401);
        // CORB and RIRB support only 256 entries.
        regs.set(CTRL + CORBCTL, 0x0042_0000);
        regs.set(CTRL + RIRBCTL, 0x0042_0000);
        Hda { regs, corb_rp: 0, rirb_wp: 0, pending: 0, verbs_logged: 0 }
    }
}

impl Hda {
    fn get(&self, off: u32) -> u32 {
        self.regs.get(CTRL + off)
    }

    fn set(&mut self, off: u32, v: u32) {
        self.regs.set(CTRL + off, v);
    }

    fn ring_entries(sizereg: u32) -> u32 {
        match sizereg >> 16 & 3 {
            0 => 2,
            1 => 16,
            _ => 256,
        }
    }

    fn ring_base(&self, lo: u32, hi: u32) -> u64 {
        (self.get(hi) as u64) << 32 | (self.get(lo) & !0x7f) as u64
    }

    fn rirb_irq(&self) -> bool {
        self.get(RIRBCTL) & RIRBSTS_INTFL != 0
    }

    /// The controller's interrupt output.
    pub fn irq_line(&self) -> bool {
        let ctl = self.get(INTCTL);
        ctl & INTCTL_GIE != 0 && ctl & INTCTL_CIE != 0 && self.rirb_irq()
    }

    /// Execute the commands the host added to the CORB.
    fn run_corb(&mut self, ctx: &mut Ctx) {
        if self.get(CORBCTL) & CORBCTL_RUN == 0 || self.get(RIRBCTL) & RIRBCTL_RUN == 0 {
            return;
        }
        let corb_n = Self::ring_entries(self.get(CORBCTL));
        let rirb_n = Self::ring_entries(self.get(RIRBCTL));
        let wp = self.get(CORBWP) & 0xff;
        let corb = self.ring_base(CORBLBASE, CORBUBASE);
        let rirb = self.ring_base(RIRBLBASE, RIRBUBASE);
        while self.corb_rp % corb_n != wp % corb_n {
            self.corb_rp = (self.corb_rp + 1) % corb_n;
            let mut b = [0u8; 4];
            ctx.dma_read(corb + self.corb_rp as u64 * 4, &mut b);
            let cmd = u32::from_le_bytes(b);
            let (addr, resp) = (cmd >> 28, codec_response(cmd));
            if self.verbs_logged < 64 {
                self.verbs_logged += 1;
                crate::debug!("HDA: verb {:#010x} -> {:#x}", cmd, resp);
            }
            self.rirb_wp = (self.rirb_wp + 1) % rirb_n;
            let mut e = [0u8; 8];
            e[..4].copy_from_slice(&resp.to_le_bytes());
            e[4..].copy_from_slice(&addr.to_le_bytes());
            ctx.dma_write(rirb + self.rirb_wp as u64 * 8, &e);
            self.pending += 1;
        }
        let rp = self.get(CORBWP) & !(0xff << 16) | self.corb_rp << 16;
        self.set(CORBWP, rp);
        let wp = self.get(RIRBWP) & !0xff | self.rirb_wp;
        self.set(RIRBWP, wp);
        let rintcnt = (self.get(RIRBWP) >> 16 & 0xff).max(1);
        if self.pending > 0 && self.get(RIRBCTL) & RIRBCTL_INT != 0 && self.pending >= rintcnt.min(self.pending) {
            self.pending = 0;
            let v = self.get(RIRBCTL) | RIRBSTS_INTFL;
            self.set(RIRBCTL, v);
        }
    }

    fn ctrl_write(&mut self, off: u32, val: u32, ctx: &mut Ctx) {
        match off {
            GCTL => {
                let was = self.get(GCTL);
                self.set(GCTL, val);
                if val & GCTL_CRST != 0 && was & GCTL_CRST == 0 {
                    // Codecs leave reset and report in.
                    let v = self.get(WAKEEN) | CODEC_MASK << 16;
                    self.set(WAKEEN, v);
                }
            }
            WAKEEN => {
                // STATESTS is write-1-to-clear.
                let sts = self.get(WAKEEN) >> 16 & !(val >> 16);
                self.set(WAKEEN, val & 0xffff | sts << 16);
            }
            INTSTS => {
                // Acknowledging the controller interrupt clears the RIRB's.
                if val & 3 << 30 != 0 {
                    let v = self.get(RIRBCTL) & !RIRBSTS_INTFL;
                    self.set(RIRBCTL, v);
                }
            }
            CORBWP => {
                if val & RP_RESET << 16 != 0 {
                    self.corb_rp = 0;
                }
                self.set(CORBWP, val & 0xff | (val & RP_RESET << 16) | self.corb_rp << 16);
                self.run_corb(ctx);
            }
            RIRBWP => {
                if val & RP_RESET != 0 {
                    self.rirb_wp = 0;
                }
                self.set(RIRBWP, val & 0xffff_0000 | self.rirb_wp);
            }
            CORBCTL => {
                let keep = self.get(CORBCTL) & 0x00ff_0000 & !0x0003_0000;
                self.set(CORBCTL, keep | val & 0x0003_00ff);
                self.run_corb(ctx);
            }
            RIRBCTL => {
                // RIRBSTS (bits 15:8) is write-1-to-clear.
                let sts = self.get(RIRBCTL) & 0xff00 & !(val & 0xff00);
                let keep = self.get(RIRBCTL) & 0x00ff_0000 & !0x0003_0000;
                self.set(RIRBCTL, keep | val & 0x0003_00ff | sts);
                self.run_corb(ctx);
            }
            _ => self.set(off, val),
        }
    }

    fn ctrl_read(&self, off: u32) -> u32 {
        match off {
            INTSTS => {
                let cis = self.rirb_irq();
                (cis as u32) << 30 | (cis as u32) << 31
            }
            _ => self.get(off),
        }
    }
}

impl Mmio for Hda {
    fn read(&mut self, off: u32, _ctx: &mut Ctx) -> u32 {
        self.peek(off)
    }

    fn write(&mut self, off: u32, val: u32, ctx: &mut Ctx) {
        if off >= CTRL {
            self.ctrl_write(off - CTRL, val, ctx);
        } else {
            self.regs.set(off, val);
        }
    }

    fn peek(&self, off: u32) -> u32 {
        if off >= CTRL {
            self.ctrl_read(off - CTRL)
        } else {
            self.regs.get(off)
        }
    }
}

// The HDMI/DP codec.
const VENDOR_ID: u32 = 0x10de_0029; // NVIDIA Tegra210 HDMI/DP
const NID_AFG: u32 = 1;
const NID_CONVERTER: u32 = 2;
const NID_PIN: u32 = 3;

/// The codec's answer to command `cmd` (unknown commands answer 0).
fn codec_response(cmd: u32) -> u32 {
    if cmd >> 28 != 0 {
        return 0;
    }
    let nid = cmd >> 20 & 0x7f;
    let verb = cmd >> 8 & 0xfff;
    let payload = cmd & 0xff;
    match verb {
        // GET_PARAMETER
        0xf00 => parameter(nid, payload),
        // GET_CONNECTION_LIST_ENTRY: the pin's only source is the converter.
        0xf02 if nid == NID_PIN => NID_CONVERTER,
        // GET_POWER_STATE: D0, D0 requested.
        0xf05 => 0,
        // GET_PIN_SENSE: nothing plugged in.
        0xf09 => 0,
        // GET_CONFIG_DEFAULT: an HDMI jack.
        0xf1c if nid == NID_PIN => 0x1856_0010,
        // GET_SUBSYSTEM_ID
        0xf20 if nid == NID_AFG => 0x10de_0000,
        _ => 0,
    }
}

fn parameter(nid: u32, param: u32) -> u32 {
    match (nid, param) {
        (0, 0x00) => VENDOR_ID,
        (0, 0x02) => 0x0010_0100,               // revision
        (0, 0x04) => NID_AFG << 16 | 1,         // one function group
        (NID_AFG, 0x04) => NID_CONVERTER << 16 | 2, // converter and pin
        (NID_AFG, 0x05) => 1,                   // audio function group
        (NID_AFG, 0x08) => 0,
        (NID_AFG | NID_CONVERTER, 0x0a) => 0x000e_01e0, // 16/20/24-bit, 32-192 kHz
        (NID_AFG | NID_CONVERTER, 0x0b) => 1,   // PCM
        (NID_AFG, 0x0f) => 0x0000_0009,         // D0, D3
        (NID_CONVERTER, 0x09) => 0x0000_0211,   // output, digital, format override, stereo
        (NID_PIN, 0x09) => 0x0040_0381,         // pin, digital, connection list, unsolicited, stereo
        (NID_PIN, 0x0c) => 0x0000_0094,         // HDMI, output, presence detect
        (NID_PIN, 0x0e) => 1,                   // one connection
        _ => 0,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::soc::{Clock, PhysMem, Ram, Signals, SparseRam};

    #[test]
    fn answers_codec_commands_through_the_rings() {
        let mut mem = PhysMem {
            irom: Ram::new(0x100),
            iram: Ram::new(0x100),
            dram: SparseRam::new(0x1000_0000),
            tzram: Ram::new(0x100),
            irom_enabled: false,
            code_pages: Default::default(),
            code_pages_a64: Default::default(),
            pt_pages: Default::default(),
            code_pages_a9: Default::default(),
            gpu_pages: Default::default(),
            gmmu_cache: Default::default(),
        };
        let clock = Clock { ticks: 0, ticks_per_us: 1 };
        let mut sig = Signals::default();
        let mut ctx = Ctx { mem: &mut mem, clock: &clock, sig: &mut sig, cpu: 0, iommu: None };
        let mut h = Hda::default();
        let w = |h: &mut Hda, ctx: &mut Ctx, off: u32, v: u32| h.write(CTRL + off, v, ctx);
        w(&mut h, &mut ctx, GCTL, 1);
        assert_eq!(h.peek(CTRL + WAKEEN) >> 16, CODEC_MASK);
        let (corb, rirb) = (0x8000_1000u64, 0x8000_2000u64);
        w(&mut h, &mut ctx, CORBLBASE, corb as u32);
        w(&mut h, &mut ctx, RIRBLBASE, rirb as u32);
        w(&mut h, &mut ctx, RIRBWP, 1 << 16); // RINTCNT 1
        w(&mut h, &mut ctx, CORBCTL, 0x0002_0002);
        w(&mut h, &mut ctx, RIRBCTL, 0x0002_0003);
        w(&mut h, &mut ctx, INTCTL, INTCTL_GIE | INTCTL_CIE);
        // GET_PARAMETER(VENDOR_ID) on the root node, in CORB entry 1.
        assert!(ctx.mem.write_bytes(corb + 4, &0x000f_0000u32.to_le_bytes()));
        w(&mut h, &mut ctx, CORBWP, 1);
        assert_eq!(h.peek(CTRL + CORBWP) >> 16 & 0xff, 1);
        assert_eq!(h.peek(CTRL + RIRBWP) & 0xff, 1);
        let mut e = [0u8; 8];
        ctx.mem.read_bytes(rirb + 8, &mut e);
        assert_eq!(u32::from_le_bytes(e[..4].try_into().unwrap()), VENDOR_ID);
        assert!(h.irq_line());
        assert_eq!(h.peek(CTRL + INTSTS) >> 30, 3);
        // Acknowledge (RIRBSTS.RINTFL is write-1-to-clear).
        w(&mut h, &mut ctx, RIRBCTL, 0x0002_0103);
        assert!(!h.irq_line());
    }
}
