//! System register file (MRS / MSR).

use super::*;

/// Pack an (op0, op1, CRn, CRm, op2) system register encoding the same way
/// it appears in bits 20:5 of MRS/MSR.
pub const fn sr(op0: u32, op1: u32, crn: u32, crm: u32, op2: u32) -> u32 {
    (op0 << 14) | (op1 << 11) | (crn << 7) | (crm << 3) | op2
}

pub const MIDR_EL1: u32 = sr(3, 0, 0, 0, 0);
pub const MPIDR_EL1: u32 = sr(3, 0, 0, 0, 5);
pub const REVIDR_EL1: u32 = sr(3, 0, 0, 0, 6);
pub const ID_AA64PFR0_EL1: u32 = sr(3, 0, 0, 4, 0);
pub const ID_AA64DFR0_EL1: u32 = sr(3, 0, 0, 5, 0);
pub const ID_AA64ISAR0_EL1: u32 = sr(3, 0, 0, 6, 0);
pub const ID_AA64MMFR0_EL1: u32 = sr(3, 0, 0, 7, 0);
pub const CCSIDR_EL1: u32 = sr(3, 1, 0, 0, 0);
pub const CLIDR_EL1: u32 = sr(3, 1, 0, 0, 1);
pub const CSSELR_EL1: u32 = sr(3, 2, 0, 0, 0);
pub const CTR_EL0: u32 = sr(3, 3, 0, 0, 1);
pub const DCZID_EL0: u32 = sr(3, 3, 0, 0, 7);
pub const VPIDR_EL2: u32 = sr(3, 4, 0, 0, 0);
pub const VMPIDR_EL2: u32 = sr(3, 4, 0, 0, 5);

pub const SCTLR_EL1: u32 = sr(3, 0, 1, 0, 0);
pub const CPACR_EL1: u32 = sr(3, 0, 1, 0, 2);
pub const SCTLR_EL2: u32 = sr(3, 4, 1, 0, 0);
pub const HCR_EL2: u32 = sr(3, 4, 1, 1, 0);
pub const CPTR_EL2: u32 = sr(3, 4, 1, 1, 2);
pub const SCTLR_EL3: u32 = sr(3, 6, 1, 0, 0);
pub const SCR_EL3: u32 = sr(3, 6, 1, 1, 0);
pub const CPTR_EL3: u32 = sr(3, 6, 1, 1, 2);

pub const TTBR0_EL1: u32 = sr(3, 0, 2, 0, 0);
pub const TTBR1_EL1: u32 = sr(3, 0, 2, 0, 1);
pub const TCR_EL1: u32 = sr(3, 0, 2, 0, 2);
pub const TTBR0_EL2: u32 = sr(3, 4, 2, 0, 0);
pub const TCR_EL2: u32 = sr(3, 4, 2, 0, 2);
pub const TTBR0_EL3: u32 = sr(3, 6, 2, 0, 0);
pub const TCR_EL3: u32 = sr(3, 6, 2, 0, 2);

pub const SPSR_EL1: u32 = sr(3, 0, 4, 0, 0);
pub const ELR_EL1: u32 = sr(3, 0, 4, 0, 1);
pub const SP_EL0: u32 = sr(3, 0, 4, 1, 0);
pub const SPSEL: u32 = sr(3, 0, 4, 2, 0);
pub const CURRENT_EL: u32 = sr(3, 0, 4, 2, 2);
pub const NZCV: u32 = sr(3, 3, 4, 2, 0);
pub const DAIF: u32 = sr(3, 3, 4, 2, 1);
pub const FPCR: u32 = sr(3, 3, 4, 4, 0);
pub const FPSR: u32 = sr(3, 3, 4, 4, 1);
pub const SPSR_EL2: u32 = sr(3, 4, 4, 0, 0);
pub const ELR_EL2: u32 = sr(3, 4, 4, 0, 1);
pub const SP_EL1: u32 = sr(3, 4, 4, 1, 0);
pub const SPSR_EL3: u32 = sr(3, 6, 4, 0, 0);
pub const ELR_EL3: u32 = sr(3, 6, 4, 0, 1);
pub const SP_EL2: u32 = sr(3, 6, 4, 1, 0);

pub const ESR_EL1: u32 = sr(3, 0, 5, 2, 0);
pub const ESR_EL2: u32 = sr(3, 4, 5, 2, 0);
pub const ESR_EL3: u32 = sr(3, 6, 5, 2, 0);
pub const FAR_EL1: u32 = sr(3, 0, 6, 0, 0);
pub const FAR_EL2: u32 = sr(3, 4, 6, 0, 0);
pub const FAR_EL3: u32 = sr(3, 6, 6, 0, 0);
pub const PAR_EL1: u32 = sr(3, 0, 7, 4, 0);

pub const MAIR_EL1: u32 = sr(3, 0, 10, 2, 0);
pub const MAIR_EL2: u32 = sr(3, 4, 10, 2, 0);
pub const MAIR_EL3: u32 = sr(3, 6, 10, 2, 0);

pub const VBAR_EL1: u32 = sr(3, 0, 12, 0, 0);
pub const ISR_EL1: u32 = sr(3, 0, 12, 1, 0);
pub const VBAR_EL2: u32 = sr(3, 4, 12, 0, 0);
pub const VBAR_EL3: u32 = sr(3, 6, 12, 0, 0);
pub const RVBAR_EL3: u32 = sr(3, 6, 12, 0, 1);

pub const TPIDR_EL1: u32 = sr(3, 0, 13, 0, 4);
pub const TPIDR_EL0: u32 = sr(3, 3, 13, 0, 2);
pub const TPIDRRO_EL0: u32 = sr(3, 3, 13, 0, 3);
pub const TPIDR_EL2: u32 = sr(3, 4, 13, 0, 2);
pub const TPIDR_EL3: u32 = sr(3, 6, 13, 0, 2);

pub const CNTKCTL_EL1: u32 = sr(3, 0, 14, 1, 0);
pub const CNTFRQ_EL0: u32 = sr(3, 3, 14, 0, 0);
pub const CNTPCT_EL0: u32 = sr(3, 3, 14, 0, 1);
pub const CNTVCT_EL0: u32 = sr(3, 3, 14, 0, 2);
pub const CNTP_TVAL_EL0: u32 = sr(3, 3, 14, 2, 0);
pub const CNTP_CTL_EL0: u32 = sr(3, 3, 14, 2, 1);
pub const CNTP_CVAL_EL0: u32 = sr(3, 3, 14, 2, 2);
pub const CNTV_TVAL_EL0: u32 = sr(3, 3, 14, 3, 0);
pub const CNTV_CTL_EL0: u32 = sr(3, 3, 14, 3, 1);
pub const CNTV_CVAL_EL0: u32 = sr(3, 3, 14, 3, 2);
pub const CNTVOFF_EL2: u32 = sr(3, 4, 14, 0, 3);
pub const CNTHCTL_EL2: u32 = sr(3, 4, 14, 1, 0);
pub const CNTHP_TVAL_EL2: u32 = sr(3, 4, 14, 2, 0);
pub const CNTHP_CTL_EL2: u32 = sr(3, 4, 14, 2, 1);
pub const CNTHP_CVAL_EL2: u32 = sr(3, 4, 14, 2, 2);
pub const CNTPS_TVAL_EL1: u32 = sr(3, 7, 14, 2, 0);
pub const CNTPS_CTL_EL1: u32 = sr(3, 7, 14, 2, 1);
pub const CNTPS_CVAL_EL1: u32 = sr(3, 7, 14, 2, 2);

pub const L2CTLR_EL1: u32 = sr(3, 1, 11, 0, 2);

/// Cortex-A57 r1p1
pub const MIDR_VALUE: u64 = 0x411f_d071;

impl Core {
    fn tval_read(count: u64, cval: u64) -> u64 {
        (cval.wrapping_sub(count) as u32 as i32) as i64 as u64
    }

    fn tval_write(count: u64, v: u64) -> u64 {
        count.wrapping_add(v as u32 as i32 as i64 as u64)
    }

    /// Minimum EL that may access a register with this op1 (no fine traps).
    fn sysreg_min_el(key: u32) -> u8 {
        let op0 = key >> 14;
        let op1 = (key >> 11) & 7;
        if op0 == 2 {
            return 1; // debug
        }
        match op1 {
            3 => 0,
            4 | 5 => 2,
            6 => 3,
            _ => 1,
        }
    }

    pub fn read_sysreg(&mut self, bus: &Bus, key: u32) -> Result<u64, Abort> {
        if self.el < Self::sysreg_min_el(key) {
            // EL0 may read some EL1-encoded counters only through *_EL0 names.
            return Err(self.undefined());
        }
        // Only the counter registers need the time (a division).
        let count = || bus.clock.cntpct();
        Ok(match key {
            MIDR_EL1 => MIDR_VALUE,
            MPIDR_EL1 => 0x8000_0000 | self.id as u64,
            REVIDR_EL1 => 0,
            VPIDR_EL2 => self.sysreg_store.get(&key).copied().unwrap_or(MIDR_VALUE),
            VMPIDR_EL2 => self.sysreg_store.get(&key).copied().unwrap_or(0x8000_0000 | self.id as u64),
            ID_AA64PFR0_EL1 => 0x0000_0000_0000_2222,
            ID_AA64DFR0_EL1 => 0x1030_5106,
            ID_AA64ISAR0_EL1 => 0x0001_1120,
            ID_AA64MMFR0_EL1 => 0x0000_0000_0000_1124,
            CLIDR_EL1 => 0x0a20_0023,
            CCSIDR_EL1 => match self.sysreg_store.get(&CSSELR_EL1).copied().unwrap_or(0) {
                0 => 0x701f_e00a, // L1D 32K 2-way
                1 => 0x201f_e012, // L1I 48K 3-way
                2 => 0x707f_e07a, // L2 2M 16-way
                _ => 0,
            },
            CTR_EL0 => 0x8444_c004,
            // 64-byte blocks; DZP (prohibited) at EL0 while SCTLR_EL1.DZE is clear.
            DCZID_EL0 => {
                4 | if self.el == 0 && self.sctlr[1] & (1 << 14) == 0 && !crate::legacy!("DCZID") { 0x10 } else { 0 }
            }
            SCTLR_EL1 => self.sctlr[1],
            SCTLR_EL2 => self.sctlr[2],
            SCTLR_EL3 => self.sctlr[3],
            CPACR_EL1 => self.cpacr_el1,
            HCR_EL2 => self.hcr_el2,
            CPTR_EL2 => self.cptr_el2,
            SCR_EL3 => self.scr_el3,
            CPTR_EL3 => self.cptr_el3,
            TTBR0_EL1 => self.ttbr0[1],
            TTBR1_EL1 => self.ttbr1_el1,
            TCR_EL1 => self.tcr[1],
            TTBR0_EL2 => self.ttbr0[2],
            TCR_EL2 => self.tcr[2],
            TTBR0_EL3 => self.ttbr0[3],
            TCR_EL3 => self.tcr[3],
            SPSR_EL1 => self.spsr[1],
            ELR_EL1 => self.elr[1],
            SP_EL0 => {
                if self.el == 0 || !self.spsel {
                    return Err(self.undefined());
                }
                self.sp_el[0]
            }
            SPSEL => self.spsel as u64,
            CURRENT_EL => (self.el as u64) << 2,
            NZCV => self.nzcv(),
            DAIF => self.daif as u64,
            FPCR => self.fpcr as u64,
            FPSR => self.fpsr as u64,
            SPSR_EL2 => self.spsr[2],
            ELR_EL2 => self.elr[2],
            SP_EL1 => self.sp_el[1],
            SPSR_EL3 => self.spsr[3],
            ELR_EL3 => self.elr[3],
            SP_EL2 => self.sp_el[2],
            ESR_EL1 => self.esr[1],
            ESR_EL2 => self.esr[2],
            ESR_EL3 => self.esr[3],
            FAR_EL1 => self.far[1],
            FAR_EL2 => self.far[2],
            FAR_EL3 => self.far[3],
            PAR_EL1 => self.par_el1,
            MAIR_EL1 => self.mair[1],
            MAIR_EL2 => self.mair[2],
            MAIR_EL3 => self.mair[3],
            VBAR_EL1 => self.vbar[1],
            VBAR_EL2 => self.vbar[2],
            VBAR_EL3 => self.vbar[3],
            RVBAR_EL3 => 0,
            ISR_EL1 => ((self.irq_line as u64) << 7) | ((self.fiq_line as u64) << 6),
            TPIDR_EL0 => self.tpidr[0],
            TPIDR_EL1 => self.tpidr[1],
            TPIDR_EL2 => self.tpidr[2],
            TPIDR_EL3 => self.tpidr[3],
            TPIDRRO_EL0 => self.tpidrro_el0,
            CNTFRQ_EL0 => self.cntfrq,
            CNTPCT_EL0 => count(),
            CNTVCT_EL0 => count().wrapping_sub(self.cntvoff_el2),
            CNTKCTL_EL1 => self.cntkctl_el1,
            CNTHCTL_EL2 => self.cnthctl_el2,
            CNTVOFF_EL2 => self.cntvoff_el2,
            CNTP_CTL_EL0 => self.cntp.ctl | ((self.cntp.istatus(count()) as u64) << 2),
            CNTP_CVAL_EL0 => self.cntp.cval,
            CNTP_TVAL_EL0 => Self::tval_read(count(), self.cntp.cval),
            CNTV_CTL_EL0 => {
                let vc = count().wrapping_sub(self.cntvoff_el2);
                self.cntv.ctl | ((self.cntv.istatus(vc) as u64) << 2)
            }
            CNTV_CVAL_EL0 => self.cntv.cval,
            CNTV_TVAL_EL0 => Self::tval_read(count().wrapping_sub(self.cntvoff_el2), self.cntv.cval),
            CNTHP_CTL_EL2 => self.cnthp.ctl | ((self.cnthp.istatus(count()) as u64) << 2),
            CNTHP_CVAL_EL2 => self.cnthp.cval,
            CNTHP_TVAL_EL2 => Self::tval_read(count(), self.cnthp.cval),
            CNTPS_CTL_EL1 => self.cntps.ctl | ((self.cntps.istatus(count()) as u64) << 2),
            CNTPS_CVAL_EL1 => self.cntps.cval,
            CNTPS_TVAL_EL1 => Self::tval_read(count(), self.cntps.cval),
            L2CTLR_EL1 => self.sysreg_store.get(&key).copied().unwrap_or(0x0300_0000),
            _ => {
                self.report_sysreg(key, "read");
                self.sysreg_store.get(&key).copied().unwrap_or(0)
            }
        })
    }

    pub fn write_sysreg(&mut self, bus: &mut Bus, key: u32, v: u64) -> Exec {
        if self.el < Self::sysreg_min_el(key) {
            return Err(self.undefined());
        }
        let count = || bus.clock.cntpct();
        match key {
            SCTLR_EL1 => {
                self.sctlr[1] = v;
                self.tlb.flush();
            }
            SCTLR_EL2 => {
                self.sctlr[2] = v;
                self.tlb.flush();
            }
            SCTLR_EL3 => {
                self.sctlr[3] = v;
                self.tlb.flush();
            }
            CPACR_EL1 => self.cpacr_el1 = v,
            HCR_EL2 => {
                self.hcr_el2 = v;
                self.tlb.flush();
            }
            CPTR_EL2 => self.cptr_el2 = v,
            SCR_EL3 => {
                self.scr_el3 = v;
                self.tlb.flush();
            }
            CPTR_EL3 => self.cptr_el3 = v,
            TTBR0_EL1 => {
                // Entries are ASID-tagged: only a new table under the same
                // ASID needs a flush.
                let old = self.ttbr0[1];
                self.ttbr0[1] = v;
                if old >> 48 == v >> 48 && old != v {
                    self.tlb.flush();
                }
            }
            TTBR1_EL1 => {
                self.ttbr1_el1 = v;
                self.tlb.flush();
            }
            TCR_EL1 => {
                self.tcr[1] = v;
                self.tlb.flush();
            }
            TTBR0_EL2 => {
                self.ttbr0[2] = v;
                self.tlb.flush();
            }
            TCR_EL2 => {
                self.tcr[2] = v;
                self.tlb.flush();
            }
            TTBR0_EL3 => {
                self.ttbr0[3] = v;
                self.tlb.flush();
            }
            TCR_EL3 => {
                self.tcr[3] = v;
                self.tlb.flush();
            }
            SPSR_EL1 => self.spsr[1] = v,
            ELR_EL1 => self.elr[1] = v,
            SP_EL0 => {
                if !self.spsel {
                    return Err(self.undefined());
                }
                self.sp_el[0] = v
            }
            SPSEL => self.spsel = v & 1 != 0,
            NZCV => self.set_nzcv(v),
            DAIF => self.daif = (v as u32) & (0xf << 6),
            FPCR => self.fpcr = v as u32,
            FPSR => self.fpsr = v as u32,
            SPSR_EL2 => self.spsr[2] = v,
            ELR_EL2 => self.elr[2] = v,
            SP_EL1 => self.sp_el[1] = v,
            SPSR_EL3 => self.spsr[3] = v,
            ELR_EL3 => self.elr[3] = v,
            SP_EL2 => self.sp_el[2] = v,
            ESR_EL1 => self.esr[1] = v,
            ESR_EL2 => self.esr[2] = v,
            ESR_EL3 => self.esr[3] = v,
            FAR_EL1 => self.far[1] = v,
            FAR_EL2 => self.far[2] = v,
            FAR_EL3 => self.far[3] = v,
            PAR_EL1 => self.par_el1 = v,
            MAIR_EL1 => self.mair[1] = v,
            MAIR_EL2 => self.mair[2] = v,
            MAIR_EL3 => self.mair[3] = v,
            VBAR_EL1 => self.vbar[1] = v,
            VBAR_EL2 => self.vbar[2] = v,
            VBAR_EL3 => self.vbar[3] = v,
            TPIDR_EL0 => self.tpidr[0] = v,
            TPIDR_EL1 => self.tpidr[1] = v,
            TPIDR_EL2 => self.tpidr[2] = v,
            TPIDR_EL3 => self.tpidr[3] = v,
            TPIDRRO_EL0 => {
                if self.el == 0 {
                    return Err(self.undefined());
                }
                self.tpidrro_el0 = v
            }
            CNTFRQ_EL0 => {
                if self.el < 3 && self.el != 0 {
                    // only writable at the highest EL
                }
                self.cntfrq = v
            }
            CNTKCTL_EL1 => self.cntkctl_el1 = v,
            CNTHCTL_EL2 => self.cnthctl_el2 = v,
            CNTVOFF_EL2 => self.cntvoff_el2 = v,
            CNTP_CTL_EL0 => self.cntp.ctl = v & 3,
            CNTP_CVAL_EL0 => self.cntp.cval = v,
            CNTP_TVAL_EL0 => self.cntp.cval = Self::tval_write(count(), v),
            CNTV_CTL_EL0 => self.cntv.ctl = v & 3,
            CNTV_CVAL_EL0 => self.cntv.cval = v,
            CNTV_TVAL_EL0 => self.cntv.cval = Self::tval_write(count().wrapping_sub(self.cntvoff_el2), v),
            CNTHP_CTL_EL2 => self.cnthp.ctl = v & 3,
            CNTHP_CVAL_EL2 => self.cnthp.cval = v,
            CNTHP_TVAL_EL2 => self.cnthp.cval = Self::tval_write(count(), v),
            CNTPS_CTL_EL1 => self.cntps.ctl = v & 3,
            CNTPS_CVAL_EL1 => self.cntps.cval = v,
            CNTPS_TVAL_EL1 => self.cntps.cval = Self::tval_write(count(), v),
            MIDR_EL1 | MPIDR_EL1 | CTR_EL0 | DCZID_EL0 | CURRENT_EL | ISR_EL1 | CNTPCT_EL0 | CNTVCT_EL0 | CLIDR_EL1
            | CCSIDR_EL1 | ID_AA64PFR0_EL1 | ID_AA64ISAR0_EL1 | ID_AA64MMFR0_EL1 => {
                return Err(self.undefined());
            }
            _ => {
                self.report_sysreg(key, "write");
                self.sysreg_store.insert(key, v);
            }
        }
        if (key >> 7) & 0xf == 14 {
            // Generic timer register: update the interrupt line right away.
            self.refresh_irq_lines(bus);
        }
        Ok(())
    }

    fn report_sysreg(&mut self, key: u32, what: &str) {
        if self.reported_sysregs.insert(key) {
            crate::debug!(
                "core{}: {} of storage-only system register S{}_{}_C{}_C{}_{}",
                self.id,
                what,
                key >> 14,
                (key >> 11) & 7,
                (key >> 7) & 15,
                (key >> 3) & 15,
                key & 7
            );
        }
    }
}
