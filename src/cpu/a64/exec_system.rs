//! System instructions: hints, barriers, PSTATE access, SYS (cache / TLB /
//! address translation) and MRS/MSR.

use super::mmu::Access;
use super::*;

impl Core {
    pub(super) fn exec_system(&mut self, bus: &mut Bus, i: u32) -> Exec {
        let l = bit(i, 21);
        let op0 = bits(i, 20, 19);
        let op1 = bits(i, 18, 16);
        let crn = bits(i, 15, 12);
        let crm = bits(i, 11, 8);
        let op2 = bits(i, 7, 5);
        let rt = bits(i, 4, 0);
        match (l, op0) {
            (false, 0) => match crn {
                2 => self.hint(crm, op2, rt),
                3 => {
                    if op2 == 2 {
                        bus.set_exclusive(self.id, crate::bus::NO_EXCLUSIVE); // CLREX
                    }
                    // DSB / DMB / ISB: memory is sequentially consistent here.
                    Ok(())
                }
                4 => self.msr_pstate(op1, op2, crm),
                _ => Err(self.undefined()),
            },
            (_, 1) => self.sys(bus, l, op1, crn, crm, op2, rt),
            (false, _) => {
                let key = bits(i, 20, 5);
                let v = self.xr(rt);
                self.write_sysreg(bus, key, v)
            }
            (true, _) => {
                let key = bits(i, 20, 5);
                let v = self.read_sysreg(bus, key)?;
                self.set_xr(rt, v);
                Ok(())
            }
        }
    }

    fn hint(&mut self, crm: u32, op2: u32, _rt: u32) -> Exec {
        match (crm, op2) {
            (0, 2) => {
                // WFE
                if self.event_register {
                    self.event_register = false;
                } else {
                    self.waiting = true;
                }
            }
            (0, 3) => {
                // WFI
                if !self.wakeup_pending() {
                    self.waiting = true;
                }
            }
            (0, 4) | (0, 5) => {
                // SEV / SEVL
                self.event_register = true;
                if op2 == 4 {
                    self.sev_request = true;
                }
            }
            _ => {} // NOP, YIELD, hints like PACIASP/BTI are NOPs on v8.0
        }
        Ok(())
    }

    fn msr_pstate(&mut self, op1: u32, op2: u32, crm: u32) -> Exec {
        match (op1, op2) {
            (0, 5) => {
                if self.el == 0 {
                    return Err(self.undefined());
                }
                self.spsel = crm & 1 != 0;
            }
            (3, 6) => {
                if self.el == 0 && self.sctlr[1] & (1 << 9) == 0 {
                    return Err(self.undefined());
                }
                self.daif |= (crm & 0xf) << 6;
            }
            (3, 7) => {
                if self.el == 0 && self.sctlr[1] & (1 << 9) == 0 {
                    return Err(self.undefined());
                }
                self.daif &= !((crm & 0xf) << 6);
            }
            (0, 3) | (0, 4) => {} // UAO / PAN (not present on A57): ignore
            _ => return Err(self.undefined()),
        }
        Ok(())
    }

    #[allow(clippy::too_many_arguments)]
    fn sys(&mut self, bus: &mut Bus, l: bool, op1: u32, crn: u32, crm: u32, op2: u32, rt: u32) -> Exec {
        if l {
            return Err(self.undefined()); // SYSL: nothing implemented
        }
        let arg = self.xr(rt);
        match crn {
            7 => {
                match (op1, crm, op2) {
                    (3, 4, 1) => {
                        // DC ZVA
                        if self.el == 0 && self.sctlr[1] & (1 << 14) == 0 {
                            return Err(self.undefined());
                        }
                        let base = arg & !63;
                        for off in (0..64).step_by(8) {
                            self.write_mem(bus, base + off, 8, 0)?;
                        }
                    }
                    (_, 8, _) | (_, 9, _) => {
                        // AT S1E1R/W, S1E0R/W, S1E2R/W, S1E3R/W, S12E*
                        let write = op2 & 1 != 0;
                        let el = match (op1, op2 & 6) {
                            (0, 0) => 1,
                            (0, 2) => 0,
                            (4, 0) => 2,
                            (6, 0) => 3,
                            (4, 4) => 1,
                            (4, 6) => 0,
                            _ => self.el,
                        };
                        if el > self.el {
                            return Err(self.undefined());
                        }
                        self.address_translate(bus, arg, el, write);
                    }
                    _ => {
                        // Cache maintenance by VA / set-way: caches are not
                        // modelled. EL0 may only use the DC/IC VA forms.
                        if self.el == 0 && op1 != 3 {
                            return Err(self.undefined());
                        }
                        let _ = Access::Read;
                    }
                }
                Ok(())
            }
            8 => {
                // TLBI. EL1&0 forms by VA / ASID are precise; everything
                // else invalidates all. Inner-shareable forms (CRm 3) are
                // broadcast to the other cores.
                if self.el == 0 {
                    return Err(self.undefined());
                }
                let page = arg & ((1 << 44) - 1);
                let op = match (op1, crm, op2) {
                    (0, 3 | 7, 1 | 3 | 5 | 7) => super::Tlbi::Page(page),
                    (0, 3 | 7, 2) => super::Tlbi::Asid((arg >> 48) as u16),
                    _ => super::Tlbi::All,
                };
                self.tlb_invalidate(op, &bus.mem.pt_pages);
                if crm != 7 {
                    self.tlbi_request.push(op);
                }
                Ok(())
            }
            _ => {
                crate::debug!("core{}: SYS op1={} C{} C{} op2={} ignored", self.id, op1, crn, crm, op2);
                Ok(())
            }
        }
    }
}
