//! Generic "remember what was written" device for blocks that are not
//! modelled yet (MC/EMC details, host1x, pinmux, ...).
//!
//! Firmware frequently spins on a status bit of such blocks. Since we have no
//! idea which bit it waits for, a stub that is read many times in a row from
//! the same offset without any intervening write starts returning the
//! inverted value once ("poll breaker"), which satisfies both
//! "wait-until-set" and "wait-until-clear" loops. This is logged so the real
//! behaviour can be implemented later.

use super::{Ctx, Mmio, RegFile};
use std::collections::HashSet;

const POLL_LIMIT: u32 = 4096;

/// Detects a register being read over and over without intervening writes
/// and flips the returned value once so the waiting loop can exit.
#[derive(Default)]
pub struct PollBreaker {
    last_read: Option<u32>,
    repeat: u32,
}

impl PollBreaker {
    /// Filter a read of `off` returning `v`.
    pub fn read(&mut self, name: &str, base: u64, off: u32, v: u32) -> u32 {
        if self.last_read == Some(off) {
            self.repeat += 1;
            if self.repeat == POLL_LIMIT {
                crate::warn!(
                    "{}: register {:#x} polled {} times (value {:#x}); returning inverted value",
                    name,
                    base + off as u64,
                    POLL_LIMIT,
                    v
                );
                self.repeat = 0;
                return !v;
            }
        } else {
            self.last_read = Some(off);
            self.repeat = 0;
        }
        v
    }

    pub fn write(&mut self) {
        self.last_read = None;
    }
}

pub struct Stub {
    pub name: &'static str,
    pub base: u64,
    regs: RegFile,
    /// Registers already reported by the poll breaker (warn once each).
    reported: HashSet<u32>,
    last_read: u32,
    repeat: u32,
    touched_pages: HashSet<u32>,
    pub poll_breaker: bool,
    /// SL_STUB_TRACE=base,len: log every access in that physical range.
    trace: Option<(u64, u64)>,
}

impl Stub {
    pub fn new(name: &'static str, base: u64) -> Stub {
        Stub {
            name,
            base,
            regs: RegFile::default(),
            last_read: u32::MAX,
            repeat: 0,
            touched_pages: HashSet::new(),
            reported: HashSet::new(),
            poll_breaker: true,
            trace: std::env::var("SL_STUB_TRACE").ok().and_then(|v| {
                let (a, l) = v.split_once(',')?;
                let p = |s: &str| u64::from_str_radix(s.trim().trim_start_matches("0x"), 16).ok();
                Some((p(a)?, p(l)?))
            }),
        }
    }

    fn traced(&self, off: u32) -> bool {
        let a = self.base + off as u64;
        self.trace.is_some_and(|(b, l)| (b..b + l).contains(&a))
    }

    pub fn preset(&mut self, off: u32, v: u32) {
        self.regs.set(off, v);
    }

    fn note(&mut self, off: u32) {
        if self.touched_pages.insert(off >> 12) {
            crate::debug!("stub {}: first access at {:#x}", self.name, self.base + off as u64);
        }
    }
}

impl Mmio for Stub {
    fn read(&mut self, off: u32, _ctx: &mut Ctx) -> u32 {
        self.note(off);
        let v = self.regs.get(off);
        if self.traced(off) {
            crate::info!("stub {}: read {:#x} = {:#x}", self.name, self.base + off as u64, v);
        }
        if off == self.last_read {
            self.repeat += 1;
            if self.poll_breaker && self.repeat == POLL_LIMIT {
                if self.reported.insert(off) {
                    crate::warn!(
                        "stub {}: register {:#x} polled {} times (value {:#x}); returning inverted value (reported once)",
                        self.name,
                        self.base + off as u64,
                        POLL_LIMIT,
                        v
                    );
                }
                self.repeat = 0;
                return !v;
            }
        } else {
            self.last_read = off;
            self.repeat = 0;
        }
        v
    }

    fn write(&mut self, off: u32, val: u32, _ctx: &mut Ctx) {
        self.note(off);
        if self.traced(off) {
            crate::info!("stub {}: write {:#x} <- {:#x}", self.name, self.base + off as u64, val);
        }
        self.last_read = u32::MAX;
        self.regs.set(off, val);
    }

    fn peek(&self, off: u32) -> u32 {
        self.regs.get(off)
    }
}
