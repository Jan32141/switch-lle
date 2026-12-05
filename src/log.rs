//! Tiny levelled logger. Everything goes to stderr so that emulated UART
//! output on stdout stays clean.

use std::io::Write;
use std::sync::atomic::{AtomicU8, Ordering};
use std::sync::Mutex;

#[derive(Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Debug)]
#[repr(u8)]
pub enum Level {
    Error = 0,
    Warn = 1,
    Info = 2,
    Debug = 3,
    Trace = 4,
}

static LEVEL: AtomicU8 = AtomicU8::new(Level::Info as u8);

/// An on/off switch from the environment: "1" on, "0" off, unset (or
/// anything else) `default`.
pub fn flag(name: &str, default: bool) -> bool {
    match std::env::var(name).as_deref() {
        Ok("1") => true,
        Ok("0") => false,
        _ => default,
    }
}

/// SL_OLD=<names> (comma separated, or "all"): go back to how a changed
/// piece of hardware behaved before (to find which change broke a guest).
/// "-NAME" keeps that one new ("all,-TMR": everything old but TMR).
/// Names: HALT TMR CAR I2C PMC DISPLAY FUSES SPI GIC UART DCZID;
/// DISPLAY is DISPLAY_IRQ (the display controller's interrupt drops when
/// its status is cleared). (DISPLAY_POWER, display partitions powered from
/// the start, was wrong and is gone: they come up unpowered.)
pub const LEGACY_NAMES: [&str; 11] = ["HALT", "TMR", "CAR", "I2C", "PMC", "DISPLAY_IRQ", "FUSES", "SPI", "GIC", "UART", "DCZID"];

pub fn legacy(name: &str) -> bool {
    static V: std::sync::OnceLock<String> = std::sync::OnceLock::new();
    let v = V.get_or_init(|| std::env::var("SL_OLD").unwrap_or_default().to_ascii_uppercase());
    legacy_in(v, name)
}

fn legacy_in(v: &str, name: &str) -> bool {
    let names: Vec<&str> = v.split(',').map(str::trim).collect();
    // DISPLAY names both of its parts.
    let is = |n: &str| n == name || (n == "DISPLAY" && name.starts_with("DISPLAY_"));
    if names.iter().any(|n| n.strip_prefix('-').is_some_and(is)) {
        return false;
    }
    names.iter().any(|&n| n == "ALL" || is(n))
}

#[cfg(test)]
#[test]
fn legacy_names_and_exceptions() {
    assert!(legacy_in("ALL", "TMR") && legacy_in("TMR,GIC", "GIC"));
    assert!(!legacy_in("ALL,-TMR", "TMR") && legacy_in("ALL,-TMR", "GIC"));
    assert!(!legacy_in("", "TMR") && !legacy_in("GIC", "TMR"));
    assert!(legacy_in("DISPLAY", "DISPLAY_IRQ") && !legacy_in("ALL,-DISPLAY", "DISPLAY_POWER"));
    assert!(!legacy_in("ALL,-DISPLAY_IRQ", "DISPLAY_IRQ") && legacy_in("ALL,-DISPLAY_IRQ", "DISPLAY_POWER"));
}

/// `legacy(name)`, looked up once per call site (for hot paths).
#[macro_export]
macro_rules! legacy {
    ($name:literal) => {{
        static ON: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
        *ON.get_or_init(|| $crate::log::legacy($name))
    }};
}

pub fn set_level(l: Level) {
    LEVEL.store(l as u8, Ordering::Relaxed);
}

#[inline]
pub fn enabled(l: Level) -> bool {
    !cfg!(feature = "nolog") && l as u8 <= LEVEL.load(Ordering::Relaxed)
}

impl Level {
    fn tag(self) -> &'static str {
        match self {
            Level::Error => "[error] ",
            Level::Warn => "[warn ] ",
            Level::Info => "[info ] ",
            Level::Debug => "[debug] ",
            Level::Trace => "[trace] ",
        }
    }
}

/// Log lines are collected in a large buffer instead of one unbuffered
/// write per line; `flush` empties it (at exit, on panic, and whenever it
/// fills up).
static OUT: Mutex<Option<std::io::BufWriter<std::io::Stderr>>> = Mutex::new(None);

#[doc(hidden)]
pub fn write(l: Level, args: std::fmt::Arguments) {
    let mut g = OUT.lock().unwrap_or_else(|e| e.into_inner());
    let w = g.get_or_insert_with(|| std::io::BufWriter::with_capacity(1 << 20, std::io::stderr()));
    let _ = w.write_all(l.tag().as_bytes());
    let _ = w.write_fmt(args);
    let _ = w.write_all(b"\n");
    // Warnings and errors should not wait for the buffer to fill.
    if l <= Level::Warn {
        let _ = w.flush();
    }
}

/// Write out buffered log lines.
pub fn flush() {
    if let Some(w) = OUT.lock().unwrap_or_else(|e| e.into_inner()).as_mut() {
        let _ = w.flush();
    }
}

#[macro_export]
macro_rules! log_at {
    ($lvl:expr, $($arg:tt)*) => {
        // `--features nolog`: the condition is false at compile time and
        // the whole call disappears (arguments are still type-checked).
        if !cfg!(feature = "nolog") && $crate::log::enabled($lvl) {
            $crate::log::write($lvl, format_args!($($arg)*));
        }
    };
}
#[macro_export]
macro_rules! error { ($($arg:tt)*) => { $crate::log_at!($crate::log::Level::Error, $($arg)*) }; }
#[macro_export]
macro_rules! warn { ($($arg:tt)*) => { $crate::log_at!($crate::log::Level::Warn, $($arg)*) }; }
#[macro_export]
macro_rules! info { ($($arg:tt)*) => { $crate::log_at!($crate::log::Level::Info, $($arg)*) }; }
#[macro_export]
macro_rules! debug { ($($arg:tt)*) => { $crate::log_at!($crate::log::Level::Debug, $($arg)*) }; }
#[macro_export]
macro_rules! trace { ($($arg:tt)*) => { $crate::log_at!($crate::log::Level::Trace, $($arg)*) }; }
