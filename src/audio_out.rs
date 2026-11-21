//! Sound from the emulated console to the host: 48 kHz stereo 16-bit PCM.
//!
//! - PulseAudio (and PipeWire's pulse server) through libpulse-simple,
//!   loaded at run time, so machines without it still run (silently).
//! - On Windows: WinMM (waveOut).
//! - SL_AUDIO_WAV=<file>: also write everything to a WAV file.
//! - SL_AUDIO=0: no host playback.
//!
//! Playback runs on its own thread; when it falls behind, chunks are
//! dropped rather than stalling the emulator.

use std::ffi::{c_char, c_int, c_void};
use std::io::{Seek, SeekFrom, Write};
use std::sync::mpsc::{sync_channel, SyncSender, TrySendError};

pub const RATE: u32 = 48_000;
pub const CHANNELS: u16 = 2;

pub struct AudioOut {
    tx: Option<SyncSender<Vec<i16>>>,
    wav: Option<Wav>,
    dropped: u64,
}

impl AudioOut {
    pub fn new() -> AudioOut {
        let tx = if std::env::var("SL_AUDIO").as_deref() == Ok("0") {
            None
        } else if cfg!(windows) {
            start_winmm()
        } else {
            start_pulse()
        };
        let wav = std::env::var("SL_AUDIO_WAV").ok().and_then(|p| match Wav::create(&p) {
            Ok(w) => {
                crate::info!("audio: writing {}", p);
                Some(w)
            }
            Err(e) => {
                crate::warn!("audio: cannot write {}: {}", p, e);
                None
            }
        });
        AudioOut { tx, wav, dropped: 0 }
    }

    /// Interleaved stereo samples.
    pub fn push(&mut self, samples: &[i16]) {
        if let Some(w) = &mut self.wav {
            w.write(samples);
        }
        if let Some(tx) = &self.tx {
            match tx.try_send(samples.to_vec()) {
                Ok(()) => {}
                Err(TrySendError::Full(_)) => {
                    self.dropped += 1;
                    if self.dropped.is_power_of_two() {
                        crate::debug!("audio: host playback behind, {} chunks dropped", self.dropped);
                    }
                }
                Err(TrySendError::Disconnected(_)) => self.tx = None,
            }
        }
    }
}

impl Default for AudioOut {
    fn default() -> Self {
        AudioOut::new()
    }
}

// ---- PulseAudio (libpulse-simple) ---------------------------------------

#[repr(C)]
struct PaSampleSpec {
    format: c_int,
    rate: u32,
    channels: u8,
}

#[repr(C)]
struct PaBufferAttr {
    maxlength: u32,
    tlength: u32,
    prebuf: u32,
    minreq: u32,
    fragsize: u32,
}

const PA_STREAM_PLAYBACK: c_int = 1;
const PA_SAMPLE_S16LE: c_int = 3;
const RTLD_NOW: c_int = 2;

use crate::dl::{open as dlopen, sym as dlsym};

type PaNew = unsafe extern "C" fn(
    *const c_char,
    *const c_char,
    c_int,
    *const c_char,
    *const c_char,
    *const PaSampleSpec,
    *const c_void,
    *const PaBufferAttr,
    *mut c_int,
) -> *mut c_void;
type PaWrite = unsafe extern "C" fn(*mut c_void, *const c_void, usize, *mut c_int) -> c_int;

/// Open a playback stream; the returned sender feeds it.
fn start_pulse() -> Option<SyncSender<Vec<i16>>> {
    let lib = unsafe { dlopen(c"libpulse-simple.so.0".as_ptr(), RTLD_NOW) };
    if lib.is_null() {
        crate::info!("audio: libpulse-simple not found, no sound output");
        return None;
    }
    let (new, write) = unsafe {
        let n = dlsym(lib, c"pa_simple_new".as_ptr());
        let w = dlsym(lib, c"pa_simple_write".as_ptr());
        if n.is_null() || w.is_null() {
            return None;
        }
        (std::mem::transmute::<*mut c_void, PaNew>(n), std::mem::transmute::<*mut c_void, PaWrite>(w))
    };
    let spec = PaSampleSpec { format: PA_SAMPLE_S16LE, rate: RATE, channels: CHANNELS as u8 };
    // About 60 ms in the server's buffer: low latency, few underruns.
    let bytes_per_ms = RATE / 1000 * CHANNELS as u32 * 2;
    let attr = PaBufferAttr { maxlength: u32::MAX, tlength: 60 * bytes_per_ms, prebuf: u32::MAX, minreq: u32::MAX, fragsize: u32::MAX };
    let mut err: c_int = 0;
    let s = unsafe {
        new(std::ptr::null(), c"switch-lle".as_ptr(), PA_STREAM_PLAYBACK, std::ptr::null(), c"Switch".as_ptr(), &spec, std::ptr::null(), &attr, &mut err)
    };
    if s.is_null() {
        crate::info!("audio: no PulseAudio server (error {}), no sound output", err);
        return None;
    }
    crate::info!("audio: playing through PulseAudio");
    let s = s as usize;
    let (tx, rx) = sync_channel::<Vec<i16>>(32);
    std::thread::Builder::new()
        .name("audio".into())
        .spawn(move || {
            let s = s as *mut c_void;
            for chunk in rx {
                let mut e: c_int = 0;
                if unsafe { write(s, chunk.as_ptr() as *const c_void, chunk.len() * 2, &mut e) } < 0 {
                    crate::warn!("audio: PulseAudio write failed ({})", e);
                    return;
                }
            }
        })
        .ok()?;
    Some(tx)
}

// ---- WinMM (Windows) -----------------------------------------------------

#[cfg(windows)]
#[repr(C)]
struct WaveFormatEx {
    format_tag: u16,
    channels: u16,
    samples_per_sec: u32,
    avg_bytes_per_sec: u32,
    block_align: u16,
    bits_per_sample: u16,
    cb_size: u16,
}

#[cfg(windows)]
#[repr(C)]
struct WaveHdr {
    data: *mut i16,
    buffer_length: u32,
    bytes_recorded: u32,
    user: usize,
    flags: u32,
    loops: u32,
    next: *mut WaveHdr,
    reserved: usize,
}

#[cfg(windows)]
#[link(name = "winmm")]
extern "system" {
    fn waveOutOpen(out: *mut isize, device: u32, format: *const WaveFormatEx, callback: usize, instance: usize, flags: u32) -> u32;
    fn waveOutPrepareHeader(out: isize, hdr: *mut WaveHdr, size: u32) -> u32;
    fn waveOutUnprepareHeader(out: isize, hdr: *mut WaveHdr, size: u32) -> u32;
    fn waveOutWrite(out: isize, hdr: *mut WaveHdr, size: u32) -> u32;
}

/// Play through the default device (WAVE_MAPPER): each chunk becomes a
/// queued buffer; at most this many are in flight (about 60-80 ms).
#[cfg(windows)]
fn start_winmm() -> Option<SyncSender<Vec<i16>>> {
    const IN_FLIGHT: usize = 8;
    const WHDR_DONE: u32 = 1;
    let format = WaveFormatEx {
        format_tag: 1, // PCM
        channels: CHANNELS,
        samples_per_sec: RATE,
        avg_bytes_per_sec: RATE * CHANNELS as u32 * 2,
        block_align: CHANNELS * 2,
        bits_per_sample: 16,
        cb_size: 0,
    };
    let mut out: isize = 0;
    // SAFETY: valid format and out pointer; no callback.
    let r = unsafe { waveOutOpen(&mut out, u32::MAX, &format, 0, 0, 0) };
    if r != 0 {
        crate::info!("audio: no WinMM output device (error {}), no sound output", r);
        return None;
    }
    crate::info!("audio: playing through WinMM");
    let (tx, rx) = sync_channel::<Vec<i16>>(32);
    std::thread::Builder::new()
        .name("audio".into())
        .spawn(move || {
            let size = std::mem::size_of::<WaveHdr>() as u32;
            // Queued buffers with their samples (the header points into them).
            let mut queue: std::collections::VecDeque<(Box<WaveHdr>, Vec<i16>)> = Default::default();
            for mut chunk in rx {
                // Take back finished buffers; wait while too many are queued.
                loop {
                    let done = queue.front().is_some_and(|(h, _)| {
                        // SAFETY: WinMM sets the flag from another thread.
                        (unsafe { std::ptr::read_volatile(std::ptr::addr_of!(h.flags)) } & WHDR_DONE) != 0
                    });
                    if done {
                        let (mut h, _) = queue.pop_front().unwrap();
                        // SAFETY: a finished, prepared header.
                        unsafe { waveOutUnprepareHeader(out, &mut *h, size) };
                    } else if queue.len() >= IN_FLIGHT {
                        std::thread::sleep(std::time::Duration::from_millis(1));
                    } else {
                        break;
                    }
                }
                let mut h = Box::new(WaveHdr {
                    data: chunk.as_mut_ptr(),
                    buffer_length: (chunk.len() * 2) as u32,
                    bytes_recorded: 0,
                    user: 0,
                    flags: 0,
                    loops: 0,
                    next: std::ptr::null_mut(),
                    reserved: 0,
                });
                // SAFETY: header and samples stay alive in `queue` until WinMM
                // is done with them.
                unsafe {
                    if waveOutPrepareHeader(out, &mut *h, size) != 0 || waveOutWrite(out, &mut *h, size) != 0 {
                        crate::warn!("audio: WinMM write failed");
                        return;
                    }
                }
                queue.push_back((h, chunk));
            }
        })
        .ok()?;
    Some(tx)
}

#[cfg(not(windows))]
fn start_winmm() -> Option<SyncSender<Vec<i16>>> {
    None
}

// ---- WAV file ------------------------------------------------------------

struct Wav {
    f: std::io::BufWriter<std::fs::File>,
    bytes: u32,
    since_header: u32,
}

impl Wav {
    fn create(path: &str) -> std::io::Result<Wav> {
        let mut w = Wav { f: std::io::BufWriter::new(std::fs::File::create(path)?), bytes: 0, since_header: 0 };
        w.header()?;
        Ok(w)
    }

    fn header(&mut self) -> std::io::Result<()> {
        let byte_rate = RATE * CHANNELS as u32 * 2;
        let mut h = Vec::with_capacity(44);
        h.extend_from_slice(b"RIFF");
        h.extend_from_slice(&(36 + self.bytes).to_le_bytes());
        h.extend_from_slice(b"WAVEfmt ");
        h.extend_from_slice(&16u32.to_le_bytes());
        h.extend_from_slice(&1u16.to_le_bytes()); // PCM
        h.extend_from_slice(&CHANNELS.to_le_bytes());
        h.extend_from_slice(&RATE.to_le_bytes());
        h.extend_from_slice(&byte_rate.to_le_bytes());
        h.extend_from_slice(&(CHANNELS * 2).to_le_bytes());
        h.extend_from_slice(&16u16.to_le_bytes());
        h.extend_from_slice(b"data");
        h.extend_from_slice(&self.bytes.to_le_bytes());
        self.f.seek(SeekFrom::Start(0))?;
        self.f.write_all(&h)?;
        self.f.seek(SeekFrom::End(0))?;
        self.f.flush()
    }

    fn write(&mut self, samples: &[i16]) {
        let mut b = Vec::with_capacity(samples.len() * 2);
        samples.iter().for_each(|s| b.extend_from_slice(&s.to_le_bytes()));
        if self.f.write_all(&b).is_err() {
            return;
        }
        self.bytes += b.len() as u32;
        self.since_header += b.len() as u32;
        // Keep the header current (about once a second) so the file is
        // playable even if the emulator is killed.
        if self.since_header >= RATE * CHANNELS as u32 * 2 {
            self.since_header = 0;
            let _ = self.header();
        }
    }
}

impl Drop for Wav {
    fn drop(&mut self) {
        let _ = self.header();
    }
}
