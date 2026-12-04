//! Touch screens for the Android app: the setup (which console, which
//! files), a file chooser, text entry and an on-screen keyboard. Drawn in
//! software into an RGB image with the menu bar's canvas, and driven by
//! touches in that image's pixels; nothing here is Android specific, so
//! it can be tried (and tested) anywhere.

use crate::launcher::{split_command, Machine};
use crate::menubar::{text_width, Canvas};
use std::path::{Path, PathBuf};

const BG: [u8; 3] = [0x1b, 0x1d, 0x21];
const PANEL: [u8; 3] = [0x26, 0x28, 0x2d];
const LINE: [u8; 3] = [0x34, 0x37, 0x3e];
const TEXT: [u8; 3] = [0xec, 0xee, 0xf2];
const DIM: [u8; 3] = [0x8c, 0x90, 0x9a];
const ACCENT: [u8; 3] = [0x00, 0xc3, 0xb3];
const ON_ACCENT: [u8; 3] = [0x0e, 0x10, 0x12];
const KEY: [u8; 3] = [0x3a, 0x3d, 0x44];
const KEY_MOD: [u8; 3] = [0x2c, 0x2f, 0x35];
const KEY_DOWN: [u8; 3] = [0x5c, 0x60, 0x6a];
const WARN: [u8; 3] = [0xe8, 0xa3, 0x3d];

const BAR: usize = 64;
const ROW: usize = 64;
const PAD: usize = 24;

/// A touch in the screen's pixels.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Touch {
    Down(i32, i32),
    Move(i32, i32),
    Up(i32, i32),
}

/// Finger travel (pixels) below which a touch is a tap, not a drag.
const SLOP: i32 = 14;

// ---------------------------------------------------------------- keyboard

#[derive(Clone, Copy, PartialEq, Debug)]
enum K {
    /// A character and its shifted form.
    Ch(char, char),
    Bksp,
    Tab,
    Enter,
    Esc,
    Shift,
    Ctrl,
    Space,
    Up,
    Down,
    Left,
    Right,
    Hide,
}

/// The rows: (key, width in key units).
fn layout() -> Vec<Vec<(K, f32)>> {
    let chars = |s: &str, t: &str| -> Vec<(K, f32)> { s.chars().zip(t.chars()).map(|(a, b)| (K::Ch(a, b), 1.0)).collect() };
    let row = |mut a: Vec<(K, f32)>, mid: Vec<(K, f32)>, b: Vec<(K, f32)>| {
        a.extend(mid);
        a.extend(b);
        a
    };
    vec![
        row(vec![(K::Esc, 1.25)], chars("1234567890-=", "!@#$%^&*()_+"), vec![(K::Bksp, 1.75)]),
        row(vec![(K::Tab, 2.0)], chars("qwertyuiop[]\\", "QWERTYUIOP{}|"), vec![]),
        row(vec![(K::Ctrl, 1.75)], chars("asdfghjkl;'", "ASDFGHJKL:\""), vec![(K::Enter, 2.25)]),
        row(vec![(K::Shift, 2.25)], chars("zxcvbnm,./`", "ZXCVBNM<>?~"), vec![(K::Up, 1.75)]),
        vec![(K::Hide, 2.0), (K::Space, 9.25), (K::Left, 1.25), (K::Down, 1.25), (K::Right, 1.25)],
    ]
}

/// What a key press produced.
#[derive(Clone, Debug, PartialEq)]
pub enum KeyOut {
    /// Bytes as a terminal sends them (Enter = CR, Backspace = DEL,
    /// arrows as escape sequences).
    Bytes(Vec<u8>),
    /// The keyboard's hide key.
    Hide,
}

/// An on-screen keyboard (US layout) with one-shot Shift (twice: locked)
/// and Ctrl.
#[derive(Default)]
pub struct Keyboard {
    /// 0 off, 1 for the next key, 2 locked.
    shift: u8,
    ctrl: bool,
    /// The key under the finger (row, index), drawn pressed.
    down: Option<(usize, usize)>,
}

impl Keyboard {
    /// Height in pixels (the width is the screen's).
    pub const HEIGHT: usize = 300;

    /// Each key's rectangle in a `w`×`h` keyboard: (row, index, x0, y0, x1, y1).
    fn keys(w: usize, h: usize) -> Vec<(usize, usize, K, [f32; 4])> {
        let rows = layout();
        let (gap, edge) = (6.0f32, 8.0f32);
        let rh = (h as f32 - 2.0 * edge - gap * (rows.len() - 1) as f32) / rows.len() as f32;
        let mut out = Vec::new();
        for (r, keys) in rows.iter().enumerate() {
            // Every row is 15 units and fills the width.
            let units: f32 = keys.iter().map(|k| k.1).sum();
            let uw = (w as f32 - 2.0 * edge - gap * (keys.len() - 1) as f32) / units;
            let mut x = edge;
            let y = edge + r as f32 * (rh + gap);
            for (i, &(k, kw)) in keys.iter().enumerate() {
                let x1 = x + kw * uw;
                out.push((r, i, k, [x, y, x1, y + rh]));
                x = x1 + gap;
            }
        }
        out
    }

    fn label(&self, k: K) -> String {
        let shifted = self.shift > 0;
        match k {
            K::Ch(a, b) => (if shifted { b } else { a }).to_string(),
            K::Bksp => "Bksp".into(),
            K::Tab => "Tab".into(),
            K::Enter => "Enter".into(),
            K::Esc => "Esc".into(),
            K::Shift => if self.shift == 2 { "SHIFT".into() } else { "Shift".into() },
            K::Ctrl => "Ctrl".into(),
            K::Space => String::new(),
            K::Up => "\u{2191}".into(),
            K::Down => "\u{2193}".into(),
            K::Left => "\u{2190}".into(),
            K::Right => "\u{2192}".into(),
            K::Hide => "Hide".into(),
        }
    }

    /// Draw into the rows `y0..y0 + h` of the canvas.
    fn draw(&self, cv: &mut Canvas, y0: usize, w: usize, h: usize) {
        cv.fill(0, w, y0, y0 + h, BG);
        for (r, i, k, [x0, ky0, x1, ky1]) in Self::keys(w, h) {
            let active = match k {
                K::Shift => self.shift > 0,
                K::Ctrl => self.ctrl,
                _ => false,
            };
            let base = if matches!(k, K::Ch(..) | K::Space) { KEY } else { KEY_MOD };
            let c = if self.down == Some((r, i)) {
                KEY_DOWN
            } else if active {
                ACCENT
            } else {
                base
            };
            let oy = y0 as f32;
            cv.round_rect(x0, oy + ky0, x1, oy + ky1, 9.0, c, 1.0);
            let label = self.label(k);
            let px = if label.chars().count() > 1 { 22.0 } else { 30.0 };
            let tw = text_width(&label, px) as f32;
            let fg = if active { ON_ACCENT } else { TEXT };
            cv.text(((x0 + x1 - tw) / 2.0).max(0.0) as usize, oy + (ky0 + ky1) / 2.0, &label, px, fg);
        }
    }

    fn key_at(w: usize, h: usize, x: i32, y: i32) -> Option<(usize, usize, K)> {
        let (x, y) = (x as f32, y as f32);
        // The nearest key in the touched row (no dead space between keys).
        let keys = Self::keys(w, h);
        let row = keys.iter().filter(|k| y >= k.3[1] - 3.0 && y < k.3[3] + 3.0).map(|k| k.0).next()?;
        keys.into_iter()
            .filter(|k| k.0 == row)
            .min_by(|a, b| {
                let da = (x - (a.3[0] + a.3[2]) / 2.0).abs();
                let db = (x - (b.3[0] + b.3[2]) / 2.0).abs();
                da.total_cmp(&db)
            })
            .map(|k| (k.0, k.1, k.2))
    }

    /// A touch at (x, y) inside the keyboard (its own coordinates).
    /// Keys fire on release.
    pub fn touch(&mut self, t: Touch, w: usize, h: usize) -> Option<KeyOut> {
        match t {
            Touch::Down(x, y) | Touch::Move(x, y) => {
                self.down = Self::key_at(w, h, x, y).map(|k| (k.0, k.1));
                None
            }
            Touch::Up(x, y) => {
                self.down = None;
                let (_, _, k) = Self::key_at(w, h, x, y)?;
                self.press(k)
            }
        }
    }

    fn press(&mut self, k: K) -> Option<KeyOut> {
        let bytes: Vec<u8> = match k {
            K::Shift => {
                self.shift = (self.shift + 1) % 3;
                return Some(KeyOut::Bytes(Vec::new()));
            }
            K::Ctrl => {
                self.ctrl = !self.ctrl;
                return Some(KeyOut::Bytes(Vec::new()));
            }
            K::Hide => return Some(KeyOut::Hide),
            K::Ch(a, b) => {
                let c = if self.shift > 0 { b } else { a };
                if self.ctrl && (c.is_ascii_alphabetic() || "[\\]^_@".contains(c)) {
                    vec![(c.to_ascii_uppercase() as u8) & 0x1f]
                } else {
                    c.to_string().into_bytes()
                }
            }
            K::Space => vec![b' '],
            K::Bksp => vec![0x7f],
            K::Tab => vec![b'\t'],
            K::Enter => vec![b'\r'],
            K::Esc => vec![0x1b],
            K::Up => b"\x1b[A".to_vec(),
            K::Down => b"\x1b[B".to_vec(),
            K::Right => b"\x1b[C".to_vec(),
            K::Left => b"\x1b[D".to_vec(),
        };
        if self.shift == 1 {
            self.shift = 0;
        }
        self.ctrl = false;
        Some(KeyOut::Bytes(bytes))
    }

    /// Draw the keyboard alone into an RGB image `w`×`h`.
    pub fn render(&self, rgb: &mut [u8], w: usize, h: usize) {
        let mut cv = Canvas { rgb, width: w };
        self.draw(&mut cv, 0, w, h);
    }
}

/// A round button with a label, e.g. to show and hide the keyboard over
/// the picture (`on`: drawn highlighted).
pub fn draw_button(rgb: &mut [u8], width: usize, r: [f32; 4], label: &str, on: bool) {
    let mut cv = Canvas { rgb, width };
    cv.round_rect(r[0], r[1], r[2], r[3], 12.0, if on { ACCENT } else { KEY }, 0.85);
    let tw = text_width(label, 22.0) as f32;
    cv.text(((r[0] + r[2] - tw) / 2.0).max(0.0) as usize, (r[1] + r[3]) / 2.0, label, 22.0, if on { ON_ACCENT } else { TEXT });
}

// ---------------------------------------------------------------- setup

/// The rows of the setup form.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
enum Field {
    Storage,
    Console,
    Chip,
    Boot,
    BootFile,
    Keys,
    Fuses,
    Boot0,
    Boot1,
    Rawnand,
    Sd,
    SdWritable,
    Kbd,
    Old,
    Extra,
}

const FIELDS: [Field; 15] = [
    Field::Storage,
    Field::Console,
    Field::Chip,
    Field::Boot,
    Field::BootFile,
    Field::Keys,
    Field::Fuses,
    Field::Boot0,
    Field::Boot1,
    Field::Rawnand,
    Field::Sd,
    Field::SdWritable,
    Field::Kbd,
    Field::Old,
    Field::Extra,
];

impl Field {
    fn label(self) -> &'static str {
        match self {
            Field::Storage => "Phone storage",
            Field::Console => "Console",
            Field::Chip => "SoC",
            Field::Boot => "Start with",
            Field::BootFile => "Boot file",
            Field::Keys => "Keys (prod.keys / dev.keys)",
            Field::Fuses => "Fuses (optional)",
            Field::Boot0 => "BOOT0",
            Field::Boot1 => "BOOT1",
            Field::Rawnand => "rawnand",
            Field::Sd => "SD card image",
            Field::SdWritable => "SD card writable",
            Field::Kbd => "Keyboard types on the serial console",
            Field::Old => "Old hardware behaviour (SL_OLD=all, Horizon)",
            Field::Extra => "More options",
        }
    }
}

/// What the app should do after a touch.
#[derive(Clone, Debug, PartialEq)]
pub enum Action {
    None,
    /// Something changed on screen.
    Redraw,
    /// Start the emulator with this command line.
    Start(Vec<String>),
    /// Ask the system for access to all files.
    RequestStorage,
}

struct Picker {
    field: Field,
    /// None: the list of places (roots).
    dir: Option<PathBuf>,
    entries: Vec<(String, PathBuf, bool)>,
    error: Option<String>,
}

struct TextEntry {
    field: Field,
    text: String,
}

enum Screen {
    Form,
    Pick(Picker),
    Text(TextEntry),
}

/// The setup: a form of what to boot, a file chooser and text entry.
pub struct Setup {
    pub machine: Machine,
    /// Whether the app may read the phone's files (else only its folder).
    pub storage_ok: bool,
    /// The places the file chooser starts from: (name, folder).
    pub roots: Vec<(String, PathBuf)>,
    /// The demo's command line (lleix), shown as a second start button.
    pub demo: Option<Vec<String>>,
    screen: Screen,
    scroll: f32,
    drag: Option<(i32, i32, f32, bool)>,
    pressed: Option<(i32, i32)>,
    kb: Keyboard,
    message: String,
}

/// Whether the extra options contain `flag`.
fn has_flag(m: &Machine, flag: &str) -> bool {
    split_command(&m.extra).iter().any(|t| t == flag)
}

fn set_flag(m: &mut Machine, flag: &str, on: bool) {
    let mut t: Vec<String> = split_command(&m.extra).into_iter().filter(|t| t != flag).collect();
    if on {
        t.push(flag.into());
    }
    m.extra = t.iter().map(|w| if w.contains(' ') { format!("\"{}\"", w) } else { w.clone() }).collect::<Vec<_>>().join(" ");
}

impl Setup {
    pub fn new(machine: Machine, roots: Vec<(String, PathBuf)>) -> Setup {
        Setup {
            machine,
            storage_ok: false,
            roots,
            demo: None,
            screen: Screen::Form,
            scroll: 0.0,
            drag: None,
            pressed: None,
            kb: Keyboard::default(),
            message: String::new(),
        }
    }

    fn file_field(&mut self, f: Field) -> Option<&mut String> {
        let m = &mut self.machine;
        Some(match f {
            Field::BootFile => &mut m.boot_file,
            Field::Keys => &mut m.keys,
            Field::Fuses => &mut m.fuses,
            Field::Boot0 => &mut m.boot0,
            Field::Boot1 => &mut m.boot1,
            Field::Rawnand => &mut m.rawnand,
            Field::Sd => &mut m.sd,
            _ => return None,
        })
    }

    fn value(&self, f: Field) -> String {
        let m = &self.machine;
        let s = match f {
            Field::BootFile => &m.boot_file,
            Field::Keys => &m.keys,
            Field::Fuses => &m.fuses,
            Field::Boot0 => &m.boot0,
            Field::Boot1 => &m.boot1,
            Field::Rawnand => &m.rawnand,
            Field::Sd => &m.sd,
            Field::Extra => &m.extra,
            _ => return String::new(),
        };
        s.clone()
    }

    /// The two-choice rows: (left label, right label, right chosen).
    fn choice(&self, f: Field) -> Option<(&'static str, &'static str, bool)> {
        let m = &self.machine;
        Some(match f {
            Field::Console => ("Retail", "Dev unit (SDEV / EDEV)", m.dev),
            Field::Chip => ("Erista (T210)", "Mariko (T210B01)", has_flag(m, "--mariko")),
            Field::Boot => ("RCM payload", "BootROM dump", m.bootrom),
            _ => return None,
        })
    }

    fn switch(&self, f: Field) -> Option<bool> {
        match f {
            Field::SdWritable => Some(self.machine.sd_writable),
            Field::Kbd => Some(has_flag(&self.machine, "--kbd")),
            Field::Old => Some(has_flag(&self.machine, "SL_OLD=all")),
            _ => None,
        }
    }

    /// The form's content height.
    fn content_h() -> f32 {
        (FIELDS.len() * ROW + PAD) as f32
    }

    fn max_scroll(h: usize) -> f32 {
        (Self::content_h() - (h - BAR) as f32).max(0.0)
    }

    // ------------------------------------------------------------ drawing

    pub fn draw(&self, rgb: &mut [u8], w: usize, h: usize) {
        let mut cv = Canvas { rgb, width: w };
        cv.fill(0, w, 0, h, BG);
        match &self.screen {
            Screen::Form => self.draw_form(&mut cv, w, h),
            Screen::Pick(p) => self.draw_picker(&mut cv, p, w, h),
            Screen::Text(t) => self.draw_text(&mut cv, t, w, h),
        }
    }

    /// The top bar's buttons: (label, x0, x1, primary).
    fn bar_buttons(&self, w: usize) -> Vec<(&'static str, usize, usize, bool)> {
        let mut v = Vec::new();
        let mut x = w - PAD;
        let labels: &[(&'static str, bool)] = match &self.screen {
            Screen::Form => {
                if self.demo.is_some() {
                    &[("Start", true), ("lleix demo", false)]
                } else {
                    &[("Start", true)]
                }
            }
            Screen::Pick(_) => &[("Cancel", false), ("None", false)],
            Screen::Text(_) => &[("Done", true), ("Cancel", false)],
        };
        for &(l, primary) in labels {
            let bw = text_width(l, 22.0) + 44;
            v.push((l, x - bw, x, primary));
            x -= bw + 12;
        }
        v
    }

    fn draw_bar(&self, cv: &mut Canvas, w: usize, title: &str) {
        cv.fill(0, w, 0, BAR, PANEL);
        cv.fill(0, w, BAR - 1, BAR, LINE);
        cv.text(PAD, BAR as f32 / 2.0, title, 26.0, TEXT);
        let mut right_end = w;
        for (l, x0, x1, primary) in self.bar_buttons(w) {
            let pressed = self.pressed.is_some_and(|(px, py)| (py as usize) < BAR && (px as usize) >= x0 && (px as usize) < x1);
            let c = if pressed { KEY_DOWN } else if primary { ACCENT } else { KEY };
            cv.round_rect(x0 as f32, 12.0, x1 as f32, (BAR - 12) as f32, 10.0, c, 1.0);
            cv.text(x0 + 22, BAR as f32 / 2.0, l, 22.0, if primary && !pressed { ON_ACCENT } else { TEXT });
            right_end = right_end.min(x0);
        }
        if !self.message.is_empty() {
            let tx = right_end.saturating_sub(text_width(&self.message, 20.0) + 20);
            cv.text(tx.max(PAD + 200), BAR as f32 / 2.0, &self.message, 20.0, WARN);
        }
    }

    fn draw_form(&self, cv: &mut Canvas, w: usize, h: usize) {
        let label_w = (w * 2 / 5).max(320);
        for (n, &f) in FIELDS.iter().enumerate() {
            let y0 = BAR as f32 + PAD as f32 / 2.0 + (n * ROW) as f32 - self.scroll;
            if y0 + (ROW as f32) < BAR as f32 || y0 > h as f32 {
                continue;
            }
            let cy = y0 + ROW as f32 / 2.0;
            if self.pressed.is_some_and(|(_, py)| py as f32 >= y0 && (py as f32) < y0 + ROW as f32 && py as usize >= BAR) && self.choice(f).is_none() {
                cv.fill(0, w, y0.max(BAR as f32) as usize, (y0 + ROW as f32) as usize, PANEL);
            }
            cv.fill(PAD, w - PAD, (y0 + ROW as f32) as usize - 1, (y0 + ROW as f32) as usize, LINE);
            cv.text(PAD, cy, f.label(), 21.0, DIM);
            let vx = label_w;
            if f == Field::Storage {
                let (s, c) = if self.storage_ok {
                    ("All files: allowed", TEXT)
                } else {
                    ("Only the app's folder. Tap to allow all files", WARN)
                };
                cv.text(vx, cy, s, 21.0, c);
            } else if let Some((a, b, right)) = self.choice(f) {
                let (x0, x1) = (vx as f32, (w - PAD) as f32);
                let mid = (x0 + x1) / 2.0;
                cv.round_rect(x0, cy - 22.0, x1, cy + 22.0, 10.0, KEY_MOD, 1.0);
                let (sx0, sx1) = if right { (mid, x1) } else { (x0, mid) };
                cv.round_rect(sx0 + 3.0, cy - 19.0, sx1 - 3.0, cy + 19.0, 8.0, ACCENT, 1.0);
                for (l, lx0, lx1, on) in [(a, x0, mid, !right), (b, mid, x1, right)] {
                    let tw = text_width(l, 20.0) as f32;
                    cv.text(((lx0 + lx1 - tw) / 2.0) as usize, cy, l, 20.0, if on { ON_ACCENT } else { TEXT });
                }
            } else if let Some(on) = self.switch(f) {
                let x1 = (w - PAD) as f32;
                cv.round_rect(x1 - 64.0, cy - 16.0, x1, cy + 16.0, 16.0, if on { ACCENT } else { KEY }, 1.0);
                cv.circle(if on { x1 - 16.0 } else { x1 - 48.0 }, cy, 12.0, TEXT);
            } else {
                let v = self.value(f);
                let (s, c) = if v.is_empty() {
                    (if f == Field::Extra { "Tap to type".to_string() } else { "Tap to choose".to_string() }, DIM)
                } else {
                    (shorten(&v, w - vx - PAD, 21.0), TEXT)
                };
                cv.text(vx, cy, &s, 21.0, c);
            }
        }
        // The bar last: rows scroll under it.
        self.draw_bar(cv, w, "switch-lle");
    }

    fn draw_picker(&self, cv: &mut Canvas, p: &Picker, w: usize, h: usize) {
        let place = match &p.dir {
            None => "Choose a place".to_string(),
            Some(d) => shorten(&d.to_string_lossy(), w / 2, 20.0),
        };
        for (n, (name, _, is_dir)) in p.entries.iter().enumerate() {
            let y0 = BAR as f32 + (n * ROW) as f32 - self.scroll;
            if y0 + (ROW as f32) < BAR as f32 || y0 > h as f32 {
                continue;
            }
            let cy = y0 + ROW as f32 / 2.0;
            if self.pressed.is_some_and(|(_, py)| py as f32 >= y0 && (py as f32) < y0 + ROW as f32 && py as usize >= BAR) {
                cv.fill(0, w, y0.max(BAR as f32) as usize, (y0 + ROW as f32) as usize, PANEL);
            }
            cv.fill(PAD, w - PAD, (y0 + ROW as f32) as usize - 1, (y0 + ROW as f32) as usize, LINE);
            let shown = if *is_dir && name != ".." { format!("{}/", name) } else { name.clone() };
            cv.text(PAD, cy, &shorten(&shown, w - 2 * PAD, 22.0), 22.0, if *is_dir { ACCENT } else { TEXT });
        }
        if let Some(e) = &p.error {
            cv.text(PAD, BAR as f32 + 40.0, e, 21.0, WARN);
        } else if p.entries.is_empty() {
            cv.text(PAD, BAR as f32 + 40.0, "(empty)", 21.0, DIM);
        }
        self.draw_bar(cv, w, &format!("{}: {}", p.field.label(), place));
    }

    fn draw_text(&self, cv: &mut Canvas, t: &TextEntry, w: usize, h: usize) {
        self.draw_bar(cv, w, t.field.label());
        let kb_h = Keyboard::HEIGHT.min(h.saturating_sub(BAR + 90));
        let box_y = BAR as f32 + 20.0;
        cv.round_rect(PAD as f32, box_y, (w - PAD) as f32, box_y + 56.0, 10.0, PANEL, 1.0);
        let shown = format!("{}|", t.text);
        // The end of long text stays visible.
        let mut s = shown.as_str();
        while text_width(s, 22.0) > w - 3 * PAD && s.len() > 1 {
            let next = s.char_indices().nth(1).map_or(s.len(), |c| c.0);
            s = &s[next..];
        }
        cv.text(PAD + 14, box_y + 28.0, s, 22.0, TEXT);
        cv.text(PAD, box_y + 84.0, "e.g. --config-id EDEV_00_01_00_00  --fresh  SL_NO_INTERNET=1 (settings: NAME=value)", 19.0, DIM);
        self.kb.draw(cv, h - kb_h, w, kb_h);
    }

    // ------------------------------------------------------------ input

    fn open_picker(&mut self, field: Field) {
        let current = self.value(field);
        // Start in the folder of the current file, else at the places.
        let dir = Path::new(&current).parent().filter(|d| !current.is_empty() && d.is_dir()).map(Path::to_path_buf);
        let mut p = Picker { field, dir, entries: Vec::new(), error: None };
        self.fill_picker(&mut p);
        self.screen = Screen::Pick(p);
        self.scroll = 0.0;
    }

    fn fill_picker(&self, p: &mut Picker) {
        p.entries.clear();
        p.error = None;
        match &p.dir {
            None => {
                for (name, path) in &self.roots {
                    p.entries.push((name.clone(), path.clone(), true));
                }
            }
            Some(d) => {
                p.entries.push(("..".into(), d.parent().map(Path::to_path_buf).unwrap_or_default(), true));
                match std::fs::read_dir(d) {
                    Ok(rd) => {
                        let mut v: Vec<(String, PathBuf, bool)> = rd
                            .flatten()
                            .map(|e| {
                                let path = e.path();
                                (e.file_name().to_string_lossy().into_owned(), path.clone(), path.is_dir())
                            })
                            .filter(|e| !e.0.starts_with('.'))
                            .collect();
                        v.sort_by(|a, b| b.2.cmp(&a.2).then(a.0.to_lowercase().cmp(&b.0.to_lowercase())));
                        p.entries.extend(v);
                    }
                    Err(e) => p.error = Some(format!("cannot open: {}", e)),
                }
            }
        }
    }

    /// A touch at (x, y) on a `w`×`h` screen.
    pub fn touch(&mut self, t: Touch, w: usize, h: usize) -> Action {
        // Text entry: the keyboard takes touches in its area.
        if let Screen::Text(_) = self.screen {
            let kb_h = Keyboard::HEIGHT.min(h.saturating_sub(BAR + 90));
            let ky = (h - kb_h) as i32;
            let (x, y) = match t {
                Touch::Down(x, y) | Touch::Move(x, y) | Touch::Up(x, y) => (x, y),
            };
            if y >= ky {
                let kt = match t {
                    Touch::Down(..) => Touch::Down(x, y - ky),
                    Touch::Move(..) => Touch::Move(x, y - ky),
                    Touch::Up(..) => Touch::Up(x, y - ky),
                };
                if let Some(out) = self.kb.touch(kt, w, kb_h) {
                    if let Screen::Text(te) = &mut self.screen {
                        match out {
                            KeyOut::Hide => return self.finish_text(false),
                            KeyOut::Bytes(b) => {
                                for c in b {
                                    match c {
                                        0x7f => {
                                            te.text.pop();
                                        }
                                        b'\r' => return self.finish_text(true),
                                        0x20..=0x7e => te.text.push(c as char),
                                        _ => {}
                                    }
                                }
                            }
                        }
                    }
                }
                return Action::Redraw;
            }
        }
        match t {
            Touch::Down(x, y) => {
                self.drag = Some((x, y, self.scroll, false));
                self.pressed = Some((x, y));
                Action::Redraw
            }
            Touch::Move(x, y) => {
                let Some((x0, y0, s0, moved)) = self.drag else { return Action::None };
                let moved = moved || (y - y0).abs() > SLOP || (x - x0).abs() > SLOP;
                self.drag = Some((x0, y0, s0, moved));
                if moved {
                    self.pressed = None;
                    let max = match &self.screen {
                        Screen::Form => Self::max_scroll(h),
                        Screen::Pick(p) => ((p.entries.len() * ROW) as f32 - (h - BAR) as f32).max(0.0),
                        Screen::Text(_) => 0.0,
                    };
                    if y0 as usize >= BAR {
                        self.scroll = (s0 - (y - y0) as f32).clamp(0.0, max);
                    }
                }
                Action::Redraw
            }
            Touch::Up(x, y) => {
                let tap = !self.drag.take().is_some_and(|d| d.3);
                self.pressed = None;
                if !tap {
                    return Action::Redraw;
                }
                self.tap(x, y, w, h)
            }
        }
    }

    fn finish_text(&mut self, keep: bool) -> Action {
        if let Screen::Text(te) = std::mem::replace(&mut self.screen, Screen::Form) {
            if keep && te.field == Field::Extra {
                self.machine.extra = te.text.trim().to_string();
            }
        }
        self.scroll = 0.0;
        Action::Redraw
    }

    fn tap(&mut self, x: i32, y: i32, w: usize, _h: usize) -> Action {
        if (y as usize) < BAR {
            let hit = self.bar_buttons(w).into_iter().find(|b| x as usize >= b.1 && (x as usize) < b.2).map(|b| b.0);
            return match (hit, &self.screen) {
                (Some("Start"), _) => self.start(),
                (Some("lleix demo"), _) => self.demo.clone().map_or(Action::None, Action::Start),
                (Some("Cancel"), Screen::Text(_)) => self.finish_text(false),
                (Some("Done"), Screen::Text(_)) => self.finish_text(true),
                (Some("Cancel"), Screen::Pick(_)) => {
                    self.screen = Screen::Form;
                    self.scroll = 0.0;
                    Action::Redraw
                }
                (Some("None"), Screen::Pick(p)) => {
                    let f = p.field;
                    if let Some(v) = self.file_field(f) {
                        v.clear();
                    }
                    self.screen = Screen::Form;
                    self.scroll = 0.0;
                    Action::Redraw
                }
                _ => Action::None,
            };
        }
        match &mut self.screen {
            Screen::Form => {
                let n = ((y as f32 - BAR as f32 - PAD as f32 / 2.0 + self.scroll) / ROW as f32).floor();
                if n < 0.0 || n as usize >= FIELDS.len() {
                    return Action::None;
                }
                let f = FIELDS[n as usize];
                self.message.clear();
                let label_w = (w * 2 / 5).max(320);
                match f {
                    Field::Storage => {
                        if self.storage_ok {
                            Action::None
                        } else {
                            Action::RequestStorage
                        }
                    }
                    Field::Console | Field::Chip | Field::Boot => {
                        if (x as usize) < label_w {
                            return Action::None;
                        }
                        let right = x as usize >= (label_w + w - PAD) / 2;
                        match f {
                            Field::Console => self.machine.dev = right,
                            Field::Chip => set_flag(&mut self.machine, "--mariko", right),
                            _ => self.machine.bootrom = right,
                        }
                        Action::Redraw
                    }
                    Field::SdWritable => {
                        self.machine.sd_writable = !self.machine.sd_writable;
                        Action::Redraw
                    }
                    Field::Kbd => {
                        let on = !has_flag(&self.machine, "--kbd");
                        set_flag(&mut self.machine, "--kbd", on);
                        Action::Redraw
                    }
                    Field::Old => {
                        let on = !has_flag(&self.machine, "SL_OLD=all");
                        set_flag(&mut self.machine, "SL_OLD=all", on);
                        Action::Redraw
                    }
                    Field::Extra => {
                        self.screen = Screen::Text(TextEntry { field: f, text: self.machine.extra.clone() });
                        Action::Redraw
                    }
                    _ => {
                        self.open_picker(f);
                        Action::Redraw
                    }
                }
            }
            Screen::Pick(p) => {
                let n = ((y as f32 - BAR as f32 + self.scroll) / ROW as f32).floor();
                if n < 0.0 || n as usize >= p.entries.len() {
                    return Action::None;
                }
                let (name, path, is_dir) = p.entries[n as usize].clone();
                if is_dir {
                    // ".." above a place goes back to the places.
                    let at_root = p.dir.as_ref().is_some_and(|d| self.roots.iter().any(|r| &r.1 == d));
                    p.dir = if name == ".." && (at_root || path.as_os_str().is_empty()) { None } else { Some(path) };
                    let mut p = std::mem::replace(p, Picker { field: Field::Storage, dir: None, entries: Vec::new(), error: None });
                    self.fill_picker(&mut p);
                    self.screen = Screen::Pick(p);
                    self.scroll = 0.0;
                } else {
                    let f = p.field;
                    if let Some(v) = self.file_field(f) {
                        *v = path.to_string_lossy().into_owned();
                    }
                    self.screen = Screen::Form;
                    self.scroll = 0.0;
                }
                Action::Redraw
            }
            Screen::Text(_) => Action::None,
        }
    }

    /// The back key: closes the file chooser or text entry. False on the
    /// form (the app may close).
    pub fn back(&mut self) -> bool {
        match self.screen {
            Screen::Form => false,
            Screen::Text(_) => {
                self.finish_text(false);
                true
            }
            Screen::Pick(_) => {
                self.screen = Screen::Form;
                self.scroll = 0.0;
                true
            }
        }
    }

    fn start(&mut self) -> Action {
        if self.machine.boot_file.is_empty() {
            self.message = if self.machine.bootrom { "Choose the BootROM dump first".into() } else { "Choose the boot file first".into() };
            return Action::Redraw;
        }
        Action::Start(self.machine.args())
    }
}

/// `s` cut to fit `width` pixels, with "..." in the middle.
fn shorten(s: &str, width: usize, px: f32) -> String {
    if text_width(s, px) <= width {
        return s.to_string();
    }
    let chars: Vec<char> = s.chars().collect();
    let mut keep = chars.len();
    while keep > 4 {
        keep -= 1;
        let head = keep / 3;
        let tail = keep - head;
        let t: String = chars[..head].iter().chain("...".chars().collect::<Vec<_>>().iter()).chain(chars[chars.len() - tail..].iter()).collect();
        if text_width(&t, px) <= width {
            return t;
        }
    }
    "...".into()
}

#[cfg(test)]
mod tests {
    use super::*;

    fn keys_typed(kb: &mut Keyboard, w: usize, h: usize, labels: &[K]) -> Vec<u8> {
        let mut out = Vec::new();
        for k in labels {
            let (_, _, _, r) = Keyboard::keys(w, h).into_iter().find(|e| e.2 == *k).unwrap();
            let (x, y) = (((r[0] + r[2]) / 2.0) as i32, ((r[1] + r[3]) / 2.0) as i32);
            kb.touch(Touch::Down(x, y), w, h);
            if let Some(KeyOut::Bytes(b)) = kb.touch(Touch::Up(x, y), w, h) {
                out.extend(b);
            }
        }
        out
    }

    #[test]
    fn keyboard_types_like_a_terminal() {
        let mut kb = Keyboard::default();
        let (w, h) = (1600, Keyboard::HEIGHT);
        let l = K::Ch('l', 'L');
        let s = K::Ch('s', 'S');
        assert_eq!(keys_typed(&mut kb, w, h, &[l, s, K::Space, K::Shift, K::Ch('-', '_'), K::Enter]), b"ls _\r");
        assert_eq!(keys_typed(&mut kb, w, h, &[K::Ctrl, K::Ch('c', 'C'), K::Up, K::Bksp]), b"\x03\x1b[A\x7f");
        // Shift twice locks it.
        assert_eq!(keys_typed(&mut kb, w, h, &[K::Shift, K::Shift, l, s]), b"LS");
    }

    #[test]
    fn setup_starts_with_the_chosen_files() {
        let dir = std::env::temp_dir().join(format!("sl-touchui-{}", std::process::id()));
        std::fs::create_dir_all(dir.join("dumps")).unwrap();
        std::fs::write(dir.join("dumps").join("fusee.bin"), b"x").unwrap();
        let mut s = Setup::new(Machine::default(), vec![("App folder".into(), dir.clone())]);
        let (w, h) = (1400, 720);
        let tap = |s: &mut Setup, x: i32, y: i32| {
            s.touch(Touch::Down(x, y), w, h);
            s.touch(Touch::Up(x, y), w, h)
        };
        let row_y = |f: Field| (BAR + PAD / 2 + FIELDS.iter().position(|&g| g == f).unwrap() * ROW + ROW / 2) as i32;
        // Start without a boot file: a message, no start.
        let start_x = s.bar_buttons(w)[0].1 as i32 + 5;
        assert_eq!(tap(&mut s, start_x, 30), Action::Redraw);
        assert!(!s.message.is_empty());
        // Dev unit, then the boot file through the chooser.
        tap(&mut s, (w - 60) as i32, row_y(Field::Console));
        assert!(s.machine.dev);
        tap(&mut s, 100, row_y(Field::BootFile));
        tap(&mut s, 100, (BAR + ROW / 2) as i32); // the place
        tap(&mut s, 100, (BAR + ROW + ROW / 2) as i32); // dumps/ (after ..)
        tap(&mut s, 100, (BAR + ROW + ROW / 2) as i32); // fusee.bin
        assert_eq!(s.machine.boot_file, dir.join("dumps").join("fusee.bin").to_string_lossy());
        let start_x = s.bar_buttons(w)[0].1 as i32 + 5;
        match tap(&mut s, start_x, 30) {
            Action::Start(a) => {
                assert_eq!(a[0], "rcm");
                assert!(a.contains(&"--dev".to_string()) && a.contains(&"--window".to_string()));
            }
            a => panic!("{:?}", a),
        }
        let _ = std::fs::remove_dir_all(&dir);
    }

    /// SL_TOUCHUI_PNG=<dir>: write the screens as pictures (to look at).
    #[test]
    fn screens_render() {
        let (w, h) = (1600, 720);
        let mut m = Machine::default();
        m.rawnand = "/storage/emulated/0/switch/rawnand.bin".into();
        m.keys = "/storage/emulated/0/switch/prod.keys".into();
        let mut s = Setup::new(m, vec![("App folder".into(), std::env::temp_dir())]);
        s.demo = Some(vec!["rcm".into()]);
        let mut rgb = vec![0u8; w * h * 3];
        s.draw(&mut rgb, w, h);
        let out = std::env::var_os("SL_TOUCHUI_PNG").map(PathBuf::from);
        if let Some(d) = &out {
            std::fs::write(d.join("setup.png"), crate::png::encode_rgb(w as u32, h as u32, &rgb)).unwrap();
        }
        s.open_picker(Field::Keys);
        s.draw(&mut rgb, w, h);
        if let Some(d) = &out {
            std::fs::write(d.join("picker.png"), crate::png::encode_rgb(w as u32, h as u32, &rgb)).unwrap();
        }
        s.screen = Screen::Text(TextEntry { field: Field::Extra, text: "--fresh".into() });
        s.draw(&mut rgb, w, h);
        if let Some(d) = &out {
            std::fs::write(d.join("text.png"), crate::png::encode_rgb(w as u32, h as u32, &rgb)).unwrap();
        }
    }
}
