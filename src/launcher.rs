//! The machine manager (`switch-lle-launcher`): a separate program in the
//! style of a virtual machine manager. Machines (a name plus the console
//! data and options to boot with) are listed on the left, the selected
//! one's settings are shown on the right; a toolbar creates, edits,
//! removes, starts and stops them. Each started machine is its own
//! `switch-lle` process (next to the launcher), with its output in the
//! machine's log file.
//!
//! Machines live in one folder each under `%APPDATA%\switch-lle\machines`
//! (Windows) or `~/.config/switch-lle/machines` (SL_LAUNCHER_DIR=<dir>
//! picks another), as `machine.cfg` (key = value lines) and `log.txt`.
//! File paths are kept as entered, relative to the machine's working
//! folder.
//!
//! Drawn in software into the emulator's own window (`crate::window`) with
//! the menu bar's canvas (`crate::menubar`).

use crate::menubar::{text_width, Canvas};
use crate::window::{Event, Window};
use std::collections::HashMap;
use std::path::{Path, PathBuf};

const W: usize = 1120;
const H: usize = 700;
const TOOLBAR: usize = 74;
const STATUS: usize = 28;
const LIST_W: usize = 300;
const ROW_H: usize = 66;

const BG: [u8; 3] = [0xf3, 0xf4, 0xf6];
const PANEL: [u8; 3] = [0xff, 0xff, 0xff];
const LINE: [u8; 3] = [0xdc, 0xdf, 0xe4];
const TEXT: [u8; 3] = [0x1f, 0x23, 0x29];
const DIM: [u8; 3] = [0x6b, 0x72, 0x80];
const FAINT: [u8; 3] = [0xa3, 0xa9, 0xb3];
const ACCENT: [u8; 3] = [0x25, 0x6f, 0xd0];
const SELECT: [u8; 3] = [0xdd, 0xea, 0xfb];
const HOVER: [u8; 3] = [0xec, 0xf0, 0xf5];
const GREEN: [u8; 3] = [0x1f, 0x9d, 0x55];
const RED: [u8; 3] = [0xd2, 0x3f, 0x3f];
const CARD_HEAD: [u8; 3] = [0xf7, 0xf8, 0xfa];

/// A machine: what `switch-lle` is started with.
#[derive(Clone, Default, Debug, PartialEq)]
pub struct Machine {
    pub name: String,
    /// Development unit (`--dev`).
    pub dev: bool,
    /// Cold boot from a BootROM dump instead of running an RCM payload.
    pub bootrom: bool,
    pub boot_file: String,
    pub keys: String,
    pub fuses: String,
    pub boot0: String,
    pub boot1: String,
    pub rawnand: String,
    pub sd: String,
    pub sd_writable: bool,
    /// Working folder: relative paths are relative to it.
    pub folder: String,
    /// Further command line options, as typed.
    pub extra: String,
}

impl Machine {
    /// The emulator's command line for this machine.
    pub fn args(&self) -> Vec<String> {
        let mut a = vec![if self.bootrom { "bootrom" } else { "rcm" }.to_string(), self.boot_file.clone()];
        for (opt, v) in [("--sd", &self.sd), ("--boot0", &self.boot0), ("--boot1", &self.boot1), ("--rawnand", &self.rawnand), ("--keys", &self.keys), ("--fuses", &self.fuses)] {
            if !v.is_empty() {
                a.push(opt.into());
                a.push(v.clone());
            }
        }
        if self.sd_writable && !self.sd.is_empty() {
            a.push("--sd-writable".into());
        }
        if self.dev {
            a.push("--dev".into());
        }
        a.extend(split_command(&self.extra));
        if !a.iter().any(|x| x == "--window") {
            a.push("--window".into());
        }
        a
    }

    /// Take over what a `switch-lle` command line sets (the program name
    /// and output redirections may be part of it).
    pub fn import(&mut self, command: &str) {
        let toks = split_command(command);
        let mut it = toks.into_iter().peekable();
        let mut extra: Vec<String> = Vec::new();
        let mut boot_next = false;
        let (mut sd, mut writable, mut dev, mut mode) = (None, false, false, None);
        while let Some(t) = it.next() {
            let lower = t.to_ascii_lowercase();
            if lower.ends_with("switch-lle") || lower.ends_with("switch-lle.exe") {
                continue;
            }
            // Redirections: "2>log.txt", "> out", "2>&1".
            if t.starts_with('>') || t.starts_with("1>") || t.starts_with("2>") {
                if matches!(t.as_str(), ">" | "1>" | "2>" | ">>" | "2>>") {
                    it.next();
                }
                continue;
            }
            if boot_next {
                self.boot_file = t;
                boot_next = false;
                continue;
            }
            match t.as_str() {
                "rcm" | "bootrom" if mode.is_none() => {
                    mode = Some(t == "bootrom");
                    boot_next = true;
                }
                "--sd" => sd = it.next(),
                "--boot0" => self.boot0 = it.next().unwrap_or_default(),
                "--boot1" => self.boot1 = it.next().unwrap_or_default(),
                "--rawnand" => self.rawnand = it.next().unwrap_or_default(),
                "--keys" => self.keys = it.next().unwrap_or_default(),
                "--fuses" => self.fuses = it.next().unwrap_or_default(),
                "--sd-writable" => writable = true,
                "--dev" => dev = true,
                "--window" => {}
                _ => extra.push(t),
            }
        }
        if let Some(m) = mode {
            self.bootrom = m;
        }
        if let Some(s) = sd {
            self.sd = s;
        }
        self.sd_writable = writable;
        self.dev = dev;
        self.extra = join_command(&extra);
    }

    pub fn to_cfg(&self) -> String {
        let b = |v: bool| if v { "1" } else { "0" };
        format!(
            "# switch-lle machine (written by switch-lle-launcher)\nname = {}\ndev = {}\nmode = {}\nboot_file = {}\nkeys = {}\nfuses = {}\nboot0 = {}\nboot1 = {}\nrawnand = {}\nsd = {}\nsd_writable = {}\nfolder = {}\nextra = {}\n",
            self.name,
            b(self.dev),
            if self.bootrom { "bootrom" } else { "rcm" },
            self.boot_file,
            self.keys,
            self.fuses,
            self.boot0,
            self.boot1,
            self.rawnand,
            self.sd,
            b(self.sd_writable),
            self.folder,
            self.extra
        )
    }

    pub fn from_cfg(s: &str) -> Machine {
        let mut m = Machine::default();
        for line in s.lines() {
            let line = line.trim();
            if line.starts_with('#') {
                continue;
            }
            let Some((k, v)) = line.split_once('=') else { continue };
            let v = v.trim().to_string();
            match k.trim() {
                "name" => m.name = v,
                "dev" => m.dev = v == "1",
                "mode" => m.bootrom = v == "bootrom",
                "boot_file" => m.boot_file = v,
                "keys" => m.keys = v,
                "fuses" => m.fuses = v,
                "boot0" => m.boot0 = v,
                "boot1" => m.boot1 = v,
                "rawnand" => m.rawnand = v,
                "sd" => m.sd = v,
                "sd_writable" => m.sd_writable = v == "1",
                "folder" => m.folder = v,
                "extra" => m.extra = v,
                _ => {}
            }
        }
        m
    }

    /// The files a running machine writes to (or holds), which another
    /// running machine must not use.
    fn exclusive_files(&self) -> Vec<PathBuf> {
        let mut v: Vec<&String> = vec![&self.boot0, &self.boot1, &self.rawnand];
        if self.sd_writable {
            v.push(&self.sd);
        }
        v.into_iter().filter(|s| !s.is_empty()).map(|s| self.resolve(s)).collect()
    }

    fn resolve(&self, p: &str) -> PathBuf {
        let p = Path::new(p);
        let full = if p.is_absolute() || self.folder.is_empty() { p.to_path_buf() } else { Path::new(&self.folder).join(p) };
        std::fs::canonicalize(&full).unwrap_or(full)
    }

    /// A path picked in a file dialog, relative to the working folder when
    /// it is inside it.
    fn relative(&self, p: &Path) -> String {
        if !self.folder.is_empty() {
            if let Ok(r) = p.strip_prefix(&self.folder) {
                return r.to_string_lossy().into_owned();
            }
        }
        p.to_string_lossy().into_owned()
    }
}

/// Split a command line into words: spaces separate, double quotes group
/// (backslashes stay as they are, for Windows paths).
pub fn split_command(s: &str) -> Vec<String> {
    let mut out = Vec::new();
    let mut cur = String::new();
    let (mut quoted, mut any) = (false, false);
    for c in s.chars() {
        match c {
            '"' => {
                quoted = !quoted;
                any = true;
            }
            c if c.is_whitespace() && !quoted => {
                if any || !cur.is_empty() {
                    out.push(std::mem::take(&mut cur));
                }
                any = false;
            }
            c => cur.push(c),
        }
    }
    if any || !cur.is_empty() {
        out.push(cur);
    }
    out
}

fn join_command(words: &[String]) -> String {
    words.iter().map(|w| if w.is_empty() || w.contains(char::is_whitespace) { format!("\"{}\"", w) } else { w.clone() }).collect::<Vec<_>>().join(" ")
}

/// Where machines are kept.
pub fn machines_root() -> PathBuf {
    if let Some(d) = std::env::var_os("SL_LAUNCHER_DIR") {
        return PathBuf::from(d);
    }
    if cfg!(windows) {
        if let Some(a) = std::env::var_os("APPDATA") {
            return Path::new(&a).join("switch-lle").join("machines");
        }
    }
    if let Some(x) = std::env::var_os("XDG_CONFIG_HOME") {
        return Path::new(&x).join("switch-lle").join("machines");
    }
    let home = std::env::var_os("HOME").or_else(|| std::env::var_os("USERPROFILE")).unwrap_or_default();
    Path::new(&home).join(".config").join("switch-lle").join("machines")
}

/// A folder name for a machine name.
fn folder_name(name: &str) -> String {
    let s: String = name.chars().map(|c| if c.is_alphanumeric() || " -_.()".contains(c) { c } else { '_' }).collect();
    let s = s.trim().trim_end_matches('.').to_string();
    if s.is_empty() { "machine".into() } else { s }
}

struct Entry {
    m: Machine,
    dir: PathBuf,
}

fn load_machines(root: &Path) -> Vec<Entry> {
    let mut v: Vec<Entry> = std::fs::read_dir(root)
        .into_iter()
        .flatten()
        .flatten()
        .filter_map(|e| {
            let dir = e.path();
            let s = std::fs::read_to_string(dir.join("machine.cfg")).ok()?;
            let mut m = Machine::from_cfg(&s);
            if m.name.is_empty() {
                m.name = e.file_name().to_string_lossy().into_owned();
            }
            Some(Entry { m, dir })
        })
        .collect();
    v.sort_by_key(|e| e.m.name.to_lowercase());
    v
}

fn save_machine(e: &Entry) -> std::io::Result<()> {
    std::fs::create_dir_all(&e.dir)?;
    std::fs::write(e.dir.join("machine.cfg"), e.m.to_cfg())
}

/// The emulator program next to the launcher.
fn emulator_exe() -> PathBuf {
    let name = if cfg!(windows) { "switch-lle.exe" } else { "switch-lle" };
    std::env::current_exe().ok().and_then(|p| p.parent().map(|d| d.join(name))).unwrap_or_else(|| PathBuf::from(name))
}

/// Open a file with the system's viewer (the log).
fn open_with_system(p: &Path) {
    let r = if cfg!(windows) {
        std::process::Command::new("notepad.exe").arg(p).spawn()
    } else {
        std::process::Command::new("xdg-open").arg(p).spawn()
    };
    if let Err(e) = r {
        crate::warn!("launcher: cannot open {}: {}", p.display(), e);
    }
}

// ---------------------------------------------------------------------
// Settings fields

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
enum F {
    Name,
    Dev,
    Folder,
    BootMode,
    BootFile,
    Keys,
    Fuses,
    Boot0,
    Boot1,
    Rawnand,
    Sd,
    SdWritable,
    Extra,
    Import,
}

enum Kind {
    Text,
    File,
    Choice(&'static [&'static str]),
    Toggle,
}

const CATEGORIES: [(&str, &str, &[F]); 4] = [
    ("General", "Name, console type and working folder", &[F::Name, F::Dev, F::Folder]),
    ("System", "How the console boots", &[F::BootMode, F::BootFile, F::Keys, F::Fuses]),
    ("Storage", "eMMC dumps and SD card", &[F::Boot0, F::Boot1, F::Rawnand, F::Sd, F::SdWritable]),
    ("Advanced", "Other emulator options", &[F::Extra, F::Import]),
];

impl F {
    fn label(self, m: &Machine) -> &'static str {
        match self {
            F::Name => "Name",
            F::Dev => "Console type",
            F::Folder => "Working folder",
            F::BootMode => "Boot",
            F::BootFile if m.bootrom => "BootROM dump",
            F::BootFile => "RCM payload",
            F::Keys => "Keys file",
            F::Fuses => "Fuses",
            F::Boot0 => "BOOT0",
            F::Boot1 => "BOOT1",
            F::Rawnand => "rawnand",
            F::Sd => "SD card image",
            F::SdWritable => "SD card writable",
            F::Extra => "Extra options",
            F::Import => "Import command",
        }
    }

    fn kind(self) -> Kind {
        match self {
            F::Name | F::Folder | F::Extra | F::Import => Kind::Text,
            F::Dev => Kind::Choice(&["Retail", "Development unit"]),
            F::BootMode => Kind::Choice(&["RCM payload", "BootROM"]),
            F::SdWritable => Kind::Toggle,
            _ => Kind::File,
        }
    }

    fn placeholder(self) -> &'static str {
        match self {
            F::Folder => "folder the paths below are relative to",
            F::BootFile => "e.g. fusee.bin (required)",
            F::Keys => "prod.keys / dev.keys (optional)",
            F::Fuses => "fuse dump (optional)",
            F::Boot0 | F::Boot1 | F::Rawnand => "your eMMC dump (optional)",
            F::Sd => "SD card image (optional)",
            F::Extra => "e.g. --fresh --gamecard game.xci",
            F::Import => "paste a switch-lle command line, then press Enter",
            _ => "",
        }
    }

    fn text<'a>(self, m: &'a mut Machine) -> Option<&'a mut String> {
        Some(match self {
            F::Name => &mut m.name,
            F::Folder => &mut m.folder,
            F::BootFile => &mut m.boot_file,
            F::Keys => &mut m.keys,
            F::Fuses => &mut m.fuses,
            F::Boot0 => &mut m.boot0,
            F::Boot1 => &mut m.boot1,
            F::Rawnand => &mut m.rawnand,
            F::Sd => &mut m.sd,
            F::Extra => &mut m.extra,
            _ => return None,
        })
    }

    fn choice(self, m: &Machine) -> usize {
        match self {
            F::Dev => m.dev as usize,
            F::BootMode => m.bootrom as usize,
            _ => 0,
        }
    }

    fn set_choice(self, m: &mut Machine, i: usize) {
        match self {
            F::Dev => m.dev = i == 1,
            F::BootMode => m.bootrom = i == 1,
            _ => {}
        }
    }
}

// ---------------------------------------------------------------------
// UI state

struct Edit {
    field: F,
    text: String,
    /// Caret position in characters.
    caret: usize,
}

struct Settings {
    draft: Machine,
    /// Index of the machine being edited; None: a new one.
    index: Option<usize>,
    cat: usize,
    error: String,
}

enum Modal {
    None,
    Settings(Settings),
    Remove(usize),
}

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
enum Hit {
    Tool(usize),
    Machine(usize),
    Card(usize),
    Category(usize),
    /// A field's main area.
    Field(F),
    /// A field's browse button.
    Browse(F),
    /// A field's clear button.
    Clear(F),
    /// Option `i` of a choice field.
    Option(F, usize),
    Ok,
    Cancel,
    RemoveYes,
    Nothing,
}

const TOOLS: [&str; 6] = ["New", "Settings", "Remove", "Start", "Stop", "Log"];

struct Ui {
    root: PathBuf,
    machines: Vec<Entry>,
    selected: Option<usize>,
    running: HashMap<PathBuf, std::process::Child>,
    /// Exit messages of machines that stopped by themselves.
    exited: HashMap<PathBuf, String>,
    modal: Modal,
    edit: Option<Edit>,
    hover: Hit,
    status: String,
    shift: bool,
    ctrl: bool,
}

/// Rectangles, as (x0, y0, x1, y1).
type R = (usize, usize, usize, usize);

fn inside(r: R, x: i32, y: i32) -> bool {
    x >= r.0 as i32 && x < r.2 as i32 && y >= r.1 as i32 && y < r.3 as i32
}

fn tool_rect(i: usize) -> R {
    let x = 12 + i * 84 + if i >= 3 { 18 } else { 0 } + if i >= 5 { 18 } else { 0 };
    (x, 8, x + 78, TOOLBAR - 8)
}

fn row_rect(i: usize) -> R {
    let y = TOOLBAR + 8 + i * ROW_H;
    (8, y, LIST_W - 8, y + ROW_H - 4)
}

/// The details pane's cards: (category, rect).
fn card_rects(m: &Machine) -> [(usize, R); 4] {
    let x0 = LIST_W + 20;
    let mid = x0 + (W - x0 - 20) / 2;
    let top = TOOLBAR + 70;
    let rows = |c: usize| details(m, c).len();
    let h = |c: usize| 40 + rows(c) * 26 + 10;
    let (g, s) = (h(0), h(1));
    let (st, a) = (h(2), h(3));
    [
        (0, (x0, top, mid - 10, top + g)),
        (1, (x0, top + g + 16, mid - 10, top + g + 16 + s)),
        (2, (mid + 10, top, W - 20, top + st)),
        (3, (mid + 10, top + st + 16, W - 20, top + st + 16 + a)),
    ]
}

/// The (label, value) rows shown for category `c` in the details pane.
fn details(m: &Machine, c: usize) -> Vec<(&'static str, String)> {
    let or = |s: &str, d: &str| if s.is_empty() { d.to_string() } else { s.to_string() };
    match c {
        0 => vec![("Name", m.name.clone()), ("Console", if m.dev { "Development unit".into() } else { "Retail".into() }), ("Folder", or(&m.folder, "(launcher folder)"))],
        1 => vec![
            ("Boot", if m.bootrom { "BootROM (cold boot)".into() } else { "RCM payload".into() }),
            (if m.bootrom { "BootROM" } else { "Payload" }, or(&m.boot_file, "(not set)")),
            ("Keys", or(&m.keys, "(none)")),
            ("Fuses", or(&m.fuses, "(none)")),
        ],
        2 => vec![
            ("BOOT0", or(&m.boot0, "(none)")),
            ("BOOT1", or(&m.boot1, "(none)")),
            ("rawnand", or(&m.rawnand, "(none)")),
            ("SD card", if m.sd.is_empty() { "(none)".into() } else { format!("{}{}", m.sd, if m.sd_writable { "  (writable)" } else { "  (read-only)" }) }),
        ],
        _ => vec![("Options", or(&m.extra, "(none)"))],
    }
}

const DLG_W: usize = 860;
const DLG_H: usize = 560;

fn dialog_rect() -> R {
    let (x, y) = ((W - DLG_W) / 2, (H - DLG_H) / 2);
    (x, y, x + DLG_W, y + DLG_H)
}

fn category_rect(i: usize) -> R {
    let d = dialog_rect();
    let y = d.1 + 60 + i * 44;
    (d.0 + 10, y, d.0 + 190, y + 38)
}

/// A settings field's row: (label y centre, box rect).
fn field_rect(i: usize) -> (f32, R) {
    let d = dialog_rect();
    let y = d.1 + 104 + i * 62;
    (y as f32 + 15.0, (d.0 + 360, y, d.2 - 24, y + 32))
}

fn button_rects() -> (R, R) {
    let d = dialog_rect();
    let ok = (d.2 - 24 - 100, d.3 - 52, d.2 - 24, d.3 - 18);
    let cancel = (ok.0 - 112, ok.1, ok.0 - 12, ok.3);
    (ok, cancel)
}

fn remove_rect() -> R {
    let (w, h) = (480, 190);
    let (x, y) = ((W - w) / 2, (H - h) / 2);
    (x, y, x + w, y + h)
}

fn remove_buttons() -> (R, R) {
    let d = remove_rect();
    let yes = (d.2 - 20 - 110, d.3 - 52, d.2 - 20, d.3 - 18);
    let no = (yes.0 - 112, yes.1, yes.0 - 12, yes.3);
    (yes, no)
}

/// Shorten `s` with an ellipsis to fit `w` pixels at `px`; with `tail`,
/// keep the end (paths).
fn fit(s: &str, w: usize, px: f32, tail: bool) -> String {
    if text_width(s, px) <= w {
        return s.to_string();
    }
    let chars: Vec<char> = s.chars().collect();
    for n in (0..chars.len()).rev() {
        let t: String = if tail { std::iter::once('…').chain(chars[chars.len() - n..].iter().copied()).collect() } else { chars[..n].iter().copied().chain(std::iter::once('…')).collect() };
        if text_width(&t, px) <= w {
            return t;
        }
    }
    String::new()
}

impl Ui {
    fn sel(&self) -> Option<&Entry> {
        self.selected.and_then(|i| self.machines.get(i))
    }

    fn is_running(&self, i: usize) -> bool {
        self.machines.get(i).is_some_and(|e| self.running.contains_key(&e.dir))
    }

    fn tool_enabled(&self, t: usize) -> bool {
        let modal = !matches!(self.modal, Modal::None);
        if modal {
            return false;
        }
        match t {
            0 => true,
            1 | 2 => self.selected.is_some_and(|i| !self.is_running(i)),
            3 => self.selected.is_some_and(|i| !self.is_running(i)),
            4 => self.selected.is_some_and(|i| self.is_running(i)),
            _ => self.sel().is_some_and(|e| e.dir.join("log.txt").exists()),
        }
    }

    /// Check on started machines.
    fn reap(&mut self) -> bool {
        let mut changed = false;
        let mut done = Vec::new();
        for (dir, c) in self.running.iter_mut() {
            if let Ok(Some(st)) = c.try_wait() {
                done.push((dir.clone(), st));
            }
        }
        for (dir, st) in done {
            self.running.remove(&dir);
            let name = self.machines.iter().find(|e| e.dir == dir).map_or(String::new(), |e| e.m.name.clone());
            let msg = if st.success() { "Powered off".to_string() } else { format!("Aborted ({})", st.code().map_or("killed".into(), |c| format!("exit code {}", c))) };
            if !st.success() {
                self.status = format!("'{}' stopped: {}. The log has the details.", name, msg);
            }
            self.exited.insert(dir, msg);
            changed = true;
        }
        changed
    }

    fn start(&mut self, i: usize) {
        let e = &self.machines[i];
        let m = &e.m;
        if m.boot_file.is_empty() {
            self.status = format!("'{}' has no {} yet: open Settings → System.", m.name, if m.bootrom { "BootROM dump" } else { "RCM payload" });
            return;
        }
        let mine = m.exclusive_files();
        for (dir, _) in self.running.iter() {
            if let Some(o) = self.machines.iter().find(|x| &x.dir == dir) {
                let theirs = o.m.exclusive_files();
                let mut shared = mine.iter().filter(|f| theirs.contains(f)).map(|f| f.display().to_string());
                if let Some(f) = shared.next() {
                    self.status = format!("'{}' is running and uses {} too: stop it first.", o.m.name, f);
                    return;
                }
            }
        }
        let missing = [&m.boot_file, &m.boot0, &m.boot1, &m.rawnand, &m.sd, &m.keys, &m.fuses]
            .into_iter()
            .filter(|s| !s.is_empty())
            .find(|s| !m.resolve(s).exists() && !Path::new(&format!("{}.00", m.resolve(s).display())).exists());
        if let Some(f) = missing {
            self.status = format!("'{}': {} not found.", m.name, f);
            return;
        }
        let exe = emulator_exe();
        let log_path = e.dir.join("log.txt");
        let log = match std::fs::File::create(&log_path) {
            Ok(f) => f,
            Err(err) => {
                self.status = format!("Cannot write {}: {}", log_path.display(), err);
                return;
            }
        };
        let mut cmd = std::process::Command::new(&exe);
        cmd.args(m.args()).stdin(std::process::Stdio::null()).stderr(log.try_clone().map_or(std::process::Stdio::null(), Into::into)).stdout(log);
        if !m.folder.is_empty() {
            cmd.current_dir(&m.folder);
        }
        #[cfg(windows)]
        {
            use std::os::windows::process::CommandExt;
            // CREATE_NO_WINDOW: no console window next to the emulator's.
            cmd.creation_flags(0x0800_0000);
        }
        match cmd.spawn() {
            Ok(c) => {
                self.status = format!("Started '{}'. Its output goes to {}.", m.name, log_path.display());
                let dir = e.dir.clone();
                self.exited.remove(&dir);
                self.running.insert(dir, c);
            }
            Err(err) => self.status = format!("Cannot start {}: {}", exe.display(), err),
        }
    }

    fn stop(&mut self, i: usize) {
        let dir = self.machines[i].dir.clone();
        if let Some(mut c) = self.running.remove(&dir) {
            let _ = c.kill();
            let _ = c.wait();
            self.exited.insert(dir, "Powered off".into());
            self.status = format!("Stopped '{}'.", self.machines[i].m.name);
        }
    }

    fn open_settings(&mut self, index: Option<usize>, cat: usize) {
        let draft = match index {
            Some(i) => self.machines[i].m.clone(),
            None => {
                let mut n = 1;
                let name = loop {
                    let c = if n == 1 { "New Switch".to_string() } else { format!("New Switch {}", n) };
                    if !self.machines.iter().any(|e| e.m.name.eq_ignore_ascii_case(&c)) {
                        break c;
                    }
                    n += 1;
                };
                let folder = std::env::current_dir().map(|d| d.to_string_lossy().into_owned()).unwrap_or_default();
                Machine { name, folder, ..Default::default() }
            }
        };
        self.modal = Modal::Settings(Settings { draft, index, cat, error: String::new() });
        self.edit = None;
    }

    /// OK in the settings dialog: check and save.
    fn commit_settings(&mut self) {
        self.finish_edit(true);
        let Modal::Settings(s) = &mut self.modal else { return };
        let d = &mut s.draft;
        d.name = d.name.trim().to_string();
        if d.name.is_empty() {
            s.error = "The machine needs a name.".into();
            s.cat = 0;
            return;
        }
        if self.machines.iter().enumerate().any(|(i, e)| Some(i) != s.index && e.m.name.eq_ignore_ascii_case(&d.name)) {
            s.error = format!("There is already a machine called '{}'.", d.name);
            s.cat = 0;
            return;
        }
        let new_dir = self.root.join(folder_name(&d.name));
        let result = match s.index {
            Some(i) => {
                let old = self.machines[i].dir.clone();
                if old != new_dir {
                    if new_dir.exists() {
                        s.error = format!("{} exists already.", new_dir.display());
                        return;
                    }
                    if let Err(e) = std::fs::rename(&old, &new_dir) {
                        s.error = format!("Cannot rename the machine's folder: {}", e);
                        return;
                    }
                }
                self.machines[i] = Entry { m: d.clone(), dir: new_dir.clone() };
                save_machine(&self.machines[i])
            }
            None => {
                let mut dir = new_dir.clone();
                let mut n = 2;
                while dir.exists() {
                    dir = self.root.join(format!("{} {}", folder_name(&d.name), n));
                    n += 1;
                }
                self.machines.push(Entry { m: d.clone(), dir: dir.clone() });
                save_machine(self.machines.last().unwrap())
            }
        };
        if let Err(e) = result {
            s.error = format!("Cannot save: {}", e);
            return;
        }
        let name = d.name.clone();
        self.machines.sort_by_key(|e| e.m.name.to_lowercase());
        self.selected = self.machines.iter().position(|e| e.m.name == name);
        self.status = format!("Saved '{}'.", name);
        self.modal = Modal::None;
    }

    fn remove(&mut self, i: usize) {
        let e = self.machines.remove(i);
        // Only the launcher's own files: never the dumps it points to.
        let _ = std::fs::remove_file(e.dir.join("machine.cfg"));
        let _ = std::fs::remove_file(e.dir.join("log.txt"));
        let _ = std::fs::remove_dir(&e.dir);
        self.status = format!("Removed '{}' (its dumps and SD image are untouched).", e.m.name);
        self.selected = if self.machines.is_empty() { None } else { Some(i.min(self.machines.len() - 1)) };
        self.modal = Modal::None;
    }

    // -- text editing

    fn begin_edit(&mut self, f: F) {
        self.finish_edit(true);
        let Modal::Settings(s) = &mut self.modal else { return };
        let text = if f == F::Import { String::new() } else { f.text(&mut s.draft).map(|t| t.clone()).unwrap_or_default() };
        let caret = text.chars().count();
        self.edit = Some(Edit { field: f, text, caret });
    }

    /// End text editing, keeping the text (`keep`) or not.
    fn finish_edit(&mut self, keep: bool) {
        let Some(ed) = self.edit.take() else { return };
        let Modal::Settings(s) = &mut self.modal else { return };
        if !keep {
            return;
        }
        if ed.field == F::Import {
            if !ed.text.trim().is_empty() {
                let name = s.draft.name.clone();
                let folder = s.draft.folder.clone();
                s.draft = Machine { name, folder, ..Default::default() };
                s.draft.import(&ed.text);
                s.error = "Imported: check the other pages, then press OK.".into();
            }
        } else if let Some(t) = ed.field.text(&mut s.draft) {
            *t = ed.text.trim().to_string();
        }
    }

    fn insert(&mut self, s: &str) {
        if let Some(ed) = &mut self.edit {
            let s: String = s.chars().filter(|c| !c.is_control()).collect();
            let at = ed.text.char_indices().nth(ed.caret).map_or(ed.text.len(), |(i, _)| i);
            ed.text.insert_str(at, &s);
            ed.caret += s.chars().count();
        }
    }

    fn paste(&mut self, win: &Window) {
        #[cfg(windows)]
        let t = win.clipboard_text();
        #[cfg(not(windows))]
        let t = {
            let _ = win;
            ["wl-paste --no-newline", "xclip -o -selection clipboard", "xsel -ob"].iter().find_map(|c| {
                let mut p = c.split(' ');
                let out = std::process::Command::new(p.next()?).args(p).output().ok()?;
                out.status.success().then(|| String::from_utf8_lossy(&out.stdout).into_owned())
            })
        };
        if let Some(t) = t {
            self.insert(&t.replace(['\r', '\n'], " "));
        }
    }

    /// A key for the text being edited. True: used.
    fn edit_key(&mut self, keycode: u8, win: &Window) -> bool {
        let Some(ed) = &mut self.edit else { return false };
        let n = ed.text.chars().count();
        match keycode {
            22 => {
                if ed.caret > 0 {
                    let i = ed.text.char_indices().nth(ed.caret - 1).unwrap().0;
                    ed.text.remove(i);
                    ed.caret -= 1;
                }
            }
            119 => {
                if ed.caret < n {
                    let i = ed.text.char_indices().nth(ed.caret).unwrap().0;
                    ed.text.remove(i);
                }
            }
            113 => ed.caret = ed.caret.saturating_sub(1),
            114 => ed.caret = (ed.caret + 1).min(n),
            110 => ed.caret = 0,
            115 => ed.caret = n,
            36 | 104 | 23 => self.finish_edit(true),
            9 => self.finish_edit(false),
            55 if self.ctrl => self.paste(win),
            _ => {
                // X11 has no character events: a US layout.
                #[cfg(not(windows))]
                if !self.ctrl {
                    if let Some(c) = us_char(keycode, self.shift) {
                        self.insert(&c.to_string());
                    }
                }
                return !cfg!(windows) && us_char(keycode, false).is_some();
            }
        }
        true
    }

    // -- hit testing

    fn hit(&self, x: i32, y: i32) -> Hit {
        match &self.modal {
            Modal::Remove(_) => {
                let (yes, no) = remove_buttons();
                return if inside(yes, x, y) { Hit::RemoveYes } else if inside(no, x, y) { Hit::Cancel } else { Hit::Nothing };
            }
            Modal::Settings(s) => {
                let (ok, cancel) = button_rects();
                if inside(ok, x, y) {
                    return Hit::Ok;
                }
                if inside(cancel, x, y) {
                    return Hit::Cancel;
                }
                for i in 0..CATEGORIES.len() {
                    if inside(category_rect(i), x, y) {
                        return Hit::Category(i);
                    }
                }
                for (i, &f) in CATEGORIES[s.cat].2.iter().enumerate() {
                    let (_, r) = field_rect(i);
                    if !inside(r, x, y) {
                        continue;
                    }
                    return match f.kind() {
                        Kind::Choice(opts) => {
                            let w = (r.2 - r.0) / opts.len();
                            Hit::Option(f, ((x as usize - r.0) / w).min(opts.len() - 1))
                        }
                        Kind::File if x as usize >= r.2 - 32 => Hit::Clear(f),
                        Kind::File if x as usize >= r.2 - 32 - 84 => Hit::Browse(f),
                        _ => Hit::Field(f),
                    };
                }
                return Hit::Nothing;
            }
            Modal::None => {}
        }
        for t in 0..TOOLS.len() {
            if inside(tool_rect(t), x, y) {
                return Hit::Tool(t);
            }
        }
        for i in 0..self.machines.len() {
            if inside(row_rect(i), x, y) {
                return Hit::Machine(i);
            }
        }
        if let Some(e) = self.sel() {
            for (c, r) in card_rects(&e.m) {
                if inside((r.0, r.1, r.2, r.1 + 36), x, y) {
                    return Hit::Card(c);
                }
            }
        }
        Hit::Nothing
    }

    fn click(&mut self, x: i32, y: i32, win: &Window) {
        let h = self.hit(x, y);
        // A click anywhere but the field being edited ends the editing.
        if self.edit.as_ref().is_some_and(|e| h != Hit::Field(e.field)) {
            self.finish_edit(true);
        }
        match h {
            Hit::Tool(t) if self.tool_enabled(t) => match t {
                0 => self.open_settings(None, 0),
                1 => self.open_settings(self.selected, 0),
                2 => self.modal = Modal::Remove(self.selected.unwrap()),
                3 => self.start(self.selected.unwrap()),
                4 => self.stop(self.selected.unwrap()),
                _ => open_with_system(&self.sel().unwrap().dir.join("log.txt")),
            },
            Hit::Machine(i) => self.selected = Some(i),
            Hit::Card(c) => {
                if let Some(i) = self.selected.filter(|&i| !self.is_running(i)) {
                    self.open_settings(Some(i), c);
                } else {
                    self.status = "Stop the machine to change its settings.".into();
                }
            }
            Hit::Category(c) => {
                if let Modal::Settings(s) = &mut self.modal {
                    s.cat = c;
                }
            }
            Hit::Option(f, i) => {
                if let Modal::Settings(s) = &mut self.modal {
                    f.set_choice(&mut s.draft, i);
                }
            }
            Hit::Field(F::SdWritable) => {
                if let Modal::Settings(s) = &mut self.modal {
                    s.draft.sd_writable = !s.draft.sd_writable;
                }
            }
            Hit::Field(f) => {
                if self.edit.as_ref().map(|e| e.field) != Some(f) {
                    self.begin_edit(f);
                }
            }
            Hit::Clear(f) => {
                if let Modal::Settings(s) = &mut self.modal {
                    if let Some(t) = f.text(&mut s.draft) {
                        t.clear();
                    }
                }
            }
            Hit::Browse(f) => self.browse(f, win),
            Hit::Ok => self.commit_settings(),
            Hit::Cancel => {
                self.edit = None;
                self.modal = Modal::None;
            }
            Hit::RemoveYes => {
                if let Modal::Remove(i) = self.modal {
                    self.remove(i);
                }
            }
            _ => {}
        }
    }

    fn browse(&mut self, f: F, win: &Window) {
        let Modal::Settings(s) = &mut self.modal else { return };
        let start = (!s.draft.folder.is_empty()).then(|| PathBuf::from(&s.draft.folder));
        let title = format!("Choose the {}", f.label(&s.draft));
        match pick_file(win, &title, start.as_deref()) {
            Picked::File(p) => {
                let rel = s.draft.relative(&p);
                if let Some(t) = f.text(&mut s.draft) {
                    *t = rel;
                }
            }
            Picked::Cancelled => {}
            // No file dialog on this system: type the path.
            Picked::Unavailable => self.begin_edit(f),
        }
    }

    // -- drawing

    fn draw(&self, rgb: &mut [u8]) {
        let mut cv = Canvas { rgb, width: W };
        cv.fill(0, W, 0, H, BG);
        self.draw_toolbar(&mut cv);
        self.draw_list(&mut cv);
        self.draw_details(&mut cv);
        // Status bar.
        cv.fill(0, W, H - STATUS, H, [0xe9, 0xeb, 0xee]);
        cv.fill(0, W, H - STATUS, H - STATUS + 1, LINE);
        let st = if self.status.is_empty() { format!("{} machine(s) in {}", self.machines.len(), self.root.display()) } else { self.status.clone() };
        cv.text(12, (H - STATUS / 2) as f32, &fit(&st, W - 24, 13.0, false), 13.0, DIM);
        match &self.modal {
            Modal::Settings(s) => self.draw_settings(&mut cv, s),
            Modal::Remove(i) => self.draw_remove(&mut cv, *i),
            Modal::None => {}
        }
    }

    fn draw_toolbar(&self, cv: &mut Canvas) {
        cv.fill(0, W, 0, TOOLBAR, PANEL);
        cv.fill(0, W, TOOLBAR - 1, TOOLBAR, LINE);
        for (t, label) in TOOLS.iter().enumerate() {
            let r = tool_rect(t);
            let on = self.tool_enabled(t);
            if on && self.hover == Hit::Tool(t) {
                cv.round_rect(r.0 as f32, r.1 as f32, r.2 as f32, r.3 as f32, 8.0, HOVER, 1.0);
            }
            let (cx, cy) = ((r.0 + r.2) as f32 / 2.0, r.1 as f32 + 20.0);
            let c = |col: [u8; 3]| if on { col } else { [0xc4, 0xc8, 0xce] };
            draw_tool_icon(cv, t, cx, cy, c(match t {
                0 => ACCENT,
                1 => [0x5b, 0x63, 0x70],
                2 => RED,
                3 => GREEN,
                4 => RED,
                _ => [0x5b, 0x63, 0x70],
            }));
            let tw = text_width(label, 13.0);
            cv.text((cx as usize).saturating_sub(tw / 2), r.3 as f32 - 11.0, label, 13.0, if on { TEXT } else { FAINT });
        }
        // Separators between the groups.
        for x in [tool_rect(3).0 - 12, tool_rect(5).0 - 12] {
            cv.fill(x, x + 1, 16, TOOLBAR - 16, LINE);
        }
    }

    fn draw_list(&self, cv: &mut Canvas) {
        cv.fill(0, LIST_W, TOOLBAR, H - STATUS, PANEL);
        cv.fill(LIST_W - 1, LIST_W, TOOLBAR, H - STATUS, LINE);
        if self.machines.is_empty() {
            cv.text(24, (TOOLBAR + 40) as f32, "No machines yet.", 15.0, DIM);
            cv.text(24, (TOOLBAR + 64) as f32, "Press New to add one.", 13.0, FAINT);
            return;
        }
        for (i, e) in self.machines.iter().enumerate() {
            let r = row_rect(i);
            if r.3 > H - STATUS {
                break;
            }
            let sel = self.selected == Some(i);
            if sel || self.hover == Hit::Machine(i) {
                cv.round_rect(r.0 as f32, r.1 as f32, r.2 as f32, r.3 as f32, 8.0, if sel { SELECT } else { HOVER }, 1.0);
            }
            draw_console_icon(cv, r.0 as f32 + 14.0, (r.1 + r.3) as f32 / 2.0, e.m.dev);
            let tx = r.0 + 76;
            cv.text(tx, r.1 as f32 + 21.0, &fit(&e.m.name, r.2 - tx - 8, 15.5, false), 15.5, TEXT);
            let running = self.running.contains_key(&e.dir);
            let state = if running { "Running".to_string() } else { self.exited.get(&e.dir).cloned().unwrap_or_else(|| "Powered off".into()) };
            let col = if running { GREEN } else if state.starts_with("Aborted") { RED } else { FAINT };
            cv.circle(tx as f32 + 5.0, r.1 as f32 + 43.0, 4.5, col);
            cv.text(tx + 16, r.1 as f32 + 43.0, &state, 13.0, DIM);
        }
    }

    fn draw_details(&self, cv: &mut Canvas) {
        let Some(e) = self.sel() else {
            let x = LIST_W + 40;
            cv.text(x, (TOOLBAR + 60) as f32, "Welcome to the switch-lle machine manager", 22.0, TEXT);
            let lines = [
                "Each machine is a Switch console: a boot payload, its eMMC dumps, keys and SD card.",
                "New adds one (you can paste the command line you use now under Advanced).",
                "Start runs it in its own window; several can run at once if they use different dumps.",
            ];
            for (k, l) in lines.iter().enumerate() {
                cv.text(x, (TOOLBAR + 104 + k * 28) as f32, l, 14.0, DIM);
            }
            return;
        };
        let x0 = LIST_W + 20;
        draw_console_icon(cv, x0 as f32, TOOLBAR as f32 + 36.0, e.m.dev);
        cv.text(x0 + 66, TOOLBAR as f32 + 28.0, &fit(&e.m.name, W - x0 - 90, 22.0, false), 22.0, TEXT);
        let sub = format!("{} · {}", if e.m.dev { "Development unit" } else { "Retail console" }, if self.running.contains_key(&e.dir) { "running" } else { "powered off" });
        cv.text(x0 + 66, TOOLBAR as f32 + 52.0, &sub, 13.5, DIM);
        for (c, r) in card_rects(&e.m) {
            let hover = self.hover == Hit::Card(c);
            cv.round_rect(r.0 as f32, r.1 as f32, r.2 as f32, r.3 as f32, 10.0, LINE, 1.0);
            cv.round_rect(r.0 as f32 + 1.0, r.1 as f32 + 1.0, r.2 as f32 - 1.0, r.3 as f32 - 1.0, 9.0, PANEL, 1.0);
            cv.round_rect(r.0 as f32 + 1.0, r.1 as f32 + 1.0, r.2 as f32 - 1.0, r.1 as f32 + 36.0, 9.0, if hover { HOVER } else { CARD_HEAD }, 1.0);
            cv.fill(r.0 + 1, r.2 - 1, r.1 + 26, r.1 + 36, if hover { HOVER } else { CARD_HEAD });
            cv.fill(r.0 + 1, r.2 - 1, r.1 + 36, r.1 + 37, LINE);
            draw_category_icon(cv, c, r.0 as f32 + 20.0, r.1 as f32 + 18.5);
            cv.text(r.0 + 38, r.1 as f32 + 18.5, CATEGORIES[c].0, 14.5, if hover { ACCENT } else { TEXT });
            for (k, (label, value)) in details(&e.m, c).iter().enumerate() {
                let cy = r.1 as f32 + 56.0 + k as f32 * 26.0;
                cv.text(r.0 + 16, cy, label, 13.5, DIM);
                let vx = r.0 + 110;
                let col = if value.starts_with('(') { FAINT } else { TEXT };
                cv.text(vx, cy, &fit(value, r.2 - vx - 14, 13.5, true), 13.5, col);
            }
        }
    }

    fn draw_settings(&self, cv: &mut Canvas, s: &Settings) {
        dim(cv);
        let d = dialog_rect();
        shadowed_card(cv, d);
        let title = if s.index.is_none() { "New machine".to_string() } else { format!("{} – Settings", s.draft.name) };
        cv.text(d.0 + 24, d.1 as f32 + 30.0, &fit(&title, DLG_W - 48, 18.0, false), 18.0, TEXT);
        cv.fill(d.0, d.2, d.1 + 54, d.1 + 55, LINE);
        // Categories.
        cv.fill(d.0 + 200, d.0 + 201, d.1 + 55, d.3 - 70, LINE);
        for (i, (name, _, _)) in CATEGORIES.iter().enumerate() {
            let r = category_rect(i);
            if i == s.cat {
                cv.round_rect(r.0 as f32, r.1 as f32, r.2 as f32, r.3 as f32, 8.0, SELECT, 1.0);
            } else if self.hover == Hit::Category(i) {
                cv.round_rect(r.0 as f32, r.1 as f32, r.2 as f32, r.3 as f32, 8.0, HOVER, 1.0);
            }
            draw_category_icon(cv, i, r.0 as f32 + 18.0, (r.1 + r.3) as f32 / 2.0);
            cv.text(r.0 + 36, (r.1 + r.3) as f32 / 2.0, name, 14.5, if i == s.cat { ACCENT } else { TEXT });
        }
        // The page.
        let (name, about, fields) = CATEGORIES[s.cat];
        cv.text(d.0 + 224, d.1 as f32 + 76.0, name, 16.0, TEXT);
        cv.text(d.0 + 224 + text_width(name, 16.0) + 12, d.1 as f32 + 76.0, about, 13.0, FAINT);
        for (i, &f) in fields.iter().enumerate() {
            let (cy, r) = field_rect(i);
            cv.text(d.0 + 224, cy, f.label(&s.draft), 14.0, TEXT);
            self.draw_field(cv, s, f, r);
        }
        if !s.error.is_empty() {
            let col = if s.error.starts_with("Imported") { GREEN } else { RED };
            cv.text(d.0 + 24, d.3 as f32 - 35.0, &fit(&s.error, DLG_W - 300, 13.5, false), 13.5, col);
        }
        let (ok, cancel) = button_rects();
        button(cv, ok, "OK", true, self.hover == Hit::Ok);
        button(cv, cancel, "Cancel", false, self.hover == Hit::Cancel);
    }

    fn draw_field(&self, cv: &mut Canvas, s: &Settings, f: F, r: R) {
        let (x0, y0, x1, y1) = (r.0 as f32, r.1 as f32, r.2 as f32, r.3 as f32);
        let cy = (y0 + y1) / 2.0;
        match f.kind() {
            Kind::Choice(opts) => {
                let sel = f.choice(&s.draft);
                cv.round_rect(x0, y0, x1, y1, 8.0, LINE, 1.0);
                cv.round_rect(x0 + 1.0, y0 + 1.0, x1 - 1.0, y1 - 1.0, 7.0, [0xf0, 0xf2, 0xf5], 1.0);
                let w = (x1 - x0) / opts.len() as f32;
                for (i, o) in opts.iter().enumerate() {
                    let (a, b) = (x0 + w * i as f32, x0 + w * (i + 1) as f32);
                    if i == sel {
                        cv.round_rect(a + 3.0, y0 + 3.0, b - 3.0, y1 - 3.0, 6.0, PANEL, 1.0);
                    }
                    let tw = text_width(o, 13.5) as f32;
                    cv.text(((a + b - tw) / 2.0) as usize, cy, o, 13.5, if i == sel { ACCENT } else { DIM });
                }
            }
            Kind::Toggle => {
                let on = s.draft.sd_writable;
                let (tw, th) = (44.0, 24.0);
                cv.round_rect(x0, cy - th / 2.0, x0 + tw, cy + th / 2.0, th / 2.0, if on { ACCENT } else { [0xc9, 0xcd, 0xd3] }, 1.0);
                cv.circle(if on { x0 + tw - th / 2.0 } else { x0 + th / 2.0 }, cy, th / 2.0 - 3.0, PANEL);
                let note = if on { "Changes are written to the SD image" } else { "Changes are kept in memory and lost at exit" };
                cv.text(r.0 + 58, cy, note, 13.0, DIM);
            }
            Kind::Text | Kind::File => {
                let editing = self.edit.as_ref().filter(|e| e.field == f);
                let file = matches!(f.kind(), Kind::File);
                let text_x1 = if file { r.2 - 32 - 84 - 8 } else { r.2 - 10 };
                cv.round_rect(x0, y0, x1, y1, 7.0, if editing.is_some() { ACCENT } else { LINE }, 1.0);
                cv.round_rect(x0 + 1.0, y0 + 1.0, x1 - 1.0, y1 - 1.0, 6.0, PANEL, 1.0);
                let value = match editing {
                    Some(e) => e.text.clone(),
                    None if f == F::Import => String::new(),
                    None => {
                        let mut d = s.draft.clone();
                        f.text(&mut d).map(|t| t.clone()).unwrap_or_default()
                    }
                };
                let avail = text_x1 - r.0 - 12;
                if value.is_empty() && editing.is_none() {
                    cv.text(r.0 + 10, cy, &fit(f.placeholder(), avail, 13.5, false), 13.5, FAINT);
                } else if let Some(e) = editing {
                    // Show the part around the caret.
                    let chars: Vec<char> = e.text.chars().collect();
                    let mut start = 0;
                    while start < e.caret && text_width(&chars[start..e.caret].iter().collect::<String>(), 13.5) > avail.saturating_sub(4) {
                        start += 1;
                    }
                    let mut shown: String = chars[start..].iter().collect();
                    shown = fit(&shown, avail, 13.5, false);
                    cv.text(r.0 + 10, cy, &shown, 13.5, TEXT);
                    let cx = r.0 + 10 + text_width(&chars[start..e.caret].iter().collect::<String>(), 13.5);
                    cv.fill(cx, cx + 1, r.1 + 7, r.3 - 7, TEXT);
                } else {
                    cv.text(r.0 + 10, cy, &fit(&value, avail, 13.5, file), 13.5, TEXT);
                }
                if file {
                    let b = (r.2 - 32 - 84, r.1 + 4, r.2 - 32 - 4, r.3 - 4);
                    let hov = self.hover == Hit::Browse(f);
                    cv.round_rect(b.0 as f32, b.1 as f32, b.2 as f32, b.3 as f32, 5.0, if hov { SELECT } else { [0xee, 0xf0, 0xf3] }, 1.0);
                    let tw = text_width("Browse…", 13.0);
                    cv.text((b.0 + b.2) / 2 - tw / 2, cy, "Browse…", 13.0, if hov { ACCENT } else { TEXT });
                    let hov = self.hover == Hit::Clear(f);
                    let (cx, ccy) = ((r.2 - 17) as f32, cy);
                    if hov {
                        cv.circle(cx, ccy, 11.0, [0xf6, 0xd9, 0xd9]);
                    }
                    let col = if hov { RED } else { FAINT };
                    line(cv, cx - 4.5, ccy - 4.5, cx + 4.5, ccy + 4.5, 1.6, col);
                    line(cv, cx - 4.5, ccy + 4.5, cx + 4.5, ccy - 4.5, 1.6, col);
                }
            }
        }
    }

    fn draw_remove(&self, cv: &mut Canvas, i: usize) {
        dim(cv);
        let d = remove_rect();
        shadowed_card(cv, d);
        let name = self.machines.get(i).map_or("", |e| e.m.name.as_str());
        cv.text(d.0 + 24, d.1 as f32 + 34.0, &fit(&format!("Remove '{}'?", name), d.2 - d.0 - 48, 18.0, false), 18.0, TEXT);
        cv.text(d.0 + 24, d.1 as f32 + 70.0, "Only the machine's settings and log are deleted.", 13.5, DIM);
        cv.text(d.0 + 24, d.1 as f32 + 92.0, "Your dumps, keys and SD card image stay where they are.", 13.5, DIM);
        let (yes, no) = remove_buttons();
        button(cv, yes, "Remove", true, self.hover == Hit::RemoveYes);
        button(cv, no, "Cancel", false, self.hover == Hit::Cancel);
    }
}

/// X11 key code (evdev + 8) to a character on a US keyboard.
#[cfg_attr(windows, allow(dead_code))]
fn us_char(k: u8, shift: bool) -> Option<char> {
    const ROWS: [(u8, &str, &str); 4] = [(10, "1234567890-=", "!@#$%^&*()_+"), (24, "qwertyuiop[]", "QWERTYUIOP{}"), (38, "asdfghjkl;'`", "ASDFGHJKL:\"~"), (52, "zxcvbnm,./", "ZXCVBNM<>?")];
    if k == 65 {
        return Some(' ');
    }
    if k == 51 {
        return Some(if shift { '|' } else { '\\' });
    }
    for (first, plain, shifted) in ROWS {
        let i = k.checked_sub(first)? as usize;
        if i < plain.len() {
            return (if shift { shifted } else { plain }).chars().nth(i);
        }
    }
    None
}

enum Picked {
    File(PathBuf),
    Cancelled,
    #[cfg_attr(windows, allow(dead_code))]
    Unavailable,
}

fn pick_file(win: &Window, title: &str, start: Option<&Path>) -> Picked {
    #[cfg(windows)]
    {
        match win.pick_file(title, start) {
            Some(p) => Picked::File(p),
            None => Picked::Cancelled,
        }
    }
    #[cfg(not(windows))]
    {
        let _ = win;
        let dir = start.map(|d| format!("{}/", d.display())).unwrap_or_default();
        let tries: [(&str, Vec<String>); 2] = [
            ("zenity", vec!["--file-selection".into(), format!("--title={}", title), format!("--filename={}", dir)]),
            ("kdialog", vec!["--getopenfilename".into(), if dir.is_empty() { ".".into() } else { dir.clone() }, "--title".into(), title.into()]),
        ];
        for (prog, args) in tries {
            match std::process::Command::new(prog).args(&args).output() {
                Ok(out) if out.status.success() => {
                    let p = String::from_utf8_lossy(&out.stdout).trim().to_string();
                    return if p.is_empty() { Picked::Cancelled } else { Picked::File(PathBuf::from(p)) };
                }
                Ok(_) => return Picked::Cancelled,
                Err(_) => continue,
            }
        }
        Picked::Unavailable
    }
}

// ---------------------------------------------------------------------
// Drawing helpers

fn dim(cv: &mut Canvas) {
    for p in cv.rgb.chunks_exact_mut(3) {
        for c in p {
            *c = (*c as u32 * 62 / 100) as u8;
        }
    }
}

fn shadowed_card(cv: &mut Canvas, d: R) {
    let (x0, y0, x1, y1) = (d.0 as f32, d.1 as f32, d.2 as f32, d.3 as f32);
    for k in 1..=8 {
        let k = k as f32;
        cv.round_rect(x0 - k, y0 - k + 4.0, x1 + k, y1 + k + 4.0, 12.0 + k, [0, 0, 0], 0.04);
    }
    cv.round_rect(x0, y0, x1, y1, 12.0, PANEL, 1.0);
}

fn button(cv: &mut Canvas, r: R, label: &str, primary: bool, hover: bool) {
    let (x0, y0, x1, y1) = (r.0 as f32, r.1 as f32, r.2 as f32, r.3 as f32);
    if primary {
        let c = if hover { [0x1d, 0x5f, 0xb6] } else { ACCENT };
        cv.round_rect(x0, y0, x1, y1, 7.0, c, 1.0);
    } else {
        cv.round_rect(x0, y0, x1, y1, 7.0, LINE, 1.0);
        cv.round_rect(x0 + 1.0, y0 + 1.0, x1 - 1.0, y1 - 1.0, 6.0, if hover { HOVER } else { PANEL }, 1.0);
    }
    let tw = text_width(label, 14.0);
    cv.text((r.0 + r.2) / 2 - tw / 2, (y0 + y1) / 2.0, label, 14.0, if primary { PANEL } else { TEXT });
}

/// An anti-aliased line of width `w`.
fn line(cv: &mut Canvas, x0: f32, y0: f32, x1: f32, y1: f32, w: f32, c: [u8; 3]) {
    let (dx, dy) = (x1 - x0, y1 - y0);
    let len2 = (dx * dx + dy * dy).max(1e-6);
    let pad = w + 1.0;
    for y in (y0.min(y1) - pad).max(0.0) as usize..=(y0.max(y1) + pad) as usize {
        for x in (x0.min(x1) - pad).max(0.0) as usize..=(x0.max(x1) + pad) as usize {
            let (px, py) = (x as f32 + 0.5, y as f32 + 0.5);
            let t = (((px - x0) * dx + (py - y0) * dy) / len2).clamp(0.0, 1.0);
            let (qx, qy) = (x0 + t * dx - px, y0 + t * dy - py);
            let d = (qx * qx + qy * qy).sqrt();
            cv.blend(x, y, c, (w / 2.0 + 0.5 - d).clamp(0.0, 1.0));
        }
    }
}

/// A console: a dark tablet between two Joy-Con (red/blue on retail
/// units, grey/yellow on development units), left edge at `x`.
fn draw_console_icon(cv: &mut Canvas, x: f32, cy: f32, dev: bool) {
    let (l, r) = if dev { ([0x8a, 0x8f, 0x98], [0xe8, 0xb9, 0x2e]) } else { ([0x00, 0xb2, 0xe3], [0xff, 0x45, 0x54]) };
    let (h, jw, sw) = (30.0, 9.0, 34.0);
    cv.round_rect(x, cy - h / 2.0, x + jw + 4.0, cy + h / 2.0, 5.0, l, 1.0);
    cv.round_rect(x + jw + sw - 4.0, cy - h / 2.0, x + 2.0 * jw + sw, cy + h / 2.0, 5.0, r, 1.0);
    cv.round_rect(x + jw, cy - h / 2.0, x + jw + sw, cy + h / 2.0, 2.0, [0x2b, 0x2e, 0x34], 1.0);
    cv.round_rect(x + jw + 3.0, cy - h / 2.0 + 3.0, x + jw + sw - 3.0, cy + h / 2.0 - 3.0, 1.0, [0x4a, 0x55, 0x66], 1.0);
}

fn draw_tool_icon(cv: &mut Canvas, t: usize, cx: f32, cy: f32, c: [u8; 3]) {
    match t {
        // New: a plus in a circle.
        0 => {
            cv.circle(cx, cy, 12.0, c);
            line(cv, cx - 6.0, cy, cx + 6.0, cy, 2.6, PANEL);
            line(cv, cx, cy - 6.0, cx, cy + 6.0, 2.6, PANEL);
        }
        1 => cv.gear(cx, cy, 12.0, c),
        // Remove: a minus in a circle.
        2 => {
            cv.circle(cx, cy, 12.0, c);
            line(cv, cx - 6.0, cy, cx + 6.0, cy, 2.6, PANEL);
        }
        // Start: a right-pointing triangle.
        3 => {
            for y in (cy - 12.0) as usize..=(cy + 12.0) as usize {
                for x in (cx - 9.0) as usize..=(cx + 12.0) as usize {
                    let (px, py) = (x as f32 + 0.5 - (cx - 9.0), y as f32 + 0.5 - cy);
                    let edge = 12.0 - px * 12.0 / 21.0;
                    cv.blend(x, y, c, (edge - py.abs() + 0.5).clamp(0.0, 1.0) * (px + 0.5).clamp(0.0, 1.0));
                }
            }
        }
        // Stop: a rounded square.
        4 => cv.round_rect(cx - 10.0, cy - 10.0, cx + 10.0, cy + 10.0, 3.0, c, 1.0),
        // Log: a page with lines.
        _ => {
            cv.round_rect(cx - 9.0, cy - 12.0, cx + 9.0, cy + 12.0, 3.0, c, 1.0);
            for k in 0..4 {
                let y = cy - 6.0 + k as f32 * 4.5;
                line(cv, cx - 5.0, y, cx + 5.0, y, 1.4, PANEL);
            }
        }
    }
}

fn draw_category_icon(cv: &mut Canvas, c: usize, cx: f32, cy: f32) {
    let col = [[0x25, 0x6f, 0xd0], [0x7c, 0x4d, 0xd6], [0xd9, 0x82, 0x1e], [0x5b, 0x63, 0x70]][c.min(3)];
    match c {
        0 => {
            cv.circle(cx, cy, 7.5, col);
            cv.fill(cx as usize - 1, cx as usize + 1, cy as usize - 1, cy as usize + 4, PANEL);
            cv.circle(cx, cy - 3.5, 1.3, PANEL);
        }
        1 => {
            cv.round_rect(cx - 7.0, cy - 7.0, cx + 7.0, cy + 7.0, 2.5, col, 1.0);
            cv.round_rect(cx - 3.0, cy - 3.0, cx + 3.0, cy + 3.0, 1.0, PANEL, 1.0);
        }
        2 => {
            cv.round_rect(cx - 6.0, cy - 8.0, cx + 6.0, cy + 8.0, 2.0, col, 1.0);
            cv.fill(cx as usize - 3, cx as usize + 3, cy as usize - 6, cy as usize - 3, PANEL);
        }
        _ => cv.gear(cx, cy, 8.0, col),
    }
}

// ---------------------------------------------------------------------

/// Run the launcher until its window is closed.
pub fn run() -> Result<(), String> {
    let root = machines_root();
    std::fs::create_dir_all(&root).map_err(|e| format!("cannot create {}: {}", root.display(), e))?;
    let mut ui = Ui {
        machines: load_machines(&root),
        root,
        selected: None,
        running: HashMap::new(),
        exited: HashMap::new(),
        modal: Modal::None,
        edit: None,
        hover: Hit::Nothing,
        status: String::new(),
        shift: false,
        ctrl: false,
    };
    ui.selected = (!ui.machines.is_empty()).then_some(0);
    if !emulator_exe().exists() {
        ui.status = format!("Note: {} not found next to the launcher; build both with cargo build --profile dist.", emulator_exe().display());
    }
    let mut win = Window::open("switch-lle machine manager", W as u32, H as u32)?;
    let mut rgb = vec![0u8; W * H * 3];
    let mut dirty = true;
    let mut last_draw = std::time::Instant::now();
    loop {
        for ev in win.poll_events() {
            dirty = true;
            match ev {
                Event::Close => {
                    if let Some(e) = &ui.edit {
                        let _ = e;
                        ui.edit = None;
                    }
                    // Started machines keep running in their own windows.
                    return Ok(());
                }
                Event::Motion { x, y, .. } => ui.hover = ui.hit(x, y),
                Event::Button { x, y, button: 1, pressed: true } => ui.click(x, y, &win),
                Event::Char(c) => {
                    if ui.edit.is_some() && !ui.ctrl {
                        ui.insert(&c.to_string());
                    }
                }
                Event::Key { keycode, pressed } => {
                    match keycode {
                        50 | 62 => ui.shift = pressed,
                        37 | 105 => ui.ctrl = pressed,
                        _ => {}
                    }
                    if !pressed {
                        continue;
                    }
                    if ui.edit_key(keycode, &win) {
                        continue;
                    }
                    match (keycode, &ui.modal) {
                        // Escape closes a dialog.
                        (9, Modal::Settings(_) | Modal::Remove(_)) => ui.modal = Modal::None,
                        (36 | 104, Modal::Settings(_)) => ui.commit_settings(),
                        (36 | 104, Modal::Remove(i)) => {
                            let i = *i;
                            ui.remove(i);
                        }
                        (36 | 104, Modal::None) => {
                            if let Some(i) = ui.selected.filter(|&i| !ui.is_running(i)) {
                                ui.start(i);
                            }
                        }
                        (111, Modal::None) => ui.selected = ui.selected.map(|i| i.saturating_sub(1)),
                        (116, Modal::None) if !ui.machines.is_empty() => ui.selected = Some(ui.selected.map_or(0, |i| (i + 1).min(ui.machines.len() - 1))),
                        _ => {}
                    }
                }
                _ => {}
            }
        }
        if ui.reap() {
            dirty = true;
        }
        // Redraw on changes, and now and then (the window does not report
        // being uncovered).
        if dirty || last_draw.elapsed() >= std::time::Duration::from_millis(500) {
            ui.draw(&mut rgb);
            win.present(&rgb)?;
            dirty = false;
            last_draw = std::time::Instant::now();
        }
        std::thread::sleep(std::time::Duration::from_millis(15));
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_command_line_is_imported_and_given_back() {
        let mut m = Machine { name: "SDEV".into(), ..Default::default() };
        m.import(r#"target\dist\switch-lle.exe rcm fusee_dev.bin --sd sd_dev_4g.img --sd-writable --boot0 dev_nand\BOOT0 --boot1 dev_nand\BOOT1 --rawnand "dev nand\rawnand.bin" --keys dev_nand\dev.keys --dev --window --fresh 2> log.txt"#);
        assert_eq!(m.boot_file, "fusee_dev.bin");
        assert_eq!(m.sd, "sd_dev_4g.img");
        assert!(m.sd_writable && m.dev && !m.bootrom);
        assert_eq!(m.rawnand, r"dev nand\rawnand.bin");
        assert_eq!(m.keys, r"dev_nand\dev.keys");
        assert_eq!(m.extra, "--fresh");
        let a = m.args();
        assert_eq!(&a[..2], ["rcm", "fusee_dev.bin"]);
        assert!(a.windows(2).any(|w| w == ["--rawnand", r"dev nand\rawnand.bin"]));
        assert!(a.contains(&"--sd-writable".to_string()) && a.contains(&"--dev".to_string()));
        assert_eq!(a.iter().filter(|x| *x == "--window").count(), 1);
        assert!(!a.iter().any(|x| x.contains("log.txt")));
    }

    #[test]
    fn machines_survive_their_config_file() {
        let mut m = Machine { name: "Retail".into(), folder: r"X:\switch-lle".into(), extra: "--fuses \"a b.bin\"".into(), ..Default::default() };
        m.import("rcm hekate.bin --sd sd.img --keys prod.keys");
        assert_eq!(Machine::from_cfg(&m.to_cfg()), m);
    }

    #[test]
    fn settings_pages_hit_where_drawn() {
        let mut ui = Ui {
            root: PathBuf::from("/nonexistent"),
            machines: vec![Entry { m: Machine { name: "A".into(), ..Default::default() }, dir: PathBuf::from("/x/A") }],
            selected: Some(0),
            running: HashMap::new(),
            exited: HashMap::new(),
            modal: Modal::None,
            edit: None,
            hover: Hit::Nothing,
            status: String::new(),
            shift: false,
            ctrl: false,
        };
        let r = tool_rect(3);
        assert_eq!(ui.hit(r.0 as i32 + 5, r.1 as i32 + 5), Hit::Tool(3));
        let r = row_rect(0);
        assert_eq!(ui.hit(r.0 as i32 + 5, r.1 as i32 + 5), Hit::Machine(0));
        ui.open_settings(Some(0), 2);
        let (_, f) = field_rect(3);
        assert_eq!(ui.hit(f.0 as i32 + 5, f.1 as i32 + 5), Hit::Field(F::Sd));
        assert_eq!(ui.hit(f.2 as i32 - 5, f.1 as i32 + 5), Hit::Clear(F::Sd));
        assert_eq!(ui.hit(f.2 as i32 - 60, f.1 as i32 + 5), Hit::Browse(F::Sd));
        let (_, f) = field_rect(1);
        ui.open_settings(Some(0), 0);
        assert_eq!(ui.hit(f.2 as i32 - 5, f.1 as i32 + 5), Hit::Option(F::Dev, 1));
        // Draws without panicking, in both dialogs.
        let mut rgb = vec![0u8; W * H * 3];
        ui.draw(&mut rgb);
        ui.modal = Modal::Remove(0);
        ui.draw(&mut rgb);
    }

    /// SL_LAUNCHER_PREVIEW=<dir>: write pictures of the launcher.
    #[test]
    fn write_preview() {
        let Ok(dir) = std::env::var("SL_LAUNCHER_PREVIEW") else { return };
        let mut sdev = Machine { name: "SDEV dev unit".into(), folder: r"X:\switch-lle".into(), ..Default::default() };
        sdev.import(r"rcm fusee_dev.bin --sd sd_dev_4g.img --sd-writable --boot0 dev_nand\BOOT0 --boot1 dev_nand\BOOT1 --rawnand dev_nand\rawnand.bin --keys dev_nand\dev.keys --dev");
        let mut retail = Machine { name: "Retail".into(), folder: r"X:\switch-lle".into(), ..Default::default() };
        retail.import(r"rcm fusee.bin --sd sd.img --rawnand nand\rawnand.bin --boot0 nand\BOOT0 --boot1 nand\BOOT1 --keys prod.keys");
        let mut ui = Ui {
            root: PathBuf::from(r"C:\Users\you\AppData\Roaming\switch-lle\machines"),
            machines: vec![Entry { m: retail, dir: PathBuf::from("/x/Retail") }, Entry { m: sdev, dir: PathBuf::from("/x/SDEV") }],
            selected: Some(1),
            running: HashMap::new(),
            exited: HashMap::new(),
            modal: Modal::None,
            edit: None,
            hover: Hit::Nothing,
            status: String::new(),
            shift: false,
            ctrl: false,
        };
        ui.exited.insert(PathBuf::from("/x/Retail"), "Aborted (exit code 1)".into());
        let mut rgb = vec![0u8; W * H * 3];
        ui.draw(&mut rgb);
        std::fs::write(format!("{}/launcher-main.png", dir), crate::png::encode_rgb(W as u32, H as u32, &rgb)).unwrap();
        ui.open_settings(Some(1), 2);
        ui.hover = Hit::Browse(F::Rawnand);
        ui.draw(&mut rgb);
        std::fs::write(format!("{}/launcher-settings.png", dir), crate::png::encode_rgb(W as u32, H as u32, &rgb)).unwrap();
        ui.open_settings(None, 3);
        ui.begin_edit(F::Import);
        ui.insert(r"target\dist\switch-lle.exe rcm fusee.bin --sd sd.img");
        ui.draw(&mut rgb);
        std::fs::write(format!("{}/launcher-new.png", dir), crate::png::encode_rgb(W as u32, H as u32, &rgb)).unwrap();
    }
}
