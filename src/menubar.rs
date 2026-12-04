//! The window's menu bar: a dark strip above the emulated screen with a
//! settings button that opens a small card of switches. Drawn in software:
//! text with a TrueType font from the system (anti-aliased), shapes with
//! smooth edges; without a usable font, a built-in 5×7 pixel font.

/// Height of the bar in pixels.
pub const HEIGHT: usize = 32;

/// Height of one menu row, the menu's width and inner padding.
const ROW: usize = 44;
const MENU_W: usize = 320;
const MENU_PAD: usize = 8;
const BAR_TEXT_PX: f32 = 15.0;
const MENU_TEXT_PX: f32 = 16.0;

const BAR_BG: [u8; 3] = [0x1c, 0x1d, 0x21];
const BAR_LINE: [u8; 3] = [0x0c, 0x0c, 0x0e];
const BUTTON_BG: [u8; 3] = [0x2d, 0x2f, 0x35];
const BUTTON_OPEN: [u8; 3] = [0x3c, 0x3f, 0x47];
const TEXT: [u8; 3] = [0xec, 0xee, 0xf2];
const MENU_BG: [u8; 3] = [0x26, 0x28, 0x2d];
const ACCENT: [u8; 3] = [0x00, 0xc3, 0xb3];
const TRACK_OFF: [u8; 3] = [0x4a, 0x4d, 0x55];
const HINT: [u8; 3] = [0x8c, 0x90, 0x9a];

/// A menu row: a switch (on or off) or an action, with an optional
/// keyboard hint shown at the right of actions.
pub struct Item<'a> {
    pub label: &'a str,
    /// Some(on) for a switch, None for an action.
    pub switch: Option<bool>,
    pub hint: Option<&'a str>,
}

/// What a click landed on.
#[derive(Debug, PartialEq, Eq)]
pub enum Hit {
    /// The settings button.
    Settings,
    /// Switch `i` of the open menu.
    Item(usize),
    /// Somewhere else (the menu, if open, should close).
    Outside,
}

const SETTINGS: &str = "Settings";

/// The system's sans-serif font (SL_UI_FONT=<file> picks another), loaded
/// once; None: the built-in pixel font is used.
pub(crate) fn font() -> Option<&'static fontdue::Font> {
    static FONT: std::sync::OnceLock<Option<fontdue::Font>> = std::sync::OnceLock::new();
    FONT.get_or_init(|| {
        let mut paths: Vec<String> = Vec::new();
        if let Ok(p) = std::env::var("SL_UI_FONT") {
            paths.push(p);
        }
        if cfg!(windows) {
            let fonts = std::env::var("WINDIR").map_or("C:\\Windows".into(), |w| w) + "\\Fonts\\";
            paths.extend(["segoeui.ttf", "seguisb.ttf", "arial.ttf"].map(|f| fonts.clone() + f));
        }
        for pattern in ["sans-serif:style=Medium", "sans-serif"] {
            if cfg!(windows) || cfg!(target_os = "android") {
                break;
            }
            if let Ok(out) = std::process::Command::new("fc-match").args(["-f", "%{file}", pattern]).output() {
                paths.push(String::from_utf8_lossy(&out.stdout).trim().to_string());
            }
        }
        paths.extend(
            [
                "/system/fonts/Roboto-Regular.ttf", // Android
                "/usr/share/fonts/noto/NotoSans-Medium.ttf",
                "/usr/share/fonts/noto/NotoSans-Regular.ttf",
                "/usr/share/fonts/TTF/DejaVuSans.ttf",
                "/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf",
                "/usr/share/fonts/truetype/noto/NotoSans-Regular.ttf",
            ]
            .map(String::from),
        );
        paths.iter().filter(|p| !p.is_empty()).find_map(|p| {
            let bytes = std::fs::read(p).ok()?;
            fontdue::Font::from_bytes(bytes, fontdue::FontSettings::default()).ok()
        })
    })
    .as_ref()
}

/// 5×7 glyph rows (bit 4 = leftmost column); unknown characters are blank.
fn glyph(c: char) -> [u8; 7] {
    match c.to_ascii_uppercase() {
        'A' => [0x0e, 0x11, 0x11, 0x1f, 0x11, 0x11, 0x11],
        'B' => [0x1e, 0x11, 0x11, 0x1e, 0x11, 0x11, 0x1e],
        'C' => [0x0e, 0x11, 0x10, 0x10, 0x10, 0x11, 0x0e],
        'D' => [0x1e, 0x11, 0x11, 0x11, 0x11, 0x11, 0x1e],
        'E' => [0x1f, 0x10, 0x10, 0x1e, 0x10, 0x10, 0x1f],
        'F' => [0x1f, 0x10, 0x10, 0x1e, 0x10, 0x10, 0x10],
        'G' => [0x0e, 0x11, 0x10, 0x17, 0x11, 0x11, 0x0f],
        'H' => [0x11, 0x11, 0x11, 0x1f, 0x11, 0x11, 0x11],
        'I' => [0x0e, 0x04, 0x04, 0x04, 0x04, 0x04, 0x0e],
        'J' => [0x07, 0x02, 0x02, 0x02, 0x02, 0x12, 0x0c],
        'K' => [0x11, 0x12, 0x14, 0x18, 0x14, 0x12, 0x11],
        'L' => [0x10, 0x10, 0x10, 0x10, 0x10, 0x10, 0x1f],
        'M' => [0x11, 0x1b, 0x15, 0x15, 0x11, 0x11, 0x11],
        'N' => [0x11, 0x11, 0x19, 0x15, 0x13, 0x11, 0x11],
        'O' => [0x0e, 0x11, 0x11, 0x11, 0x11, 0x11, 0x0e],
        'P' => [0x1e, 0x11, 0x11, 0x1e, 0x10, 0x10, 0x10],
        'Q' => [0x0e, 0x11, 0x11, 0x11, 0x15, 0x12, 0x0d],
        'R' => [0x1e, 0x11, 0x11, 0x1e, 0x14, 0x12, 0x11],
        'S' => [0x0f, 0x10, 0x10, 0x0e, 0x01, 0x01, 0x1e],
        'T' => [0x1f, 0x04, 0x04, 0x04, 0x04, 0x04, 0x04],
        'U' => [0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x0e],
        'V' => [0x11, 0x11, 0x11, 0x11, 0x11, 0x0a, 0x04],
        'W' => [0x11, 0x11, 0x11, 0x15, 0x15, 0x15, 0x0a],
        'X' => [0x11, 0x11, 0x0a, 0x04, 0x0a, 0x11, 0x11],
        'Y' => [0x11, 0x11, 0x11, 0x0a, 0x04, 0x04, 0x04],
        'Z' => [0x1f, 0x01, 0x02, 0x04, 0x08, 0x10, 0x1f],
        '0' => [0x0e, 0x11, 0x13, 0x15, 0x19, 0x11, 0x0e],
        '1' => [0x04, 0x0c, 0x04, 0x04, 0x04, 0x04, 0x0e],
        '2' => [0x0e, 0x11, 0x01, 0x02, 0x04, 0x08, 0x1f],
        '3' => [0x1f, 0x02, 0x04, 0x02, 0x01, 0x11, 0x0e],
        '4' => [0x02, 0x06, 0x0a, 0x12, 0x1f, 0x02, 0x02],
        '5' => [0x1f, 0x10, 0x1e, 0x01, 0x01, 0x11, 0x0e],
        '6' => [0x06, 0x08, 0x10, 0x1e, 0x11, 0x11, 0x0e],
        '7' => [0x1f, 0x01, 0x02, 0x04, 0x08, 0x08, 0x08],
        '8' => [0x0e, 0x11, 0x11, 0x0e, 0x11, 0x11, 0x0e],
        '9' => [0x0e, 0x11, 0x11, 0x0f, 0x01, 0x02, 0x0c],
        ':' => [0x00, 0x0c, 0x0c, 0x00, 0x0c, 0x0c, 0x00],
        '-' => [0x00, 0x00, 0x00, 0x1f, 0x00, 0x00, 0x00],
        '(' => [0x02, 0x04, 0x08, 0x08, 0x08, 0x04, 0x02],
        ')' => [0x08, 0x04, 0x02, 0x02, 0x02, 0x04, 0x08],
        '/' => [0x00, 0x01, 0x02, 0x04, 0x08, 0x10, 0x00],
        _ => [0; 7],
    }
}

/// Width of `s` in pixels at size `px`.
pub(crate) fn text_width(s: &str, px: f32) -> usize {
    match font() {
        Some(f) => s.chars().map(|c| f.metrics(c, px).advance_width).sum::<f32>().ceil() as usize,
        None => s.chars().count() * 12,
    }
}

/// The settings button's x range.
fn button() -> (usize, usize) {
    (8, 8 + 12 + 16 + 8 + text_width(SETTINGS, BAR_TEXT_PX) + 14)
}

/// The open menu's rectangle (x0, x1, y0, y1).
fn menu_rect(n: usize) -> (usize, usize, usize, usize) {
    let (x0, _) = button();
    (x0, x0 + MENU_W, HEIGHT + 6, HEIGHT + 6 + 2 * MENU_PAD + n * ROW)
}

/// A rasterized glyph, kept: (metrics, coverage).
type Glyph = std::sync::Arc<(fontdue::Metrics, Vec<u8>)>;

/// `f.rasterize(ch, px)`, done once per character and size.
fn glyph_cached(f: &fontdue::Font, ch: char, px: f32) -> Glyph {
    use std::collections::HashMap;
    static CACHE: std::sync::Mutex<Option<HashMap<(char, u32), Glyph>>> = std::sync::Mutex::new(None);
    let mut c = CACHE.lock().unwrap_or_else(|e| e.into_inner());
    let map = c.get_or_insert_with(HashMap::new);
    if map.len() > 4096 {
        map.clear();
    }
    map.entry((ch, px.to_bits())).or_insert_with(|| std::sync::Arc::new(f.rasterize(ch, px))).clone()
}

pub(crate) struct Canvas<'a> {
    pub rgb: &'a mut [u8],
    pub width: usize,
}

impl Canvas<'_> {
    pub(crate) fn height(&self) -> usize {
        self.rgb.len() / 3 / self.width
    }

    /// Blend colour `c` into pixel (x, y) with coverage `a` (0..1).
    pub(crate) fn blend(&mut self, x: usize, y: usize, c: [u8; 3], a: f32) {
        if x >= self.width || y >= self.height() || a <= 0.0 {
            return;
        }
        let a = a.min(1.0);
        let p = &mut self.rgb[(y * self.width + x) * 3..][..3];
        for k in 0..3 {
            p[k] = (p[k] as f32 * (1.0 - a) + c[k] as f32 * a).round() as u8;
        }
    }

    pub(crate) fn fill(&mut self, x0: usize, x1: usize, y0: usize, y1: usize, c: [u8; 3]) {
        for y in y0..y1.min(self.height()) {
            for x in x0..x1.min(self.width) {
                self.rgb[(y * self.width + x) * 3..][..3].copy_from_slice(&c);
            }
        }
    }

    /// A rectangle with corners of radius `r`, edges smoothed; `alpha`
    /// scales its opacity.
    pub(crate) fn round_rect(&mut self, x0: f32, y0: f32, x1: f32, y1: f32, r: f32, c: [u8; 3], alpha: f32) {
        for y in y0.floor().max(0.0) as usize..(y1.ceil() as usize).min(self.height()) {
            for x in x0.floor().max(0.0) as usize..(x1.ceil() as usize).min(self.width) {
                let (px, py) = (x as f32 + 0.5, y as f32 + 0.5);
                // Signed distance to the rounded box (negative inside).
                let (hx, hy) = ((x1 - x0) / 2.0, (y1 - y0) / 2.0);
                let r = r.min(hx).min(hy);
                let qx = (px - (x0 + hx)).abs() - (hx - r);
                let qy = (py - (y0 + hy)).abs() - (hy - r);
                let outside = (qx.max(0.0).powi(2) + qy.max(0.0).powi(2)).sqrt();
                let dist = outside + qx.max(qy).min(0.0) - r;
                self.blend(x, y, c, (0.5 - dist).clamp(0.0, 1.0) * alpha);
            }
        }
    }

    pub(crate) fn circle(&mut self, cx: f32, cy: f32, r: f32, c: [u8; 3]) {
        self.round_rect(cx - r, cy - r, cx + r, cy + r, r, c, 1.0);
    }

    /// A gear of outer radius `r` centred at (cx, cy), 4x4 supersampled.
    pub(crate) fn gear(&mut self, cx: f32, cy: f32, r: f32, c: [u8; 3]) {
        let inside = |x: f32, y: f32| {
            let (dx, dy) = (x - cx, y - cy);
            let d = (dx * dx + dy * dy).sqrt();
            let a = dy.atan2(dx);
            // Eight teeth: square-ish bumps on a ring.
            let tooth = ((a * 8.0 / std::f32::consts::TAU).rem_euclid(1.0) - 0.5).abs() < 0.22;
            let outer = if tooth { r } else { r * 0.74 };
            d <= outer && d >= r * 0.32
        };
        for y in (cy - r).floor() as usize..=(cy + r).ceil() as usize {
            for x in (cx - r).floor() as usize..=(cx + r).ceil() as usize {
                let mut n = 0;
                for sy in 0..4 {
                    for sx in 0..4 {
                        if inside(x as f32 + (sx as f32 + 0.5) / 4.0, y as f32 + (sy as f32 + 0.5) / 4.0) {
                            n += 1;
                        }
                    }
                }
                self.blend(x, y, c, n as f32 / 16.0);
            }
        }
    }

    /// Text with its vertical centre at `cy`, starting at `x`.
    pub(crate) fn text(&mut self, x: usize, cy: f32, s: &str, px: f32, c: [u8; 3]) {
        let Some(f) = font() else {
            // Built-in pixel font, 2x.
            let top = (cy - 7.0).max(0.0) as usize;
            for (i, ch) in s.chars().enumerate() {
                for (row, bits) in glyph(ch).iter().enumerate() {
                    for col in 0..5 {
                        if bits >> (4 - col) & 1 != 0 {
                            let (gx, gy) = (x + i * 12 + col * 2, top + row * 2);
                            self.fill(gx, gx + 2, gy, gy + 2, c);
                        }
                    }
                }
            }
            return;
        };
        // Centre on the height of capital letters.
        let cap = f.metrics('H', px).height as f32;
        let baseline = cy + cap / 2.0;
        let mut pen = x as f32;
        for ch in s.chars() {
            let g = glyph_cached(f, ch, px);
            let (m, cov) = (&g.0, &g.1);
            let left = (pen + m.xmin as f32).round() as i32;
            let top = (baseline - m.height as f32 - m.ymin as f32).round() as i32;
            for gy in 0..m.height {
                for gx in 0..m.width {
                    let a = cov[gy * m.width + gx];
                    let (x, y) = (left + gx as i32, top + gy as i32);
                    if a > 0 && x >= 0 && y >= 0 {
                        self.blend(x as usize, y as usize, c, a as f32 / 255.0);
                    }
                }
            }
            pen += m.advance_width;
        }
    }
}

/// Draw the bar into the top `HEIGHT` rows of an RGB image `width` wide,
/// with `status` at its right end, and the menu of `items` over the
/// picture below it when `open`.
pub fn draw(rgb: &mut [u8], width: usize, open: bool, items: &[Item], status: &str) {
    let mut cv = Canvas { rgb, width };
    cv.fill(0, width, 0, HEIGHT, BAR_BG);
    cv.fill(0, width, HEIGHT - 1, HEIGHT, BAR_LINE);
    let (x0, x1) = button();
    let mid = (HEIGHT - 1) as f32 / 2.0;
    cv.round_rect(x0 as f32, 4.0, x1 as f32, (HEIGHT - 5) as f32, 11.5, if open { BUTTON_OPEN } else { BUTTON_BG }, 1.0);
    cv.gear(x0 as f32 + 12.0 + 8.0, mid, 8.0, if open { ACCENT } else { TEXT });
    cv.text(x0 + 12 + 16 + 8, mid, SETTINGS, BAR_TEXT_PX, TEXT);
    if !status.is_empty() {
        let w = text_width(status, BAR_TEXT_PX);
        cv.text(width.saturating_sub(w + 14), mid, status, BAR_TEXT_PX, HINT);
    }
    if !open {
        return;
    }
    let (mx0, mx1, my0, my1) = menu_rect(items.len());
    let (fx0, fx1, fy0, fy1) = (mx0 as f32, mx1 as f32, my0 as f32, my1 as f32);
    // A soft shadow, then the card.
    for k in 1..=6 {
        let k = k as f32;
        cv.round_rect(fx0 - k + 2.0, fy0 - k + 4.0, fx1 + k + 2.0, fy1 + k + 4.0, 12.0 + k, [0, 0, 0], 0.06);
    }
    cv.round_rect(fx0, fy0, fx1, fy1, 12.0, MENU_BG, 1.0);
    for (i, it) in items.iter().enumerate() {
        let y = (my0 + MENU_PAD + i * ROW) as f32;
        let cy = y + ROW as f32 / 2.0;
        if i > 0 {
            cv.round_rect(fx0 + 16.0, y, fx1 - 16.0, y + 1.0, 0.0, [0x33, 0x36, 0x3c], 1.0);
        }
        cv.text(mx0 + 18, cy, it.label, MENU_TEXT_PX, TEXT);
        match it.switch {
            Some(on) => {
                // A pill track with a white knob, teal when on.
                let (tw, th) = (40.0, 22.0);
                let tx1 = fx1 - 18.0;
                let tx0 = tx1 - tw;
                cv.round_rect(tx0, cy - th / 2.0, tx1, cy + th / 2.0, th / 2.0, if on { ACCENT } else { TRACK_OFF }, 1.0);
                let kx = if on { tx1 - th / 2.0 } else { tx0 + th / 2.0 };
                cv.circle(kx, cy, th / 2.0 - 3.0, [0xff, 0xff, 0xff]);
            }
            None => {
                // The key that does the same, in a small rounded box.
                if let Some(h) = it.hint {
                    let w = text_width(h, 13.0) as f32;
                    let bx1 = fx1 - 18.0;
                    let bx0 = bx1 - w - 14.0;
                    cv.round_rect(bx0, cy - 11.0, bx1, cy + 11.0, 6.0, [0x33, 0x36, 0x3c], 1.0);
                    cv.text(bx0 as usize + 7, cy, h, 13.0, HINT);
                }
            }
        }
    }
}

/// What is at window position (x, y), with the menu `open` or not.
pub fn hit(items: &[Item], open: bool, x: i32, y: i32) -> Hit {
    let (x0, x1) = button();
    if (0..HEIGHT as i32).contains(&y) && (x0 as i32..x1 as i32).contains(&x) {
        return Hit::Settings;
    }
    if open {
        let (mx0, mx1, my0, my1) = menu_rect(items.len());
        let top = (my0 + MENU_PAD) as i32;
        if (mx0 as i32..mx1 as i32).contains(&x) && (top..my1 as i32 - MENU_PAD as i32).contains(&y) {
            return Hit::Item((y - top) as usize / ROW);
        }
    }
    Hit::Outside
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn menu_is_hit_where_it_is_drawn() {
        let t = [Item { label: "Left Joy-Con", switch: Some(true), hint: None }, Item { label: "Screenshot", switch: None, hint: Some("F12") }];
        let mut rgb = vec![0u8; 400 * 200 * 3];
        draw(&mut rgb, 400, true, &t, "Speed 100%");
        let (b0, _) = button();
        assert_eq!(hit(&t, true, b0 as i32 + 1, (HEIGHT / 2) as i32), Hit::Settings);
        let (mx0, _, my0, _) = menu_rect(2);
        assert_eq!(hit(&t, true, mx0 as i32 + 10, (my0 + MENU_PAD + 5) as i32), Hit::Item(0));
        assert_eq!(hit(&t, true, mx0 as i32 + 10, (my0 + MENU_PAD + ROW + 5) as i32), Hit::Item(1));
        assert_eq!(hit(&t, false, mx0 as i32 + 10, (my0 + MENU_PAD + 5) as i32), Hit::Outside);
        assert_eq!(hit(&t, true, 390, 190), Hit::Outside);
    }
}

#[cfg(test)]
mod preview {
    #[test]
    fn write_preview() {
        let Ok(path) = std::env::var("SL_MENU_PREVIEW") else { return };
        let item = |label, switch, hint| super::Item { label, switch, hint };
        let t = [
            item("Left Joy-Con", Some(true), None),
            item("Right Joy-Con", Some(false), None),
            item("Game card", Some(true), None),
            item("USB cable to PC", Some(false), None),
            item("Show speed", Some(true), None),
            item("Pause", Some(false), Some("P")),
            item("Screenshot", None, Some("F11")),
            item("Press HOME", None, Some("H")),
            item("Restart console", None, None),
        ];
        // A light, busy background like the HOME menu under the menu.
        let (w, h) = (640, 400);
        let mut rgb: Vec<u8> = (0..w * h).flat_map(|i| { let (x, y) = (i % w, i / w); [0xe8 - (x % 40 == 0) as u8 * 40, 0xe8, 0xe8 - (y % 30 == 0) as u8 * 40] }).collect();
        super::draw(&mut rgb, w, true, &t, "Speed 72%  ·  41 FPS");
        std::fs::write(path, crate::png::encode_rgb(w as u32, h as u32, &rgb)).unwrap();
    }
}
