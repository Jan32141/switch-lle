//! The window's menu bar: a strip above the emulated screen with a
//! settings button that opens a small menu of switches, drawn in software
//! with a built-in 5×7 font.

/// Height of the bar in pixels.
pub const HEIGHT: usize = 24;

const SCALE: usize = 2;
const PAD: usize = 8;
/// Height of one menu row and the menu's width.
const ROW: usize = 30;
const MENU_W: usize = 330;

/// A menu switch: its label and whether it is on.
pub struct Toggle<'a> {
    pub label: &'a str,
    pub on: bool,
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

/// The gear icon (7×7, bit 6 = leftmost column).
const GEAR: [u8; 7] = [0x14, 0x3e, 0x63, 0x22, 0x63, 0x3e, 0x14];
const SETTINGS: &str = "SETTINGS";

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

fn text_width(s: &str) -> usize {
    s.chars().count() * 6 * SCALE
}

/// The settings button's x range.
fn button() -> (usize, usize) {
    (PAD, PAD + 7 * SCALE + 6 + text_width(SETTINGS) + 2 * PAD)
}

/// The open menu's rectangle (x0, x1, y0, y1).
fn menu_rect(n: usize) -> (usize, usize, usize, usize) {
    let (x0, _) = button();
    (x0, x0 + MENU_W, HEIGHT, HEIGHT + n * ROW + 8)
}

struct Canvas<'a> {
    rgb: &'a mut [u8],
    width: usize,
}

impl Canvas<'_> {
    fn fill(&mut self, x0: usize, x1: usize, y0: usize, y1: usize, c: [u8; 3]) {
        let height = self.rgb.len() / 3 / self.width;
        for y in y0..y1.min(height) {
            for x in x0..x1.min(self.width) {
                self.rgb[(y * self.width + x) * 3..][..3].copy_from_slice(&c);
            }
        }
    }

    fn bits(&mut self, x: usize, y: usize, rows: &[u8], cols: usize, c: [u8; 3]) {
        for (row, bits) in rows.iter().enumerate() {
            for col in 0..cols {
                if bits >> (cols - 1 - col) & 1 != 0 {
                    let (px, py) = (x + col * SCALE, y + row * SCALE);
                    self.fill(px, px + SCALE, py, py + SCALE, c);
                }
            }
        }
    }

    fn text(&mut self, x: usize, y: usize, s: &str, c: [u8; 3]) {
        for (i, ch) in s.chars().enumerate() {
            self.bits(x + i * 6 * SCALE, y, &glyph(ch), 5, c);
        }
    }
}

/// Draw the bar into the top `HEIGHT` rows of an RGB image `width` wide,
/// and the menu of `toggles` over the picture below it when `open`.
pub fn draw(rgb: &mut [u8], width: usize, open: bool, toggles: &[Toggle]) {
    let mut cv = Canvas { rgb, width };
    cv.fill(0, width, 0, HEIGHT, [0x2b, 0x2b, 0x2b]);
    cv.fill(0, width, HEIGHT - 1, HEIGHT, [0x10, 0x10, 0x10]);
    let (x0, x1) = button();
    let (bg, fg) = if open { ([0x5a, 0x5a, 0x5a], [0xff; 3]) } else { ([0x3a, 0x3a, 0x3a], [0xe0; 3]) };
    cv.fill(x0, x1, 2, HEIGHT - 3, bg);
    let ty = (HEIGHT - 1 - 7 * SCALE) / 2;
    cv.bits(x0 + PAD, ty, &GEAR, 7, fg);
    cv.text(x0 + PAD + 7 * SCALE + 6, ty, SETTINGS, fg);
    if !open {
        return;
    }
    let (mx0, mx1, my0, my1) = menu_rect(toggles.len());
    cv.fill(mx0, mx1, my0, my1, [0x10, 0x10, 0x10]);
    cv.fill(mx0 + 1, mx1 - 1, my0, my1 - 1, [0x33, 0x33, 0x33]);
    for (i, t) in toggles.iter().enumerate() {
        let y = my0 + 4 + i * ROW;
        let ty = y + (ROW - 7 * SCALE) / 2;
        cv.text(mx0 + PAD + 4, ty, t.label, [0xf0; 3]);
        // The switch: ON (green) or OFF (grey), at the right.
        let (label, bg) = if t.on { ("ON", [0x1e, 0x8f, 0x5a]) } else { ("OFF", [0x5a, 0x5a, 0x5a]) };
        let (sx1, sx0) = (mx1 - PAD - 4, mx1 - PAD - 4 - text_width("OFF") - 2 * PAD);
        cv.fill(sx0, sx1, y + 4, y + ROW - 4, bg);
        let tx = sx0 + (sx1 - sx0 - text_width(label)) / 2;
        cv.text(tx, ty, label, [0xff; 3]);
    }
}

/// What is at window position (x, y), with the menu `open` or not.
pub fn hit(toggles: &[Toggle], open: bool, x: i32, y: i32) -> Hit {
    let (x0, x1) = button();
    if (0..HEIGHT as i32).contains(&y) && (x0 as i32..x1 as i32).contains(&x) {
        return Hit::Settings;
    }
    if open {
        let (mx0, mx1, my0, my1) = menu_rect(toggles.len());
        if (mx0 as i32..mx1 as i32).contains(&x) && (my0 as i32 + 4..my1 as i32 - 4).contains(&y) {
            return Hit::Item(((y as usize) - my0 - 4) / ROW);
        }
    }
    Hit::Outside
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn menu_is_hit_where_it_is_drawn() {
        let t = [Toggle { label: "LEFT JOY-CON", on: true }, Toggle { label: "RIGHT JOY-CON", on: false }];
        let mut rgb = vec![0u8; 400 * 200 * 3];
        draw(&mut rgb, 400, true, &t);
        let (b0, _) = button();
        assert_eq!(hit(&t, true, b0 as i32 + 1, 10), Hit::Settings);
        let (mx0, _, my0, _) = menu_rect(2);
        assert_eq!(hit(&t, true, mx0 as i32 + 10, (my0 + 4 + 5) as i32), Hit::Item(0));
        assert_eq!(hit(&t, true, mx0 as i32 + 10, (my0 + 4 + ROW + 5) as i32), Hit::Item(1));
        assert_eq!(hit(&t, false, mx0 as i32 + 10, (my0 + 4 + 5) as i32), Hit::Outside);
        assert_eq!(hit(&t, true, 390, 190), Hit::Outside);
    }
}

#[cfg(test)]
mod preview {
    #[test]
    fn write_preview() {
        let Ok(path) = std::env::var("SL_MENU_PREVIEW") else { return };
        let t = [super::Toggle { label: "LEFT JOY-CON", on: true }, super::Toggle { label: "RIGHT JOY-CON", on: false }];
        let mut rgb = vec![0u8; 640 * 160 * 3];
        super::draw(&mut rgb, 640, true, &t);
        std::fs::write(path, crate::png::encode_rgb(640, 160, &rgb)).unwrap();
    }
}
