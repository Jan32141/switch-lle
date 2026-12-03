//! Typing on a serial console from the window (--kbd): X11 key codes
//! (evdev + 8, as both window back ends report them) to the bytes a
//! terminal sends, with the US or German layout. On Windows the window
//! also reports typed characters (`Event::Char`, the system's own layout),
//! so only keys without one are translated here.

pub struct Keyboard {
    shift: bool,
    ctrl: bool,
    altgr: bool,
    caps: bool,
    german: bool,
}

impl Keyboard {
    /// The layout: German when SL_KBD=de, or unset and LANG starts with "de".
    pub fn new() -> Keyboard {
        let german = match std::env::var("SL_KBD").as_deref() {
            Ok(l) => l.eq_ignore_ascii_case("de"),
            Err(_) => std::env::var("LANG").is_ok_and(|l| l.starts_with("de")),
        };
        Keyboard { shift: false, ctrl: false, altgr: false, caps: false, german }
    }

    /// The bytes a key press sends (None for releases and modifiers).
    pub fn key(&mut self, code: u8, pressed: bool) -> Option<Vec<u8>> {
        match code {
            50 | 62 => self.shift = pressed,
            37 | 105 => self.ctrl = pressed,
            108 => self.altgr = pressed,
            66 if pressed => self.caps = !self.caps,
            _ => {}
        }
        if !pressed {
            return None;
        }
        // (On Windows, Esc, Backspace, Tab, Enter and Ctrl+key come as
        // characters too: only the keys without one are translated.)
        let special: &[u8] = match code {
            9 if !cfg!(windows) => b"\x1b",
            22 if !cfg!(windows) => b"\x7f",
            23 if !cfg!(windows) => b"\t",
            36 | 104 if !cfg!(windows) => b"\r",
            111 => b"\x1b[A",
            116 => b"\x1b[B",
            114 => b"\x1b[C",
            113 => b"\x1b[D",
            110 => b"\x1b[H",
            115 => b"\x1b[F",
            119 => b"\x1b[3~",
            112 => b"\x1b[5~",
            117 => b"\x1b[6~",
            118 => b"\x1b[2~",
            _ => b"",
        };
        if !special.is_empty() {
            return Some(special.to_vec());
        }
        // Windows types the characters itself (Event::Char).
        if cfg!(windows) {
            return None;
        }
        let ch = self.char_of(code)?;
        if self.ctrl && ch.is_ascii_alphabetic() {
            return Some(vec![(ch.to_ascii_lowercase() as u8) - b'a' + 1]);
        }
        if self.ctrl {
            return match ch {
                '[' => Some(vec![0x1b]),
                '\\' => Some(vec![0x1c]),
                ']' => Some(vec![0x1d]),
                ' ' | '@' => Some(vec![0]),
                _ => None,
            };
        }
        let mut b = [0u8; 4];
        Some(ch.encode_utf8(&mut b).as_bytes().to_vec())
    }

    fn char_of(&self, code: u8) -> Option<char> {
        // (plain, shift) per key code, US layout
        const US: [(u8, char, char); 47] = [
            (10, '1', '!'), (11, '2', '@'), (12, '3', '#'), (13, '4', '$'), (14, '5', '%'), (15, '6', '^'),
            (16, '7', '&'), (17, '8', '*'), (18, '9', '('), (19, '0', ')'), (20, '-', '_'), (21, '=', '+'),
            (24, 'q', 'Q'), (25, 'w', 'W'), (26, 'e', 'E'), (27, 'r', 'R'), (28, 't', 'T'), (29, 'y', 'Y'),
            (30, 'u', 'U'), (31, 'i', 'I'), (32, 'o', 'O'), (33, 'p', 'P'), (34, '[', '{'), (35, ']', '}'),
            (38, 'a', 'A'), (39, 's', 'S'), (40, 'd', 'D'), (41, 'f', 'F'), (42, 'g', 'G'), (43, 'h', 'H'),
            (44, 'j', 'J'), (45, 'k', 'K'), (46, 'l', 'L'), (47, ';', ':'), (48, '\'', '"'), (49, '`', '~'),
            (51, '\\', '|'), (52, 'z', 'Z'), (53, 'x', 'X'), (54, 'c', 'C'), (55, 'v', 'V'), (56, 'b', 'B'),
            (57, 'n', 'N'), (58, 'm', 'M'), (59, ',', '<'), (60, '.', '>'), (61, '/', '?'),
        ];
        if code == 65 {
            return Some(' ');
        }
        if self.german {
            if self.altgr {
                return match code {
                    16 => Some('{'),
                    17 => Some('['),
                    18 => Some(']'),
                    19 => Some('}'),
                    20 => Some('\\'),
                    24 => Some('@'),
                    26 => Some('€'),
                    35 => Some('~'),
                    94 => Some('|'),
                    _ => None,
                };
            }
            let de = match code {
                11 => Some(('2', '"')),
                12 => Some(('3', '§')),
                16 => Some(('7', '/')),
                17 => Some(('8', '(')),
                18 => Some(('9', ')')),
                19 => Some(('0', '=')),
                15 => Some(('6', '&')),
                20 => Some(('ß', '?')),
                21 => Some(('´', '`')),
                29 => Some(('z', 'Z')),
                52 => Some(('y', 'Y')),
                34 => Some(('ü', 'Ü')),
                35 => Some(('+', '*')),
                47 => Some(('ö', 'Ö')),
                48 => Some(('ä', 'Ä')),
                49 => Some(('^', '°')),
                51 => Some(('#', '\'')),
                59 => Some((',', ';')),
                60 => Some(('.', ':')),
                61 => Some(('-', '_')),
                94 => Some(('<', '>')),
                _ => None,
            };
            if let Some((p, s)) = de {
                return Some(self.pick(p, s));
            }
        }
        let &(_, p, s) = US.iter().find(|e| e.0 == code)?;
        Some(self.pick(p, s))
    }

    fn pick(&self, plain: char, shifted: char) -> char {
        let upper = self.shift ^ (self.caps && plain.is_alphabetic());
        if upper {
            shifted
        } else {
            plain
        }
    }
}

impl Default for Keyboard {
    fn default() -> Self {
        Self::new()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn types_like_a_terminal() {
        let mut k = Keyboard { shift: false, ctrl: false, altgr: false, caps: false, german: true };
        if cfg!(windows) {
            return;
        }
        assert_eq!(k.key(29, true), Some(b"z".to_vec())); // QWERTZ
        k.key(50, true);
        assert_eq!(k.key(16, true), Some(b"/".to_vec()));
        k.key(50, false);
        k.key(108, true);
        assert_eq!(k.key(16, true), Some(b"{".to_vec()));
        k.key(108, false);
        k.key(37, true);
        assert_eq!(k.key(54, true), Some(vec![3])); // Ctrl+C
        k.key(37, false);
        assert_eq!(k.key(111, true), Some(b"\x1b[A".to_vec()));
        assert_eq!(k.key(36, true), Some(b"\r".to_vec()));
    }
}
