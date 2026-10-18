//! SHA-1 / SHA-224 / SHA-256 (FIPS 180-4), with access to the raw chaining
//! state so the Security Engine can do multi-part hashes the way the hardware
//! does (feed blocks now, pad later).

const K256: [u32; 64] = [
    0x428a2f98, 0x71374491, 0xb5c0fbcf, 0xe9b5dba5, 0x3956c25b, 0x59f111f1, 0x923f82a4, 0xab1c5ed5, 0xd807aa98,
    0x12835b01, 0x243185be, 0x550c7dc3, 0x72be5d74, 0x80deb1fe, 0x9bdc06a7, 0xc19bf174, 0xe49b69c1, 0xefbe4786,
    0x0fc19dc6, 0x240ca1cc, 0x2de92c6f, 0x4a7484aa, 0x5cb0a9dc, 0x76f988da, 0x983e5152, 0xa831c66d, 0xb00327c8,
    0xbf597fc7, 0xc6e00bf3, 0xd5a79147, 0x06ca6351, 0x14292967, 0x27b70a85, 0x2e1b2138, 0x4d2c6dfc, 0x53380d13,
    0x650a7354, 0x766a0abb, 0x81c2c92e, 0x92722c85, 0xa2bfe8a1, 0xa81a664b, 0xc24b8b70, 0xc76c51a3, 0xd192e819,
    0xd6990624, 0xf40e3585, 0x106aa070, 0x19a4c116, 0x1e376c08, 0x2748774c, 0x34b0bcb5, 0x391c0cb3, 0x4ed8aa4a,
    0x5b9cca4f, 0x682e6ff3, 0x748f82ee, 0x78a5636f, 0x84c87814, 0x8cc70208, 0x90befffa, 0xa4506ceb, 0xbef9a3f7,
    0xc67178f2,
];

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ShaKind {
    Sha1,
    Sha224,
    Sha256,
}

impl ShaKind {
    pub fn digest_len(self) -> usize {
        match self {
            ShaKind::Sha1 => 20,
            ShaKind::Sha224 => 28,
            ShaKind::Sha256 => 32,
        }
    }

    fn initial_state(self) -> [u32; 8] {
        match self {
            ShaKind::Sha1 => [0x67452301, 0xefcdab89, 0x98badcfe, 0x10325476, 0xc3d2e1f0, 0, 0, 0],
            ShaKind::Sha224 => {
                [0xc1059ed8, 0x367cd507, 0x3070dd17, 0xf70e5939, 0xffc00b31, 0x68581511, 0x64f98fa7, 0xbefa4fa4]
            }
            ShaKind::Sha256 => {
                [0x6a09e667, 0xbb67ae85, 0x3c6ef372, 0xa54ff53a, 0x510e527f, 0x9b05688c, 0x1f83d9ab, 0x5be0cd19]
            }
        }
    }
}

/// Incremental hasher.
#[derive(Clone)]
pub struct Sha {
    pub kind: ShaKind,
    pub state: [u32; 8],
    buf: Vec<u8>,
    total: u64,
}

impl Sha {
    pub fn new(kind: ShaKind) -> Sha {
        Sha { kind, state: kind.initial_state(), buf: Vec::with_capacity(64), total: 0 }
    }

    /// Resume from an intermediate chaining state after `total` bytes
    /// (which must be a multiple of the 64-byte block size).
    pub fn with_state(kind: ShaKind, state: [u32; 8], total: u64) -> Sha {
        Sha { kind, state, buf: Vec::with_capacity(64), total }
    }

    pub fn update(&mut self, mut data: &[u8]) {
        self.total += data.len() as u64;
        if !self.buf.is_empty() {
            let take = (64 - self.buf.len()).min(data.len());
            self.buf.extend_from_slice(&data[..take]);
            data = &data[take..];
            if self.buf.len() == 64 {
                let block: [u8; 64] = self.buf[..].try_into().unwrap();
                self.compress(&block);
                self.buf.clear();
            }
        }
        while data.len() >= 64 {
            self.compress(data[..64].try_into().unwrap());
            data = &data[64..];
        }
        self.buf.extend_from_slice(data);
    }

    /// Finish the hash. `total_len_override` lets the SE supply the
    /// message length programmed in `SE_SHA_MSG_LENGTH` instead of the
    /// number of bytes this hasher happened to see.
    pub fn finish_with_len(mut self, total_len_override: Option<u64>) -> Vec<u8> {
        let bit_len = total_len_override.unwrap_or(self.total) * 8;
        let mut pad = vec![0x80u8];
        while (self.buf.len() + pad.len()) % 64 != 56 {
            pad.push(0);
        }
        pad.extend_from_slice(&bit_len.to_be_bytes());
        let saved_total = self.total;
        self.update(&pad);
        self.total = saved_total;
        debug_assert!(self.buf.is_empty());
        let mut out = Vec::with_capacity(32);
        for w in &self.state {
            out.extend_from_slice(&w.to_be_bytes());
        }
        out.truncate(self.kind.digest_len());
        out
    }

    pub fn finish(self) -> Vec<u8> {
        self.finish_with_len(None)
    }

    fn compress(&mut self, block: &[u8; 64]) {
        match self.kind {
            ShaKind::Sha1 => self.compress1(block),
            _ => self.compress256(block),
        }
    }

    fn compress256(&mut self, block: &[u8; 64]) {
        let mut w = [0u32; 64];
        for i in 0..16 {
            w[i] = u32::from_be_bytes(block[4 * i..4 * i + 4].try_into().unwrap());
        }
        for i in 16..64 {
            let s0 = w[i - 15].rotate_right(7) ^ w[i - 15].rotate_right(18) ^ (w[i - 15] >> 3);
            let s1 = w[i - 2].rotate_right(17) ^ w[i - 2].rotate_right(19) ^ (w[i - 2] >> 10);
            w[i] = w[i - 16].wrapping_add(s0).wrapping_add(w[i - 7]).wrapping_add(s1);
        }
        let [mut a, mut b, mut c, mut d, mut e, mut f, mut g, mut h] = self.state;
        for i in 0..64 {
            let s1 = e.rotate_right(6) ^ e.rotate_right(11) ^ e.rotate_right(25);
            let ch = (e & f) ^ (!e & g);
            let t1 = h.wrapping_add(s1).wrapping_add(ch).wrapping_add(K256[i]).wrapping_add(w[i]);
            let s0 = a.rotate_right(2) ^ a.rotate_right(13) ^ a.rotate_right(22);
            let maj = (a & b) ^ (a & c) ^ (b & c);
            let t2 = s0.wrapping_add(maj);
            h = g;
            g = f;
            f = e;
            e = d.wrapping_add(t1);
            d = c;
            c = b;
            b = a;
            a = t1.wrapping_add(t2);
        }
        for (s, v) in self.state.iter_mut().zip([a, b, c, d, e, f, g, h]) {
            *s = s.wrapping_add(v);
        }
    }

    fn compress1(&mut self, block: &[u8; 64]) {
        let mut w = [0u32; 80];
        for i in 0..16 {
            w[i] = u32::from_be_bytes(block[4 * i..4 * i + 4].try_into().unwrap());
        }
        for i in 16..80 {
            w[i] = (w[i - 3] ^ w[i - 8] ^ w[i - 14] ^ w[i - 16]).rotate_left(1);
        }
        let [mut a, mut b, mut c, mut d, mut e, ..] = self.state;
        for (i, wi) in w.iter().enumerate() {
            let (f, k) = match i {
                0..=19 => ((b & c) | (!b & d), 0x5a827999),
                20..=39 => (b ^ c ^ d, 0x6ed9eba1),
                40..=59 => ((b & c) | (b & d) | (c & d), 0x8f1bbcdc),
                _ => (b ^ c ^ d, 0xca62c1d6),
            };
            let t = a.rotate_left(5).wrapping_add(f).wrapping_add(e).wrapping_add(k).wrapping_add(*wi);
            e = d;
            d = c;
            c = b.rotate_left(30);
            b = a;
            a = t;
        }
        for (s, v) in self.state.iter_mut().zip([a, b, c, d, e]) {
            *s = s.wrapping_add(v);
        }
    }
}

pub fn sha256(data: &[u8]) -> [u8; 32] {
    let mut h = Sha::new(ShaKind::Sha256);
    h.update(data);
    h.finish().try_into().unwrap()
}

#[cfg(test)]
mod tests {
    use super::*;

    fn hexs(b: &[u8]) -> String {
        b.iter().map(|x| format!("{:02x}", x)).collect()
    }

    #[test]
    fn vectors() {
        assert_eq!(hexs(&sha256(b"abc")), "ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad");
        assert_eq!(hexs(&sha256(b"")), "e3b0c44298fc1c149afbf4c8996fb92427ae41e4649b934ca495991b7852b855");
        let long = vec![b'a'; 1000];
        let mut h = Sha::new(ShaKind::Sha256);
        for chunk in long.chunks(37) {
            h.update(chunk);
        }
        assert_eq!(hexs(&h.finish()), hexs(&sha256(&long)));
        let mut h = Sha::new(ShaKind::Sha1);
        h.update(b"abc");
        assert_eq!(hexs(&h.finish()), "a9993e364706816aba3e25717850c26c9cd0d89d");
        let mut h = Sha::new(ShaKind::Sha224);
        h.update(b"abc");
        assert_eq!(hexs(&h.finish()), "23097d223405d8228642a477bda255b32aadbce4bda0b3f7e36c9da7");
    }
}
