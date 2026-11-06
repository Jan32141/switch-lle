//! AES-128/192/256 block cipher (FIPS-197).
//!
//! Used by the Security Engine model and by the AArch64 `AESE/AESD/AESMC/AESIMC`
//! instructions. The S-boxes are derived at compile time from the field
//! definition instead of being pasted in as tables.

const fn gf_mul(mut a: u8, mut b: u8) -> u8 {
    let mut p = 0u8;
    while b != 0 {
        if b & 1 != 0 {
            p ^= a;
        }
        let hi = a & 0x80;
        a <<= 1;
        if hi != 0 {
            a ^= 0x1b;
        }
        b >>= 1;
    }
    p
}

const fn gf_inv(a: u8) -> u8 {
    if a == 0 {
        return 0;
    }
    // a^254 == a^-1 in GF(2^8)
    let mut result = 1u8;
    let mut base = a;
    let mut e = 254u32;
    while e != 0 {
        if e & 1 != 0 {
            result = gf_mul(result, base);
        }
        base = gf_mul(base, base);
        e >>= 1;
    }
    result
}

const fn build_sbox() -> [u8; 256] {
    let mut s = [0u8; 256];
    let mut i = 0;
    while i < 256 {
        let x = gf_inv(i as u8);
        let v = x ^ x.rotate_left(1) ^ x.rotate_left(2) ^ x.rotate_left(3) ^ x.rotate_left(4) ^ 0x63;
        s[i] = v;
        i += 1;
    }
    s
}

const fn build_inv_sbox(s: &[u8; 256]) -> [u8; 256] {
    let mut inv = [0u8; 256];
    let mut i = 0;
    while i < 256 {
        inv[s[i] as usize] = i as u8;
        i += 1;
    }
    inv
}

pub const SBOX: [u8; 256] = build_sbox();
pub const INV_SBOX: [u8; 256] = build_inv_sbox(&SBOX);

/// Expanded AES key schedule.
#[derive(Clone)]
pub struct Aes {
    rounds: usize,
    round_keys: [[u8; 16]; 15],
    /// Decryption round keys for the AES instructions (InvMixColumns of
    /// rounds 1..rounds), when the host has them.
    dec_keys: Option<[[u8; 16]; 15]>,
}

/// Does the host have the AES instructions (AES-NI)?
fn host_aes() -> bool {
    #[cfg(target_arch = "x86_64")]
    {
        static HAS: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
        *HAS.get_or_init(|| std::arch::is_x86_feature_detected!("aes") && std::arch::is_x86_feature_detected!("sse2"))
    }
    #[cfg(not(target_arch = "x86_64"))]
    {
        false
    }
}

#[cfg(target_arch = "x86_64")]
mod ni {
    use std::arch::x86_64::*;

    #[target_feature(enable = "aes,sse2")]
    pub unsafe fn encrypt(keys: &[[u8; 16]; 15], rounds: usize, block: &mut [u8; 16]) {
        let k = |r: usize| _mm_loadu_si128(keys[r].as_ptr() as *const __m128i);
        let mut x = _mm_xor_si128(_mm_loadu_si128(block.as_ptr() as *const __m128i), k(0));
        for r in 1..rounds {
            x = _mm_aesenc_si128(x, k(r));
        }
        x = _mm_aesenclast_si128(x, k(rounds));
        _mm_storeu_si128(block.as_mut_ptr() as *mut __m128i, x);
    }

    #[target_feature(enable = "aes,sse2")]
    pub unsafe fn decrypt(enc: &[[u8; 16]; 15], dec: &[[u8; 16]; 15], rounds: usize, block: &mut [u8; 16]) {
        let k = |t: &[[u8; 16]; 15], r: usize| _mm_loadu_si128(t[r].as_ptr() as *const __m128i);
        let mut x = _mm_xor_si128(_mm_loadu_si128(block.as_ptr() as *const __m128i), k(enc, rounds));
        for r in (1..rounds).rev() {
            x = _mm_aesdec_si128(x, k(dec, r));
        }
        x = _mm_aesdeclast_si128(x, k(enc, 0));
        _mm_storeu_si128(block.as_mut_ptr() as *mut __m128i, x);
    }

    /// Encrypt up to 8 blocks at once (interleaved: AES-NI rounds of
    /// independent blocks overlap).
    #[target_feature(enable = "aes,sse2")]
    pub unsafe fn encrypt8(keys: &[[u8; 16]; 15], rounds: usize, blocks: &mut [[u8; 16]]) {
        let n = blocks.len().min(8);
        let k = |r: usize| _mm_loadu_si128(keys[r].as_ptr() as *const __m128i);
        let mut x = [_mm_setzero_si128(); 8];
        let k0 = k(0);
        for i in 0..n {
            x[i] = _mm_xor_si128(_mm_loadu_si128(blocks[i].as_ptr() as *const __m128i), k0);
        }
        for r in 1..rounds {
            let kr = k(r);
            for xi in x.iter_mut() {
                *xi = _mm_aesenc_si128(*xi, kr);
            }
        }
        let kl = k(rounds);
        for i in 0..n {
            _mm_storeu_si128(blocks[i].as_mut_ptr() as *mut __m128i, _mm_aesenclast_si128(x[i], kl));
        }
    }

    /// The equivalent inverse cipher's round keys.
    #[target_feature(enable = "aes,sse2")]
    pub unsafe fn dec_keys(enc: &[[u8; 16]; 15], rounds: usize) -> [[u8; 16]; 15] {
        let mut out = *enc;
        for r in 1..rounds {
            let k = _mm_aesimc_si128(_mm_loadu_si128(enc[r].as_ptr() as *const __m128i));
            _mm_storeu_si128(out[r].as_mut_ptr() as *mut __m128i, k);
        }
        out
    }
}

impl Aes {
    /// Create a cipher from a 16, 24 or 32 byte key.
    pub fn new(key: &[u8]) -> Aes {
        let nk = key.len() / 4;
        assert!(matches!(nk, 4 | 6 | 8), "invalid AES key length {}", key.len());
        let rounds = nk + 6;
        let total_words = 4 * (rounds + 1);
        let mut w = vec![[0u8; 4]; total_words];
        for i in 0..nk {
            w[i].copy_from_slice(&key[4 * i..4 * i + 4]);
        }
        let mut rcon = 1u8;
        for i in nk..total_words {
            let mut t = w[i - 1];
            if i % nk == 0 {
                t = [SBOX[t[1] as usize], SBOX[t[2] as usize], SBOX[t[3] as usize], SBOX[t[0] as usize]];
                t[0] ^= rcon;
                rcon = gf_mul(rcon, 2);
            } else if nk > 6 && i % nk == 4 {
                for b in t.iter_mut() {
                    *b = SBOX[*b as usize];
                }
            }
            for j in 0..4 {
                w[i][j] = w[i - nk][j] ^ t[j];
            }
        }
        let mut round_keys = [[0u8; 16]; 15];
        for r in 0..=rounds {
            for c in 0..4 {
                round_keys[r][4 * c..4 * c + 4].copy_from_slice(&w[4 * r + c]);
            }
        }
        #[cfg(target_arch = "x86_64")]
        // SAFETY: the host has the AES instructions.
        let dec_keys = host_aes().then(|| unsafe { ni::dec_keys(&round_keys, rounds) });
        #[cfg(not(target_arch = "x86_64"))]
        let dec_keys = None;
        Aes { rounds, round_keys, dec_keys }
    }

    /// Round key `r` (0..=rounds) of the expanded schedule.
    pub fn round_key(&self, r: usize) -> [u8; 16] {
        self.round_keys[r]
    }

    pub fn rounds(&self) -> usize {
        self.rounds
    }

    pub fn encrypt_block(&self, block: &mut [u8; 16]) {
        #[cfg(target_arch = "x86_64")]
        if self.dec_keys.is_some() {
            // SAFETY: dec_keys is only set when the host has AES-NI.
            unsafe { ni::encrypt(&self.round_keys, self.rounds, block) };
            return;
        }
        self.encrypt_block_soft(block);
    }

    /// Encrypt independent blocks (ECB) in place.
    pub fn encrypt_blocks(&self, blocks: &mut [[u8; 16]]) {
        #[cfg(target_arch = "x86_64")]
        if self.dec_keys.is_some() {
            for c in blocks.chunks_mut(8) {
                // SAFETY: dec_keys is only set when the host has AES-NI.
                unsafe { ni::encrypt8(&self.round_keys, self.rounds, c) };
            }
            return;
        }
        for b in blocks.iter_mut() {
            self.encrypt_block_soft(b);
        }
    }

    fn encrypt_block_soft(&self, block: &mut [u8; 16]) {
        add_round_key(block, &self.round_keys[0]);
        for r in 1..self.rounds {
            sub_bytes(block);
            shift_rows(block);
            mix_columns(block);
            add_round_key(block, &self.round_keys[r]);
        }
        sub_bytes(block);
        shift_rows(block);
        add_round_key(block, &self.round_keys[self.rounds]);
    }

    pub fn decrypt_block(&self, block: &mut [u8; 16]) {
        #[cfg(target_arch = "x86_64")]
        if let Some(dec) = &self.dec_keys {
            // SAFETY: dec_keys is only set when the host has AES-NI.
            unsafe { ni::decrypt(&self.round_keys, dec, self.rounds, block) };
            return;
        }
        self.decrypt_block_soft(block);
    }

    fn decrypt_block_soft(&self, block: &mut [u8; 16]) {
        add_round_key(block, &self.round_keys[self.rounds]);
        for r in (1..self.rounds).rev() {
            inv_shift_rows(block);
            inv_sub_bytes(block);
            add_round_key(block, &self.round_keys[r]);
            inv_mix_columns(block);
        }
        inv_shift_rows(block);
        inv_sub_bytes(block);
        add_round_key(block, &self.round_keys[0]);
    }
}

pub fn add_round_key(s: &mut [u8; 16], k: &[u8; 16]) {
    for i in 0..16 {
        s[i] ^= k[i];
    }
}

pub fn sub_bytes(s: &mut [u8; 16]) {
    for b in s.iter_mut() {
        *b = SBOX[*b as usize];
    }
}

pub fn inv_sub_bytes(s: &mut [u8; 16]) {
    for b in s.iter_mut() {
        *b = INV_SBOX[*b as usize];
    }
}

/// State is column-major: byte index = row + 4 * column.
pub fn shift_rows(s: &mut [u8; 16]) {
    let t = *s;
    for c in 0..4 {
        for r in 0..4 {
            s[r + 4 * c] = t[r + 4 * ((c + r) % 4)];
        }
    }
}

pub fn inv_shift_rows(s: &mut [u8; 16]) {
    let t = *s;
    for c in 0..4 {
        for r in 0..4 {
            s[r + 4 * ((c + r) % 4)] = t[r + 4 * c];
        }
    }
}

pub fn mix_columns(s: &mut [u8; 16]) {
    for c in 0..4 {
        let a = [s[4 * c], s[4 * c + 1], s[4 * c + 2], s[4 * c + 3]];
        s[4 * c] = gf_mul(a[0], 2) ^ gf_mul(a[1], 3) ^ a[2] ^ a[3];
        s[4 * c + 1] = a[0] ^ gf_mul(a[1], 2) ^ gf_mul(a[2], 3) ^ a[3];
        s[4 * c + 2] = a[0] ^ a[1] ^ gf_mul(a[2], 2) ^ gf_mul(a[3], 3);
        s[4 * c + 3] = gf_mul(a[0], 3) ^ a[1] ^ a[2] ^ gf_mul(a[3], 2);
    }
}

pub fn inv_mix_columns(s: &mut [u8; 16]) {
    for c in 0..4 {
        let a = [s[4 * c], s[4 * c + 1], s[4 * c + 2], s[4 * c + 3]];
        s[4 * c] = gf_mul(a[0], 14) ^ gf_mul(a[1], 11) ^ gf_mul(a[2], 13) ^ gf_mul(a[3], 9);
        s[4 * c + 1] = gf_mul(a[0], 9) ^ gf_mul(a[1], 14) ^ gf_mul(a[2], 11) ^ gf_mul(a[3], 13);
        s[4 * c + 2] = gf_mul(a[0], 13) ^ gf_mul(a[1], 9) ^ gf_mul(a[2], 14) ^ gf_mul(a[3], 11);
        s[4 * c + 3] = gf_mul(a[0], 11) ^ gf_mul(a[1], 13) ^ gf_mul(a[2], 9) ^ gf_mul(a[3], 14);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn hex(s: &str) -> Vec<u8> {
        (0..s.len()).step_by(2).map(|i| u8::from_str_radix(&s[i..i + 2], 16).unwrap()).collect()
    }

    #[test]
    fn fips197_vectors() {
        let pt: [u8; 16] = hex("00112233445566778899aabbccddeeff").try_into().unwrap();
        for (key, ct) in [
            ("000102030405060708090a0b0c0d0e0f", "69c4e0d86a7b0430d8cdb78070b4c55a"),
            ("000102030405060708090a0b0c0d0e0f1011121314151617", "dda97ca4864cdfe06eaf70a0ec0d7191"),
            ("000102030405060708090a0b0c0d0e0f101112131415161718191a1b1c1d1e1f", "8ea2b7ca516745bfeafc49904b496089"),
        ] {
            let aes = Aes::new(&hex(key));
            let mut b = pt;
            aes.encrypt_block(&mut b);
            assert_eq!(b.to_vec(), hex(ct));
            aes.decrypt_block(&mut b);
            assert_eq!(b, pt);
        }
    }
}

#[cfg(test)]
mod ni_tests {
    use super::*;

    /// The AES instructions give what the software cipher gives (all key
    /// sizes, both directions).
    #[test]
    fn hardware_matches_software() {
        let mut seed = 0x1234_5678_9abc_def0u64;
        let mut byte = || {
            seed ^= seed << 13;
            seed ^= seed >> 7;
            seed ^= seed << 17;
            seed as u8
        };
        for len in [16, 24, 32] {
            for _ in 0..50 {
                let key: Vec<u8> = (0..len).map(|_| byte()).collect();
                let aes = Aes::new(&key);
                let plain: [u8; 16] = std::array::from_fn(|_| byte());
                let (mut a, mut b) = (plain, plain);
                aes.encrypt_block(&mut a);
                aes.encrypt_block_soft(&mut b);
                assert_eq!(a, b, "encrypt, key length {}", len);
                aes.decrypt_block(&mut a);
                aes.decrypt_block_soft(&mut b);
                assert_eq!(a, plain, "decrypt, key length {}", len);
                assert_eq!(b, plain);
            }
        }
    }
}
