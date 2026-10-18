//! AES-128-XTS as used for the Switch's BIS (eMMC partition) encryption:
//! the tweak is the sector number as a big-endian 128-bit value.

use super::aes::Aes;

pub struct Xts {
    data: Aes,
    tweak: Aes,
}

impl Xts {
    /// `key` = data key || tweak key (32 bytes).
    pub fn new(key: &[u8]) -> Xts {
        assert_eq!(key.len(), 32);
        Xts { data: Aes::new(&key[..16]), tweak: Aes::new(&key[16..]) }
    }

    fn initial_tweak(&self, sector: u64) -> [u8; 16] {
        let mut t = (sector as u128).to_be_bytes();
        self.tweak.encrypt_block(&mut t);
        t
    }

    /// Multiply the tweak by x in GF(2^128) (little-endian byte order).
    fn next_tweak(t: &mut [u8; 16]) {
        let carry = t[15] >> 7;
        for i in (1..16).rev() {
            t[i] = (t[i] << 1) | (t[i - 1] >> 7);
        }
        t[0] = (t[0] << 1) ^ if carry != 0 { 0x87 } else { 0 };
    }

    /// Encrypt one sector in place (length a multiple of 16).
    pub fn encrypt_sector(&self, sector: u64, data: &mut [u8]) {
        let mut t = self.initial_tweak(sector);
        for chunk in data.chunks_exact_mut(16) {
            let b: &mut [u8; 16] = chunk.try_into().unwrap();
            for i in 0..16 {
                b[i] ^= t[i];
            }
            self.data.encrypt_block(b);
            for i in 0..16 {
                b[i] ^= t[i];
            }
            Self::next_tweak(&mut t);
        }
    }

    /// Decrypt one sector in place.
    pub fn decrypt_sector(&self, sector: u64, data: &mut [u8]) {
        let mut t = self.initial_tweak(sector);
        for chunk in data.chunks_exact_mut(16) {
            let b: &mut [u8; 16] = chunk.try_into().unwrap();
            for i in 0..16 {
                b[i] ^= t[i];
            }
            self.data.decrypt_block(b);
            for i in 0..16 {
                b[i] ^= t[i];
            }
            Self::next_tweak(&mut t);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn ieee_vector_and_roundtrip() {
        // IEEE 1619 XTS-AES-128 vector 2 (sector 0x3333333333, little-endian
        // tweak there) cannot be used directly with the big-endian tweak, so
        // check against vector 1 (all zero keys/sector 0, where both agree).
        let x = Xts::new(&[0u8; 32]);
        let mut d = [0u8; 32];
        x.encrypt_sector(0, &mut d);
        let want = [
            0x91, 0x7c, 0xf6, 0x9e, 0xbd, 0x68, 0xb2, 0xec, 0x9b, 0x9f, 0xe9, 0xa3, 0xea, 0xdd, 0xa6, 0x92, 0xcd, 0x43,
            0xd2, 0xf5, 0x95, 0x98, 0xed, 0x85, 0x8c, 0x02, 0xc2, 0x65, 0x2f, 0xbf, 0x92, 0x2e,
        ];
        assert_eq!(d, want);
        let key: Vec<u8> = (0..32).collect();
        let x = Xts::new(&key);
        let plain: Vec<u8> = (0..0x4000).map(|i| (i * 7) as u8).collect();
        let mut buf = plain.clone();
        x.encrypt_sector(0x1234, &mut buf);
        // Reference value from an independent XTS implementation with the
        // same big-endian tweak.
        assert_eq!(
            buf[..16],
            [0x29, 0xe2, 0x88, 0x84, 0x48, 0x34, 0xc9, 0x6a, 0xc8, 0x0b, 0x9d, 0x2a, 0x09, 0x50, 0x8c, 0xee]
        );
        x.decrypt_sector(0x1234, &mut buf);
        assert_eq!(buf, plain);
    }
}
