//! AES-128-CMAC (RFC 4493), HMAC-SHA256 (RFC 2104) and the AES-ECB/CTR
//! helpers host-side tools need (NCA and save data handling).

use super::aes::Aes;
use super::sha::sha256;

fn dbl(b: &[u8; 16]) -> [u8; 16] {
    let mut out = [0u8; 16];
    for i in 0..16 {
        out[i] = (b[i] << 1) | if i < 15 { b[i + 1] >> 7 } else { 0 };
    }
    if b[0] & 0x80 != 0 {
        out[15] ^= 0x87;
    }
    out
}

/// AES-128-CMAC of `data` under `key`.
pub fn cmac(key: &[u8], data: &[u8]) -> [u8; 16] {
    let aes = Aes::new(key);
    let mut l = [0u8; 16];
    aes.encrypt_block(&mut l);
    let k1 = dbl(&l);
    let k2 = dbl(&k1);
    let n = data.len().div_ceil(16).max(1);
    let complete = !data.is_empty() && data.len() % 16 == 0;
    let mut x = [0u8; 16];
    for i in 0..n {
        let mut block = [0u8; 16];
        let chunk = &data[(16 * i).min(data.len())..(16 * i + 16).min(data.len())];
        block[..chunk.len()].copy_from_slice(chunk);
        if i == n - 1 {
            if complete {
                for j in 0..16 {
                    block[j] ^= k1[j];
                }
            } else {
                block[chunk.len()] = 0x80;
                for j in 0..16 {
                    block[j] ^= k2[j];
                }
            }
        }
        for j in 0..16 {
            x[j] ^= block[j];
        }
        aes.encrypt_block(&mut x);
    }
    x
}

/// HMAC-SHA256.
pub fn hmac_sha256(key: &[u8], data: &[u8]) -> [u8; 32] {
    let mut k = [0u8; 64];
    if key.len() > 64 {
        k[..32].copy_from_slice(&sha256(key));
    } else {
        k[..key.len()].copy_from_slice(key);
    }
    let mut inner: Vec<u8> = k.iter().map(|b| b ^ 0x36).collect();
    inner.extend_from_slice(data);
    let mut outer: Vec<u8> = k.iter().map(|b| b ^ 0x5c).collect();
    outer.extend_from_slice(&sha256(&inner));
    sha256(&outer)
}

/// AES-128-ECB decryption of one block.
pub fn ecb_decrypt(key: &[u8], block: &[u8]) -> [u8; 16] {
    let mut b: [u8; 16] = block.try_into().unwrap();
    Aes::new(key).decrypt_block(&mut b);
    b
}

/// AES-128-CTR in place; `ctr` is the 128-bit big-endian counter of the
/// first block of `data`.
pub fn ctr_crypt(key: &[u8], ctr: u128, data: &mut [u8]) {
    let aes = Aes::new(key);
    for (i, chunk) in data.chunks_mut(16).enumerate() {
        let mut ks = ctr.wrapping_add(i as u128).to_be_bytes();
        aes.encrypt_block(&mut ks);
        for (d, k) in chunk.iter_mut().zip(ks) {
            *d ^= k;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn unhex(s: &str) -> Vec<u8> {
        (0..s.len()).step_by(2).map(|i| u8::from_str_radix(&s[i..i + 2], 16).unwrap()).collect()
    }

    #[test]
    fn cmac_rfc4493() {
        let key = unhex("2b7e151628aed2a6abf7158809cf4f3c");
        assert_eq!(cmac(&key, &[]).to_vec(), unhex("bb1d6929e95937287fa37d129b756746"));
        let m = unhex("6bc1bee22e409f96e93d7e117393172a");
        assert_eq!(cmac(&key, &m).to_vec(), unhex("070a16b46b4d4144f79bdd9dd04a287c"));
        let m = unhex("6bc1bee22e409f96e93d7e117393172aae2d8a571e03ac9c9eb76fac45af8e5130c81c46a35ce411");
        assert_eq!(cmac(&key, &m).to_vec(), unhex("dfa66747de9ae63030ca32611497c827"));
    }

    #[test]
    fn hmac_rfc4231() {
        let h = hmac_sha256(&[0x0b; 20], b"Hi There");
        assert_eq!(h.to_vec(), unhex("b0344c61d8db38535ca8afceaf0bf12b881dc200c9833da726e9376c2e32cff7"));
    }
}
