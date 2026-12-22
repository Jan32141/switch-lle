//! Minimal unsigned big-integer modular exponentiation for the SE RSA unit.
//!
//! Numbers are little-endian `u32` limb vectors. Exponentiation uses
//! Montgomery multiplication (CIOS) which requires an odd modulus; RSA moduli
//! always are. Even moduli fall back to a slow shift-and-subtract reduction.

pub type Limbs = Vec<u32>;

pub fn from_le_bytes(b: &[u8]) -> Limbs {
    let mut v: Limbs = b
        .chunks(4)
        .map(|c| {
            let mut w = [0u8; 4];
            w[..c.len()].copy_from_slice(c);
            u32::from_le_bytes(w)
        })
        .collect();
    if v.is_empty() {
        v.push(0);
    }
    v
}

pub fn to_le_bytes(v: &[u32], len: usize) -> Vec<u8> {
    let mut out: Vec<u8> = v.iter().flat_map(|w| w.to_le_bytes()).collect();
    out.resize(len, 0);
    out
}

fn is_zero(v: &[u32]) -> bool {
    v.iter().all(|&w| w == 0)
}

fn cmp(a: &[u32], b: &[u32]) -> std::cmp::Ordering {
    let n = a.len().max(b.len());
    for i in (0..n).rev() {
        let x = a.get(i).copied().unwrap_or(0);
        let y = b.get(i).copied().unwrap_or(0);
        if x != y {
            return x.cmp(&y);
        }
    }
    std::cmp::Ordering::Equal
}

fn sub_in_place(a: &mut [u32], b: &[u32]) {
    let mut borrow = 0i64;
    for i in 0..a.len() {
        let d = a[i] as i64 - b.get(i).copied().unwrap_or(0) as i64 - borrow;
        if d < 0 {
            a[i] = (d + (1i64 << 32)) as u32;
            borrow = 1;
        } else {
            a[i] = d as u32;
            borrow = 0;
        }
    }
}

/// a mod m via binary long division (slow, only used for setup / even moduli).
fn rem(a: &[u32], m: &[u32]) -> Limbs {
    let n = m.len();
    let mut r: Limbs = vec![0; n + 1];
    for i in (0..a.len() * 32).rev() {
        // r = r*2 + bit
        let mut carry = (a[i / 32] >> (i % 32)) & 1;
        for w in r.iter_mut() {
            let nc = *w >> 31;
            *w = (*w << 1) | carry;
            carry = nc;
        }
        if cmp(&r, m) != std::cmp::Ordering::Less {
            sub_in_place(&mut r, m);
        }
    }
    r.truncate(n);
    r
}

fn mul_mod_slow(a: &[u32], b: &[u32], m: &[u32]) -> Limbs {
    let mut prod = vec![0u32; a.len() + b.len()];
    for i in 0..a.len() {
        let mut carry = 0u64;
        for j in 0..b.len() {
            let t = prod[i + j] as u64 + a[i] as u64 * b[j] as u64 + carry;
            prod[i + j] = t as u32;
            carry = t >> 32;
        }
        prod[i + b.len()] = carry as u32;
    }
    rem(&prod, m)
}

struct Mont {
    m: Limbs,
    m_inv: u32, // -m^-1 mod 2^32
}

impl Mont {
    fn new(m: Limbs) -> Mont {
        // Newton iteration for m0^-1 mod 2^32
        let m0 = m[0];
        let mut inv: u32 = 1;
        for _ in 0..5 {
            inv = inv.wrapping_mul(2u32.wrapping_sub(m0.wrapping_mul(inv)));
        }
        Mont { m, m_inv: inv.wrapping_neg() }
    }

    fn mul(&self, a: &[u32], b: &[u32]) -> Limbs {
        let n = self.m.len();
        let mut t = vec![0u32; n + 2];
        for i in 0..n {
            let mut c = 0u64;
            for j in 0..n {
                let s = t[j] as u64 + a[i] as u64 * b[j] as u64 + c;
                t[j] = s as u32;
                c = s >> 32;
            }
            let s = t[n] as u64 + c;
            t[n] = s as u32;
            t[n + 1] = (s >> 32) as u32;
            let mq = t[0].wrapping_mul(self.m_inv);
            let s = t[0] as u64 + mq as u64 * self.m[0] as u64;
            let mut c = s >> 32;
            for j in 1..n {
                let s = t[j] as u64 + mq as u64 * self.m[j] as u64 + c;
                t[j - 1] = s as u32;
                c = s >> 32;
            }
            let s = t[n] as u64 + c;
            t[n - 1] = s as u32;
            t[n] = t[n + 1] + (s >> 32) as u32;
            t[n + 1] = 0;
        }
        let mut r: Limbs = t[..n + 1].to_vec();
        if cmp(&r, &self.m) != std::cmp::Ordering::Less {
            sub_in_place(&mut r, &self.m);
        }
        r.truncate(n);
        r
    }
}

/// base^exp mod m. All operands little-endian limbs. Result has m.len() limbs.
pub fn modpow(base: &[u32], exp: &[u32], m: &[u32]) -> Limbs {
    let mut m: Limbs = m.to_vec();
    while m.len() > 1 && *m.last().unwrap() == 0 {
        m.pop();
    }
    let n = m.len();
    if is_zero(&m) {
        return vec![0; n];
    }
    let base = rem(base, &m);
    if m[0] & 1 == 0 {
        let mut result = rem(&[1], &m);
        for i in (0..exp.len() * 32).rev() {
            result = mul_mod_slow(&result, &result, &m);
            if (exp[i / 32] >> (i % 32)) & 1 != 0 {
                result = mul_mod_slow(&result, &base, &m);
            }
        }
        return result;
    }
    let mont = Mont::new(m.clone());
    // R = 2^(32n); R mod m and R^2 mod m
    let mut r = vec![0u32; n + 1];
    r[n] = 1;
    let r_mod = rem(&r, &m);
    let mut r2 = vec![0u32; 2 * n + 1];
    r2[2 * n] = 1;
    let r2_mod = rem(&r2, &m);
    let base_m = mont.mul(&base, &r2_mod);
    let mut acc = r_mod;
    for i in (0..exp.len() * 32).rev() {
        acc = mont.mul(&acc, &acc);
        if (exp[i / 32] >> (i % 32)) & 1 != 0 {
            acc = mont.mul(&acc, &base_m);
        }
    }
    let mut one = vec![0u32; n];
    one[0] = 1;
    mont.mul(&acc, &one)
}

#[cfg(test)]
mod tests {
    #[test]
    fn modpow_full_2048bit_vector() {
        // Ground truth computed in Python: base^65537 mod N (random 2048-bit N).
        let base: [u32; 64] = [0x89463e85, 0x1ff49b78, 0xf91e1d4c, 0xec1b8ca1, 0x60e7a113, 0x142c3fe8, 0x8d5288f1, 0x4b0dbb41, 0xd453dd32, 0xa0ee89ae, 0x9e574f7a, 0xe2acf72f, 0xdc98d2c1, 0x5c941cf0, 0x93cd59bf, 0x3139d32c, 0xb45ed1f0, 0x11ce5dd2, 0x0bbb2599, 0xa9488d99, 0x3a578a8e, 0xc5e7ce8a, 0x4a15544d, 0xfc377a4c, 0x146d3f31, 0xdaf61a26, 0x3b982ef8, 0xddd1dfb2, 0x19db3ad0, 0x614ff3d7, 0x47294739, 0x7412b293, 0xa2bc372f, 0xd58842de, 0x5d65a441, 0x29a3b2e9, 0x5ec42e08, 0x5af30553, 0x35a240ae, 0xab9099a4, 0x4458a885, 0xb3aa7efe, 0xefc89849, 0xaefcfad8, 0xa5e5a5ab, 0x12476f57, 0x9bf00273, 0xa28defe3, 0x2bcfbe01, 0x88bd6407, 0xbaa80dd4, 0x3eabedcb, 0x29d4beef, 0x7656af72, 0x6123fdf7, 0x451b4cf3, 0xfd5166e6, 0xece66fa2, 0xa3d70628, 0xb02b61c4, 0x8e944239, 0x3838b326, 0xaf42e12f, 0x5304317f];
        let exp: [u32; 1] = [0x00010001];
        let m: [u32; 64] = [0xa3b1799d, 0x1c80317f, 0x06671ad1, 0xbdd640fb, 0x46685257, 0x3eb13b90, 0x392456de, 0x23b8c1e9, 0xbc8960a9, 0x1a3d1fa7, 0xad3c2d6d, 0xbd9c66b3, 0xe465e150, 0x8b9d2434, 0x16419f82, 0x972a8469, 0x6c031199, 0x0822e8f3, 0x07a0ca6e, 0x17fc695a, 0x37f8a88b, 0x3b8faa18, 0x815ef6d1, 0x9a1de644, 0x06cb0fb3, 0x8fadc1a6, 0x32e70629, 0xb74d0fb1, 0xa65ed389, 0xb38a088c, 0x8b8148f6, 0x6b65a6a4, 0x386ecbe0, 0x72ff5d2a, 0x96da1dac, 0x47378190, 0xcf36d58b, 0xde8a774b, 0x01a9e71f, 0xc241330b, 0xce4a2bbd, 0x28df6ec4, 0xb2b9437a, 0x6c307511, 0x571aa876, 0x47229389, 0x27cd8130, 0x371ecd7b, 0xf50bea63, 0xc37459ee, 0x562b0f79, 0x1a2a73ed, 0x17be3111, 0x6142ea7d, 0x18c26797, 0x5be6128e, 0xd8f56413, 0x580d7b71, 0x9a8dca03, 0x43b7a3a6, 0xce9ff57f, 0x0b1f9163, 0xbacfb3d0, 0xf59cde66];
        let expect: [u32; 64] = [0xbfae4bdd, 0x4eb3da10, 0x5984c84b, 0xfe9825de, 0x003e5c85, 0xd4f9a1a3, 0x66c4f114, 0x0906ca5e, 0x161cf96b, 0x7f1f85aa, 0xc4a6397e, 0x9fbde4d6, 0xf626eb92, 0xa071434c, 0x9c7a0d67, 0x6a7b0565, 0xb30cde13, 0x3de9dd94, 0x3bee970d, 0x34288022, 0xace67546, 0x9a9c985b, 0xe1fe1659, 0x0633fefd, 0x383a2108, 0xa7e9d033, 0xeb2fccb5, 0x71b8d524, 0x761dc943, 0x6fc8079f, 0x811cc469, 0xe0d53aa2, 0x587cc945, 0xd451a60b, 0x7eae6174, 0x80879b48, 0x79778e47, 0xbd1a3f51, 0x4f97de48, 0xb11ea6de, 0x5b0e448d, 0x4c466d3e, 0xe7317770, 0x0a050b78, 0x9a20e164, 0x8df29676, 0xb4203c6b, 0x952e55ff, 0xf5e6e422, 0x7d27736d, 0x10e9e57e, 0x199364f9, 0x8b993b37, 0x2bc73769, 0x552b4beb, 0xce885c74, 0xc4f6b867, 0xd6b0000d, 0x0629066c, 0x46a50756, 0xf6ed56c4, 0x91eeca9e, 0xfd49c871, 0x38a476b7];
        let mut r = super::modpow(&base, &exp, &m);
        r.resize(64, 0);
        assert_eq!(r, expect.to_vec(), "modpow wrong for full 2048-bit operands");
    }

    use super::*;

    #[test]
    fn small_modpow() {
        assert_eq!(modpow(&[4], &[13], &[497]), vec![445]);
        assert_eq!(modpow(&[3], &[200], &[1000]), vec![1]); // even modulus path
                                                            // (2^64 - 59) is prime; Fermat: a^(p-1) = 1
        let p = [0xffff_ffc5u32, 0xffff_ffff];
        let e = [0xffff_ffc4u32, 0xffff_ffff];
        assert_eq!(modpow(&[12345, 678], &e, &p), vec![1, 0]);
    }
}
