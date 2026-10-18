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
