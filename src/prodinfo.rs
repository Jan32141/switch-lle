//! A minimal, console-unique PRODINFO (calibration binary, "CAL0") for the
//! virtual NAND, generated from the console's keys.
//!
//! Layout, defaults and the key sealing follow CaramelDunes' prodinfo_gen
//! (GPL-2.0, https://github.com/CaramelDunes/prodinfo_gen) and Atmosphère's
//! ams.mitm checks: a CAL0 header with CRC16 and the SHA-256 of the body,
//! CRC16 on every block, SHA-256 trailers on the hashed blocks, the device
//! id in the device certificates, and the "extended" ECC device key and RSA
//! eTicket key sealed (AES-CTR plus Nintendo's GHASH variant) with keys
//! derived from master_key_00. Key material itself stays zero; Nintendo's
//! signatures cannot be generated, which only matters for online services.

use crate::crypto::aes::Aes;
use crate::crypto::mac::{ctr_crypt, ecb_decrypt};
use crate::crypto::sha::sha256;
use std::collections::HashMap;

/// Size of the calibration binary at the start of PRODINFO.
pub const CAL0_SIZE: usize = 0x8000;
const BODY_SIZE: u32 = 0x7fc0;

/// CRC16 blocks: (offset, size); the CRC sits in the last two bytes.
const CRC_BLOCKS: &[(usize, usize)] = &[
    (0x0040, 0x20),  // ConfigurationId1
    (0x0080, 0x190), // WlanCountryCodes
    (0x0210, 0x08),  // WlanMacAddress
    (0x0220, 0x08),  // BdAddress
    (0x0230, 0x08),  // AccelerometerOffset
    (0x0238, 0x08),  // AccelerometerScale
    (0x0240, 0x08),  // GyroscopeOffset
    (0x0248, 0x08),  // GyroscopeScale
    (0x0250, 0x20),  // SerialNumber
    (0x0270, 0x40),  // EccP256DeviceKey
    (0x02b0, 0x190), // EccP256DeviceCertificate
    (0x0440, 0x40),  // EccB233DeviceKey
    (0x0480, 0x190), // EccB233DeviceCertificate
    (0x0610, 0x40),  // EccP256ETicketKey
    (0x0650, 0x190), // EccP256ETicketCertificate
    (0x07e0, 0x40),  // EccB233ETicketKey
    (0x0820, 0x190), // EccB233ETicketCertificate
    (0x09b0, 0x120), // SslKey
    (0x0ad0, 0x10),  // SslCertificateSize
    (0x2320, 0x120), // GameCardKey
    (0x2860, 0x230), // Rsa2048ETicketKey
    (0x2a90, 0x250), // Rsa2048ETicketCertificate
    (0x2ce0, 0x20),  // BatteryLot
    (0x2d00, 0x810), // SpeakerCalibrationValue
    (0x3510, 0x10),  // RegionCode
    (0x3520, 0x60),  // AmiiboKey
    (0x3580, 0x20),  // AmiiboEcqvCertificate
    (0x35a0, 0x80),  // AmiiboEcdsaCertificate
    (0x3620, 0x50),  // AmiiboEcqvBlsKey
    (0x3670, 0x30),  // AmiiboEcqvBlsCertificate
    (0x36a0, 0xa0),  // AmiiboEcqvBlsRootCertificate
    (0x3740, 0x10),  // ProductModel
    (0x3750, 0x10),  // ColorVariation
    (0x3760, 0x10),  // LcdBacklightBrightnessMapping
    (0x3770, 0x60),  // ExtendedEccB233DeviceKey
    (0x37d0, 0x60),  // ExtendedEccP256ETicketKey
    (0x3830, 0x60),  // ExtendedEccB233ETicketKey
    (0x3890, 0x250), // ExtendedRsa2048ETicketKey
    (0x3ae0, 0x140), // ExtendedSslKey
    (0x3c20, 0x140), // ExtendedGameCardKey
    (0x3d60, 0x10),  // LcdVendorId
    // Optional blocks: Horizon uses them only when their CRC is valid.
    // (ExtendedRsa2048DeviceKey at 0x3d70 is left invalid on purpose.)
    (0x4220, 0x10), // HousingSubColor
    (0x4230, 0x10), // HousingBezelColor
    (0x4240, 0x10), // HousingMainColor1
    (0x4250, 0x10), // HousingMainColor2
    (0x4260, 0x10), // HousingMainColor3
    (0x4330, 0x10), // ColorModel
];

const ECC_B233_DEVICE_CERT: usize = 0x0480;
const RSA_ETICKET_CERT: usize = 0x2a90;
const SSL_CERT_SIZE: usize = 0x0ad0;
const SSL_CERT: usize = 0x0ae0;
const RANDOM_NUMBER: usize = 0x1300;
const GAMECARD_CERT: usize = 0x2440;
const EXT_ECC_DEVICE_KEY: usize = 0x3770;
const EXT_RSA_ETICKET_KEY: usize = 0x3890;

/// Key derivation seeds for sealed keys (public constants).
const AES_KEK_SEED_01: [u8; 16] = hex16("a2abbf9c922fbbe378799bc0cceaa574");
const AES_KEK_SEED_03: [u8; 16] = hex16("e54d9a02f04f5fa8ad760af6329559bb");
const SSL_RSA_KEK_SOURCE_X: [u8; 16] = hex16("7f5bb0847b25aa67fac84be23d7b6903");
const ES_KEK_SOURCE_Y: [u8; 16] = hex16("af44f33e824e8392ed38e12f29cf6f4d");

const fn hex16(s: &str) -> [u8; 16] {
    let b = s.as_bytes();
    let mut out = [0u8; 16];
    let mut i = 0;
    while i < 16 {
        out[i] = (nib(b[2 * i]) << 4) | nib(b[2 * i + 1]);
        i += 1;
    }
    out
}

const fn nib(c: u8) -> u8 {
    match c {
        b'0'..=b'9' => c - b'0',
        b'a'..=b'f' => c - b'a' + 10,
        _ => c - b'A' + 10,
    }
}

/// CAL0's CRC16 (reflected 0xA001 polynomial, nibble table, init 0x55AA).
pub fn crc16(data: &[u8]) -> u16 {
    const T: [u16; 16] = [
        0x0000, 0xcc01, 0xd801, 0x1400, 0xf001, 0x3c00, 0x2800, 0xe401, 0xa001, 0x6c00, 0x7800, 0xb401, 0x5000, 0x9c01,
        0x8801, 0x4400,
    ];
    let mut crc: u16 = 0x55aa;
    for &b in data {
        for n in [b & 0xf, b >> 4] {
            let r = T[(crc & 0xf) as usize];
            crc = (crc >> 4) ^ r ^ T[n as usize];
        }
    }
    crc
}

fn aes_encrypt(key: &[u8; 16], block: &[u8; 16]) -> [u8; 16] {
    let mut b = *block;
    Aes::new(key).encrypt_block(&mut b);
    b
}

/// Multiplication in GF(2^128) with GCM's bit order.
fn gf128_mul(x: [u8; 16], y: [u8; 16]) -> [u8; 16] {
    let (mut x, mut y) = (u128::from_be_bytes(x), u128::from_be_bytes(y));
    let mut d = 0u128;
    for _ in 0..128 {
        if y >> 127 != 0 {
            d ^= x;
        }
        y <<= 1;
        let lsb = x & 1;
        x >>= 1;
        if lsb != 0 {
            x ^= 0xe1 << 120;
        }
    }
    d.to_be_bytes()
}

/// GHASH as Nintendo implements it for sealed calibration keys: a partial
/// last block counts as zeros, and the length lands in the first or the
/// second half of the block depending on `fin`.
fn ghash(key: &[u8; 16], data: &[u8], j_block: Option<&[u8; 16]>) -> [u8; 16] {
    let h = aes_encrypt(key, &[0; 16]);
    let mut x = [0u8; 16];
    let mut chunks = data.chunks_exact(16);
    for c in &mut chunks {
        for i in 0..16 {
            x[i] ^= c[i];
        }
        x = gf128_mul(x, h);
    }
    if !chunks.remainder().is_empty() {
        x = gf128_mul(x, h);
    }
    let len = ((data.len() as u64) << 3).to_be_bytes();
    let half = if j_block.is_some() { 0 } else { 8 };
    for i in 0..8 {
        x[half + i] ^= len[i];
    }
    x = gf128_mul(x, h);
    if let Some(j) = j_block {
        let e = aes_encrypt(key, j);
        for i in 0..16 {
            x[i] ^= e[i];
        }
    }
    x
}

/// Seal `plaintext` (whose last 8 bytes receive the device id, big
/// endian) into a block of CTR, ciphertext and MAC at `block`.
fn seal(cal: &mut [u8], block: usize, plaintext: &mut [u8], device_id: u64, key: &[u8; 16]) {
    let n = plaintext.len();
    plaintext[n - 8..].copy_from_slice(&device_id.to_be_bytes());
    let ctr: [u8; 16] = cal[block..block + 16].try_into().unwrap();
    let j = ghash(key, &ctr, None);
    let mac = ghash(key, plaintext, Some(&j));
    let mut ct = plaintext.to_vec();
    ctr_crypt(key, u128::from_be_bytes(ctr), &mut ct);
    cal[block + 16..block + 16 + n].copy_from_slice(&ct);
    cal[block + 16 + n..block + 32 + n].copy_from_slice(&mac);
}

/// Unseal a key: KEK from master_key_00 and (aes_kek_generation_source ^
/// seed), then `source_x`, then decrypt `source_y`.
fn unseal(master_key: &[u8; 16], gen_source: &[u8], seed: &[u8; 16], source_x: &[u8], source_y: &[u8]) -> [u8; 16] {
    let mut kek_seed = [0u8; 16];
    for i in 0..16 {
        kek_seed[i] = gen_source[i] ^ seed[i];
    }
    let k = ecb_decrypt(master_key, &kek_seed);
    let k = ecb_decrypt(&k, source_x);
    ecb_decrypt(&k, source_y)
}

fn write_crc(cal: &mut [u8], off: usize, size: usize) {
    let crc = crc16(&cal[off..off + size - 2]);
    cal[off + size - 2..off + size].copy_from_slice(&crc.to_le_bytes());
}

/// "NX" + 16 hex digits + "-0", as in the device certificates.
fn device_id_string(device_id: u64) -> String {
    format!("NX{:016X}-0", device_id | 0x6300_0000_0000_0000)
}

/// Build the calibration binary for `device_id` (as exosphère reads it
/// from the fuses). Needs master_key_00 (or master_kek_00 and
/// master_key_source), aes_kek_generation_source and the eTicket KEK
/// sources from the key file.
pub fn build(keys: &HashMap<String, Vec<u8>>, device_id: u64) -> Result<Vec<u8>, String> {
    let get = |n: &str| keys.get(n).filter(|v| v.len() == 16).ok_or_else(|| format!("key {} missing", n));
    let master_key: [u8; 16] = match keys.get("master_key_00").filter(|v| v.len() == 16) {
        Some(k) => k[..].try_into().unwrap(),
        None => ecb_decrypt(get("master_kek_00")?, get("master_key_source")?),
    };
    let gen_source = get("aes_kek_generation_source")?;
    let eticket_kek = unseal(
        &master_key,
        gen_source,
        &AES_KEK_SEED_03,
        get("eticket_rsa_kekek_source")?,
        get("eticket_rsa_kek_source")?,
    );
    if let Some(k) = keys.get("eticket_rsa_kek") {
        if k[..] != eticket_kek {
            return Err("derived eTicket KEK does not match eticket_rsa_kek (wrong master_key_00?)".into());
        }
    }
    let ssl_source_x =
        keys.get("ssl_rsa_kekek_source").filter(|v| v.len() == 16).map(|v| &v[..]).unwrap_or(&SSL_RSA_KEK_SOURCE_X[..]);
    let device_kek = unseal(&master_key, gen_source, &AES_KEK_SEED_01, ssl_source_x, &ES_KEK_SOURCE_Y);

    let mut cal = vec![0u8; CAL0_SIZE];
    // Header: magic, version, body size, model, update count.
    cal[0..4].copy_from_slice(b"CAL0");
    cal[4..8].copy_from_slice(&7u32.to_le_bytes());
    cal[8..12].copy_from_slice(&BODY_SIZE.to_le_bytes());
    cal[12..14].copy_from_slice(&1u16.to_le_bytes());
    cal[14..16].copy_from_slice(&6u16.to_le_bytes());

    cal[0x40..0x40 + 14].copy_from_slice(b"MP_00_01_00_00");
    cal[0x80..0x80 + 11].copy_from_slice(&[0x01, 0, 0, 0, 0, 0, 0, 0, 0x52, 0x31, 0x00]);
    // MAC addresses: Nintendo's prefix plus three bytes of the device id.
    let id = device_id.to_le_bytes();
    for off in [0x210, 0x220] {
        cal[off..off + 3].copy_from_slice(&[0xa4, 0x38, 0xcc]);
        cal[off + 3..off + 6].copy_from_slice(&id[..3]);
    }
    // Accelerometer / gyroscope offsets and scales.
    cal[0x230..0x250].copy_from_slice(&[
        0xfc, 0xff, 0xfa, 0xff, 0xc4, 0x00, 0x46, 0x06, 0xff, 0x3f, 0xff, 0x3f, 0xff, 0x3f, 0x15, 0xf4, 0xfd, 0xff,
        0xdd, 0xff, 0xf3, 0xff, 0x1b, 0x13, 0xff, 0x3f, 0xff, 0x3f, 0xff, 0x3f, 0x15, 0xf4,
    ]);
    cal[0x250..0x250 + 14].copy_from_slice(b"XAW10000000000");
    // Device id in the ECC device and RSA eTicket certificates.
    let ids = device_id_string(device_id);
    for cert in [ECC_B233_DEVICE_CERT, RSA_ETICKET_CERT] {
        cal[cert + 0xc4..cert + 0xc4 + ids.len()].copy_from_slice(ids.as_bytes());
    }
    // An all-zero SSL certificate of the usual size.
    cal[SSL_CERT_SIZE..SSL_CERT_SIZE + 4].copy_from_slice(&0x5e9u32.to_le_bytes());
    // RandomNumber: device-specific pseudo-random bytes.
    let mut seed = sha256(&device_id.to_le_bytes());
    for chunk in cal[RANDOM_NUMBER..RANDOM_NUMBER + 0x1000].chunks_mut(32) {
        chunk.copy_from_slice(&seed[..chunk.len()]);
        seed = sha256(&seed);
    }
    cal[0x2ce0..0x2ce0 + 22].copy_from_slice(b"BHACHZZADM402211310199");
    cal[0x2d00..0x2d00 + 80].copy_from_slice(&[
        0x00, 0x03, 0x00, 0x5a, 0xed, 0x87, 0x00, 0x00, 0xc1, 0x61, 0x1e, 0xaf, 0x09, 0x5b, 0xc9, 0x60, 0x18, 0x8d,
        0x00, 0x00, 0xde, 0x2a, 0x0f, 0xdb, 0xfc, 0xb6, 0x00, 0x00, 0x08, 0x93, 0x01, 0xf3, 0x1f, 0xaa, 0x00, 0x00,
        0x1f, 0xb4, 0x00, 0x4b, 0x1f, 0xb4, 0x08, 0x00, 0x08, 0x00, 0x00, 0xc1, 0x60, 0x41, 0x1f, 0x80, 0x04, 0x80,
        0x6b, 0x30, 0x04, 0x04, 0x12, 0x12, 0x00, 0x00, 0x94, 0x94, 0x00, 0x00, 0xaa, 0xaa, 0x50, 0x00, 0x00, 0x80,
        0x2f, 0x80, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    ]);
    cal[0x3510] = 1; // RegionCode
    cal[0x3740] = 1; // ProductModel: Icosa (original Switch)
    cal[0x3750] = 1; // ColorVariation
    cal[0x3760..0x3760 + 12].copy_from_slice(&[0x00, 0x00, 0x80, 0x3f, 0, 0, 0, 0, 0x0a, 0xd7, 0xa3, 0x3c]);
    // Housing colours (RGBA): grey with neon accents.
    for (off, rgba) in [
        (0x4220, [0x00, 0xff, 0x00, 0xff]),
        (0x4230, [0x82, 0x82, 0x82, 0xff]),
        (0x4240, [0x46, 0x46, 0x46, 0xff]),
        (0x4250, [0xff, 0x00, 0xff, 0xff]),
        (0x4260, [0xff, 0xff, 0x00, 0xff]),
    ] {
        cal[off..off + 4].copy_from_slice(&rgba);
    }

    // Sealed keys (zero key material bound to this device id).
    seal(&mut cal, EXT_ECC_DEVICE_KEY, &mut [0u8; 0x30], device_id, &device_kek);
    seal(&mut cal, EXT_RSA_ETICKET_KEY, &mut [0u8; 0x220], device_id, &eticket_kek);

    for &(off, size) in CRC_BLOCKS {
        write_crc(&mut cal, off, size);
    }
    let h = sha256(&cal[RANDOM_NUMBER..RANDOM_NUMBER + 0x1000]);
    cal[RANDOM_NUMBER + 0x1000..RANDOM_NUMBER + 0x1020].copy_from_slice(&h);
    let h = sha256(&cal[GAMECARD_CERT..GAMECARD_CERT + 0x400]);
    cal[GAMECARD_CERT + 0x400..GAMECARD_CERT + 0x420].copy_from_slice(&h);
    let h = sha256(&cal[SSL_CERT..SSL_CERT + 0x5e9]);
    cal[SSL_CERT + 0x800..SSL_CERT + 0x820].copy_from_slice(&h);
    let h = sha256(&cal[0x40..0x40 + BODY_SIZE as usize]);
    cal[0x20..0x40].copy_from_slice(&h);
    write_crc(&mut cal, 0, 0x20);
    Ok(cal)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn crc16_matches_reference() {
        // The nibble-table CRC with init 0x55AA over "123456789".
        let mut crc: u16 = 0x55aa;
        for &b in b"123456789" {
            crc ^= b as u16;
            for _ in 0..8 {
                crc = if crc & 1 != 0 { (crc >> 1) ^ 0xa001 } else { crc >> 1 };
            }
        }
        assert_eq!(crc16(b"123456789"), crc);
    }

    #[test]
    fn gf128_matches_gcm_test_vector() {
        // NIST GCM test case 2: H = 66e94bd4ef8a2c3b884cfa59ca342b2e,
        // GHASH of one ciphertext block 0388dace60b6a392f328c2b971b2fe78
        // (no AAD) gives f38cbb1ad69223dcc3457ae5b6b0f885.
        let h = hex16("66e94bd4ef8a2c3b884cfa59ca342b2e");
        let c = hex16("0388dace60b6a392f328c2b971b2fe78");
        let x = gf128_mul(c, h);
        let mut l = [0u8; 16];
        l[8..].copy_from_slice(&128u64.to_be_bytes());
        let mut y = x;
        for i in 0..16 {
            y[i] ^= l[i];
        }
        assert_eq!(gf128_mul(y, h), hex16("f38cbb1ad69223dcc3457ae5b6b0f885"));
    }

    #[test]
    fn generated_cal0_passes_checks() {
        let mut keys = HashMap::new();
        for (n, v) in [
            ("master_key_00", [1u8; 16]),
            ("aes_kek_generation_source", [2; 16]),
            ("eticket_rsa_kekek_source", [3; 16]),
            ("eticket_rsa_kek_source", [4; 16]),
        ] {
            keys.insert(n.to_string(), v.to_vec());
        }
        let cal = build(&keys, 0x0012_3456_789a_bcde).unwrap();
        assert_eq!(&cal[..4], b"CAL0");
        assert_eq!(crc16(&cal[..0x1e]).to_le_bytes(), [cal[0x1e], cal[0x1f]]);
        assert_eq!(sha256(&cal[0x40..0x40 + BODY_SIZE as usize])[..], cal[0x20..0x40]);
        for &(off, size) in CRC_BLOCKS {
            assert_eq!(crc16(&cal[off..off + size - 2]).to_le_bytes(), [cal[off + size - 2], cal[off + size - 1]]);
        }
        let id = &cal[ECC_B233_DEVICE_CERT + 0xc6..ECC_B233_DEVICE_CERT + 0xc6 + 16];
        let parsed = u64::from_str_radix(std::str::from_utf8(id).unwrap(), 16).unwrap();
        assert_eq!(parsed & 0x00ff_ffff_ffff_ffff, 0x0012_3456_789a_bcde);
        assert!(cal[0x250..0x250 + 14].iter().all(|c| c.is_ascii_alphanumeric()));
    }
}
