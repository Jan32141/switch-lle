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
const EXT_GAMECARD_KEY: usize = 0x3c20;
const EXT_SSL_KEY: usize = 0x3ae0;

/// The console's TLS client certificate: a self-signed X.509 certificate
/// (RSA-2048, e = 65537) made for this emulator, and its private exponent.
/// Nintendo's servers reject it (it is not theirs), but the ssl service
/// can load it, which nim and others require before going online: an
/// all-zero certificate made them abort (2123-0011) as soon as the
/// console had a network. Generated with
/// `openssl req -x509 -newkey rsa:2048 -nodes -days 36500 -sha256`.
const SSL_CLIENT_CERT_DER: &[&str] = &[
    "3082035930820241a00302010202141921699b2913c1be8954a6e0a32f0a5d9b497338300d06092a864886f70d01010b",
    "0500303b3124302206035504030c1b7377697463682d6c6c6520656d756c6174656420636f6e736f6c65311330110603",
    "55040a0c0a7377697463682d6c6c653020170d3236313131333232333833385a180f3231323631303230323233383338",
    "5a303b3124302206035504030c1b7377697463682d6c6c6520656d756c6174656420636f6e736f6c6531133011060355",
    "040a0c0a7377697463682d6c6c6530820122300d06092a864886f70d01010105000382010f003082010a0282010100be",
    "f64d398bdc92bef401dc87c1d4a5b5e112716a1c381e6d4c50957af4c38f5f634792e35b5c203aaf4cda12aa153fa03e",
    "1ee862a069d7fe9dcf3a61896a07361564f409cfb6e380d3818946e64c5eef923ac5b6d6ec2d9b31b197714753b20fd9",
    "133df2a9da75f776d0e1fccfe205c09686aafbaf22052a49113a9f8c0d147afffb6448f435d52624b82f131c11c52b7f",
    "2ebdebb36efb08ff263e9e3c66140677df4117e28d8f7f7e4b9f1208aa04cc1107e0da3d005a459f59e16ef03586953c",
    "772b62513d1e0f37691e0895b912c55bc47665e1cc67084b0dffc05cf35f8a54ef08a3e83414109f800999b0736a7b55",
    "faf774075a85679f0d65a80f487e710203010001a3533051301d0603551d0e04160414e2365dced3452de1a3cd145622",
    "049edb0295b13e301f0603551d23041830168014e2365dced3452de1a3cd145622049edb0295b13e300f0603551d1301",
    "01ff040530030101ff300d06092a864886f70d01010b0500038201010060cf2cbce0cd67a16e717a9e150c40c5a8df5b",
    "cbd7d70a5d0934132849a2d0e47999759a05c5410f66bd81febefa57c010c32ea7b2660229c578b49898cdd6aa6b25c1",
    "398d7e80f64c4b196efe3f5a91deb422b33a43b5483cb5ea90155bbbac0ba099fa90c0ad1eade527b376392b07a9da04",
    "b9fe378cca296a95ce71cfd8651f6a6b62158414c885b405e09c7c9875b941541ea219d5edcd9f9234abb17591cdc24a",
    "d9e7f3b93a9b6d2f04d542a1a516e8a19b29da184e7c8e99a2d6d6c1feb6c0b6634ebf1100de9fb29976bc5eb406368a",
    "fe06b4d5cd52870d0f0f52b52af63ca1acdd3eb0e0f56ff39c25e409ae4d03fe7a31286aa69babafd11ef93b80",
];
const SSL_CLIENT_PRIVATE_EXPONENT: &[&str] = &[
    "5b53134f8811aea45fb15c34188087d75992266726a3b7f9715bc08112f94b61c4eaffd67764b18d1f34d3bdc555701e",
    "445727afb323ab467b5615877bde1720c84e855f03d5652bc0fadc19ea1d6ff186af50cac63221056d588f227f88094a",
    "06f86ad1d8653fb15f433a305b82ae5992234936206556af084e9308a643c31cd3fb92bcde0fcfca0930ea7bc39b9b45",
    "e18c5860213802d7d0c0106dd02b9bf5adf99cae2c3818c726f4911a4d025d305e173287858d5103e534894bf0c37f00",
    "ec1254a4c8dbe236517bb49054d7c82404f81834c6488bd8fbe65f05b6b68f03620943051a9dc3dac868ab5b91e56819",
    "8b84dfbdff4fcff4d49d029d3bf76fd9",
];

/// Key derivation seeds for sealed keys. These are secmon/exosphère
/// constants that are not shipped with this source; the caller must
/// provide them in the keys map:
///   seal_key_mask_01, seal_key_mask_02, seal_key_mask_03,
///   ssl_rsa_kekek_source, es_rsa_kek_source
/// Without them, build() returns an error.

#[allow(dead_code)]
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

#[allow(dead_code)]
const fn nib(c: u8) -> u8 {
    match c {
        b'0'..=b'9' => c - b'0',
        b'a'..=b'f' => c - b'a' + 10,
        _ => c - b'A' + 10,
    }
}

/// The console's game card RSA-2048 key pair. Nintendo's is console-unique
/// and only in a real PRODINFO; a generated PRODINFO gets this one, made
/// for the emulator (not Nintendo's), so the emulated game card ASIC can
/// talk to FS with it. Public exponent 65537.
pub const GC_RSA_MODULUS: [&str; 8] = [
    "b1868d1ff4c89eb2d267278d4344d6cd2bb911badae56dc5850326fa62bcd85f",
    "f8f4f5244f5ec5ff762d9fdff5a0d272f0dfdddaad023985ee04d14a5f22d22a",
    "8e402335169c0322023e5a5534dfc6d6b55a7d6f57a0f1165d7a11952e11cd92",
    "20839aaa6e5fbb1562b1af7ba008bc6d16628362c9d2f43227104503d8236b63",
    "87327079f1ae4dab422e6b602244563bfc11c03a9183e2fe9ef2248c45b25627",
    "0e7cbf3ade38cc50c40b3eaa46681c9e758773a40d7c8c13b12fec734dac73fa",
    "0c08481cf813302449eb19b82af9822401a35aec11ffab683ec2bb94a9fe0190",
    "6039417f7c02dd0520cf47598a7a0690748a2ad80fe4fd6223019e22890eea69",
];
pub const GC_RSA_PRIVATE_EXPONENT: [&str; 8] = [
    "a606dc7d82850e46d79839d9578c4e07dc585d488fe7fa5dbc245293e13c1470",
    "cd78eabb66af902576f4fc8c8c403811df4cbf44008210223d94abd80e59968c",
    "ce3515b854c8dbf5367bf227b62782e2d3012a46b3818578113c54ad5c44b229",
    "73d721133bdeb42d2ffc55ce1cc18ed7c713a32504f41205c59ae5b0ceb7717a",
    "3779a09b7a2a724809e731993c4406c6c73b45a76324429a0bfbfe1c8f486ea5",
    "82997bbb0d5babe566d047ef7fe8ee401a31503f2625f779874c5c5eb1eef4e9",
    "0613029fb87fac758b49f11d49efc8f3d62c04a88ff95f246446fefb8684034a",
    "50731741085fc682165605fbcd8430dddfaa196a13865d170353f9a86c2a1971",
];

/// A hex constant split over lines, as bytes (big endian).
pub fn hex_bytes(parts: &[&str]) -> Vec<u8> {
    let h: String = parts.concat();
    (0..h.len() / 2).map(|i| u8::from_str_radix(&h[2 * i..2 * i + 2], 16).unwrap()).collect()
}

/// The two key sources FS uses to import the game card key ("Lotus key")
/// through spl: the KEK source for GenerateAesKek and the (retail) key
/// source for the import. They are Nintendo's constants, so they are read
/// from the console's own FS: the function that loads them sets the
/// GenerateAesKek option to 0x40 (seal key ImportLotusKey) with
/// `mov w8, #0x40` / `cinc wN, w8, gt`, then takes the KEK source with
/// `adr x2`, and later picks the development or retail key source with
/// `csel xD, xDev, xRetail, ne` between two `adr`s.
pub fn lotus_key_sources(fs: &[u8]) -> Option<([u8; 16], [u8; 16])> {
    let word = |a: usize| fs.get(a..a + 4).map(|b| u32::from_le_bytes(b.try_into().unwrap()));
    let adr = |a: usize| -> Option<(u32, usize)> {
        let w = word(a)?;
        if w & 0x9f00_0000 != 0x1000_0000 {
            return None;
        }
        let imm = (((w >> 5) & 0x7_ffff) << 2 | (w >> 29) & 3) as i64;
        let imm = (imm << 43) >> 43;
        Some((w & 0x1f, (a as i64 + imm) as usize))
    };
    let src = |a: usize| -> Option<[u8; 16]> { fs.get(a..a + 16)?.try_into().ok() };
    for a in (0..fs.len().saturating_sub(4)).step_by(4) {
        // cinc wN, w8, gt (csinc wN, w8, w8, le)
        if word(a)? & 0xffff_ffe0 != 0x1a88_d500 {
            continue;
        }
        if !(1..=16).any(|i| a >= 4 * i && word(a - 4 * i) == Some(0x5280_0808)) {
            continue;
        }
        let Some(kek) = (a..a + 0x40).step_by(4).find_map(|b| adr(b).filter(|(r, _)| *r == 2)) else { continue };
        // csel xD, xDev, xRetail, ne, and the adr that loads xRetail.
        for b in (a..a + 0x100).step_by(4) {
            let w = word(b)?;
            if w & 0xffe0_fc00 != 0x9a80_1000 {
                continue;
            }
            let retail = (w >> 16) & 0x1f;
            let Some((_, key)) = (b.saturating_sub(0x20)..b).step_by(4).find_map(|c| adr(c).filter(|(r, _)| *r == retail)) else { break };
            return Some((src(kek.1)?, src(key)?));
        }
    }
    None
}

/// CAL0's CRC16 (reflected 0xA001 polynomial, nibble table, init 0x55AA).
pub fn crc16(data: &[u8]) -> u16 {
    const T: [u16; 16] = [
        0x0000, 0xcc01, 0xd801, 0x1400, 0xf001, 0x3c00, 0x2800, 0xe401, 0xa001, 0x6c00, 0x7800, 0xb401, 0x5000,
        0x9c01, 0x8801, 0x4400,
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
fn unseal(master_key: &[u8; 16], gen_source: &[u8], seed: &[u8], source_x: &[u8], source_y: &[u8]) -> [u8; 16] {
    let mut kek_seed = [0u8; 16];
    for i in 0..16 {
        kek_seed[i] = gen_source[i] ^ seed[i];
    }
    let k = ecb_decrypt(master_key, &kek_seed);
    let k = ecb_decrypt(&k, source_x);
    ecb_decrypt(&k, source_y)
}

pub fn write_crc(cal: &mut [u8], off: usize, size: usize) {
    let crc = crc16(&cal[off..off + size - 2]);
    cal[off + size - 2..off + size].copy_from_slice(&crc.to_le_bytes());
}

/// Re-seal a decrypted CAL0's integrity over its *existing* field data: fix
/// any stale per-block CRC16 (but leave genuinely-blank blocks invalid, so
/// Horizon keeps skipping optional fields that were never provisioned), then
/// recompute the body SHA-256 and the header CRC. No field contents or keys
/// are changed. Returns the number of populated blocks whose CRC was stale.
/// For prototype calibration that the guest `set` module would otherwise
/// reject (`2105-0582`).
pub fn reseal(cal: &mut [u8]) -> usize {
    let mut fixed = 0usize;
    for &(off, size) in CRC_BLOCKS {
        if off + size > cal.len() {
            continue;
        }
        let payload = &cal[off..off + size - 2];
        if payload.iter().all(|&b| b == 0) {
            // Never provisioned: leave its CRC invalid, as on retail. Logged
            // at debug so a missing field (e.g. a device certificate) can be
            // seen without spamming a normal run.
            crate::debug!("CAL0: block {:#06x} (len {:#x}) is blank/unprovisioned", off, size);
            continue;
        }
        let calc = crc16(payload);
        let stored = u16::from_le_bytes([cal[off + size - 2], cal[off + size - 1]]);
        if calc != stored {
            cal[off + size - 2..off + size].copy_from_slice(&calc.to_le_bytes());
            fixed += 1;
            crate::debug!("CAL0: block {:#06x} CRC {:#06x} -> {:#06x}", off, stored, calc);
        }
    }
    let body = u32::from_le_bytes(cal[8..12].try_into().unwrap()) as usize;
    if 0x40 + body <= cal.len() {
        let h = sha256(&cal[0x40..0x40 + body]);
        cal[0x20..0x40].copy_from_slice(&h);
    }
    write_crc(cal, 0, 0x20);
    fixed
}

/// "NX" + 16 hex digits + "-0", as in the device certificates.
fn device_id_string(device_id: u64) -> String {
    format!("NX{:016X}-0", device_id | 0x6300_0000_0000_0000)
}

/// Build the calibration binary for `device_id` (as exosphère reads it
/// from the fuses). Needs master_key_00 (or master_kek_00 and
/// master_key_source), aes_kek_generation_source and the eTicket KEK
/// sources from the key file.
///
/// With `lotus` (FS's game card key sources, see `lotus_key_sources`), the
/// game card key is the emulator's own (`GC_RSA_*`): the private exponent
/// sealed in ExtendedGameCardKey, the modulus in the game card certificate.
pub fn build(
    keys: &HashMap<String, Vec<u8>>,
    device_id: u64,
    lotus: Option<([u8; 16], [u8; 16])>,
    tls_client_cert: bool,
) -> Result<Vec<u8>, String> {
    let get = |n: &str| keys.get(n).filter(|v| v.len() == 16).ok_or_else(|| format!("key {} missing", n));
    let master_key: [u8; 16] = match keys.get("master_key_00").filter(|v| v.len() == 16) {
        Some(k) => k[..].try_into().unwrap(),
        None => ecb_decrypt(get("master_kek_00")?, get("master_key_source")?),
    };
    let gen_source = get("aes_kek_generation_source")?;
    let seal_01 = get("seal_key_mask_01")?;
    let seal_03 = get("seal_key_mask_03")?;
    let eticket_kek = unseal(
        &master_key,
        gen_source,
        seal_03,
        get("eticket_rsa_kekek_source")?,
        get("eticket_rsa_kek_source")?,
    );
    if let Some(k) = keys.get("eticket_rsa_kek") {
        if k[..] != eticket_kek {
            return Err("derived eTicket KEK does not match eticket_rsa_kek (wrong master_key_00?)".into());
        }
    }
    let ssl_source_x = get("ssl_rsa_kekek_source")?;
    let es_source_y = get("es_rsa_kek_source")?;
    let device_kek = unseal(&master_key, gen_source, seal_01, ssl_source_x, es_source_y);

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
    // The TLS client certificate and its key, sealed with ssl_rsa_kek
    // (master_key_00, aes_kek_seed_01, ssl_rsa_kekek_source,
    // ssl_rsa_kek_source) when the keys allow; else an all-zero
    // certificate of the usual size.
    let ssl_kek: Option<[u8; 16]> = if !tls_client_cert {
        None
    } else {
        match keys.get("ssl_rsa_kek").filter(|v| v.len() == 16) {
        Some(k) => Some(k[..].try_into().unwrap()),
        None => keys
            .get("ssl_rsa_kek_source")
            .filter(|v| v.len() == 16)
            .map(|y| unseal(&master_key, gen_source, seal_01, ssl_source_x, y)),
        }
    };
    let ssl_cert_len = match ssl_kek {
        Some(kek) => {
            let der = hex_bytes(SSL_CLIENT_CERT_DER);
            cal[SSL_CERT..SSL_CERT + der.len()].copy_from_slice(&der);
            let mut plain = hex_bytes(SSL_CLIENT_PRIVATE_EXPONENT);
            plain.resize(0x110, 0);
            seal(&mut cal, EXT_SSL_KEY, &mut plain, device_id, &kek);
            // Key generation 0 (master_key_00).
            cal[EXT_SSL_KEY + 0x130..EXT_SSL_KEY + 0x134].fill(0);
            der.len()
        }
        None => 0x5e9,
    };
    cal[SSL_CERT_SIZE..SSL_CERT_SIZE + 4].copy_from_slice(&(ssl_cert_len as u32).to_le_bytes());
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
    if let Some((kek_source, key_source)) = lotus {
        // Key generation 0 (the u32 after the sealed data): GenerateAesKek
        // with master_key_00 and the ImportLotusKey seal key.
        let seal_02 = get("seal_key_mask_02")?;
        let kek = unseal(&master_key, gen_source, seal_02, &kek_source, &key_source);
        let mut plain = hex_bytes(&GC_RSA_PRIVATE_EXPONENT);
        plain.resize(0x110, 0);
        seal(&mut cal, EXT_GAMECARD_KEY, &mut plain, device_id, &kek);
        cal[EXT_GAMECARD_KEY + 0x130..EXT_GAMECARD_KEY + 0x134].fill(0);
        let n = hex_bytes(&GC_RSA_MODULUS);
        cal[GAMECARD_CERT + 0x130..GAMECARD_CERT + 0x230].copy_from_slice(&n);
    }

    for &(off, size) in CRC_BLOCKS {
        write_crc(&mut cal, off, size);
    }
    let h = sha256(&cal[RANDOM_NUMBER..RANDOM_NUMBER + 0x1000]);
    cal[RANDOM_NUMBER + 0x1000..RANDOM_NUMBER + 0x1020].copy_from_slice(&h);
    let h = sha256(&cal[GAMECARD_CERT..GAMECARD_CERT + 0x400]);
    cal[GAMECARD_CERT + 0x400..GAMECARD_CERT + 0x420].copy_from_slice(&h);
    let h = sha256(&cal[SSL_CERT..SSL_CERT + ssl_cert_len]);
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
            ("seal_key_mask_01", [5; 16]),
            ("seal_key_mask_02", [6; 16]),
            ("seal_key_mask_03", [7; 16]),
            ("ssl_rsa_kekek_source", [8; 16]),
            ("es_rsa_kek_source", [9; 16]),
        ] {
            keys.insert(n.to_string(), v.to_vec());
        }
        let cal = build(&keys, 0x0012_3456_789a_bcde, None, false).unwrap();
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

/// SL_FS_KIP=<FS image>: print where the game card key sources are found.
#[test]
#[ignore]
fn find_lotus_key_sources() {
    let fs = std::fs::read(std::env::var("SL_FS_KIP").unwrap()).unwrap();
    println!("found: {}", lotus_key_sources(&fs).is_some());
}
