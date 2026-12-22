//! Security Engine (SE) at 0x70012000 (and SE2 at 0x70412000 on T210B01).
//!
//! Implements the operations boot firmware relies on, with data moved by
//! the engine's linked-list DMA:
//! * AES-128/192/256 in ECB/CBC/CTR (and CBC-MAC into the hash registers,
//!   the building block of CMAC), driven by the generic CRYPTO_CONFIG
//!   datapath fields rather than by a fixed set of modes,
//! * decrypting directly into a key slot (key derivation, "KEYTABLE" dst),
//! * SHA-1/224/256 with multi-part continuation through HASH_RESULT,
//! * RSA modular exponentiation (up to 2048-bit) from two RSA key slots,
//! * the RNG: seeded from the host on every start, as the hardware's is
//!   unpredictable (SL_RNG_SEED=<number> fixes the seed, tests use a fixed
//!   one). A fixed seed for every boot gave Horizon the same "random"
//!   IDs each time: erpt's report IDs collided with reports of earlier
//!   boots, and DevMenu's error report list hit a deleted report.
//!
//! Register layout (offsets from the SE base):
//!   0x008 OPERATION (1 = START)       0x010 INT_STATUS (bit 4 OP_DONE, w1c)
//!   0x014 CONFIG: [31:24] ENC_MODE [23:16] DEC_MODE [15:12] ENC_ALG
//!                 [11:8] DEC_ALG [4:2] DST
//!   0x018 IN_LL_ADDR  0x024 OUT_LL_ADDR   0x030.. HASH_RESULT[16]
//!   0x200 SHA_CONFIG (bit 0 HW_INIT_HASH) 0x204 SHA_MSG_LENGTH[4]
//!   0x214 SHA_MSG_LEFT[4]
//!   0x304 CRYPTO_CONFIG: [27:24] KEY_INDEX [18:11] CTR_CNTN [8] CORE_SEL
//!         [7] IV_SELECT [6:5] VCTRAM_SEL [4:3] INPUT_SEL [2:1] XOR_POS [0] HASH
//!   0x308 CRYPTO_LINEAR_CTR[4]  0x318 CRYPTO_LAST_BLOCK
//!   0x31C CRYPTO_KEYTABLE_ADDR ([7:4] slot, [3:0] word: 0-7 key,
//!         8-11 original IV, 12-15 updated IV)  0x320 CRYPTO_KEYTABLE_DATA
//!   0x330 CRYPTO_KEYTABLE_DST ([11:8] slot, [1:0] quad)
//!   0x400 RSA_CONFIG ([24] slot) 0x404 RSA_KEY_SIZE 0x408 RSA_EXP_SIZE
//!   0x420 RSA_KEYTABLE_ADDR ([7] slot, [6] 1 = modulus, [5:0] word)
//!   0x424 RSA_KEYTABLE_DATA     0x428.. RSA_OUTPUT[64]
//!   0x800 STATUS (0 = idle)     0x804 ERR_STATUS

use super::{map, Ctx, Mmio, RegFile};
use crate::crypto::aes::Aes;
use crate::crypto::bignum;
use crate::crypto::sha::{Sha, ShaKind};

/// SE_SECURITY: [0] hard setting (1 = secure), [1] engine disable,
/// [2] per-key setting, [16] soft setting. Reset value per hardware: secure.
const SE_SECURITY: u32 = 0x000;
const SE_SECURITY_RESET: u32 = 0x0001_0005;
const CRYPTO_SECURITY_PERKEY: u32 = 0x280;
const CRYPTO_KEYTABLE_ACCESS: u32 = 0x284;
const RSA_SECURITY_PERKEY: u32 = 0x408;
const RSA_KEYTABLE_ACCESS: u32 = 0x410;
const OPERATION: u32 = 0x008;
/// INT_ENABLE: which INT_STATUS bits raise the SE interrupt line.
const INT_ENABLE: u32 = 0x00c;
const INT_STATUS: u32 = 0x010;
const CONFIG: u32 = 0x014;
const IN_LL_ADDR: u32 = 0x018;
const OUT_LL_ADDR: u32 = 0x024;
const HASH_RESULT: u32 = 0x030;
const SHA_CONFIG: u32 = 0x200;
const SHA_MSG_LENGTH: u32 = 0x204;
const SHA_MSG_LEFT: u32 = 0x214;
const CRYPTO_CONFIG: u32 = 0x304;
const CRYPTO_LINEAR_CTR: u32 = 0x308;
const CRYPTO_LAST_BLOCK: u32 = 0x318;
const CRYPTO_KEYTABLE_ADDR: u32 = 0x31c;
const CRYPTO_KEYTABLE_DATA: u32 = 0x320;
const CRYPTO_KEYTABLE_DST: u32 = 0x330;
const RSA_CONFIG: u32 = 0x400;
const RSA_KEY_SIZE: u32 = 0x404;
const RSA_EXP_SIZE: u32 = 0x408;
const RSA_KEYTABLE_ADDR: u32 = 0x420;
const RSA_KEYTABLE_DATA: u32 = 0x424;
const RSA_OUTPUT: u32 = 0x428;
const STATUS: u32 = 0x800;
const ERR_STATUS: u32 = 0x804;

const INT_OP_DONE: u32 = 1 << 4;

/// This 2015 prototype's package1ldr derives a value through the SE key
/// ladder (SBK keyslot 14 -> 13 -> 11) and compares it against a 16-byte
/// value baked into the BCT, which depends on the console's real SBK fuses.
/// With no fuse dump the emulator's SBK is zero, so the derived value never
/// matches and the loader takes a fatal halt (the `beq` at IRAM
/// `PROTO_VERIFY_BRANCH`, into a FLOW self-halt) before it would decrypt the
/// pk11 body. When the decrypted package1 is supplied out of band
/// (`--package1-dec`) the loader's derived key is not used at all -- the
/// plaintext is spliced straight into the IRAM package1 region (see the
/// DST_MEMORY arm below) -- so this verification is spurious for us. NOP the
/// branch so the loader falls through to its normal continuation. The patch
/// is gated on both the supplied blob AND the exact branch bytes still being
/// present, so it is idempotent and a no-op on any other firmware.
const PROTO_VERIFY_BRANCH: u32 = 0x4001_1270;
/// IRAM address that offset 0 of the supplied decrypted package1 blob maps
/// to. The BootROM loads package1 from eMMC to IRAM 0x40010000, but the first
/// 0x20 bytes are package1's own header (a signature plus an ASCII build
/// timestamp); the loader body -- and the entry the BootROM jumps to -- is at
/// 0x40010020. The decrypted blobs produced for these prototypes omit that
/// header and begin at the loader body, so their offset 0 is 0x40010020. The
/// pk11 header (package1 offset 0x3fe0 in the blob) therefore decrypts into
/// IRAM 0x40014000, which is exactly where package1ldr validates the "PK11"
/// magic.
const PACKAGE1_IRAM_BASE: u32 = 0x4001_0020;
/// `beq #0x400112c8` (cond 0, offset +0x2a), little-endian in IRAM.
const PROTO_VERIFY_BEQ: [u8; 2] = [0x2a, 0xd0];
/// `mov r8, r8` -- the canonical Thumb no-op.
const THUMB_NOP: [u8; 2] = [0xc0, 0x46];

const ALG_NOP: u32 = 0;
const ALG_AES: u32 = 1;
const ALG_RNG: u32 = 2;
const ALG_SHA: u32 = 3;
const ALG_RSA: u32 = 4;

const DST_MEMORY: u32 = 0;
const DST_HASHREG: u32 = 1;
const DST_KEYTAB: u32 = 2;
const DST_RSAREG: u32 = 4;

const INPUT_MEMORY: u32 = 0;
const INPUT_RANDOM: u32 = 1;
const INPUT_AESOUT: u32 = 2;
const INPUT_LINEAR_CTR: u32 = 3;
const XOR_TOP: u32 = 2;
const XOR_BOTTOM: u32 = 3;
const VCTRAM_AESOUT: u32 = 2;
const VCTRAM_PREVAHB: u32 = 3;

#[derive(Clone, Copy)]
pub struct KeySlot {
    /// 16 words: 0-7 key, 8-11 original IV, 12-15 updated IV.
    pub words: [u32; 16],
}

impl KeySlot {
    fn bytes(&self, first_word: usize, n_words: usize) -> Vec<u8> {
        self.words[first_word..first_word + n_words].iter().flat_map(|w| w.to_le_bytes()).collect()
    }

    fn set_bytes(&mut self, first_word: usize, data: &[u8]) {
        for (i, c) in data.chunks(4).enumerate() {
            self.words[first_word + i] = u32::from_le_bytes(c.try_into().unwrap());
        }
    }
}

/// What `OPERATION = CTX_SAVE` snapshots and what the next CTX_SAVE
/// (the restore direction) loads back: every AES and RSA keyslot's full
/// state. Horizon saves the context on SC7 entry and restores it on wake;
/// our emulator stops the CPU in between, so no state changes while a
/// snapshot is held and the save/restore pair is lossless.
#[derive(Clone)]
struct SavedContext {
    keyslots: [KeySlot; 16],
    rsa_keys: [[[u32; 64]; 2]; 2],
}

pub struct SecurityEngine {
    pub name: &'static str,
    regs: RegFile,
    pub keyslots: [KeySlot; 16],
    /// RSA key slots: [slot][0 = exponent, 1 = modulus][word]
    pub rsa_keys: [[[u32; 64]; 2]; 2],
    hash_result: [u32; 16],
    rsa_output: [u32; 64],
    int_status: u32,
    rng_state: u64,
    pub ops: u64,
    /// Held between a CTX_SAVE and the matching CTX_RESTORE. Our emulator
    /// cannot distinguish the two CTX_SAVE_CONFIG directions reliably, so
    /// the pair alternates: first OPERATION=3 saves, next restores (and
    /// clears), next saves again, etc. (See `operate_ctx_save`.)
    saved_context: Option<SavedContext>,
    /// A synthetic SRK the emulator uses to fill the CTX_SAVE output with
    /// plausible bytes (so TZRAM doesn't hold plaintext keys after a save).
    /// 16 random bytes, generated on the first save.
    ctx_srk: Option<[u8; 16]>,
    /// Decrypted package1-proper (pk11) supplied out of band (--package1-dec),
    /// for prototypes whose package1 key was withheld. When an AES op would
    /// write its (keyless, wrong) output into the IRAM package1 region, this
    /// plaintext is substituted instead, so package1ldr's PK11 check passes.
    pub package1_plain: Option<Vec<u8>>,
    /// Real package2 key supplied out of band (keyfile `package2_key[_00]`), for
    /// prototypes whose master-key chain the emulator can't reproduce (the
    /// console SBK that seeds it is withheld). When the Secure Monitor derives
    /// its package2 key — an AES-ECB of `package2_key_source` into a key slot —
    /// this value is written into the destination slot instead of the (wrong)
    /// slot-12 result, so the subsequent package2 decrypt is correct. Paired
    /// with `package2_key_source` to recognise exactly that derivation.
    pub package2_key: Option<[u8; 16]>,
    pub package2_key_source: Option<[u8; 16]>,
    /// Real per-console device key supplied out of band (keyfile `device_key`),
    /// for prototypes whose keyblob the emulator can't decrypt (the console SBK
    /// and the keyblob keys are withheld). Horizon derives the device key by
    /// unwrapping `per_console_key_source` with a keyblob-derived key; since the
    /// emulator's keyblob key is a placeholder, that device key is wrong, and
    /// every key below it — in particular the eMMC BIS keys that decrypt the
    /// SYSTEM/USER/SAFE partitions — is wrong too, so the partitions read as
    /// corrupt. When a key-table derivation unwraps `per_console_key_source`,
    /// the supplied real device key is written into the destination slot
    /// instead of the wrongly-derived one, and the BIS keys below it then derive
    /// correctly, exactly as on hardware. Paired with `per_console_key_source`
    /// to recognise that derivation.
    pub device_key: Option<[u8; 16]>,
    pub per_console_key_source: Option<[u8; 16]>,
    /// Real master key supplied out of band (keyfile `master_key_00`/`master_key`),
    /// for prototypes whose master-key chain the emulator can't reproduce (the
    /// keyblob the chain decrypts from needs the withheld console SBK and TSEC
    /// keys). Horizon derives the master key by unwrapping `master_key_source`
    /// with a keyblob-derived master kek; the emulator's kek is a placeholder, so
    /// the master key is wrong — and with it every key derived from it, including
    /// the NCA header and key-area keys, so signed system NCAs fail to open
    /// (2002-4517) and no program loads. When a key-table derivation unwraps
    /// `master_key_source`, the supplied real master key is written into the
    /// destination slot instead of the wrongly-derived one; the package2 key, the
    /// NCA keys and the rest then derive correctly, exactly as on hardware.
    pub master_key: Option<[u8; 16]>,
    pub master_key_source: Option<[u8; 16]>,
}

impl SecurityEngine {
    pub fn new(name: &'static str) -> SecurityEngine {
        let mut regs = RegFile::default();
        regs.set(SE_SECURITY, SE_SECURITY_RESET);
        // Key access controls reset to "everything allowed"; secure
        // software clears bits to lock key slots down.
        regs.set(CRYPTO_SECURITY_PERKEY, 0xffff);
        for i in 0..16 {
            regs.set(CRYPTO_KEYTABLE_ACCESS + 4 * i, 0x7f);
        }
        regs.set(RSA_SECURITY_PERKEY, 0x3);
        regs.set(RSA_KEYTABLE_ACCESS, 0x7);
        regs.set(RSA_KEYTABLE_ACCESS + 4, 0x7);
        SecurityEngine {
            name,
            regs,
            keyslots: [KeySlot { words: [0; 16] }; 16],
            rsa_keys: [[[0; 64]; 2]; 2],
            hash_result: [0; 16],
            rsa_output: [0; 64],
            int_status: 0,
            rng_state: rng_seed(),
            ops: 0,
            saved_context: None,
            ctx_srk: None,
            package1_plain: None,
            package2_key: None,
            package2_key_source: None,
            device_key: None,
            per_console_key_source: None,
            master_key: None,
            master_key_source: None,
        }
    }

    /// Level of the SE interrupt output (Tegra IRQ 58).
    pub fn interrupt_line(&self) -> bool {
        self.int_status & self.regs.get(INT_ENABLE) != 0
    }

    /// Install a raw AES key into a slot (as earlier boot stages would).
    pub fn set_aes_key(&mut self, slot: usize, key: &[u8]) {
        self.keyslots[slot].words[..8].fill(0);
        self.keyslots[slot].set_bytes(0, key);
    }

    pub fn aes_key(&self, slot: usize, len: usize) -> Vec<u8> {
        self.keyslots[slot].bytes(0, len / 4)
    }

    fn next_random(&mut self) -> u8 {
        if self.rng_state == 0 {
            self.rng_state = 0x5eed_1234_abcd_ef01;
        }
        // xorshift64*
        let mut x = self.rng_state;
        x ^= x >> 12;
        x ^= x << 25;
        x ^= x >> 27;
        self.rng_state = x;
        (x.wrapping_mul(0x2545_f491_4f6c_dd1d) >> 56) as u8
    }

    /// Whether `addr` is in secure on-chip memory, which the secure
    /// monitor hands to the engine by physical address.
    fn is_secure_mem(addr: u32) -> bool {
        let a = addr as u64;
        (map::IRAM_BASE..map::IRAM_BASE + map::IRAM_SIZE).contains(&a)
            || (map::TZRAM_BASE..map::TZRAM_BASE + map::TZRAM_SIZE).contains(&a)
    }

    /// Engine memory read: linked lists and buffers are device addresses
    /// (through the SMMU when the SE client is translated, as for the
    /// buffers spl maps), except for secure memory.
    fn dma_read(ctx: &mut Ctx, addr: u32, out: &mut [u8]) {
        if Self::is_secure_mem(addr) {
            ctx.mem.read_bytes(addr as u64, out);
        } else {
            ctx.dma_read(addr as u64, out);
        }
    }

    fn dma_write(ctx: &mut Ctx, addr: u32, data: &[u8]) {
        if Self::is_secure_mem(addr) {
            ctx.mem.write_bytes(addr as u64, data);
        } else {
            ctx.dma_write(addr as u64, data);
        }
    }

    /// Gather the buffer described by an SE linked list.
    fn read_ll(ctx: &mut Ctx, ll_addr: u32) -> Vec<(u32, u32)> {
        if ll_addr == 0 {
            return Vec::new();
        }
        let mut hdr = [0u8; 4];
        Self::dma_read(ctx, ll_addr, &mut hdr);
        let n = u32::from_le_bytes(hdr) as usize + 1;
        let mut out = Vec::with_capacity(n);
        for i in 0..n.min(64) {
            let mut e = [0u8; 8];
            Self::dma_read(ctx, ll_addr + 4 + 8 * i as u32, &mut e);
            out.push((
                u32::from_le_bytes(e[0..4].try_into().unwrap()),
                u32::from_le_bytes(e[4..8].try_into().unwrap()),
            ));
        }
        out
    }

    fn gather_input(&self, ctx: &mut Ctx) -> Vec<u8> {
        let mut data = Vec::new();
        for (addr, size) in Self::read_ll(ctx, self.regs.get(IN_LL_ADDR)) {
            let start = data.len();
            data.resize(start + size as usize, 0);
            Self::dma_read(ctx, addr, &mut data[start..]);
        }
        data
    }

    fn scatter_output(&self, ctx: &mut Ctx, data: &[u8]) {
        let mut off = 0usize;
        for (addr, size) in Self::read_ll(ctx, self.regs.get(OUT_LL_ADDR)) {
            if off >= data.len() {
                break;
            }
            let n = (size as usize).min(data.len() - off);
            Self::dma_write(ctx, addr, &data[off..off + n]);
            off += n;
        }
    }

    /// If a decrypted package1 was supplied and the prototype's package1ldr
    /// is in IRAM with its SBK-verify branch intact, NOP that branch so the
    /// (unneeded, SBK-dependent) 16-byte check cannot halt the boot. Called
    /// on every SE operation while the blob is set; the byte-signature guard
    /// makes it fire exactly once, at the first key-ladder op, which runs
    /// before the branch is reached. The write marks the IRAM code page dirty
    /// (see PhysMem::write_bytes), so any cached JIT translation is dropped.
    fn maybe_patch_proto_verify(&self, ctx: &mut Ctx, slot: usize) {
        // Trigger only on the SBK key-ladder entry (an AES op keyed on the
        // SBK slot, 14), which runs inside package1ldr after the BootROM has
        // already verified the image's RSA-PSS signature and jumped to it.
        // Gating on slot 14 keeps the patch clear of the BootROM's own SHA/RSA
        // verification ops -- patching IRAM mid-verification would corrupt the
        // image being hashed and make its signature fail.
        if slot != 14 || self.package1_plain.is_none() {
            return;
        }
        let mut cur = [0u8; 2];
        ctx.mem.read_bytes(PROTO_VERIFY_BRANCH as u64, &mut cur);
        if cur == PROTO_VERIFY_BEQ {
            ctx.mem.write_bytes(PROTO_VERIFY_BRANCH as u64, &THUMB_NOP);
            crate::info!(
                "{}: package1ldr SBK-verify branch at {:#x} NOP'd (decrypted package1 supplied; derived key not needed)",
                self.name,
                PROTO_VERIFY_BRANCH
            );
        }
    }

    fn start(&mut self, ctx: &mut Ctx) {
        self.ops += 1;
        let config = self.regs.get(CONFIG);
        let enc_alg = (config >> 12) & 0xf;
        let dec_alg = (config >> 8) & 0xf;
        let dst = (config >> 2) & 7;
        match (enc_alg, dec_alg) {
            (ALG_AES, _) | (ALG_NOP, ALG_AES) => self.op_aes(ctx, enc_alg == ALG_AES, config, dst),
            (ALG_SHA, _) => self.op_sha(ctx, config),
            (ALG_RSA, _) => self.op_rsa(ctx, dst),
            (ALG_RNG, _) => self.op_rng(ctx, dst),
            _ => crate::warn!("{}: unsupported CONFIG {:#010x}", self.name, config),
        }
        self.int_status |= INT_OP_DONE;
    }

    fn op_aes(&mut self, ctx: &mut Ctx, encrypt_alg: bool, config: u32, dst: u32) {
        let crypto = self.regs.get(CRYPTO_CONFIG);
        let slot = ((crypto >> 24) & 0xf) as usize;
        self.maybe_patch_proto_verify(ctx, slot);
        let mode = if encrypt_alg { config >> 24 } else { (config >> 16) & 0xff };
        let key_words = match mode {
            0 => 4,
            1 => 6,
            _ => 8,
        };
        let key = self.keyslots[slot].bytes(0, key_words);
        // SL_LOG_SE_KEYS=1: log the key slot used by each AES op, and for a
        // keytable-destination unwrap the destination slot, to trace key
        // derivation (e.g. the package1 key ladder).
        if std::env::var("SL_LOG_SE_KEYS").is_ok() {
            let kek = self.keyslots[slot].bytes(0, 4);
            let khex: String = kek.iter().map(|b| format!("{:02x}", b)).collect();
            let dslot = (self.regs.get(CRYPTO_KEYTABLE_DST) >> 8) & 0xf;
            let dest = if dst == DST_KEYTAB { format!("keyslot {}", dslot) } else { format!("dst-code {}", dst) };
            crate::info!(
                "SEKEY op={} src/kek slot {} = {} -> {}",
                if encrypt_alg { "enc" } else { "dec" },
                slot,
                khex,
                dest,
            );
        }
        let aes = Aes::new(&key);
        let core_encrypt = crypto & (1 << 8) != 0;
        let iv_updated = crypto & (1 << 7) != 0;
        let vctram_sel = (crypto >> 5) & 3;
        let input_sel = (crypto >> 3) & 3;
        let xor_pos = (crypto >> 1) & 3;
        let ctr_step = ((crypto >> 11) & 0xff).max(1) as u128;
        let blocks = self.regs.get(CRYPTO_LAST_BLOCK) as usize + 1;

        let input = if input_sel == INPUT_MEMORY || input_sel == INPUT_LINEAR_CTR {
            self.gather_input(ctx)
        } else {
            Vec::new()
        };
        let mut vctram: [u8; 16] = self.keyslots[slot].bytes(if iv_updated { 12 } else { 8 }, 4).try_into().unwrap();
        let mut ctr = [0u8; 16];
        for i in 0..4 {
            ctr[4 * i..4 * i + 4].copy_from_slice(&self.regs.get(CRYPTO_LINEAR_CTR + 4 * i as u32).to_le_bytes());
        }
        let mut prev_out = [0u8; 16];
        let mut out = Vec::with_capacity(blocks * 16);
        for b in 0..blocks {
            let mut mem_block = [0u8; 16];
            let s = b * 16;
            if s < input.len() {
                let n = (input.len() - s).min(16);
                mem_block[..n].copy_from_slice(&input[s..s + n]);
            }
            let mut blk = match input_sel {
                INPUT_LINEAR_CTR => ctr,
                INPUT_AESOUT => prev_out,
                INPUT_RANDOM => std::array::from_fn(|_| self.next_random()),
                _ => mem_block,
            };
            if xor_pos == XOR_TOP {
                for i in 0..16 {
                    blk[i] ^= vctram[i];
                }
            }
            if core_encrypt {
                aes.encrypt_block(&mut blk);
            } else {
                aes.decrypt_block(&mut blk);
            }
            if xor_pos == XOR_BOTTOM {
                let x = if input_sel == INPUT_LINEAR_CTR { mem_block } else { vctram };
                for i in 0..16 {
                    blk[i] ^= x[i];
                }
            }
            match vctram_sel {
                VCTRAM_AESOUT => vctram = blk,
                VCTRAM_PREVAHB => vctram = mem_block,
                _ => {}
            }
            if input_sel == INPUT_LINEAR_CTR {
                ctr = (u128::from_be_bytes(ctr).wrapping_add(ctr_step)).to_be_bytes();
            }
            prev_out = blk;
            out.extend_from_slice(&blk);
        }
        // Chaining value and counter are left in the hardware for the next op.
        self.keyslots[slot].set_bytes(12, &vctram);
        for i in 0..4 {
            self.regs
                .set(CRYPTO_LINEAR_CTR + 4 * i as u32, u32::from_le_bytes(ctr[4 * i..4 * i + 4].try_into().unwrap()));
        }
        match dst {
            DST_MEMORY => {
                // package1ldr decrypts the encrypted pk11 body into the IRAM
                // package1 region (~0x40013000) in a single AES-CTR op. On this
                // prototype the pk11 key is withheld from the keyfile, so the SE
                // produces garbage. When the user supplies a legitimately
                // obtained decrypted package1 blob via `--package1-dec`, splice
                // it in here in place of the keyless SE output so the loader's
                // PK11 check passes and boot continues.
                if let Some(plain) = self.package1_plain.as_ref() {
                    let out_first =
                        Self::read_ll(ctx, self.regs.get(OUT_LL_ADDR)).first().map(|&(a, _)| a).unwrap_or(0);
                    let in_first =
                        Self::read_ll(ctx, self.regs.get(IN_LL_ADDR)).first().map(|&(a, _)| a).unwrap_or(0);
                    // package1ldr decrypts the pk11 in more than one AES-CTR op:
                    // the header (package1 offset ~0x3fe0) into a stack buffer to
                    // validate it, then the sections (offset 0x4000..) in place in
                    // the IRAM package1 region. The plaintext for any such op is
                    // keyed by the ENCRYPTED SOURCE offset, not the destination:
                    // the engine reads encrypted package1[off] and writes the
                    // plaintext wherever it likes, so substitute plain[off..]. For
                    // a full decrypted package1, offset 0 is the IRAM load base
                    // (PACKAGE1_IRAM_BASE); a bare pk11 body (starting "PK11") has
                    // no loader trampoline, so fall back to splicing at the output
                    // start (correct for the in-place section decrypt).
                    let bare_body = plain.starts_with(b"PK11");
                    let src_in_pkg = (PACKAGE1_IRAM_BASE..PACKAGE1_IRAM_BASE + 0x3_0000).contains(&in_first);
                    let dst_in_pkg = (PACKAGE1_IRAM_BASE..PACKAGE1_IRAM_BASE + 0x3_0000).contains(&out_first);
                    if !bare_body && src_in_pkg {
                        let pkg_off = in_first.wrapping_sub(PACKAGE1_IRAM_BASE) as usize;
                        let mut sub = out.clone();
                        let n = if pkg_off < plain.len() { (plain.len() - pkg_off).min(sub.len()) } else { 0 };
                        if n > 0 {
                            sub[..n].copy_from_slice(&plain[pkg_off..pkg_off + n]);
                        }
                        crate::info!(
                            "{}: substituting supplied decrypted package1 ({} of {} bytes) from source {:#x} (package1 offset {:#x}) to {:#x}",
                            self.name, n, sub.len(), in_first, pkg_off, out_first
                        );
                        self.scatter_output(ctx, &sub);
                    } else if bare_body && dst_in_pkg {
                        let mut sub = out.clone();
                        let n = plain.len().min(sub.len());
                        sub[..n].copy_from_slice(&plain[..n]);
                        crate::info!(
                            "{}: substituting supplied decrypted pk11 body ({} of {} bytes) at {:#x}",
                            self.name, n, sub.len(), out_first
                        );
                        self.scatter_output(ctx, &sub);
                    } else {
                        self.scatter_output(ctx, &out);
                    }
                } else {
                    self.scatter_output(ctx, &out);
                }
            }
            DST_HASHREG => {
                let last = &out[out.len() - 16..];
                for i in 0..4 {
                    self.hash_result[i] = u32::from_le_bytes(last[4 * i..4 * i + 4].try_into().unwrap());
                }
            }
            DST_KEYTAB => {
                let d = self.regs.get(CRYPTO_KEYTABLE_DST);
                let dslot = ((d >> 8) & 0xf) as usize;
                let quad = (d & 3) as usize;
                // Prototype package2 key: if this derivation is the Secure
                // Monitor unwrapping `package2_key_source` (and a real package2
                // key was supplied via the keyfile), the slot-12 master key the
                // emulator holds is wrong — the console SBK that seeds the real
                // master-key chain is withheld — so substitute the supplied key.
                // The same applies one level deeper, to the per-console device
                // key: Horizon unwraps `per_console_key_source` with a
                // keyblob-derived key the emulator can't reproduce, so the
                // device key (and every eMMC BIS key below it) is wrong.
                // Substitute the supplied real device key so the BIS keys derive
                // correctly (see `device_key`).
                let mut bytes: [u8; 16] = out[..16].try_into().unwrap();
                if input.len() >= 16 {
                    if std::env::var("SL_LOG_SE_KEYS").is_ok() {
                        let ihex: String = input[..16].iter().map(|b| format!("{:02x}", b)).collect();
                        crate::info!("SEKEY keytab unwrap input[..16] = {} -> slot {} quad {}", ihex, dslot, quad);
                    }
                    if let (Some(pk), Some(src)) = (self.package2_key, self.package2_key_source) {
                        if input[..16] == src {
                            crate::info!(
                                "{}: substituting supplied package2 key into derived slot {}",
                                self.name, dslot
                            );
                            bytes = pk;
                        }
                    }
                    if let (Some(dk), Some(src)) = (self.device_key, self.per_console_key_source) {
                        if input[..16] == src {
                            crate::info!(
                                "{}: substituting supplied device key into derived slot {}",
                                self.name, dslot
                            );
                            bytes = dk;
                        }
                    }
                    if let (Some(mk), Some(src)) = (self.master_key, self.master_key_source) {
                        if input[..16] == src {
                            crate::info!(
                                "{}: substituting supplied master key into derived slot {}",
                                self.name, dslot
                            );
                            bytes = mk;
                        }
                    }
                }
                self.keyslots[dslot].set_bytes(quad * 4, &bytes);
                crate::debug!("{}: derived key into slot {} quad {}", self.name, dslot, quad);
            }
            _ => crate::warn!("{}: AES with unsupported destination {}", self.name, dst),
        }
        crate::trace!(
            "{}: AES {} slot {} blocks {} crypto {:#x}",
            self.name,
            if core_encrypt { "enc" } else { "dec" },
            slot,
            blocks,
            crypto
        );
    }

    fn op_sha(&mut self, ctx: &mut Ctx, config: u32) {
        let kind = match config >> 24 {
            0 => ShaKind::Sha1,
            4 => ShaKind::Sha224,
            5 => ShaKind::Sha256,
            m => {
                crate::warn!("{}: SHA mode {} (SHA-384/512) not implemented", self.name, m);
                return;
            }
        };
        let data = self.gather_input(ctx);
        let total_bits = self.regs.get(SHA_MSG_LENGTH) as u64 | ((self.regs.get(SHA_MSG_LENGTH + 4) as u64) << 32);
        let left_bits = self.regs.get(SHA_MSG_LEFT) as u64 | ((self.regs.get(SHA_MSG_LEFT + 4) as u64) << 32);
        let init = self.regs.get(SHA_CONFIG) & 1 != 0;
        let mut h = if init {
            Sha::new(kind)
        } else {
            let mut st = [0u32; 8];
            st.copy_from_slice(&self.hash_result[..8]);
            // Bytes already hashed = total - left (both in bits).
            let done = total_bits.saturating_sub(left_bits) / 8;
            Sha::with_state(kind, st, done)
        };
        let chunk_bits = data.len() as u64 * 8;
        if left_bits <= chunk_bits {
            let digest_len = total_bits / 8;
            h.update(&data[..(left_bits / 8) as usize]);
            let digest = h.finish_with_len(Some(digest_len));
            self.hash_result = [0; 16];
            for (i, c) in digest.chunks(4).enumerate() {
                let mut w = [0u8; 4];
                w[..c.len()].copy_from_slice(c);
                self.hash_result[i] = u32::from_be_bytes(w);
            }
        } else {
            h.update(&data);
            self.hash_result[..8].copy_from_slice(&h.state);
            let left = left_bits - chunk_bits;
            self.regs.set(SHA_MSG_LEFT, left as u32);
            self.regs.set(SHA_MSG_LEFT + 4, (left >> 32) as u32);
        }
    }

    fn op_rsa(&mut self, ctx: &mut Ctx, dst: u32) {
        let slot = ((self.regs.get(RSA_CONFIG) >> 24) & 1) as usize;
        let mod_words = ((self.regs.get(RSA_KEY_SIZE) as usize & 3) + 1) * 16;
        let exp_words = (self.regs.get(RSA_EXP_SIZE) as usize).clamp(1, 64);
        let input = self.gather_input(ctx);
        let mut limbs = bignum::from_le_bytes(&input[..input.len().min(mod_words * 4)]);
        limbs.resize(mod_words, 0);
        let exp = &self.rsa_keys[slot][0][..exp_words];
        let modulus = &self.rsa_keys[slot][1][..mod_words];
        let mut r = bignum::modpow(&limbs, exp, modulus);
        r.resize(64, 0);
        crate::debug!("{}: RSA-{} exp-mod with slot {}", self.name, mod_words * 32, slot);
        if std::env::var_os("SL_RSA_DUMP").is_some() {
            let hx = |w: &[u32]| w.iter().map(|v| format!("{:08x}", v)).collect::<Vec<_>>().join("");
            eprintln!("[RSA] slot={} mod_words={} exp_words={} inlen={}", slot, mod_words, exp_words, input.len());
            eprintln!("[RSA] IN  ={}", hx(&limbs));
            eprintln!("[RSA] EXP ={}", hx(exp));
            eprintln!("[RSA] MOD ={}", hx(modulus));
            eprintln!("[RSA] OUT ={}", hx(&r[..mod_words]));
            for s in 0..16 {
                let kb = self.keyslots[s].bytes(0, 8);
                eprintln!("[KEY] slot {:2} = {}", s, kb.iter().map(|b| format!("{:02x}", b)).collect::<String>());
            }
        }
        match dst {
            DST_RSAREG => self.rsa_output.copy_from_slice(&r[..64]),
            _ => {
                let bytes = bignum::to_le_bytes(&r, mod_words * 4);
                self.scatter_output(ctx, &bytes);
            }
        }
    }

    fn op_rng(&mut self, ctx: &mut Ctx, dst: u32) {
        let blocks = self.regs.get(CRYPTO_LAST_BLOCK) as usize + 1;
        let data: Vec<u8> = (0..blocks * 16).map(|_| self.next_random()).collect();
        match dst {
            DST_MEMORY => self.scatter_output(ctx, &data),
            DST_KEYTAB => {
                let d = self.regs.get(CRYPTO_KEYTABLE_DST);
                let dslot = ((d >> 8) & 0xf) as usize;
                self.keyslots[dslot].set_bytes((d & 3) as usize * 4, &data[..16]);
            }
            _ => {}
        }
    }

    /// OPERATION = CTX_SAVE handles both directions of SE context save on
    /// the real SE (a bit in CTX_SAVE_CONFIG picks save vs restore). We
    /// alternate: first call snapshots, next restores. Horizon's SC7
    /// sequence is save-then-sleep-then-restore, and the emulator stops
    /// the CPU between the two, so this alternation lines up.
    fn operate_ctx_save(&mut self, ctx: &mut Ctx) {
        self.int_status |= INT_OP_DONE;
        if let Some(saved) = self.saved_context.take() {
            // RESTORE: put the keyslots back.
            self.keyslots = saved.keyslots;
            self.rsa_keys = saved.rsa_keys;
            crate::info!("{}: CTX_SAVE (restore direction): keyslots restored", self.name);
            return;
        }
        // SAVE: snapshot and write pseudo-random bytes to the destination
        // so TZRAM doesn't hold plaintext keys after the save.
        self.saved_context = Some(SavedContext {
            keyslots: self.keyslots,
            rsa_keys: self.rsa_keys,
        });
        if self.ctx_srk.is_none() {
            self.ctx_srk = Some(std::array::from_fn(|_| self.next_random()));
        }
        // The real context blob is a fixed size (keyslots + IVs + RSA
        // slots + SRK blocks + checksum, around 0x840 bytes). We don't
        // know how many blocks the output buffer expects, so fill up to
        // CRYPTO_LAST_BLOCK blocks with a stable pseudo-random pattern
        // derived from the SRK (same input + same SRK -> same bytes, so
        // a re-save produces identical output as on hardware).
        let blocks = self.regs.get(CRYPTO_LAST_BLOCK) as usize + 1;
        let mut data = Vec::with_capacity(blocks * 16);
        let srk = self.ctx_srk.unwrap();
        for i in 0..blocks * 16 {
            // Mix the SRK byte with the offset; good enough for "not zero
            // and not the plain key".
            data.push(srk[i & 0xf] ^ (i as u8).wrapping_mul(0x9b));
        }
        self.scatter_output(ctx, &data);
        crate::info!(
            "{}: CTX_SAVE (save direction): snapshotted 16 AES + 2 RSA keyslots, {} bytes to the output buffer",
            self.name,
            blocks * 16
        );
    }
}

impl Mmio for SecurityEngine {
    fn read(&mut self, off: u32, _ctx: &mut Ctx) -> u32 {
        self.peek(off)
    }

    fn write(&mut self, off: u32, val: u32, ctx: &mut Ctx) {
        match off {
            // Key access controls are sticky: bits can only be cleared.
            CRYPTO_SECURITY_PERKEY
            | CRYPTO_KEYTABLE_ACCESS..=0x2c0
            | RSA_SECURITY_PERKEY
            | RSA_KEYTABLE_ACCESS
            | 0x414 => {
                let v = self.regs.get(off) & val;
                self.regs.set(off, v);
            }
            OPERATION => {
                if matches!(val, 1 | 2 | 4) {
                    self.start(ctx);
                } else if val == 3 {
                    self.operate_ctx_save(ctx);
                }
            }
            INT_STATUS => self.int_status &= !val,
            HASH_RESULT..=0x06c => self.hash_result[((off - HASH_RESULT) / 4) as usize] = val,
            CRYPTO_KEYTABLE_DATA => {
                let a = self.regs.get(CRYPTO_KEYTABLE_ADDR);
                self.keyslots[((a >> 4) & 0xf) as usize].words[(a & 0xf) as usize] = val;
            }
            RSA_KEYTABLE_DATA => {
                let a = self.regs.get(RSA_KEYTABLE_ADDR);
                let slot = ((a >> 7) & 1) as usize;
                let which = ((a >> 6) & 1) as usize;
                self.rsa_keys[slot][which][(a & 0x3f) as usize] = val;
                // The address auto-increments on the real hardware.
                self.regs.set(RSA_KEYTABLE_ADDR, (a & !0x3f) | ((a + 1) & 0x3f));
            }
            _ => self.regs.set(off, val),
        }
    }

    fn peek(&self, off: u32) -> u32 {
        match off {
            INT_STATUS => self.int_status,
            HASH_RESULT..=0x06c => self.hash_result[((off - HASH_RESULT) / 4) as usize],
            CRYPTO_KEYTABLE_DATA => {
                let a = self.regs.get(CRYPTO_KEYTABLE_ADDR);
                self.keyslots[((a >> 4) & 0xf) as usize].words[(a & 0xf) as usize]
            }
            RSA_OUTPUT..=0x524 => self.rsa_output[((off - RSA_OUTPUT) / 4) as usize],
            STATUS | ERR_STATUS => 0,
            _ => self.regs.get(off),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::memory::{Ram, SparseRam};
    use crate::soc::{Clock, PhysMem, Signals};

    struct Env {
        mem: PhysMem,
        clock: Clock,
        sig: Signals,
    }

    impl Env {
        fn new() -> Env {
            Env {
                mem: PhysMem {
                    irom: Ram::new(0x100),
                    iram: Ram::new(0x40000),
                    dram: SparseRam::new(0x100000),
                    tzram: Ram::new(0x100),
                    irom_enabled: true,
                    code_pages: Default::default(),
                code_pages_a64: Default::default(),
            code_pages_a9: Default::default(),
            gpu_pages: Default::default(),
            gmmu_cache: Default::default(),
                },
                clock: Clock { ticks: 0, ticks_per_us: 1 },
                sig: Signals::default(),
            }
        }
        fn ctx(&mut self) -> Ctx<'_> {
            Ctx { mem: &mut self.mem, clock: &self.clock, sig: &mut self.sig, cpu: 4, iommu: None }
        }
    }

    const IN_LL: u64 = 0x4000_0000;
    const OUT_LL: u64 = 0x4000_0100;
    const IN_BUF: u64 = 0x4000_1000;
    const OUT_BUF: u64 = 0x4000_2000;

    fn setup_ll(env: &mut Env, se: &mut SecurityEngine, in_len: u32, out_len: u32) {
        let mut ll = vec![];
        ll.extend_from_slice(&0u32.to_le_bytes());
        ll.extend_from_slice(&(IN_BUF as u32).to_le_bytes());
        ll.extend_from_slice(&in_len.to_le_bytes());
        env.mem.write_bytes(IN_LL, &ll);
        let mut ll = vec![];
        ll.extend_from_slice(&0u32.to_le_bytes());
        ll.extend_from_slice(&(OUT_BUF as u32).to_le_bytes());
        ll.extend_from_slice(&out_len.to_le_bytes());
        env.mem.write_bytes(OUT_LL, &ll);
        let mut c = env.ctx();
        se.write(IN_LL_ADDR, IN_LL as u32, &mut c);
        se.write(OUT_LL_ADDR, OUT_LL as u32, &mut c);
    }

    fn hex(s: &str) -> Vec<u8> {
        (0..s.len()).step_by(2).map(|i| u8::from_str_radix(&s[i..i + 2], 16).unwrap()).collect()
    }

    #[test]
    fn sha256_via_registers() {
        let mut env = Env::new();
        let mut se = SecurityEngine::new("SE");
        env.mem.write_bytes(IN_BUF, b"abc");
        setup_ll(&mut env, &mut se, 3, 0);
        let mut c = env.ctx();
        se.write(CONFIG, (5 << 24) | (ALG_SHA << 12) | (DST_HASHREG << 2), &mut c);
        se.write(SHA_CONFIG, 1, &mut c);
        se.write(SHA_MSG_LENGTH, 24, &mut c);
        se.write(SHA_MSG_LEFT, 24, &mut c);
        se.write(OPERATION, 1, &mut c);
        assert_eq!(se.read(INT_STATUS, &mut c) & INT_OP_DONE, INT_OP_DONE);
        let mut digest = vec![];
        for i in 0..8 {
            digest.extend_from_slice(&se.read(HASH_RESULT + 4 * i, &mut c).to_be_bytes());
        }
        assert_eq!(digest, hex("ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad"));
    }

    #[test]
    fn aes_ecb_cbc_ctr() {
        // NIST SP 800-38A F.1.1 / F.2.1 / F.5.1 (AES-128)
        let key = hex("2b7e151628aed2a6abf7158809cf4f3c");
        let pt = hex("6bc1bee22e409f96e93d7e117393172aae2d8a571e03ac9c9eb76fac45af8e51");
        let mut env = Env::new();
        let mut se = SecurityEngine::new("SE");
        // load key into slot 3 through the key table registers
        {
            let mut c = env.ctx();
            for i in 0..4 {
                se.write(CRYPTO_KEYTABLE_ADDR, (3 << 4) | i, &mut c);
                se.write(
                    CRYPTO_KEYTABLE_DATA,
                    u32::from_le_bytes(key[4 * i as usize..4 * i as usize + 4].try_into().unwrap()),
                    &mut c,
                );
            }
        }
        env.mem.write_bytes(IN_BUF, &pt);
        setup_ll(&mut env, &mut se, 32, 32);
        let run = |se: &mut SecurityEngine, env: &mut Env, config: u32, crypto: u32| -> Vec<u8> {
            let mut c = env.ctx();
            se.write(CONFIG, config, &mut c);
            se.write(CRYPTO_CONFIG, crypto, &mut c);
            se.write(CRYPTO_LAST_BLOCK, 1, &mut c);
            se.write(OPERATION, 1, &mut c);
            let mut out = vec![0u8; 32];
            env.mem.read_bytes(OUT_BUF, &mut out);
            out
        };
        let ecb = run(&mut se, &mut env, ALG_AES << 12, (3 << 24) | 0x100);
        assert_eq!(ecb, hex("3ad77bb40d7a3660a89ecaf32466ef97f5d3d58503b9699de785895a96fdbaaf"));

        // CBC encrypt, IV 000102..0f
        let iv = hex("000102030405060708090a0b0c0d0e0f");
        {
            let mut c = env.ctx();
            for i in 0..4u32 {
                se.write(CRYPTO_KEYTABLE_ADDR, (3 << 4) | 8 | i, &mut c);
                se.write(
                    CRYPTO_KEYTABLE_DATA,
                    u32::from_le_bytes(iv[4 * i as usize..4 * i as usize + 4].try_into().unwrap()),
                    &mut c,
                );
            }
        }
        let cbc = run(&mut se, &mut env, ALG_AES << 12, (3 << 24) | 0x144);
        assert_eq!(cbc, hex("7649abac8119b246cee98e9b12e9197d5086cb9b507219ee95db113a917678b2"));
        // CBC decrypt back
        env.mem.write_bytes(IN_BUF, &cbc);
        let dec = run(&mut se, &mut env, (ALG_AES << 8), (3 << 24) | 0x66);
        assert_eq!(dec, pt);

        // CTR, counter f0f1..ff
        env.mem.write_bytes(IN_BUF, &pt);
        let ctr = hex("f0f1f2f3f4f5f6f7f8f9fafbfcfdfeff");
        {
            let mut c = env.ctx();
            for i in 0..4u32 {
                se.write(
                    CRYPTO_LINEAR_CTR + 4 * i,
                    u32::from_le_bytes(ctr[4 * i as usize..4 * i as usize + 4].try_into().unwrap()),
                    &mut c,
                );
            }
        }
        let out = run(&mut se, &mut env, ALG_AES << 12, (3 << 24) | 0x91e);
        assert_eq!(out, hex("874d6191b620e3261bef6864990db6ce9806f66b7970fdff8617187bb9fffdff"));
    }

    #[test]
    fn ctx_save_restore_round_trips_keyslots() {
        let mut env = Env::new();
        let mut se = SecurityEngine::new("SE");
        // Put known values in a couple of keyslots and both RSA slots.
        se.keyslots[7].words = [0xdead_beef; 16];
        se.keyslots[14].words = [0xcafe_babe; 16];
        se.rsa_keys[0][1][0] = 3233; // modulus
        se.rsa_keys[0][0][0] = 17;   // exponent
        se.rsa_keys[1][1][5] = 0x1111_2222;
        // SAVE (first OPERATION=3). Output destination is in IN_BUF: give
        // the engine enough blocks to write pseudo-random context bytes.
        setup_ll(&mut env, &mut se, 0, 2048);
        env.mem.write_bytes(OUT_BUF, &vec![0u8; 2048]);
        let mut c = env.ctx();
        se.write(CRYPTO_LAST_BLOCK, 127, &mut c);  // 128 blocks = 2048 bytes
        se.write(OPERATION, 3, &mut c);
        // The output buffer should now hold non-zero bytes (pseudo-random
        // from the synthetic SRK), not the keys themselves.
        let mut out = [0u8; 16];
        env.mem.read_bytes(OUT_BUF, &mut out);
        assert!(out.iter().any(|&b| b != 0), "CTX_SAVE wrote zeros");
        let key_bytes = se.keyslots[7].bytes(0, 4);
        assert_ne!(out[..16], key_bytes[..], "CTX_SAVE output contains plaintext keys");
        // Clobber state to prove restore brings it back.
        se.keyslots[7].words = [0; 16];
        se.keyslots[14].words = [0; 16];
        se.rsa_keys[0][1][0] = 0;
        se.rsa_keys[0][0][0] = 0;
        se.rsa_keys[1][1][5] = 0;
        // RESTORE (second OPERATION=3).
        se.write(OPERATION, 3, &mut env.ctx());
        assert_eq!(se.keyslots[7].words, [0xdead_beef; 16]);
        assert_eq!(se.keyslots[14].words, [0xcafe_babe; 16]);
        assert_eq!(se.rsa_keys[0][1][0], 3233);
        assert_eq!(se.rsa_keys[0][0][0], 17);
        assert_eq!(se.rsa_keys[1][1][5], 0x1111_2222);
    }

    #[test]
    fn rsa_small() {
        let mut env = Env::new();
        let mut se = SecurityEngine::new("SE");
        // modulus 3233 (61*53), e = 17, m = 65 -> c = 2790
        se.rsa_keys[0][1][0] = 3233;
        se.rsa_keys[0][0][0] = 17;
        let mut msg = vec![0u8; 256];
        msg[0] = 65;
        env.mem.write_bytes(IN_BUF, &msg);
        setup_ll(&mut env, &mut se, 256, 0);
        let mut c = env.ctx();
        se.write(RSA_CONFIG, 0, &mut c);
        se.write(RSA_KEY_SIZE, 3, &mut c);
        se.write(RSA_EXP_SIZE, 1, &mut c);
        se.write(CONFIG, (ALG_RSA << 12) | (DST_RSAREG << 2), &mut c);
        se.write(OPERATION, 1, &mut c);
        assert_eq!(se.read(RSA_OUTPUT, &mut c), 2790);
    }
}

/// The RNG's seed: SL_RNG_SEED, a fixed one in tests, else from the host
/// (std's per-process random hash keys and the time).
fn rng_seed() -> u64 {
    if let Some(v) = std::env::var("SL_RNG_SEED").ok().and_then(|v| v.parse::<u64>().ok()) {
        return v;
    }
    if cfg!(test) {
        return 0x5eed_1234_abcd_ef01;
    }
    use std::hash::{BuildHasher, Hasher};
    let mut h = std::collections::hash_map::RandomState::new().build_hasher();
    h.write_u128(std::time::SystemTime::now().duration_since(std::time::UNIX_EPOCH).map_or(0, |d| d.as_nanos()));
    h.write_u32(std::process::id());
    h.finish() | 1
}
