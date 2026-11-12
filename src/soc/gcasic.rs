//! Game card ASIC ("Lotus3") behind SDMMC2 (0x700b0200).
//!
//! The ASIC is not an MMC card: after tuning (CMD21) the host talks to it
//! with four vendor commands (see switchbrew "Lotus3"):
//!
//! * CMD60 WriteOperation: a 0x40-byte `AsicOperation` as one data block,
//! * CMD61 FinishOperation, CMD62 Sleep, CMD63 UpdateKey,
//!
//! and an operation's data goes through ordinary block reads and writes
//! (CMD17/18, CMD24/25) between WriteOperation and FinishOperation.
//!
//! This model keeps the protocol state and the data pages, and answers the
//! plain operations from an XCI image (card header, card pages). The
//! authenticated ones (certificate, random values, challenges) need the
//! ASIC's keys, which are not public; they get placeholder data and are
//! logged, so what FS asks for shows up in the log.

use super::sdmmc::Storage;

pub const OP_SIZE: usize = 0x40;
pub const PAGE: usize = 0x200;

/// Operation ids (`AsicOperation` byte 0).
pub fn op_name(id: u8) -> &'static str {
    match id {
        0x01 => "SendFirmware",
        0x02 => "ReceiveCertificate",
        0x03 => "SendSocCertificate",
        0x04 => "ReceiveRandomValue",
        0x05 => "SendRandomValue",
        0x06 => "ReceiveDeviceChallenge",
        0x07 => "RespondDeviceChallenge",
        0x08 => "SendHostChallenge",
        0x09 => "ReceiveChallengeResponse",
        0x0a => "ChangeModeToSecure",
        0x0b => "WriteRegister",
        0x0c => "ReadRegister",
        0x0d => "ChangeGcModeToDebug",
        0x0e => "GetCardHeader",
        0x0f => "ChangeGcModeToSecure",
        0x10 => "SendCardCommand",
        0x11 => "EnableCardBus",
        0x12 => "ExchangeRandomValuesInSecureMode",
        0x13 => "ReadRmaInformation",
        0x14 => "ChallengeCardExistence",
        _ => "?",
    }
}

pub struct GcAsic {
    /// The inserted card's image (XCI), if any.
    pub xci: Option<Storage>,
    /// The operation written by the last CMD60, until CMD61.
    op: Option<[u8; OP_SIZE]>,
    /// Data the current operation sends to the host (block reads).
    out: Vec<u8>,
    out_pos: usize,
    /// Data the host sent for the current operation (block writes).
    pub received: Vec<u8>,
    /// Firmware received by SendFirmware (the bootrom's only operation).
    pub firmware: Vec<u8>,
    pub secure: bool,
    /// SendFirmware finished: the ASIC runs its firmware.
    pub firmware_running: bool,
    pub asleep: bool,
    regs: std::collections::HashMap<u32, u32>,
    /// Operations seen, for the log.
    pub ops: u64,
}

impl GcAsic {
    pub fn new(xci: Option<Storage>) -> GcAsic {
        GcAsic {
            xci,
            op: None,
            out: Vec::new(),
            out_pos: 0,
            received: Vec::new(),
            firmware: Vec::new(),
            secure: false,
            firmware_running: false,
            asleep: false,
            regs: Default::default(),
            ops: 0,
        }
    }

    /// The card header: 0x200 bytes at 0x100 of an XCI (after the
    /// 0x100-byte signature, which the ASIC does not send separately).
    pub fn card_header(&mut self) -> Vec<u8> {
        let mut h = vec![0u8; PAGE];
        if let Some(x) = self.xci.as_mut() {
            x.read_at(0, &mut h);
        }
        h
    }

    /// CMD60's data block: start an operation.
    pub fn write_operation(&mut self, buf: &[u8]) {
        let mut op = [0u8; OP_SIZE];
        let n = buf.len().min(OP_SIZE);
        op[..n].copy_from_slice(&buf[..n]);
        self.ops += 1;
        let id = op[0];
        crate::info!(
            "GC ASIC: operation {:#04x} {} data {:02x?}",
            id,
            op_name(id),
            &op[1..0x20]
        );
        self.received.clear();
        self.out.clear();
        self.out_pos = 0;
        self.out = match id {
            0x0e => self.card_header(),
            0x0c => {
                let addr = u32::from_le_bytes(op[4..8].try_into().unwrap());
                let v = self.regs.get(&addr).copied().unwrap_or(0);
                let mut d = vec![0u8; PAGE];
                d[..4].copy_from_slice(&v.to_le_bytes());
                d
            }
            0x0b => {
                let addr = u32::from_le_bytes(op[4..8].try_into().unwrap());
                let v = u32::from_le_bytes(op[8..12].try_into().unwrap());
                self.regs.insert(addr, v);
                Vec::new()
            }
            0x10 => {
                // SendCardCommand: page size, direction, page number, command.
                let pages = op[1].max(1) as usize;
                let dir = op[2];
                let page = u32::from_le_bytes(op[4..8].try_into().unwrap()) as u64;
                if dir == 0 {
                    let mut d = vec![0u8; pages * PAGE];
                    if let Some(x) = self.xci.as_mut() {
                        x.read_at(page * PAGE as u64, &mut d);
                    }
                    d
                } else {
                    Vec::new()
                }
            }
            0x0a | 0x0f => {
                self.secure = true;
                Vec::new()
            }
            _ => Vec::new(),
        };
        self.op = Some(op);
    }

    /// Block reads during an operation: the operation's output, then zeros.
    pub fn read_pages(&mut self, len: usize) -> Vec<u8> {
        let mut d = vec![0u8; len];
        let end = (self.out_pos + len).min(self.out.len());
        if self.out_pos < end {
            d[..end - self.out_pos].copy_from_slice(&self.out[self.out_pos..end]);
        }
        self.out_pos += len;
        if self.op.is_none() {
            crate::info!("GC ASIC: read of {:#x} bytes outside an operation", len);
        }
        d
    }

    /// Block writes during an operation.
    pub fn write_pages(&mut self, buf: &[u8]) {
        match self.op.map(|o| o[0]) {
            Some(0x01) => self.firmware.extend_from_slice(buf),
            Some(_) => self.received.extend_from_slice(buf),
            None => crate::info!("GC ASIC: write of {:#x} bytes outside an operation", buf.len()),
        }
    }

    /// The ASIC state FS reads in bits 3:2 of the card status (CMD13):
    /// 1 = bootrom, waiting for its firmware; 2 = firmware running.
    pub fn status_bits(&self) -> u32 {
        (if self.firmware_running { 2 } else { 1 }) << 2
    }

    /// CMD61: the operation is over.
    pub fn finish_operation(&mut self) {
        if self.op.is_some_and(|o| o[0] == 0x01) && !self.firmware.is_empty() {
            self.firmware_running = true;
        }
        if let Some(op) = self.op.take() {
            crate::info!(
                "GC ASIC: finished {} (sent {:#x} of {:#x} bytes, received {:#x})",
                op_name(op[0]),
                self.out_pos.min(self.out.len()),
                self.out.len(),
                if op[0] == 0x01 { self.firmware.len() } else { self.received.len() }
            );
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn header_and_pages_from_image() {
        let mut img = vec![0u8; 0x1000];
        img[0x100..0x104].copy_from_slice(b"HEAD");
        img[0x600] = 0x5a;
        let mut gc = GcAsic::new(Some(Storage::Memory(img)));
        let mut op = [0u8; OP_SIZE];
        op[0] = 0x0e;
        gc.write_operation(&op);
        let h = gc.read_pages(PAGE);
        assert_eq!(&h[0x100..0x104], b"HEAD");
        gc.finish_operation();

        op[0] = 0x10;
        op[1] = 1;
        op[4..8].copy_from_slice(&3u32.to_le_bytes());
        gc.write_operation(&op);
        assert_eq!(gc.read_pages(PAGE)[0], 0x5a);
        gc.finish_operation();
    }
}
