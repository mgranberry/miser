//! Bounds-checked TLV cursors and streaming CRC-16/CCITT-FALSE.

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum TlvError {
    Truncated,
    InvalidTagLen,
    BufferTooSmall,
}

/// Streaming CRC-16/CCITT-FALSE (`poly = 0x1021`, `xorout = 0x0000`) branchless byte-step update.
pub const fn crc16_ccitt_false_update(mut crc: u16, bytes: &[u8]) -> u16 {
    let mut i = 0usize;
    while i < bytes.len() {
        let mut x = ((crc >> 8) as u8) ^ bytes[i];
        x ^= x >> 4;
        let x16 = x as u16;
        crc = (crc << 8) ^ (x16 << 12) ^ (x16 << 5) ^ x16;
        i += 1;
    }
    crc
}

/// Computes CRC-16/CCITT-FALSE (`poly = 0x1021`, `init = 0xFFFF`, `xorout = 0x0000`).
pub const fn crc16_ccitt_false(bytes: &[u8]) -> u16 {
    crc16_ccitt_false_update(0xFFFF, bytes)
}

pub struct TlvReader<'a> {
    buf: &'a [u8],
    pos: usize,
}

impl<'a> TlvReader<'a> {
    pub const fn new(buf: &'a [u8]) -> Self {
        Self { buf, pos: 0 }
    }

    pub const fn is_empty(&self) -> bool {
        self.pos >= self.buf.len()
    }

    pub const fn position(&self) -> usize {
        self.pos
    }

    pub fn next_tlv(&mut self) -> Result<Option<(u8, &'a [u8])>, TlvError> {
        if self.pos >= self.buf.len() {
            return Ok(None);
        }
        let Some(val_start) = self.pos.checked_add(2) else {
            return Err(TlvError::Truncated);
        };
        if val_start > self.buf.len() {
            return Err(TlvError::Truncated);
        }
        let tag = self.buf[self.pos];
        let len = self.buf[self.pos + 1] as usize;
        let Some(val_end) = val_start.checked_add(len) else {
            return Err(TlvError::Truncated);
        };
        if val_end > self.buf.len() {
            return Err(TlvError::Truncated);
        }
        let val = &self.buf[val_start..val_end];
        self.pos = val_end;
        Ok(Some((tag, val)))
    }
}

pub struct TlvWriter<'a> {
    buf: &'a mut [u8],
    pos: usize,
}

impl<'a> TlvWriter<'a> {
    pub fn new(buf: &'a mut [u8]) -> Self {
        Self { buf, pos: 0 }
    }

    pub const fn len(&self) -> usize {
        self.pos
    }

    pub const fn is_empty(&self) -> bool {
        self.pos == 0
    }

    pub fn write_tlv(&mut self, tag: u8, value: &[u8]) -> Result<(), TlvError> {
        if value.len() > u8::MAX as usize {
            return Err(TlvError::InvalidTagLen);
        }
        let need = 2 + value.len();
        let Some(end) = self.pos.checked_add(need) else {
            return Err(TlvError::BufferTooSmall);
        };
        if end > self.buf.len() {
            return Err(TlvError::BufferTooSmall);
        }
        self.buf[self.pos] = tag;
        self.buf[self.pos + 1] = value.len() as u8;
        let start = self.pos + 2;
        let mut i = 0usize;
        while i < value.len() {
            self.buf[start + i] = value[i];
            i += 1;
        }
        self.pos = end;
        Ok(())
    }
}
