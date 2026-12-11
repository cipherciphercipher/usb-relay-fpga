//! Mouse report fields, taken out of the raw report bytes by bit position.  The FPGA
//! parses the HID report descriptor and sends the positions in a LAYOUT frame.

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Field {
    pub off: u16,  // bit offset from the start of the report
    pub width: u8, // bits, 0 = field absent
}

impl Field {
    pub fn get(&self, b: &[u8], signed: bool) -> i32 {
        if self.width == 0 || self.width > 32 {
            return 0;
        }
        let mut v: u64 = 0;
        for i in 0..self.width as usize {
            let bit = self.off as usize + i;
            if let Some(byte) = b.get(bit / 8) {
                v |= (((byte >> (bit % 8)) & 1) as u64) << i;
            }
        }
        if signed && self.width < 64 && (v >> (self.width - 1)) & 1 == 1 {
            v |= !0u64 << self.width;
        }
        v as i64 as i32
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Layout {
    pub buttons: Field,
    pub x: Field,
    pub y: Field,
    pub wheel: Field,
    /// The mouse's Report ID, the first byte of each of its reports; 0 = its reports
    /// have no ID byte.  Other reports on the same endpoint carry another ID.
    pub id: u8,
}

impl Default for Layout {
    /// 8 buttons, 16-bit X and Y, 8-bit wheel (the simulated mouse's layout).
    fn default() -> Self {
        Layout {
            buttons: Field { off: 0, width: 8 },
            x: Field { off: 8, width: 16 },
            y: Field { off: 24, width: 16 },
            wheel: Field { off: 40, width: 8 },
            id: 0,
        }
    }
}

impl Layout {
    /// The boot mouse report: buttons, X, Y, wheel, 8 bits each.  The FPGA works with
    /// this, and sends no LAYOUT frame, while it has no layout of the mouse's own.
    pub const BOOT: Layout = Layout {
        buttons: Field { off: 0, width: 8 },
        x: Field { off: 8, width: 8 },
        y: Field { off: 16, width: 8 },
        wheel: Field { off: 24, width: 8 },
        id: 0,
    };
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Mouse {
    pub buttons: u8,
    pub dx: i32,
    pub dy: i32,
    pub wheel: i32,
}

impl Layout {
    pub fn decode(&self, b: &[u8]) -> Mouse {
        Mouse {
            buttons: self.buttons.get(b, false) as u8,
            dx: self.x.get(b, true),
            dy: self.y.get(b, true),
            wheel: self.wheel.get(b, true),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn default_layout() {
        // buttons 5, dx -2, dy 300, wheel -1
        let b = [5u8, 0xFE, 0xFF, 0x2C, 0x01, 0xFF];
        assert_eq!(Layout::default().decode(&b), Mouse { buttons: 5, dx: -2, dy: 300, wheel: -1 });
    }

    #[test]
    fn boot_layout() {
        // left button, dx 5, dy -5, wheel 0
        assert_eq!(Layout::BOOT.decode(&[1, 0x05, 0xFB, 0]), Mouse { buttons: 1, dx: 5, dy: -5, wheel: 0 });
    }

    #[test]
    fn unaligned_12_bit_fields() {
        // X = -5 in bits 8..20, Y = 7 in bits 20..32
        let x = (-5i32 as u32) & 0xFFF;
        let y = 7u32;
        let v = (x << 8) | (y << 20);
        let b = v.to_le_bytes();
        let l = Layout {
            buttons: Field { off: 0, width: 3 },
            x: Field { off: 8, width: 12 },
            y: Field { off: 20, width: 12 },
            wheel: Field { off: 0, width: 0 },
            id: 0,
        };
        let m = l.decode(&b);
        assert_eq!((m.dx, m.dy, m.wheel), (-5, 7, 0));
    }

    #[test]
    fn packed_12_bit_pair_negative_y() {
        // the layout the FPGA sends for 12-bit X and Y packed into three bytes:
        // 8 buttons, X in bits 8..20, Y in bits 20..32, an 8-bit wheel behind them
        let l = Layout {
            buttons: Field { off: 0, width: 8 },
            x: Field { off: 8, width: 12 },
            y: Field { off: 20, width: 12 },
            wheel: Field { off: 32, width: 8 },
            id: 0,
        };
        for (x, y) in [(7i32, -5i32), (-1, -2048), (2047, -1), (-2048, 2047), (0, 0)] {
            let v = (((x as u32) & 0xFFF) << 8) | (((y as u32) & 0xFFF) << 20) | 0x81;
            let mut b = v.to_le_bytes().to_vec();
            b.push(0xFE);
            assert_eq!(l.decode(&b), Mouse { buttons: 0x81, dx: x, dy: y, wheel: -2 });
        }
    }
}
