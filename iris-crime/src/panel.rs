//! kernel-hive: the Silicon Graphics 1600SW flat panel on the O2's flat panel
//! adapter, as the guest finds it: three I2C parts on GBE's second I2C port
//! (`I2CFP`). The picture itself needs nothing here, because GBE scans out
//! whatever timing the guest programs; IRIX only offers `1600x1024_60p` once
//! it has found a panel.
//!
//! What IRIX 6.5.30's kernel does (`i2cfp_*` in `/unix`):
//! - `i2cfp_PanelID` reads the 8-bit port at 0x70. Bits 7:5 name the adapter:
//!   2 or 3 the Presenter, 4 the dual channel board, 5 the 1600SW's.
//!   `i2cfp_PanelOn` sets bit 2 (panel power) and reads it back.
//! - `i2cfp_DMI2_KernelEDID` reads 128 bytes of EDID from the EEPROM at 0xa0.
//! - `i2cfp_DMI2_BkltFuncs` drives the backlight's potentiometers at 0x50, and
//!   `i2cfp_DMI2_SensorFuncs` a sensor at 0x30.
//!
//! The register is inverted: a 1 pulls the line low. Bit 0 is SDA, bit 1 SCL.

/// Set to `1600sw` to connect the panel. Unset leaves the port empty.
pub const ENV: &str = "IRIS_O2_PANEL";

const PORT: u8 = 0x70 >> 1;
const EEPROM: u8 = 0xa0 >> 1;
const BACKLIGHT: u8 = 0x50 >> 1;
const SENSOR: u8 = 0x30 >> 1;
/// The 1600SW adapter's id in the port's bits 7:5.
const ADAPTER_ID: u8 = 5 << 5;

#[derive(Clone, Copy, PartialEq, Eq)]
enum Phase {
    Idle,
    /// The master sends a byte; the first after a start is the address.
    Rx { address: bool },
    AckOut { then_send: bool },
    Tx,
    AckIn,
}

/// The panel's I2C parts and the state of the wire.
pub struct Panel {
    edid: [u8; 128],
    port: u8,
    backlight: [u8; 2],
    phase: Phase,
    device: u8,
    /// Bytes the master has sent since the address.
    sent: usize,
    offset: u8,
    shift: u8,
    bits: u8,
    /// The lines as they stood: SCL, and SDA as the wire carries it.
    scl: bool,
    wire: bool,
    /// Our side of SDA: false pulls it low.
    out: bool,
    nak: bool,
}

impl Panel {
    /// The panel [`ENV`] asks for.
    pub fn from_env() -> Option<Self> {
        match std::env::var(ENV).ok()?.as_str() {
            "" => None,
            "1600sw" => Some(Self::new()),
            other => panic!("{ENV}={other:?}: the only panel is 1600sw"),
        }
    }

    pub fn new() -> Self {
        Self {
            edid: edid_1600sw(),
            port: 0x1f,
            backlight: [0; 2],
            phase: Phase::Idle,
            device: 0,
            sent: 0,
            offset: 0,
            shift: 0,
            bits: 0,
            scl: true,
            wire: true,
            out: true,
            nak: false,
        }
    }

    /// The register as the guest reads it back, given what it last wrote.
    pub fn read(&self, reg: u32) -> u32 {
        (reg & 2) | (reg & 1 != 0 || !self.out) as u32
    }

    /// The guest wrote the register.
    pub fn write(&mut self, reg: u32) {
        let (scl, master) = (reg & 2 == 0, reg & 1 == 0);
        match (self.scl, scl) {
            (true, true) => {
                let wire = master && self.out;
                match (self.wire, wire) {
                    (true, false) => {
                        self.phase = Phase::Rx { address: true };
                        (self.bits, self.shift, self.out) = (0, 0, true);
                    }
                    (false, true) => self.release(),
                    _ => {}
                }
            }
            (false, true) => self.rising(master && self.out),
            (true, false) => self.falling(),
            (false, false) => {}
        }
        self.scl = scl;
        self.wire = master && self.out;
    }

    fn release(&mut self) {
        (self.phase, self.out) = (Phase::Idle, true);
    }

    fn rising(&mut self, sda: bool) {
        match self.phase {
            Phase::Rx { .. } => {
                self.shift = self.shift << 1 | sda as u8;
                self.bits += 1;
            }
            Phase::Tx => self.bits += 1,
            Phase::AckIn => self.nak = sda,
            Phase::Idle | Phase::AckOut { .. } => {}
        }
    }

    fn falling(&mut self) {
        match self.phase {
            Phase::Rx { address } if self.bits == 8 => {
                let byte = self.shift;
                let ack = if address { self.select(byte) } else { self.take(byte) };
                if ack {
                    self.phase = Phase::AckOut { then_send: address && byte & 1 != 0 };
                    self.out = false;
                } else {
                    self.release();
                }
            }
            Phase::AckOut { then_send: true } => self.send(),
            Phase::AckOut { then_send: false } => {
                self.phase = Phase::Rx { address: false };
                (self.bits, self.shift, self.out) = (0, 0, true);
            }
            Phase::Tx if self.bits < 8 => self.out = self.shift >> (7 - self.bits) & 1 != 0,
            Phase::Tx => (self.phase, self.out) = (Phase::AckIn, true),
            Phase::AckIn if self.nak => self.release(),
            Phase::AckIn => self.send(),
            Phase::Rx { .. } | Phase::Idle => {}
        }
    }

    fn select(&mut self, address: u8) -> bool {
        self.device = address >> 1;
        self.sent = 0;
        matches!(self.device, PORT | EEPROM | BACKLIGHT | SENSOR)
    }

    fn take(&mut self, byte: u8) -> bool {
        match self.device {
            PORT => self.port = byte & 0x1f,
            // The EEPROM is write protected: only the offset is taken.
            EEPROM if self.sent == 0 => self.offset = byte,
            // A command byte, then the values.
            BACKLIGHT if self.sent > 0 => self.backlight[(self.sent - 1) & 1] = byte,
            _ => {}
        }
        self.sent += 1;
        true
    }

    fn send(&mut self) {
        self.shift = match self.device {
            PORT => ADAPTER_ID | self.port,
            EEPROM => {
                let b = self.edid[(self.offset & 0x7f) as usize];
                self.offset = self.offset.wrapping_add(1);
                b
            }
            BACKLIGHT => self.backlight[0],
            _ => 0,
        };
        (self.phase, self.bits, self.out) = (Phase::Tx, 0, self.shift & 0x80 != 0);
    }
}

impl Default for Panel {
    fn default() -> Self {
        Self::new()
    }
}

/// An EDID 1.1 block for the 1600SW: SGX 0x640, 369 x 236 mm, one timing of
/// 1600 x 1024 at 60 Hz. The timing is the one Linux's gbefb uses for this
/// panel; the identity is not read from a real one.
fn edid_1600sw() -> [u8; 128] {
    let mut e = [0u8; 128];
    e[..8].copy_from_slice(&[0, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0]);
    // Maker SGX, product 0x0640, serial 1, week 1 of 1998, EDID 1.1.
    e[8..20].copy_from_slice(&[0x4c, 0xf8, 0x40, 0x06, 1, 0, 0, 0, 1, 8, 1, 1]);
    // Digital input, 37 x 24 cm, gamma 2.2, RGB with the first timing preferred.
    e[20..25].copy_from_slice(&[0x80, 37, 24, 120, 0x0a]);
    // Standard timings: none.
    e[38..54].fill(1);
    let (ha, hfp, hs, hbp) = (1600u32, 30u32, 20u32, 20u32);
    let (va, vfp, vs, vbp) = (1024u32, 3u32, 3u32, 37u32);
    let (hb, vb) = (hfp + hs + hbp, vfp + vs + vbp);
    let clock = 10692u16.to_le_bytes(); // 106.92 MHz in 10 kHz
    let (wmm, hmm) = (369u32, 236u32);
    e[54..72].copy_from_slice(&[
        clock[0], clock[1],
        ha as u8, hb as u8, ((ha >> 8) << 4 | hb >> 8) as u8,
        va as u8, vb as u8, ((va >> 8) << 4 | vb >> 8) as u8,
        hfp as u8, hs as u8, (vfp << 4 | vs) as u8, 0,
        wmm as u8, hmm as u8, ((wmm >> 8) << 4 | hmm >> 8) as u8,
        0, 0, 0x18,
    ]);
    e[72..90].copy_from_slice(b"\0\0\0\xfc\0SGI 1600SW\n  ");
    e[90..108].copy_from_slice(b"\0\0\0\xff\00000001\n     ");
    e[108..126].copy_from_slice(b"\0\0\0\xfe\0Flat Panel\n  ");
    e[127] = e.iter().fold(0u8, |a, b| a.wrapping_add(*b)).wrapping_neg();
    e
}

#[cfg(test)]
mod tests {
    use super::*;

    struct Master(Panel, u32);
    impl Master {
        fn set(&mut self, scl: bool, sda: bool) {
            self.1 = (!scl as u32) << 1 | !sda as u32;
            self.0.write(self.1);
        }
        fn sda(&self) -> bool { self.0.read(self.1) & 1 == 0 }
        fn start(&mut self) { self.set(false, true); self.set(true, true); self.set(true, false); self.set(false, false); }
        fn stop(&mut self) { self.set(false, false); self.set(true, false); self.set(true, true); }
        fn put(&mut self, b: u8) -> bool {
            for i in (0..8).rev() {
                let v = b >> i & 1 != 0;
                self.set(false, v); self.set(true, v); self.set(false, v);
            }
            self.set(false, true); self.set(true, true);
            let ack = !self.sda();
            self.set(false, true);
            ack
        }
        fn get(&mut self, more: bool) -> u8 {
            let mut b = 0;
            for _ in 0..8 {
                self.set(false, true); self.set(true, true);
                b = b << 1 | self.sda() as u8;
                self.set(false, true);
            }
            self.set(false, !more); self.set(true, !more); self.set(false, !more);
            b
        }
    }

    #[test]
    fn irix_finds_the_adapter_and_reads_the_edid() {
        let mut m = Master(Panel::new(), 0);
        m.start();
        assert!(m.put(0x71));
        assert_eq!(m.get(false) >> 5, 5);
        m.stop();
        m.start();
        assert!(m.put(0x70) && m.put(0x04));
        m.stop();
        m.start();
        assert!(m.put(0x71));
        assert_eq!(m.get(false), 0xa4);
        m.stop();
        m.start();
        assert!(m.put(0xa0) && m.put(0));
        m.start();
        assert!(m.put(0xa1));
        let e: Vec<u8> = (0..128).map(|i| m.get(i != 127)).collect();
        m.stop();
        assert_eq!(e[..], edid_1600sw()[..]);
        assert_eq!(e.iter().fold(0u8, |a, b| a.wrapping_add(*b)), 0);
        // The dual channel board's port is not there, and the bus is free after.
        m.start();
        assert!(!m.put(0x7f));
        m.stop();
        assert!(m.sda());
    }
}
