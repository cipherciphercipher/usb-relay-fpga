//! Byte links to the FPGA.
//!
//! - `tcp:HOST:PORT` the simulation bridge (sim/app_bridge.py), one port per lane
//! - `COM5` or `COM5@2000000` a serial port (the CH343), Windows only
//!
//! `recv` waits at most about 20 ms and returns 0 when nothing arrived.
//!
//! Serial rate.  The FPGA's port is at 115200 after reset, which carries about 500
//! mouse reports a second (docs/APPS.md).  So a serial link opens at 115200, sends
//! MAKCU's baud-change frame and carries on at the rate asked for, 4 Mbaud unless the
//! spec names another.  When the link is dropped it sends the frame for 115200 again, so
//! software that expects a freshly reset port still finds one.  `COM5@115200` sends no
//! frame at all.
//!
//! If the program before this one ended without putting the rate back, the FPGA is
//! still at the fast rate.  It then hears the 115200 frame as line breaks and drops it,
//! and the two sides meet at the fast rate anyway.  That holds for rates of 1.2 Mbaud
//! and up; below that, parts of the frame can reach the command decoder as stray bytes.

use std::io::{self, Read, Write};
use std::time::Duration;

pub trait Link: Send {
    fn send(&mut self, b: &[u8]) -> io::Result<()>;
    /// Bytes received, or 0 after a short wait with nothing to read.
    fn recv(&mut self, buf: &mut [u8]) -> io::Result<usize>;
    fn describe(&self) -> String;
}

/// The FPGA's serial rate after reset.
pub const BAUD_START: u32 = 115_200;
/// The rate a serial link moves to unless the spec names one.
pub const BAUD_FAST: u32 = 4_000_000;
/// What both ends can do: rtl/uart_link.v divides 60 MHz down to about 916 bit/s, the
/// CH343 goes up to 6 Mbit/s.
pub const BAUD_RANGE: std::ops::RangeInclusive<u32> = 1_200..=6_000_000;

/// MAKCU's baud-change frame: `DE AD 05 00 A5`, then the new rate, little endian.  The
/// FPGA takes it out of the stream and uses the new rate from the next byte on.
pub fn baud_frame(rate: u32) -> [u8; 9] {
    let r = rate.to_le_bytes();
    [0xDE, 0xAD, 0x05, 0x00, 0xA5, r[0], r[1], r[2], r[3]]
}

#[derive(Debug, PartialEq)]
pub enum Spec {
    Tcp(String),
    Serial { port: String, baud: u32 },
}

pub fn parse(spec: &str) -> io::Result<Spec> {
    if let Some(addr) = spec.strip_prefix("tcp:") {
        return Ok(Spec::Tcp(addr.to_string()));
    }
    let bad = |m: String| io::Error::new(io::ErrorKind::InvalidInput, m);
    let (port, baud) = match spec.split_once('@') {
        Some((p, b)) => (p, b.parse().map_err(|_| bad(format!("bad baud rate: {b}")))?),
        None => (spec, BAUD_FAST),
    };
    if !BAUD_RANGE.contains(&baud) {
        return Err(bad(format!("baud rate {baud} is outside {} to {}", BAUD_RANGE.start(), BAUD_RANGE.end())));
    }
    Ok(Spec::Serial { port: port.to_string(), baud })
}

pub fn open(spec: &str) -> io::Result<Box<dyn Link>> {
    match parse(spec)? {
        Spec::Tcp(addr) => Ok(Box::new(TcpLink::connect(&addr)?)),
        Spec::Serial { port, baud } => serial::open(&port, baud),
    }
}

pub struct TcpLink {
    s: std::net::TcpStream,
    addr: String,
}

impl TcpLink {
    pub fn connect(addr: &str) -> io::Result<Self> {
        let s = std::net::TcpStream::connect(addr)?;
        s.set_nodelay(true)?;
        s.set_read_timeout(Some(Duration::from_millis(20)))?;
        Ok(TcpLink { s, addr: addr.to_string() })
    }
}

impl Link for TcpLink {
    fn send(&mut self, b: &[u8]) -> io::Result<()> {
        self.s.write_all(b)
    }
    fn recv(&mut self, buf: &mut [u8]) -> io::Result<usize> {
        match self.s.read(buf) {
            Ok(0) => Err(io::Error::new(io::ErrorKind::ConnectionAborted, "link closed")),
            Ok(n) => Ok(n),
            Err(e) if matches!(e.kind(), io::ErrorKind::WouldBlock | io::ErrorKind::TimedOut) => Ok(0),
            Err(e) => Err(e),
        }
    }
    fn describe(&self) -> String {
        format!("tcp:{}", self.addr)
    }
}

#[cfg(windows)]
mod serial {
    //! A COM port through the Win32 API, no crates: the port is opened as a file and
    //! configured with SetCommState / SetCommTimeouts.
    use super::{baud_frame, Link, BAUD_START};
    use std::fs::File;
    use std::io::{self, Read, Write};
    use std::os::windows::io::AsRawHandle;
    use std::time::Duration;

    /// Time for the CH343 to shift a 9-byte frame out after Windows has handed it over
    /// (0.8 ms on the wire at 115200, plus the chip's own USB polling).
    const FRAME_OUT: Duration = Duration::from_millis(30);

    #[repr(C)]
    #[derive(Default)]
    struct Dcb {
        len: u32,
        baud: u32,
        flags: u32,
        _r: u16,
        xon_lim: u16,
        xoff_lim: u16,
        byte_size: u8,
        parity: u8,
        stop_bits: u8,
        xon: i8,
        xoff: i8,
        err: i8,
        eof: i8,
        evt: i8,
        _r1: u16,
    }

    #[repr(C)]
    struct Timeouts {
        read_interval: u32,
        read_mult: u32,
        read_const: u32,
        write_mult: u32,
        write_const: u32,
    }

    #[link(name = "kernel32")]
    extern "system" {
        fn GetCommState(h: *mut core::ffi::c_void, dcb: *mut Dcb) -> i32;
        fn SetCommState(h: *mut core::ffi::c_void, dcb: *const Dcb) -> i32;
        fn SetCommTimeouts(h: *mut core::ffi::c_void, t: *const Timeouts) -> i32;
    }

    pub struct SerialLink {
        f: File,
        name: String,
        baud: u32,
        /// The FPGA was moved off BAUD_START and gets the frame for it again on drop.
        put_back: bool,
    }

    pub fn open(port: &str, baud: u32) -> io::Result<Box<dyn Link>> {
        let path = if port.starts_with(r"\\.\") { port.to_string() } else { format!(r"\\.\{port}") };
        let f = std::fs::OpenOptions::new().read(true).write(true).open(&path)?;
        let mut s = SerialLink { f, name: port.to_string(), baud: BAUD_START, put_back: false };
        s.set_baud(BAUD_START)?;
        if baud != BAUD_START {
            s.put_back = true;
            s.send_frame(baud)?;
            s.set_baud(baud)?;
        }
        let t = Timeouts {
            read_interval: u32::MAX,
            read_mult: u32::MAX,
            read_const: 20, // return as soon as bytes are there, else after 20 ms
            write_mult: 0,
            write_const: 2000,
        };
        if unsafe { SetCommTimeouts(s.f.as_raw_handle() as _, &t) } == 0 {
            return Err(io::Error::last_os_error());
        }
        Ok(Box::new(s))
    }

    impl SerialLink {
        pub fn set_baud(&mut self, baud: u32) -> io::Result<()> {
            let h = self.f.as_raw_handle() as _;
            let mut d = Dcb { len: std::mem::size_of::<Dcb>() as u32, ..Default::default() };
            if unsafe { GetCommState(h, &mut d) } == 0 {
                return Err(io::Error::last_os_error());
            }
            d.baud = baud;
            // fBinary, DTR on, RTS on, no flow control
            d.flags = 1 | (1 << 4) | (1 << 12);
            d.byte_size = 8;
            d.parity = 0;
            d.stop_bits = 0;
            if unsafe { SetCommState(h, &d) } == 0 {
                return Err(io::Error::last_os_error());
            }
            self.baud = baud;
            Ok(())
        }

        /// Ask the FPGA for a new rate, at the rate the port has now, and wait until
        /// the frame has left the CH343.  The port's own rate is not changed.
        fn send_frame(&mut self, rate: u32) -> io::Result<()> {
            self.f.write_all(&baud_frame(rate))?;
            self.f.sync_all()?;
            std::thread::sleep(FRAME_OUT);
            Ok(())
        }
    }

    impl Drop for SerialLink {
        fn drop(&mut self) {
            if self.put_back {
                let _ = self.send_frame(BAUD_START);
            }
        }
    }

    impl Link for SerialLink {
        fn send(&mut self, b: &[u8]) -> io::Result<()> {
            self.f.write_all(b)
        }
        fn recv(&mut self, buf: &mut [u8]) -> io::Result<usize> {
            self.f.read(buf)
        }
        fn describe(&self) -> String {
            format!("{}@{}", self.name, self.baud)
        }
    }
}

#[cfg(not(windows))]
mod serial {
    use super::Link;
    use std::io;
    pub fn open(_port: &str, _baud: u32) -> io::Result<Box<dyn Link>> {
        Err(io::Error::new(io::ErrorKind::Unsupported, "serial ports are only built for Windows; use tcp:"))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn baud_frame_is_makcus() {
        // the 4 Mbaud frame as rtl/uart_link.v and docs/CH343-LINK.md give it
        assert_eq!(baud_frame(4_000_000), [0xDE, 0xAD, 0x05, 0x00, 0xA5, 0x00, 0x09, 0x3D, 0x00]);
        assert_eq!(baud_frame(BAUD_START)[5..], [0x00, 0xC2, 0x01, 0x00]);
    }

    #[test]
    fn specs() {
        assert_eq!(parse("tcp:127.0.0.1:7650").unwrap(), Spec::Tcp("127.0.0.1:7650".into()));
        assert_eq!(parse("COM5").unwrap(), Spec::Serial { port: "COM5".into(), baud: BAUD_FAST });
        assert_eq!(parse("COM5@115200").unwrap(), Spec::Serial { port: "COM5".into(), baud: BAUD_START });
        assert_eq!(parse(r"\\.\COM12@2000000").unwrap(), Spec::Serial { port: r"\\.\COM12".into(), baud: 2_000_000 });
        for bad in ["COM5@", "COM5@fast", "COM5@0", "COM5@900", "COM5@7500000"] {
            assert!(parse(bad).is_err(), "{bad}");
        }
    }
}
