//! Standard Linux i2c-dev transport; no AX SDK linkage.
use rescuer_core::qmi8658::RegisterBus;
use std::{
    fs::{File, OpenOptions},
    io,
    os::fd::AsRawFd,
    path::Path,
};

#[repr(C)]
struct Message {
    address: u16,
    flags: u16,
    length: u16,
    buffer: *mut u8,
}
#[repr(C)]
struct Transfer {
    messages: *mut Message,
    count: u32,
}

pub struct I2cDevice {
    file: File,
    address: u16,
}
impl I2cDevice {
    pub fn open(path: &Path, address: u16) -> io::Result<Self> {
        if !(0x08..=0x77).contains(&address) {
            return Err(io::Error::new(
                io::ErrorKind::InvalidInput,
                "invalid 7-bit I2C address",
            ));
        }
        let file = OpenOptions::new().read(true).write(true).open(path)?;
        let fd = file.as_raw_fd();
        // Advisory bus ownership for cooperating probes. I2C_SLAVE refuses kernel-owned addresses.
        if unsafe { libc::flock(fd, libc::LOCK_EX | libc::LOCK_NB) } < 0 {
            return Err(io::Error::last_os_error());
        }
        if unsafe { libc::ioctl(fd, 0x0703, libc::c_ulong::from(address)) } < 0 {
            return Err(io::Error::last_os_error());
        }
        let mut funcs: libc::c_ulong = 0;
        if unsafe { libc::ioctl(fd, 0x0705, &mut funcs) } < 0 {
            return Err(io::Error::last_os_error());
        }
        if funcs & 1 == 0 {
            return Err(io::Error::other("adapter lacks I2C_RDWR support"));
        }
        Ok(Self { file, address })
    }
    fn transfer(&self, messages: &mut [Message]) -> io::Result<()> {
        let mut x = Transfer {
            messages: messages.as_mut_ptr(),
            count: messages.len() as u32,
        };
        // All buffers and C-layout structures stay alive for this synchronous ioctl.
        let result = unsafe { libc::ioctl(self.file.as_raw_fd(), 0x0707, &mut x) };
        if result < 0 {
            return Err(io::Error::last_os_error());
        }
        if result as usize != messages.len() {
            return Err(io::Error::other("incomplete I2C transfer"));
        }
        Ok(())
    }
}
impl RegisterBus for I2cDevice {
    fn read(&mut self, register: u8, bytes: &mut [u8]) -> io::Result<()> {
        if bytes.is_empty() || bytes.len() > u16::MAX as usize {
            return Err(io::Error::new(
                io::ErrorKind::InvalidInput,
                "invalid I2C read length",
            ));
        }
        let mut r = register;
        self.transfer(&mut [
            Message {
                address: self.address,
                flags: 0,
                length: 1,
                buffer: &mut r,
            },
            Message {
                address: self.address,
                flags: 1,
                length: bytes.len() as u16,
                buffer: bytes.as_mut_ptr(),
            },
        ])
    }
    fn write(&mut self, register: u8, value: u8) -> io::Result<()> {
        let mut bytes = [register, value];
        self.transfer(&mut [Message {
            address: self.address,
            flags: 0,
            length: 2,
            buffer: bytes.as_mut_ptr(),
        }])
    }
}
