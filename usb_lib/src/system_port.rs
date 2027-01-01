//! A serial port of the operating system, such as `/dev/cu.usbmodem1103`.
//!
//! macOS binds its own driver to every USB serial interface and nusb cannot
//! detach it there. The bytes then have to go through the port of that driver.

use std::io;

/// Lists the USB serial ports of the operating system.
pub fn list() -> Vec<String> {
    let Ok(dir) = std::fs::read_dir("/dev") else {
        return Vec::new();
    };
    let mut ports: Vec<String> = dir
        .flatten()
        .filter_map(|entry| entry.file_name().into_string().ok())
        .filter(|name| {
            ["cu.usbmodem", "cu.usbserial", "cu.wchusbserial", "ttyACM", "ttyUSB"]
                .iter()
                .any(|prefix| name.starts_with(prefix))
        })
        .map(|name| format!("/dev/{name}"))
        .collect();
    ports.sort();
    ports
}

/// Picks the port that belongs to a USB device.
///
/// macOS builds the name from the serial number, or from the location ID
/// without its trailing zeros. If neither fits, a single port is unambiguous.
pub fn matching(ports: &[String], serial: Option<&str>, location: Option<u32>) -> Option<String> {
    if let Some(serial) = serial.filter(|s| !s.is_empty())
        && let Some(port) = ports.iter().find(|p| p.contains(serial))
    {
        return Some(port.clone());
    }
    if let Some(location) = location {
        let hex = format!("{location:x}");
        let hex = hex.trim_end_matches('0');
        if !hex.is_empty()
            && let Some(port) = ports.iter().find(|p| {
                p.rsplit("usbmodem").next().is_some_and(|tail| tail.starts_with(hex))
                    || p.ends_with(&format!("usbserial-{hex}"))
            })
        {
            return Some(port.clone());
        }
    }
    match ports {
        [only] => Some(only.clone()),
        _ => None,
    }
}

#[cfg(unix)]
pub use unix::SystemPort;

#[cfg(unix)]
mod unix {
    use super::io;
    use std::fs::File;
    use std::io::{Read, Write};
    use std::os::fd::AsRawFd;
    use std::os::unix::fs::OpenOptionsExt;
    use std::sync::Arc;
    use std::sync::atomic::{AtomicBool, Ordering};
    use tokio::sync::mpsc;

    pub struct SystemPort {
        file: File,
        rx: mpsc::UnboundedReceiver<io::Result<Vec<u8>>>,
        stop: Arc<AtomicBool>,
    }

    impl SystemPort {
        /// Opens the port with 115200 8N1 and starts its reader thread.
        pub fn open(path: &str) -> io::Result<Self> {
            let file = std::fs::OpenOptions::new()
                .read(true)
                .write(true)
                .custom_flags(libc::O_NOCTTY | libc::O_NONBLOCK)
                .open(path)?;
            configure(&file)?;

            let stop = Arc::new(AtomicBool::new(false));
            let (tx, rx) = mpsc::unbounded_channel();
            let reader = file.try_clone()?;
            let stop_reader = stop.clone();
            std::thread::Builder::new()
                .name("serial-reader".into())
                .spawn(move || read_loop(reader, &stop_reader, &tx))?;
            Ok(Self { file, rx, stop })
        }

        pub async fn read(&mut self) -> io::Result<Vec<u8>> {
            self.rx.recv().await.unwrap_or_else(|| Err(io::ErrorKind::BrokenPipe.into()))
        }

        pub fn write(&mut self, mut data: &[u8]) -> io::Result<()> {
            let mut waits = 0;
            while !data.is_empty() {
                match self.file.write(data) {
                    Ok(n) => data = &data[n..],
                    Err(e) if e.kind() == io::ErrorKind::Interrupted => {}
                    Err(e) if e.kind() == io::ErrorKind::WouldBlock && waits < 10 => {
                        waits += 1;
                        wait_for(&self.file, libc::POLLOUT, 50)?;
                    }
                    Err(e) => return Err(e),
                }
            }
            Ok(())
        }
    }

    impl Drop for SystemPort {
        fn drop(&mut self) {
            self.stop.store(true, Ordering::Relaxed);
        }
    }

    fn check(result: libc::c_int) -> io::Result<libc::c_int> {
        if result < 0 { Err(io::Error::last_os_error()) } else { Ok(result) }
    }

    fn configure(file: &File) -> io::Result<()> {
        let fd = file.as_raw_fd();
        // SAFETY: fd is open for the whole function and termios is plain data
        // that tcgetattr fills in before it is used.
        unsafe {
            let mut tio: libc::termios = std::mem::zeroed();
            check(libc::tcgetattr(fd, &mut tio))?;
            libc::cfmakeraw(&mut tio);
            tio.c_cflag |= libc::CLOCAL | libc::CREAD;
            tio.c_cflag &= !(libc::CSTOPB | libc::PARENB | libc::CRTSCTS);
            check(libc::cfsetspeed(&mut tio, libc::B115200))?;
            check(libc::tcsetattr(fd, libc::TCSANOW, &tio))?;
            // Nobody else may open the port while the dashboard owns it.
            check(libc::ioctl(fd, libc::TIOCEXCL as _))?;
            check(libc::tcflush(fd, libc::TCIOFLUSH))?;
        }
        Ok(())
    }

    fn wait_for(file: &File, events: libc::c_short, timeout_ms: i32) -> io::Result<libc::c_short> {
        let mut poll = libc::pollfd { fd: file.as_raw_fd(), events, revents: 0 };
        // SAFETY: exactly one valid pollfd is passed.
        match check(unsafe { libc::poll(&mut poll, 1, timeout_ms) }) {
            Err(e) if e.kind() == io::ErrorKind::Interrupted => Ok(0),
            Err(e) => Err(e),
            Ok(_) => Ok(poll.revents),
        }
    }

    fn read_loop(
        mut file: File,
        stop: &AtomicBool,
        tx: &mpsc::UnboundedSender<io::Result<Vec<u8>>>,
    ) {
        let mut buf = [0u8; 512];
        while !stop.load(Ordering::Relaxed) {
            let result = wait_for(&file, libc::POLLIN, 50).and_then(|ready| {
                if ready == 0 {
                    return Ok(None);
                }
                match file.read(&mut buf) {
                    Ok(0) => Err(io::Error::new(io::ErrorKind::BrokenPipe, "device disconnected")),
                    Ok(n) => Ok(Some(buf[..n].to_vec())),
                    Err(e) if e.kind() == io::ErrorKind::WouldBlock => Ok(None),
                    Err(e) => Err(e),
                }
            });
            match result {
                Ok(None) => {}
                Ok(Some(data)) => {
                    if tx.send(Ok(data)).is_err() {
                        return;
                    }
                }
                Err(e) => {
                    let _ = tx.send(Err(e));
                    return;
                }
            }
        }
    }
}

#[cfg(not(unix))]
pub struct SystemPort;

#[cfg(not(unix))]
impl SystemPort {
    pub fn open(_path: &str) -> io::Result<Self> {
        Err(io::ErrorKind::Unsupported.into())
    }
    pub async fn read(&mut self) -> io::Result<Vec<u8>> {
        Err(io::ErrorKind::Unsupported.into())
    }
    pub fn write(&mut self, _data: &[u8]) -> io::Result<()> {
        Err(io::ErrorKind::Unsupported.into())
    }
}

#[cfg(test)]
mod tests {
    use super::matching;

    #[test]
    fn finds_the_port_of_a_device() {
        let ports: Vec<String> = ["/dev/cu.usbmodem1103", "/dev/cu.usbserial-A50285BI"]
            .map(String::from)
            .to_vec();
        assert_eq!(matching(&ports, Some("A50285BI"), None).unwrap(), ports[1]);
        assert_eq!(matching(&ports, Some("0669FF"), Some(0x0110_0000)).unwrap(), ports[0]);
        assert_eq!(matching(&ports, None, None), None);
        assert_eq!(matching(&ports[..1], None, None).unwrap(), ports[0]);
    }
}
