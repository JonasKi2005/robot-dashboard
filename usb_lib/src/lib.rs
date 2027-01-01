//! USB link to the arm controller, built on nusb.
//!
//! * [`UsbManager`] finds devices and opens one of them.
//! * [`link::Link`] runs the open device on a background thread for the GUI.
//! * [`protocol`] holds the frames, [`sim`] an arm made of software.

pub mod link;
pub mod protocol;
pub mod sim;
pub mod system_port;
mod transport;

use std::fmt;

use system_port::SystemPort;
pub use transport::SerialKind;
use transport::UsbSerial;

#[derive(Clone)]
pub struct UsbDevice {
    info: nusb::DeviceInfo,
}

impl UsbDevice {
    pub fn id(&self) -> nusb::DeviceId {
        self.info.id()
    }

    /// How to talk to the serial port of this device, `None` if it has none.
    pub fn serial_kind(&self) -> Option<SerialKind> {
        SerialKind::of(&self.info)
    }

    pub fn name(&self) -> String {
        let product = self.info.product_string().unwrap_or("USB device").trim();
        format!(
            "{product} ({:04x}:{:04x})",
            self.info.vendor_id(),
            self.info.product_id()
        )
    }

    /// The port the operating system made for this device.
    fn system_port(&self) -> Option<String> {
        #[cfg(target_os = "macos")]
        let location = Some(self.info.location_id());
        #[cfg(not(target_os = "macos"))]
        let location = None;
        system_port::matching(&system_port::list(), self.info.serial_number(), location)
    }
}

enum Stream {
    Usb(UsbSerial),
    System(SystemPort),
}

pub struct Open {
    stream: Stream,
    description: String,
}
pub struct Closed;

pub struct UsbManager<State> {
    devices: Vec<UsbDevice>,
    state: State,
}

#[derive(Debug)]
pub enum UsbError {
    DeviceNotFound,
    /// The device has no serial interface this crate knows.
    NoSerialInterface,
    /// The driver of the operating system holds the interface, and no matching
    /// serial port was found to go through instead.
    HeldByDriver(nusb::Error),
    Usb(nusb::Error),
    Endpoint(String),
    IoError(std::io::Error),
}

impl fmt::Display for UsbError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            UsbError::DeviceNotFound => write!(f, "device not found, was it unplugged?"),
            UsbError::NoSerialInterface => write!(f, "device has no serial interface"),
            UsbError::HeldByDriver(e) => write!(
                f,
                "the system driver holds the interface ({e}) and its serial port was not found"
            ),
            UsbError::Usb(e) => write!(f, "USB error: {e}"),
            UsbError::Endpoint(e) => write!(f, "USB endpoint: {e}"),
            UsbError::IoError(e) => write!(f, "{e}"),
        }
    }
}

impl std::error::Error for UsbError {}

impl From<nusb::Error> for UsbError {
    fn from(e: nusb::Error) -> Self {
        UsbError::Usb(e)
    }
}

impl From<std::io::Error> for UsbError {
    fn from(value: std::io::Error) -> Self {
        UsbError::IoError(value)
    }
}

impl Default for UsbManager<Closed> {
    fn default() -> Self {
        Self::new()
    }
}

impl UsbManager<Closed> {
    pub fn new() -> Self {
        Self { devices: Vec::new(), state: Closed }
    }

    /// Opens the serial port of a device from [`UsbManager::devices`].
    ///
    /// nusb gets the first try. If a driver of the operating system holds the
    /// interface (the normal case on macOS), the port of that driver is used.
    pub async fn open(self, index: usize) -> Result<UsbManager<Open>, UsbError> {
        let device = self.devices.get(index).ok_or(UsbError::DeviceNotFound)?.clone();
        let kind = device.serial_kind().ok_or(UsbError::NoSerialInterface)?;

        let state = match UsbSerial::open(&device.info, kind).await {
            Ok(serial) => Open {
                stream: Stream::Usb(serial),
                description: format!("{} via nusb", device.name()),
            },
            Err(UsbError::Usb(e))
                if matches!(
                    e.kind(),
                    nusb::ErrorKind::Busy
                        | nusb::ErrorKind::PermissionDenied
                        | nusb::ErrorKind::Unsupported
                ) =>
            {
                let Some(path) = device.system_port() else {
                    return Err(UsbError::HeldByDriver(e));
                };
                Open {
                    stream: Stream::System(SystemPort::open(&path)?),
                    description: format!("{} via {path} (system driver)", device.name()),
                }
            }
            Err(e) => return Err(e),
        };
        Ok(UsbManager { devices: self.devices, state })
    }

    /// Opens a serial port by its path, for example the pty of `fake_arm.py`.
    pub fn open_port(self, path: &str) -> Result<UsbManager<Open>, UsbError> {
        let state = Open {
            stream: Stream::System(SystemPort::open(path)?),
            description: path.to_owned(),
        };
        Ok(UsbManager { devices: self.devices, state })
    }
}

impl UsbManager<Open> {
    pub fn close(self) -> UsbManager<Closed> {
        UsbManager { devices: self.devices, state: Closed }
    }

    /// Which device is open, and which way the bytes take.
    pub fn description(&self) -> &str {
        &self.state.description
    }

    pub async fn send(&mut self, data: &[u8]) -> Result<(), UsbError> {
        match &mut self.state.stream {
            Stream::Usb(serial) => serial.write(data).await?,
            Stream::System(port) => port.write(data)?,
        }
        Ok(())
    }

    /// Waits for bytes and returns them. Dropping the future loses nothing.
    pub async fn read(&mut self) -> Result<Vec<u8>, UsbError> {
        Ok(match &mut self.state.stream {
            Stream::Usb(serial) => serial.read().await?,
            Stream::System(port) => port.read().await?,
        })
    }
}

impl<State> UsbManager<State> {
    /// Searches again. Only devices with a serial port are kept.
    pub async fn refresh(&mut self) -> Result<(), UsbError> {
        self.devices = nusb::list_devices()
            .await?
            .map(|info| UsbDevice { info })
            .filter(|device| device.serial_kind().is_some())
            .collect();
        Ok(())
    }

    pub fn devices(&self) -> &[UsbDevice] {
        &self.devices
    }
}
