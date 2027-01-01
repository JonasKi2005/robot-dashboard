//! Serial adapters spoken to directly over their USB endpoints.

use std::io;
use std::time::Duration;

use nusb::{
    DeviceInfo, Interface,
    descriptors::TransferType,
    io::{EndpointRead, EndpointWrite},
    transfer::{Bulk, ControlOut, ControlType, Direction, In, Out, Recipient},
};
use tokio::io::{AsyncBufReadExt, AsyncWriteExt};

use crate::{UsbError, protocol::BAUDRATE};

const CLASS_CDC_CONTROL: u8 = 0x02;
const CLASS_CDC_DATA: u8 = 0x0A;
const VENDOR_FTDI: u16 = 0x0403;
const TIMEOUT: Duration = Duration::from_millis(500);

/// What a USB serial adapter expects.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SerialKind {
    /// The USB standard, used by the virtual COM port of the ST-LINK.
    CdcAcm { data: u8, control: Option<u8> },
    /// FTDI chips have their own requests and put two status bytes in front of
    /// every packet.
    Ftdi,
}

impl SerialKind {
    pub(crate) fn of(info: &DeviceInfo) -> Option<Self> {
        if info.vendor_id() == VENDOR_FTDI {
            return Some(SerialKind::Ftdi);
        }
        // The interface number has to be looked up: interface 0 of an ST-LINK
        // is its debugger, not the serial port.
        let find = |class| {
            info.interfaces().find(|i| i.class() == class).map(|i| i.interface_number())
        };
        Some(SerialKind::CdcAcm {
            data: find(CLASS_CDC_DATA)?,
            control: find(CLASS_CDC_CONTROL),
        })
    }
}

pub(crate) struct UsbSerial {
    kind: SerialKind,
    packet_size: usize,
    reader: EndpointRead<Bulk>,
    writer: EndpointWrite<Bulk>,
    /// Holds the CDC control interface, so that no driver takes it meanwhile.
    _control: Option<Interface>,
}

impl UsbSerial {
    pub(crate) async fn open(info: &DeviceInfo, kind: SerialKind) -> Result<Self, UsbError> {
        let device = info.open().await?;
        let (data_number, control_number) = match kind {
            SerialKind::CdcAcm { data, control } => (data, control),
            SerialKind::Ftdi => (0, None),
        };
        // Only Linux can detach a driver; elsewhere this is a plain claim.
        let data = device.detach_and_claim_interface(data_number).await?;
        let control = match control_number {
            Some(number) => Some(device.detach_and_claim_interface(number).await?),
            None => None,
        };

        match kind {
            SerialKind::CdcAcm { .. } => {
                if let Some(control) = &control {
                    configure_cdc(control).await?;
                }
            }
            SerialKind::Ftdi => configure_ftdi(&data).await?,
        }

        let find = |direction| {
            data.descriptor()
                .into_iter()
                .flat_map(|d| d.endpoints().collect::<Vec<_>>())
                .find(|e| e.transfer_type() == TransferType::Bulk && e.direction() == direction)
                .map(|e| (e.address(), e.max_packet_size()))
                .ok_or_else(|| UsbError::Endpoint("no bulk endpoint found".into()))
        };
        let (in_address, packet_size) = find(Direction::In)?;
        let (out_address, _) = find(Direction::Out)?;

        // One packet per transfer: the FTDI status bytes stay easy to find.
        let reader = data
            .endpoint::<Bulk, In>(in_address)
            .map_err(|e| UsbError::Endpoint(e.to_string()))?
            .reader(packet_size)
            .with_num_transfers(8);
        let writer = data
            .endpoint::<Bulk, Out>(out_address)
            .map_err(|e| UsbError::Endpoint(e.to_string()))?
            .writer(packet_size);

        Ok(Self { kind, packet_size, reader, writer, _control: control })
    }

    pub(crate) async fn write(&mut self, data: &[u8]) -> io::Result<()> {
        self.writer.write_all(data).await?;
        self.writer.flush().await
    }

    pub(crate) async fn read(&mut self) -> io::Result<Vec<u8>> {
        let packet = self.reader.fill_buf().await?;
        let len = packet.len();
        let data = match self.kind {
            SerialKind::CdcAcm { .. } => packet.to_vec(),
            SerialKind::Ftdi => strip_ftdi_status(packet, self.packet_size),
        };
        self.reader.consume(len);
        Ok(data)
    }
}

fn strip_ftdi_status(data: &[u8], packet_size: usize) -> Vec<u8> {
    data.chunks(packet_size)
        .flat_map(|packet| packet.get(2..).unwrap_or_default())
        .copied()
        .collect()
}

async fn control(
    interface: &Interface,
    control_type: ControlType,
    recipient: Recipient,
    (request, value, index): (u8, u16, u16),
    data: &[u8],
) -> Result<(), UsbError> {
    let setup = ControlOut { control_type, recipient, request, value, index, data };
    interface
        .control_out(setup, TIMEOUT)
        .await
        .map_err(|e| UsbError::Endpoint(format!("control request 0x{request:02X}: {e}")))
}

async fn configure_cdc(interface: &Interface) -> Result<(), UsbError> {
    const SET_LINE_CODING: u8 = 0x20;
    const SET_CONTROL_LINE_STATE: u8 = 0x22;
    let index = u16::from(interface.interface_number());
    let [a, b, c, d] = BAUDRATE.to_le_bytes();
    let line_coding = [a, b, c, d, 0, 0, 8]; // 1 stop bit, no parity, 8 data bits
    let class = (ControlType::Class, Recipient::Interface);
    control(interface, class.0, class.1, (SET_LINE_CODING, 0, index), &line_coding).await?;
    // DTR and RTS on
    control(interface, class.0, class.1, (SET_CONTROL_LINE_STATE, 0b11, index), &[]).await
}

async fn configure_ftdi(interface: &Interface) -> Result<(), UsbError> {
    // (request, value, index); index 1 selects port A
    let requests = [
        (0x00, 0, 1),    // reset
        (0x03, 0x1A, 0), // baud rate: 3 MHz / 26 = 115385
        (0x04, 8, 1),    // 8 data bits, no parity, 1 stop bit
        (0x02, 0, 1),    // no flow control
        (0x09, 4, 1),    // send short packets after 4 ms
    ];
    for request in requests {
        control(interface, ControlType::Vendor, Recipient::Device, request, &[]).await?;
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::strip_ftdi_status;

    #[test]
    fn ftdi_status_bytes_are_removed_from_every_packet() {
        assert_eq!(strip_ftdi_status(&[1, 96, 10, 11, 1, 96, 12], 4), [10, 11, 12]);
        assert!(strip_ftdi_status(&[1, 96], 64).is_empty());
    }
}
