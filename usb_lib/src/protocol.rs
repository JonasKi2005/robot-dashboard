//! Frames of the LPUART1 link. Mirrors `Firmware/Core/Inc/gui.h`.
//!
//! All multi-byte fields are little endian. Every frame starts with a sync byte
//! and ends with a CRC-8 over all bytes before it.

use std::time::Instant;

pub const BAUDRATE: u32 = 115_200;
pub const DRV_COUNT: usize = 6;

pub const CMD_SYNC: u8 = 0xA5;
pub const CMD_LEN: usize = 6;
pub const STATUS_SYNC: u8 = 0x5A;
pub const STATUS_LEN: usize = 16;
pub const EVENT_SYNC: u8 = 0x5B;
pub const EVENT_LEN: usize = 4;
pub const TELEMETRY_SYNC: u8 = 0x5C;
pub const TELEMETRY_LEN: usize = 9;

/// CRC-8, poly 0x07, LSB first: the same one the TMC5240 bus uses.
pub fn crc8(data: &[u8]) -> u8 {
    let mut crc = 0u8;
    for &byte in data {
        let mut b = byte;
        for _ in 0..8 {
            let feedback = (crc >> 7) ^ (b & 1);
            crc <<= 1;
            if feedback != 0 {
                crc ^= 0x07;
            }
            b >>= 1;
        }
    }
    crc
}

/// Opcodes the firmware accepts.
#[repr(u8)]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Cmd {
    /// Relative move by `value` microsteps, sign from the direction bit.
    Move = 0x01,
    /// Soft stop.
    Stop = 0x02,
    /// Toggle the direction bit.
    ToggleDirection = 0x03,
    /// Energise.
    Enable = 0x04,
    /// De-energise, the motor freewheels.
    Disable = 0x05,
    /// `value = IRUN | IHOLD << 8`.
    Current = 0x06,
    /// `VMAX = value * 8`.
    Speed = 0x07,
    /// `A1 = AMAX = D1 = DMAX = value`.
    Accel = 0x08,
    /// Test mode: 1 = on and keep alive (repeat within 1 s), 0 = off.
    TestMode = 0x09,
    /// Stop on stall: SGT in bits 0..6 (signed), bit 7 = armed.
    StallStop = 0x0A,
}

impl Cmd {
    pub fn from_opcode(opcode: u8) -> Option<Self> {
        Some(match opcode {
            0x01 => Cmd::Move,
            0x02 => Cmd::Stop,
            0x03 => Cmd::ToggleDirection,
            0x04 => Cmd::Enable,
            0x05 => Cmd::Disable,
            0x06 => Cmd::Current,
            0x07 => Cmd::Speed,
            0x08 => Cmd::Accel,
            0x09 => Cmd::TestMode,
            0x0A => Cmd::StallStop,
            _ => return None,
        })
    }
}

/// One command for one joint.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Command {
    pub node: u8,
    pub cmd: Cmd,
    pub value: u16,
}

impl Command {
    pub fn new(node: usize, cmd: Cmd, value: u16) -> Self {
        debug_assert!(node < DRV_COUNT);
        Self { node: node as u8, cmd, value }
    }

    /// The frame as it goes over the wire, CRC included.
    pub fn encode(&self) -> [u8; CMD_LEN] {
        let [lo, hi] = self.value.to_le_bytes();
        let mut frame = [CMD_SYNC, self.node, self.cmd as u8, lo, hi, 0];
        frame[CMD_LEN - 1] = crc8(&frame[..CMD_LEN - 1]);
        frame
    }
}

/// Bits in the flags byte of a status frame.
pub mod flag {
    pub const DIRECTION: u8 = 0x01;
    pub const STOPPING: u8 = 0x02;
    pub const VZERO: u8 = 0x04;
    pub const POSITION_REACHED: u8 = 0x08;
    pub const VELOCITY_REACHED: u8 = 0x10;
    pub const ENABLED: u8 = 0x20;
    pub const FAULT: u8 = 0x40;
    pub const COMM_OK: u8 = 0x80;
}

/// Codes in an event frame.
pub mod event {
    pub const READY: u8 = 0x01;
    pub const INIT_FAILED: u8 = 0x02;
    pub const BAD_CRC: u8 = 0x10;
    pub const BAD_NODE: u8 = 0x11;
    pub const BAD_CMD: u8 = 0x12;
    pub const TX_OVERRUN: u8 = 0x13;
    pub const UART_ERROR: u8 = 0x14;
    pub const STALL: u8 = 0x15;
    pub const TEST_TIMEOUT: u8 = 0x16;
}

/// State of one driver, sent every 50 ms.
#[derive(Debug, Clone, Copy)]
pub struct DriverStatus {
    pub node: usize,
    pub flags: u8,
    /// Position in microsteps.
    pub xactual: i32,
    pub drv_status: u32,
    pub ramp_stat: u32,
    pub received: Instant,
}

impl DriverStatus {
    fn has(&self, bit: u8) -> bool {
        self.flags & bit != 0
    }
    /// True when the next move counts down.
    pub fn direction_negative(&self) -> bool {
        self.has(flag::DIRECTION)
    }
    pub fn enabled(&self) -> bool {
        self.has(flag::ENABLED)
    }
    pub fn fault(&self) -> bool {
        self.has(flag::FAULT)
    }
    /// False once the driver stops answering on the TMC bus.
    pub fn comm_ok(&self) -> bool {
        self.has(flag::COMM_OK)
    }
    pub fn moving(&self) -> bool {
        !self.has(flag::VZERO)
    }
    pub fn stopping(&self) -> bool {
        self.has(flag::STOPPING)
    }
    pub fn at_speed(&self) -> bool {
        self.has(flag::VELOCITY_REACHED)
    }
    pub fn position_reached(&self) -> bool {
        self.has(flag::POSITION_REACHED)
    }
    /// StallGuard2 reading, 0 = highest load. Only valid in motion.
    pub fn sg_result(&self) -> u16 {
        (self.drv_status & 0x3FF) as u16
    }
    /// Current scale the driver applies right now, 0..31.
    pub fn cs_actual(&self) -> u8 {
        (self.drv_status >> 16 & 0x1F) as u8
    }
    /// True while `RAMP_STAT.event_stop_sg` keeps the motor stopped.
    pub fn stall_latched(&self) -> bool {
        self.ramp_stat & 1 << 6 != 0
    }
    /// The DRV_STATUS problem bits in plain words, warnings included.
    pub fn fault_reasons(&self) -> Vec<&'static str> {
        [
            (25, "overtemperature"),
            (26, "temperature warning"),
            (27, "short A-GND"),
            (28, "short B-GND"),
            (12, "short A-VS"),
            (13, "short B-VS"),
        ]
        .into_iter()
        .filter(|(bit, _)| self.drv_status & (1 << bit) != 0)
        .map(|(_, text)| text)
        .collect()
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct EventMessage {
    pub code: u8,
    pub detail: u8,
}

impl EventMessage {
    /// The event as a line for the log.
    pub fn describe(&self) -> String {
        let detail = self.detail;
        let joint = detail as usize + 1;
        match self.code {
            event::READY => {
                let names = |present: bool| {
                    (0..DRV_COUNT)
                        .filter(|n| (detail >> n & 1 == 1) == present)
                        .map(|n| format!("J{}", n + 1))
                        .collect::<Vec<_>>()
                        .join(" ")
                };
                let (up, down) = (names(true), names(false));
                if up.is_empty() {
                    "firmware ready, but NO driver answered at init: motors stay off".into()
                } else if down.is_empty() {
                    format!("firmware ready, configured: {up}")
                } else {
                    format!("firmware ready, configured: {up} (not found: {down})")
                }
            }
            event::INIT_FAILED => format!("INIT FAILED on J{joint}"),
            event::BAD_CRC => "firmware rejected a command frame (bad CRC)".into(),
            event::BAD_NODE => format!("firmware rejected node {detail}"),
            event::BAD_CMD => format!("firmware rejected opcode 0x{detail:02X}"),
            event::TX_OVERRUN => format!("firmware dropped {detail} status frame(s)"),
            event::UART_ERROR => "firmware restarted its receiver after a UART error".into(),
            event::STALL => format!("STALL on J{joint}: the driver stopped the motor"),
            event::TEST_TIMEOUT => {
                format!("J{joint} stopped: the panel went silent during a test")
            }
            code => format!("unknown event 0x{code:02X} (detail {detail})"),
        }
    }

    pub fn is_error(&self) -> bool {
        self.code != event::READY
    }
}

/// Peaks since the previous telemetry frame. Only sent in test mode.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Telemetry {
    pub node: usize,
    pub vsupply_raw: u16,
    pub temp_raw: u16,
    pub sg_min_raw: u16,
}

impl Telemetry {
    pub fn supply_v(&self) -> Option<f64> {
        (self.vsupply_raw != 0).then(|| f64::from(self.vsupply_raw) * 9.732e-3)
    }
    pub fn temp_c(&self) -> Option<f64> {
        (self.temp_raw != 0).then(|| (f64::from(self.temp_raw) - 2038.0) / 7.7)
    }
    pub fn sg_min(&self) -> Option<u16> {
        (self.sg_min_raw != 0xFFFF).then_some(self.sg_min_raw)
    }
}

#[derive(Debug, Clone, Copy)]
pub enum Frame {
    Status(DriverStatus),
    Event(EventMessage),
    Telemetry(Telemetry),
}

/// Turns a byte stream into frames.
///
/// On a bad CRC only the first byte is dropped and the scan starts again one
/// byte later, so the stream recovers by itself.
#[derive(Default)]
pub struct FrameParser {
    buf: Vec<u8>,
    pub crc_errors: u64,
}

impl FrameParser {
    pub fn feed(&mut self, data: &[u8]) -> Vec<Frame> {
        self.buf.extend_from_slice(data);
        let mut frames = Vec::new();
        let mut pos = 0;

        while let Some(&sync) = self.buf.get(pos) {
            let len = match sync {
                STATUS_SYNC => STATUS_LEN,
                EVENT_SYNC => EVENT_LEN,
                TELEMETRY_SYNC => TELEMETRY_LEN,
                _ => {
                    pos += 1;
                    continue;
                }
            };
            let Some(frame) = self.buf.get(pos..pos + len) else {
                break; // wait for the rest
            };
            if frame[len - 1] != crc8(&frame[..len - 1]) {
                self.crc_errors += 1;
                pos += 1;
                continue;
            }
            // A node outside the arm cannot be shown anywhere, so drop it here.
            frames.extend(decode(frame));
            pos += len;
        }
        self.buf.drain(..pos);
        frames
    }
}

fn decode(f: &[u8]) -> Option<Frame> {
    let u16_at = |i: usize| u16::from_le_bytes([f[i], f[i + 1]]);
    let u32_at = |i: usize| u32::from_le_bytes([f[i], f[i + 1], f[i + 2], f[i + 3]]);
    let node = f[1] as usize;
    match f[0] {
        EVENT_SYNC => Some(Frame::Event(EventMessage { code: f[1], detail: f[2] })),
        _ if node >= DRV_COUNT => None,
        STATUS_SYNC => Some(Frame::Status(DriverStatus {
            node,
            flags: f[2],
            xactual: u32_at(3) as i32,
            drv_status: u32_at(7),
            ramp_stat: u32_at(11),
            received: Instant::now(),
        })),
        _ => Some(Frame::Telemetry(Telemetry {
            node,
            vsupply_raw: u16_at(2),
            temp_raw: u16_at(4),
            sg_min_raw: u16_at(6),
        })),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn event_frame(code: u8, detail: u8) -> Vec<u8> {
        let mut f = vec![EVENT_SYNC, code, detail];
        f.push(crc8(&f));
        f
    }

    #[test]
    fn command_matches_python_encoder() {
        // robot_link.encode_command(2, Cmd.MV, 1000) and (5, Cmd.CU, 0x1F1F)
        assert_eq!(Command::new(2, Cmd::Move, 1000).encode(), PY_MV);
        assert_eq!(Command::new(5, Cmd::Current, 0x1F1F).encode(), PY_CU);
    }
    const PY_MV: [u8; 6] = [0xA5, 2, 1, 0xE8, 3, 252];
    const PY_CU: [u8; 6] = [0xA5, 5, 6, 0x1F, 0x1F, 126];

    #[test]
    fn parser_survives_noise_and_split_frames() {
        let mut stream = vec![0x00, STATUS_SYNC, 0x12];
        stream.extend(event_frame(event::READY, 0x3F));
        stream.extend(event_frame(event::STALL, 2));
        stream.extend([0u8; STATUS_LEN]);
        let mut parser = FrameParser::default();
        let mut events = Vec::new();
        for byte in stream {
            for frame in parser.feed(&[byte]) {
                if let Frame::Event(e) = frame {
                    events.push((e.code, e.detail));
                }
            }
        }
        assert_eq!(events, [(event::READY, 0x3F), (event::STALL, 2)]);
        assert!(parser.crc_errors >= 1);
    }
}
