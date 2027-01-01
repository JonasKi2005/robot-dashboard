//! Software arm that speaks the protocol of the firmware.
//!
//! Port of `Gui/fake_arm.py`: it models what the firmware does, not what the
//! silicon does. Unlike the original it also ramps the speed up and down.

use crate::protocol::*;

const F_CLK_HZ: f64 = 12.5e6;
const STATUS_PERIOD_S: f64 = 0.050;
const READY_PERIOD_S: f64 = 2.0;
const TEST_TIMEOUT_S: f64 = 1.0;

struct Driver {
    position: f64,
    velocity: f64,
    target: i64,
    negative: bool,
    enabled: bool,
    max_speed: f64,
    accel: f64,
    current: u16,
    stopping: bool,
    test_left: Option<f64>,
    stall_armed: bool,
    stall_origin: f64,
    stall_latched: bool,
}

impl Driver {
    fn at_target(&self) -> bool {
        self.velocity == 0.0 && self.position.round() as i64 == self.target
    }

    /// One step of a trapezoidal ramp.
    fn tick(&mut self, dt: f64) {
        let distance = self.target as f64 - self.position;
        let brake = self.velocity * self.velocity / (2.0 * self.accel);
        let wanted = if self.stopping || distance * self.velocity > 0.0 && distance.abs() <= brake {
            0.0
        } else {
            self.max_speed.copysign(distance)
        };
        let step = self.accel * dt;
        self.velocity += (wanted - self.velocity).clamp(-step, step);
        if self.stopping && self.velocity == 0.0 {
            self.stopping = false;
            self.target = self.position.round() as i64;
        }
        if !self.stopping
            && distance.abs() <= (self.velocity * dt).abs().max(1.0)
            && self.velocity.abs() <= 4.0 * step
        {
            self.position = self.target as f64;
            self.velocity = 0.0;
        } else {
            self.position += self.velocity * dt;
        }
    }

    fn status(&self, node: usize) -> Vec<u8> {
        let moving = !self.at_target();
        let mut flags = flag::COMM_OK;
        for (on, bit) in [
            (self.negative, flag::DIRECTION),
            (self.stopping, flag::STOPPING),
            (self.enabled, flag::ENABLED),
            (!moving, flag::VZERO | flag::POSITION_REACHED),
            (self.velocity.abs() >= self.max_speed * 0.999, flag::VELOCITY_REACHED),
        ] {
            if on {
                flags |= bit;
            }
        }
        let load: u32 = if moving { 250 } else { 1 << 31 };
        let drv_status = load | u32::from(self.current & 0x1F) << 16;
        let ramp_stat = u32::from(self.stall_latched) << 6 | u32::from(!moving) << 9;

        let mut f = vec![STATUS_SYNC, node as u8, flags];
        f.extend((self.position.round() as i32).to_le_bytes());
        f.extend(drv_status.to_le_bytes());
        f.extend(ramp_stat.to_le_bytes());
        f
    }
}

pub struct SimulatedArm {
    drivers: [Driver; DRV_COUNT],
    rx: Vec<u8>,
    tx: Vec<u8>,
    until_status: f64,
    until_ready: f64,
    /// An armed joint stalls this many microsteps from where it was armed.
    pub stall_after: Option<f64>,
}

impl Default for SimulatedArm {
    fn default() -> Self {
        Self {
            drivers: std::array::from_fn(|_| Driver {
                position: 0.0,
                velocity: 0.0,
                target: 0,
                negative: false,
                enabled: true,
                max_speed: 20_000.0 * F_CLK_HZ / (1u64 << 24) as f64,
                accel: accel(1000),
                current: 16 | 8 << 8,
                stopping: false,
                test_left: None,
                stall_armed: false,
                stall_origin: 0.0,
                stall_latched: false,
            }),
            rx: Vec::new(),
            tx: Vec::new(),
            until_status: 0.0,
            until_ready: 0.0,
            stall_after: None,
        }
    }
}

fn accel(register: u16) -> f64 {
    f64::from(register.max(1)) * F_CLK_HZ * F_CLK_HZ / (1u64 << 42) as f64
}

impl SimulatedArm {
    /// Takes the bytes the host sends.
    pub fn write(&mut self, data: &[u8]) {
        self.rx.extend_from_slice(data);
        while let Some(start) = self.rx.iter().position(|&b| b == CMD_SYNC) {
            self.rx.drain(..start);
            if self.rx.len() < CMD_LEN {
                return;
            }
            if self.rx[CMD_LEN - 1] != crc8(&self.rx[..CMD_LEN - 1]) {
                self.rx.remove(0);
                self.event(event::BAD_CRC, 0);
                continue;
            }
            let frame: Vec<u8> = self.rx.drain(..CMD_LEN).collect();
            self.apply(frame[1], frame[2], u16::from_le_bytes([frame[3], frame[4]]));
        }
        self.rx.clear();
    }

    /// Advances the time and returns the bytes the firmware would send.
    pub fn tick(&mut self, dt: f64) -> Vec<u8> {
        for node in 0..DRV_COUNT {
            let stall_after = self.stall_after;
            let drv = &mut self.drivers[node];
            drv.tick(dt);
            drv.stall_latched = false;
            if drv.stall_armed
                && stall_after.is_some_and(|d| (drv.position - drv.stall_origin).abs() > d)
            {
                drv.velocity = 0.0;
                drv.target = drv.position.round() as i64;
                drv.stall_armed = false;
                drv.stall_latched = true;
                self.event(event::STALL, node as u8);
            }
            let drv = &mut self.drivers[node];
            if let Some(left) = &mut drv.test_left {
                *left -= dt;
                if *left <= 0.0 {
                    drv.test_left = None;
                    drv.stopping = true;
                    self.event(event::TEST_TIMEOUT, node as u8);
                }
            }
        }

        self.until_ready -= dt;
        if self.until_ready <= 0.0 {
            self.until_ready += READY_PERIOD_S;
            self.event(event::READY, (1 << DRV_COUNT) - 1);
        }
        self.until_status -= dt;
        if self.until_status <= 0.0 {
            self.until_status += STATUS_PERIOD_S;
            for node in 0..DRV_COUNT {
                let status = self.drivers[node].status(node);
                self.send(status);
            }
            for node in 0..DRV_COUNT {
                let drv = &self.drivers[node];
                if drv.test_left.is_some() {
                    // 23.5 V and 40 °C
                    let sg: u16 = if drv.at_target() { 1023 } else { 250 };
                    let mut f = vec![TELEMETRY_SYNC, node as u8];
                    for value in [2415u16, 2346, sg] {
                        f.extend(value.to_le_bytes());
                    }
                    self.send(f);
                }
            }
        }
        std::mem::take(&mut self.tx)
    }

    fn send(&mut self, mut frame: Vec<u8>) {
        frame.push(crc8(&frame));
        self.tx.extend(frame);
    }

    fn event(&mut self, code: u8, detail: u8) {
        self.send(vec![EVENT_SYNC, code, detail]);
    }

    fn apply(&mut self, node: u8, opcode: u8, value: u16) {
        let Some(drv) = self.drivers.get_mut(node as usize) else {
            return self.event(event::BAD_NODE, node);
        };
        let Some(cmd) = Cmd::from_opcode(opcode) else {
            return self.event(event::BAD_CMD, opcode);
        };
        match cmd {
            Cmd::Move => {
                drv.stopping = false;
                drv.target += if drv.negative { -i64::from(value) } else { i64::from(value) };
            }
            Cmd::Stop => drv.stopping = true,
            Cmd::ToggleDirection => drv.negative = !drv.negative,
            Cmd::Enable => drv.enabled = true,
            Cmd::Disable => drv.enabled = false,
            Cmd::Current => drv.current = value,
            Cmd::Speed => {
                drv.max_speed = f64::from(value) * 8.0 * F_CLK_HZ / (1u64 << 24) as f64;
            }
            Cmd::Accel => drv.accel = accel(value),
            Cmd::TestMode => drv.test_left = (value != 0).then_some(TEST_TIMEOUT_S),
            Cmd::StallStop => {
                drv.stall_armed = value & 0x80 != 0;
                drv.stall_origin = drv.position;
            }
        }
    }
}
