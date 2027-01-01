//! State of all joints and the commands that move them.

use std::collections::VecDeque;
use std::time::{Duration, Instant};

use serde::{Deserialize, Serialize};
use usb_lib::protocol::{Cmd, Command, DRV_COUNT, DriverStatus, EventMessage, event};

use crate::dynamics::Motion;
use crate::units::*;

/// Without a status frame for this long the shown values are old.
pub const STALE_AFTER: Duration = Duration::from_millis(500);

/// How long the firmware may take to confirm a new direction.
const DIRECTION_TIMEOUT: Duration = Duration::from_millis(400);

/// A stop reaches the board and shows up in the status within this time.
const STOP_LATENCY: Duration = Duration::from_millis(120);

/// Speed and acceleration come from the positions of this time span.
const MOTION_WINDOW: Duration = Duration::from_millis(300);

/// Relative moves above this are most likely a typo, like 900 for 90.
pub const MAX_MOVE_DEG: f64 = 720.0;

/// Settings of one joint. They live on the host, the board forgets them.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct JointConfig {
    pub name: String,
    /// Motor turns per turn of the output.
    pub ratio: f64,
    /// Allowed output angles in degrees, `None` for an endless joint.
    pub limits: Option<(f64, f64)>,
    /// The joint turns against the axis of the URDF when it counts up.
    pub inverted: bool,
    pub run_a: f64,
    pub hold_a: f64,
    /// °/s at the output.
    pub speed: f64,
    /// °/s² at the output.
    pub accel: f64,
    /// Highest torque at the output in Nm. 0 stands for "not set yet".
    pub max_nm: f64,
}

impl Default for JointConfig {
    fn default() -> Self {
        Self {
            name: String::new(),
            ratio: 25.0,
            limits: None,
            inverted: false,
            run_a: 1.40,
            hold_a: 1.40,
            speed: 30.0,
            accel: 200.0,
            max_nm: 0.0,
        }
    }
}

impl JointConfig {
    pub fn defaults() -> [JointConfig; DRV_COUNT] {
        let joint = |name: &str, ratio, limits, max_nm| JointConfig {
            name: name.into(),
            ratio,
            limits,
            max_nm,
            ..Default::default()
        };
        // J1: motor torque. J2: rating of the MG17-G50 gearbox. J3 to J6: strength
        // of the printed gearboxes, see joint_build_sheet.md.
        [
            joint("Base rotation", 10.0, Some((-170.0, 170.0)), 3.2),
            joint("Shoulder pitch", 50.0, Some((-90.0, 90.0)), 10.0),
            joint("Elbow pitch", 50.0, Some((-145.0, 145.0)), 8.2),
            joint("Forearm roll", 25.0, Some((-175.0, 175.0)), 4.2),
            joint("Wrist pitch", 25.0, Some((-110.0, 90.0)), 4.2),
            joint("Wrist roll", 25.0, None, 4.2),
        ]
    }

    /// The commands for currents, speed and acceleration.
    pub fn drive_commands(&self) -> Result<[(Cmd, u16); 3], String> {
        if !(self.ratio > 0.0 && self.speed > 0.0 && self.accel > 0.0) {
            return Err("ratio, speed and acceleration must be > 0".into());
        }
        let speed = speed_value(deg_to_usteps(self.speed, self.ratio))
            .ok_or("speed is above the protocol limit")?;
        let accel = accel_value(deg_to_usteps(self.accel, self.ratio))
            .ok_or("acceleration is above the protocol limit")?;
        Ok([
            (Cmd::Current, current_value(self.run_a, self.hold_a)),
            (Cmd::Speed, speed),
            (Cmd::Accel, accel),
        ])
    }
}

/// A direction change the firmware has not confirmed yet.
#[derive(Debug, Clone, Copy)]
struct Flip {
    want_negative: bool,
    deadline: Instant,
    /// Microsteps to move afterwards, 0 if the move was cancelled.
    steps: u32,
}

#[derive(Debug, Default, Clone)]
pub struct Joint {
    pub status: Option<DriverStatus>,
    /// Position in microsteps that counts as 0°.
    zero: i32,
    /// Where the moves sent so far lead to, `None` when that is unknown.
    target: Option<i64>,
    /// Fraction of a microstep left over from earlier angle moves.
    residual: f64,
    flip: Option<Flip>,
    /// Set by a stop until the motor is seen at rest.
    stopped: Option<Instant>,
    /// Recent positions while the motor turns.
    track: VecDeque<(Instant, i32)>,
}

impl Joint {
    /// The last status, but only if it is recent.
    pub fn live(&self, now: Instant) -> Option<&DriverStatus> {
        self.status
            .as_ref()
            .filter(|s| now.saturating_duration_since(s.received) < STALE_AFTER)
    }

    fn position(&self) -> i64 {
        self.status.map_or(0, |s| i64::from(s.xactual))
    }
}

pub struct Arm {
    pub config: [JointConfig; DRV_COUNT],
    pub joints: [Joint; DRV_COUNT],
    /// Refuse moves that end outside the limits.
    pub check_limits: bool,
    /// Commands to send, in this order.
    pub outbox: Vec<Command>,
    /// Messages for the operator.
    pub messages: Vec<String>,
    /// The joint a lift test is using.
    pub reserved: Option<usize>,
}

impl Arm {
    pub fn new(config: [JointConfig; DRV_COUNT]) -> Self {
        Self {
            config,
            joints: Default::default(),
            check_limits: true,
            outbox: Vec::new(),
            messages: Vec::new(),
            reserved: None,
        }
    }

    /// Forgets everything that came from the board.
    pub fn reset(&mut self) {
        self.joints = Default::default();
        self.outbox.clear();
        self.reserved = None;
    }

    pub fn send(&mut self, node: usize, cmd: Cmd, value: u16) {
        self.outbox.push(Command::new(node, cmd, value));
    }

    // ------------------------------------------------------------- readouts

    /// Output angle in degrees, `None` before the first status.
    pub fn angle(&self, node: usize) -> Option<f64> {
        let joint = &self.joints[node];
        joint.status.map(|_| self.to_angle(node, joint.position()))
    }

    /// Output angle the running moves lead to.
    pub fn target_angle(&self, node: usize) -> Option<f64> {
        self.joints[node].target.map(|t| self.to_angle(node, t))
    }

    /// Angle around the URDF axis.
    pub fn model_angle(&self, node: usize) -> f64 {
        let angle = self.angle(node).unwrap_or(0.0);
        if self.config[node].inverted { -angle } else { angle }
    }

    /// Motion around the URDF axis in radians, for the torque calculation.
    ///
    /// The board only reports positions. They are exact, but their arrival
    /// jitters, so a parabola is laid through the last few of them.
    pub fn model_motion(&self, node: usize) -> Motion {
        let joint = &self.joints[node];
        let config = &self.config[node];
        let steady = joint.status.is_some_and(|s| s.at_speed());
        let (speed, accel) = fit_motion(&joint.track, steady);
        let sign = if config.inverted { -1.0 } else { 1.0 };
        let radians = |usteps: f64| sign * usteps_to_deg(usteps, config.ratio).to_radians();
        // The ramp generator never exceeds the acceleration it was given.
        let most = config.accel.to_radians();
        Motion {
            angle: self.model_angle(node).to_radians(),
            speed: radians(speed),
            accel: radians(accel).clamp(-most, most),
        }
    }

    fn to_angle(&self, node: usize, usteps: i64) -> f64 {
        let from_zero = usteps - i64::from(self.joints[node].zero);
        usteps_to_deg(from_zero as f64, self.config[node].ratio)
    }

    // ------------------------------------------------------------- commands

    /// Declares the present position to be 0°. The board is not told.
    pub fn set_zero(&mut self, node: usize) {
        let joint = &mut self.joints[node];
        if let Some(status) = joint.status {
            joint.zero = status.xactual;
            joint.residual = 0.0;
            self.messages.push(format!("J{}: this position is now 0°", node + 1));
        }
    }

    /// Turns the output by an angle.
    ///
    /// The fraction that is no whole microstep is carried over, so that
    /// 3 x 30° ends exactly where 1 x 90° does.
    pub fn turn(&mut self, node: usize, degrees: f64, now: Instant) -> Result<(), String> {
        if degrees.abs() > MAX_MOVE_DEG {
            return Err(format!("J{}: moves are limited to {MAX_MOVE_DEG}°", node + 1));
        }
        let ratio = self.config[node].ratio;
        let exact = deg_to_usteps(degrees, ratio) + self.joints[node].residual;
        let steps = exact.round();
        self.jog(node, steps as i64, now)?;
        self.joints[node].residual = exact - steps;
        Ok(())
    }

    /// Turns the output to an absolute angle.
    pub fn turn_to(&mut self, node: usize, degrees: f64, now: Instant) -> Result<(), String> {
        let joint = &self.joints[node];
        let goal = deg_to_usteps(degrees, self.config[node].ratio).round() as i64;
        let from = joint.target.unwrap_or(joint.position());
        let steps = goal + i64::from(joint.zero) - from;
        if steps != 0 {
            self.jog(node, steps, now)?;
        }
        self.joints[node].residual = 0.0;
        Ok(())
    }

    /// Moves by microsteps after checking that the joint may move.
    pub fn jog(&mut self, node: usize, steps: i64, now: Instant) -> Result<(), String> {
        let name = format!("J{}", node + 1);
        if self.reserved == Some(node) {
            return Err(format!("{name}: a lift test is running, stop it first"));
        }
        let joint = &self.joints[node];
        if self.check_limits
            && let Some((low, high)) = self.config[node].limits
        {
            let end = self.to_angle(node, joint.target.unwrap_or(joint.position()) + steps);
            let start = self.to_angle(node, joint.position());
            // Moving back towards the allowed range is always fine.
            if end > high + 1e-3 && end > start || end < low - 1e-3 && end < start {
                return Err(format!(
                    "{name}: {end:.1}° is outside {low}..{high}°. Set the zero position \
                     or switch the limits off"
                ));
            }
        }
        self.move_steps(node, steps, now)
    }

    /// Moves by microsteps without looking at limits or reservations.
    ///
    /// The firmware can only toggle its direction. A move the other way is
    /// therefore a toggle, and the move follows once the status confirms it.
    /// While that is under way a second toggle must never go out: the two would
    /// cancel each other and the joint would turn the wrong way.
    pub fn move_steps(&mut self, node: usize, steps: i64, now: Instant) -> Result<(), String> {
        let name = format!("J{}", node + 1);
        let status = *self.joints[node].live(now).ok_or(format!("{name}: no status, not moved"))?;
        if !status.comm_ok() {
            return Err(format!("{name}: driver does not answer, not moved"));
        }
        if !status.enabled() {
            return Err(format!("{name}: enable the driver first"));
        }
        if self.joints[node].stopped.is_some() {
            // The firmware would take the old target up again and add to it.
            return Err(format!("{name}: still stopping, try again"));
        }
        if steps == 0 {
            return Err(format!("{name}: the move is smaller than one microstep"));
        }
        let count = u32::try_from(steps.unsigned_abs())
            .map_err(|_| format!("{name}: the move is too large"))?;
        let want_negative = steps < 0;
        let base = self.joints[node].target.unwrap_or(i64::from(status.xactual));

        match &mut self.joints[node].flip {
            Some(flip) if flip.want_negative == want_negative => {
                flip.steps = flip.steps.saturating_add(count);
            }
            Some(_) => {
                return Err(format!("{name}: still changing direction, try again"));
            }
            None if status.direction_negative() == want_negative => self.send_steps(node, count),
            None => {
                self.send(node, Cmd::ToggleDirection, 0);
                self.joints[node].flip = Some(Flip {
                    want_negative,
                    deadline: now + DIRECTION_TIMEOUT,
                    steps: count,
                });
            }
        }
        self.joints[node].target = Some(base + steps);
        Ok(())
    }

    /// One command carries 16 bits; the firmware adds the parts up.
    fn send_steps(&mut self, node: usize, mut count: u32) {
        while count > 0 {
            let part = count.min(u32::from(u16::MAX));
            self.send(node, Cmd::Move, part as u16);
            count -= part;
        }
    }

    pub fn stop(&mut self, node: usize) {
        self.forget_move(node);
        self.joints[node].stopped = Some(Instant::now());
        self.send(node, Cmd::Stop, 0);
    }

    pub fn stop_all(&mut self) {
        // Moves that have not been sent yet must not follow the stop.
        self.outbox.retain(|c| c.cmd != Cmd::Move);
        (0..DRV_COUNT).for_each(|node| self.stop(node));
    }

    /// A direction change on its way still has to be waited for.
    fn forget_move(&mut self, node: usize) {
        let joint = &mut self.joints[node];
        joint.target = None;
        joint.residual = 0.0;
        if let Some(flip) = &mut joint.flip {
            flip.steps = 0;
        }
    }

    pub fn set_power(&mut self, node: usize, on: bool) {
        if on {
            self.send(node, Cmd::Enable, 0);
        } else {
            // The ramp generator would keep counting while the motor is off.
            self.stop(node);
            self.send(node, Cmd::Disable, 0);
        }
    }

    /// Sends currents, speed and acceleration of a joint.
    pub fn apply_drive(&mut self, node: usize, now: Instant) -> Result<(), String> {
        let name = format!("J{}", node + 1);
        if self.reserved == Some(node) {
            return Err(format!("{name}: a lift test is running, stop it first"));
        }
        if !self.joints[node].live(now).is_some_and(DriverStatus::comm_ok) {
            return Err(format!("{name}: driver does not answer, settings not applied"));
        }
        let config = &self.config[node];
        let commands = config.drive_commands().map_err(|e| format!("{name}: {e}"))?;
        let text = format!(
            "{name}: run {:.2} A, hold {:.2} A, {} °/s, {} °/s² sent",
            cs_to_amps(amps_to_cs(config.run_a)),
            cs_to_amps(amps_to_cs(config.hold_a)),
            config.speed,
            config.accel,
        );
        for (cmd, value) in commands {
            self.send(node, cmd, value);
        }
        self.messages.push(text);
        Ok(())
    }

    // --------------------------------------------------------------- inputs

    pub fn on_status(&mut self, status: DriverStatus) {
        let node = status.node;
        let joint = &mut self.joints[node];
        joint.status = Some(status);
        if !status.moving() {
            joint.track.clear();
        }
        while joint.track.front().is_some_and(|(t, _)| {
            status.received.saturating_duration_since(*t) > MOTION_WINDOW
        }) {
            joint.track.pop_front();
        }
        joint.track.push_back((status.received, status.xactual));
        if !status.moving() && joint.target == Some(i64::from(status.xactual)) {
            joint.target = None;
        }
        if !status.moving()
            && !status.stopping()
            && joint.stopped.is_some_and(|at| status.received > at + STOP_LATENCY)
        {
            joint.stopped = None;
        }
        if let Some(flip) = joint.flip
            && status.direction_negative() == flip.want_negative
        {
            joint.flip = None;
            self.send_steps(node, flip.steps);
        }
    }

    pub fn on_event(&mut self, event: &EventMessage) {
        let node = event.detail as usize;
        if matches!(event.code, event::STALL | event::TEST_TIMEOUT) && node < DRV_COUNT {
            self.forget_move(node);
        }
    }

    /// Drops moves whose direction change was never confirmed.
    pub fn tick(&mut self, now: Instant) {
        for node in 0..DRV_COUNT {
            if let Some(flip) = self.joints[node].flip
                && now > flip.deadline
            {
                self.joints[node].flip = None;
                if flip.steps > 0 {
                    self.forget_move(node);
                    self.messages
                        .push(format!("J{}: direction not confirmed, move dropped", node + 1));
                }
            }
        }
    }
}

/// Speed and acceleration at the newest position, in microsteps.
fn fit_motion(track: &VecDeque<(Instant, i32)>, steady: bool) -> (f64, f64) {
    let (Some(first), Some(last)) = (track.front(), track.back()) else { return (0.0, 0.0) };
    let span = last.0.saturating_duration_since(first.0).as_secs_f64();
    if track.len() < 3 || span < 0.05 {
        return (0.0, 0.0);
    }
    // Times relative to the middle of the window, positions to the newest one
    let n = track.len() as f64;
    let points: Vec<(f64, f64)> = track
        .iter()
        .map(|(t, x)| {
            let before = last.0.saturating_duration_since(*t).as_secs_f64();
            (-before, f64::from(*x) - f64::from(last.1))
        })
        .collect();
    let mean = points.iter().map(|p| p.0).sum::<f64>() / n;
    let sum = |f: &dyn Fn(f64, f64) -> f64| points.iter().map(|&(t, x)| f(t - mean, x)).sum::<f64>();
    let (s2, s3, s4) = (sum(&|t, _| t * t), sum(&|t, _| t.powi(3)), sum(&|t, _| t.powi(4)));
    let (x0, x1, x2) = (sum(&|_, x| x), sum(&|t, x| t * x), sum(&|t, x| t * t * x));
    // Least squares for a + b t + c t², with a already eliminated
    let (p, q) = (s4 - s2 * s2 / n, x2 - s2 * x0 / n);
    let det = s2 * p - s3 * s3;
    if steady || track.len() < 4 || det.abs() < 1e-12 {
        return (x1 / s2, 0.0);
    }
    let b = (x1 * p - s3 * q) / det;
    let c = (s2 * q - s3 * x1) / det;
    (b - 2.0 * c * mean, 2.0 * c)
}

#[cfg(test)]
mod tests {
    use super::*;
    use usb_lib::protocol::flag;

    fn status(node: usize, xactual: i32, extra: u8) -> DriverStatus {
        DriverStatus {
            node,
            flags: flag::COMM_OK | flag::ENABLED | flag::VZERO | extra,
            xactual,
            drv_status: 0,
            ramp_stat: 0,
            received: Instant::now(),
        }
    }

    fn arm() -> Arm {
        let mut arm = Arm::new(JointConfig::defaults());
        (0..DRV_COUNT).for_each(|n| arm.on_status(status(n, 0, 0)));
        arm
    }

    fn sent(arm: &mut Arm) -> Vec<(Cmd, u16)> {
        arm.outbox.drain(..).map(|c| (c.cmd, c.value)).collect()
    }

    #[test]
    fn motion_is_read_from_the_positions() {
        let start = Instant::now();
        let mut arm = Arm::new(JointConfig::defaults());
        arm.config[0].inverted = true;
        // 1 rad/s² from rest, as microsteps of J1
        let usteps = |t: f64| deg_to_usteps((0.5 * t * t).to_degrees(), 10.0) as i32;
        for i in 0..12 {
            let t = f64::from(i) * 0.055;
            let mut s = status(0, usteps(t), 0);
            s.flags &= !flag::VZERO;
            s.received = start + Duration::from_secs_f64(t);
            arm.on_status(s);
        }
        let motion = arm.model_motion(0);
        assert!((motion.speed + 0.605).abs() < 0.01, "{motion:?}");
        assert!((motion.accel + 1.0).abs() < 0.05, "{motion:?}");
        arm.on_status(status(0, 0, 0));
        assert_eq!(arm.model_motion(0).speed, 0.0);
    }

    #[test]
    fn long_moves_are_split() {
        let mut arm = arm();
        arm.turn(0, 90.0, Instant::now()).unwrap(); // 128000 microsteps
        assert_eq!(sent(&mut arm), [(Cmd::Move, 65535), (Cmd::Move, 62465)]);
    }

    #[test]
    fn reversing_toggles_once_and_waits() {
        let (mut arm, now) = (arm(), Instant::now());
        arm.jog(0, -100, now).unwrap();
        arm.jog(0, -50, now).unwrap();
        assert!(arm.jog(0, 10, now).is_err());
        assert_eq!(sent(&mut arm), [(Cmd::ToggleDirection, 0)]);
        arm.on_status(status(0, 0, flag::DIRECTION));
        assert_eq!(sent(&mut arm), [(Cmd::Move, 150)]);
    }

    #[test]
    fn stop_cancels_a_move_waiting_for_its_direction() {
        let (mut arm, now) = (arm(), Instant::now());
        arm.jog(0, -100, now).unwrap();
        arm.stop_all();
        arm.outbox.clear();
        arm.on_status(status(0, 0, flag::DIRECTION));
        assert!(arm.outbox.is_empty());
    }

    #[test]
    fn no_move_until_a_stop_has_landed() {
        let (mut arm, now) = (arm(), Instant::now());
        arm.stop(0);
        assert!(arm.jog(0, 100, now).is_err());
        let mut rest = status(0, 0, 0);
        rest.received += Duration::from_millis(200);
        arm.on_status(rest);
        arm.jog(0, 100, now).unwrap();
    }

    #[test]
    fn unconfirmed_direction_drops_the_move() {
        let (mut arm, now) = (arm(), Instant::now());
        arm.jog(0, -100, now).unwrap();
        arm.tick(now + Duration::from_secs(1));
        arm.outbox.clear();
        arm.on_status(status(0, 0, flag::DIRECTION));
        assert!(arm.outbox.is_empty());
        assert_eq!(arm.messages.len(), 1);
    }

    #[test]
    fn limits_count_moves_already_under_way() {
        let (mut arm, now) = (arm(), Instant::now());
        arm.turn(1, 60.0, now).unwrap();
        assert!(arm.turn(1, 60.0, now).is_err());
        arm.check_limits = false;
        arm.turn(1, 60.0, now).unwrap();
    }

    #[test]
    fn absolute_moves_respect_the_zero_position() {
        let (mut arm, now) = (arm(), Instant::now());
        arm.on_status(status(0, 1000, 0));
        arm.set_zero(0);
        arm.turn_to(0, 0.0, now).unwrap();
        assert!(arm.outbox.is_empty());
        arm.turn_to(0, 3.6, now).unwrap();
        assert_eq!(sent(&mut arm), [(Cmd::Move, 5120)]);
    }

    #[test]
    fn small_angles_do_not_drift() {
        let (mut arm, now) = (arm(), Instant::now());
        arm.config[0].ratio = 1.0;
        for _ in 0..3 {
            arm.turn(0, 1.0 / 3.0, now).unwrap();
        }
        let sum: u32 = sent(&mut arm).iter().map(|c| u32::from(c.1)).sum();
        assert_eq!(sum, 142); // 1° = 142.2 microsteps
    }
}
