//! Moving-torque test of one gearbox: lift a weight, hold it, lower it, repeat.
//!
//! Port of `Gui/lift_test.py`. The lever hangs straight down at the start, so
//! the load torque follows m·g·r·sin(angle): nothing at the start and the full
//! value at 90°.

use std::io::Write;
use std::path::{Path, PathBuf};
use std::time::{Duration, Instant};

use serde::{Deserialize, Serialize};
use usb_lib::protocol::{Cmd, DriverStatus, EventMessage, Telemetry, event};

use crate::arm::Arm;
use crate::units::*;

const G: f64 = 9.81;
/// The firmware stops the motor when the test mode is not renewed for 1 s.
const KEEPALIVE: Duration = Duration::from_millis(250);
/// Time for the settings to reach the driver and the current to settle.
const SETTLE_S: f64 = 0.5;
/// Rest at the bottom between two lifts, lets the weight stop swinging.
const REST_S: f64 = 1.0;
const LOST_AFTER_S: f64 = 0.5;
/// StallGuard2 needs about one motor revolution per second to work.
const MIN_STALL_MOTOR_RPS: f64 = 1.0;
/// Chip temperatures in °C. A run heats the chip by 20-30 °C.
const TEMP_START_MAX: f64 = 80.0;
const TEMP_LIFT_MAX: f64 = 105.0;
/// Hold current once the lever hangs down again.
const IDLE_HOLD_A: f64 = 0.5;
const IDLE_ANGLE_DEG: f64 = 10.0;

const SAMPLE_HEADER: &str =
    "t_s,phase,rep,usteps,angle_deg,load_nm,sg_result,sg_min,cs_actual,supply_v,temp_c";
const SUMMARY_HEADER: &str = "time,joint,ratio,mass_kg,lever_mm,torque_nm,speed_deg_s,\
accel_deg_s2,run_a,hold_a,sweep_deg,stall_stop,sgt,lifts_done,lifts,sg_min_lifting,\
supply_max_v,temp_max_c,result,samples";

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Phase {
    Arm,
    Up,
    Hold,
    Down,
    Rest,
    /// The operator has to say whether the lever is back on its mark.
    Check,
    Stopping,
    Done,
}

impl Phase {
    pub fn text(self) -> &'static str {
        match self {
            Phase::Arm => "preparing",
            Phase::Up => "lifting",
            Phase::Hold => "holding",
            Phase::Down => "lowering",
            Phase::Rest => "resting",
            Phase::Check => "check the mark",
            Phase::Stopping => "stopping",
            Phase::Done => "finished",
        }
    }
}

/// Everything the operator sets for one test.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct LiftConfig {
    pub node: usize,
    pub ratio: f64,
    pub mass_kg: f64,
    pub lever_mm: f64,
    /// Torque of the empty lever when horizontal.
    pub lever_nm: f64,
    pub sweep_deg: f64,
    pub speed: f64,
    pub accel: f64,
    pub run_a: f64,
    pub hold_a: f64,
    pub lifts: u32,
    pub hold_s: f64,
    /// Lifting counts the position down.
    pub up_negative: bool,
    /// Needs an SGT that was tuned with a recorded run first.
    pub stall_stop: bool,
    pub sgt: i32,
}

impl Default for LiftConfig {
    fn default() -> Self {
        Self {
            node: 2,
            ratio: 25.0,
            mass_kg: 1.0,
            lever_mm: 150.0,
            lever_nm: 0.05,
            sweep_deg: 110.0,
            speed: 20.0,
            accel: 60.0,
            run_a: 1.40,
            hold_a: 1.40,
            lifts: 3,
            hold_s: 1.0,
            up_negative: false,
            stall_stop: false,
            sgt: 10,
        }
    }
}

impl LiftConfig {
    /// Static load torque at an angle from hanging straight down.
    pub fn load_nm(&self, angle_deg: f64) -> f64 {
        (self.mass_kg * G * self.lever_mm / 1000.0 + self.lever_nm) * angle_deg.to_radians().sin()
    }

    /// Highest static load torque within the sweep.
    pub fn peak_nm(&self) -> f64 {
        self.load_nm(self.sweep_deg.min(90.0))
    }

    pub fn motor_rps(&self) -> f64 {
        self.speed / 360.0 * self.ratio
    }

    /// Duration of one sweep in seconds, ramps included.
    pub fn move_time(&self) -> f64 {
        let ramp = self.speed / self.accel;
        if self.speed * ramp >= self.sweep_deg {
            2.0 * (self.sweep_deg / self.accel).sqrt()
        } else {
            self.sweep_deg / self.speed + ramp
        }
    }

    fn sign(&self) -> i64 {
        if self.up_negative { -1 } else { 1 }
    }

    fn steps(&self) -> i64 {
        deg_to_usteps(self.sweep_deg, self.ratio).round() as i64
    }

    /// Settings that must be fixed before the test can start.
    pub fn problems(&self) -> Vec<String> {
        let mut out = Vec::new();
        let mut require = |ok: bool, text: &str| {
            if !ok {
                out.push(text.to_owned());
            }
            ok
        };
        if !require(
            self.ratio > 0.0 && self.speed > 0.0 && self.accel > 0.0,
            "ratio, speed and acceleration must be > 0",
        ) {
            return out;
        }
        require(
            self.mass_kg >= 0.0 && self.lever_nm >= 0.0 && self.lever_mm > 0.0,
            "mass and lever torque must be >= 0, lever > 0",
        );
        require(self.sweep_deg > 0.0 && self.sweep_deg <= 170.0, "sweep must be 1..170°");
        require(
            speed_value(deg_to_usteps(self.speed, self.ratio)).is_some(),
            "speed is above the protocol limit",
        );
        require(
            accel_value(deg_to_usteps(self.accel, self.ratio)).is_some(),
            "acceleration is above the protocol limit",
        );
        let current_ok = |a: f64| a > 0.0 && a <= 1.41;
        require(
            current_ok(self.run_a) && current_ok(self.hold_a),
            "currents must be 0..1.40 A, hold must not be 0",
        );
        require((1..=100).contains(&self.lifts), "lifts must be 1..100");
        require((-64..=63).contains(&self.sgt), "SGT must be -64..63");
        require(
            !self.stall_stop || self.motor_rps() >= MIN_STALL_MOTOR_RPS,
            &format!(
                "stall stop needs at least {:.1} °/s at this ratio",
                MIN_STALL_MOTOR_RPS * 360.0 / self.ratio
            ),
        );
        out
    }

    /// Commands that configure the driver. SG depends on VM: keep the order.
    ///
    /// The firmware writes SGT only together with arming. Without the stall
    /// stop it is therefore armed and disarmed again while the motor stands
    /// still, so that the recorded readings belong to the SGT in the form.
    fn commands(&self) -> Option<Vec<(Cmd, u16)>> {
        let mut commands = vec![
            (Cmd::Current, current_value(self.run_a, self.hold_a)),
            (Cmd::Speed, speed_value(deg_to_usteps(self.speed, self.ratio))?),
            (Cmd::Accel, accel_value(deg_to_usteps(self.accel, self.ratio))?),
            (Cmd::StallStop, stall_value(true, self.sgt)),
        ];
        if !self.stall_stop {
            commands.push((Cmd::StallStop, stall_value(false, 0)));
        }
        Some(commands)
    }
}

/// One test run. Feed it with frames and call [`LiftRunner::tick`] regularly.
pub struct LiftRunner {
    pub config: LiftConfig,
    pub phase: Phase,
    pub lifts_done: u32,
    pub result: String,
    pub sg_min_lifting: Option<u16>,
    pub supply_max: Option<f64>,
    pub temp_max: Option<f64>,
    /// False once steps were lost.
    pub position_valid: bool,
    /// (seconds, angle, load torque) for the plot.
    pub trace: Vec<[f64; 3]>,
    samples: Vec<String>,
    status: DriverStatus,
    start: i64,
    target: i64,
    began: Instant,
    phase_began: Instant,
    last_status: Instant,
    next_keepalive: Instant,
    at_speed_since: Option<Instant>,
    telemetry: Option<Telemetry>,
}

impl LiftRunner {
    /// Checks everything and starts the test. The present position becomes 0°.
    pub fn start(config: LiftConfig, arm: &mut Arm, now: Instant) -> Result<Self, String> {
        let node = config.node;
        let mut problems = config.problems();
        let status = arm.joints[node].live(now).copied().filter(DriverStatus::comm_ok);
        match &status {
            None => problems.push(format!("J{} does not answer", node + 1)),
            Some(s) if s.fault() => problems.push("driver reports a fault".into()),
            Some(s) if !s.enabled() => problems.push("enable the driver first".into()),
            Some(s) if s.moving() => problems.push("driver is still moving".into()),
            Some(_) => {}
        }
        let (Some(status), Some(commands), true) = (status, config.commands(), problems.is_empty())
        else {
            return Err(problems.join("\n"));
        };

        arm.reserved = Some(node);
        arm.send(node, Cmd::TestMode, 1);
        for (cmd, value) in commands {
            arm.send(node, cmd, value);
        }
        Ok(Self {
            config,
            phase: Phase::Arm,
            lifts_done: 0,
            result: String::new(),
            sg_min_lifting: None,
            supply_max: None,
            temp_max: None,
            position_valid: true,
            trace: Vec::new(),
            samples: Vec::new(),
            status,
            start: i64::from(status.xactual),
            target: i64::from(status.xactual),
            began: now,
            phase_began: now,
            last_status: now,
            next_keepalive: now + KEEPALIVE,
            at_speed_since: None,
            telemetry: None,
        })
    }

    /// True while the test owns the driver.
    pub fn active(&self) -> bool {
        !matches!(self.phase, Phase::Check | Phase::Done)
    }

    /// Commanded output angle above the start, positive while lifting.
    pub fn angle(&self) -> f64 {
        let steps = (i64::from(self.status.xactual) - self.start) * self.config.sign();
        usteps_to_deg(steps as f64, self.config.ratio)
    }

    // --------------------------------------------------------------- inputs

    pub fn on_status(&mut self, status: &DriverStatus, arm: &mut Arm, now: Instant) {
        if !self.active() || status.node != self.config.node {
            return;
        }
        self.status = *status;
        self.last_status = now;
        self.at_speed_since = if status.at_speed() && status.moving() {
            self.at_speed_since.or(Some(now))
        } else {
            None
        };
        self.record(now);

        if self.phase == Phase::Stopping {
            return;
        }
        if !status.comm_ok() {
            self.abort("driver stopped answering", arm, now);
        } else if status.fault() {
            self.position_valid = false;
            let text = format!("driver fault: {}", status.fault_reasons().join(", "));
            self.abort(&text, arm, now);
        } else if !status.enabled() {
            self.position_valid = false;
            self.abort("driver was switched off", arm, now);
        }
    }

    fn record(&mut self, now: Instant) {
        let t = (now - self.began).as_secs_f64();
        let (angle, load) = (self.angle(), self.config.load_nm(self.angle()));
        let tele = self.telemetry;
        self.trace.push([t, angle, load]);
        self.samples.push(format!(
            "{t:.3},{},{},{},{angle:.2},{load:.3},{},{},{},{},{}",
            self.phase.text(),
            self.lifts_done + 1,
            self.status.xactual,
            self.status.sg_result(),
            optional(tele.and_then(|t| t.sg_min()), |v| v.to_string()),
            self.status.cs_actual(),
            optional(tele.and_then(|t| t.supply_v()), |v| format!("{v:.2}")),
            optional(tele.and_then(|t| t.temp_c()), |v| format!("{v:.1}")),
        ));
    }

    pub fn on_telemetry(&mut self, tele: &Telemetry, now: Instant) {
        if !self.active() || tele.node != self.config.node {
            return;
        }
        self.telemetry = Some(*tele);
        let max = |old: Option<f64>, new: Option<f64>| match (old, new) {
            (Some(a), Some(b)) => Some(a.max(b)),
            (a, b) => a.or(b),
        };
        self.supply_max = max(self.supply_max, tele.supply_v());
        self.temp_max = max(self.temp_max, tele.temp_c());
        // A frame covers the 50 ms before it; skip those reaching into a ramp.
        let steady = self
            .at_speed_since
            .is_some_and(|since| now.saturating_duration_since(since).as_secs_f64() > 0.1);
        if let (Phase::Up, true, Some(sg)) = (self.phase, steady, tele.sg_min()) {
            self.sg_min_lifting = Some(self.sg_min_lifting.map_or(sg, |low| low.min(sg)));
        }
    }

    pub fn on_event(&mut self, event: &EventMessage, arm: &mut Arm, now: Instant) {
        if !self.active() {
            return;
        }
        let node = self.config.node;
        let ours = event.detail as usize == node;
        match event.code {
            event::STALL if ours => {
                self.position_valid = false;
                let text = format!("STALL while {} at {:.0}°", self.phase.text(), self.angle());
                self.abort(&text, arm, now);
            }
            event::TEST_TIMEOUT if ours => {
                self.abort("firmware stopped: panel was silent for too long", arm, now);
            }
            event::BAD_CMD
                if [Cmd::TestMode as u8, Cmd::StallStop as u8].contains(&event.detail) =>
            {
                self.abort("firmware is too old for this test, flash the new one", arm, now);
            }
            event::READY if event.detail >> node & 1 == 0 => {
                self.position_valid = false;
                self.abort("controller restarted without this driver", arm, now);
            }
            _ => {}
        }
    }

    /// Advances the test.
    pub fn tick(&mut self, arm: &mut Arm, now: Instant) {
        if !self.active() {
            return;
        }
        let node = self.config.node;
        if now >= self.next_keepalive {
            arm.send(node, Cmd::TestMode, 1);
            self.next_keepalive = now + KEEPALIVE;
        }
        let elapsed = now.saturating_duration_since(self.phase_began).as_secs_f64();

        if self.phase == Phase::Stopping {
            // Disarming the stall stop releases a stalled motor, so it has to
            // wait until the firmware has parked the target and cleared it.
            let s = &self.status;
            let parked = !s.moving() && !s.stall_latched() && !s.stopping();
            if elapsed > 0.2 && parked || elapsed > 3.0 {
                self.release(arm);
                if self.angle().abs() < IDLE_ANGLE_DEG {
                    self.idle_current(arm);
                }
                self.enter(Phase::Done, now);
            }
            return;
        }
        if now.saturating_duration_since(self.last_status).as_secs_f64() > LOST_AFTER_S {
            return self.abort("no status frames, link lost", arm, now);
        }

        let temp = self.telemetry.and_then(|t| t.temp_c()).unwrap_or(0.0);
        let phase = self.phase;
        match phase {
            Phase::Arm if temp > TEMP_START_MAX => {
                let text =
                    format!("chip is at {temp:.0} °C, let it cool below {TEMP_START_MAX:.0} °C");
                self.abort(&text, arm, now);
            }
            Phase::Rest if temp > TEMP_LIFT_MAX => {
                let text = format!("chip reached {temp:.0} °C after {} lift(s)", self.lifts_done);
                self.abort(&text, arm, now);
            }
            Phase::Arm if elapsed >= SETTLE_S => self.go(Phase::Up, arm, now),
            Phase::Up if self.arrived(elapsed, arm, now) => self.enter(Phase::Hold, now),
            Phase::Hold if elapsed >= self.config.hold_s => self.go(Phase::Down, arm, now),
            Phase::Down if self.arrived(elapsed, arm, now) => {
                self.lifts_done += 1;
                self.enter(Phase::Rest, now);
            }
            Phase::Rest if elapsed >= REST_S => {
                if self.lifts_done < self.config.lifts {
                    self.go(Phase::Up, arm, now);
                } else {
                    self.release(arm);
                    self.idle_current(arm);
                    self.enter(Phase::Check, now);
                }
            }
            _ => {}
        }
    }

    /// Soft-stops the motor, which then holds the load where it is.
    pub fn abort(&mut self, reason: &str, arm: &mut Arm, now: Instant) {
        if !self.active() || self.phase == Phase::Stopping {
            return;
        }
        self.result = reason.to_owned();
        arm.stop(self.config.node);
        self.enter(Phase::Stopping, now);
    }

    /// Ends the run at once because the connection is gone.
    pub fn disconnected(&mut self) {
        if self.phase == Phase::Check {
            self.result = "mark not checked".into();
        } else if self.active() {
            if self.result.is_empty() {
                self.result = "disconnected".into();
            }
            self.position_valid = false;
        }
        self.phase = Phase::Done;
    }

    /// Takes the operator's look at the mark, the only proof of no lost steps.
    pub fn confirm(&mut self, on_mark: bool, now: Instant) {
        if self.phase == Phase::Check {
            self.position_valid = on_mark;
            self.result =
                if on_mark { "PASS" } else { "FAIL: steps lost, lever off its mark" }.into();
            self.enter(Phase::Done, now);
        }
    }

    pub fn passed(&self) -> bool {
        self.result == "PASS"
    }

    /// Microsteps back to the start, 0 if that is unknown or not possible now.
    pub fn steps_to_start(&self, status: Option<&DriverStatus>) -> i64 {
        match status {
            Some(s)
                if self.phase == Phase::Done
                    && self.position_valid
                    && s.enabled()
                    && !s.moving()
                    && !s.fault() =>
            {
                self.start - i64::from(s.xactual)
            }
            _ => 0,
        }
    }

    // -------------------------------------------------------------- helpers

    fn enter(&mut self, phase: Phase, now: Instant) {
        self.phase = phase;
        self.phase_began = now;
        self.at_speed_since = None;
    }

    fn go(&mut self, phase: Phase, arm: &mut Arm, now: Instant) {
        let up = if phase == Phase::Up { 1 } else { -1 };
        let steps = self.config.sign() * up * self.config.steps();
        match arm.move_steps(self.config.node, steps, now) {
            Ok(()) => {
                self.target += steps;
                self.enter(phase, now);
            }
            Err(e) => self.abort(&format!("move was refused: {e}"), arm, now),
        }
    }

    fn arrived(&mut self, elapsed: f64, arm: &mut Arm, now: Instant) -> bool {
        if !self.status.moving() && i64::from(self.status.xactual) == self.target {
            return true;
        }
        if elapsed > self.config.move_time() * 1.2 + 2.0 {
            self.abort(&format!("{} took too long", self.phase.text()), arm, now);
        }
        false
    }

    fn release(&self, arm: &mut Arm) {
        arm.send(self.config.node, Cmd::StallStop, stall_value(false, 0));
        arm.send(self.config.node, Cmd::TestMode, 0);
        arm.reserved = None;
    }

    /// Lowers the hold current; the run current stays for the way back.
    fn idle_current(&self, arm: &mut Arm) {
        let hold = IDLE_HOLD_A.min(self.config.hold_a);
        arm.send(self.config.node, Cmd::Current, current_value(self.config.run_a, hold));
    }

    // ------------------------------------------------------------ recording

    /// Writes the samples and appends one line to `summary.csv`.
    ///
    /// `stamp` is the local time as `YYYY-MM-DD_HH-MM-SS`.
    pub fn save(&self, folder: &Path, stamp: &str) -> std::io::Result<PathBuf> {
        std::fs::create_dir_all(folder)?;
        let c = &self.config;
        let name = format!("{stamp}_{:.1}Nm.csv", c.peak_nm());
        let path = folder.join(&name);
        let mut file = std::io::BufWriter::new(std::fs::File::create(&path)?);
        writeln!(file, "{SAMPLE_HEADER}")?;
        for sample in &self.samples {
            writeln!(file, "{sample}")?;
        }
        file.flush()?;

        let summary = folder.join("summary.csv");
        let new = !summary.exists();
        let mut file = std::fs::OpenOptions::new().create(true).append(true).open(summary)?;
        if new {
            writeln!(file, "{SUMMARY_HEADER}")?;
        }
        writeln!(
            file,
            "{stamp},J{},{},{},{},{:.2},{},{},{},{},{},{},{},{},{},{},{},{},\"{}\",{name}",
            c.node + 1,
            c.ratio,
            c.mass_kg,
            c.lever_mm,
            c.peak_nm(),
            c.speed,
            c.accel,
            c.run_a,
            c.hold_a,
            c.sweep_deg,
            u8::from(c.stall_stop),
            c.sgt,
            self.lifts_done,
            c.lifts,
            optional(self.sg_min_lifting, |v| v.to_string()),
            optional(self.supply_max, |v| format!("{v:.1}")),
            optional(self.temp_max, |v| format!("{v:.0}")),
            self.result.replace('"', "'"),
        )?;
        Ok(path)
    }
}

fn optional<T>(value: Option<T>, format: impl Fn(T) -> String) -> String {
    value.map(format).unwrap_or_default()
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::arm::JointConfig;
    use usb_lib::protocol::{Frame, FrameParser};
    use usb_lib::sim::SimulatedArm;

    /// Runs a test against the simulated arm, faster than real time.
    fn run(config: LiftConfig, sim: &mut SimulatedArm, stop_at: Option<f64>) -> (LiftRunner, Arm) {
        let mut arm = Arm::new(JointConfig::defaults());
        let mut parser = FrameParser::default();
        let mut now = Instant::now();
        let mut runner: Option<LiftRunner> = None;
        for _ in 0..20_000 {
            now += Duration::from_millis(10);
            for frame in parser.feed(&sim.tick(0.01)) {
                match frame {
                    Frame::Status(mut s) => {
                        s.received = now;
                        arm.on_status(s);
                        if let Some(r) = &mut runner {
                            r.on_status(&s, &mut arm, now);
                        }
                    }
                    Frame::Event(e) => {
                        arm.on_event(&e);
                        if let Some(r) = &mut runner {
                            r.on_event(&e, &mut arm, now);
                        }
                    }
                    Frame::Telemetry(t) => {
                        if let Some(r) = &mut runner {
                            r.on_telemetry(&t, now);
                        }
                    }
                }
            }
            arm.tick(now);
            match &mut runner {
                None if arm.joints[0].status.is_some() => {
                    runner = Some(LiftRunner::start(config.clone(), &mut arm, now).unwrap());
                }
                Some(r) => {
                    if stop_at.is_some_and(|angle| r.angle() >= angle) {
                        r.abort("stopped by operator", &mut arm, now);
                    }
                    r.tick(&mut arm, now);
                }
                None => {}
            }
            for command in arm.outbox.drain(..) {
                sim.write(&command.encode());
            }
            if runner.as_ref().is_some_and(|r| !r.active()) {
                break;
            }
        }
        (runner.unwrap(), arm)
    }

    #[test]
    fn complete_run_returns_to_the_start() {
        for up_negative in [false, true] {
            let config = LiftConfig { lifts: 2, up_negative, ..Default::default() };
            let (mut runner, arm) = run(config, &mut SimulatedArm::default(), None);
            assert_eq!((runner.phase, runner.lifts_done), (Phase::Check, 2), "{}", runner.result);
            assert!(runner.angle().abs() < 1e-9);
            assert_eq!(runner.sg_min_lifting, Some(250));
            assert_eq!(arm.reserved, None);
            let highest = runner.trace.iter().map(|s| s[1]).fold(0.0, f64::max);
            assert!((highest - 110.0).abs() < 0.01);
            runner.confirm(true, Instant::now());
            assert!(runner.passed());
        }
    }

    #[test]
    fn stall_ends_the_run_and_invalidates_the_position() {
        let mut sim = SimulatedArm::default();
        sim.stall_after = Some(deg_to_usteps(60.0, 25.0));
        let config = LiftConfig { stall_stop: true, ..Default::default() };
        let (runner, _) = run(config, &mut sim, None);
        assert_eq!(runner.phase, Phase::Done);
        assert!(runner.result.starts_with("STALL while lifting at 60"), "{}", runner.result);
        assert!(!runner.position_valid);
    }

    #[test]
    fn stop_keeps_the_way_back() {
        let (runner, arm) = run(LiftConfig::default(), &mut SimulatedArm::default(), Some(40.0));
        assert_eq!(runner.result, "stopped by operator");
        let status = arm.joints[2].status.unwrap();
        assert_eq!(runner.steps_to_start(Some(&status)), -i64::from(status.xactual));
        assert!(status.xactual > 0);
    }

    #[test]
    fn bad_settings_are_named() {
        let config = LiftConfig { stall_stop: true, speed: 5.0, lifts: 0, ..Default::default() };
        assert_eq!(config.problems().len(), 2);
    }

    #[test]
    fn files_have_as_many_columns_as_their_header() {
        let (mut runner, _) = run(
            LiftConfig { lifts: 1, ..Default::default() },
            &mut SimulatedArm::default(),
            None,
        );
        runner.confirm(true, Instant::now());
        let folder = std::env::temp_dir().join(format!("lift_{}", std::process::id()));
        let path = runner.save(&folder, "2026-01-01_00-00-00").unwrap();
        for file in [path, folder.join("summary.csv")] {
            let text = std::fs::read_to_string(file).unwrap();
            let columns = |line: &str| line.matches(',').count();
            let header = columns(text.lines().next().unwrap());
            assert!(text.lines().count() > 1);
            assert!(text.lines().all(|l| columns(l) == header));
        }
        std::fs::remove_dir_all(folder).unwrap();
    }
}
