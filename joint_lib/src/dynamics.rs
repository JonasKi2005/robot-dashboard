//! Torque in every joint, calculated from the masses and the motion of the arm.
//!
//! Units are metres, kilograms, radians and newton metres. The z axis of the
//! base points up. Angles count around the axes of the URDF.
//!
//! The result is what the gearbox output has to deliver: it carries the weight
//! and accelerates the links. Friction and the inertia of the motor itself are
//! not included, and nothing here is measured.

use glam::{DMat3, DVec3};

pub const GRAVITY: f64 = 9.81;

/// A link together with the joint that connects it to its parent.
#[derive(Debug, Clone)]
pub struct Body {
    /// Index of the body this one is attached to, `None` for the base.
    /// Parents have to come before their children.
    pub parent: Option<usize>,
    /// Pose of the joint in the frame of the parent.
    pub position: DVec3,
    pub rotation: DMat3,
    pub joint: JointKind,
    pub mass: f64,
    /// Centre of mass in the frame of this link.
    pub center: DVec3,
    /// Inertia about the centre of mass.
    pub inertia: DMat3,
}

/// `index` is the place of the joint in the list of angles.
#[derive(Debug, Clone, Copy)]
pub enum JointKind {
    Fixed,
    Turns { index: usize, axis: DVec3 },
    Slides { index: usize, axis: DVec3 },
}

/// Angle, speed and acceleration of one joint.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct Motion {
    pub angle: f64,
    pub speed: f64,
    pub accel: f64,
}

impl Motion {
    pub fn at_rest(angle: f64) -> Self {
        Self { angle, ..Default::default() }
    }
}

/// A weight at the tool.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct Payload {
    pub mass: f64,
    /// Distance from the tool flange along its z axis.
    pub distance: f64,
}

/// The joint that is loaded most, compared with its limit.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Overload {
    pub joint: usize,
    pub torque: f64,
    pub limit: f64,
}

#[derive(Debug, Clone, Default)]
pub struct Dynamics {
    bodies: Vec<Body>,
    joints: usize,
    /// The body that carries the payload.
    tool: usize,
}

/// Position and motion of a body in the base frame.
struct State {
    rotation: DMat3,
    position: DVec3,
    spin: DVec3,
    spin_accel: DVec3,
    accel: DVec3,
    axis: DVec3,
}

impl Dynamics {
    /// Returns `None` if no moving link has a mass, so that nothing can be calculated.
    pub fn new(bodies: Vec<Body>, tool: usize) -> Option<Self> {
        let ordered = bodies.iter().enumerate().all(|(i, b)| b.parent.is_none_or(|p| p < i));
        let heavy = bodies.iter().any(|b| b.parent.is_some() && b.mass > 0.0);
        if !ordered || !heavy || tool >= bodies.len() {
            return None;
        }
        let joints = bodies
            .iter()
            .filter_map(|b| match b.joint {
                JointKind::Fixed => None,
                JointKind::Turns { index, .. } | JointKind::Slides { index, .. } => Some(index + 1),
            })
            .max()
            .unwrap_or(0);
        Some(Self { bodies, joints, tool })
    }

    /// Torque of every joint for the given motion. Joints without one rest at 0.
    ///
    /// Recursive Newton-Euler: motion from the base outwards, forces back inwards.
    pub fn torques(&self, motion: &[Motion], payload: Payload) -> Vec<f64> {
        let mut states: Vec<State> = Vec::with_capacity(self.bodies.len());
        // Force on each body, and its moment about the origin of the body
        let mut loads = Vec::with_capacity(self.bodies.len());
        for (i, body) in self.bodies.iter().enumerate() {
            let state = self.state(body, body.parent.map(|p| &states[p]), motion);
            let center = state.rotation * body.center;
            let inertia = state.rotation * body.inertia * state.rotation.transpose();
            let mut force = body.mass * state.accel_at(center);
            let mut moment = center.cross(force)
                + inertia * state.spin_accel
                + state.spin.cross(inertia * state.spin);
            if i == self.tool && payload.mass > 0.0 {
                let arm = state.rotation * DVec3::Z * payload.distance;
                let weight = payload.mass * state.accel_at(arm);
                force += weight;
                moment += arm.cross(weight);
            }
            loads.push((force, moment));
            states.push(state);
        }

        let mut torques = vec![0.0; self.joints];
        for i in (0..self.bodies.len()).rev() {
            let (force, moment) = loads[i];
            match self.bodies[i].joint {
                JointKind::Fixed => {}
                JointKind::Turns { index, .. } => torques[index] = moment.dot(states[i].axis),
                JointKind::Slides { index, .. } => torques[index] = force.dot(states[i].axis),
            }
            if let Some(parent) = self.bodies[i].parent {
                let arm = states[i].position - states[parent].position;
                loads[parent].0 += force;
                loads[parent].1 += moment + arm.cross(force);
            }
        }
        torques
    }

    /// Torque needed to hold a pose without moving.
    pub fn holding_torques(&self, angles: &[f64], payload: Payload) -> Vec<f64> {
        let motion: Vec<Motion> = angles.iter().copied().map(Motion::at_rest).collect();
        self.torques(&motion, payload)
    }

    /// Checks a pose or a motion against the torque limits of the joints.
    ///
    /// Meant for the inverse kinematics: a solution that returns an error here
    /// asks too much of the joint named in it.
    pub fn check(
        &self,
        motion: &[Motion],
        payload: Payload,
        limits: &[f64],
    ) -> Result<(), Overload> {
        let worst = self
            .torques(motion, payload)
            .into_iter()
            .zip(limits)
            .enumerate()
            .map(|(joint, (torque, &limit))| Overload { joint, torque, limit })
            .filter(|o| o.torque.abs() > o.limit)
            .max_by(|a, b| {
                (a.torque.abs() / a.limit).total_cmp(&(b.torque.abs() / b.limit))
            });
        worst.map_or(Ok(()), Err)
    }

    fn state(&self, body: &Body, parent: Option<&State>, motion: &[Motion]) -> State {
        // Gravity acts like a base that accelerates upwards.
        let base = State {
            rotation: DMat3::IDENTITY,
            position: DVec3::ZERO,
            spin: DVec3::ZERO,
            spin_accel: DVec3::ZERO,
            accel: DVec3::Z * GRAVITY,
            axis: DVec3::Z,
        };
        let parent = parent.unwrap_or(&base);
        let at = |index: usize| motion.get(index).copied().unwrap_or_default();
        let frame = parent.rotation * body.rotation;
        let mut arm = parent.rotation * body.position;
        let mut state = State {
            rotation: frame,
            position: DVec3::ZERO,
            spin: parent.spin,
            spin_accel: parent.spin_accel,
            accel: DVec3::ZERO,
            axis: DVec3::Z,
        };
        let mut sliding = DVec3::ZERO;
        match body.joint {
            JointKind::Fixed => {}
            JointKind::Turns { index, axis } => {
                let m = at(index);
                state.axis = frame * axis;
                state.rotation = frame * DMat3::from_axis_angle(axis, m.angle);
                state.spin += state.axis * m.speed;
                state.spin_accel +=
                    parent.spin.cross(state.axis) * m.speed + state.axis * m.accel;
            }
            JointKind::Slides { index, axis } => {
                let m = at(index);
                state.axis = frame * axis;
                arm += state.axis * m.angle;
                sliding = 2.0 * parent.spin.cross(state.axis) * m.speed + state.axis * m.accel;
            }
        }
        state.position = parent.position + arm;
        state.accel = parent.accel_at(arm) + sliding;
        state
    }
}

impl State {
    /// Acceleration of a point that is fixed to the body.
    fn accel_at(&self, arm: DVec3) -> DVec3 {
        self.accel + self.spin_accel.cross(arm) + self.spin.cross(self.spin.cross(arm))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn turning(parent: usize, position: DVec3, index: usize, axis: DVec3) -> Body {
        Body {
            parent: Some(parent),
            position,
            rotation: DMat3::IDENTITY,
            joint: JointKind::Turns { index, axis },
            mass: 2.0,
            center: DVec3::Z * 0.5,
            inertia: DMat3::ZERO,
        }
    }

    fn base() -> Body {
        Body { parent: None, joint: JointKind::Fixed, ..turning(0, DVec3::ZERO, 0, DVec3::Z) }
    }

    fn near(a: f64, b: f64) {
        assert!((a - b).abs() < 1e-9, "{a} is not {b}");
    }

    #[test]
    fn pendulum() {
        let arm = Dynamics::new(vec![base(), turning(0, DVec3::ZERO, 0, DVec3::X)], 1).unwrap();
        let quarter = std::f64::consts::FRAC_PI_2;
        let none = Payload::default();
        near(arm.holding_torques(&[0.0], none)[0], 0.0);
        // +90° about x tips the link to -y; the motor has to pull it back
        near(arm.holding_torques(&[quarter], none)[0], -2.0 * GRAVITY * 0.5);
        let payload = Payload { mass: 1.0, distance: 0.8 };
        near(arm.holding_torques(&[quarter], payload)[0], -GRAVITY * 1.8);
        // m r² of the point mass
        let push = Motion { accel: 3.0, ..Default::default() };
        near(arm.torques(&[push], none)[0], 2.0 * 0.25 * 3.0);
    }

    #[test]
    fn spinning_the_base_pulls_the_arm_outwards() {
        let bodies = vec![
            base(),
            turning(0, DVec3::ZERO, 0, DVec3::Z),
            turning(1, DVec3::ZERO, 1, DVec3::X),
        ];
        let arm = Dynamics::new(bodies, 2).unwrap();
        let tilt: f64 = 0.7;
        let motion = [Motion { speed: 4.0, ..Default::default() }, Motion::at_rest(tilt)];
        let torque = arm.torques(&motion, Payload::default())[1];
        let (sin, cos) = tilt.sin_cos();
        near(torque, -2.0 * 0.5 * sin * (GRAVITY + 16.0 * 0.5 * cos));
    }

    #[test]
    fn the_worst_joint_is_reported() {
        let bodies =
            vec![base(), turning(0, DVec3::ZERO, 0, DVec3::X), turning(1, DVec3::Z, 1, DVec3::X)];
        let arm = Dynamics::new(bodies, 2).unwrap();
        let pose = [Motion::at_rest(std::f64::consts::FRAC_PI_2), Motion::default()];
        let check = |limits: [f64; 2]| arm.check(&pose, Payload::default(), &limits);
        assert_eq!(check([40.0, 10.0]), Ok(()));
        assert_eq!(check([30.0, 1.0]).unwrap_err().joint, 1);
        assert_eq!(check([1.0, 9.0]).unwrap_err().joint, 0);
    }

    #[test]
    fn a_model_without_masses_is_refused() {
        let empty = Body { mass: 0.0, ..turning(0, DVec3::ZERO, 0, DVec3::X) };
        assert!(Dynamics::new(vec![base(), empty], 1).is_none());
    }
}
