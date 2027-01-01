//! Conversions between degrees, amps and register values.

/// 1.8° steppers with 256 microsteps.
pub const USTEPS_PER_MOTOR_REV: f64 = 200.0 * 256.0;

/// Nominal clock of the TMC5240. The real one is 11.9..13.2 MHz per chip, so
/// speeds can be off by up to 5 %.
pub const F_CLK_HZ: f64 = 12.5e6;

/// RMS current at CS = 31, as the firmware sets it up for the CU command.
pub const FULL_SCALE_A: f64 = 1.4025;

/// The VM command carries VMAX divided by this.
pub const VMAX_SCALE: f64 = 8.0;

/// Nearest current scale (0..31) for an RMS current.
pub fn amps_to_cs(amps: f64) -> u16 {
    (amps / FULL_SCALE_A * 32.0 - 1.0).round().clamp(0.0, 31.0) as u16
}

pub fn cs_to_amps(cs: u16) -> f64 {
    FULL_SCALE_A * f64::from(cs + 1) / 32.0
}

/// Payload of a CU command.
pub fn current_value(run_a: f64, hold_a: f64) -> u16 {
    amps_to_cs(run_a) | amps_to_cs(hold_a) << 8
}

/// Payload of a VM command, `None` if the speed does not fit.
pub fn speed_value(usteps_per_s: f64) -> Option<u16> {
    let vmax = (usteps_per_s * (1u64 << 24) as f64 / F_CLK_HZ).round();
    to_u16(vmax / VMAX_SCALE)
}

/// Payload of an AC command, `None` if the acceleration does not fit.
pub fn accel_value(usteps_per_s2: f64) -> Option<u16> {
    to_u16(usteps_per_s2 * (1u64 << 42) as f64 / (F_CLK_HZ * F_CLK_HZ))
}

/// Payload of an SG command. SGT goes from -64 (sensitive) to 63.
pub fn stall_value(armed: bool, sgt: i32) -> u16 {
    (sgt & 0x7F) as u16 | if armed { 0x80 } else { 0 }
}

fn to_u16(value: f64) -> Option<u16> {
    let value = value.round().max(1.0);
    (value <= f64::from(u16::MAX)).then_some(value as u16)
}

/// Degrees at the gearbox output to microsteps of the motor.
pub fn deg_to_usteps(degrees: f64, ratio: f64) -> f64 {
    degrees / 360.0 * ratio * USTEPS_PER_MOTOR_REV
}

pub fn usteps_to_deg(usteps: f64, ratio: f64) -> f64 {
    usteps / USTEPS_PER_MOTOR_REV / ratio * 360.0
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn same_values_as_the_python_panel() {
        // speed_value / accel_value / amps_to_cs of Gui/robot_link.py
        let usteps = deg_to_usteps(30.0, 25.0);
        assert_eq!(speed_value(usteps), Some(17896));
        assert_eq!(accel_value(deg_to_usteps(60.0, 25.0)), Some(6005));
        assert_eq!(current_value(1.40, 0.5), 2591);
        assert_eq!(stall_value(true, -5), 251);
        assert_eq!(speed_value(1e9), None);
    }
}
