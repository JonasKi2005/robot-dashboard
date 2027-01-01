//! Settings that survive a restart. The board itself stores nothing.

use std::path::{Path, PathBuf};

use joint_lib::arm::JointConfig;
use joint_lib::lift::LiftConfig;
use serde::{Deserialize, Serialize};
use usb_lib::protocol::DRV_COUNT;

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct Settings {
    pub joints: [JointConfig; DRV_COUNT],
    pub lift: LiftConfig,
    pub check_limits: bool,
    /// Weight at the tool flange in kg and its distance from the flange in mm.
    pub payload_kg: f64,
    pub payload_mm: f64,
    /// Own URDF file, `None` for the one that comes with the dashboard.
    pub urdf: Option<PathBuf>,
    /// Name of the device used last.
    pub device: Option<String>,
}

impl Default for Settings {
    fn default() -> Self {
        Self {
            joints: JointConfig::defaults(),
            lift: LiftConfig::default(),
            check_limits: true,
            payload_kg: 0.0,
            payload_mm: 0.0,
            urdf: None,
            device: None,
        }
    }
}

/// The `robot-dashboard` folder this program was built in.
pub fn project_dir() -> &'static Path {
    Path::new(env!("CARGO_MANIFEST_DIR")).parent().expect("the crate lies in the workspace")
}

fn file() -> PathBuf {
    project_dir().join("dashboard_settings.json")
}

impl Settings {
    /// Reads the file. The text says what went wrong, if anything did.
    pub fn load() -> (Self, Option<String>) {
        let text = match std::fs::read_to_string(file()) {
            Ok(text) => text,
            Err(e) if e.kind() == std::io::ErrorKind::NotFound => return (Self::default(), None),
            Err(e) => return (Self::default(), Some(format!("cannot read the settings: {e}"))),
        };
        match serde_json::from_str::<Self>(&text) {
            Ok(mut settings) => {
                // Files from before the torque display have no limits yet.
                for (joint, default) in settings.joints.iter_mut().zip(JointConfig::defaults()) {
                    if joint.max_nm <= 0.0 {
                        joint.max_nm = default.max_nm;
                    }
                }
                (settings, None)
            }
            Err(e) => (Self::default(), Some(format!("settings ignored, defaults used: {e}"))),
        }
    }

    pub fn save(&self) -> std::io::Result<()> {
        std::fs::write(file(), serde_json::to_string_pretty(self)?)
    }
}
