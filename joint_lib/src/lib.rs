//! The arm seen as joints: units, limits, moves and the lift test.
//!
//! Nothing in here touches USB or the GUI. Commands are collected in
//! [`arm::Arm::outbox`] and whoever owns the connection sends them.

pub mod arm;
pub mod dynamics;
pub mod lift;
pub mod units;
