//! Gamepad input sent to the vehicle as MANUAL_CONTROL, with mode-2 stick mapping.

use gilrs::{Axis, Gilrs};
use mavlink::dialects::ardupilotmega::{self as apm, MavMessage};

/// Sticks in MANUAL_CONTROL order, each -1..1: pitch, roll, throttle, yaw.
#[derive(Clone, Copy, Default, PartialEq, Debug)]
pub struct Sticks {
    pub pitch: f32,
    pub roll: f32,
    pub throttle: f32,
    pub yaw: f32,
}

impl Sticks {
    pub fn to_message(self, target: u8) -> MavMessage {
        let scale = |v: f32| (v.clamp(-1.0, 1.0) * 1000.0).round() as i16;
        MavMessage::MANUAL_CONTROL(apm::MANUAL_CONTROL_DATA {
            x: scale(self.pitch),
            y: scale(self.roll),
            // Throttle is 0..1000 with the stick down at 0.
            z: scale((self.throttle + 1.0) / 2.0),
            r: scale(self.yaw),
            buttons: 0,
            target,
            ..Default::default()
        })
    }
}

pub struct Joystick {
    gilrs: Gilrs,
}

impl Joystick {
    pub fn open() -> Option<Self> {
        Gilrs::new().ok().map(|gilrs| Self { gilrs })
    }

    /// The first connected gamepad's name and stick positions.
    pub fn poll(&mut self) -> Option<(String, Sticks)> {
        while self.gilrs.next_event().is_some() {}
        let (_, pad) = self.gilrs.gamepads().find(|(_, p)| p.is_connected())?;
        let axis = |a| pad.axis_data(a).map_or(0.0, |d| d.value());
        let sticks = Sticks {
            pitch: axis(Axis::RightStickY),
            roll: axis(Axis::RightStickX),
            throttle: axis(Axis::LeftStickY),
            yaw: axis(Axis::LeftStickX),
        };
        Some((pad.name().to_string(), sticks))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn sticks_map_to_manual_control_ranges() {
        let s = Sticks {
            pitch: 1.0,
            roll: -0.5,
            throttle: -1.0,
            yaw: 2.0,
        };
        let MavMessage::MANUAL_CONTROL(m) = s.to_message(3) else {
            panic!()
        };
        assert_eq!((m.x, m.y, m.z, m.r, m.target), (1000, -500, 0, 1000, 3));
    }
}
