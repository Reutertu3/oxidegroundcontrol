//! Gamepad input sent to the vehicle as MANUAL_CONTROL, with mode-2 stick mapping.

use gilrs::{Axis, Button, Gilrs};
use mavlink::dialects::ardupilotmega::{self as apm, MavMessage};
use serde::{Deserialize, Serialize};

/// The gamepad buttons in the order of their bits in `Sticks::buttons` and in MANUAL_CONTROL.buttons.
pub const BUTTONS: [(Button, &str); 16] = [
    (Button::South, "A / Cross"),
    (Button::East, "B / Circle"),
    (Button::West, "X / Square"),
    (Button::North, "Y / Triangle"),
    (Button::LeftTrigger, "Left bumper"),
    (Button::RightTrigger, "Right bumper"),
    (Button::LeftTrigger2, "Left trigger"),
    (Button::RightTrigger2, "Right trigger"),
    (Button::Select, "Select / Back"),
    (Button::Start, "Start"),
    (Button::Mode, "Home"),
    (Button::LeftThumb, "Left stick press"),
    (Button::RightThumb, "Right stick press"),
    (Button::DPadUp, "D-pad up"),
    (Button::DPadDown, "D-pad down"),
    (Button::DPadLeft, "D-pad left"),
];

/// What a gamepad button does when it is pressed.
#[derive(Clone, PartialEq, Eq, Debug, Default, Serialize, Deserialize)]
pub enum ButtonAction {
    #[default]
    Nothing,
    Arm,
    Disarm,
    Land,
    Return,
    StartMission,
    Photo,
    StartVideo,
    StopVideo,
    /// A flight mode by its name in the mode list of the vehicle.
    Mode(String),
}

impl ButtonAction {
    pub const FIXED: [Self; 9] = [
        Self::Nothing,
        Self::Arm,
        Self::Disarm,
        Self::Land,
        Self::Return,
        Self::StartMission,
        Self::Photo,
        Self::StartVideo,
        Self::StopVideo,
    ];

    pub fn label(&self) -> String {
        match self {
            Self::Nothing => "Nothing".into(),
            Self::Arm => "Arm".into(),
            Self::Disarm => "Disarm".into(),
            Self::Land => "Land".into(),
            Self::Return => "Return".into(),
            Self::StartMission => "Start mission".into(),
            Self::Photo => "Take a photo".into(),
            Self::StartVideo => "Start video recording".into(),
            Self::StopVideo => "Stop video recording".into(),
            Self::Mode(name) => format!("Mode {name}"),
        }
    }
}

/// The buttons that changed from released to pressed.
pub fn pressed(before: u16, now: u16) -> impl Iterator<Item = usize> {
    (0..16).filter(move |i| now & !before & (1 << i) != 0)
}

/// Sticks in MANUAL_CONTROL order, each -1..1: pitch, roll, throttle, yaw.
#[derive(Clone, Copy, Default, PartialEq, Debug)]
pub struct Sticks {
    pub pitch: f32,
    pub roll: f32,
    pub throttle: f32,
    pub yaw: f32,
    /// Bit i: button i of [`BUTTONS`] is pressed.
    pub buttons: u16,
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
            buttons: self.buttons,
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
            buttons: BUTTONS
                .iter()
                .enumerate()
                .filter(|(_, (b, _))| pad.is_pressed(*b))
                .fold(0, |bits, (i, _)| bits | 1 << i),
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
            buttons: 0b101,
        };
        let MavMessage::MANUAL_CONTROL(m) = s.to_message(3) else {
            panic!()
        };
        assert_eq!(
            (m.x, m.y, m.z, m.r, m.target, m.buttons),
            (1000, -500, 0, 1000, 3, 0b101)
        );
    }

    #[test]
    fn only_new_presses_count() {
        assert_eq!(pressed(0b0011, 0b0110).collect::<Vec<_>>(), [2]);
        assert_eq!(pressed(0b1111, 0b1111).count(), 0);
        assert_eq!(pressed(0, 1 << 15).collect::<Vec<_>>(), [15]);
    }
}
