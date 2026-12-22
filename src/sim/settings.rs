use super::CARGO_KG;
use serde::{Deserialize, Serialize};

/// Only the six single-factor variations from the existing protocol.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash, Serialize, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum Scene {
    #[default]
    Plain,
    #[serde(rename = "tilt-")]
    TiltMinus,
    #[serde(rename = "tilt+")]
    TiltPlus,
    #[serde(rename = "grip-")]
    GripMinus,
    #[serde(rename = "grip+")]
    GripPlus,
    Light,
    Heavy,
}

impl std::str::FromStr for Scene {
    type Err = String;

    fn from_str(s: &str) -> Result<Self, Self::Err> {
        let value = serde::de::value::StrDeserializer::<serde::de::value::Error>::new(s);
        Self::deserialize(value).map_err(|e| e.to_string())
    }
}

impl Scene {
    pub(super) fn tilt(self) -> Option<f64> {
        match self {
            Self::TiltMinus => Some(-2_f64.to_radians()),
            Self::TiltPlus => Some(2_f64.to_radians()),
            _ => None,
        }
    }

    pub(super) fn friction(self) -> f64 {
        match self {
            Self::GripMinus => 0.9,
            Self::GripPlus => 1.1,
            _ => 1.0,
        }
    }

    pub(super) fn payload(self) -> f64 {
        match self {
            Self::Light => 0.9,
            Self::Heavy => 1.1,
            _ => CARGO_KG,
        }
    }
}

/// Timings are opt-in so the default result has no wall-clock fields.
#[derive(Clone, Copy, Debug)]
pub struct Evaluation {
    pub(super) hz: usize,
    pub scene: Scene,
    pub record: bool,
    pub timings: bool,
}

impl Evaluation {
    pub fn new(hz: usize) -> Result<Self, String> {
        if !matches!(hz, 480 | 960 | 1920) {
            return Err("--hz must be 480, 960 or 1920 for plain.1".into());
        }
        Ok(Self {
            hz,
            scene: Scene::Plain,
            record: false,
            timings: false,
        })
    }

    pub fn hz(&self) -> usize {
        self.hz
    }
}

/// Powered evaluation mode matching `plain.1` control variants.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum ControlMode<'a> {
    #[default]
    On,
    First,
    Second,
    Tape(&'a [u64]),
}

impl ControlMode<'_> {
    pub(super) fn as_str(self) -> &'static str {
        match self {
            Self::On => "on",
            Self::First => "first",
            Self::Second => "second",
            Self::Tape(_) => "tape",
        }
    }
}
