use std::mem;

/// Events that can be emitted by the SSC's "measurement" sensors
#[derive(Clone, Debug)]
pub enum Event {
    /// Accelerometer events measure the acceleration in a particular direction
    /// in units of meters per second. It is generally used to determine which
    /// direction is "down" due to the accelerating force of gravity.
    Accelerometer(AxisData),
    /// Gyro events measure the angular velocity in rads per second.
    Gyro(AxisData),
}

impl Event {
    /// Whether two events are the same sensor type, ignoring payload data
    pub fn variant_eq(&self, other: &Self) -> bool {
        mem::discriminant(self) == mem::discriminant(other)
    }
}

/// AxisData represents the state of the accelerometer or gyro (x, y, z) values
#[derive(Clone, Debug, Default)]
pub struct AxisData {
    pub roll: f64,
    pub pitch: f64,
    pub yaw: f64,
}

/// Rotates sensor axes into the device frame. Each row gives one output
/// axis as a weighted sum of the sensor's x, y and z.
#[derive(Clone, Debug, PartialEq)]
pub struct MountMatrix {
    pub x: [f64; 3],
    pub y: [f64; 3],
    pub z: [f64; 3],
}

impl Default for MountMatrix {
    fn default() -> Self {
        Self {
            x: [1.0, 0.0, 0.0],
            y: [0.0, 1.0, 0.0],
            z: [0.0, 0.0, 1.0],
        }
    }
}
