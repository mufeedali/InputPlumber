use std::{collections::HashSet, error::Error, fmt::Debug};

use crate::{
    config::ImuConfig,
    drivers::ssc::{
        driver::Driver,
        event::{AxisData, Event, MountMatrix},
    },
    input::{
        capability::{Capability, Source},
        event::{native::NativeEvent, value::InputValue},
        source::{EventCapability, InputError, OutputError, SourceInputDevice, SourceOutputDevice},
    },
    udev::device::UdevDevice,
};

pub struct SscImu {
    driver: Driver,
}

impl SscImu {
    pub fn new(
        _device_info: UdevDevice,
        imu_config: Option<ImuConfig>,
    ) -> Result<Self, Box<dyn Error + Send + Sync>> {
        let imu = imu_config.as_ref();
        let mount_matrix = imu
            .and_then(|c| c.mount_matrix.as_ref())
            .map(|m| MountMatrix {
                x: m.x,
                y: m.y,
                z: m.z,
            });
        let mount_matrix = match env_mount_correction() {
            Some(c) => Some(compose(&mount_matrix.unwrap_or_default(), &c)),
            None => mount_matrix,
        };
        let sample_rate = imu.and_then(|c| c.sample_rate);
        let accel_correction = imu.and_then(|c| c.accel_correction).unwrap_or(1.0);
        let gyro_correction = imu.and_then(|c| c.gyro_correction).unwrap_or(1.0);
        let gyro_auto_calibration = imu.and_then(|c| c.gyro_auto_calibration).unwrap_or(false);

        let driver = Driver::new(
            mount_matrix,
            sample_rate,
            accel_correction,
            gyro_correction,
            gyro_auto_calibration,
        )?;

        Ok(Self { driver })
    }
}

impl SourceInputDevice for SscImu {
    /// Poll the given input device for input events
    fn poll(&mut self) -> Result<Vec<NativeEvent>, InputError> {
        let events = self.driver.poll()?;
        Ok(translate_events(events))
    }

    /// Returns the possible input events this device is capable of emitting
    fn get_capabilities(&self) -> Result<Vec<Capability>, InputError> {
        Ok(CAPABILITIES.into())
    }

    fn update_event_filter(&mut self, events: HashSet<Capability>) -> Result<(), InputError> {
        let filtered = events
            .iter()
            .filter_map(EventCapability::from_capability)
            .collect();
        self.driver.update_filtered_events(filtered);
        Ok(())
    }

    fn get_default_event_filter(&self) -> Result<HashSet<Capability>, InputError> {
        let filtered_events = self.driver.get_default_event_filter()?;
        Ok(filtered_events
            .into_iter()
            .map(|e| e.to_capability())
            .collect())
    }
}

impl SourceOutputDevice for SscImu {
    fn suspend(&mut self) -> Result<(), OutputError> {
        self.driver.suspend();
        Ok(())
    }

    fn resume(&mut self) -> Result<(), OutputError> {
        self.driver.resume();
        Ok(())
    }
}

impl Debug for SscImu {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("SscImu").finish()
    }
}

// SAFETY: Mark this struct as thread-safe as it will only ever be called from
// a single thread.
unsafe impl Send for SscImu {}

const MOUNT_CORRECTION_ENV: &str = "INPUTPLUMBER_SSC_MOUNT_CORRECTION";

fn env_mount_correction() -> Option<MountMatrix> {
    let value = std::env::var(MOUNT_CORRECTION_ENV).ok()?;
    let matrix = parse_mount_matrix(&value);
    if matrix.is_none() {
        log::warn!("Ignoring {MOUNT_CORRECTION_ENV}={value:?}: not a rotation matrix");
    }
    matrix
}

fn compose(then: &MountMatrix, first: &MountMatrix) -> MountMatrix {
    let row = |r: &[f64; 3]| {
        let mut out = [0.0; 3];
        for (j, v) in out.iter_mut().enumerate() {
            *v = r[0] * first.x[j] + r[1] * first.y[j] + r[2] * first.z[j];
        }
        out
    };
    MountMatrix {
        x: row(&then.x),
        y: row(&then.y),
        z: row(&then.z),
    }
}

fn parse_mount_matrix(value: &str) -> Option<MountMatrix> {
    let mut rows = [[0.0; 3]; 3];
    let mut parts = value.split(';');
    for row in rows.iter_mut() {
        let mut values = parts.next()?.split(',');
        for v in row.iter_mut() {
            *v = values.next()?.trim().parse().ok()?;
        }
        if values.next().is_some() {
            return None;
        }
    }
    if parts.next().is_some() {
        return None;
    }

    let dot = |a: &[f64; 3], b: &[f64; 3]| a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
    for i in 0..3 {
        for j in 0..3 {
            let expected = if i == j { 1.0 } else { 0.0 };
            if (dot(&rows[i], &rows[j]) - expected).abs() > 1e-3 {
                return None;
            }
        }
    }
    // Reject reflections.
    let [x, y, z] = rows;
    let det = x[0] * (y[1] * z[2] - y[2] * z[1]) - x[1] * (y[0] * z[2] - y[2] * z[0])
        + x[2] * (y[0] * z[1] - y[1] * z[0]);
    (det > 0.0).then_some(MountMatrix { x, y, z })
}

/// Translate the given driver events into native events
fn translate_events(events: Vec<Event>) -> Vec<NativeEvent> {
    events
        .into_iter()
        .filter_map(|event| Some(NativeEvent::new(event.to_capability(), event.to_value()?)))
        .collect()
}

impl EventCapability for Event {
    fn to_capability(&self) -> Capability {
        match self {
            Event::Accelerometer(_) => Capability::Accelerometer(Source::Center),
            Event::Gyro(_) => Capability::Gyroscope(Source::Center),
        }
    }

    fn to_value(&self) -> Option<InputValue> {
        // libssc reports m/s^2 and rad/s, the units InputPlumber carries
        let data = match self {
            Event::Accelerometer(data) | Event::Gyro(data) => data,
        };
        Some(InputValue::Vector3 {
            x: Some(data.roll),
            y: Some(data.pitch),
            z: Some(data.yaw),
        })
    }

    fn from_capability(capability: &Capability) -> Option<Self> {
        match capability {
            Capability::Accelerometer(Source::Center) => {
                Some(Event::Accelerometer(AxisData::default()))
            }
            Capability::Gyroscope(Source::Center) => Some(Event::Gyro(AxisData::default())),
            _ => None,
        }
    }
}

/// List of all capabilities that the driver implements
pub const CAPABILITIES: &[Capability] = &[
    Capability::Accelerometer(Source::Center),
    Capability::Gyroscope(Source::Center),
];

#[cfg(test)]
mod tests {
    use super::{compose, parse_mount_matrix};

    #[test]
    fn parses_rotations() {
        let m = parse_mount_matrix("0, -1, 0; 0, 0, -1; 1, 0, 0").unwrap();
        assert_eq!(m.x, [0.0, -1.0, 0.0]);
        assert_eq!(m.y, [0.0, 0.0, -1.0]);
        assert_eq!(m.z, [1.0, 0.0, 0.0]);
        assert!(parse_mount_matrix("1,0,0;0,1,0;0,0,1").is_some());
    }

    #[test]
    fn correction_applies_before_the_mount_matrix() {
        let mount = parse_mount_matrix("0,-1,0;0,0,1;-1,0,0").unwrap();
        let correction = parse_mount_matrix("1,0,0;0,-1,0;0,0,-1").unwrap();
        let m = compose(&mount, &correction);
        assert_eq!(m.x, [0.0, 1.0, 0.0]);
        assert_eq!(m.y, [0.0, 0.0, -1.0]);
        assert_eq!(m.z, [-1.0, 0.0, 0.0]);
    }

    #[test]
    fn rejects_everything_else() {
        for value in [
            "",
            "1,0,0;0,1,0",
            "1,0,0;0,1,0;0,0,1;1,0,0",
            "1,0,0,0;0,1,0;0,0,1",
            "1,0,0;0,1,0;0,0,x",
            "1,0,0;0,1,0;0,0,-1",
            "2,0,0;0,1,0;0,0,1",
            "1,0,0;1,0,0;0,0,1",
        ] {
            assert!(parse_mount_matrix(value).is_none(), "{value:?}");
        }
    }
}
