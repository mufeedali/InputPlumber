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
