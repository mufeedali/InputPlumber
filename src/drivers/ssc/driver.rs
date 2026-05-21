use std::error::Error;
use std::sync::Arc;
use std::time::{Duration, Instant};
use tokio::{sync::mpsc, sync::mpsc::error::TryRecvError};

use super::event::{AxisData, Event, MountMatrix};
use super::runtime::{SscObject, SscRuntime};

/// How long to wait between attempts to open the sensors while the SSC is down.
const OPEN_RETRY: Duration = Duration::from_secs(2);
/// QMI service number of the Snapdragon Sensor Core.
const SSC_SERVICE: u32 = 400;
/// libssc otherwise opens sensors at their first advertised rate, 12.5 Hz on
/// some IMUs.
const DEFAULT_SAMPLE_RATE_HZ: f64 = 200.0;

pub struct Driver {
    runtime: Arc<SscRuntime>,
    // Opened from poll() once the SSC answers. An open sensor is never torn
    // down to retry the other one: libssc callbacks may still reference it.
    gyroscope: Option<SscObject>,
    accelerometer: Option<SscObject>,
    next_open: Instant,
    open_failed: bool,

    // Event handling / polling
    tx: mpsc::Sender<Event>,
    rx: mpsc::Receiver<Event>,
    filtered_events: Vec<Event>,

    mount_matrix: MountMatrix,
    sample_rate: f64,
    accel_correction: f64,
    gyro_correction: f64,
}

impl Driver {
    pub fn new(
        mount_matrix: Option<MountMatrix>,
        sample_rate: Option<f64>,
        accel_correction: f64,
        gyro_correction: f64,
    ) -> Result<Self, Box<dyn Error + Send + Sync>> {
        let runtime = SscRuntime::load()?;
        let (tx, rx) = mpsc::channel::<Event>(1024);

        Ok(Self {
            runtime,
            gyroscope: None,
            accelerometer: None,
            next_open: Instant::now(),
            open_failed: false,
            tx,
            rx,
            filtered_events: Default::default(),
            mount_matrix: mount_matrix.unwrap_or_default(),
            sample_rate: sample_rate.unwrap_or(DEFAULT_SAMPLE_RATE_HZ),
            accel_correction,
            gyro_correction,
        })
    }

    /// Open whichever sensors are still closed, at most once per OPEN_RETRY.
    fn try_open(&mut self) {
        if (self.gyroscope.is_some() && self.accelerometer.is_some())
            || Instant::now() < self.next_open
        {
            return;
        }

        // libssc leaks a QRTR lookup per failed open; see qrtr.rs.
        if !super::qrtr::service_present(SSC_SERVICE) {
            self.next_open = Instant::now() + OPEN_RETRY;
            return;
        }

        let mut error = None;
        if self.gyroscope.is_none() {
            match self.runtime.clone().create_gyroscope(self.sample_rate) {
                Ok(sensor) => {
                    let tx = self.tx.clone();
                    sensor.set_measurement_handler(move |x, y, z| {
                        _ = tx.try_send(Event::Gyro(AxisData {
                            roll: x as f64,
                            pitch: y as f64,
                            yaw: z as f64,
                        }));
                    });
                    self.gyroscope = Some(sensor);
                }
                Err(e) => error = Some(e),
            }
        }
        if self.accelerometer.is_none() {
            match self.runtime.clone().create_accelerometer(self.sample_rate) {
                Ok(sensor) => {
                    let tx = self.tx.clone();
                    sensor.set_measurement_handler(move |x, y, z| {
                        _ = tx.try_send(Event::Accelerometer(AxisData {
                            roll: x as f64,
                            pitch: y as f64,
                            yaw: z as f64,
                        }));
                    });
                    self.accelerometer = Some(sensor);
                }
                Err(e) => error = Some(e),
            }
        }

        // Samples queued while an open blocked are stale.
        while self.rx.try_recv().is_ok() {}

        match error {
            None => log::info!("SSC sensors opened"),
            Some(e) => {
                if !self.open_failed {
                    log::warn!("SSC not ready, will keep retrying: {e}");
                    self.open_failed = true;
                }
                self.next_open = Instant::now() + OPEN_RETRY;
            }
        }
    }

    pub fn update_filtered_events(&mut self, events: Vec<Event>) {
        self.filtered_events = events;
    }

    pub fn get_default_event_filter(&self) -> Result<Vec<Event>, Box<dyn Error + Send + Sync>> {
        Ok(Vec::new())
    }

    fn is_filtered(&self, event: &Event) -> bool {
        self.filtered_events.iter().any(|f| f.variant_eq(event))
    }

    /// Poll the device for data
    pub fn poll(&mut self) -> Result<Vec<Event>, Box<dyn Error + Send + Sync>> {
        self.try_open();

        // libssc uses GLib and relies on the GLib main loop
        // Instead of creating a main loop and main context then managing it alongside InputPlumber's loop etc,
        // we can just perform an iteration of the GLib context every poll
        self.runtime.iterate_glib_main_loop();

        let mut events: Vec<Event> = vec![];

        loop {
            match self.rx.try_recv() {
                Ok(event) if self.is_filtered(&event) => continue,

                Ok(Event::Gyro(mut event)) => {
                    Self::apply_correction(&mut event, self.gyro_correction);
                    self.rotate_value(&mut event);
                    events.push(Event::Gyro(event));
                }

                Ok(Event::Accelerometer(mut event)) => {
                    Self::apply_correction(&mut event, self.accel_correction);
                    self.rotate_value(&mut event);
                    events.push(Event::Accelerometer(event));
                }

                Err(TryRecvError::Empty) => break,
                Err(error) => return Err(format!("Error when handling SSC events: {error}").into()),
            }
        }

        Ok(events)
    }

    /// Apply the configured correction factor to the given axis data
    fn apply_correction(value: &mut AxisData, correction: f64) {
        value.roll *= correction;
        value.pitch *= correction;
        value.yaw *= correction;
    }

    /// Rotate the given axis data according to the mount matrix. This is used
    /// to calculate the final value according to the sensor oritentation.
    /// This is taken from iio_imu/driver.rs
    // Values are intended to be multiplied as:
    //   x' = mxx * x + myx * y + mzx * z
    //   y' = mxy * x + myy * y + mzy * z
    //   z' = mxz * x + myz * y + mzz * z
    fn rotate_value(&self, value: &mut AxisData) {
        let x = value.roll;
        let y = value.pitch;
        let z = value.yaw;
        let mxx = self.mount_matrix.x[0];
        let myx = self.mount_matrix.x[1];
        let mzx = self.mount_matrix.x[2];
        let mxy = self.mount_matrix.y[0];
        let myy = self.mount_matrix.y[1];
        let mzy = self.mount_matrix.y[2];
        let mxz = self.mount_matrix.z[0];
        let myz = self.mount_matrix.z[1];
        let mzz = self.mount_matrix.z[2];
        value.roll = mxx * x + myx * y + mzx * z;
        value.pitch = mxy * x + myy * y + mzy * z;
        value.yaw = mxz * x + myz * y + mzz * z;
    }
}
