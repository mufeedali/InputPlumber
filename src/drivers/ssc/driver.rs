use std::error::Error;
use std::sync::atomic::{AtomicU32, Ordering};
use std::sync::Arc;
use std::time::{Duration, Instant};
use tokio::{sync::mpsc, sync::mpsc::error::TryRecvError};

use crate::drivers::gyro_bias::GyroBias;

use super::event::{AxisData, Event, MountMatrix};
use super::runtime::{SscObject, SscRuntime};

/// How long to wait between attempts to open the sensors while the SSC is down.
const OPEN_RETRY: Duration = Duration::from_secs(2);
/// QMI service number of the Snapdragon Sensor Core.
const SSC_SERVICE: u32 = 400;
/// libssc otherwise opens sensors at their first advertised rate, 12.5 Hz on
/// some IMUs.
const DEFAULT_SAMPLE_RATE_HZ: f64 = 200.0;
/// A longer pause in the gyro stream restarts the stillness window.
const MAX_STREAM_GAP: Duration = Duration::from_millis(100);

pub struct Driver {
    runtime: Arc<SscRuntime>,
    // Opened from poll() once the SSC answers. An open sensor is never torn
    // down to retry the other one: libssc callbacks may still reference it.
    gyroscope: Option<SscObject>,
    accelerometer: Option<SscObject>,
    next_open: Instant,
    open_failed: bool,
    suspended: bool,
    // Bumped when a sensor is replaced, so the old one's callback goes quiet.
    generation: [Arc<AtomicU32>; 2],

    // Event handling / polling
    tx: mpsc::Sender<Event>,
    rx: mpsc::Receiver<Event>,
    filtered_events: Vec<Event>,

    mount_matrix: MountMatrix,
    sample_rate: f64,
    accel_correction: f64,
    gyro_correction: f64,
    gyro_bias: Option<GyroBias>,
    last_gyro: Option<Instant>,
}

impl Driver {
    pub fn new(
        mount_matrix: Option<MountMatrix>,
        sample_rate: Option<f64>,
        accel_correction: f64,
        gyro_correction: f64,
        gyro_auto_calibration: bool,
    ) -> Result<Self, Box<dyn Error + Send + Sync>> {
        let runtime = SscRuntime::load()?;
        let (tx, rx) = mpsc::channel::<Event>(1024);

        Ok(Self {
            runtime,
            gyroscope: None,
            accelerometer: None,
            next_open: Instant::now(),
            open_failed: false,
            suspended: false,
            generation: Default::default(),
            tx,
            rx,
            filtered_events: Default::default(),
            mount_matrix: mount_matrix.unwrap_or_default(),
            sample_rate: sample_rate.unwrap_or(DEFAULT_SAMPLE_RATE_HZ),
            accel_correction,
            gyro_correction,
            gyro_bias: gyro_auto_calibration.then(GyroBias::default),
            last_gyro: None,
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
                    let generation = self.generation[0].clone();
                    let current = generation.load(Ordering::Relaxed);
                    sensor.set_measurement_handler(move |x, y, z| {
                        if generation.load(Ordering::Relaxed) != current {
                            return;
                        }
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
                    let generation = self.generation[1].clone();
                    let current = generation.load(Ordering::Relaxed);
                    sensor.set_measurement_handler(move |x, y, z| {
                        if generation.load(Ordering::Relaxed) != current {
                            return;
                        }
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

    /// Disable the sensors' reports for system sleep. An open sensor keeps
    /// the ADSP awake and the SoC out of its deep sleep states.
    pub fn suspend(&mut self) {
        if !self.suspended {
            self.suspended = true;
            self.set_sensors_enabled(false);
        }
    }

    /// Enable the sensors' reports again after system sleep.
    pub fn resume(&mut self) {
        if self.suspended {
            self.suspended = false;
            self.set_sensors_enabled(true);
        }
    }

    fn set_sensors_enabled(&mut self, enabled: bool) {
        let sensors = [&mut self.gyroscope, &mut self.accelerometer];
        for (sensor, generation) in sensors.into_iter().zip(&self.generation) {
            let Some(opened) = sensor else { continue };
            match opened.set_enabled(enabled) {
                Ok(()) => {}
                // libssc already dropped the callback; reopening restores it.
                Err(e) if !enabled => log::warn!("Failed to disable SSC sensor: {e}"),
                Err(e) => {
                    log::warn!("Failed to enable SSC sensor, reopening it: {e}");
                    // libssc keeps callbacks on a failed open, so never free it.
                    generation.fetch_add(1, Ordering::Relaxed);
                    std::mem::forget(sensor.take());
                }
            }
        }
        // Samples queued while a request blocked are stale.
        while self.rx.try_recv().is_ok() {}
        if enabled {
            log::info!("SSC sensors enabled after sleep");
        } else {
            log::info!("SSC sensors disabled for sleep");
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
        if !self.suspended {
            self.try_open();
        }

        // libssc uses GLib and relies on the GLib main loop
        // Instead of creating a main loop and main context then managing it alongside InputPlumber's loop etc,
        // we can just perform an iteration of the GLib context every poll
        self.runtime.iterate_glib_main_loop();

        let mut raw = vec![];
        loop {
            match self.rx.try_recv() {
                Ok(event) => raw.push(event),
                Err(TryRecvError::Empty) => break,
                Err(error) => return Err(format!("Error when handling SSC events: {error}").into()),
            }
        }

        let dt = self.gyro_sample_interval(&raw);

        let mut events: Vec<Event> = vec![];
        for event in raw {
            // Calibration keeps observing filtered events.
            let filtered = self.is_filtered(&event);
            match event {
                Event::Gyro(mut event) => {
                    if let Some(gyro_bias) = &mut self.gyro_bias {
                        [event.roll, event.pitch, event.yaw] =
                            gyro_bias.apply([event.roll, event.pitch, event.yaw], dt);
                    }
                    if filtered {
                        continue;
                    }
                    Self::apply_correction(&mut event, self.gyro_correction);
                    self.rotate_value(&mut event);
                    events.push(Event::Gyro(event));
                }

                Event::Accelerometer(mut event) => {
                    if let Some(gyro_bias) = &mut self.gyro_bias {
                        gyro_bias.accel([event.roll, event.pitch, event.yaw]);
                    }
                    if filtered {
                        continue;
                    }
                    Self::apply_correction(&mut event, self.accel_correction);
                    self.rotate_value(&mut event);
                    events.push(Event::Accelerometer(event));
                }
            }
        }

        Ok(events)
    }

    /// libssc delivers samples in bursts without timestamps, so spread the time
    /// since the last burst across this one, unless the stream paused.
    fn gyro_sample_interval(&mut self, events: &[Event]) -> f64 {
        let nominal = 1.0 / self.sample_rate;
        let count = events
            .iter()
            .filter(|e| matches!(e, Event::Gyro(_)))
            .count();
        if count == 0 {
            return nominal;
        }
        let now = Instant::now();
        let elapsed = self
            .last_gyro
            .replace(now)
            .map(|last| now.duration_since(last));
        match elapsed {
            Some(elapsed) if elapsed <= MAX_STREAM_GAP => elapsed.as_secs_f64() / count as f64,
            Some(_) => {
                if let Some(gyro_bias) = &mut self.gyro_bias {
                    gyro_bias.restart();
                }
                nominal
            }
            None => nominal,
        }
    }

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
