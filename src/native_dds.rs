//! In-process ROS 2 rcl binding. No HTTP client or helper process is used.
use crate::native_commands::{validate, Command, Journal, Outcome, WireRequest};
use crate::telemetry_hub::TelemetrySnapshot;
use std::{
    ffi::{c_char, c_void, CString},
    time::{SystemTime, UNIX_EPOCH},
};
unsafe extern "C" {
    fn uav_dds_take(h: *mut c_void, request: *mut WireRequest) -> i32;
    fn uav_dds_result(
        h: *mut c_void,
        id: *const c_char,
        ts: u64,
        ok: u8,
        state: *const c_char,
        error: *const c_char,
        ack: *const c_char,
        sysid: u8,
    ) -> i32;
    fn uav_dds_open(uav: *const c_char, session: *const c_char, sysid: u8) -> *mut c_void;
    fn uav_dds_publish(
        h: *mut c_void,
        seq: u64,
        ts: u64,
        connected: u8,
        pos: u8,
        lat: f64,
        lon: f64,
        amsl: f64,
        relative: f64,
        bvalid: u8,
        battery: f32,
        voltage: f32,
        current: f32,
        avalid: u8,
        armed: u8,
        mode: *const c_char,
        speed: f32,
        roll: f32,
        pitch: f32,
        yaw: f32,
        heading_valid: u8,
        heading: i16,
        gps_valid: u8,
        gps_fix: *const c_char,
        satellites: u8,
        hdop: f32,
        home_valid: u8,
        home_lat: f64,
        home_lon: f64,
        home_alt: f64,
        airspeed: f32,
        climb: f32,
    ) -> i32;
    fn uav_dds_close(h: *mut c_void);
}
pub fn spawn(
    mut receiver: tokio::sync::broadcast::Receiver<TelemetrySnapshot>,
    handler: impl Fn(Command) -> Outcome + Send + 'static,
    snapshot: impl Fn() -> serde_json::Value + Send + 'static,
) -> Result<(), String> {
    let id = std::env::var("UAV_ID").map_err(|_| "UAV_ID required")?;
    if id.is_empty() || id.len() > 64 || !id.bytes().all(|c| c.is_ascii_alphanumeric() || c == b'_')
    {
        return Err("invalid UAV_ID".into());
    }
    let sysid: u8 = std::env::var("UAV_SYSTEM_ID")
        .map_err(|_| "UAV_SYSTEM_ID required")?
        .parse()
        .map_err(|_| "invalid system id")?;
    if sysid == 0 {
        return Err("system id zero is reserved".into());
    }
    // The owning thread creates, uses, and destroys the native context.
    let journal = std::env::var("UAV_DDS_JOURNAL").map_err(|_| "UAV_DDS_JOURNAL required")?;
    let mut journal = Journal::open(&journal)?;
    let (jobs, work) = std::sync::mpsc::sync_channel::<Command>(1);
    let (done, results) = std::sync::mpsc::channel();
    std::thread::spawn(move || {
        while let Ok(c) = work.recv() {
            let out = handler(c.clone());
            if done.send((c, out)).is_err() {
                break;
            }
        }
    });
    let (tx, rx) = std::sync::mpsc::sync_channel(1);
    std::thread::spawn(move || {
        let session = format!(
            "{}-{}",
            std::process::id(),
            SystemTime::now()
                .duration_since(UNIX_EPOCH)
                .unwrap()
                .as_nanos()
        );
        let own_id = id.clone();
        let session_text = session.clone();
        let id = CString::new(id).unwrap();
        let session = CString::new(session).unwrap();
        let h = unsafe { uav_dds_open(id.as_ptr(), session.as_ptr(), sysid) };
        if h.is_null() {
            let _ = tx.send(Err("rcl initialization failed".into()));
            return;
        }
        let _ = tx.send(Ok(()));
        let mut seq = 0;
        let publish_result = |c: &Command, o: &Outcome| {
            let string = |v: &str| CString::new(v.replace('\0', " ")).unwrap();
            let id = string(&c.id);
            let state = string(&o.state);
            let err = string(&o.error.chars().take(250).collect::<String>());
            let ack = string(&o.ack);
            let rc = unsafe {
                uav_dds_result(
                    h,
                    id.as_ptr(),
                    now_ms(),
                    o.ok as u8,
                    state.as_ptr(),
                    err.as_ptr(),
                    ack.as_ptr(),
                    o.system_id,
                )
            };
            if rc != 0 {
                tracing::error!(rc, "DDS result publish failed");
            }
        };
        let mut busy = false;
        let mut snapshot_at = std::time::Instant::now() - std::time::Duration::from_secs(2);
        let mut snapshot_seq = 0;
        loop {
            if snapshot_at.elapsed() >= std::time::Duration::from_secs(1) {
                snapshot_seq += 1;
                unsafe { crate::native_snapshots::publish(h, snapshot_seq, now_ms(), snapshot()) };
                snapshot_at = std::time::Instant::now();
            }
            if let Ok((c, out)) = results.try_recv() {
                if let Err(e) = journal.save(&c, out.clone()) {
                    tracing::error!(%e,"journal failed; refusing further dispatch");
                    break;
                }
                publish_result(&c, &out);
                busy = false;
            }
            let mut wire: WireRequest = unsafe { std::mem::zeroed() };
            if unsafe { uav_dds_take(h, &mut wire) } == 1 {
                let c = wire.command();
                if c.uav == own_id {
                    if let Some(out) = journal.lookup(&c) {
                        publish_result(&c, &out);
                    } else if let Err(e) = validate(&c, &session_text, now_ms()) {
                        publish_result(&c, &Outcome::error("REJECTED", &e));
                    } else if busy {
                        publish_result(&c, &Outcome::error("REJECTED", "drone_busy"));
                    } else {
                        let out = Outcome::error("UNKNOWN", "dispatch_started_outcome_unknown");
                        if let Err(e) = journal.save(&c, out) {
                            tracing::error!(%e,"journal unavailable");
                            break;
                        }
                        if jobs.send(c).is_err() {
                            break;
                        }
                        busy = true;
                    }
                }
            }
            match receiver.try_recv() {
                Ok(t) => {
                    seq += 1;
                    let gps =
                        CString::new(t.gps_fix.clone().unwrap_or_default()).unwrap_or_default();
                    let mode = CString::new(t.mode.unwrap_or_default()).unwrap_or_default();
                    let rc = unsafe {
                        uav_dds_publish(
                            h,
                            seq,
                            t.ts_ms,
                            (t.ok && t.source_system_id == Some(sysid)) as u8,
                            (t.lat_deg.is_some() && t.lon_deg.is_some()) as u8,
                            t.lat_deg.unwrap_or(0.),
                            t.lon_deg.unwrap_or(0.),
                            t.alt_amsl_m.unwrap_or(0.),
                            t.alt_rel_m.unwrap_or(0.),
                            t.battery_remaining_pct.is_some_and(|v| v >= 0) as u8,
                            t.battery_remaining_pct.unwrap_or(0) as f32,
                            t.battery_voltage_v.unwrap_or(0.),
                            t.battery_current_a.unwrap_or(0.),
                            t.armed.is_some() as u8,
                            t.armed.unwrap_or(false) as u8,
                            mode.as_ptr(),
                            t.groundspeed_m_s.unwrap_or(0.),
                            t.roll_deg.unwrap_or(0.),
                            t.pitch_deg.unwrap_or(0.),
                            t.yaw_deg.unwrap_or(0.),
                            t.heading_deg.is_some() as u8,
                            t.heading_deg.unwrap_or(0),
                            t.gps_fix.is_some() as u8,
                            gps.as_ptr(),
                            t.gps_sats.unwrap_or(0),
                            t.gps_hdop.unwrap_or(0.),
                            (t.home_lat_deg.is_some() && t.home_lon_deg.is_some()) as u8,
                            t.home_lat_deg.unwrap_or(0.),
                            t.home_lon_deg.unwrap_or(0.),
                            t.home_alt_m.unwrap_or(0.),
                            t.airspeed_m_s.unwrap_or(0.),
                            t.climb_m_s.unwrap_or(0.),
                        )
                    };
                    if rc != 0 {
                        tracing::error!(rc, "DDS publish failed");
                    }
                }
                Err(tokio::sync::broadcast::error::TryRecvError::Lagged(n)) => {
                    tracing::warn!(n, "DDS telemetry subscriber lagged")
                }
                Err(tokio::sync::broadcast::error::TryRecvError::Empty) => {}
                Err(_) => break,
            }
            std::thread::sleep(std::time::Duration::from_millis(5));
        }
        unsafe { uav_dds_close(h) };
    });
    rx.recv().map_err(|e| e.to_string())?
}

fn now_ms() -> u64 {
    SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .unwrap()
        .as_millis() as u64
}
