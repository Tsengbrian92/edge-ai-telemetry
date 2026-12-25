//! Wire-typed mission and bounded rolling log snapshots.
use std::ffi::{c_char, c_void, CString};
#[repr(C)]
struct Point {
    seq: u16,
    command: u16,
    lat: f64,
    lon: f64,
    alt: f64,
}
unsafe extern "C" {
    fn uav_dds_mission(
        h: *mut c_void,
        seq: u64,
        ts: u64,
        current: i32,
        count: u16,
        points: *const Point,
    ) -> i32;
    fn uav_dds_logs(
        h: *mut c_void,
        seq: u64,
        ts: u64,
        category: *const c_char,
        count: u16,
        times: *const u64,
        levels: *const *const c_char,
        messages: *const *const c_char,
    ) -> i32;
}
pub unsafe fn publish(h: *mut c_void, seq: u64, ts: u64, data: serde_json::Value) {
    let mission = &data["mission"];
    let points: Vec<_> = mission["waypoints"]
        .as_array()
        .into_iter()
        .flatten()
        .take(128)
        .map(|p| Point {
            seq: p["seq"].as_u64().unwrap_or(0) as u16,
            command: p["command"].as_u64().unwrap_or(0) as u16,
            lat: p["lat_deg"].as_f64().unwrap_or(0.),
            lon: p["lon_deg"].as_f64().unwrap_or(0.),
            alt: p["alt_m"].as_f64().unwrap_or(0.),
        })
        .collect();
    let rc = uav_dds_mission(
        h,
        seq,
        ts,
        mission["current_seq"].as_i64().unwrap_or(-1) as i32,
        points.len() as u16,
        points.as_ptr(),
    );
    if rc != 0 {
        tracing::error!(rc, "DDS mission publish failed");
    }
    let string = |v: &str, max: usize| {
        CString::new(v.replace('\0', " ").chars().take(max).collect::<String>()).unwrap()
    };
    for category in ["logs", "mavlink_logs"] {
        let entries: Vec<_> = data[category]["entries"]
            .as_array()
            .into_iter()
            .flatten()
            .rev()
            .take(128)
            .collect::<Vec<_>>()
            .into_iter()
            .rev()
            .collect();
        let times: Vec<_> = entries
            .iter()
            .map(|e| e["ts_ms"].as_u64().unwrap_or(0))
            .collect();
        let levels: Vec<_> = entries
            .iter()
            .map(|e| {
                string(
                    e["level"]
                        .as_str()
                        .or(e["msg_name"].as_str())
                        .unwrap_or("info"),
                    32,
                )
            })
            .collect();
        let messages: Vec<_> = entries
            .iter()
            .map(|e| {
                string(
                    e["message"].as_str().or(e["value"].as_str()).unwrap_or(""),
                    250,
                )
            })
            .collect();
        let lp: Vec<_> = levels.iter().map(|s| s.as_ptr()).collect();
        let mp: Vec<_> = messages.iter().map(|s| s.as_ptr()).collect();
        let category = string(category, 16);
        let rc = uav_dds_logs(
            h,
            seq,
            ts,
            category.as_ptr(),
            times.len() as u16,
            times.as_ptr(),
            lp.as_ptr(),
            mp.as_ptr(),
        );
        if rc != 0 {
            tracing::error!(rc, "DDS log publish failed");
        }
    }
}
