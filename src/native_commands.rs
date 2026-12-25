//! Typed request validation and durable at-most-once dispatch journal.
use serde::{Deserialize, Serialize};
use std::{
    collections::HashMap,
    ffi::{c_char, CStr},
    fs::{File, OpenOptions},
    io::{BufRead, BufReader, Write},
};
#[repr(C)]
pub struct WireRequest {
    pub uav: [c_char; 65],
    pub session: [c_char; 129],
    pub id: [c_char; 65],
    pub operation: [c_char; 33],
    pub expires: u64,
    pub timeout: u32,
    pub position: u8,
    pub altitude: u8,
    pub sequence: u8,
    pub lat: f64,
    pub lon: f64,
    pub alt: f64,
    pub seq: u16,
    pub takeoff: u8,
    pub rtl: u8,
    pub takeoff_alt: f64,
    pub count: u16,
    pub lats: [f64; 120],
    pub lons: [f64; 120],
    pub alts: [f64; 120],
    pub log_target: [c_char; 9],
}
#[derive(Clone, Debug, Serialize, Deserialize, PartialEq)]
pub struct Command {
    pub uav: String,
    pub session: String,
    pub id: String,
    pub operation: String,
    pub expires: u64,
    pub timeout: u32,
    pub params: serde_json::Value,
}
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct Outcome {
    pub ok: bool,
    pub state: String,
    pub error: String,
    pub ack: String,
    pub system_id: u8,
}
impl Outcome {
    pub fn error(state: &str, error: &str) -> Self {
        Self {
            ok: false,
            state: state.into(),
            error: error.into(),
            ack: String::new(),
            system_id: 0,
        }
    }
}
impl WireRequest {
    pub fn command(&self) -> Command {
        let text = |v: &[c_char]| {
            unsafe { CStr::from_ptr(v.as_ptr()) }
                .to_string_lossy()
                .into_owned()
        };
        let op = text(&self.operation);
        let mut params = serde_json::json!({});
        if self.position != 0 {
            params["lat_deg"] = self.lat.into();
            params["lon_deg"] = self.lon.into();
        }
        if self.altitude != 0 {
            params[if op == "takeoff" {
                "altitude_m"
            } else {
                "alt_m"
            }] = self.alt.into();
        }
        if self.sequence != 0 {
            params["seq"] = self.seq.into();
        }
        if op == "mission_upload" {
            params = serde_json::json!({"include_takeoff":self.takeoff!=0,"include_rtl":self.rtl!=0,"takeoff_alt_m":self.takeoff_alt,"waypoints":(0..usize::from(self.count).min(120)).map(|i|serde_json::json!({"lat_deg":self.lats[i],"lon_deg":self.lons[i],"alt_m":self.alts[i]})).collect::<Vec<_>>()});
            if self.count > 120 {
                params["waypoints"] = serde_json::Value::Null;
            }
        }
        if op == "logs_clear" {
            params = serde_json::json!({"target":text(&self.log_target)});
        }
        Command {
            uav: text(&self.uav),
            session: text(&self.session),
            id: text(&self.id),
            operation: op,
            expires: self.expires,
            timeout: self.timeout,
            params,
        }
    }
}
pub fn validate(c: &Command, session: &str, now: u64) -> Result<(), String> {
    if c.session != session {
        return Err("session_changed".into());
    }
    if c.id.is_empty()
        || c.id.len() > 64
        || !c
            .id
            .bytes()
            .all(|b| b.is_ascii_alphanumeric() || b == b'-' || b == b'_')
    {
        return Err("invalid_request_id".into());
    }
    if c.expires < now || c.expires > now + 30000 {
        return Err("expired_or_invalid_deadline".into());
    }
    if !(100..=180000).contains(&c.timeout) {
        return Err("invalid_timeout".into());
    }
    let allowed = [
        "arm",
        "disarm",
        "set_mode_auto",
        "set_mode_guided",
        "loiter",
        "takeoff",
        "start_mission",
        "set_current_waypoint",
        "goto_location",
        "return_to_home",
        "land",
        "pause",
        "resume",
        "mission_upload",
        "mission_clear",
        "logs_clear",
    ];
    if !allowed.contains(&c.operation.as_str()) {
        return Err("unsupported_operation".into());
    }
    if c.operation == "mission_upload" {
        let points = c.params["waypoints"]
            .as_array()
            .ok_or("invalid_waypoints")?;
        if points.is_empty() || points.len() > 120 {
            return Err("invalid_waypoint_count".into());
        }
        for p in points {
            for (key, min, max) in [
                ("lat_deg", -90., 90.),
                ("lon_deg", -180., 180.),
                ("alt_m", 2., 120.),
            ] {
                if !p[key]
                    .as_f64()
                    .is_some_and(|v| v.is_finite() && v >= min && v <= max)
                {
                    return Err("invalid_waypoint".into());
                }
            }
        }
        if !c.params["takeoff_alt_m"]
            .as_f64()
            .is_some_and(|v| v.is_finite() && (2.0..=120.).contains(&v))
        {
            return Err("invalid_takeoff_altitude".into());
        }
    }
    if c.operation == "logs_clear"
        && !matches!(
            c.params["target"].as_str(),
            Some("all" | "flight" | "mavlink")
        )
    {
        return Err("invalid_log_target".into());
    }
    if c.operation == "goto_location" {
        for (key, limit) in [("lat_deg", 90.), ("lon_deg", 180.)] {
            if !c.params[key]
                .as_f64()
                .is_some_and(|v| v.is_finite() && v.abs() <= limit)
            {
                return Err("invalid_position".into());
            }
        }
    }
    for key in ["alt_m", "altitude_m"] {
        if let Some(v) = c.params.get(key) {
            if !v
                .as_f64()
                .is_some_and(|n| n.is_finite() && n > 0. && n <= 120.)
            {
                return Err("invalid_altitude".into());
            }
        }
    }
    if c.operation == "set_current_waypoint" && c.params.get("seq").is_none() {
        return Err("missing_waypoint_sequence".into());
    }
    Ok(())
}
#[derive(Serialize, Deserialize)]
struct Record {
    command: Command,
    result: Outcome,
}
pub struct Journal {
    file: File,
    records: HashMap<String, (Command, Outcome)>,
}
impl Journal {
    pub fn open(path: &str) -> Result<Self, String> {
        let file = OpenOptions::new()
            .create(true)
            .append(true)
            .read(true)
            .open(path)
            .map_err(|e| e.to_string())?;
        let mut records = HashMap::new();
        for line in BufReader::new(file.try_clone().map_err(|e| e.to_string())?).lines() {
            let r: Record = serde_json::from_str(&line.map_err(|e| e.to_string())?)
                .map_err(|e| format!("invalid journal; refusing dispatch: {e}"))?;
            records.insert(r.command.id.clone(), (r.command, r.result));
        }
        Ok(Self { file, records })
    }
    pub fn lookup(&self, c: &Command) -> Option<Outcome> {
        self.records.get(&c.id).map(|(prior, out)| {
            if prior == c {
                out.clone()
            } else {
                Outcome::error("REJECTED", "request_id_conflict")
            }
        })
    }
    pub fn save(&mut self, c: &Command, out: Outcome) -> Result<(), String> {
        let mut bytes = serde_json::to_vec(&Record {
            command: c.clone(),
            result: out.clone(),
        })
        .map_err(|e| e.to_string())?;
        bytes.push(b'\n');
        self.file
            .write_all(&bytes)
            .and_then(|_| self.file.sync_all())
            .map_err(|e| e.to_string())?;
        self.records.insert(c.id.clone(), (c.clone(), out));
        Ok(())
    }
}
#[cfg(test)]
mod tests {
    use super::*;
    fn command() -> Command {
        Command {
            uav: "uav1".into(),
            session: "s".into(),
            id: "req-1".into(),
            operation: "arm".into(),
            expires: 2000,
            timeout: 3000,
            params: serde_json::json!({}),
        }
    }
    #[test]
    fn rejects_expired_session_and_force_arm() {
        let mut c = command();
        assert!(validate(&c, "s", 1000).is_ok());
        assert!(validate(&c, "other", 1000).is_err());
        assert!(validate(&c, "s", 3000).is_err());
        c.operation = "force_arm".into();
        assert!(validate(&c, "s", 1000).is_err());
    }
    #[test]
    fn durable_unknown_and_request_conflict() {
        let p = std::env::temp_dir().join(format!("uav-journal-{}", std::process::id()));
        let _ = std::fs::remove_file(&p);
        let c = command();
        {
            let mut j = Journal::open(p.to_str().unwrap()).unwrap();
            j.save(&c, Outcome::error("UNKNOWN", "in_progress"))
                .unwrap();
        }
        let j = Journal::open(p.to_str().unwrap()).unwrap();
        assert_eq!(j.lookup(&c).unwrap().state, "UNKNOWN");
        let mut other = c.clone();
        other.operation = "land".into();
        assert_eq!(j.lookup(&other).unwrap().error, "request_id_conflict");
        std::fs::remove_file(p).unwrap();
    }
}
