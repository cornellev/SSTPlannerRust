//! Launch any saved simulator run ourselves (instead of the onboarding launcher, which only knows the run called
//! `onboarding` and the goal in its own course file). Same steps as the onboarding launcher:
//!   1. pick the simulator tab you clicked last (it must be stopped)
//!   2. take the control lease for that tab and keep renewing it (every 200 ms) so our commands are accepted
//!   3. launch the run paused, with the lease
//!   4. publish `run_info` (goal, car, area, lease) for this run and keep republishing it (the run's heartbeat)
//!   5. `resume` un-pauses the run once we are listening; `finish` stops it and gives the lease back

use cev_onboarding::shared::protocol::{self, pb};
use cev_onboarding::shared::transport::Transport;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::Arc;
use std::thread::JoinHandle;
use std::time::Duration;

type Res<T> = Result<T, Box<dyn std::error::Error + Send + Sync>>;

/// A course file from tools/make_course.py (only the parts the launcher needs).
pub struct Course {
    pub bounds: [f64; 4],
    pub goal: [f64; 2],
    pub goal_tolerance: f64,
    /// "minicar" or "big-car": which vehicle spec to announce in run_info.
    pub car: String,
}

impl Course {
    pub fn load(path: &str) -> Res<Self> {
        let v: serde_json::Value = serde_json::from_str(&std::fs::read_to_string(path)?)?;
        let num = |k: &str, i: usize| v[k][i].as_f64().ok_or_else(|| format!("{path}: missing {k}[{i}]"));
        Ok(Course {
            bounds: [num("bounds", 0)?, num("bounds", 1)?, num("bounds", 2)?, num("bounds", 3)?],
            goal: [num("goal", 0)?, num("goal", 1)?],
            goal_tolerance: v["goal_tolerance"].as_f64().unwrap_or(0.2),
            car: v["car"].as_str().unwrap_or("minicar").to_string(),
        })
    }
}

/// One HTTP call to the simulator server, returning its JSON (errors on HTTP >= 400).
fn request(method: &str, url: &str, body: Option<&serde_json::Value>, token: Option<&str>) -> Res<serde_json::Value> {
    let agent: ureq::Agent = ureq::Agent::config_builder()
        .http_status_as_error(false)
        .timeout_global(Some(Duration::from_secs(10)))
        .build()
        .into();
    let auth = token.map(|t| format!("Bearer {t}")).unwrap_or_default();
    let mut resp = match method {
        "DELETE" => agent.delete(url).header("Authorization", &auth).call()?,
        _ => agent.post(url).header("Authorization", &auth).send_json(body.unwrap_or(&serde_json::json!({})))?,
    };
    let status = resp.status().as_u16();
    let json: serde_json::Value = resp.body_mut().read_json().unwrap_or(serde_json::Value::Null);
    if status >= 400 { return Err(format!("{method} {url}: {json}").into()); }
    Ok(json)
}

pub struct Launched {
    pub run_id: String,
    run: simcontrol::Run,
    server: String,
    lease_id: String,
    token: String,
    stop: Arc<AtomicBool>,
    threads: Vec<JoinHandle<()>>,
}

/// The onboarding minicar, as the onboarding course file describes it.
fn minicar_spec() -> pb::VehicleSpec {
    pb::VehicleSpec {
        wheelbase_m: 0.18688, length_m: 0.297, width_m: 0.206,
        rear_axle_in_base: Some(pb::Point2 { x: -0.093454, y: 0.0 }),
        sensor_in_vehicle: Some(pb::Pose2 { position: Some(pb::Point2 { x: 0.093454, y: 0.0 }), yaw_rad: 0.0 }),
        max_speed_mps: 1.0, max_steering_rad: 0.349066, hardware_calibrated: false,
    }
}

/// The sim's built-in big car (2.69 x 1.24 m), with the 2D `lidar` the eval-big runs mount 0.75 m ahead of the
/// rear axle (at the body centre, 1.5 m up). Speed and steering are the manifest's limits.
fn big_car_spec() -> pb::VehicleSpec {
    pb::VehicleSpec {
        wheelbase_m: 1.2446, length_m: 2.6924, width_m: 1.2446,
        rear_axle_in_base: Some(pb::Point2 { x: -0.75, y: 0.0 }),
        sensor_in_vehicle: Some(pb::Pose2 { position: Some(pb::Point2 { x: 0.75, y: 0.0 }), yaw_rad: 0.0 }),
        max_speed_mps: 20.0, max_steering_rad: 1.5393804, hardware_calibrated: false,
    }
}

pub fn launch(server: &str, manifest: &str, course: &Course) -> Res<Launched> {
    let server = server.trim_end_matches('/').to_string();
    let client = simcontrol::Client::with_timeout(&server, Duration::from_secs(30))?;
    // 1. the tab you clicked last, which must not have a run going
    let tabs = client.get_tabs()?;
    let tab = tabs.browsers.iter()
        .find(|t| t.status.connected && tabs.browser_id.as_deref() == Some(t.status.browser_id.as_str()))
        .ok_or("No connected simulator tab. Open the simulator, click it, and leave the run stopped.")?;
    if matches!(tab.status.snapshot.status.as_str(), "running" | "paused" | "ready" | "preparing") {
        return Err("The simulator tab still has a run going. Press Stop in the sim, then start again.".into());
    }
    let browser = tab.status.browser_id.clone();
    // 2. control lease, renewed every 200 ms on its own thread
    let lease = request("POST", &format!("{server}/api/interfaces/control-ownership"),
        Some(&serde_json::json!({"target": {"kind": "browser", "id": browser, "vehicleId": "ego"}, "mode": "autonomous"})), None)?;
    let lease_id = lease["leaseId"].as_str().ok_or("lease response without leaseId")?.to_string();
    let token = lease["token"].as_str().ok_or("lease response without token")?.to_string();
    let stop = Arc::new(AtomicBool::new(false));
    let mut threads = vec![];
    {
        let (server, lease_id, token, stop) = (server.clone(), lease_id.clone(), token.clone(), stop.clone());
        threads.push(std::thread::spawn(move || {
            while !stop.load(Ordering::SeqCst) {
                let _ = request("POST", &format!("{server}/api/interfaces/control-ownership/{lease_id}/renew"), None, Some(&token));
                std::thread::sleep(Duration::from_millis(200));
            }
        }));
    }
    // 3. launch paused, with the lease
    let mut config = simcontrol::RunConfig::new(manifest);
    config.browser_id = Some(browser);
    config.autoplay = false;
    config.control_lease = Some(simcontrol::ControlLease { id: lease_id.clone(), token: token.clone() });
    let run = client.launch(config)?;
    let run_id = run.run_id().to_string();
    // 4. run_info for this run, republished every 200 ms (nodes treat a missing heartbeat as the run ending)
    let [x0, y0, x1, y1] = course.bounds;
    let (gw, gh) = (((x1 - x0) / 0.1).ceil() as u32, ((y1 - y0) / 0.1).ceil() as u32);
    let info = pb::RunInfo {
        header: Some(protocol::header(&run_id, 1, 0, "map")),
        schema_hash: protocol::fingerprint(),
        goal: Some(pb::Point2 { x: course.goal[0], y: course.goal[1] }),
        vehicle: Some(if course.car == "big-car" { big_car_spec() } else { minicar_spec() }),
        grid: Some(pb::Grid { origin: Some(pb::Point2 { x: x0, y: y0 }), resolution_m: 0.1, width: gw, height: gh,
                              weights: vec![0; (gw * gh) as usize] }),
        goal_tolerance_m: course.goal_tolerance,
        timeout_s: 180.0,
        mode: "autonomous".into(),
        control_path: None,
        control_lease_id: lease_id.clone(),
    };
    let transport = Transport::connect(&run_id)?;
    transport.publish("run_info", &info)?;
    {
        let stop = stop.clone();
        threads.push(std::thread::spawn(move || {
            while !stop.load(Ordering::SeqCst) {
                let _ = transport.publish("run_info", &info);
                std::thread::sleep(Duration::from_millis(200));
            }
        }));
    }
    Ok(Launched { run_id, run, server, lease_id, token, stop, threads })
}

impl Launched {
    /// 5a. Un-pause the run (call once we are subscribed and the planner is running).
    pub fn resume(&mut self) -> Res<()> {
        self.run.resume()?;
        Ok(())
    }

    /// 5b. Stop the run, stop renewing and heartbeating, and give the lease back.
    pub fn finish(mut self) {
        let _ = self.run.stop();
        self.stop.store(true, Ordering::SeqCst);
        for t in self.threads.drain(..) { let _ = t.join(); }
        let _ = request("DELETE", &format!("{}/api/interfaces/control-ownership/{}", self.server, self.lease_id), None, Some(&self.token));
    }
}
