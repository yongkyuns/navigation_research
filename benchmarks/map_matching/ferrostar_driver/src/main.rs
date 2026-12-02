//! Thin JSON adapter to the actual pinned Ferrostar snapping function.
//! A supplied route is an additional prior; this is not the full navigation SDK.
use ferrostar::{
    algorithms::snap_user_location_to_line,
    models::{GeographicCoordinate, UserLocation},
};
use geo::LineString;
use serde::Deserialize;
use serde_json::{Value, json};
use std::{io, time::{Duration, Instant, UNIX_EPOCH}};

#[derive(Deserialize)]
struct Sample {
    id: u64,
    t: f64,
    lon: f64,
    lat: f64,
    horizontal_accuracy_m: f64,
    map_available: bool,
}

#[derive(Deserialize)]
struct Case {
    case_id: String,
    #[serde(default)]
    route: Option<Vec<[f64; 2]>>,
    samples: Vec<Sample>,
}

#[derive(Deserialize)]
struct Input { cases: Vec<Case> }

fn valid_coordinate(lon: f64, lat: f64) -> bool {
    lon.is_finite() && lat.is_finite() && (-180.0..=180.0).contains(&lon)
        && (-90.0..=90.0).contains(&lat)
}

fn run(case: Case) -> Result<Value, String> {
    let Some(route) = case.route else {
        return Ok(json!({
            "case_id": case.case_id, "regime": "supplied_planned_route",
            "status": "not_applicable", "reason": "No planned route supplied",
            "points": case.samples.iter().map(|p| json!({"id":p.id,"matched":false,"reason":"no_planned_route"})).collect::<Vec<_>>(),
            "request_ms": [],
        }));
    };
    if route.len() < 2 || route.iter().any(|p| !valid_coordinate(p[0], p[1])) {
        return Err(format!("Invalid planned route in {}", case.case_id));
    }
    let line: LineString = route.iter().map(|p| (p[0], p[1])).collect();
    let mut points = Vec::with_capacity(case.samples.len());
    let mut timings = Vec::new();
    for sample in case.samples {
        if !sample.map_available {
            points.push(json!({"id":sample.id,"matched":false,"reason":"map_unavailable"}));
            continue;
        }
        if !valid_coordinate(sample.lon, sample.lat) || !sample.t.is_finite()
            || sample.t < 0.0 || !sample.horizontal_accuracy_m.is_finite()
            || sample.horizontal_accuracy_m <= 0.0 {
            return Err(format!("Invalid input in {} at {}", case.case_id, sample.id));
        }
        let location = UserLocation {
            coordinates: GeographicCoordinate { lng:sample.lon, lat:sample.lat },
            horizontal_accuracy: sample.horizontal_accuracy_m,
            course_over_ground: None,
            timestamp: UNIX_EPOCH + Duration::from_secs_f64(sample.t),
            speed: None,
        };
        let started = Instant::now();
        let snapped = snap_user_location_to_line(location, &line);
        timings.push(started.elapsed().as_secs_f64() * 1000.0);
        if !valid_coordinate(snapped.coordinates.lng, snapped.coordinates.lat) {
            return Err(format!("Nonfinite output in {} at {}", case.case_id, sample.id));
        }
        points.push(json!({"id":sample.id,"matched":true,
            "lon":snapped.coordinates.lng,"lat":snapped.coordinates.lat}));
    }
    Ok(json!({"case_id":case.case_id,"regime":"supplied_planned_route",
        "points":points,"request_ms":timings,"errors":[]}))
}

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let input: Input = serde_json::from_reader(io::stdin().lock())?;
    let cases = input.cases.into_iter().map(run).collect::<Result<Vec<_>,_>>()?;
    serde_json::to_writer(io::stdout().lock(), &json!({"cases":cases}))?;
    Ok(())
}
