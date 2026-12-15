//! JSON adapter for the existing POC matcher; no matching algorithm is copied.
use anyhow::{Result, ensure};
use fusion_tools::visualizer::road_map::{RoadGraph, RoadMatcher};
use serde::Deserialize;
use serde_json::json;
use std::{
    fs,
    io::{self, Write},
};

#[derive(Deserialize)]
struct Observation {
    epoch_s: f64,
    available_s: f64,
    position_en_m: [f64; 2],
    velocity_en_mps: [f64; 2],
    covariance_en_m2: [[f64; 2]; 2],
}

#[derive(Deserialize)]
struct Input {
    graph: serde_json::Value,
    observations: Vec<Observation>,
}

fn main() -> Result<()> {
    let path = std::env::args()
        .nth(1)
        .ok_or_else(|| anyhow::anyhow!("expected input JSON path"))?;
    let input: Input = serde_json::from_str(&fs::read_to_string(path)?)?;
    let graph = RoadGraph::from_json(&input.graph.to_string())?;
    let mut matcher = RoadMatcher::default();
    let mut rows = Vec::new();
    let mut previous = (f64::NEG_INFINITY, f64::NEG_INFINITY);
    for observation in input.observations {
        ensure!(
            observation.epoch_s.is_finite()
                && observation.available_s.is_finite()
                && observation.epoch_s > previous.0
                && observation.available_s >= previous.1
                && observation.available_s >= observation.epoch_s,
            "invalid observation timing"
        );
        previous = (observation.epoch_s, observation.available_s);
        let result = matcher.associate(
            &graph,
            observation.epoch_s,
            observation.position_en_m,
            observation.velocity_en_mps,
            observation.covariance_en_m2,
        );
        rows.push(json!({"epoch_s": observation.epoch_s,
            "available_s": observation.available_s, "published_s": observation.available_s,
            "road_edge_id": result.selected_edge_id, "status": result.reason,
            "candidates": result.candidates, "queried_legs": result.queried_legs,
            "score_kind": "relative geometric support, not calibrated road probability"}));
    }
    serde_json::to_writer(
        io::stdout().lock(),
        &json!({"engine":"current_native", "rows":rows}),
    )?;
    io::stdout().write_all(b"\n")?;
    Ok(())
}
