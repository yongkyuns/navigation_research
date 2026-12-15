//! Qualification adapter for the upstream evaluator, copied unchanged into both
//! builds. It records existing full-resolution outputs as IEEE-754 bits. There
//! is no estimator, map association, plotting, or replay implementation here.

use std::fs::{self, OpenOptions};
use std::io::{BufWriter, Write};
use std::path::Path;

use anyhow::{Context, Result};
use fusion_tools::visualizer::model::Trace;
use fusion_tools::visualizer::pipeline::FusionTuningConfig;
use fusion_tools::visualizer::replay_job::{
    GenericReplayCsvInputs, GenericReplayJobRequest, run_generic_replay_request,
};

fn number(out: &mut impl Write, value: u64) -> Result<()> {
    out.write_all(&value.to_le_bytes())?;
    Ok(())
}

fn text(out: &mut impl Write, value: &str) -> Result<()> {
    number(out, value.len() as u64)?;
    out.write_all(value.as_bytes())?;
    Ok(())
}

fn traces(out: &mut impl Write, name: &str, values: &[Trace]) -> Result<()> {
    text(out, name)?;
    number(out, values.len() as u64)?;
    for trace in values {
        text(out, &trace.name)?;
        number(out, trace.points.len() as u64)?;
        for point in &trace.points {
            for value in point {
                number(out, value.to_bits())?;
            }
        }
    }
    Ok(())
}

fn optional_csv(dir: &Path, name: &str) -> Result<Option<String>> {
    let path = dir.join(name);
    if path.exists() {
        Ok(Some(fs::read_to_string(path)?))
    } else {
        Ok(None)
    }
}

fn main() -> Result<()> {
    let args: Vec<_> = std::env::args_os().collect();
    anyhow::ensure!(
        (3..=4).contains(&args.len()),
        "usage: baseline_probe DATASET_DIRECTORY OUTPUT [NAVIGATION_PROFILE_JSON]"
    );
    let dir = Path::new(&args[1]);
    let mut inputs = GenericReplayCsvInputs::new(
        fs::read_to_string(dir.join("imu.csv"))?,
        fs::read_to_string(dir.join("gnss.csv"))?,
    );
    inputs.reference_attitude_csv = optional_csv(dir, "reference_attitude.csv")?;
    inputs.reference_mount_csv = optional_csv(dir, "reference_mount.csv")?;
    inputs.reference_position_csv = optional_csv(dir, "reference_position.csv")?;
    inputs.reference_motion_csv = optional_csv(dir, "reference_motion.csv")?;
    let mut request = GenericReplayJobRequest::new(inputs);
    if let Some(path) = args.get(3) {
        request.filter_cfg =
            serde_json::from_str::<FusionTuningConfig>(&fs::read_to_string(path)?)?;
    }
    let mut profile = serde_json::to_value(request.filter_cfg)?;
    // The research-only switch is not part of upstream's physical profile.
    profile
        .as_object_mut()
        .expect("profile object")
        .remove("roadMode");
    eprintln!("navigation_profile={profile}");
    let profile = serde_json::to_vec(&profile)?;
    eprintln!(
        "type_size sensor_fusion={} navigation_filter={}",
        std::mem::size_of::<sensor_fusion::SensorFusion>(),
        std::mem::size_of::<sensor_fusion::navigation::NavigationFilter>()
    );
    let data = run_generic_replay_request(request)?.plot_data;
    let mut out = BufWriter::new(
        OpenOptions::new()
            .create_new(true)
            .write(true)
            .open(&args[2])
            .context("create new qualification output")?,
    );
    text(&mut out, "upstream-evaluator-baseline-v1")?;
    number(&mut out, profile.len() as u64)?;
    out.write_all(&profile)?;
    number(&mut out, u64::from(data.navigation_initialized))?;
    number(&mut out, u64::from(data.navigation_degraded))?;
    number(&mut out, u64::from(data.navigation_health_reason_mask))?;
    macro_rules! record {
        ($($field:ident),+ $(,)?) => { $(traces(&mut out, stringify!($field), &data.$field)?;)+ };
    }
    record!(
        navigation_cmp_pos,
        navigation_cmp_vel,
        navigation_cmp_att,
        navigation_meas_gyro,
        navigation_meas_accel,
        navigation_bias_gyro,
        navigation_bias_accel,
        navigation_cov_bias,
        navigation_cov_nonbias,
        navigation_mount_sigma,
        navigation_mount_dx,
        navigation_nhc_mount_dx,
        navigation_nhc_innovation,
        navigation_nhc_nis,
        navigation_nhc_h_mount_norm,
        navigation_misalignment,
        navigation_map,
        align_cmp_att,
        align_res_vel,
        align_axis_err,
        align_motion,
        align_flags,
        align_roll_contrib,
        align_pitch_contrib,
        align_yaw_contrib,
        align_cov,
    );
    number(&mut out, data.map_cursor.len() as u64)?;
    for point in &data.map_cursor {
        text(&mut out, &point.trace_name)?;
        for value in [point.t_s, point.lon_deg, point.lat_deg] {
            number(&mut out, value.to_bits())?;
        }
        number(&mut out, u64::from(point.yaw_deg.is_some()))?;
        if let Some(value) = point.yaw_deg {
            number(&mut out, value.to_bits())?;
        }
    }
    number(&mut out, data.navigation_map_heading.len() as u64)?;
    for point in &data.navigation_map_heading {
        for value in [point.t_s, point.lon_deg, point.lat_deg, point.yaw_deg] {
            number(&mut out, value.to_bits())?;
        }
    }
    out.flush()?;
    Ok(())
}
