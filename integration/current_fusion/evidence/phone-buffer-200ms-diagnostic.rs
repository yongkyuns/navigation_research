use anyhow::{Result, bail};
use fusion_tools::datasets::generic_replay::{load_imu_samples, load_gnss_samples, fusion_imu_sample, fusion_gnss_sample};
use fusion_tools::eval::replay::{for_each_event, ReplayEvent};
use fusion_tools::visualizer::pipeline::FusionTuningConfig;
use std::path::Path;

fn main() -> Result<()> {
    let args: Vec<_> = std::env::args().collect();
    let directory = Path::new(&args[1]);
    let imu = load_imu_samples(directory)?;
    let gnss = load_gnss_samples(directory)?;
    let mut profile = FusionTuningConfig::default();
    profile.buffer_latency_s = 0.2;
    eprintln!("EXPLICIT BUFFER SENSITIVITY RUN: buffer_latency_s={:.12}; upstream defaults otherwise; no input changes or skipped events", profile.buffer_latency_s);
    let mut fusion = profile.create_filter(None)?;
    let mut seen = [0usize; 2];
    let mut latest_imu = None;
    let mut minimum_margin_s = f64::INFINITY;
    let mut delay_range = [f64::INFINITY, f64::NEG_INFINITY];
    let input_result = for_each_event(&imu, &gnss, |event| -> Result<()> {
        let update = match event {
            ReplayEvent::Imu(_, sample) => {
                seen[0] += 1;
                latest_imu = Some(sample.t_s);
                fusion.process_imu(fusion_imu_sample(*sample))
            }
            ReplayEvent::Gnss(i, sample) => {
                seen[1] += 1;
                if let Some(filter) = fusion.navigation() {
                    let delay = f64::from(filter.state().delay_s);
                    let margin = sample.t_s - delay - filter.epoch_s();
                    minimum_margin_s = minimum_margin_s.min(margin);
                    if i == 543 || margin <= 0. {
                        eprintln!("gnss index={i} stamp={:.12} latest_imu={:.12} filter_epoch={:.12} delay={:.12} corrected_stamp={:.12} margin_s={:.12}", sample.t_s, latest_imu.unwrap_or(f64::NAN), filter.epoch_s(), delay, sample.t_s-delay, margin);
                    }
                }
                fusion.process_gnss(fusion_gnss_sample(*sample))
            }
        };
        if let Some(filter) = fusion.navigation() {
            let delay = f64::from(filter.state().delay_s);
            delay_range[0] = delay_range[0].min(delay);
            delay_range[1] = delay_range[1].max(delay);
        }
        if let Some(error) = update.error { bail!("{error:?}"); }
        Ok(())
    });
    eprintln!("input_result={input_result:?}; delivered_imu={}/{} delivered_gnss={}/{}", seen[0], imu.len(), seen[1], gnss.len());
    input_result?;
    let eof = fusion.end_trip();
    eprintln!("eof_error={:?}", eof.error);
    if let Some(filter) = fusion.navigation() {
        let delay = f64::from(filter.state().delay_s);
        delay_range[0] = delay_range[0].min(delay);
        delay_range[1] = delay_range[1].max(delay);
        eprintln!("final_filter_epoch_s={:.12} final_input_imu_epoch_s={:.12} final_delay_s={:.12}", filter.epoch_s(), imu.last().unwrap().t_s, delay);
    }
    eprintln!("learned_delay_range_s=[{:.12},{:.12}] minimum_receiver_admission_margin_s={minimum_margin_s:.12}", delay_range[0], delay_range[1]);
    if let Some(error) = eof.error { bail!("EOF: {error:?}"); }
    Ok(())
}
