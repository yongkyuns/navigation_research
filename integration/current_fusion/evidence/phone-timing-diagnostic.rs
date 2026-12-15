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
    let profile = FusionTuningConfig::default();
    eprintln!("profile buffer_latency_s={:.12} initial_delay_s={:.12}", profile.buffer_latency_s, profile.initialization.delay_s);
    let mut fusion = profile.create_filter(None)?;
    let mut latest_imu = None;
    let mut last_good_gnss = None;
    let mut delay_min = f64::INFINITY;
    let mut delay_max = f64::NEG_INFINITY;
    let result = for_each_event(&imu, &gnss, |event| -> Result<()> {
        let update = match event {
            ReplayEvent::Imu(i, sample) => {
                latest_imu = Some(sample.t_s);
                let update = fusion.process_imu(fusion_imu_sample(*sample));
                if let Some(filter) = fusion.navigation() {
                    delay_min = delay_min.min(f64::from(filter.state().delay_s));
                    delay_max = delay_max.max(f64::from(filter.state().delay_s));
                }
                if update.error.is_some() { eprintln!("failed imu index={i} stamp={:.12}",sample.t_s); }
                update
            }
            ReplayEvent::Gnss(i, sample) => {
                if sample.t_s >= 538. {
                    if let Some(filter) = fusion.navigation() {
                        let delay = f64::from(filter.state().delay_s);
                        eprintln!("gnss index={i} stamp={:.12} latest_imu={:.12} filter_epoch={:.12} delay={:.12} corrected_stamp={:.12} margin_s={:.12} last_good_gnss={:?}", sample.t_s, latest_imu.unwrap_or(f64::NAN), filter.epoch_s(), delay, sample.t_s-delay, sample.t_s-delay-filter.epoch_s(), last_good_gnss);
                    }
                }
                let update = fusion.process_gnss(fusion_gnss_sample(*sample));
                if update.error.is_none() { last_good_gnss = Some(sample.t_s); }
                update
            }
        };
        if let Some(error) = update.error { bail!("{error:?}"); }
        Ok(())
    });
    eprintln!("delay_min={delay_min:.12} delay_max={delay_max:.12} final_result={result:?}");
    result
}
