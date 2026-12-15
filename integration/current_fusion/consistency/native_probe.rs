//! Emit actual public-API priors/posteriors; no interval-update equations here.
//! Install as tools/examples/road_consistency_probe.rs in a prepared checkout.
//! Default: positive-prior equation-check CSV. --singular-stress: separate JSON
//! diagnosis of a valid rank-two prior and transactional numerical rejection.

use sensor_fusion::Config;
use sensor_fusion::navigation::covariance::Udu;
use sensor_fusion::navigation::geodetic::{EARTH_RATE, Ecef, Position, Vector3};
use sensor_fusion::navigation::prediction::{self, ImuInput};
use sensor_fusion::navigation::{
    ImuInterval, NavigationFilter, NominalState, Observations, SpectralDensity,
};
use sensor_fusion::research_road::{CorridorObservation, CorridorStatus, MapPrior};
use stack_algebra::{Matrix, Vector};

#[derive(Clone, Copy, PartialEq, Eq)]
enum Mode {
    EquationCheck,
    SingularStress,
}

struct StressEvent {
    scenario: &'static str,
    step: u64,
    status: CorridorStatus,
    used_cells: usize,
    rejection_preserves_prediction: Option<bool>,
    interval_moments_evaluated: bool,
}

fn same_f32_bits(left: &[f32], right: &[f32]) -> bool {
    left.len() == right.len()
        && left
            .iter()
            .zip(right)
            .all(|(a, b)| a.to_bits() == b.to_bits())
}

fn run(
    mode: Mode,
    name: &'static str,
    count: u64,
    map_variance: f32,
    local_variance: f32,
    width: f32,
    offset: f64,
) -> Vec<StressEvent> {
    let mut values = [0.0; 23];
    values[0] = 6_378_137.0;
    values[6] = 1.0;
    values[16] = 1.0;
    let state = NominalState::from_array(values).unwrap();
    let mut config = Config::default().filter;
    config.covariance_stride = core::num::NonZeroU16::new(1).unwrap();
    // Controlled zero-noise apertures, not a proposed physical sensor profile.
    config.noise.imu = SpectralDensity::diagonal(Vector::zeros()).unwrap();
    config.noise.bias_clock = SpectralDensity::diagonal(Vector::zeros()).unwrap();
    config.noise.rear_axle = SpectralDensity::diagonal(Vector::zeros()).unwrap();
    config.noise.gyro_turn = SpectralDensity::diagonal(Vector::zeros()).unwrap();
    let variances = match mode {
        Mode::EquationCheck => {
            // Physical-unit uncertainty magnitudes, not the full production
            // initializer (which also induces coordinate correlations).
            let startup_std = Config::default().initialization.prior_std;
            let mut variances = startup_std.map(|sigma| sigma * sigma).into_array();
            // At the equator ECEF x is radial; retain 10 m horizontal sigmas.
            variances[0] = startup_std[2] * startup_std[2];
            variances[1] = startup_std[0] * startup_std[0];
            variances[2] = startup_std[1] * startup_std[1];
            variances
        }
        Mode::SingularStress => {
            // Valid PSD input: exactly known nonhorizontal coordinates.
            // Retain this numerical stress case without adding a variance floor.
            let mut variances = [0.0; 21];
            variances[1] = 100.0;
            variances[2] = 100.0;
            variances
        }
    };
    let mut filter = NavigationFilter::new(
        config,
        state,
        Udu::from_diagonal(Vector::from_array(variances)).unwrap(),
        0.0,
    )
    .unwrap();
    filter
        .enable_research_road(
            MapPrior::new(
                1,
                [
                    Vector3::<Ecef>::new(0.0, 1.0, 0.0),
                    Vector3::new(0.0, 0.0, 1.0),
                ],
                Matrix::eye() * map_variance,
            )
            .unwrap(),
        )
        .unwrap();

    let mut events = Vec::new();
    for step in 1..=count {
        let normal = if name == "shared_translation_turn" && step > 8 {
            [1.0_f64, 0.0]
        } else {
            [0.0_f64, 1.0]
        };
        let tangent = [normal[1], -normal[0]];
        let cell = if name == "persistent_cell_revisit" {
            1
        } else {
            step
        };
        let interval = ImuInterval {
            start_s: filter.epoch_s(),
            end_s: step as f64 * 0.001,
            input: ImuInput {
                specific_force: Vector3::from_vector(
                    (-prediction::gravity(filter.state().x_e).0).into_vector(),
                ),
                angular_rate: Vector3::from_vector(EARTH_RATE.into_vector()),
            },
        };
        let mut predicted = filter.clone();
        predicted.step(interval, Observations::default()).unwrap();
        assert_eq!(predicted.covariance_epoch_s(), predicted.epoch_s());
        let before = predicted.research_road_snapshot().unwrap();
        assert_eq!(before.covariance_epoch_s, predicted.epoch_s());
        filter
            .step_with_road(
                interval,
                Observations::default(),
                Some(CorridorObservation {
                    epoch_s: interval.end_s,
                    patch_id: 1,
                    cell_id: cell,
                    point_e: Position::new(
                        6_378_137.0,
                        -100.0 * tangent[0] + offset * normal[0],
                        -100.0 * tangent[1] + offset * normal[1],
                    ),
                    tangent_e: Vector3::new(0.0, tangent[0], tangent[1]),
                    length_m: 200.0,
                    normal_e: Vector3::new(0.0, normal[0] as f32, normal[1] as f32),
                    half_width_m: width,
                    local_variance_m2: local_variance,
                }),
            )
            .unwrap();
        let after = filter.research_road_snapshot().unwrap();
        let report = filter.research_road_report().unwrap();
        let status = report.status;
        let p0 = predicted.covariance().to_covariance();
        let p1 = filter.covariance().to_covariance();
        // Check the complete public state/covariance, not just the 2-D export.
        // A rejected factor may record its report but must retain prediction.
        let rejection_preserves_prediction = (!report.applied()).then(|| {
            filter.state().to_array().map(f64::to_bits)
                == predicted.state().to_array().map(f64::to_bits)
                && filter.epoch_s().to_bits() == predicted.epoch_s().to_bits()
                && filter.covariance_epoch_s().to_bits() == predicted.covariance_epoch_s().to_bits()
                && same_f32_bits(p0.as_slice(), p1.as_slice())
                && same_f32_bits(
                    before.cross_covariance.as_slice(),
                    after.cross_covariance.as_slice(),
                )
                && before.covariance_epoch_s.to_bits() == after.covariance_epoch_s.to_bits()
                && before.used_cells == after.used_cells
        });
        assert!(same_f32_bits(
            before.map_covariance_m2.as_slice(),
            after.map_covariance_m2.as_slice(),
        ));
        if mode == Mode::SingularStress {
            events.push(StressEvent {
                scenario: name,
                step,
                status,
                used_cells: after.used_cells,
                rejection_preserves_prediction,
                interval_moments_evaluated: report.interval_probability.is_some(),
            });
            continue;
        }
        assert_ne!(rejection_preserves_prediction, Some(false));
        let mut row = vec![
            name.to_string(),
            step.to_string(),
            cell.to_string(),
            format!("{status:?}"),
            after.used_cells.to_string(),
        ];
        let numbers = [
            normal[0],
            normal[1],
            offset,
            width as f64,
            local_variance as f64,
            predicted.state().x_e[1],
            predicted.state().x_e[2],
            p0[(1, 1)] as f64,
            p0[(1, 2)] as f64,
            p0[(2, 2)] as f64,
            before.cross_covariance[(1, 0)] as f64,
            before.cross_covariance[(1, 1)] as f64,
            before.cross_covariance[(2, 0)] as f64,
            before.cross_covariance[(2, 1)] as f64,
            before.map_covariance_m2[(0, 0)] as f64,
            before.map_covariance_m2[(0, 1)] as f64,
            before.map_covariance_m2[(1, 1)] as f64,
            filter.state().x_e[1],
            filter.state().x_e[2],
            p1[(1, 1)] as f64,
            p1[(1, 2)] as f64,
            p1[(2, 2)] as f64,
            after.cross_covariance[(1, 0)] as f64,
            after.cross_covariance[(1, 1)] as f64,
            after.cross_covariance[(2, 0)] as f64,
            after.cross_covariance[(2, 1)] as f64,
            after.map_covariance_m2[(0, 0)] as f64,
            after.map_covariance_m2[(0, 1)] as f64,
            after.map_covariance_m2[(1, 1)] as f64,
        ];
        row.extend(numbers.map(|value| format!("{value:.17e}")));
        println!("{}", row.join(","));
    }
    events
}

fn print_stress_report(events: &[StressEvent]) -> bool {
    let expected_statuses_observed = events.iter().all(|event| {
        let expected = match event.scenario {
            "shared_translation_straight" | "shared_translation_turn" => {
                if event.step == 3 {
                    CorridorStatus::InvalidCovariance
                } else {
                    CorridorStatus::Applied
                }
            }
            "no_information_propagation_control" => {
                if event.step == 3 {
                    CorridorStatus::InvalidCovariance
                } else {
                    CorridorStatus::NoInformation
                }
            }
            "persistent_cell_revisit" if event.step > 1 => CorridorStatus::DuplicateCell,
            "rejected_far" => CorridorStatus::InconsistentCorridor,
            "uninformative_wide" => CorridorStatus::NoInformation,
            _ => CorridorStatus::Applied,
        };
        event.status == expected
    });
    let rejections_preserve_prediction = events
        .iter()
        .all(|event| event.rejection_preserves_prediction != Some(false));
    let early_covariance_rejections = events
        .iter()
        .filter(|event| {
            event.status == CorridorStatus::InvalidCovariance && !event.interval_moments_evaluated
        })
        .count();
    let control_applied_factors = events
        .iter()
        .filter(|event| {
            event.scenario == "no_information_propagation_control"
                && event.status == CorridorStatus::Applied
        })
        .count();
    let known_limitation_reproduced =
        expected_statuses_observed && early_covariance_rejections == 3;
    let passed = events.len() == 67
        && known_limitation_reproduced
        && rejections_preserve_prediction
        && control_applied_factors == 0;
    // Only fixed fixture names and enum variants are inserted into JSON strings.
    println!(
        "{{\"schema\":\"road-singular-stress-v1\",\"diagnostic_only\":true,\"initial_navigation_prior\":\"valid positive-semidefinite rank-two\",\"passed\":{passed},\"rows\":{},\"known_limitation_reproduced\":{known_limitation_reproduced},\"rejections_preserve_prediction\":{rejections_preserve_prediction},\"early_covariance_rejections\":{early_covariance_rejections},\"control_applied_factors\":{control_applied_factors},\"events\":[",
        events.len()
    );
    for (index, event) in events.iter().enumerate() {
        let preserved = match event.rejection_preserves_prediction {
            None => "null",
            Some(true) => "true",
            Some(false) => "false",
        };
        println!(
            "{}{{\"scenario\":\"{}\",\"step\":{},\"status\":\"{:?}\",\"used_cells\":{},\"rejection_preserves_prediction\":{preserved},\"interval_moments_evaluated\":{}}}",
            if index == 0 { "" } else { "," },
            event.scenario,
            event.step,
            event.status,
            event.used_cells,
            event.interval_moments_evaluated,
        );
    }
    println!("]}}");
    passed
}

fn main() {
    let args: Vec<_> = std::env::args().skip(1).collect();
    let mode = match args.as_slice() {
        [] => Mode::EquationCheck,
        [flag] if flag == "--singular-stress" => Mode::SingularStress,
        [flag] if flag == "--help" || flag == "-h" => {
            println!(
                "Usage: road_consistency_probe [--singular-stress]\n\
                 Default: 51-row positive-prior equation-check CSV.\n\
                 --singular-stress: separate JSON numerical stress diagnostic; \
                 exit 0 confirms the recorded rejection pattern and transactional safety."
            );
            return;
        }
        _ => {
            eprintln!("Usage: road_consistency_probe [--singular-stress]");
            std::process::exit(2);
        }
    };
    if mode == Mode::EquationCheck {
        println!(
            "scenario,step,cell_id,status,used_cells,normal_e,normal_n,offset_m,half_width_m,local_variance_m2,prior_mean_e,prior_mean_n,prior_p_ee,prior_p_en,prior_p_nn,prior_c_ee,prior_c_en,prior_c_ne,prior_c_nn,prior_u_ee,prior_u_en,prior_u_nn,post_mean_e,post_mean_n,post_p_ee,post_p_en,post_p_nn,post_c_ee,post_c_en,post_c_ne,post_c_nn,post_u_ee,post_u_en,post_u_nn"
        );
    }
    let mut events = Vec::new();
    for (name, count, map_variance, local_variance, width, offset) in [
        ("single_offset_interval", 1, 9.0, 1.0, 2.0, 8.0),
        ("shared_translation_straight", 16, 9.0, 1.0, 2.0, 0.0),
        ("shared_translation_turn", 16, 9.0, 1.0, 2.0, 0.0),
        ("persistent_cell_revisit", 16, 0.25, 9.0, 1.0, 0.0),
        ("rejected_far", 1, 9.0, 1.0, 1.0, 1000.0),
        ("uninformative_wide", 1, 9.0, 1.0, 1e6, 0.0),
    ] {
        events.extend(run(
            mode,
            name,
            count,
            map_variance,
            local_variance,
            width,
            offset,
        ));
    }
    if mode == Mode::SingularStress {
        events.extend(run(
            mode,
            "no_information_propagation_control",
            16,
            9.0,
            1.0,
            1e6,
            0.0,
        ));
        if !print_stress_report(&events) {
            std::process::exit(1);
        }
    }
}
