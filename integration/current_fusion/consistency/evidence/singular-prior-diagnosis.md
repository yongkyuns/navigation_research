# Native prior qualification and singular stress diagnostic

The default native probe uses positive, physical-unit prior uncertainties and
retains the existing 51-row equation-check CSV. Its prior standard-deviation
magnitudes come from `Config::default().initialization.prior_std`. At the
equatorial fixture, ECEF x receives the 15 m radial sigma; ECEF y and z retain
10 m horizontal sigmas. Every other coordinate receives its existing configured
positive uncertainty magnitude. This is an independent, coordinate-wise lab
prior, not the complete production initializer and its induced correlations.
The zero-process-noise apertures remain a controlled mathematical experiment.

The unchanged independent checker passes all 51 rows: 34 `Applied`, 15
`DuplicateCell`, one `InconsistentCorridor`, and one `NoInformation`. Maximum
mean difference is 4.3543e-8 m and maximum covariance/cross difference is
4.7417e-7 m², within the existing 1e-5 absolute plus 2e-6 relative tolerance.
`positive-prior-validation.json` retains the results and source fingerprints.

## Why the original rank-two prior remains a separate stress case

The original prior is valid positive semidefinite input: only the two
horizontal position variances are nonzero, each 100 m². The covariance API
allows zero pivots for exact fixed directions. It would be incorrect to label
this input invalid merely because it is singular.

At 0.003 s, before the third road update, `joint_covariance_valid` rejects the
already predicted full joint covariance. Its scaled elimination pivot at state
index 4, ECEF y velocity, is -1.59817541018163867e-4, below the unchanged -2e-5
threshold. No interval downdate or state reset has occurred at this epoch.

Full navigation propagation introduces extremely small, nearly perfectly
correlated components from the two uncertain coordinates. The stored radial
position variance is about 8.0021e-35 m² and the y-velocity variance is about
2.1162e-15 (m/s)². The diagonally scaled joint matrix has minimum eigenvalue
about -6.3049e-8. During the unpivoted check, small positive pivots of about
1.9711e-8 and 1.9442e-10 amplify the floating-point residuals. The retained JSON
contains the nonzero covariance blocks, pivot sequence, and instrumentation
evidence from a disposable copy.

A 16-step control with corridors too wide to provide information reproduces
the identical step-3 rejection and pivot with **zero applied road factors**.
The observation therefore diagnoses a finite-precision limitation of dense
propagation and full-joint validation for an exactly rank-deficient prior. It
does not establish an error in the road interval or Schmidt equations. No
production covariance floor, numerical tolerance, or validity gate changed.

## Executable stress contract

Run the same executable with `--singular-stress`. It preserves all six original
rank-two scenarios and adds `no_information_propagation_control`, producing a
separate 67-event JSON object with schema `road-singular-stress-v1`.

Exit status 0 and `passed: true` mean the recorded numerical rejection pattern
was reproduced safely. They do **not** mean that the singular case passed the
positive-prior equation qualification. A changed pattern or failed preservation
check produces a nonzero exit status. Unknown or repeated CLI arguments exit
with status 2.

The diagnostic expects one early `InvalidCovariance` at step 3 in each of the
straight, turn, and no-information control scenarios. For every rejected factor,
the probe checks bitwise agreement with ordinary prediction for the complete
public nominal state, full 21×21 covariance, 21×2 map cross block, and epochs;
used-cell count must remain unchanged. The fixed map covariance is checked
bitwise at every event. The no-information control consumes zero cells.

Aggregate stress results are 32 `Applied`, 15 `DuplicateCell`, 16
`NoInformation`, one `InconsistentCorridor`, and three `InvalidCovariance`.
`singular-stress.json` retains every event and its preservation result.

A runner can verify the contract independently of the equation checker:

```python
completed = subprocess.run(
    [str(probe), "--singular-stress"],
    capture_output=True, text=True, check=True, timeout=60,
)
stress = json.loads(completed.stdout)
assert stress["schema"] == "road-singular-stress-v1"
assert stress["passed"] and stress["known_limitation_reproduced"]
assert stress["rejections_preserve_prediction"]
assert stress["rows"] == 67 and stress["control_applied_factors"] == 0
```

The default runner and independent Python checker are unchanged. Numerical
robustness improvements should be qualified separately; if the known rejection
is deliberately resolved, update this stress expectation with that evidence.
