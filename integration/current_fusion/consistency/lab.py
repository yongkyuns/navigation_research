"""Controlled truth for the finite-width map update used by the research POC.

The latent state is [position E, position N, map translation E, translation N].
It describes a constant position error along an exactly known relative path,
not a simulated IMU/navigation system. For cell j we observe the event
    abs(n_j . (position - translation) - offset_j + local_error_j) <= width_j.
Translation is drawn once per independent trial. Local error is drawn once per
canonical cell, so observing the same static cell twice is the same event.

Truth samples are independent draws from the joint Gaussian prior, accepted
only when all UNIQUE declared events hold. This gives a defined conditional
posterior without deriving geometry from truth or inventing road labels. Each
scenario reports FINAL-event coverage only: using its final conditioned sample
to score an earlier prefix would condition that score on future evidence.
"""

from __future__ import annotations

from dataclasses import asdict, dataclass
import hashlib
import math
import random
import struct


MIN_INTERVAL_PROBABILITY = math.exp(-12.0)  # Same explicit POC admission gate.
ELLIPSE_95_2D = -2.0 * math.log(0.05)


@dataclass(frozen=True)
class Cell:
    identity: str
    normal: tuple[float, float]
    offset_m: float = 0.0
    half_width_m: float = 2.0
    local_variance_m2: float = 1.0


@dataclass(frozen=True)
class Scenario:
    name: str
    cells: tuple[Cell, ...]
    position_sigma_m: float = 10.0
    map_sigma_m: float = 3.0


@dataclass
class JointMoments:
    mean: list[float]
    covariance: list[list[float]]


@dataclass(frozen=True)
class IntervalMoments:
    probability: float
    standard_mean: float
    standard_variance: float


def dot(a, b):
    return math.fsum(x * y for x, y in zip(a, b))


def matmul(a, b):
    return [[dot(row, col) for col in zip(*b)] for row in a]


def transpose(a):
    return [list(row) for row in zip(*a)]


def gaussian_interval(distance: float, sigma: float, width: float) -> IntervalMoments | None:
    """Closed-form truncated-normal moments, independent of the Rust quadrature.

The values are moments of Z=(Y-distance)/sigma given -width <= Y <= width.
None is the POC probability gate. Fixed tests avoid ill-conditioned, extremely
narrow tail intervals; a failed variance calculation is never repaired.
"""
    if not all(math.isfinite(x) for x in (distance, sigma, width)) or min(sigma, width) <= 0:
        raise ValueError("Finite distance and positive sigma/half-width required")
    lo, hi = (-width - distance) / sigma, (width - distance) / sigma
    root_two = math.sqrt(2.0)
    if lo >= 0:
        mass = (math.erfc(lo / root_two) - math.erfc(hi / root_two)) * 0.5
    elif hi <= 0:
        mass = (math.erfc(-hi / root_two) - math.erfc(-lo / root_two)) * 0.5
    else:
        mass = (math.erf(hi / root_two) - math.erf(lo / root_two)) * 0.5
    if mass < MIN_INTERVAL_PROBABILITY:
        return None
    density = lambda z: math.exp(-0.5 * z * z) / math.sqrt(2.0 * math.pi)
    left, right = density(lo), density(hi)
    mean = (left - right) / mass
    variance = 1.0 + (lo * left - hi * right) / mass - mean * mean
    if not math.isfinite(variance) or not -1e-12 <= variance <= 1.0 + 1e-12:
        raise ArithmeticError("Closed-form interval variance lost numerical accuracy")
    return IntervalMoments(mass, mean, min(1.0, max(0.0, variance)))


def quadrature_interval(distance: float, sigma: float, width: float,
                        steps: int = 12000) -> IntervalMoments | None:
    """Independent composite Simpson integration in physical lateral units.

Bounds beyond fourteen sigma omit less than 2e-44 total mass. This reference
uses neither the closed-form CDF differences nor native Gauss nodes.
"""
    if steps < 2 or steps % 2 or not all(math.isfinite(x) for x in (distance, sigma, width)):
        raise ValueError("Finite interval parameters and an even step count required")
    if sigma <= 0 or width <= 0:
        raise ValueError("Positive sigma and half-width required")
    left, right = max(-width, distance - 14 * sigma), min(width, distance + 14 * sigma)
    if left >= right:
        return None
    step, center = (right - left) / steps, (left + right) * 0.5
    samples = []
    for i in range(steps + 1):
        y = left + i * step
        z = (y - distance) / sigma
        weight = 1 if i in (0, steps) else (4 if i % 2 else 2)
        density = weight * math.exp(-0.5 * z * z) / (sigma * math.sqrt(2.0 * math.pi))
        samples.append((density, (y - center) / sigma))
    integral = math.fsum(p for p, _ in samples)
    mass = integral * step / 3.0
    if mass < MIN_INTERVAL_PROBABILITY:
        return None
    centered_mean = math.fsum(p * z for p, z in samples) / integral
    variance = math.fsum(p * (z - centered_mean) ** 2 for p, z in samples) / integral
    return IntervalMoments(min(1.0, mass), (center - distance) / sigma + centered_mean, variance)


def prior(scenario: Scenario) -> JointMoments:
    variances = [scenario.position_sigma_m ** 2] * 2 + [scenario.map_sigma_m ** 2] * 2
    return JointMoments([0.0] * 4, [[variances[i] if i == j else 0.0 for j in range(4)]
                                   for i in range(4)])


def covariance_valid(matrix, tolerance=1e-10):
    """Small PSD check by unpivoted LDL; it never repairs a covariance."""
    if len(matrix) != 4 or any(len(row) != 4 for row in matrix):
        return False
    if any(not math.isfinite(x) for row in matrix for x in row):
        return False
    scale = max(1.0, max(abs(x) for row in matrix for x in row))
    a = [row[:] for row in matrix]
    for i in range(4):
        for j in range(i):
            if abs(a[i][j] - a[j][i]) > tolerance * scale:
                return False
    for k in range(4):
        pivot = a[k][k]
        if pivot < -tolerance * scale:
            return False
        if pivot <= tolerance * scale:
            if any(abs(a[i][k]) > tolerance * scale for i in range(k + 1, 4)):
                return False
            continue
        for i in range(k + 1, 4):
            for j in range(i, 4):
                value = a[j][i] - a[i][k] * a[j][k] / pivot
                a[j][i] = a[i][j] = value
    return True


def validate_cells(scenario: Scenario) -> list[Cell]:
    if (not scenario.cells or not math.isfinite(scenario.position_sigma_m)
            or not math.isfinite(scenario.map_sigma_m)
            or scenario.position_sigma_m <= 0 or scenario.map_sigma_m < 0):
        raise ValueError("Nonempty events and finite valid prior scales required")
    unique = {}
    for cell in scenario.cells:
        if len(cell.normal) != 2:
            raise ValueError("A two-dimensional normal is required")
        values = (*cell.normal, cell.offset_m, cell.half_width_m, cell.local_variance_m2)
        if (not cell.identity or not all(math.isfinite(x) for x in values)
                or abs(dot(cell.normal, cell.normal) - 1.0) > 1e-12
                or cell.half_width_m <= 0 or cell.local_variance_m2 < 0):
            raise ValueError("Invalid cell identity, geometry or local variance")
        if cell.identity in unique and unique[cell.identity] != cell:
            raise ValueError("One cell ID cannot silently acquire another geometry/noise model")
        unique[cell.identity] = cell
    return list(unique.values())


def condition(state: JointMoments, cell: Cell, mode: str = "schmidt"):
    """Moment projection for one NEW cell; caller owns the reuse policy.

`augmented` updates all joint moments. `schmidt` retains the map marginal.
`white_map` is an intentionally incorrect control: the map prior becomes fresh
independent observation noise at every cell, with no retained cross block.
"""
    if mode not in ("schmidt", "augmented", "white_map"):
        raise ValueError("Unknown update mode")
    if not covariance_valid(state.covariance):
        raise ValueError("Invalid joint covariance")
    n = cell.normal
    h = [*n, -n[0], -n[1]]
    q = state.covariance
    a = [dot(row, h) for row in q]
    distance = dot(h, state.mean) - cell.offset_m
    variance = dot(h, a) + cell.local_variance_m2
    if mode == "white_map":
        a = [dot(q[i][:2], n) for i in range(2)] + [0.0, 0.0]
        variance = dot(n, a[:2]) + cell.local_variance_m2
        variance += dot(n, [dot(row[2:], n) for row in q[2:]])
    moments = gaussian_interval(distance, math.sqrt(variance), cell.half_width_m)
    if moments is None:
        return state, {"status": "InconsistentCorridor"}
    beta = 1.0 - moments.standard_variance
    note = {"status": "Applied", "interval_probability": moments.probability,
            "information_fraction": beta, "innovation_variance_m2": variance}
    if beta <= 1e-12:
        return state, {**note, "status": "NoInformation"}
    active = 4 if mode == "augmented" else 2
    mean = [x + (a[i] * moments.standard_mean / math.sqrt(variance) if i < active else 0.0)
            for i, x in enumerate(state.mean)]
    covariance = [[q[i][j] - (beta * a[i] * a[j] / variance if i < active or j < active else 0.0)
                   for j in range(4)] for i in range(4)]
    if not covariance_valid(covariance):
        raise ArithmeticError("Interval update produced an invalid covariance")
    return JointMoments(mean, covariance), note


def joseph_reference(state: JointMoments, cell: Cell) -> JointMoments:
    """Independent Joseph form with zero map gain and Simpson moments.

This checks the intended Schmidt approximation. A full augmented filter instead
allows its map mean and covariance to change, and need not match this result.
"""
    h = [*cell.normal, -cell.normal[0], -cell.normal[1]]
    q = state.covariance
    a = [dot(row, h) for row in q]
    variance = dot(h, a) + cell.local_variance_m2
    moments = quadrature_interval(dot(h, state.mean) - cell.offset_m,
                                  math.sqrt(variance), cell.half_width_m)
    if moments is None or 1.0 - moments.standard_variance <= 1e-12:
        return state
    beta = 1.0 - moments.standard_variance
    gain = [beta * a[i] / variance if i < 2 else 0.0 for i in range(4)]
    operator = [[float(i == j) - gain[i] * h[j] for j in range(4)] for i in range(4)]
    noise = cell.local_variance_m2 + variance * (1.0 / beta - 1.0)
    post = matmul(matmul(operator, q), transpose(operator))
    post = [[post[i][j] + noise * gain[i] * gain[j] for j in range(4)] for i in range(4)]
    residual = math.sqrt(variance) * moments.standard_mean / beta
    return JointMoments([x + gain[i] * residual for i, x in enumerate(state.mean)], post)


def run_filter(scenario: Scenario, mode="schmidt", *, reuse_cells=False):
    validate_cells(scenario)
    state = prior(scenario)
    used, counts = set(), {}
    for cell in scenario.cells:
        if cell.identity in used and not reuse_cells:
            status = "DuplicateCell"
        else:
            state, note = condition(state, cell, mode)
            status = note["status"]
            if status == "Applied":
                used.add(cell.identity)
        counts[status] = counts.get(status, 0) + 1
    return state, counts


def sample_conditioned_truth(scenario: Scenario, trials: int, seed: int):
    """Independent joint-prior draws accepted on the declared unique events.

Early rejection saves work only. Each attempt starts with new prior draws and
each unique cell receives one independent local-error draw. Repeated IDs are a
single event for the STATIC path-offset state here; this does not characterize
every revisit in a moving navigation filter.
"""
    if isinstance(trials, bool) or not isinstance(trials, int) or trials < 2:
        raise ValueError("At least two independent trials required")
    cells = validate_cells(scenario)
    rng = random.Random(seed)
    accepted = []
    attempts, maximum = 0, max(10000, trials * 1000)
    while len(accepted) < trials:
        attempts += 1
        if attempts > maximum:
            raise RuntimeError("Conditional sampler exhausted its explicit attempt budget")
        state = [rng.gauss(0.0, scenario.position_sigma_m) for _ in range(2)]
        state += [rng.gauss(0.0, scenario.map_sigma_m) for _ in range(2)]
        displacement = [state[0] - state[2], state[1] - state[3]]
        for cell in cells:
            error = rng.gauss(0.0, math.sqrt(cell.local_variance_m2))
            lateral = dot(cell.normal, displacement) - cell.offset_m + error
            if abs(lateral) > cell.half_width_m:
                break
        else:
            accepted.append(state)
    digest = hashlib.sha256()
    for sample in accepted:
        digest.update(struct.pack(">4d", *sample))
    return accepted, {"attempted_prior_draws": attempts, "accepted_independent_draws": trials,
                      "acceptance_fraction": trials / attempts,
                      "unique_cell_errors_per_complete_draw": len(cells),
                      "sample_sha256": digest.hexdigest(), "seed": seed}


def wilson_interval(successes, count):
    z = 1.959963984540054
    fraction = successes / count
    denominator = 1.0 + z * z / count
    center = (fraction + z * z / (2.0 * count)) / denominator
    half = z * math.sqrt(fraction * (1.0 - fraction) / count + z * z / (4.0 * count * count)) / denominator
    return [max(0.0, center - half), min(1.0, center + half)]


def sample_moments(samples):
    count, dimensions = len(samples), len(samples[0])
    mean = [math.fsum(row[i] for row in samples) / count for i in range(dimensions)]
    covariance = [[math.fsum((row[i] - mean[i]) * (row[j] - mean[j]) for row in samples) / (count - 1)
                   for j in range(dimensions)] for i in range(dimensions)]
    return JointMoments(mean, covariance)


def position_metrics(state: JointMoments, samples):
    p = state.covariance
    determinant = p[0][0] * p[1][1] - p[0][1] * p[1][0]
    if determinant <= 0:
        raise ValueError("Nonsingular position covariance required for this diagnostic")
    errors = [[truth[i] - state.mean[i] for i in range(2)] for truth in samples]
    squared = [(p[1][1] * e[0] ** 2 - 2.0 * p[0][1] * e[0] * e[1] + p[0][0] * e[1] ** 2) / determinant
               for e in errors]
    covered = sum(value <= ELLIPSE_95_2D for value in squared)
    return {"position_mean_m": state.mean[:2],
            "position_covariance_m2": [row[:2] for row in p[:2]],
            "map_mean_m": state.mean[2:], "map_covariance_m2": [row[2:] for row in p[2:]],
            "position_map_cross_m2": [row[2:] for row in p[:2]],
            "rmse_m": math.sqrt(math.fsum(dot(e, e) for e in errors) / len(errors)),
            "mean_normalized_squared_position_error": math.fsum(squared) / len(squared),
            "nominal_95_ellipse": {"covered": covered, "trials": len(samples),
                                    "fraction": covered / len(samples),
                                    "binomial_wilson_95": wilson_interval(covered, len(samples)),
                                    "squared_radius": ELLIPSE_95_2D}}


def scenarios():
    straight = tuple(Cell(f"straight-{i}", (0.0, 1.0)) for i in range(16))
    turn = (tuple(Cell(f"turn-n-{i}", (0.0, 1.0)) for i in range(8))
            + tuple(Cell(f"turn-e-{i}", (1.0, 0.0)) for i in range(8)))
    revisit = Cell("one-physical-cell", (0.0, 1.0), half_width_m=1.0, local_variance_m2=9.0)
    return (Scenario("single_offset_interval", (Cell("offset", (0.0, 1.0), offset_m=8.0),)),
            Scenario("shared_translation_straight", straight),
            Scenario("shared_translation_turn", turn),
            Scenario("persistent_cell_revisit", (revisit,) * 16, map_sigma_m=0.5))


def run_suite(trials=4096, seed=20261214):
    records = []
    for scenario in scenarios():
        scene_seed = seed ^ int.from_bytes(hashlib.sha256(scenario.name.encode()).digest()[:8], "big")
        truth, sampling = sample_conditioned_truth(scenario, trials, scene_seed)
        exact = sample_moments(truth)
        arms = {}
        for name, mode, repeat in (("schmidt", "schmidt", False),
                                   ("augmented_moment_projection", "augmented", False),
                                   ("wrong_independent_map_noise", "white_map", False),
                                   ("wrong_repeat_cell_independence", "schmidt", True)):
            state, counts = run_filter(scenario, mode, reuse_cells=repeat)
            arms[name] = {"events": counts, **position_metrics(state, truth)}
        records.append({"scenario": asdict(scenario), "sampling": sampling,
                        "conditional_truth_mean": exact.mean,
                        "conditional_truth_covariance": exact.covariance, "arms": arms})
    return {"schema": "road-interval-consistency-v1", "seed": seed, "trials_per_scenario": trials,
            "truth_model": "Independent joint-prior draws conditioned on all unique fixed corridor events",
            "coverage_scope": "Final-event conditional posterior only; no driving/IMU consistency claim",
            "ellipse_interpretation": "Nominal Gaussian 95% ellipse; interval posterior need not be Gaussian",
            "negative_controls": ["wrong_independent_map_noise", "wrong_repeat_cell_independence"],
            "scenarios": records}
