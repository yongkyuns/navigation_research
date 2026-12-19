# Continuous road-profile aiding

How can the navigation estimate benefit from road geometry while preserving inertial motion through corners and temporary map-support gaps? The tentative research choice is causal 2D trajectory-to-road registration followed by continuous horizontal correction. Barefoot supplies road identity, a local registration estimates the displacement of the independent navigation trajectory, and a four-state output layer tracks that displacement. The [full-recording results](fusion/continuous/README.md) quantify the remaining tradeoff between convergence and smoothness.

This is a host-validated, output-level navigation model. It does not establish surveyed accuracy, covariance calibration, or ESP32-S3 timing. The recorded reference CSV is excluded from the map-adherence metrics. The navigation filter and map matcher retain an independent map-free navigation stream, which also remains available as an output.

```mermaid
flowchart TD
    I[IMU, GNSS and NHC] --> B[Map-free INS/GNSS filter]
    B --> M[Barefoot online road association]
    G[Directed road graph] --> M
    B --> R[Local trajectory registration]
    M --> R
    G --> R
    R -->|Translation or abstention| C[Continuous correction state]
    B --> O[Corrected position and velocity]
    C --> O
```

## 1. Coordinate and time conventions

Let \(p_b^e(t),v_b^e(t)\) be the position and velocity of the native baseline in Earth-centred Earth-fixed coordinates. The frozen graph is expressed in a fixed local East/North frame with ECEF origin \(o^e\) and orthonormal horizontal projection \(A\in\mathbb R^{2\times3}\). For each navigation epoch,

\[
p_b=A(p_b^e-o^e),\qquad v_b=Av_b^e.
\]

Use the same frame throughout registration and correction. The map-free state has a physical epoch \(t_k\) and publication time \(T_k\ge t_k\). Barefoot uses the published baseline at approximately 10 Hz. Only data available at the current publication can enter association or registration. The registration experiment models an additional 20 ms computation delay. These are explicit replay timing assumptions.

## 2. Online association and connected route

The pinned Barefoot 0.1.5 HMM consumes positions and acquisition timestamps, with a 40 m candidate radius and 5 m emission standard deviation. The adapter exports the current online selected directed edge, without revising previous publications. Its selection must also pass the evaluator's finite projection, heading and lateral compatibility checks. If it has no current candidate or fails those checks, the target is absent. For the registration itself, the road geometry consists of finite centerline polylines.

The road profile is an ordered sequence of edge occurrences. Each occurrence has a station origin, so repeated visits to the same edge have distinct route stations. Integrate baseline horizontal speed to get cumulative traveled distance \(\ell(t)\) using trapezoidal integration.

- On an admitted moving association, project the baseline to the selected edge and obtain its route station.
- Continue the previous route if the new edge is connected by permitted directed successors within a kinematic distance bound. The bound is \((\max(v_i,v_j)+3\,\text{m/s})\Delta t+(2\,\text{m/s}^2)\Delta t^2+5\,\text{m}\). Here \(v_i,v_j\) are speed magnitudes at the supported epochs.
- Reset route history when support is disconnected or the gap since last support exceeds 2 s. Hold the output correction state across this reset.
- Retain at most 40 m of traveled history and 8 s of elapsed history. Select samples backwards at 3 m travel spacing and require at least four samples spanning 9 m. Withhold registration below 2 m/s.

Enumerate up to 20 m of permissible upcoming geometry from the current station. Consider at most eight successor continuations, abstaining when there are more. These are alternatives from the graph. Future navigation positions and future matcher decisions never enter the current fit.

## 3. Registration objective and matching

For the selected historical baseline points \(p_i\), solve for a common EN translation \(d\). Let \(q_b(s)\) denote the polyline for candidate branch \(b\), with directed station \(s\). Denote the original associated stations by \(\bar s_i\) and traveled distances by \(\ell_i\). Correspondences are finite points on the polyline constrained by

\[
|s_i-\bar s_i|\le20\,\mathrm m,\qquad
-2\,\mathrm m\le s_i-s_{i-1}\le\ell_i-\ell_{i-1}+5\,\mathrm m.
\]

For each candidate branch, score the translation and correspondences using

\[
J_b(d,s)=\frac1M\sum_{i=1}^M \rho_\delta(\|p_i+d-q_b(s_i)\|)
              +\frac{\lambda}{2}\|d\|^2,
\]

\[
\rho_\delta(a)=\begin{cases}
\tfrac12 a^2 & a\le\delta,\\
\delta(a-\tfrac12\delta) & a>\delta,
\end{cases}
\qquad \delta=2\,\mathrm m,\quad\lambda=0.01.
\]

The normalized objective represents geometric compatibility of one sliding window. Correlated samples do not accumulate independent observation information. The regularizer stabilizes poorly observed translation components and is a design prior.

The [registration implementation](registration.py) uses alternating finite correspondence selection and robust normal-direction updates. Given a translate \(d\), find the closest eligible projection for each sample. If the greedy projections violate directed station progression, use dynamic programming over projections to minimize the robust finite-distance score with the progression constraints above. Require at least three interior projections and interior support for 70% of samples.

With fixed correspondences, let \(a_i\) be the start of the selected leg, \(n_i\) its unit EN normal, \(r_i=n_i^\top(p_i-a_i)\), \(e_i=\|p_i+d-q_b(s_i)\|\), and \(I_i\) indicate an unclipped projection. The robust surrogate has weights and equations

\[
w_i=\frac{I_i}{M}\min\left(1,\frac{\delta}{\max(e_i,\epsilon)}\right),\qquad
G=\sum_i w_i n_i n_i^\top,\qquad
(G+\lambda I_2)d'=-\sum_i w_i n_i r_i.
\]

Endpoint-only correspondences contribute to the finite-distance score and receive zero normal weight. Solve the symmetric 2-by-2 system, evaluate the candidate again, keep the smallest finite score, and iterate up to six times or until the translation update is below 1 mm. The initial guess comes from the original associated normals using three robust iterations. Also try the current-segment normal displacement when it differs from the seed by more than 1 m. Discard shifts above 40 m.

Choose the best scored fit across the branches. Withhold if another branch is within 0.25 m² in score and its proposed displacement differs by more than 1 m along the current segment's normal. The lateral-only and current-segment fits retained in the historical registration comparison are diagnostics. The selected correction uses the full \(d\in\mathbb R^2\).

### Geometric observability

The eigenvalues of \(G\) characterize the directions supported by the map. On a straight profile \(G\) has rank one, so only the normal component is identifiable. Differing normals across a bend can yield two nonzero eigenvalues. The small eigenvalue relative to the large one indicates weak along-road information. The ridge makes the numerical solve well conditioned and biases the solution toward zero. It cannot create physical information along the null direction. The current correction tracks the full regularized translation, so weakly observed longitudinal components remain a limitation.

This procedure produces a local fit with finite route support and a causal road hypothesis. It does not establish a unique global optimum or a uniquely identified lane. A centerline shared by both travel directions can also differ systematically from the actual vehicle path.

## 4. Continuous horizontal displacement state

The [correction implementation](fusion/continuous/correction.py) has two horizontal vectors \(c,u\in\mathbb R^2\). They represent the applied displacement in the fixed map frame and its derivative. The combined navigation output is

\[
p^e=p_b^e+A^\top c,\qquad v^e=v_b^e+A^\top u.
\]

Both vectors start at zero. Define the desired correction rate for a valid available translation \(d_s\) by

\[
u_*=\operatorname{sat}_{V}\left(\frac{d_s-c}{\tau_p}\right),\qquad
\operatorname{sat}_{V}(x)=\begin{cases}x & \|x\|\le V,\\ Vx/\|x\| & \|x\|>V.\end{cases}
\]

During a registration gap, set \(u_*=0\). An explicit absent target invalidates the previous target, and a target without a fresh publication expires after 0.25 s. The tracking dynamics are

\[
\dot c=u,\qquad \tau_v\dot u=u_*-u,\qquad
\tau_p=2\,\mathrm s,\quad\tau_v=0.35\,\mathrm s,\quad V=1\,\mathrm{m/s}.
\]

With a held command over a physical navigation interval \(h=t_{k+1}-t_k\), use the exact discrete solution

\[
\alpha=1-e^{-h/\tau_v},\quad
u_{k+1}=u_k+\alpha(u_*-u_k),\quad
c_{k+1}=c_k+h u_*+\tau_v\alpha(u_k-u_*).
\]

Here the command is computed from the correction displacement and the latest target known at the previous publication. Advance the state first, then consume all newly available profile messages for the following interval. The implementation computes \(\alpha\) with `expm1` to avoid cancellation. Position and correction velocity are continuous through a change in the target or support state.

The velocity update is a convex combination of two vectors bounded by \(V\), so \(\|u\|\le V\) and \(\|c_{k+1}-c_k\|\le Vh\) for every interval. If support disappears at time zero, \(u(t)=e^{-t/\tau_v}u(0)\) and \(c(\infty)=c(0)+\tau_v u(0)\). The braking distance is at most 0.35 m and the remaining displacement is retained through the gap. With a constant available target and unsaturated command, \(c\) converges to the target under \(\tau_v\ddot c+\dot c+c/\tau_p=d_s/\tau_p\).

The layer does not condition the 21-state EKF on the correlated profile. The published displacement and derivative are deterministic corrections to the baseline, with the baseline's internal attitude, inertial biases and covariance preserved. A probabilistic uncertainty for the corrected output remains to be developed. The rate and time constants are experimental choices rather than measurement noise standard deviations.

### Causal execution

```text
on association publication (approximately 10 Hz):
    selection = Barefoot.update(published_baseline_position)
    if selection passes admission:
        target = register(connected_route, past_baseline_positions)
    else:
        target = absent
    publish(target or absent, physical_epoch, availability_time)

on native navigation publication (approximately 100 Hz):
    advance correction using prior target and physical epoch delta
    consume available target publications in order
    expire missing or stale support
    publish baseline_position + EN_to_ECEF(c)
    publish baseline_velocity + EN_to_ECEF(u)
```

The execution is causally reproducible from the retained registration stream and independent baseline. The host replay separates target generation and correction so each can be checked against its previous hashes. Live deployment needs the same ordering and target availability contract.

## 5. Embedded implementation scope and validation

The correction layer stores four scalar values plus the latest target and clocks. It has constant per-publication cost, a small vector-norm saturation and one scalar exponential. At a fixed cadence the exponential coefficient can be precomputed. It requires no matrix inversion or map lookup.

Registration is the more expensive stage. At most 14 spatial samples fit in 40 m at 3 m spacing, two initial guesses and eight upcoming continuations are considered, and each solve has at most six iterations. If \(L\) finite legs lie in the local station band, greedy correspondence costs \(O(ML)\) and the ordered fallback costs \(O(ML^2)\) time. The host implementation uses dynamic arrays, graph searches and NumPy. A bounded embedded graph window, a leg cap, fixed buffers and a C/Rust implementation of registration need matched ESP32-S3 timing and RAM measurements. Barefoot's Java adapter is also a host implementation. Its road-identity behavior is evidence for an eventual embedded matcher, with no target-footprint qualification yet.

The [evaluation](fusion/continuous/README.md) compares all five complete drives and four full-drive GNSS-mask variants with the unmodified baseline, segment EKF and profile EKF. It counts geometry support, nearest-road RMS, maximum displacement increments and position increment minus integrated velocity. The fixed-rate bound directly controls map-induced position change, while the kinematic impulse metric tests consistency of the added displacement and velocity. The latter can match baseline by construction and does not prove that the artificial velocity is physically correct. Uncertain road/lane identity, persistent stale corrections during extended gaps, baseline discontinuities and map-coordinate errors remain the relevant failure modes.
