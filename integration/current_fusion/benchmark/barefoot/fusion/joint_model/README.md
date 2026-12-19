# Joint navigation and road geometry model

What position information can a road map contribute during GNSS loss, given persistent lateral residuals and discontinuous road associations? This document formulates the map as a probabilistic geometric constraint in a joint state-space model, derives its linearization and road-coordinate transitions, and analyzes which quantities can be identified before any filter integration.

The [observe-only residual study](../map_residuals/README.md) supplies the empirical motivation. Same-road moving residuals have 0.9995 correlation at 0.1 s, several-metre signed offsets, and geometry-induced steps up to 8.06 m even on connected road changes. Those residuals contain navigation error, actual lane placement, map displacement and selection error. They give no independent estimate of map or lane process noise.

**Research decision.** A road-only model has fundamental position, alignment and lane-offset ambiguities. Geometry variation can resolve some combinations, but the measured road excitation is often weak. Establish a calibrated prior or a justified relative-drift objective before selecting a filter approximation. The derivation and rank checks below state their geometry assumptions explicitly and do not change the existing navigation implementation.

The subsequent [full-state joint filter experiment](fusion/README.md) implements a conditional single-road, shared-translation and lane-offset approximation with all 21 navigation errors coupled to the nuisance variables. Its full-recording and outage replays establish the sensitivity of this configuration to large accepted corrections.

The [GNSS-anchored drift experiment](anchored_drift/README.md) combines map and lane displacement into a correlated offset and transfers it across supported graph transitions. Its nine full replays characterize the remaining ambiguity and abruptness after the prior anchor-loss and large-correction failures.

## 1. State and existing sensor model

The pinned sensor-fusion estimator has a 23-component nominal state and 21-dimensional local error state:

\[
\delta x=
(\delta p_E,\delta v_E,\delta\theta_{ES},
\delta b_f,\delta b_\omega,\delta\theta_{CS},
\delta\tau,\delta h,\delta d_R).
\]

Here \(E\) denotes ECEF, \(C\) the car frame, \(S\) the IMU frame, and \(d_R\) the positive rearward distance from the IMU to the rear axle. The existing strapdown dynamics, GNSS antenna lever and timing model, and rear-axle nonholonomic constraint (NHC) provide the navigation factors. The state definition and measurement conventions are from the [pinned upstream revision](../../../../upstream.json).

For the map geometry define \(A\) as the fixed 2-by-3 ECEF-to-East/North projection and \(o_E\) as the map origin. Choose the rear-axle center as the physical point associated with the road. This makes the road-relative position consistent with the vehicle reference point in the NHC model:

\[
r_C=r_{C,\text{fixed}}-d_R e_x,\qquad
p_R(x)=A[p_E+C_{EC}r_C-o_E],
\quad C_{EC}=C_{ES}C_{CS}^{\top}.
\]

The earlier residual study used the IMU origin for association. Its empirical means and variances therefore cannot directly calibrate a rear-axle model. Setting \(r_C=0\) recovers an IMU-origin map factor.

In the estimator's left-error convention the rear-axle Jacobian is

\[
J_R\delta x=A\big[
\delta p_E-[C_{EC}r_C]_\times\delta\theta_{ES}
+C_{EC}[r_C]_\times\delta\theta_{CS}
-C_{EC}e_x\delta d_R\big].
\]

The velocity, IMU bias, delay, and antenna-height columns are zero directly. Cross-covariance with those states develops through the existing navigation dynamics and sensor factors.

At the linearization level the existing navigation factors have the form

\[
\delta x_{k+1}=F_k\delta x_k+G_kw_k,
\qquad
\delta z_k^{\mathrm{sensor}}=H_k^{\mathrm{sensor}}\delta x_k+D_kw_k+v_k.
\]

The time indices and interpolation follow the actual accepted sensor apertures. Shared IMU noise in mechanization, GNSS velocity and NHC is accounted for jointly using the existing model. These factors are denoted \(\Psi_k^{\mathrm{nav}}\) below. No map constraint supplies an additional copy of the sensor observations.

## 2. Physical road geometry and latent state

Let \(j\) identify a directed road, and \(s\in[0,L_j]\) its nominal station. Let \(c_j(s)\in\mathbb R^2\) denote the frozen map centerline. Represent the uncertain *physical* centerline by

\[
\gamma_j(s;\beta)=c_j(s)+B_j(s)\beta,\qquad
\beta\sim p_M(\beta).
\]

The finite-dimensional coefficients \(\beta\) represent a static horizontal map-displacement field for this map version. A basis can contain a common translation and locally varying displacements; any redundant global-translation component in the local basis is removed by a coordinate convention. An associated covariance \(P_{\beta\beta}\) encodes spatially correlated geometry error, including correlation between neighboring roads. The map-displacement cross-covariance at two stations is \(B_i(s)P_{\beta\beta}B_j(u)^\top\). Shared physical nodes, forward/reverse geometry and repeated visits use the same map variables. If local coefficients are introduced, their conditional prior given the retained coefficients carries the spatial cross-covariance. There is no new independent map alignment for each observation or edge change.

For interior differentiable geometry set

\[
q_j=\|\partial_s\gamma_j\|,
\quad t_j=\frac{\partial_s\gamma_j}{q_j},
\quad n_j=Jt_j,\qquad
J=\begin{bmatrix}0&-1\\1&0\end{bmatrix}.
\]

The directed lane-relative offset \(l_k\in\mathbb R\) is the vehicle's signed displacement from the physical centerline. Define

\[
f_j(s,l;\beta)=\gamma_j(s;\beta)+n_j(s;\beta)l.
\]

A signed positive offset is to the left of travel. The canonical map displacement is a vector in East/North, so its projected sign changes consistently with travel direction. Lane displacement is a vehicle/traversal quantity and can differ on later passes over the same map.

The full latent state comprises \((x_k,l_k,a_k,s_k,\beta,\theta)\). The discrete mode \(a_k\) identifies an ordinary directed road, an admissible junction connector, or the off-map mode \(\perp\). The static variables \(\theta\) describe uncertain connector geometry where additional geometry is available. Station is absent in off-map mode. It is a nuisance coordinate used to represent finite support and graph progression.

For lane keeping with a common directed path, a minimal process is

\[
l_{k+1}=l_k+w_{l,k},\qquad
\operatorname{Var}(w_{l,k})=q_l\Delta t.
\]

This is a model of lane-holding variability, with mean retained across ordinary segment subdivisions. Lane changes can have a separate transition mode and process distribution. For roads with qualified physical lane or width information, \(p_j(l)\) has appropriate support; where this information is absent it must remain broad. Neither the lane-process variance nor the map-field covariance is identified by the observed baseline residual correlation.

## 3. Joint posterior and road transitions

For a geometrically supported mode, use the conditional position-compatibility factor

\[
\phi_k(x_k,a_k,s_k,l_k,\beta,\theta)
= f_{\epsilon,a_k}\!\left[p_R(x_k)-f_{a_k}(s_k,l_k;\beta,\theta)\right].
\]

Here \(f_\epsilon\) is a probability density for remaining local representation discrepancy after modelling shared geometry and lane dynamics. Conceptually the geometric relationship can be an equality. A finite-width density or robust component is appropriate only if it represents extra uncertainty. A temporally independent Gaussian remainder is a modeling assumption requiring independent validation. Any persistent local geometric discrepancy belongs in the spatial field (or another retained correlated state).

Conditional densities across road hypotheses must have comparable units and normalization. For ordinary roads and connectors, use a 2D position density with station integrated against its prior when comparing road identities. For off-map mode, use a broad normalized position density over the relevant search domain, locally approximately constant. This leaves navigation unconditioned by road geometry. The scalar lateral factor derived in Section 4 applies inside a supported branch; its density alone cannot be compared with an arbitrary unit weight for off-map mode.

### Route progression

Let \(\zeta=(a,s)\) denote the route coordinate. On the graph, \(D(\zeta',\zeta)\) is a feasible directed route distance along a candidate path via explicit successor edges. A normalized transition density on graph coordinates is

\[
T_k(\zeta\mid\zeta')=
\frac{\pi(a\mid a')\,\mathbf 1_{\mathrm{reachable}}(\zeta',\zeta)\,
g_{\Delta t}\!\left(D(\zeta',\zeta)\right)}
{\displaystyle\sum_b\int_{\mathcal S_b}
 \pi(b\mid a')\,\mathbf 1_{\mathrm{reachable}}(\zeta',(b,u))\,
g_{\Delta t}\!\left(D(\zeta',(b,u))\right)du}.
\]

The integral covers on-map route modes; probability assigned to off-map entry is accounted for separately. Off-map exit has a broad re-entry prior over feasible near-road hypotheses. The progression density \(g_{\Delta t}\) is a physical movement prior with finite reachability support, not a new independent odometer measurement. For the lateral-only model, station remains locally free and the movement prior is weak on the interior. A stronger route-progress or along-track model would require its own justification. Reverse travel, U-turns and stopping enter the allowed directed-route hypotheses. A forbidden or unsupported connection cannot be treated as a normal transition.

A coordinate change between split edges on the same physical path carries the lane state. For a known continuous connection between two roads, model the lane process through a connector satisfying position and tangent continuity at its joining stations. A connector's shape and actual lane transfer are uncertain variables, not arbitrary fitted map lines. At an actual junction, the transition kernel can be expressed as

\[
L_k(l\mid l',a',a)=
\pi_{\mathrm{cont}}\,p_{\mathrm{cont}}(l\mid l',a',a)
+\sum_m\pi_m\,p_m(l\mid l',a',a)
+\pi_{\mathrm{unknown}}\,p_a(l).
\]

The mixture weights sum to one. The continuation component transports offset along a supported path with process uncertainty. Other components represent feasible lane changes or turn movements. For an unqualified junction geometry, use the unknown component with a broad lane prior and an off-map-like compatibility density during the uncertain connector interval. Maintain road hypotheses and shared map state as the vehicle traverses the junction. This avoids manufacturing a turn trajectory in the map and permits fresh supported geometry without requiring a fresh GNSS fix at every OSM way boundary. The associated loss of absolute lane information is represented by the transition distribution.

### Exact chart transport where two charts overlap

When two coordinate charts describe the **same physical point**, the coordinate transition is defined by

\[
f_i(s_i,l_i;\beta)=f_j(s_j,l_j;\beta).
\]

For curvature \(\kappa\) with respect to physical arc length, \(\partial_s n=-q\kappa t\). The two-column coordinate Jacobian is

\[
C_j=\frac{\partial f_j}{\partial(s,l)}
=\begin{bmatrix}q_j(1-\kappa_j l_j)t_j & n_j\end{bmatrix}.
\]

Where \(C_j\) is nonsingular and the coordinates remain within finite support, the local re-expression obeys

\[
\begin{bmatrix}\delta s_j\\\delta l_j\end{bmatrix}
=C_j^{-1}C_i
\begin{bmatrix}\delta s_i\\\delta l_i\end{bmatrix}
+C_j^{-1}(D_\beta f_i-D_\beta f_j)\delta\beta.
\]

For overlapping straight segments with fixed normals, \(l_j=n_j^\top[\gamma_i(s_i)-\gamma_j(s_j)+n_i l_i]\). Reversing coordinate direction at the same physical point reverses the signed lateral coordinate; a real U-turn can additionally change lane placement. Transforming both station and lateral offset is important when normals rotate.

Transport the joint covariance by this full Jacobian, including cross-covariances with navigation and the map. Since the physical point and its infinitesimal perturbation are unchanged, a mere chart change supplies zero extra physical information. At a real turn between disjoint charts, use the physical connector/transition model above. Evaluating the old infinite road line at a new position would bypass finite support and misrepresent the transition. The [residual transition measurements](../map_residuals/README.md#road-identity-changes) show why this distinction matters.

### Factorization

With \(U,Z\) the IMU inputs and sensor observations, and \(M\) the frozen map and qualified geometry priors, the joint posterior is proportional to

\[
\begin{aligned}
&p(x_0)\,p_M(\beta,\theta)\,p(\zeta_0,l_0\mid M)\,\phi_0
\\ &\quad\times
\prod_{k=1}^{K}
\Psi_k^{\mathrm{nav}}(x_{k-1},x_k;U,Z)
\,T_k(\zeta_k\mid\zeta_{k-1})
\,L_k(l_k\mid l_{k-1},a_{k-1},a_k)
\,\phi_k(x_k,a_k,s_k,l_k,\beta,\theta).
\end{aligned}
\]

Off-map periods omit station and lateral compatibility, while retaining any persistent map variables for possible revisit. One can equivalently build a trajectory constraint factor graph from these factors and marginalize the hypotheses and nuisance variables. Barefoot's causal HMM is a proposal for plausible graph hypotheses. Since its input is a position estimate already derived from \(U,Z\), using its posterior scores as fresh independent likelihoods would reuse sensor information. The existing adapter reports the selected candidate and count; a multi-hypothesis approximation would require alternative identities/transitions and a retained null hypothesis. The road-state posterior in this model comes from the joint factors.

## 4. Local lateral measurement and covariance

For a supported smooth branch with interior station, station can be eliminated locally. The 2D factor is

\[
h_2=p_R-\gamma_j(s)-n_j(s)l.
\]

The station column \(-q_j(1-\kappa_j l)t_j\) is tangent to the modeled path. Profiling out a locally free station leaves the perpendicular component. For a positive definite 2D local covariance \(R_2\), minimizing the linearized squared Mahalanobis residual over the tangent displacement gives the normal residual weighted by \((n_j^\top R_2n_j)^{-1}\).

Thus the map factor at an interior orthogonal projection is

\[
\boxed{z_m=0,\qquad
h_m(x,\beta,l)=n_j^\top[p_R(x)-\gamma_j(s;\beta)]-l.}
\]

With \(\gamma_s=qt\), the derivative of a unit normal is tangent. At an orthogonal projection \(p_R-\gamma_j\parallel n_j\), so terms involving \(D_\beta n\) and \(D_s n\) vanish to first order. The dependence of the optimizing station on the state also has zero first-order normal contribution. Therefore

\[
\delta h_m=H_x\delta x-H_b\delta\beta-\delta l,\qquad
H_x=n_j^\top J_R,\quad H_b=n_j^\top B_j(s).
\]

On a supported uncertain connector the additional geometry coefficient block is \(-n_j^\top D_\theta\gamma_j\). An off-map branch has no lateral row.

This derivation requires smooth finite support, a locally unique projection, and a nonsingular path-coordinate Jacobian. At segment endpoints, finite support and association uncertainty take precedence over an infinite-line equality. Piecewise-linear edges are smooth within a leg; an adjacent connected leg uses its own chart or qualified connector.

Let \(P\) be the full joint covariance of \((x,\beta,l)\). For a conditionally independent scalar Gaussian remainder with variance \(R\), the local innovation variance is

\[
\begin{aligned}
S={}&H_xP_{xx}H_x^\top+H_bP_{\beta\beta}H_b^\top+P_{ll}+R\\
&-2H_xP_{x\beta}H_b^\top-2H_xP_{xl}
+2H_bP_{\beta l}.
\end{aligned}
\]

The navigation gain in a fully estimated branch is

\[
K_x=\frac{P_{xx}H_x^\top-P_{x\beta}H_b^\top-P_{xl}}{S}.
\]

The innovation is \(-\hat h_m\). Normal prediction, sensor conditioning, map conditioning and chart/reset Jacobians act on the full joint covariance. Estimating or considering map coefficients is an inference choice within this model. A shared nuisance remains uncertain and correlated either way.

For example, collapsing the map and lane terms into a combined scalar offset \(a=n^\top b+l\) gives \(S=n^\top P_{pp}n+P_{aa}-2n^\top P_{pa}+R\) for IMU-origin position. A GNSS-derived estimate of \(a\) shares the same navigation position error. Reinitializing it as independent would remove this cancellation and create spurious precision. A wrong road can create a broad or multimodal innovation even when the conditional covariance of one road branch is small.

### Information across repeated map queries

For a sequence of supported map factors, the spatial map contribution to their cross-covariance is \(H_{b,k}P_{\beta\beta}H_{b,i}^\top\). The lane-state contribution is \(\operatorname{Cov}(l_k,l_i)\), which is generally dense even for a random walk. For independent lane increments in a continuous run, this is \(P_{l_0}+\sum_{j<\min(k,i)}q_l\Delta t_j\). Joint state conditioning introduces the navigation/map/lane cross-terms in addition. Keeping those terms is essential when the same GNSS history estimates both navigation and the offset.

A straight-road special case illustrates the information limit. Suppose \(m\) equal-sensitivity observations share an uncertain scalar combined offset with variance \(\sigma_a^2\), and the remaining local error is independent with variance \(R\). Marginalizing the common offset gives

\[
\Sigma_m=R I_m+\sigma_a^2\mathbf 1_m\mathbf 1_m^\top,
\qquad
\mathcal I_{\mathrm{absolute}}=
\mathbf 1_m^\top\Sigma_m^{-1}\mathbf 1_m
=\frac{m}{R+m\sigma_a^2}
\xrightarrow{m\to\infty}\frac1{\sigma_a^2}.
\]

This is the information about a common absolute lateral displacement under an initially independent offset prior. Repeated querying cannot eliminate the uncertainty of that common prior. With no information about the common offset, the limit is zero for absolute displacement. Temporal differences still contain relative information, conditional on an adequate lane-motion model.

Because differencing two rows also changes their shared geometry projection, a relative factor across curved geometry has the form

\[
\Delta h=(n_k^\top[p_k-c_k]-n_i^\top[p_i-c_i])
-(n_k^\top B_k-n_i^\top B_i)\beta-(l_k-l_i).
\]

On the same straight leg with a shared translation, the map-shift difference cancels. Across changed normals it generally remains. Even independent local remainder errors become correlated under consecutive differencing, giving \(\operatorname{Cov}(\epsilon_k-\epsilon_{k-1},\epsilon_{k+1}-\epsilon_k)=-R\). Relative factors require the joint covariance or an equivalent latent-state model.

## 5. Observability

### Measurement geometry

The local map Jacobian gives one scalar row per supported epoch. With a freely eliminated station, there is no direct along-road or height observation. Position, car attitude and rear-axle geometry may enter that row through \(J_R\); velocity and calibration become observable only through their dynamical coupling with the admitted sensor and map rows.

First analyze a reduced horizontal, constant-error geometry with a shared translation \(b\in\mathbb R^2\) and a constant lane offset \(l\). For a set of road normals stack the row vectors into \(N\). The map-only linearized matrix is

\[
\mathcal O_m=[N\ {-N}\ {-\mathbf 1}]
\quad\text{acting on}\quad
(\delta p_e,\delta p_n,\delta b_e,\delta b_n,\delta l).
\]

It has a universal two-dimensional null space

\[
(\delta\mathbf p,\delta\mathbf b,\delta l)=(u,u,0),
\qquad u\in\mathbb R^2.
\]

This is an exact symmetry of the horizontal geometric and chart-transition factors. A translation of both vehicle and physical map produces the same map-relative measurements. Local horizontal inertial kinematics also preserve this translation gauge. In the full ECEF dynamics the gravity and Earth terms are position dependent, so exact rank of all 21 navigation coordinates depends on the actual trajectory and sensor linearization. Map data supplies no independent absolute horizontal datum.

On a straight road, \(N\) has rank one. The map constrains the single combination \(n^\top(\delta p-\delta b)-\delta l\). Even knowing the true GNSS position only makes the combined offset \(n^\top\delta b+\delta l\) observable. Tangential map displacement and the trade between projected map shift and lane offset remain unobservable.

With a **constant common lane offset and shared map translation**, three distinct unit normals give rank three in the reduced variables \((\delta p-\delta b,\delta l)\). The reason is that three distinct points on the unit circle cannot lie on one affine line. Two distinct normals yield at most rank two. Small angular spread can yield formal rank three with an extremely small singular value. The constant-lane assumption across turns is essential.

| Geometry | Fixed map, known lane (2 unknowns) | Fixed map, unknown constant lane (3 unknowns) | Shared unknown map translation, unknown lane (5 unknowns) | Same joint state with independent position anchor |
|---|---:|---:|---:|---:|
| One straight direction | 1/2 | 1/3 | 1/5 | 3/5 |
| Two nonparallel directions, including a turn | 2/2 | 2/3 | 2/5 | 4/5 |
| Three distinct directions | 2/2 | 3/3 | 3/5 | 5/5 |

The last column is an idealized absolute-position anchor on the same static translation error, with common lane offset and map shift across the rows. Actual GNSS is noisy and the errors evolve. The finite posterior covariance after anchoring must account for those uncertainties.

If each new way or lane interval receives an independent unconstrained offset, the conclusion changes. With \(D\) the one-hot membership matrix of offset groups and \(v=\delta p-\delta b\),

\[
\delta h=Nv-D\delta l_{\text{groups}}.
\]

Under positive weights \(W\), eliminating the unrestricted offsets gives the marginal geometric information

\[
\mathcal I_v=
N^\top WN-N^\top WD(D^\top WD)^{-1}D^\top WN.
\]

With equal weights this is the Gram matrix of within-group centered normals \(n_k-\bar n_{g(k)}\). A collection of straight roads with independent offsets has **zero information for a common relative translation**, even when those roads turn through orthogonal directions. Each scalar offset can absorb that road's normal projection. Shared offset dynamics or curvature within one offset group supply relative information. Independent map-error fields can introduce further confounding; assigning a numeric prior resolves it through prior information.

Revisiting the same physical road gives shared map-displacement variables. Opposite directions reverse the map-normal projection. If independent GNSS positions are known and the two directed lane offsets are known to be equal, \(r_+=n^\top b+l\) and \(r_-=-n^\top b+l\) separate that map projection from the common lane displacement. Without that lane assumption the two offsets remain independent unknowns. The observed opposite-direction differences in the residual study provide no qualification of equal lane offsets.

### Drift observability over time

Consider the reduced local horizontal error dynamics over a time window with constant acceleration error,

\[
\delta p(t)=\delta p_0+t\,\delta v_0+\tfrac12t^2\delta a.
\]

For shared static map translation and constant lane offset,

\[
\delta h_k=n_k^\top(\delta p_0+t_k\delta v_0+
\tfrac12t_k^2\delta a-\delta b)-\delta l.
\]

On a straight road, at three or more distinct times this has rank three in the nine scalar unknowns \((p_0,v_0,a,b,l)\). The observable combinations are the relative lateral intercept, lateral velocity error and lateral constant acceleration error. All along-road components are absent. If lane offset has a free linear drift \(l(t)=l_0+\dot l t\), its rate is confounded with lateral velocity error. A freely changing lane offset at every epoch can absorb the entire map residual history. Finite process covariance is a physical smoothness prior that regularizes such ambiguity.

In a synthetic 12-epoch fixture with normalized time, four epochs per distinct direction, and three complementary normals, the nine-column dynamic matrix has rank seven. The two global translation directions remain. Adding an unknown linear lane rate gives rank eight in ten unknowns; curved geometry links rate and direction in this idealized fixture. Neither case establishes the rank for an actual drive or an independently changing offset at every junction.

For a smoothly supported path with static map geometry, differentiating the geometric relationship gives \(n^\top \dot p_R=\dot l\). Consequently a justified lane-keeping prior can help constrain road-relative lateral velocity and indirectly heading drift through the inertial/NHC model. A derived velocity or heading constraint shares the geometry and lane uncertainty of the position factor. Counting it as an independent map measurement would duplicate the constraint.

### Full navigation and hybrid observability condition

For a fixed, supported association sequence and specified deterministic nuisance transitions, let \(y=(x,\beta,l,\ldots)\) be the continuous joint error and \(\Phi_{k,0}\) the product of the actual state-transition and chart/reset Jacobians. The local deterministic observability test uses

\[
\mathcal O=
\begin{bmatrix}
(H_0^{\mathrm{nav}},0)\\
H_0^{m}\\
(H_1^{\mathrm{nav}},0)\Phi_{1,0}\\
H_1^{m}\Phi_{1,0}\\
\vdots
\end{bmatrix},
\qquad H_k^m=[H_{x,k},-H_{b,k},-1,\ldots].
\]

Here the navigation rows act directly on \(x\); the ordering of map and sensor rows follows their actual epochs. Whitening must retain any sensor process-measurement correlation. With stochastic nuisance transitions, the equivalent batch test stacks the navigation, map, nuisance process, and anchor factors into a joint whitened Jacobian. Separating data-only rank from rank supplied by priors allows inspection of the unobservable directions and marginal navigation information via the nuisance Schur complement. Singular values need physical state scaling (metres, metres/second, radians, bias units and timing) and a finite time horizon. An invertible chart-coordinate change leaves rank invariant.

More generally, partition the whitened time-window Jacobian into navigation and nuisance columns, \(\mathcal A=[A_x,A_\eta]\). With freely eliminated nuisance perturbations, the marginal data information about navigation is

\[
\mathcal I_{x\mid\eta}=A_x^\top(I-A_\eta A_\eta^\dagger)A_x,
\qquad
\operatorname{rank}\mathcal I_{x\mid\eta}
=\operatorname{rank}[A_x,A_\eta]-\operatorname{rank}A_\eta.
\]

Here \(A_\eta^\dagger\) is the Moore–Penrose inverse. A navigation perturbation is indistinguishable in these factors precisely when its predicted residual can be reproduced by the nuisance columns. For navigation-only rows and separate map rows, projecting the map rows away from their free nuisance subspace gives the incremental map observability test on the navigation-only null space. This applies to the full navigation transition matrix and any chosen spatial basis, lane dynamics or connector parameters. Adding qualified prior/process rows gives a different, Bayesian marginal information matrix; report both to identify where the claimed observability comes from.

Different association sequences can fit the same continuous navigation history, especially parallel roads, intersections and off-map travel. Each branch's local rank is a conditional statement; it cannot resolve discrete ambiguity. The full posterior must preserve those alternatives until evidence separates them.

The full 21-state dynamic rank for a particular real trajectory and a particular map field, lane process, and connector model depends on their Jacobians and specified priors. The necessary observability conditions above are structural, and the geometry test below measures their excitation using the retained data. The residual archive did not contain the full per-aperture navigation transition and admitted sensor Jacobians. The subsequent [full 21-state runtime observability study](full_state/README.md) captures those factors in nine bit-identical full baseline replays and tests fixed-map and free-map/offset sensitivity at accepted NHC epochs. The proposed nuisance covariance remains independently unqualified.

## 6. Geometry test on the full recordings

The [rank diagnostic](observability.py) verifies the known analytic ranks, translation null spaces, the scalar map Jacobian by finite difference, and physical covariance invariance under an overlapping-chart coordinate transformation. It then reads the verified map-free Barefoot residual archives. This is a geometry-only test with known road geometry normals and equal weights. It uses the admitted moving samples and exactly the [previous run definition](../map_residuals/README.md#temporal-structure). Neither navigation dynamics nor inferred independent measurement noise enter the numerical calculation.

For each design report the smallest singular value of \(A/\sqrt{M}\), where \(M\) is the number of rows and all static unknowns have units of metres. Zero means a deficient direction, and small nonzero values indicate weak geometric excitation. The numerical rank threshold is \(10^{-10}\); it is a reproducibility tolerance, not a physical acceptance criterion. The known-lane design is \(A=N\). The per-run unknown-lane design eliminates one free scalar offset per continuous directed-way run, yielding centered normals.

| Recording | Moving admitted epochs | Continuous runs | Per-run rank 1 / 2 / 3 | Smallest singular value, known lane | Smallest singular value, free offset per run |
|---|---:|---:|---:|---:|---:|
| Short loop 001 | 1,276 | 25 | 11 / 9 / 5 | 0.650 | 0.0799 |
| Short loop 002 | 1,299 | 27 | 19 / 5 / 3 | 0.540 | 0.2201 |
| Stop-go tight turns | 2,420 | 47 | 27 / 11 / 9 | 0.620 | 0.0256 |
| Covered parking | 12,038 | 265 | 151 / 74 / 40 | 0.596 | 0.0336 |
| Four unmodified baselines pooled | 17,033 | 364 | 208 / 99 / 57 | 0.629 | 0.0915 |
| iOS mixed road, verified original prefix | 3,819 | 60 | 24 / 20 / 16 | 0.675 | 0.0278 |
| iOS mixed road, full continuation* | 4,763 | 80 | 34 / 25 / 21 | 0.687 | 0.0256 |

Per-run rank refers to the three-column design \([N,-\mathbf 1]\) for a constant relative translation and constant lane offset within one run. The pooled four-drive design assumes a common relative translation merely to characterize available directions. It is not a physical model for navigation errors across independent trips.

Only 57 of 364 runs have formal rank three. Their median smallest normalized singular value is \(1.47\times10^{-4}\), so many nominally full-rank runs have negligible ability to separate relative translation from lane offset. When one unconstrained offset is allowed per individual straight-line run, the marginalized translation design has rank zero, as predicted analytically. In the full four-drive geometry, allowing one offset per continuous way run reduces the smallest normalized singular value from 0.629 to 0.0915. Its squared value falls to 2.12% of the known-lane value under this equal-weight design. Those values are geometry scores rather than information in metres squared or independent sample counts.

The following windows are the four previously chosen outdoor-mask times and two Trafalgar inspection intervals on the **unmasked** covered-parking baseline. Their normal sequences illustrate available geometry before any artificial GNSS interruption. An actual masked replay can produce different associations.

| Window (s) | Moving admitted / all epochs | Way runs | Smallest singular value, known lane | Two singular values after eliminating per-run offsets |
|---|---:|---:|---:|---:|
| 160–175 | 142 / 150 | 2 | 0.00154 | \(7.11\times10^{-5},\ 1.43\times10^{-10}\) |
| 180–210 | 259 / 298 | 6 | 0.00599 | \(9.53\times10^{-5},\ <10^{-14}\) |
| 180–240 | 552 / 597 | 10 | 0.36209 | 0.05345, 0.00343 |
| 700–820 | 646 / 1,194 | 16 | 0.69579 | 0.01804, 0.00052 |
| 540–650 | 1,018 / 1,094 | 20 | 0.14853 | 0.01030, 0.00164 |
| 1030–1070 | 372 / 398 | 7 | 0.04065 | \(0.01407,\ 4.74\times10^{-5}\) |

The longer 60 s and 120 s windows have diverse road normals if the lane offset is known. If each continuous way run has an unknown lane offset, the weaker direction has dramatically less excitation. This limiting model creates independent offsets at every support break and can underestimate excitation when the same lane truly persists. It quantifies the cost of losing continuity at those transitions. The two natural GNSS-gap periods give too little moving map support (28 admitted moving epochs in total in the stale-receiver cohort, only two supported runs) to qualify an outage observability model.

*The iOS complete continuation excluded 79 packets individually rejected by the unchanged navigation filter. Its clean prefix and complete continuation remain separately recorded, and it is excluded from the pooled table.

## 7. Consequences for a future estimator

The model's reliable geometric content is the support and orientation of the path. A navigation filter can constrain lateral drift when a road and its lane-relative trajectory remain sufficiently supported. The absolute position/alignment/lane ambiguity requires GNSS, qualified lane placement or independently justified map alignment priors. Turns increase geometric excitation when lane and map-state continuity carry information through them. A way-ID change alone supplies none.

The observed map-free residual at a fixed association, expressed at the chosen vehicle reference point, is approximately \(r_k=n_k^\top(e_{p,k}+B_k\beta)+l_k+\epsilon_k\), with \(e_p=\hat p_R-p_R\). Its covariance involves the joint time-cross-covariances of navigation error, the spatial field and the lane process, including selection effects. Thus a 0.9995 measured residual correlation cannot set a map AR coefficient, and the observed total variance cannot set \(R\). A covariance derived by treating each residual as an independent sensor observation would double-count persistent map or lane uncertainty.

Before filter implementation, the parameters that matter to the model are the uncertainty of the shared map alignment and its spatial deformations, lane offset/rate variation within supported road passages, and continuity probabilities and shape uncertainty for junction/connector modes. The existing dataset constrains only aggregate residual behavior. Controlled simulated trajectories with known map displacement, lane changes and road identity can test covariance consistency and gauge preservation; independent lane/map or reliably surveyed position information is needed to calibrate absolute aiding claims. An offline joint posterior provides a reference against which any later online approximation can be evaluated. Current empirical rank and residual results support studying relative drift first.

## Reproduce

The diagnostic uses the retained observe-only residual archives, verifies their hashes against the original manifest, and derives both synthetic and observed geometry matrix spectra. It requires Python with NumPy. From the repository root:

```sh
python3 integration/current_fusion/benchmark/barefoot/fusion/joint_model/observability.py \\
  --output /tmp/joint-observability.json
```

The [executed observability results](evidence/observability.json) contain the spectra, per-run rank counts, mask-window geometry, and source and analysis hashes. The analytic checks passed for the three rank fixtures, the independent-offset rank deficiency, shared-offset information saturation, covariance-preserving chart transport (zero numerical difference in the fixture), and the map Jacobian (maximum absolute finite-difference error \(2.72\times10^{-11}\)). The study uses the existing road-association evidence without another fusion prototype.
