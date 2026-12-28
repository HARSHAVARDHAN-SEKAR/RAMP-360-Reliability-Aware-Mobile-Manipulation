# Problem formulation

## The decision

A mobile manipulator must pick a box from a counter. Before driving, it knows

* the static scene $\mathcal{S}$ (counter, shelf board, clutter, walls) from its map,
* an estimate $\hat{o}$ of the object pose, with covariance $\Sigma_o$,
* its own start pose $s$.

It must choose **where to stop**: a base pose $g = (x, y, \theta)$. After that, Nav2 drives
to $g$ and the arm (MoveIt) picks. The question RAMP-360 studies is how to choose $g$ when
the robot will not arrive exactly at $g$, and the object is not exactly at $\hat{o}$.

## What can go wrong between choosing $g$ and closing the gripper

The robot really stops at $b = g \oplus e$, where $e$ is the **arrival error**. Two things
produce it, and both were measured in Gazebo (`results/gazebo/`):

* Nav2's stateful goal checker accepts the **first** pose inside its tolerance circle (5 cm
  here), judged on the robot's own estimate, so the robot stops **short along the direction it
  arrived from**. In the first 20 pick missions it stopped short in 20 of 20 arrivals (8.7 cm
  on average). The dedicated study, with every goal approached from the start pose,
  reproduced this: 14 of 14, 8.4 cm.
* AMCL's error at that moment (median 6 cm in the missions) adds to it.

A stop-short bias of this size is larger than a typical object-estimate error (2 cm), so it
dominates base placement. A zero-mean model cannot represent it.

Once stopped, the robot either

* **re-perceives** the object from where it really is (closed loop, the default), giving a
  relative measurement with small error $\epsilon_r$, or
* **reaches open loop** for $\hat{o}$ through its localisation estimate.

The grasp then succeeds if, from the true base pose $b$:

1. the base footprint is collision free,
2. a top-down pre-grasp *and* grasp pose have IK solutions on the **same** branch (so the
   straight descent needs no configuration flip), within joint limits,
3. both are well conditioned: $m(q) = |\det J(q)| \ge m_{\min}$,
4. the arm + gripper capsules keep clearance $\ge d_{\min}$ from the scene, the floor and the
   robot's own deck,
5. the TCP lands within the gripper's tolerance of the real object (2 cm lateral, 2 cm vertical).

Call this event $\mathrm{Succ}(g, e, o, \epsilon)$.

## Three ways to choose $g$

**A — sequential.** A fixed stand-off: project $\hat{o}$ onto the counter edge, back off
0.40 m along the edge normal, face the counter. No feasibility check. This is the
"navigate, then manipulate" default.

**B — reachability.** Generate candidates on rings around $\hat{o}$
(radius 0.45–1.05 m, every 15°, heading offsets −60…60° from facing the object), keep those that
pass checks 1–4 *nominally* (with $e = 0$, $o = \hat{o}$), and pick the best
$\min(m/m_{\text{ref}}, 1) - w_{\text{nav}}\,\lVert g - s \rVert$. This is what a reachability
map gives you: feasible, but possibly right at the edge of feasibility.

**C — robust (chance-constrained).** Same candidates, but score each by the probability of
success under the error model:

$$ \hat P(g) = \frac{1}{N} \sum_{i=1}^{N} \mathbb{1}\!\left[\mathrm{Succ}(g, e_i, o_i, \epsilon_i)\right],
\qquad e_i \sim p(e),\; o_i \sim \mathcal{N}(\hat{o}, \Sigma_o) $$

$$ g^\star = \arg\max_g \hat P(g), \qquad \text{refuse the task if } \hat P(g^\star) < p_{\min}. $$

There is **no weighted sum of uncertainty, clearance and singularity costs**. Those enter as
hard constraints inside $\mathrm{Succ}$, and the uncertainty enters through the sampling. The
only tuning knob that trades completion for safety is $p_{\min}$, and the benchmark reports
every value of it (see "Method C at every refusal threshold" in the kinematic summary).

### Making the estimate cheap and fair

* **Common random numbers.** Sample $i$ uses the same random stream for every candidate, so
  differences between candidates reflect geometry, not sampling noise.
* **Successive halving.** 24 samples for every feasible candidate, then 200 more for the best
  10. Median planning time: 67 ms on one core of the test container (`summary.md`, "Planning time").
* **Calibration check.** Refused goals are still executed in the benchmark ("shadow runs"),
  so predicted vs observed success can be compared over the whole range, including below
  $p_{\min}$. The planner's predictions are well calibrated; mid-range predictions are slightly
  pessimistic.

## Arrival error model

In the goal frame,

$$ e = \underbrace{b_a \begin{pmatrix}\cos\alpha \\ \sin\alpha\end{pmatrix}}_{\text{stop short along the approach}}
 + \begin{pmatrix} b_x \\ b_y \end{pmatrix} + \eta_{xy}, \qquad
 e_\theta = b_\theta + \eta_\theta, $$

where $\alpha$ is the approach direction relative to the goal heading. The planner uses the
straight line from the start to the candidate as a proxy for the end of the Nav2 path. The
noise $\eta$ is Gaussian with $\sigma_{xy}, \sigma_\theta$, radially clipped at the
goal-checker tolerance.

The benchmark sweeps zero-bias levels (that is what `results/kinematic/` contains), and
`ramp_core.yaml` ships the values fitted in Gazebo by `goal_error_study` +
`scripts/fit_exec_noise.py`: bias −8.4 cm along the approach, residual spread 3.4 cm and 3.9°
(`results/gazebo/goal_error_demo_open.csv`). In the earlier short-hop study, removing the
approach bias cut the residual spread from about 4.3 cm to 2.3 cm, so the bias explains most
of the error.

## Placing: the same planner, open loop

For the place task the "object" is the box resting at the drop point, and the planner's
execution model runs open loop: the drop point is only known in the map, so the TCP target is
computed through the localisation estimate $\hat b = b \oplus \ell$ and the placement error is
the localisation error $\ell$, whatever the arrival error. Success means landing inside the
drop zone (±15 cm) instead of inside the gripper tolerance. With AMCL's measured error
($\sigma_\ell \approx 5$ cm) the tolerance factor alone is
$1 - e^{-\frac{1}{2}(0.15/0.05)^2} \approx 0.99$; for a ±10 cm zone it would be about 0.84,
below $p_{\min}$, and C refused every place.

## Reliability from where the base stopped

After arrival the wrist camera measures the box relative to the base, so the question changes
from "which pose will work?" to "will the grasp work from **here**?". The supervisor answers it
in closed form (`ramp::successFromHere`):

$$ P_{\text{here}} = \mathbb{1}\!\left[\mathrm{Feasible}(b, \hat t)\right] \cdot
\left(1 - e^{-\frac{1}{2}(\tau_{xy}/\sigma_{xy})^2}\right) \cdot
\operatorname{erf}\!\left(\frac{\tau_z}{\sqrt{2}\,\sigma_z}\right) $$

* $\mathrm{Feasible}$: the same IK, joint-limit, manipulability and clearance checks as the
  planner, at the measured target $\hat t$ from the believed base pose $b$;
* the second factor: the probability that an isotropic 2-D Gaussian error stays inside the
  gripper's lateral tolerance $\tau_{xy}$ (Rayleigh-distributed radius);
* the third factor: the same for height;
* $\sigma = \sqrt{\sigma_{\text{detector}}^2 + \sigma_{\text{arm}}^2}$, with the detector's
  covariance (inflated ×4 for a partial view) and 3 mm of arm calibration error.

Localisation error does not enter: object and arm are both measured from the base. Below
$p_{\min} = 0.8$ the supervisor, in `recover` mode, re-plans the base pose for the box **where it
was measured** and drives there; in `refuse` mode it stops. For the place task the same formula
runs with the place tolerance and the calibrated localisation error.

## Kinematics

UR5e, standard DH (Universal Robots' published parameters), closed-form IK with up to 8
solutions, every solution verified by forward kinematics (unit tests: 5 000 random
configurations recovered exactly). The planner's model and the URDF agree to 0.0 mm over
500 random configurations (`scripts/check_model_consistency.py`).

## Relation to prior work

Choosing a base pose by its probability of manipulation success under state uncertainty is
the idea behind **Action-Related Places** (Stulp, Fedrizzi, Mösenlechner and Beetz, *Learning and
Reasoning with Action-Related Places for Robust Mobile Manipulation*, JAIR 43, 2012), which
learns the success model from experience. RAMP-360 computes it analytically from a
kinematic model and an explicit error model instead. It does so inside a ROS 2 Jazzy, Nav2 and
MoveIt 2 stack, and it measures the error model from the navigation stack it actually runs.
Reachability maps / inverse reachability maps (method B) are the standard feasibility-only
baseline.
