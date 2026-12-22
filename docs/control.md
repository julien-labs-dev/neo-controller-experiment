# From pose error to joint velocity

[Overview](../README.md) · [ROS 2 interface](ros2.md) · [Validation](validation.md)

The [original planner](https://julienpassama.com/en/planning.html) updates a small
quadratic program every time the arm or an obstacle moves. This library keeps
that control law separate from the simulation clock, middleware and rendering.
A call to [`Controller::step`](../src/controller.cpp) computes one velocity
command. It does not choose waypoints or remember the previous command.

## Frames and geometry

All vectors use the fixed base frame. Joint angles $q$ are in radians. A pose
consists of the flange position $p$ in metres and a unit quaternion that rotates
flange coordinates into the base. The code uses standard Denavit–Hartenberg
transforms, with no tool after the last frame.

$$
{}^{i-1}T_i = R_z(q_i)\,T_z(d_i)\,T_x(a_i)\,R_x(\alpha_i)
$$

Here $a_i,d_i$ are lengths in metres and $\alpha_i$ is the link twist in radians.
With $o_{i-1}$ the previous origin and $z_{i-1}$ its unit joint axis, the
[geometric Jacobian](../src/model.cpp) maps joint rates to the flange twist.

$$
J_i =
\begin{bmatrix}
z_{i-1} \times (p-o_{i-1})\\
z_{i-1}
\end{bmatrix},
\qquad
\begin{bmatrix}v\\\omega\end{bmatrix}=J(q)\dot q
$$

$v$ is the linear velocity in m/s and $\omega$ the angular velocity in rad/s.
The top three rows always come first, including in the reported slack.

## Tracking and manipulability

Let $p_g,R_g$ denote the goal and $p,R$ the current pose. The last three
components of the error form the shortest rotation vector in radians.

$$
e=\begin{bmatrix}p_g-p\\\operatorname{Log}(R_gR^\mathsf{T})^\vee\end{bmatrix},
\quad v_d=e\,\min\left(k_p,\frac{v_{\max}}{\max(10^{-8},\lVert e\rVert_2)}\right)
$$

The reference $v_d$ has six components. The simulator combines numerical values in
metres and radians with equal weight. Its norm cap is a tuning convention.
It does not specify a physical speed limit for the flange.

The full six-row [Yoshikawa measure](https://doi.org/10.1177/027836498500400201)
rewards joint configurations that preserve freedom of motion.

$$
m(q)=\sqrt{\det(JJ^\mathsf{T})},\qquad
g_i=\frac{m(q+h e_i)-m(q-h e_i)}{2h}
$$

Here $e_i$ denotes a unit joint direction and $h=10^{-5}$ rad. With radians
treated as dimensionless, $m$ scales as m³. A failed factorization or a pivot
below $10^{-14}$ returns zero manipulability. Flat or singular configurations
may have little useful gradient. The instantaneous improvement estimate is
$g^\mathsf{T}\dot q$.

## Quadratic program

The formulation follows equations 19–29 of
[Haviland and Corke, NEO](https://arxiv.org/pdf/2010.08686#page=5).
Let $x=\dot q$ and let $\delta$ be the six-dimensional tracking slack.
The core minimizes

$$
\frac{\lambda_q}{2}\lVert x\rVert_2^2
+ \frac{\lambda_\delta}{2}\lVert\delta\rVert_2^2
- w g^\mathsf{T}x,
\qquad Jx+\delta=v_d
$$

subject to the inequalities below. The scale $L=0.81\sum_i\sqrt{a_i^2+d_i^2}$
in metres follows the simulator. The weights are
$\lambda_\delta=1/\max(10^{-5},\lVert e\rVert_1)$ and $w=0.08\,k_m/L^3$.
As the error falls, tracking becomes more expensive to relax. At the goal,
redundant arms can still move in directions that improve manipulability.

Eliminating $\delta=v_d-Jx$ preserves its two-sided box constraint and leaves
only 6–9 variables. The reduced objective is $\frac12 x^\mathsf{T}Hx+f^\mathsf{T}x$.

$$
H=\lambda_q I + \lambda_\delta J^\mathsf{T}J,\qquad
f=-\lambda_\delta J^\mathsf{T}v_d-wg
$$

A positive $\lambda_q$ makes $H$ positive definite even at a singularity.
The [dual active-set solver](../src/qp.cpp) factors $H$ once and solves small
Schur systems for the currently binding rows. It can remove a blocking row
before an entering row becomes active. This implementation draws on
[Goldfarb and Idnani](https://doi.org/10.1007/BF02591962).

### Default tuning

| Field in [`Config`](../include/neo/controller.hpp) | Default | Effect |
| --- | ---: | --- |
| `task_gain` | 2.5 s⁻¹ | Proportional tracking gain $k_p$ |
| `twist_limit` | 1.8 | Mixed reference norm cap $v_{\max}$ |
| `joint_penalty` | 0.01 | Joint velocity regularizer $\lambda_q$ |
| `slack_limit` | 10 | Bound on each $\lvert\delta_i\rvert$ in m/s or rad/s |
| `manipulability_gain` | 1 | Multiplier $k_m$. Set to zero to isolate tracking |
| `distance_gain` | 4 s⁻¹ | Rate $k_d$ for clearance constraints |

## Inequalities

**Joint limits.** For each joint and each sign $s\in\{-1,+1\}$, let $r$ be
the remaining angle in that direction, $u$ the positive speed rating and
$\Delta t$ the sample period. Angles below use radians.

$$
s x_i\le\min\left(u,\frac{r}{\Delta t},
u\frac{r-0.035}{0.65-0.035}\right)
$$

Inside the 0.035 rad reserve the bound becomes negative, asking the joint to
move away from its stop. All six slack components also satisfy
$-\delta_{\max}\le v_d-Jx\le\delta_{\max}$.

**Distances.** [Collision geometry](../src/collision.cpp) approximates each
link by a capsule between consecutive DH origins. A zero-length capsule is
a sphere. Distances are signed surface-to-surface gaps in metres. For a gap
$d(q,t)$, compute its joint derivative by central differences with the same
perturbations as the manipulability gradient. Holding joints fixed gives

$$
\dot d_{\mathrm{env}} \approx
\frac{d(q,t+\Delta t)-d(q,t)}{\Delta t},\qquad
-\nabla_q d^\mathsf{T}x\le k_d(d-d_{\mathrm{reserve}})+\dot d_{\mathrm{env}}
$$

An approaching sphere has a negative environmental rate and tightens the
bound. A stationary floor or pair of robot links contributes zero environmental
rate. Spheres are extrapolated at constant velocity during the step.

| Geometry | Enable below | Reserve | Details |
| --- | ---: | ---: | --- |
| Link and external sphere | $0.15L$ | $0.025L$ | All links against up to eight spheres |
| Floor | $0.15L$ | $0.025L$ | Lower endpoint height minus radius, except the base link |
| Self-collision | $0.07L$ | $0.009L$ | Selected non-adjacent capsule pairs |

The [pair builder](../src/model.cpp) skips neighbours and closely spaced origins
that share a joint housing. The six-axis model retains one such elbow pair with
trimmed ends. These choices depend on the arm model. Review the exclusion list
and collision radii before reusing a chain.

## Step acceptance

1. Validate finite inputs, quaternion norm, joint limits, positive radii and a
   horizon of 10 µs to 100 ms. Reject an initial gap at or below $0.004L$.
2. Solve the QP with at most 100 active-set iterations. Inactive rows enter
   above $10^{-8}$ violation. Accept only if the unscaled KKT residual is below
   $10^{-5}$. The residual combines stationarity norm, positive primal and
   dual violations and absolute complementarity error.
3. Check joint limits at the proposed endpoint. Sample along the joint segment
   with at least two substeps, limiting the joint increment norm to 0.012 rad
   and each sphere's displacement to $0.006L$ per substep. Reject if more
   than 128 substeps are needed or a sampled gap falls to $0.004L$ or less.
4. Return the command and a [`Report`](../include/neo/controller.hpp). A
   rejected step returns a status and a zero vector of the model's size.
   Only successful steps guarantee a complete report.

These checks deliberately go beyond the [browser implementation](https://julienpassama.com/assets/js/planification/neo.js).
The C++ port checks both ends of each floor capsule, bounds the sampling work
and rejects very small clearances before attempting a step.

## Robot presets and sources

The exact simulator parameters are in [presets.cpp](../src/presets.cpp).
The home postures, capsule radii, thresholds and [demo motion](../examples/scenario.hpp)
are simulation choices. Manufacturer model names identify the geometry that
inspired each preset.

| Key | Axes | Geometry and limits |
| --- | ---: | --- |
| `panda` | 7 | Franka [frame description](https://github.com/frankarobotics/franka_ros/blob/develop/franka_description/robots/common/franka_arm.xacro) and [joint limits](https://github.com/frankarobotics/franka_ros/blob/develop/franka_description/robots/panda/joint_limits.yaml). Flange at 107 mm, no hand |
| `ur5e` | 6 | [Universal Robots DH parameters](https://www.universal-robots.com/developer/hardware-and-motion/robot-motion-dh-parameters/) and [UR5e manual](https://www.universal-robots.com/manuals/EN/PDF/SW5_26/user-manual-UR5e-PDF_online/710-965-00_UR5e_User_Manual_en_Global.pdf#page=15). The simulator limits the elbow to ±160° |
| `iiwa14` | 7 | KUKA LBR iiwa 14 R820. [Table 8](https://www.mdpi.com/2075-1702/13/10/944) converted to standard DH, a 126 mm terminal offset and [joint ratings, p. 22](https://res.cloudinary.com/reshape-prod/image/upload/v1706642086/products/documents/dq4j02zplk582s3qcemj.pdf#page=22) |
| `axis09` | 9 | Original redundant arm from [the portfolio](https://julienpassama.com/en/sources.html#axis09) |

To define a chain, pass a `std::vector<neo::Joint>` to `neo::Model`.
Each joint supplies `a, d, alpha, lower, upper, speed, home, radius` in SI
units. The core accepts 6–9 revolute joints. The ROS launchers select named
presets. The mock URDF covers the Panda only.

## Limits

The controller is local and reactive. Obstacles can trap the arm in a local
minimum. A task may need a global planner or a different goal. Finite
differences can be sensitive to transitions between closest features and to
the rotation ambiguity at exactly π. Sampled checks can miss contact between
samples. A retreat command may be infeasible, and an external object may keep
moving after rejection.

The [moving scenario](validation.md#reference-run) can request poses
that are reachable in free space but obstructed by a sphere. The tracking
slack allows a pose error when avoidance is active.

The model has no mesh-level guarantees, tool attachments, acceleration or
jerk constraints, inertial model, actuation delay or certified stop. The
bounded QP is useful for profiling. The ROS node uses a general-purpose
executor and allocates messages. No worst-case execution time or hard
real-time guarantee is claimed.
