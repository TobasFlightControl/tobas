# tobas_trajectory_generation

## Minimum-time velocity transitions

[`JerkLimitedVelocityTrajectory`](./include/tobas_trajectory_generation/offline/jerk_limited_velocity.hpp)
takes an initial position, velocity, and acceleration and reaches a specified velocity and acceleration in minimum time.
The final position is free.
The [implementation](./src/offline/jerk_limited_velocity.cpp) integrates at most three constant-jerk segments.

```cpp
const tobas::traj::JerkLimitedVelocityTrajectory trajectory(p0, v0, a0, vf, af, max_jerk, max_acc);
const auto point = trajectory.get(t);
```

The derivation below explains how to choose the first ramp direction, when to hold the acceleration limit, and why no admissible trajectory can reach the target sooner.

### Problem and assumptions

Minimize $T \ge 0$ for the one-dimensional dynamics

$$
\dot p = v, \qquad \dot v = a, \qquad \dot a = j
$$

subject to

$$
\begin{aligned}
(p(0),v(0),a(0)) &= (p_0,v_0,a_0), \\
(v(T),a(T)) &= (v_f,a_f), \\
|a(t)| &\le A, \qquad |j(t)| \le J.
\end{aligned}
$$

Here $J$ is `_max_jerk` and $A$ is `_max_acc`, both finite and strictly positive.
Assume finite states, $|a_0|, |a_f| \le A$, and exact arithmetic.
Acceleration is absolutely continuous and the jerk bound holds almost everywhere, allowing jumps in jerk at the switches.
There is no speed bound or requirement that velocity change monotonically.

Since $p(T)$ is free, the only integral constraint is

$$
\int_0^T a(t)\,dt = \Delta v, \qquad \Delta v = v_f-v_0.
$$

Thus $p_0$ shifts the position profile without affecting the switching times.

### Direct ramp and switching direction

Integrating the jerk bound gives $|a_f-a_0|\le JT$, so $T\ge T_0=|a_f-a_0|/J$.
For $T=T_0>0$, equality requires maximum jerk of a single sign almost everywhere.
This direct ramp contributes the velocity change

$$
\Delta v_0 = \frac{a_0+a_f}{2}T_0.
$$

Define the residual velocity change (`remaining`) as

$$
s = \Delta v - \Delta v_0
  = v_f-v_0-\frac{(a_0+a_f)|a_f-a_0|}{2J}.
$$

If $s=0$, the direct ramp meets both targets and attains the lower bound $T_0$.
This includes $T_0=0$ when both endpoint velocities and accelerations coincide.

For $s \ne 0$, reflect the acceleration axis by $d=\operatorname{sign}(s)$.
Write $b(t)=d\,a(t)$, $b_0=d\,a_0$, $b_f=d\,a_f$, and $e=\max(b_0,b_f)$.
In these coordinates the required area exceeds the direct ramp area by $|s|$.
The implementation uses `edge` $=d\,e$, so `edge` is the larger original acceleration for $s>0$ and the smaller one for $s<0$.

### Reachable area and proof of optimality

Fix any candidate duration $T \ge T_0$.
The jerk bound limits how far $b(t)$ can rise from $b_0$ and how far it can fall to reach $b_f$ in the remaining time.
Together with the acceleration bound this gives the pointwise upper envelope

$$
b(t) \le U_T(t) = \min\{b_0+Jt,\ A,\ b_f+J(T-t)\}.
$$

The envelope itself is admissible.
It starts at $b_0$, ends at $b_f$, stays above $-A$, and has slopes in $\{J,0,-J\}$ wherever differentiable.
It therefore attains the largest possible signed velocity change at this duration.
Let its extra area relative to the direct ramp be

$$
F(T)=\int_0^T U_T(t)\,dt-d\,\Delta v_0.
$$

Every feasible duration must satisfy $F(T)\ge |s|$.
At equality the envelope reaches the target exactly.
It remains to find the **first** equality.

#### Two ramps

Without the cap, the rising and falling lines intersect at acceleration

$$
h(T)=\frac{JT+b_0+b_f}{2}=e+\frac{J}{2}(T-T_0).
$$

For $h(T)\le A$, integrate the two ramps using $dt=\pm db/J$.
Their combined area is $(2h^2-b_0^2-b_f^2)/(2J)$.
At $T=T_0$ the same expression with $h=e$ gives the direct ramp area, so

$$
F(T)=\frac{h(T)^2-e^2}{J}.
$$

Solving $F(T)=|s|$ gives the unconstrained peak magnitude (`magnitude`)

$$
H=\sqrt{e^2+J|s|}
 =\sqrt{\frac{a_0^2+a_f^2}{2}+dJ\Delta v}.
$$

The positive root is essential.
Since $|s|>0$, we have $-H<e<H$.
As $T$ increases, $h$ starts at $e$ and increases strictly.
For every $e\le h<H$, we have $h^2<H^2$ and hence $F(T)<|s|$.
This argument also covers $e<0$, when $F$ initially decreases.

If $H\le A$, the earliest feasible duration is therefore

$$
T_* = T_0 + \frac{2(H-e)}{J}.
$$

#### Two ramps with a hold at the limit

If $H>A$, the envelope first touches the limit at $T_A=T_0+2(A-e)/J$.
Every duration up to $T_A$ gives insufficient area by the preceding argument.
For $T>T_A$, the two ramp durations stay fixed and the extra time is spent at $A$.
Consequently

$$
F(T)=\frac{A^2-e^2}{J}+A(T-T_A).
$$

This is strictly increasing, so the first feasible duration is

$$
T_* = T_A + \frac{|s|-(A^2-e^2)/J}{A}.
$$

In both cases $a(t)=d\,U_{T_*}(t)$ attains the target and every shorter duration is infeasible.
Reflection preserves both bounds, which proves optimality for either sign of $s$.

### Switching times in the implementation

For $s\ne0$, set the signed peak (`peak`) to $a_p=d\min(H,A)$.
For $s=0$, set $a_p=a_f$ to represent the direct ramp.
The ramp durations and their total contribution to velocity are

$$
\begin{aligned}
\tau_1 &= |a_p-a_0|/J, & \tau_3 &= |a_f-a_p|/J,\\
\Delta v_{\mathrm{ramps}} &=
\frac{a_0+a_p}{2}\tau_1 + \frac{a_p+a_f}{2}\tau_3.
\end{aligned}
$$

For a capped peak, the hold duration is $\tau_2=(\Delta v-\Delta v_{\mathrm{ramps}})/a_p$.
Here $|a_p|=A>0$.
Otherwise $\tau_2=0$, including the direct ramp.
The code clamps `hold` to a nonnegative value to guard against roundoff.

| Segment               | Initial state | Jerk                            | End time                          |
| --------------------- | ------------- | ------------------------------- | --------------------------------- |
| First ramp            | `start_`      | $J\operatorname{sign}(a_p-a_0)$ | `t1_` $=\tau_1$                   |
| Constant acceleration | `plateau_`    | $0$                             | `t2_` $=\tau_1+\tau_2$            |
| Final ramp            | `ramp_down_`  | $J\operatorname{sign}(a_f-a_p)$ | `t3_` $=T_*=\tau_1+\tau_2+\tau_3$ |

Zero-duration segments contribute no motion, so the jerk sign assigned to them by `std::copysign` has no effect.

### Evaluating the trajectory

For elapsed time $u$ within a segment starting at $(p_i,v_i,a_i)$, `advance` integrates constant jerk $j$ exactly in real arithmetic.

$$
\begin{aligned}
p &= p_i+v_i u+\tfrac12 a_i u^2+\tfrac16 j u^3,\\
v &= v_i+a_i u+\tfrac12 j u^2,\\
a &= a_i+j u.
\end{aligned}
$$

Each segment starts at the preceding endpoint, so $p$, $v$, and $a$ are continuous.
`get(t)` returns the initial state for $t\le0$.
After `duration()` it integrates from `end_` with $j=0$ and $a=a_f$.
A brake with $v_f=a_f=0$ holds its stopping position.
A descent with $v_f<0$ and $a_f=0$ continues at constant speed.
If $a_f\ne0$, the target velocity is attained at $T_*$ and then changes at rate $a_f$.

### Descent from rest

For $v_0=a_0=a_f=0$ and $v_f=-V$ with $V>0$, we obtain $s=-V$, $e=0$, and $H=\sqrt{JV}$.
The acceleration is symmetric in time, so $v(t)+v(T_*-t)=-V$ and the mean velocity is $-V/2$.

$$
T_* =
\begin{cases}
2\sqrt{V/J} & V\le A^2/J,\\
V/A+A/J & V>A^2/J,
\end{cases}
\qquad
p(T_*)=p_0-\frac{VT_*}{2}.
$$

With $J=4\,\mathrm{m/s^3}$, $A=3\,\mathrm{m/s^2}$, and $V=0.6\,\mathrm{m/s}$, the transition lasts about $0.775\,\mathrm{s}$ and descends about $0.232\,\mathrm{m}$.

### Limits of the guarantee

**Initial acceleration outside the bound.**
If $|a_0|>A$, the original constraint is already violated at $t=0$.
The implementation immediately applies maximum jerk toward $a_r=\operatorname{sign}(a_0)A$.
It reenters the allowed range after $T_r=(|a_0|-A)/J$ with velocity $v_r=v_0+(a_0+a_r)T_r/2$.
This is the earliest possible recovery.
The direct ramp to $a_f$ contains the same initial segment, so subtracting it from both the requested and direct velocity changes leaves $s$ unchanged.
For $s=0$, the rest of the direct ramp is already optimal.
For $s\ne0$, there are two ways the recovery can affect the peak calculation.

- If $d\,a_0<-A$, replacing $a_0$ by $a_r$ leaves $e=b_f$ unchanged, so the peak and hold are unchanged.
- If $d\,a_0>A$, both calculations cap the peak at $a_r=dA$.
  The two ramps together give the direct ramp area, so the hold lasts $|s|/A$.

Thus the implementation follows the optimal bounded trajectory from $(v_r,a_r)$ after the recovery.
The optimality statement in this case assumes that immediate maximum-jerk recovery is required.

**Floating-point switching.**
The constructor compares `remaining` directly with zero.
For $e<0$, even a tiny nonzero residual can require a large excursion in acceleration.
For example, $v_0=0.1$, $v_f=0.3$, $a_0=1.5$, $a_f=0.5$, $J=5$, and $A=2$ give $s=0$ and $T_*=0.2$ in exact decimal arithmetic.
With binary64 arithmetic the residual can be about $-2.78\times10^{-17}$, selecting a negative peak and a duration of about $0.6$.
The proof assumes exact data and arithmetic.
The implementation checks both limits and $a_f$ and assumes finite $p_0$, $v_0$, $a_0$, and $v_f$ with representable intermediate results.
