
---

# 2. CP_SF.md
 

# Position Controller + Safety Filter

## Overview
The proposed control architecture follows a cascade struc-
ture composed of a high-level controller and a low-level
controller. The outer loop calculates torque references from the
position controller and adjusts them using a safety controller
based on barrier functions to ensure the simultaneous fulfill-
ment of the tracking task and safety constraints.


## Position Controller

The proposed position controller is a trajectory-tracking controller based on the dynamic model of the differential-drive robot

- Dynamic and kinematic robot model
- Backstepping controller

## Safety Filter

The proposed safety controller is formulated using a Control Barrier Function **(CBF)** and a Control Lyapunov Function **(CLF)**.


## CLF-CBF Formulation

The proposed controller combines a **Control Lyapunov Function (CLF)** and a **Control Barrier Function (CBF)** within a Quadratic Programming (QP) framework to simultaneously achieve **trajectory tracking** and **safe navigation**. Imposing the following safety and stability restrictions.

$$
L_fV(x)+L_gV(x)u \leq -\lambda V(x),
$$

$$
L_fB(x)+L_gB(x)u
\ge
-\gamma B(x),
$$

where

- $V(x)$ is the Control Lyapunov Function.
- $\lambda > 0$ determines the convergence rate.
- $B(x)$ is the Control Barrier Function.
- $\gamma>0$ controls how aggressively the controller keeps the robot away from unsafe regions.

### Quadratic Programming (QP)

Both objectives are combined into a single optimization problem solved online at every control cycle:

$$
\begin{aligned}
\min_{u,\delta}\quad
&
w_u\|u\|_2^2
+
w_\delta\|\delta\|_2^2
\\
\text{s.t.}\quad
&
\begin{cases}
L_fV(x)+L_gV(x)u
\le
-\lambda V(x)+\delta,\\
L_fB(x)+L_gB(x)u
\ge
-\gamma B(x).
\end{cases}
\end{aligned}
$$

The slack variable $\delta$ allows temporary relaxation of the CLF constraint whenever stabilization conflicts with safety. In contrast, the CBF constraint is never relaxed, ensuring that safety always has the highest priority.


## CLF-CBF Quadratic Programming Formulation

To ensure safe navigation, the controller is formulated as a quadratic programming (QP) problem. Optimization prioritizes the safety constraint imposed by the control barrier function (CBF), while the control Lyapunov function (CLF) is made more flexible by using a slack variable when it is not possible to satisfy both objectives simultaneously.

The resulting optimization problem is

$$
    \begin{aligned}
    \min_{u,\delta}\quad
    & w_u \|u\|_2^2 + w_\delta \|\delta\|_2^2 \\
    \text{s.t.}\quad
    &
    \begin{cases}
    L_fV(x)+L_gV(x)u
    \le
    -\lambda V(x)+\delta,\\[2mm]
    L_fB(x)+L_gB(x)u
    \ge
    -\gamma B(x).
    \end{cases}
    \end{aligned}
$$

where

- $u$ is the control input.
- $\delta$ is the slack variable that relaxes the CLF constraint when necessary.
- $V(x)$ is the Control Lyapunov Function.
- $B(x)$ is the Control Barrier Function.
- $w_u$ penalizes the control effort.
- $w_\delta$ penalizes the violation of the stabilization objective.

## ROS2 Implementation

The package can be found in the folder

### Nodes
- Suscribers: 
    * \Odometria_kf
    * \torque

- Publishers:
    * \signal_control


