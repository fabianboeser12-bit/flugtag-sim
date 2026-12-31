# Red Bull Flugtag Physics Simulator — Aerodynamics, Flight Dynamics, Structural & Hydrodynamics Mathematical Specification

**Document ID:** `02-aerodynamics-and-flight-dynamics.md`  
**Scope:** Complete, implementation-ready mathematical core for 6-DOF and 3-DOF Red Bull Flugtag simulation (ramp acceleration, ramp-lip tip-off, low-Reynolds-number full-envelope aerodynamics, ground effect, pilot control, structural spar failure, marine atmospheric boundary layer, and water-entry hydrodynamics).  
**Unit System:** Strict SI throughout ($\text{m}, \text{kg}, \text{s}, \text{N}, \text{Pa}, \text{rad}, \text{K}$), except where degrees or imperial equivalents are explicitly labeled in reference tables.

---

## Table of Contents

1. [Coordinate Frames, Sign Conventions & State Representation](#1-coordinate-frames-sign-conventions--state-representation)
2. [Ramp Run, Biomechanical Push-Power & Ramp-Lip Tip-Off Mechanics](#2-ramp-run-biomechanical-push-power--ramp-lip-tip-off-mechanics)
3. [Low-Reynolds-Number Full-Envelope Aerodynamics](#3-low-reynolds-number-full-envelope-aerodynamics)
4. [Ground Effect (Ramp Deck & Water Surface)](#4-ground-effect-ramp-deck--water-surface)
5. [Stability, Pilot Control & Structural Spar Failure](#5-stability-pilot-control--structural-spar-failure)
6. [Atmosphere, Wind, Turbulence & Water Entry Hydrodynamics](#6-atmosphere-wind-turbulence--water-entry-hydrodynamics)
7. [Numerical Integration, Sub-Stepping & Edge-Case Guards](#7-numerical-integration-sub-stepping--edge-case-guards)
8. [Reference Parameter Tables & Unit-Test Verification Checks](#8-reference-parameter-tables--unit-test-verification-checks)

---

## 1. Coordinate Frames, Sign Conventions & State Representation

All vectors use column notation. A subscript denotes the frame in which a vector's components are expressed: $W$ (World), $b$ (Body CG), $\mathcal{S}$ (Structural geometry), $i$ (local aerodynamic strip $i$).

### 1.1 Coordinate Frames

1. **Inertial World Frame $\mathcal{W}$ (Runway-Aligned NED — North-East-Down):**
   - **Origin $O_W$:** On the calm water surface directly beneath the centerline of the ramp exit lip.
   - **$+X_W$:** Horizontal downrange along the ramp centerline, pointing out over the water. The ramp deck spans $X_W \in [-L_{\text{ramp}},\, 0]$; flight over open water is $X_W > 0$.
   - **$+Y_W$:** Horizontal lateral axis, pointing to the pilot's **right (starboard)** when facing downrange.
   - **$+Z_W$:** Vertical axis, pointing **downward** (standard aerospace NED).
     - Water surface lies at $Z_W = 0$.
     - Geometric altitude above water is $h = -Z_W$.
     - Ramp exit lip at height $H_{\text{ramp}}$ above water sits at $(X_W, Y_W, Z_W) = (0,\, 0,\, -H_{\text{ramp}})$.
     - Gravitational acceleration vector: $\mathbf{g}_W = [0,\; 0,\; +g]^T$ with $g = 9.80665\,\text{m/s}^2$.
   - **Right-handedness:** $\hat{\mathbf{e}}_{X_W} \times \hat{\mathbf{e}}_{Y_W} = \hat{\mathbf{e}}_{Z_W}$.
   - **Mapping to WebGL / Three.js Y-up Rendering Frame** (exact proper rotation, $\det = +1$):
     $$\begin{bmatrix} x_{\text{gl}} \\ y_{\text{gl}} \\ z_{\text{gl}} \end{bmatrix} = \begin{bmatrix} X_W \\ -Z_W \\ Y_W \end{bmatrix}$$

2. **Structural Reference Frame $\mathcal{S}$ (Craft-Fixed Geometric Datum):**
   - **Origin $O_\mathcal{S}$:** Fixed geometric datum on the craft (by convention, the main wing root leading edge on the symmetry plane).
   - Axes $(x_\mathcal{S}, y_\mathcal{S}, z_\mathcal{S})$ are parallel to the Body frame $\mathcal{B}$ (Forward-Right-Down).
   - All component positions (wing strips, tail surfaces, wheels, pilot seat, pusher handle) are defined statically in $\mathcal{S}$. This cleanly supports mid-flight CG shifts (weight-shift control, cart separation, or wing failure).

3. **Body Frame $\mathcal{B}$ (FRD — Forward-Right-Down at Instantaneous CG):**
   - **Origin $O_B$:** Instantaneous Center of Gravity (CG) of the currently attached mass assembly, located at $\mathbf{r}_{\text{CG},\mathcal{S}}(t)$ in $\mathcal{S}$.
   - Any point $\mathbf{r}_{k,\mathcal{S}}$ in $\mathcal{S}$ has body-frame moment arm:
     $$\mathbf{r}_{k,b} = \mathbf{r}_{k,\mathcal{S}} - \mathbf{r}_{\text{CG},\mathcal{S}}(t)$$
   - **$+x_b$:** Forward along the fuselage reference line (nose).
   - **$+y_b$:** Starboard (out the right wing).
   - **$+z_b$:** Ventral (downward through the belly).
   - **Body angular velocity $\boldsymbol{\omega}_b = [p,\; q,\; r]^T$** (right-hand rule):
     - $p > 0$: Roll right (right wing down).
     - $q > 0$: Pitch up (nose up).
     - $r > 0$: Yaw right (nose right).
   - **Euler angles** (intrinsic Z–Y–X Tait-Bryan: yaw $\psi$, pitch $\theta$, roll $\phi$, used for initialization and telemetry):
     - $\theta > 0$: Nose up. $\phi > 0$: Right wing down. $\psi > 0$: Nose right of $+X_W$.

4. **Wind / Air-Relative Frame $\mathcal{A}$:**
   - Inertial CG velocity expressed in $\mathcal{B}$: $\mathbf{v}_b = [u,\; v,\; w]^T = \mathbf{R}_{WB} \mathbf{v}_W$.
   - Local air-relative velocity of the craft in $\mathcal{B}$:
     $$\mathbf{v}_{\text{rel},b} = \mathbf{v}_b - \mathbf{R}_{WB}\,\mathbf{w}_W(\mathbf{p}_W, t) = [u_a,\; v_a,\; w_a]^T$$
     where $\mathbf{w}_W$ is the ambient wind velocity vector in $\mathcal{W}$ (a headwind blowing from $+X_W$ toward $-X_W$ has $w_{W,X} < 0$, so $u_a = u - w_{W,X} > u$).
   - Total airspeed, angle of attack $\alpha \in (-\pi, \pi]$, and sideslip angle $\beta \in [-\pi/2, \pi/2]$:
     $$V_a = \sqrt{u_a^2 + v_a^2 + w_a^2}$$
     $$\alpha = \operatorname{atan2}(w_a,\, u_a), \qquad \beta = \arcsin\!\left(\operatorname{clamp}\!\left(\frac{v_a}{\max(V_a,\, 10^{-6})},\, -1,\, 1\right)\right)$$
     - **Sign check:** Level horizontal flight with nose pitched up by $\theta > 0$ gives $u_a = V\cos\theta > 0$, $w_a = +V\sin\theta > 0 \implies \alpha = +\theta > 0$. Wind coming from starboard ($w_{W,Y} < 0$) gives $v_a > 0 \implies \beta > 0$.

---

### 1.2 Quaternion Attitude Representation

Orientation of $\mathcal{B}$ relative to $\mathcal{W}$ is stored as a unit quaternion $\mathbf{q} = [q_w,\; q_x,\; q_y,\; q_z]^T \in \mathbb{S}^3$ ($\|\mathbf{q}\| = 1$) representing the active rotation $\mathcal{B} \to \mathcal{W}$:

$$\mathbf{v}_W = \mathbf{R}_{BW}(\mathbf{q})\,\mathbf{v}_b, \qquad \mathbf{v}_b = \mathbf{R}_{WB}(\mathbf{q})\,\mathbf{v}_W = \mathbf{R}_{BW}(\mathbf{q})^T\,\mathbf{v}_W$$

$$\mathbf{R}_{BW}(\mathbf{q}) = \begin{bmatrix}
1 - 2(q_y^2 + q_z^2) & 2(q_x q_y - q_w q_z) & 2(q_x q_z + q_w q_y) \\
2(q_x q_y + q_w q_z) & 1 - 2(q_x^2 + q_z^2) & 2(q_y q_z - q_w q_x) \\
2(q_x q_z - q_w q_y) & 2(q_y q_z + q_w q_x) & 1 - 2(q_x^2 + q_y^2)
\end{bmatrix}$$

**Initialization from Z–Y–X Euler angles $(\psi, \theta, \phi)$:**
Let $c_\psi = \cos(\psi/2), s_\psi = \sin(\psi/2)$, and similarly for $\theta, \phi$:
$$\mathbf{q} = \begin{bmatrix}
c_\psi c_\theta c_\phi + s_\psi s_\theta s_\phi \\
c_\psi c_\theta s_\phi - s_\psi s_\theta c_\phi \\
c_\psi s_\theta c_\phi + s_\psi c_\theta s_\phi \\
s_\psi c_\theta c_\phi - c_\psi s_\theta s_\phi
\end{bmatrix}$$

**Telemetry Extraction to Z–Y–X Euler angles:**
$$\phi = \operatorname{atan2}\!\left(2(q_w q_x + q_y q_z),\; 1 - 2(q_x^2 + q_y^2)\right)$$
$$\theta = \arcsin\!\left(\operatorname{clamp}\!\left(2(q_w q_y - q_z q_x),\; -1,\; 1\right)\right)$$
$$\psi = \operatorname{atan2}\!\left(2(q_w q_z + q_x q_y),\; 1 - 2(q_y^2 + q_z^2)\right)$$

---

### 1.3 Full 6-DOF Rigid-Body Equations of Motion

The continuous rigid-body state vector is $\mathbf{y} \in \mathbb{R}^{13}$:
$$\mathbf{y} = \begin{bmatrix} \mathbf{p}_W \\ \mathbf{v}_W \\ \mathbf{q} \\ \boldsymbol{\omega}_b \end{bmatrix} = \left[X_W, Y_W, Z_W,\; V_X, V_Y, V_Z,\; q_w, q_x, q_y, q_z,\; p, q, r\right]^T$$

Integrating inertial velocity $\mathbf{v}_W$ directly (rather than $\mathbf{v}_b$) eliminates translational Coriolis drift during high-rate tumbling stalls. The equations of motion are:

$$\dot{\mathbf{p}}_W = \mathbf{v}_W$$

$$\dot{\mathbf{v}}_W = \frac{1}{m_{\text{tot}}}\left(\mathbf{R}_{BW}(\mathbf{q})\,\mathbf{F}_{\text{aero},b} + \mathbf{F}_{\text{ramp},W} + \mathbf{F}_{\text{push},W} + \mathbf{F}_{\text{hydro},W}\right) + \mathbf{g}_W$$

*(During the active ramp push phase when $S_{\text{rel}} > 0$, $\mathbf{F}_{\text{push},W}$ is the **net coupled hand force** $F_{\text{hands}}\,\hat{\mathbf{t}}_{\text{deck}}$ transmitted to the craft after accounting for the pushers' own accelerated body mass $N_p m_{\text{pusher}}$ and pusher aerodynamic drag—see Section 2.2.5—so the longitudinal ramp acceleration automatically uses the coupled effective mass $m_{\text{eff}} = m_{\text{tot}} + S_{\text{rel}}\,N_p\,m_{\text{pusher}}$ while preserving exact vertical deck-contact dynamics.)*

$$\dot{\mathbf{q}} = \frac{1}{2}\,\boldsymbol{\Omega}(\boldsymbol{\omega}_b)\,\mathbf{q} = \frac{1}{2}\begin{bmatrix}
0 & -p & -q & -r \\
p & 0 & r & -q \\
q & -r & 0 & p \\
r & q & -p & 0
\end{bmatrix}\begin{bmatrix} q_w \\ q_x \\ q_y \\ q_z \end{bmatrix}$$

$$\dot{\boldsymbol{\omega}}_b = \mathbf{I}_b^{-1}\left(\mathbf{M}_{\text{total},b} - \boldsymbol{\omega}_b \times \left(\mathbf{I}_b\,\boldsymbol{\omega}_b\right)\right)$$

where the total moment about the instantaneous CG expressed in $\mathcal{B}$ is:
$$\mathbf{M}_{\text{total},b} = \mathbf{M}_{\text{aero},b} + \mathbf{M}_{\text{ramp},b} + \mathbf{M}_{\text{push},b} + \mathbf{M}_{\text{hydro},b}$$

*(Note: For reference, the body-frame proper acceleration experienced by the CG—used in load factor and spar relief calculations—is $\mathbf{a}_{\text{proper},b} = \mathbf{R}_{WB}(\dot{\mathbf{v}}_W - \mathbf{g}_W)$, and the normal load factor is $n_z = -a_{\text{proper},z,b} / g$, positive in upward pull-ups.)*

---

### 1.4 Mass Properties & Inertia Tensor Estimation

The craft assembly is composed of $K$ mass components $k \in \{\text{left wing},\, \text{right wing},\, \text{upper wing (biplane)},\, \text{H-tail},\, \text{V-tail},\, \text{tail boom},\, \text{fuselage},\, \text{pilot},\, \text{launch gear (while attached)}\}$, each with mass $m_k$, center of mass $\mathbf{r}_{k,\mathcal{S}}$ in $\mathcal{S}$, orientation $\mathbf{R}_k$ relative to $\mathcal{S}$, and local centroidal inertia tensor $\mathbf{I}_{k,\text{local}}$.

1. **Total Mass & CG:**
   $$m_{\text{tot}} = \sum_{k=1}^{K} m_k, \qquad \mathbf{r}_{\text{CG},\mathcal{S}} = \frac{1}{m_{\text{tot}}} \sum_{k=1}^{K} m_k\,\mathbf{r}_{k,\mathcal{S}}$$

2. **Composite Inertia Tensor via Parallel-Axis (Steiner) Theorem:**
   Let $\mathbf{d}_k = \mathbf{r}_{k,\mathcal{S}} - \mathbf{r}_{\text{CG},\mathcal{S}}$ and $\mathbf{E}_3$ be the $3\times 3$ identity matrix:
   $$\mathbf{I}_b = \sum_{k=1}^{K} \left[\mathbf{R}_k\,\mathbf{I}_{k,\text{local}}\,\mathbf{R}_k^T + m_k\left((\mathbf{d}_k^T \mathbf{d}_k)\mathbf{E}_3 - \mathbf{d}_k\,\mathbf{d}_k^T\right)\right]$$

3. **Closed-Form Component Local Inertia Tensors $\mathbf{I}_{k,\text{local}} = \operatorname{diag}(I_{xx,k}, I_{yy,k}, I_{zz,k})$:**
   - **Wing Half-Panel** (half-span $s = b/2$, mean chord $\bar{c}$, max thickness $t$, mass $m_p$):
     $$I_{xx,p} = \frac{m_p}{12}(s^2 + t^2), \qquad I_{yy,p} = \frac{m_p}{12}(\bar{c}^2 + t^2), \qquad I_{zz,p} = \frac{m_p}{12}(\bar{c}^2 + s^2)$$
     *(For tapered wings with $\lambda = c_{\text{tip}}/c_{\text{root}}$, replace $s^2/12$ in $I_{xx,p}$ with $s^2 \frac{1 + 4\lambda + \lambda^2}{18(1+\lambda)^2}$ and place the panel centroid at $y_p = \pm \frac{s}{3}\frac{1 + 2\lambda}{1 + \lambda}$.)*
   - **Tail Boom** (slender rod of length $L_{\text{boom}}$, radius $r_{\text{boom}}$, aligned along $x_\mathcal{S}$):
     $$I_{xx} = \frac{1}{2} m r_{\text{boom}}^2, \qquad I_{yy} = I_{zz} = \frac{1}{12} m L_{\text{boom}}^2$$
   - **Fuselage / Novelty Body** (rectangular prism $L_f \times W_f \times H_f$ for boxy novelty craft, or solid ellipsoid with factor $1/20$ instead of $1/12$ for streamlined pods):
     $$I_{xx} = \kappa_I m_f (W_f^2 + H_f^2), \qquad I_{yy} = \kappa_I m_f (L_f^2 + H_f^2), \qquad I_{zz} = \kappa_I m_f (L_f^2 + W_f^2)$$
     where $\kappa_I = 1/12$ (box/novelty), $1/20$ (ellipsoid), or $1/6$ (hollow shell).
   - **Pilot** (`pilot.position` $\in \{\text{prone},\, \text{crouched},\, \text{seated},\, \text{standing}\}$, mass $m_p$, height $H_p \approx 1.75\,\text{m}$, effective radius $r_p \approx 0.16\,\text{m}$):
     - `prone` (horizontal harness, long axis along $x_\mathcal{S}$): $I_{xx} = \frac{1}{2}m_p r_p^2$, $I_{yy} = I_{zz} = m_p\!\left(\frac{1}{12}H_p^2 + \frac{1}{4}r_p^2\right)$.
     - `crouched` (tucked / armpit-hang glider stance, semi-horizontal ellipsoid $L \approx 1.15\,\text{m}, W \approx 0.48\,\text{m}, H \approx 0.65\,\text{m}$): $I_{xx} \approx 0.032\,m_p$, $I_{yy} \approx 0.088\,m_p$, $I_{zz} \approx 0.080\,m_p$ ($\text{kg}\cdot\text{m}^2$).
     - `seated` (compact upright ellipsoid $L \approx 0.70\,\text{m}, W \approx 0.45\,\text{m}, H \approx 0.95\,\text{m}$): $I_{xx} \approx 0.055\,m_p$, $I_{yy} \approx 0.070\,m_p$, $I_{zz} \approx 0.035\,m_p$ ($\text{kg}\cdot\text{m}^2$).
     - `standing` (vertical cylinder, long axis along $z_\mathcal{S}$): $I_{zz} = \frac{1}{2}m_p r_p^2$, $I_{xx} = I_{yy} = m_p\!\left(\frac{1}{12}H_p^2 + \frac{1}{4}r_p^2\right)$.

4. **Exact Conservation Law on Mass Detachment (Cart / Dolly Release):**
   When a detachable launch dolly separates at $t = t_{\text{sep}}$, the assembly CG shifts in $\mathcal{S}$ by $\Delta\mathbf{r}_{\text{CG}} = \mathbf{r}_{\text{CG},\text{new}} - \mathbf{r}_{\text{CG},\text{old}}$. To avoid an artificial position or velocity jump of the airframe:
   $$\mathbf{p}_{W,\text{new}} = \mathbf{p}_{W,\text{old}} + \mathbf{R}_{BW}(\mathbf{q})\,\Delta\mathbf{r}_{\text{CG}}$$
   $$\mathbf{v}_{W,\text{new}} = \mathbf{v}_{W,\text{old}} + \mathbf{R}_{BW}(\mathbf{q})\left(\boldsymbol{\omega}_b \times \Delta\mathbf{r}_{\text{CG}}\right)$$
   $$\boldsymbol{\omega}_{b,\text{new}} = \boldsymbol{\omega}_{b,\text{old}}$$
   Then recompute $m_{\text{tot}}$ and $\mathbf{I}_b$ without the dolly component.

---

### 1.5 Consistent 3-DOF Longitudinal Reduction (Rapid Sweeps)

For symmetric craft in zero crosswind ($w_{W,Y} = 0$, no roll/yaw inputs, symmetric wing integrity), constraining $Y_W = V_Y = \phi = \psi = p = r = 0$ yields the exact 6-state longitudinal reduction $\mathbf{y}_{\text{3DOF}} = [X_W,\; Z_W,\; V_X,\; V_Z,\; \theta,\; q]^T$:

$$\dot{X}_W = V_X, \qquad \dot{Z}_W = V_Z$$

$$\dot{V}_X = \frac{1}{m_{\text{tot}}}\left(F_{x,b}\cos\theta + F_{z,b}\sin\theta + F_{\text{ramp},X} + F_{\text{push},X} + F_{\text{hydro},X}\right)$$

$$\dot{V}_Z = \frac{1}{m_{\text{tot}}}\left(-F_{x,b}\sin\theta + F_{z,b}\cos\theta + F_{\text{ramp},Z} + F_{\text{push},Z} + F_{\text{hydro},Z}\right) + g$$

$$\dot{\theta} = q, \qquad \dot{q} = \frac{M_{y,b}}{I_{yy}}$$

where $\mathbf{v}_b$ is computed from $[V_X, V_Z]$ via:
$$u = V_X\cos\theta - V_Z\sin\theta, \qquad w = V_X\sin\theta + V_Z\cos\theta$$

and $\mathbf{F}_{\text{push},W} = [F_{\text{push},X}, 0, F_{\text{push},Z}]^T$ uses the identical coupled-inertia hand-force law from Section 2.2.5 (so along-ramp acceleration divides by $m_{\text{eff}} = m_{\text{tot}} + S_{\text{rel}} N_p m_{\text{pusher}}$). Every aerodynamic, ramp-contact, push-power, ground-effect, and structural equation in Sections 2–6 evaluates identically in 3-DOF by mirroring the right-side strips ($F_x, F_z, M_y$ doubled; $F_y = M_x = M_z = 0$), guaranteeing bit-consistent longitudinal trajectories between 3-DOF parameter sweeps and full 6-DOF runs.

---

## 2. Ramp Run, Biomechanical Push-Power & Ramp-Lip Tip-Off Mechanics

### 2.1 Ramp Geometry

The ramp deck has length $L_{\text{ramp}}$ (standard $20\text{--}35\,\text{m}$, typical $30.0\,\text{m}$ with $\sim 22\,\text{m}$ effective push run), default width $W_{\text{ramp}} = 6.0\,\text{m}$ (range $4.0\text{--}9.1\,\text{m}$), exit lip height $H_{\text{ramp}}$ above water (typical $6.71\,\text{m}$ / $22\,\text{ft}$ to $9.14\,\text{m}$ / $30\,\text{ft}$), and slope angle.

- **UI-to-Physics Slope Sign Mapping:** The UI/config field `slopeDeg` is positive **uphill** toward the exit lip (matching `03-simulator-architecture-and-ux.md`). The NED ramp tangent angle $\gamma_{\text{ramp}}$ (positive **downhill** toward $+Z_W$) is:
  $$\gamma_{\text{ramp}} = -\text{slopeDeg} \cdot \frac{\pi}{180}$$
  *(Flat deck: $\text{slopeDeg} = \gamma_{\text{ramp}} = 0^\circ$.)*

For $X_W \in [-L_{\text{ramp}},\, 0]$ and $|Y_W| \le W_{\text{ramp}}/2$, the deck surface elevation, upward unit normal, and downrange unit tangent in $\mathcal{W}$ are:

$$Z_{\text{deck}}(X_W) = -H_{\text{ramp}} + X_W \tan\gamma_{\text{ramp}}$$

$$\hat{\mathbf{n}}_{\text{deck}} = \begin{bmatrix} \sin\gamma_{\text{ramp}} \\ 0 \\ -\cos\gamma_{\text{ramp}} \end{bmatrix}, \qquad \hat{\mathbf{t}}_{\text{deck}} = \begin{bmatrix} \cos\gamma_{\text{ramp}} \\ 0 \\ \sin\gamma_{\text{ramp}} \end{bmatrix}$$

*(Optional launch-lip kicker: if a ramp lip angle $\gamma_{\text{lip}} \ne \gamma_{\text{ramp}}$ is configured over the final $L_{\text{lip}}$ meters, linearly blend $\tan\gamma(X_W)$ over $[-L_{\text{lip}}, 0]$ and integrate to maintain a $C^1$ deck height profile ending at $Z_{\text{deck}}(0) = -H_{\text{ramp}}$.)*

#### Table 2.0 — Ramp Surface Traction & Friction Multipliers (`ramp.surface`)

| Surface ID | Shoe Traction Multiplier $k_{\text{shoe}}$ | Wheel Rolling Multiplier $k_{\text{roll}}$ | Skid Friction Multiplier $k_{\text{skid}}$ |
| :--- | :---: | :---: | :---: |
| `astro_turf` (default) | $1.00$ | $1.15$ | $1.10$ |
| `smooth_aluminum` | $0.95$ | $0.90$ | $0.85$ |
| `wet_plywood` | $0.82$ | $1.00$ | $0.75$ |

---

### 2.2 Biomechanical Push-Power Model (Coupled Pusher–Craft Dynamics)

Horizontal sprint pushing follows the Morin–Samozino / Hill force–velocity profile coupled with **pusher body inertia**, pusher aerodynamic drag, neuromuscular onset, anaerobic ATP–PCr fatigue, multi-pusher coordination loss, and shoe-deck traction limits.

Canonical `PushCrewConfig` parameters: pusher count $N_p \in \{1, 2, 3, 4, 5\}$ (official rules: up to 4 pushers + 1 pilot), per-pusher mass `pusherMassKg` ($m_{\text{pusher}}$, default $78\,\text{kg}$), coordination skill `crewSkillSync` ($s_{\text{sync}} \in [0, 1]$), fatigue time constant `fatigueTauS` ($\tau_{\text{fatigue}} \in [8.0, 16.0]\,\text{s}$), Hill curvature `hillCurvature` ($a_H \in [0.0, 0.25]$, default $a_H = 0.0$ linear Morin–Samozino), handle offset `handleOffsetM` ($\mathbf{r}_{\text{push},\mathcal{S}}$), and `lipHeaveImpulse` (boolean).

Let $v_{\text{run}} = \max(0,\, \mathbf{v}_W \cdot \hat{\mathbf{t}}_{\text{deck}})$ be craft speed along the ramp deck and $v_{a,\text{run}} = (\mathbf{v}_W - \mathbf{w}_W(\mathbf{p}_W, t)) \cdot \hat{\mathbf{t}}_{\text{deck}}$ be air-relative speed along the deck.

1. **Single-Pusher Horizontal Ground-Reaction Force–Velocity Curve:**
   $$F_{\text{ind}}(v_{\text{run}}) = F_{0,\text{ind}} \cdot \max\!\left(0,\; \frac{1 - v_{\text{run}} / v_{0,\text{ind}}}{1 + a_H\,(v_{\text{run}} / v_{0,\text{ind}})}\right)$$
   - $F_{0,\text{ind}}$: Peak zero-velocity horizontal ground-reaction force per pusher ($\text{N}$).
   - $v_{0,\text{ind}}$: Maximum loaded-grip sprint velocity ($\text{m/s}$, ~5–10% below unloaded sprint peak).
   - $a_H$: Hill curvature constant (`hillCurvature`, default **$0.0$** for linear Morin–Samozino matching empirical sled-pushing benchmarks in `01` §5.1; configurable up to $0.25$).

2. **Multi-Pusher Coordination & Crowding Efficiency $\eta_{\text{coord}}$:**
   $$\eta_{\text{coord}}(N_p, s_{\text{sync}}) = \frac{1 + (N_p - 1)\left[\eta_{\min} + (1 - \eta_{\min})\,s_{\text{sync}}\right]\,e^{-k_{\text{crowd}}(N_p - 1)}}{N_p}$$
   with $\eta_{\min} = 0.72$ and $k_{\text{crowd}} = 0.04$. (Yields $\eta_{\text{coord}} = 1.00$ for $N_p = 1$; $0.915$ for 4 synced athletes; $0.785$ for 4 uncoordinated amateurs.)

3. **Neuromuscular Onset & Anaerobic Fatigue Factor $\Phi_{\text{push}}(t)$:**
   $$\Phi_{\text{push}}(t) = \left(1 - e^{-t / \tau_{\text{onset}}}\right) \cdot \left[f_{\min} + (1 - f_{\min}) \exp\!\left(-\frac{\max(0,\, t - t_{\text{peak}})}{\tau_{\text{fatigue}}}\right)\right]$$
   with $\tau_{\text{onset}} = 0.25\,\text{s}$, $t_{\text{peak}} = 3.0\,\text{s}$, $f_{\min} = 0.60$, and $\tau_{\text{fatigue}} \in [8.0,\, 16.0]\,\text{s}$ (`fatigueTauS`).

4. **Pusher Release / Safety Stop Gate $S_{\text{rel}}$:**
   Pushers release at a configurable point $X_{\text{rel}} \le 0$ (typically $-2.5\,\text{m}$ for cautious crews to $-0.3\,\text{m}$ for aggressive crews) over a release ramp distance $d_{\text{rel}} = 0.8\,\text{m}$. Let $X_{\text{handle}} = \left(\mathbf{p}_W + \mathbf{R}_{BW}\mathbf{r}_{\text{push},b}\right)_X$:
   $$u_{\text{rel}} = \operatorname{clamp}\!\left(\frac{X_{\text{rel}} - X_{\text{handle}}}{d_{\text{rel}}},\, 0,\, 1\right), \qquad S_{\text{rel}} = 3 u_{\text{rel}}^2 - 2 u_{\text{rel}}^3$$
   Pushers also disengage ($S_{\text{rel}} = 0$) once the craft is off the deck ($h_{\text{gear}} > 0.3\,\text{m}$ above deck, unless in `hand_carried` mode) or $X_{\text{handle}} > X_{\text{rel}}$.

5. **Total Ground-Reaction Force, Coupled Pusher Inertia & Net Transmitted Hand Force:**
   First compute the total horizontal ground reaction force generated by the pushers' shoes (capped by surface-adjusted shoe traction):
   $$F_{\text{push,raw}} = N_p \cdot \eta_{\text{coord}}(N_p, s_{\text{sync}}) \cdot \Phi_{\text{push}}(t) \cdot S_{\text{rel}} \cdot F_{\text{ind}}(v_{\text{run}})$$
   $$F_{\text{push,GRF}} = \min\!\left(F_{\text{push,raw}},\; N_p\,(k_{\text{shoe}}\,\mu_{\text{shoe}})\,m_{\text{pusher}}\,g\cos\gamma_{\text{ramp}}\right)$$
   Because the pushers must accelerate **both** the craft ($m_{\text{tot}}$) and their own bodies ($m_{p,\text{act}} = S_{\text{rel}}\,N_p\,m_{\text{pusher}}$) while overcoming their own aerodynamic drag ($F_{\text{aero,push}} = S_{\text{rel}}\,\frac{1}{2}\rho\,v_{a,\text{run}}|v_{a,\text{run}}|\,N_p \cdot 0.48\,\text{m}^2$), solve the coupled two-body along-ramp force balance:
   $$F_{\text{non-push},t} = \left(\mathbf{R}_{BW}\mathbf{F}_{\text{aero},b} + \mathbf{F}_{\text{ramp},W} + m_{\text{tot}}\,\mathbf{g}_W\right) \cdot \hat{\mathbf{t}}_{\text{deck}}$$
   $$a_{\text{run}} = \frac{F_{\text{push,GRF}} - F_{\text{aero,push}} + m_{p,\text{act}}\,g\sin\gamma_{\text{ramp}} + F_{\text{non-push},t}}{m_{\text{tot}} + m_{p,\text{act}}}$$
   $$F_{\text{hands}} = \max\!\left(0,\; F_{\text{push,GRF}} - F_{\text{aero,push}} + m_{p,\text{act}}\,(g\sin\gamma_{\text{ramp}} - a_{\text{run}})\right)$$
   *(Algebraically identical to dividing total longitudinal force by $m_{\text{eff}} = m_{\text{tot}} + S_{\text{rel}} N_p m_{\text{pusher}}$ while keeping $\mathbf{F}_{\text{ramp},W}$ normal suspension forces strictly decoupled from pusher body weight!)*

6. **Optional Lip-Heave Impulse (`lipHeaveImpulse`), Force Vector & Pitching Moment:**
   If `lipHeaveImpulse = true` and the craft handle passes through the final heave window $X_{\text{rel}} - 0.60\,\text{m} \le X_{\text{handle}} \le X_{\text{rel}}$ (while on deck or `hand_carried`):
   $$s_h = \frac{X_{\text{handle}} - (X_{\text{rel}} - 0.60)}{0.60}, \qquad S_{\text{heave}} = \sin(\pi\,s_h)$$
   $$\mathbf{F}_{\text{heave},W} = N_p\,\eta_{\text{coord}}(N_p, s_{\text{sync}})\,S_{\text{heave}}\,\begin{bmatrix} 120 \\ 0 \\ -160 \end{bmatrix} \quad [\text{N}]$$
   *(Delivers a realistic $\sim 0.15\text{--}0.35\,\text{m/s}$ upward/forward final toss impulse at release.)* Otherwise $\mathbf{F}_{\text{heave},W} = \mathbf{0}$.
   $$\mathbf{F}_{\text{push},W} = F_{\text{hands}}\,\hat{\mathbf{t}}_{\text{deck}} + \mathbf{F}_{\text{heave},W}, \qquad \mathbf{M}_{\text{push},b} = \mathbf{r}_{\text{push},b} \times \left(\mathbf{R}_{WB}\,\mathbf{F}_{\text{push},W}\right)$$
   *(Applying push force above CG ($z_{\text{push},b} < 0$) creates a nose-down pitching torque on the ramp; applying below CG ($z_{\text{push},b} > 0$) creates a helpful slight nose-up torque at release.)*

#### Table 2.1 — Pusher Crew Archetype Reference Parameters ($m_{\text{pusher}} = 78\,\text{kg}$, $a_H = 0.0$)

| Crew Archetype | $F_{0,\text{ind}}$ (N) | $v_{0,\text{ind}}$ (m/s) | `crewSkillSync` ($s_{\text{sync}}$) | `fatigueTauS` ($\tau_{\text{fatigue}}$, s) | $\mu_{\text{shoe}}$ | Typical 4-Pusher Coupled Lip Speed ($115\text{--}180\,\text{kg}$, $22\,\text{m}$) |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: |
| Casual / Office Amateurs | 450 | 6.5 | 0.35 | 8.0 | 0.85 | 4.8 – 5.8 m/s |
| Recreational Fit Crew | 580 | 7.6 | 0.60 | 10.5 | 0.95 | 6.4 – 7.2 m/s |
| Varsity Athletes | 700 | 8.6 | 0.80 | 13.0 | 1.05 | 7.5 – 8.4 m/s |
| Olympic / Bobsled Pushers | 900 | 9.8 | 0.95 | 16.0 | 1.15 | 8.6 – 9.5 m/s |

---

### 2.3 Multi-Point Ramp Contact, Friction & Ramp-Lip "Tip-Off" Mechanics

Ramp-lip nose-dives ("tip-off") occur when front wheels/skids roll off $X_W = 0$ while rear wheels remain supported on the deck. Gravity pulls the overhanging CG downward while the rear wheel normal reaction pushes upward aft of the CG, imparting a severe nose-down angular impulse $\Delta q < 0$ over the crossover interval $\Delta t \approx L_{\text{wb}}/V_{\text{lip}}$.

To capture this with $C^1$ continuity and zero step-edge discontinuities, represent the landing gear (cart wheels or skids) by $K$ contact nodes ($K \ge 4$: front-left, front-right, rear-left, rear-right, each with wheel/skid-corner radius $R_w$ = `wheelRadiusM`, lateral spacing `trackWidthM`, and position $\mathbf{r}_{c,k,b}$ in $\mathcal{B}$).

For each contact node $k$:
$$\mathbf{p}_{c,k} = \mathbf{p}_W + \mathbf{R}_{BW}\,\mathbf{r}_{c,k,b} = [X_k, Y_k, Z_k]^T, \qquad \mathbf{v}_{c,k} = \mathbf{v}_W + \mathbf{R}_{BW}(\boldsymbol{\omega}_b \times \mathbf{r}_{c,k,b})$$

1. **Exact $C^1$ Wheel-Over-Lip Contact Geometry (Flat & Sloped Decks):**
   Define the deck-normal transition boundary $X_{\text{trans}} = R_w \sin\gamma_{\text{ramp}} = -R_w \sin(\text{slopeDeg})$ (the exact wheel-hub $X_W$ coordinate at which the wheel's perpendicular contact patch reaches the lip edge $X_W = 0$).
   If $|Y_k| > W_{\text{ramp}}/2$ or $X_k < -L_{\text{ramp}} - R_w$ or $X_k \ge R_w$, node $k$ has zero deck contact ($\delta_k = 0$). Otherwise:
   - **Region A — On Deck ($X_k \le X_{\text{trans}}$):**
     $$\delta_k = \left[(Z_k - Z_{\text{deck}}(X_k))\cos\gamma_{\text{ramp}}\right] + R_w, \qquad \hat{\mathbf{n}}_k = \hat{\mathbf{n}}_{\text{deck}}$$
   - **Region B — Rolling Over Ramp Lip ($X_{\text{trans}} < X_k < R_w$):**
     The wheel rim contacts the lip edge at $(0,\, Y_k,\, -H_{\text{ramp}})$. Let $\Delta X = X_k$ and $\Delta Z = Z_k - (-H_{\text{ramp}}) = Z_k + H_{\text{ramp}}$:
     $$d_{\text{lip}} = \sqrt{\Delta X^2 + \Delta Z^2}$$
     If $d_{\text{lip}} < R_w$ and $\Delta Z < 0$ (wheel hub above lip elevation):
     $$\delta_k = R_w - d_{\text{lip}}, \qquad \hat{\mathbf{n}}_k = \frac{1}{\max(d_{\text{lip}}, 10^{-6})}\begin{bmatrix} \Delta X \\ 0 \\ \Delta Z \end{bmatrix}$$
     *(At $X_k = X_{\text{trans}}$ on a deck of any slope $\gamma_{\text{ramp}}$, a tangent wheel center satisfies $[\Delta X, 0, \Delta Z]^T = R_w[\sin\gamma_{\text{ramp}}, 0, -\cos\gamma_{\text{ramp}}]^T = R_w\hat{\mathbf{n}}_{\text{deck}}$, ensuring exact $C^1$ continuity of both $\delta_k$ and $\hat{\mathbf{n}}_k$ across the Region A $\to$ B transition!)*

2. **Unilateral Nonlinear Normal Force (Hunt–Crossley / Kelvin–Voigt):**
   If $\delta_k > 0$, let the inward compression speed be $\dot{\delta}_k = -\mathbf{v}_{c,k} \cdot \hat{\mathbf{n}}_k$:
   $$N_k = \max\!\left(0,\; k_c\,\delta_k + c_c\,\dot{\delta}_k\,\min\!\left(1,\, \frac{\delta_k}{\delta_{\text{ref}}}\right)\right)$$
   - Recommended contact stiffness (scaled to total mass for ~1.5 cm static deflection across $K$ nodes):
     $$k_c = \frac{m_{\text{tot}}\,g}{0.015 \cdot K}, \qquad c_c = 2\,\zeta_c \sqrt{k_c \cdot \frac{m_{\text{tot}}}{K}}, \qquad \zeta_c = 0.80, \qquad \delta_{\text{ref}} = 0.005\,\text{m}$$

3. **Rolling Resistance, Sliding Friction & Lateral Tire Guidance:**
   Decompose contact velocity into tangent-plane velocity $\mathbf{v}_{t,k} = \mathbf{v}_{c,k} - (\mathbf{v}_{c,k}\cdot\hat{\mathbf{n}}_k)\hat{\mathbf{n}}_k$. Project onto body heading projected on the deck ($\hat{\mathbf{u}}_{\text{roll}}$) and lateral axle direction ($\hat{\mathbf{u}}_{\text{lat}} = \hat{\mathbf{n}}_k \times \hat{\mathbf{u}}_{\text{roll}}$):
   - Longitudinal speed $v_{\text{long}} = \mathbf{v}_{t,k} \cdot \hat{\mathbf{u}}_{\text{roll}}$, lateral speed $v_{\text{lat}} = \mathbf{v}_{t,k} \cdot \hat{\mathbf{u}}_{\text{lat}}$.
   - **Wheels / Cart (`wheeled_cart`, `detachable_dolly`):**
     $$F_{\text{long},k} = -(k_{\text{roll}}\,\mu_r)\,N_k\,\tanh\!\left(\frac{v_{\text{long}}}{v_\epsilon}\right), \qquad F_{\text{lat},k} = -(k_{\text{shoe}}\,\mu_{\text{lat}})\,N_k\,\tanh\!\left(\frac{v_{\text{lat}}}{v_{\epsilon,\text{lat}}}\right)$$
     with $v_\epsilon = 0.05\,\text{m/s}$, $v_{\epsilon,\text{lat}} = 0.15\,\text{m/s}$, $\mu_{\text{lat}} = 0.80$ (rubber tires), surface factors from Table 2.0, and base rolling friction $\mu_r$:
     - Pneumatic bicycle wheels: $\mu_r = 0.012$
     - Rubber caster/dolly wheels: $\mu_r = 0.025$
     - Hard plastic shopping-cart wheels: $\mu_r = 0.040$
   - **Skids / Sled (`skids`):** Isotropic regularized Coulomb friction with surface-adjusted kinetic coefficient $k_{\text{skid}}\mu_k$ (HDPE/waxed skids: $\mu_k = 0.14$; bare plywood on textured deck: $\mu_k = 0.32$):
     $$\mathbf{F}_{\text{fric},k} = -(k_{\text{skid}}\,\mu_k)\,N_k\,\tanh\!\left(\frac{\|\mathbf{v}_{t,k}\|}{v_\epsilon}\right)\frac{\mathbf{v}_{t,k}}{\max(\|\mathbf{v}_{t,k}\|, 10^{-6})}$$

4. **Total Ramp Force & Torque:**
   $$\mathbf{F}_{c,k,W} = N_k\,\hat{\mathbf{n}}_k + \mathbf{F}_{\text{fric},k,W}$$
   $$\mathbf{F}_{\text{ramp},W} = \sum_{k=1}^{K} \mathbf{F}_{c,k,W}, \qquad \mathbf{M}_{\text{ramp},b} = \sum_{k=1}^{K} \mathbf{r}_{c,k,b} \times \left(\mathbf{R}_{WB}\,\mathbf{F}_{c,k,W}\right)$$

5. **Canonical Launch Gear Modes (`launchGear.type`) & Dolly Separation:**
   - **`wheeled_cart`:** Permanently attached wheeled launch gear; remains on craft throughout flight, adding $m_{\text{gear}}$ and parasitic drag $C_{D,\text{gear}} S_{\text{gear}}$ and exhibiting full ramp-lip tip-off dynamics.
   - **`skids`:** Permanently attached fixed skids/runners; high sliding friction on deck, full tip-off dynamics, remains attached in flight.
   - **`detachable_dolly`:** Wheeled launch dolly that separates cleanly when either (a) front axle hits the deck stop block $X_{\text{front}} \ge X_{\text{stop}}$ (default $-0.5\,\text{m}$), (b) manual release is triggered, or (c) aerodynamic lift exceeds craft-only weight ($-F_{\text{aero},Z_W} > m_{\text{craft+pilot}}\,g$ with $v_{\text{run}} > 4\,\text{m/s}$). Apply Section 1.4 conservation law upon separation. Optional failure mode (`cartSnagFactor` $\in [0, 1]$) applies a brief retarding impulse $J_{\text{snag}} = -\text{cartSnagFactor} \cdot 0.15\,m_{\text{tot}} V_{\text{lip}}$ at the lower gear attachment point $\mathbf{r}_{\text{gear},b}$ to reproduce real-world cart-snag pitch-downs.
   - **`hand_carried`:** Pushers carry and support the ultralight craft above the deck ($Z_W = -H_{\text{ramp}} - h_{\text{carry}} + X_W\tan\gamma_{\text{ramp}}$, $\theta = \theta_{\text{launch}}$) with zero rolling resistance and zero wheel tip-off until $X_{\text{CG}} \ge X_{\text{rel}}$, at which point the craft enters free flight cleanly.

---

## 3. Low-Reynolds-Number Full-Envelope Aerodynamics

Red Bull Flugtag crafts operate at $V_a \approx 6\text{--}18\,\text{m/s}$ and chords $c \approx 0.4\text{--}2.0\,\text{m}$, spanning $Re \in [1.5 \times 10^5,\, 1.5 \times 10^6]$ where laminar separation bubbles, Reynolds-sensitive $C_{L,\max}$, and deep post-stall tumbling dominate flight behavior.

### 3.1 Local Reynolds Number

For aerodynamic strip $i$ of chord $c_i$ and in-plane airspeed $V_{\perp,i}$:
$$Re_i = \operatorname{clamp}\!\left(\frac{\rho\,V_{\perp,i}\,c_i}{\mu(T)},\; 10^3,\; 5 \times 10^6\right)$$
where dynamic viscosity $\mu(T)$ follows Sutherland's law ($T$ in Kelvin):
$$\mu(T) = 1.716 \times 10^{-5} \left(\frac{T}{273.15}\right)^{3/2} \frac{273.15 + 110.4}{T + 110.4} \quad [\text{Pa}\cdot\text{s}]$$

---

### 3.2 Airfoil Polar Library & Reynolds-Number Scaling

Each of the 8 canonical `AirfoilId` profiles in Table 3.1 is defined at reference Reynolds number $Re_{\text{ref}} = 5.0 \times 10^5$. Let $r_{Re} = \operatorname{clamp}(Re / Re_{\text{ref}},\, 0.10,\, 5.0)$.

1. **Reynolds-Dependent 2D Section Parameters:**
   - Zero-lift profile drag (including low-$Re$ laminar separation bubble drag penalty $\Delta C_{D,\text{lsb}}$):
     $$C_{D0}(Re) = C_{D0,\text{ref}}\,r_{Re}^{-\kappa_D} + \frac{C_{D,\text{lsb}}}{1 + \exp\!\left(\frac{\log_{10}(Re / Re_{\text{crit}})}{0.12}\right)}$$
   - 2D positive and negative stall angles and peak section lift coefficients:
     $$\alpha_{s,2D}^+(Re) = \operatorname{clamp}\!\left(\alpha_{s,\text{ref}}^+ + \Delta\alpha_{Re}\ln r_{Re},\; 5^\circ,\; 26^\circ\right)$$
     $$\alpha_{s,2D}^-(Re) = \operatorname{clamp}\!\left(\alpha_{s,\text{ref}}^- - 0.7\,\Delta\alpha_{Re}\ln r_{Re},\; -22^\circ,\; -4^\circ\right)$$
     $$C_{L,\max,2D}^+(Re) = \operatorname{clamp}\!\left(C_{L,\max,\text{ref}}^+\,(1 + \kappa_L \ln r_{Re}),\; 0.55,\; 2.40\right)$$
     $$C_{L,\max,2D}^-(Re) = \operatorname{clamp}\!\left(C_{L,\max,\text{ref}}^-\,(1 + 0.7\,\kappa_L \ln r_{Re}),\; -1.80,\; -0.40\right)$$

#### Table 3.1 — Low-Reynolds Airfoil Polar Library (8 Canonical `AirfoilId` Profiles, $Re_{\text{ref}} = 5.0 \times 10^5$)

| Canonical `AirfoilId` | Description | $a_0$ ($\text{rad}^{-1}$) | $\alpha_{L0}$ ($^\circ$) | $\alpha_{s,\text{ref}}^+$ ($^\circ$) | $\alpha_{s,\text{ref}}^-$ ($^\circ$) | $C_{L,\max,\text{ref}}^+$ | $C_{L,\max,\text{ref}}^-$ | $C_{D0,\text{ref}}$ | $C_{m0}$ | $k_s$ ($\text{rad}^{-1}$) | $\kappa_D$ | $\kappa_L$ | $\Delta\alpha_{Re}$ ($^\circ$) | $Re_{\text{crit}}$ | $C_{D,\text{lsb}}$ |
| :--- | :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| `clark_y` | Clark Y (11.7%) | 6.05 | $-3.5$ | $14.5$ | $-11.0$ | $1.52$ | $-0.95$ | $0.0105$ | $-0.075$ | 28 | 0.20 | 0.07 | 1.1 | $1.0\times 10^5$ | $0.012$ |
| `eppler_423` | Eppler 423 (12.5%) | 6.15 | $-9.5$ | $13.5$ | $-6.0$ | $2.05$ | $-0.65$ | $0.0155$ | $-0.235$ | 32 | 0.22 | 0.09 | 1.3 | $1.4\times 10^5$ | $0.025$ |
| `selig_s1223` | Selig S1223 (12.1%) | 6.20 | $-10.8$ | $14.0$ | $-5.5$ | $2.20$ | $-0.60$ | $0.0185$ | $-0.285$ | 35 | 0.24 | 0.10 | 1.4 | $1.6\times 10^5$ | $0.032$ |
| `naca_4412` | NACA 4412 (12.0%) | 6.08 | $-4.0$ | $15.0$ | $-10.5$ | $1.58$ | $-0.90$ | $0.0110$ | $-0.098$ | 24 | 0.20 | 0.07 | 1.1 | $1.0\times 10^5$ | $0.012$ |
| `naca_0012` | NACA 0012 (Tail Default) | 6.05 | $0.0$ | $13.5$ | $-13.5$ | $1.28$ | $-1.28$ | $0.0090$ | $0.000$ | 28 | 0.20 | 0.08 | 1.2 | $1.1\times 10^5$ | $0.014$ |
| `reflex_flying_wing` | Reflexed Tailless (MH-60 / PW-51 class) | 6.05 | $-1.8$ | $15.0$ | $-11.5$ | $1.60$ | $-0.95$ | $0.0110$ | $+0.028$ | 26 | 0.20 | 0.07 | 1.1 | $1.0\times 10^5$ | $0.012$ |
| `rogallo_flex` | Rogallo Single-Surface Sail | 4.60 | $-2.0$ | $20.0$ | $-12.0$ | $1.35$ | $-0.70$ | $0.0450$ | $+0.020$ | 16 | 0.10 | 0.04 | 0.6 | $0.5\times 10^5$ | $0.005$ |
| `flat_plate` | Flat Plate / Novelty Slab | 5.40 | $0.0$ | $9.5$ | $-9.5$ | $0.85$ | $-0.85$ | $0.0400$ | $0.000$ | 30 | 0.05 | 0.02 | 0.3 | $0.2\times 10^5$ | $0.000$ |

*(Note: $k_s$ controls stall sharpness; lower $k_s$ produces a docile, gradual stall as seen on `naca_4412` and `rogallo_flex`, while higher $k_s$ produces a crisp leading-edge stall break as on `selig_s1223` and `flat_plate`. Convert $\alpha_{L0}, \alpha_{s,\text{ref}}^\pm, \Delta\alpha_{Re}$ to radians in code.)*

---

### 3.3 3D Finite-Wing, Multi-Wing (Biplane) & Winglet Corrections

For each lifting surface (main wing, upper/lower biplane wing, horizontal tail, vertical tail) of planform area $S$, span $b$, geometric aspect ratio $AR_{\text{geom}} = b^2/S$, taper ratio $\lambda = c_{\text{tip}}/c_{\text{root}}$, quarter-chord sweep $\Lambda$, and optional wingtip winglet height $h_{\text{wl}} =$ `wingletHeightM`:

1. **Multi-Wing / Biplane Prandtl–Munk Factor & Winglet Effective-Span Boost:**
   - For a monoplane (or tail): $\kappa_{\text{bi}} = 1.0$, $AR_{\text{plain}} = AR_{\text{geom}}$.
   - For a biplane with wing spans $b_1 \ge b_2$ ($\mu_{\text{bi}} = b_2 / b_1 \le 1$), vertical gap $G$, average span $b_{\text{avg}} = \frac{1}{2}(b_1 + b_2)$, and combined area $S_{\text{tot}} = S_1 + S_2$:
     $$\sigma_{\text{bi}} = \frac{1 - 0.66\,(G / b_{\text{avg}})}{1.05 + 3.70\,(G / b_{\text{avg}})}, \qquad \kappa_{\text{bi}} = \frac{1 - \sigma_{\text{bi}}^2}{\mu_{\text{bi}}^2 - 2\,\sigma_{\text{bi}}\,\mu_{\text{bi}} + 1}$$
     $$AR_{\text{plain}} = \frac{b_1^2}{S_{\text{tot}}\,\kappa_{\text{bi}}}$$
     *(Sanity check: equal-span biplane with $G/b = 0.20$ has $\sigma_{\text{bi}} = 0.485$, $\kappa_{\text{bi}} = (1+\sigma_{\text{bi}})/2 = 0.742$, giving 25.8% lower induced drag than a monoplane of the same span $b$ and total area $S_{\text{tot}}$.)*
   - **Winglet Effective Aspect-Ratio Boost (Whitcomb / Hoerner endplate model):**
     If `wingletHeightM` $h_{\text{wl}} > 0$ on a main wing, endplate tip-vortex suppression increases effective aspect ratio by $+10\text{--}18\%$ (for typical $h_{\text{wl}}/b \in [0.05, 0.10]$):
     $$k_{\text{wl}} = 1 + \min\!\left(0.20,\; 1.9\,\frac{h_{\text{wl}}}{b}\right), \qquad AR_{\text{base}} = AR_{\text{plain}}\cdot k_{\text{wl}}$$
     *(In 6-DOF, also model left and right winglet panels as vertical-fin strips at $y = \pm b/2$ with area $S_{\text{wl}} \approx h_{\text{wl}} \cdot 0.8\,c_{\text{tip}}$ to provide realistic directional yaw stability $C_{n\beta}$ and twist-grip rudder control on tailless flying wings.)*
   - For a **tandem wing**, model the rear wing with the same downwash interference formulation as the horizontal tail (Section 3.5.3) using its actual separation $l_{\text{tandem}}$ and vertical stagger $h_{\text{tandem}}$.

2. **Effective Aspect Ratio with Ground Effect:**
   $$AR_{\text{eff}} = \frac{AR_{\text{base}}}{\phi_{\text{GE}}(\bar{h})}$$
   where $\phi_{\text{GE}}(\bar{h}) \in (0, 1]$ is the ground-effect factor from Section 4 (equals $1.0$ in free air).

3. **Oswald Span Efficiency $e(AR, \lambda, \Lambda)$ (Nita–Scholz Correlation):**
   $$f(\lambda) = 0.0524\,\lambda^4 - 0.1500\,\lambda^3 + 0.1659\,\lambda^2 - 0.0706\,\lambda + 0.0119$$
   $$e_{\text{theo}} = \frac{1}{1 + f(\lambda)\,AR_{\text{plain}}}$$
   $$e_{\max} = \begin{cases} 0.95 & \text{if } h_{\text{wl}} > 0 \\ 0.92 & \text{if } h_{\text{wl}} = 0 \end{cases}, \qquad e = \operatorname{clamp}\!\left(\frac{k_{\text{wl}}^{0.35}}{\dfrac{1}{0.94\,e_{\text{theo}}\cos\Lambda} + 0.38\,\pi\,AR_{\text{plain}}\,C_{D0,\text{ref}}},\; 0.50,\; e_{\max}\right)$$

4. **3D Finite-Wing Lift-Curve Slope (Helmbold / Lowry–Polhamus, valid down to $AR = 1$):**
   $$a_{3D} = \frac{a_0\cos\Lambda}{\sqrt{1 + \left(\dfrac{a_0\cos\Lambda}{\pi\,AR_{\text{eff}}}\right)^2} + \dfrac{a_0\cos\Lambda}{\pi\,AR_{\text{eff}}}}$$

5. **3D Finite-Wing Peak Lift & Induced-AoA Stall-Angle Delay:**
   Because finite-wing downwash reduces the effective section AoA by $\alpha_i = C_L / (\pi AR_{\text{eff}} e)$, a finite wing stalls at a higher geometric AoA $\alpha_{s,3D}$ than the 2D airfoil section $\alpha_{s,2D}$:
   $$C_{L,\max,3D}^\pm = 0.92\,C_{L,\max,2D}^\pm(Re)\,\sqrt{\cos\Lambda}$$
   $$\alpha_{s,3D}^+ = \alpha_{s,2D}^+(Re) + \frac{C_{L,\max,3D}^+}{\pi\,AR_{\text{eff}}\,e}, \qquad \alpha_{s,3D}^- = \alpha_{s,2D}^-(Re) + \frac{C_{L,\max,3D}^-}{\pi\,AR_{\text{eff}}\,e}$$
   *(Note: $C_{L,\max,3D}^- < 0$, so $\alpha_{s,3D}^-$ shifts more negative, properly delaying negative stall on finite wings as well.)*

---

### 3.4 Full $-180^\circ$ to $+180^\circ$ AoA Aerodynamic Blending (3D-Anchored Singularity-Free Viterna)

To guarantee physically accurate stalls, backflips, vertical plunges, and backward tumbles with **zero discontinuities, zero non-physical upward lift spikes at stall, and zero NaNs** across $\alpha \in (-\pi, \pi]$, blend the attached 3D polar with a 3D-anchored regularized Viterna–Corrigan deep-stall model.

1. **Attached-Flow Blending Weight $w_{\text{att}}(\alpha) \in [0, 1]$:**
   Using logistic sigmoid $\sigma(x) = (1 + e^{-x})^{-1}$ evaluated at the **3D stall angles** $\alpha_{s,3D}^\pm$:
   $$w_{\text{att}}(\alpha) = \sigma\!\left(k_s\,(\alpha_{s,3D}^+ - \alpha)\right) \cdot \sigma\!\left(k_s\,(\alpha - \alpha_{s,3D}^-)\right)$$
   - Inside $(\alpha_{s,3D}^-, \alpha_{s,3D}^+)$: $w_{\text{att}} \approx 1$.
   - At stall boundaries $\alpha = \alpha_{s,3D}^\pm$: $w_{\text{att}} \approx 0.5$.
   - In deep stall or backward flight: $w_{\text{att}} \to 0$.

2. **Attached-Regime 3D Coefficients:**
   Let $\Delta\alpha_{\text{eff}} = \alpha - \alpha_{L0,\text{eff}}$ (where $\alpha_{L0,\text{eff}} = \alpha_{L0} - \tau_{f,\text{eff}}\,\delta_{\text{ctrl}}$ includes static trim and control deflection, Section 5.2).
   - Smoothly clamped attached lift (bounded by 3D peak lift $C_{L,\max,3D}^\pm$):
     $$C_{L,\text{lin}}(\alpha) = a_{3D}\,\Delta\alpha_{\text{eff}}, \qquad C_{L,\text{att}}(\alpha) = \operatorname{clamp}\!\left(C_{L,\text{lin}}(\alpha),\; C_{L,\max,3D}^-,\; C_{L,\max,3D}^+\right)$$
   - Attached drag (profile + viscous polar curvature + 3D induced drag):
     $$C_{D,\text{att}}(\alpha) = C_{D0}(Re) + 0.008\,(C_{L,\text{att}}(\alpha) - C_{L,\text{opt}})^2 + \frac{C_{L,\text{att}}(\alpha)^2}{\pi\,AR_{\text{eff}}\,e} + \Delta C_{D,\delta}$$
     where $C_{L,\text{opt}} = 0.25\,C_{L,\max,\text{ref}}^+$ is the drag-bucket center for cambered foils ($0$ for symmetric).

3. **Singularity-Free 3D-Anchored Regularized Viterna Deep-Stall Coefficients ($\forall \alpha \in [-\pi, \pi]$):**
   Maximum normal drag at $\alpha = \pm 90^\circ$ for finite aspect ratio $AR_{\text{base}}$ (Viterna–Corrigan / Hoerner):
   $$C_{D,90} = 1.11 + 0.018\,\min(AR_{\text{base}},\, 45)$$
   Select the **signed** stall angle $\alpha_{s,\text{signed}} = \alpha_{s,3D}^+$ if $\alpha \ge 0$ else $\alpha_{s,3D}^-$, its magnitude $\alpha_s = |\alpha_{s,\text{signed}}|$, and the 3D-anchored post-stall lift ceiling (factor $0.88$ enforces a realistic monotonic downward stall break without any upward jump):
   $$C_{L,s} = 0.88\,\min\!\left(\left|C_{L,\max,3D}^{\operatorname{sgn}(\alpha)}\right|,\; \left|C_{L,\text{att}}(\alpha_{s,\text{signed}})\right|\right)$$
   Evaluate stall drag at the **signed** stall angle $\alpha_{s,\text{signed}}$ (preserving camber asymmetry at negative stall!), with regularization constant $\epsilon_V = 0.15$:
   $$A_1 = \frac{C_{D,90}}{2}, \qquad A_2^{\text{reg}} = \max\!\left(0,\; \left(C_{L,s} - A_1\sin(2\alpha_s)\right)\,\frac{\sin^2\alpha_s + \epsilon_V^2}{\cos^2\alpha_s \sin\alpha_s}\right)$$
   $$B_1 = C_{D,90} - C_{D0}(Re) - 0.02, \qquad B_2^{\text{reg}} = \operatorname{clamp}\!\left(\frac{C_{D,\text{att}}(\alpha_{s,\text{signed}}) - C_{D0}(Re) - 0.02(1 - \cos\alpha_s) - B_1\sin^2\alpha_s}{\sin^2\alpha_s\cos\alpha_s},\; -0.5,\; 1.0\right)$$
   Then across the entire circle $(-\pi, \pi]$:
   $$C_{L,\text{deep}}(\alpha) = A_1\,\sin(2\alpha) + A_2^{\text{reg}}\,\frac{\cos\alpha\,|\cos\alpha|\,\sin\alpha}{\sin^2\alpha + \epsilon_V^2}$$
   $$C_{D,\text{deep}}(\alpha) = C_{D0}(Re) + 0.04\,\frac{1 - \cos\alpha}{2} + B_1\,\sin^2\alpha + B_2^{\text{reg}}\,\sin^2\alpha\,|\cos\alpha|$$
   *(Guarantees: denominator $\sin^2\alpha + \epsilon_V^2 \ge 0.0225 > 0$ everywhere; monotonic post-stall $C_L$ drop on all 8 airfoils across all $AR$; $\cos\alpha|\cos\alpha|\sin\alpha$ matches the sign of $\sin(2\alpha)$ in all four quadrants; $C_{D,\text{deep}}(\alpha_{s,\text{signed}}) = C_{D,\text{att}}(\alpha_{s,\text{signed}})$, $C_{D,\text{deep}}(\pm\pi/2) = C_{D,90}$, and backward flight $\alpha = \pm\pi$ yields blunt-trailing-edge drag $C_{D0} + 0.04$.)*

4. **Final Blended Lift, Drag & Quarter-Chord Pitching Moment:**
   $$C_L(\alpha, Re) = w_{\text{att}}\,C_{L,\text{att}}(\alpha) + (1 - w_{\text{att}})\,C_{L,\text{deep}}(\alpha)$$
   $$C_D(\alpha, Re) = w_{\text{att}}\,C_{D,\text{att}}(\alpha) + (1 - w_{\text{att}})\,C_{D,\text{deep}}(\alpha)$$
   For pitching moment about the local quarter-chord ($0.25c$), the center of pressure shifts smoothly from $0.25c$ (attached) to $0.50c$ ($\pm 90^\circ$ flat plate) to $0.75c$ ($\pm 180^\circ$ backward flight):
   $$x_{\text{cp}}(\alpha) = 0.25 + 0.25\,(1 - w_{\text{att}})\,(1 - \cos\alpha)$$
   $$C_N(\alpha) = C_L\cos\alpha + C_D\sin\alpha$$
   $$C_{m,c/4}(\alpha) = w_{\text{att}}\,\left(C_{m0} + \Delta C_{m0,\delta}\right) - \left(x_{\text{cp}}(\alpha) - 0.25\right) C_N(\alpha)$$

---

### 3.5 Multi-Strip Panel Discretization (Natural 6-DOF Damping & Asymmetric Stall)

Rather than relying on linearized stability derivatives ($C_{lp}, C_{mq}, C_{nr}$), discretize every lifting surface into spanwise strips so roll/pitch/yaw damping, dihedral roll stability ($C_{l\beta}$), weathercock yaw stability ($C_{n\beta}$), spin autorotation, swept-wing washout pitch stability, and asymmetric wing-tip stall emerge directly from local strip kinematics.

#### Recommended Panel Count
- **Main wing:** $N_w = 10$ strips (5 left, 5 right; 6–8 per side for high-$AR$ wings).
- **Biplane second wing (if present):** $N_{w2} = 8$ strips (4 left, 4 right).
- **Wingtip winglets (if $h_{\text{wl}} > 0$):** 2 vertical strips (left tip, right tip).
- **Tail (`tail.type` $\in \{\text{none}, \text{conventional}, \text{t\_tail}, \text{v\_tail}, \text{cruciform}\}$):**
  - `conventional`, `t_tail`, `cruciform`: $N_{ht} = 2$ horizontal strips + $N_{vt} = 2$ vertical strips.
  - `v_tail`: $N_{vt\text{-}v} = 2$ canted ruddervator strips (left & right at dihedral $\Gamma_v \in [25^\circ, 45^\circ]$, default $35^\circ$, each of area $S_{\text{v-panel}} = \frac{1}{2}(S_{ht} + S_{vt})$).
  - `none`: 0 tail strips (tailless flying wing / Rogallo).
- **Fuselage & pilot:** 2 lumped bluff-body elements (Section 3.6).

#### 3.5.1 Local Strip Coordinates & Orthonormal Basis
For strip $i$ on a wing half (side index $s_i = +1$ for starboard $y_i > 0$, $s_i = -1$ for port $y_i < 0$), with local spanwise station $\eta_i = 2|y_i|/b \in (0, 1)$, area $S_i$, local chord $c_i = c_{\text{root}}(1 - (1 - \lambda)\eta_i)$, geometric twist/incidence $\iota_i = \iota_{\text{root}} + \eta_i \theta_{\text{wash}}$ (positive leading-edge up; negative $\theta_{\text{wash}}$ gives outboard washout), and effective dihedral $\Gamma_i = \Gamma_{\text{geom}} + \Gamma_{\text{flex},s} + d_{\text{fold},s}\gamma_{\text{fold},s}$ (positive tips-up):

- **Explicit Swept & Dihedral Strip Quarter-Chord Coordinates in Structural Frame $\mathcal{S}$:**
  $$x_{i,\mathcal{S}} = x_{\text{root},c/4} - |y_i|\tan\Lambda, \qquad y_{i,\mathcal{S}} = y_i, \qquad z_{i,\mathcal{S}} = z_{\text{root}} - |y_i|\tan\Gamma_{\text{geom}}$$
  *(Sweeping the wing aft ($\Lambda > 0$) shifts outboard strips aft ($-x_\mathcal{S}$), so outboard washout ($\theta_{\text{wash}} < 0$) and wingtip elevons naturally provide longitudinal pitch stability and pitch damping on tailless flying wings!)*
- **Wing & V-Tail Strip Orthonormal Basis in $\mathcal{B}$** ($\hat{\mathbf{x}}_i$ chord-forward, $\hat{\mathbf{y}}_i$ starboard-span, $\hat{\mathbf{z}}_i$ belly-down):
  $$\mathbf{R}_{i,\text{dihed}} = \begin{bmatrix} 1 & 0 & 0 \\ 0 & \cos\Gamma_i & s_i\sin\Gamma_i \\ 0 & -s_i\sin\Gamma_i & \cos\Gamma_i \end{bmatrix}, \qquad \mathbf{R}_{i,\text{inc}} = \begin{bmatrix} \cos\iota_i & 0 & \sin\iota_i \\ 0 & 1 & 0 \\ -\sin\iota_i & 0 & \cos\iota_i \end{bmatrix}$$
  $$\mathbf{R}_{i,b} = \mathbf{R}_{i,\text{dihed}}\,\mathbf{R}_{i,\text{inc}} = \begin{bmatrix} \hat{\mathbf{x}}_i & \hat{\mathbf{y}}_i & \hat{\mathbf{z}}_i \end{bmatrix}$$
  *(Applies identically to `v_tail` panels by setting $\Gamma_i = \Gamma_v$ and $\iota_i = \iota_{\text{tail}}$; the canted normal $\hat{\mathbf{z}}_i = [0, s_i\sin\Gamma_v, \cos\Gamma_v]^T$ automatically couples pitch and yaw forces in exact proportion to $\cos\Gamma_v$ and $\sin\Gamma_v$.)*
- **Vertical Tail & Winglet Strip Basis in $\mathcal{B}$** (fin span pointing UP along $-z_b$, normal pointing starboard $+y_b$):
  $$\hat{\mathbf{x}}_v = [1, 0, 0]^T, \qquad \hat{\mathbf{y}}_v = [0, 0, -1]^T, \qquad \hat{\mathbf{z}}_v = [0, 1, 0]^T$$

#### 3.5.2 Local Strip Velocity, Tip-Vortex Loading & Force Assembly
1. **Strip world position & local air-relative velocity in $\mathcal{B}$:**
   $$\mathbf{p}_{i,W} = \mathbf{p}_W + \mathbf{R}_{BW}\,\mathbf{r}_{i,b}$$
   $$\mathbf{v}_{\text{loc},i,b} = \mathbf{v}_b + \boldsymbol{\omega}_b \times \mathbf{r}_{i,b} - \mathbf{R}_{WB}\,\mathbf{w}_W(\mathbf{p}_{i,W}, t) + \mathbf{v}_{\text{dw},i,b}$$
2. **Project into local strip frame:**
   $$u_{\text{loc}} = \mathbf{v}_{\text{loc},i,b}\cdot\hat{\mathbf{x}}_i, \qquad w_{\text{loc}} = \mathbf{v}_{\text{loc},i,b}\cdot\hat{\mathbf{z}}_i$$
   $$V_{\perp,i} = \sqrt{u_{\text{loc}}^2 + w_{\text{loc}}^2}, \qquad \alpha_i = \operatorname{atan2}(w_{\text{loc}},\, u_{\text{loc}})$$
3. **Spanwise Tip-Vortex Roll-Off Weight $w_{\text{tip}}(\eta_i)$:**
   To reproduce realistic tip vortex lift loss and accurate root bending moments, weight each wing strip's effective lift slope by:
   $$f_{\text{tip}}(\eta_i) = \left(1 - \eta_i^4\right)^{0.35}, \qquad w_{\text{tip}}(\eta_i) = \frac{f_{\text{tip}}(\eta_i)}{\frac{1}{S_w}\sum_{j \in \text{wing}} S_j\,f_{\text{tip}}(\eta_j)}$$
   *(Normalized so total wing lift is strictly conserved while shifting spanwise loading smoothly inboard toward the Prandtl elliptic distribution.)*
4. **Strip Forces & Moments in $\mathcal{B}$:**
   Evaluate $C_{L,i}, C_{D,i}, C_{m,i}$ via Section 3.4 using $\alpha_i, Re_i$ (multiplying $a_{3D}$ by $w_{\text{tip}}(\eta_i)$ for main wings, and applying dynamic pressure efficiency $\eta_t$ for tail strips):
   $$q_{\perp,i} = \frac{1}{2}\,\rho\,V_{\perp,i}^2\,\eta_{q,i}$$
   Let $c_{\alpha} = u_{\text{loc}} / \max(V_{\perp,i}, 10^{-6})$ and $s_{\alpha} = w_{\text{loc}} / \max(V_{\perp,i}, 10^{-6})$:
   $$F_{x,i} = q_{\perp,i}\,S_i\,(C_{L,i}\,s_\alpha - C_{D,i}\,c_\alpha)$$
   $$F_{z,i} = q_{\perp,i}\,S_i\,(-C_{L,i}\,c_\alpha - C_{D,i}\,s_\alpha)$$
   $$M_{y,i}^{\text{ac}} = q_{\perp,i}\,S_i\,c_i\,C_{m,i}$$
   Transform back to $\mathcal{B}$ and accumulate about CG:
   $$\mathbf{F}_{i,b} = F_{x,i}\,\hat{\mathbf{x}}_i + F_{z,i}\,\hat{\mathbf{z}}_i$$
   $$\mathbf{M}_{i,b} = M_{y,i}^{\text{ac}}\,\hat{\mathbf{y}}_i + \mathbf{r}_{i,b} \times \mathbf{F}_{i,b}$$

#### 3.5.3 Wing-to-Tail Downwash & Wake Interference
For horizontal tail, V-tail, or tandem rear-wing strips located aft of the main wing by $l_t = x_{\text{ac},w} - x_{\text{ac},t} > 0$ and vertically offset by $h_t = z_{\text{ac},w} - z_{\text{ac},t} =$ `hStabZOffsetM` (positive = tail above wing):
$$\left(\frac{\partial\epsilon}{\partial\alpha}\right)_0 = \min\!\left(0.60,\; \frac{2\,a_{3D,w}}{\pi\,AR_{\text{base},w}} \cdot \frac{1}{\left(1 + (h_t / (0.35\,b_w))^2\right)^{0.5}} \cdot \phi_{\text{GE},w}\right)$$
$$\epsilon_d = w_{\text{att},w}(\bar{\alpha}_w) \cdot \left(\frac{\partial\epsilon}{\partial\alpha}\right)_0 \cdot \left(\bar{\alpha}_w - \alpha_{L0,w}\right)$$
Apply wing downwash (air deflected downward along $+z_b$, subtracting $+V_{a,w}\sin\epsilon_d$ from $w_{\text{loc}}$) via $\mathbf{v}_{\text{dw},t,b} = [0,\; 0,\; -V_{a,w}\sin\epsilon_d]^T$, reducing effective tail angle of attack by $\epsilon_d$.

Tail dynamic pressure efficiency $\eta_t$ by canonical `tail.type`:
- `conventional`: $\eta_t = 0.90$ (fuselage/wing wake).
- `cruciform`: $\eta_t = 0.93$ (mid-fin elevation, partial wake relief).
- `v_tail`: $\eta_t = 0.93$ (canted panels partially clear of fuselage centerline wake).
- `t_tail`: $\eta_t = 0.96$ (elevated above wing wake).

---

### 3.6 Fuselage, Novelty Hull & Pilot Bluff-Body Aerodynamics

For each non-lifting bluff body $j \in \{\text{fuselage/novelty hull},\, \text{pilot},\, \text{fixed gear}\}$ with centroid $\mathbf{r}_{j,b}$, projected areas $(S_{x,j}, S_{y,j}, S_{z,j})$, and directional drag coefficients $(C_{D,x,j}, C_{D,y,j}, C_{D,z,j})$:

$$\mathbf{v}_{\text{loc},j,b} = \mathbf{v}_b + \boldsymbol{\omega}_b \times \mathbf{r}_{j,b} - \mathbf{R}_{WB}\,\mathbf{w}_W(\mathbf{p}_{j,W}, t) = [u_j, v_j, w_j]^T$$

$$\mathbf{F}_{j,b} = -\frac{1}{2}\,\rho\begin{bmatrix}
C_{D,x,j}\,S_{x,j}\,|u_j|\,u_j \\
C_{D,y,j}\,S_{y,j}\,|v_j|\,v_j \\
C_{D,z,j}\,S_{z,j}\,|w_j|\,w_j
\end{bmatrix}, \qquad \mathbf{M}_{j,b} = \mathbf{r}_{j,b} \times \mathbf{F}_{j,b} + \mathbf{M}_{\text{Munk},j,b}$$

For elongated/bulky fuselages of volume $\mathcal{V}_f$ and fineness ratio $L_f/D_f$, include the destabilizing Munk slender-body pitching/yawing moment:
$$M_{\text{Munk},y} = \frac{1}{2}\,\rho\,(u_j^2 + w_j^2)\,\mathcal{V}_f\,k_{\text{Munk}}\,\sin(2\alpha_j), \qquad M_{\text{Munk},z} = -\frac{1}{2}\,\rho\,(u_j^2 + v_j^2)\,\mathcal{V}_f\,k_{\text{Munk}}\,\sin(2\beta_j)$$
with $k_{\text{Munk}} = \operatorname{clamp}(0.75\,(1 - D_f / L_f),\, 0,\, 0.70)$ (equals $0$ for a sphere/cube, $\sim 0.55$ for a streamlined glider pod).

---

## 4. Ground Effect (Ramp Deck & Water Surface)

Ground effect plays a decisive role in two phases of a Flugtag flight: (1) during the final meters of the ramp run, where deck proximity boosts lift prior to launch, and (2) during the final flare $0.5\text{--}3\,\text{m}$ above the water, where record-setting gliders skim in ground effect for an extra $15\text{--}30\,\text{m}$!

### 4.1 Induced-Drag & Lift-Slope Ground-Effect Factor (Wieselsberger / Hoerner)

For a wing of span $b$ at effective height $h_{\text{eff}}$ above a planar surface, let $\bar{h} = \max(h_{\text{eff}} / b,\, 0.05)$:

$$\phi_{\text{GE}}(\bar{h}) = \frac{33\,\bar{h}^{1.5}}{1 + 33\,\bar{h}^{1.5}}$$

| Height Ratio $\bar{h} = h/b$ | $\phi_{\text{GE}}$ (Induced Drag Multiplier) | Induced Drag Reduction | Approx. $a_{3D}$ Boost ($AR=8$) |
| :---: | :---: | :---: | :---: |
| $0.05$ | $0.270$ | $-73.0\%$ | $+19.8\%$ |
| $0.10$ | $0.511$ | $-48.9\%$ | $+12.8\%$ |
| $0.20$ | $0.747$ | $-25.3\%$ | $+6.2\%$ |
| $0.35$ | $0.872$ | $-12.8\%$ | $+3.0\%$ |
| $0.50$ | $0.921$ | $-7.9\%$ | $+1.8\%$ |
| $1.00$ | $0.971$ | $-2.9\%$ | $+0.6\%$ |

### 4.2 Dual-Surface Blending (Ramp Deck $\to$ Water Surface)

For wing strip $i$ at world coordinates $(X_i, Y_i, Z_i)$:
- Height above water: $h_{\text{water},i} = \max(-Z_i,\, 0.05\,b)$.
- Height above ramp deck (defined when $|Y_i| \le W_{\text{ramp}}/2 + 0.25\,b$): $h_{\text{deck},i} = \max(Z_{\text{deck}}(\min(X_i, 0)) - Z_i,\, 0.05\,b)$.
- Smooth ramp-exit transition weight over $\Delta X \approx 0.30\,b$ across the ramp lip $X_W = 0$:
  $$w_{\text{deck}}(X_i, Y_i) = \sigma\!\left(\frac{-X_i}{0.15\,b}\right) \cdot \sigma\!\left(\frac{W_{\text{ramp}}/2 - |Y_i|}{0.15\,b}\right)$$
- Effective ground-effect factor for strip $i$:
  $$\phi_{\text{GE},i} = w_{\text{deck}}\,\phi_{\text{GE}}\!\left(\frac{h_{\text{deck},i}}{b}\right) + (1 - w_{\text{deck}})\,\phi_{\text{GE}}\!\left(\frac{h_{\text{water},i}}{b}\right)$$

Substitute $\phi_{\text{GE},i}$ into $AR_{\text{eff}} = AR_{\text{base}} / \phi_{\text{GE},i}$ in Section 3.3 and into tail downwash $\epsilon_d$ in Section 3.5.3. This simultaneously produces:
1. Induced-drag reduction ($C_{D,i} \propto \phi_{\text{GE}}$),
2. Lift-curve slope boost via Helmbold's equation,
3. Authentic nose-down ground-effect trim shift as wing downwash onto the tail is suppressed near the water.

---

## 5. Stability, Pilot Control & Structural Spar Failure

### 5.1 Static Stability Metrics (Design-Time & Live Diagnostics)

In Structural Frame $\mathcal{S}$ ($+x$ forward), with wing mean aerodynamic chord $\bar{c}_w = \frac{2}{3} c_{\text{root}} \frac{1 + \lambda + \lambda^2}{1 + \lambda}$:

- **Horizontal & Vertical Tail Volume Coefficients:**
  $$V_H = \frac{S_t\,(x_{\text{CG}} - x_{\text{ac},t})}{S_w\,\bar{c}_w}, \qquad V_V = \frac{S_v\,(x_{\text{CG}} - x_{\text{ac},v})}{S_w\,b_w}$$
  *(Well-behaved Flugtag gliders target $V_H \in [0.35, 0.70]$ and $V_V \in [0.025, 0.055]$.)*
- **Neutral Point $x_{\text{NP}}$ & Static Margin $SM$:**
  $$K_{\text{tail}} = \eta_t\,\frac{a_{3D,t}}{a_{3D,w}}\left(1 - \frac{\partial\epsilon}{\partial\alpha}\right)\frac{S_t}{S_w}$$
  $$x_{\text{NP}} = \frac{x_{\text{ac},w} + K_{\text{tail}}\,x_{\text{ac},t}}{1 + K_{\text{tail}}}, \qquad SM = \frac{x_{\text{CG}} - x_{\text{NP}}}{\bar{c}_w}$$
  - $SM > 0$: Statically pitch-stable (recommended $SM \in [0.08, 0.22]$).
  - $SM < 0$: Pitch-unstable (aft-CG nose-up divergence and backflip stall!).
  - $SM > 0.35$: Excessively nose-heavy (uncontrollable nose-dive unless strong up-elevator trim is present).

---

### 5.2 Pilot Control Authority (Control Surfaces, V-Tail/Elevons & Weight-Shift)

Normalized pilot commands $\mathbf{u}_{\text{cmd}} = [u_{\text{pitch}},\, u_{\text{roll}},\, u_{\text{yaw}}]^T \in [-1, +1]^3$ pass through a first-order neuromuscular actuator lag ($\tau_{\text{act}} = 0.15\,\text{s}$ for stick/surfaces, $0.22\,\text{s}$ for weight-shift):
$$\dot{\mathbf{u}} = \frac{\mathbf{u}_{\text{cmd}} - \mathbf{u}}{\tau_{\text{act}}}$$

| Pilot Input | Positive Command ($+1$) | Physical Effect | Control Surface Deflection (with static `trimDeg` $\delta_{\text{trim}}$) | Weight-Shift Offset |
| :--- | :--- | :--- | :--- | :--- |
| $u_{\text{pitch}}$ | Pull back / Push bar out | **Pitch nose UP** ($q > 0$) | $\delta_e = \delta_{\text{trim}} - u_{\text{pitch}}\,\delta_{e,\max}$ (TE up when $u_{\text{pitch}} > 0$) | $\Delta x_p = -u_{\text{pitch}}\,\Delta x_{\max}$ (pilot aft) |
| $u_{\text{roll}}$ | Stick right / Shift right | **Roll RIGHT** ($p > 0$) | $\delta_{a,R} = -u_{\text{roll}}\,\delta_{a,\max}$, $\delta_{a,L} = +u_{\text{roll}}\,\delta_{a,\max}$ | $\Delta y_p = +u_{\text{roll}}\,\Delta y_{\max}$ (pilot right) |
| $u_{\text{yaw}}$ | Right pedal | **Yaw RIGHT** ($r > 0$) | $\delta_r = +u_{\text{yaw}}\,\delta_{r,\max}$ (TE right along $+\hat{\mathbf{z}}_v = +y_b$) | — |

1. **Aerodynamic Control Surfaces (Glauert Flap Effectiveness) & Surface Mixing:**
   For control surface chord fraction $c_f / c =$ `controlChordFraction` (typical $0.25\text{--}0.35$):
   $$\theta_f = \arccos\!\left(2\frac{c_f}{c} - 1\right), \qquad \tau_{f,\text{eff}} = 0.85\left(1 - \frac{\theta_f - \sin\theta_f}{\pi}\right)$$
   Deflection $\delta_i$ (positive trailing-edge along $+\hat{\mathbf{z}}_i$: TE **down** for wing/H-tail/V-tail strips, TE **right/starboard** along $+\hat{\mathbf{z}}_v = +y_b$ for vertical fin/winglet strips so $+\delta_r$ increases $\alpha_v$, pushing the tail portward along $-y_b$ and yawing the nose RIGHT with $M_z > 0$!) modifies strip $i$'s aerodynamics:
   $$\Delta\alpha_{L0,i} = -\tau_{f,\text{eff}}\,\delta_i, \qquad \Delta C_{m0,\delta,i} = -0.35\,\tau_{f,\text{eff}}\,\delta_i, \qquad \Delta C_{D,\delta,i} = 0.05\,\frac{c_f}{c}\,\delta_i^2$$
   Default max deflections: $\delta_{e,\max} = 25^\circ$, $\delta_{a,\max} = 20^\circ$ (`aileronMaxDeg`), $\delta_{r,\max} = 25^\circ$.
   - **V-Tail Ruddervator Mixing (`tail.type = 'v_tail'`):**
     $$\delta_{\text{rv},R} = \operatorname{clamp}(\delta_e + \delta_r,\; -\delta_{e,\max},\, +\delta_{e,\max}), \qquad \delta_{\text{rv},L} = \operatorname{clamp}(\delta_e - \delta_r,\; -\delta_{e,\max},\, +\delta_{e,\max})$$
     *(Sign verification: $+\delta_r$ deflects right V-tail TE down/outboard pushing tail port+up, and left V-tail TE up/inboard pushing tail port+down; vertical forces cancel and lateral forces sum portward $-y_b$, yielding pure right yaw $M_z > 0$!)*
   - **Tailless Flying-Wing Elevon Mixing (`tail.type = 'none'` with outboard elevons at $\eta_i \ge 0.55$):**
     $$\delta_{\text{elevon},R} = \delta_{\text{trim}} - u_{\text{pitch}}\,\delta_{e,\max} - u_{\text{roll}}\,\delta_{a,\max}, \qquad \delta_{\text{elevon},L} = \delta_{\text{trim}} - u_{\text{pitch}}\,\delta_{e,\max} + u_{\text{roll}}\,\delta_{a,\max}$$
     *(On swept wings $\Lambda > 0$, negative `trimDeg` $\delta_{\text{trim}} < 0$ reflex-trims outboard strips upward for hands-off pitch trim!)*

2. **Weight-Shift Control (Hang Gliders / Rogallo):**
   Pilot shifts relative to neutral hang point by $\Delta\mathbf{r}_{p,\mathcal{S}} = [\Delta x_p,\; \Delta y_p,\; 0]^T$ ($\Delta x_{\max} \approx 0.30\,\text{m}$, $\Delta y_{\max} \approx 0.25\,\text{m}$). Update $\mathbf{r}_{\text{pilot},\mathcal{S}}(t) = \mathbf{r}_{\text{pilot},0,\mathcal{S}} + \Delta\mathbf{r}_{p,\mathcal{S}}$ and recompute $\mathbf{r}_{\text{CG},\mathcal{S}}(t)$ each step (equivalently applying gravitational torque $\mathbf{M}_{\text{ws},b} = \Delta\mathbf{r}_{\text{CG}} \times (\mathbf{R}_{WB}\,m_{\text{tot}}\mathbf{g}_W)$ plus strip moment-arm offset $-\Delta\mathbf{r}_{\text{CG}}$).

3. **Canonical Autopilot & Pilot Flight Modes (`PilotFlightMode`):**
   Five canonical modes shared identically with `03-simulator-architecture-and-ux.md`: `hands_off`, `hold_target_aoa`, `optimal_glide`, `water_flare`, `manual`.
   All automated longitudinal modes track **mean main-wing angle of attack** $\alpha_w = \alpha_{\text{body}} + \bar{\iota}_w$ (where $\bar{\iota}_w$ is the area-weighted mean wing geometric incidence) via a **PI+D trim controller** with anti-windup integrator $I_\alpha \in [-0.55,\, +0.55]$:
   $$e_\alpha = \alpha_{\text{cmd}} - \alpha_w, \qquad \dot{I}_\alpha = K_{i,\alpha}\,e_\alpha \quad (\text{clamped to } [-0.55, +0.55])$$
   $$u_{\text{pitch,cmd}} = \operatorname{clamp}\!\left(K_{p,\alpha}\,e_\alpha + I_\alpha - K_{d,q}\,q,\; -1,\, 1\right)$$
   $$u_{\text{roll,cmd}} = \operatorname{clamp}\!\left(-2.0\,\phi - 0.5\,p,\; -1,\, 1\right), \qquad u_{\text{yaw,cmd}} = \operatorname{clamp}\!\left(-1.5\,\beta - 0.4\,r,\; -1,\, 1\right)$$
   with default gains $K_{p,\alpha} = 3.5\,\text{rad}^{-1}$, $K_{i,\alpha} = 1.8\,\text{rad}^{-1}\text{s}^{-1}$, $K_{d,q} = 0.65\,\text{s/rad}$.
   - **`hands_off`:** $\mathbf{u}_{\text{cmd}} = \mathbf{0}$ (static `trimDeg` only).
   - **`hold_target_aoa`:** Holds user-specified wing AoA $\alpha_{\text{cmd}} = \alpha_{\text{target}}$.
   - **`optimal_glide`:** Computes instantaneous $1g$-support wing AoA $\alpha_{1g}(V_a)$ so low-altitude launches below $V_{(L/D)\max}$ do not dive into the water chasing steady best-glide speed:
     $$C_{L,1g}(V_a) = \frac{m_{\text{tot}}\,g}{\max\!\left(\frac{1}{2}\rho\,V_a^2\,S_w,\; 1.0\right)}, \qquad \alpha_{1g}(V_a) = \alpha_{L0,w} + \frac{C_{L,1g}(V_a)}{a_{3D,w}}$$
     $$\alpha_{\text{cmd}} = \operatorname{clamp}\!\left(\max\!\left(\alpha_{(L/D)\max},\; \alpha_{1g}(V_a)\right),\; \alpha_{(L/D)\max},\; 0.82\,\alpha_{s,3D}^+\right)$$
   - **`water_flare`:** Executes `optimal_glide` above the flare height $h_{\text{flare}} = \max(1.8\,\text{m},\; 0.38\,b_w)$; below $h_{\text{flare}}$, smoothly ramps $\alpha_{\text{cmd}}$ from $\alpha_{\text{glide}}$ toward $0.88\,\alpha_{s,3D}^+$ as $h \to 0.35\,\text{m}$ to arrest sink rate inside ground effect without stalling:
     $$w_{\text{flare}} = \operatorname{clamp}\!\left(\frac{h_{\text{flare}} - h}{h_{\text{flare}} - 0.35},\; 0,\, 1\right), \qquad \alpha_{\text{cmd,flare}} = (1 - w_{\text{flare}})\,\alpha_{\text{cmd}} + w_{\text{flare}}\,(0.88\,\alpha_{s,3D}^+)$$
   - **`manual`:** Accepts real-time interactive pilot inputs (or deterministic `ControlTape` playback).

---

### 5.3 Wing Root Bending Moment & Structural Spar Breakage Model

Each wing half $s \in \{L, R\}$ is evaluated independently at every timestep so asymmetric gusts, roll pull-outs, or uneven loads can snap a single wing!

1. **Instantaneous Root Bending Moment (with Exact Inertial Wing-Mass Relief):**
   For every strip $i$ on wing half $s$ (strip structural mass $m_i$, aerodynamic force $\mathbf{F}_{i,b}$, wing-normal unit vector $\hat{\mathbf{z}}_i$):
   - Local proper acceleration at strip $i$:
     $$\mathbf{a}_{\text{proper},i,b} = \mathbf{R}_{WB}(\dot{\mathbf{v}}_W - \mathbf{g}_W) + \dot{\boldsymbol{\omega}}_b \times \mathbf{r}_{i,b} + \boldsymbol{\omega}_b \times (\boldsymbol{\omega}_b \times \mathbf{r}_{i,b})$$
   - Upward aerodynamic force minus upward inertial acceleration of wing mass:
     $$F_{\text{net,up},i} = \left(-\mathbf{F}_{i,b} + m_i\,\mathbf{a}_{\text{proper},i,b}\right) \cdot \hat{\mathbf{z}}_i$$
     *(Sign verification: because $\hat{\mathbf{z}}_i$ points ventrally downward, $-\mathbf{F}_{i,b}\cdot\hat{\mathbf{z}}_i$ is upward aerodynamic force; in steady $1g$ level flight $\mathbf{a}_{\text{proper},b} = [0, 0, -g]^T$, contributing $-m_i g$ inertial wing-weight relief; in $0g$ free-fall $\mathbf{a}_{\text{proper},b} = \mathbf{0}$, yielding zero gravity relief.)*
   - Bending moment at wing root $y_{\text{root}}$ (half fuselage width $W_f/2$):
     $$M_{\text{root},s} = \sum_{i \in s} F_{\text{net,up},i} \cdot \max\!\left(0,\; |y_i| - y_{\text{root}}\right)$$

2. **Unified Ultimate Root Bending Moment $M_{\text{ult}}$ & Elastic Tip Flex:**
   To guarantee exact structural parity across the physics engine and UI configurator (`03` Table 1.2) while matching real-world Flugtag spar failure loads (`01` §4.3), the authoritative ultimate root bending capacity is computed from the calibrated base unbraced root strength $M_{\text{ult,base}}$ in Table 5.1:
   $$M_{\text{ult}} = M_{\text{ult,base}} \cdot k_{\text{brace}} \cdot s_{\text{reinf}} \cdot \frac{t/c}{0.12}$$
   - $k_{\text{brace}}$: Canonical structural bracing multiplier: **$1.0$** (`unbraced` cantilever monoplane), **$2.5$** (`wire` / kingpost-braced hang glider or monoplane), **$3.2$** (`strut` / biplane interplane truss).
   - $s_{\text{reinf}} \in [0.5,\, 2.0]$: User `sparReinforcement` multiplier (default $1.0$; scales both $M_{\text{ult}}$ and flexural rigidity $EI_{\text{spar}}$, with proportional spar mass impact).
   - **Reconciled Tubular Spar Section (for Aeroelastic Tip Flex):**
     Clamp realistic Flugtag main-spar outer tube diameter to standard hardware sizes ($1.5\text{"–}3.0\text{"}$):
     $$D_{\text{spar}} = \operatorname{clamp}\!\left(0.45\,(t/c)\,c_{\text{root}},\; 0.038,\; 0.075\right)\,\text{m}$$
     $$I_{\text{spar}} = \frac{\pi}{64}\left(D_{\text{spar}}^4 - \left(D_{\text{spar}}(1 - 2\beta_w)\right)^4\right)$$
     *(At these realistic tube diameters, $k_{\text{joint}}\sigma_{\text{ult}} Z_{\text{spar}}$ agrees directly with Table 5.1's calibrated $M_{\text{ult,base}}$ values.)*
   - **Elastic Wingtip Deflection & Aeroelastic Dihedral:**
     $$\delta_{\text{tip},s} = \operatorname{clamp}\!\left(\frac{M_{\text{root},s}\,(b/2 - y_{\text{root}})^2}{3\,E\,I_{\text{spar}}\,s_{\text{reinf}}\,k_{\text{brace}}},\; -0.20\,b,\; +0.20\,b\right), \qquad \Gamma_{\text{flex},s} = \arctan\!\left(\frac{\delta_{\text{tip},s}}{\max(b/2 - y_{\text{root}},\, 0.25)}\right)$$

3. **Load Ratio, Failure Trigger & Dynamic Wing-Fold ODE:**
   $$\eta_{\text{load},s} = \frac{|M_{\text{root},s}|}{\max(M_{\text{ult}},\, 1.0)}$$
   - **Structural failure occurs** when $\eta_{\text{load},s} \ge 1.0$ (or during water slamming when hydrodynamic root torque exceeds $M_{\text{ult}}$).
   - Once `wingBroken[s] = true`, latch the fold direction $d_{\text{fold},s} = \operatorname{sgn}(M_{\text{root},s})$ (typically $+1$, folding upward) and integrate the fractured wing-hinge angle $\gamma_{\text{fold},s} \in [0, 82^\circ]$:
     $$I_{\text{hinge}}\,\ddot{\gamma}_{\text{fold},s} = d_{\text{fold},s}\,M_{\text{root},s} - c_{\text{hinge}}\,\dot{\gamma}_{\text{fold},s}$$
     with $I_{\text{hinge}} \approx I_{xx,\text{panel}}$ and $c_{\text{hinge}} = 4.0\,\sqrt{I_{\text{hinge}} \cdot 100}$ (heavily damped tearing hinge, clamped at stop angle $\gamma_{\max} = 82^\circ$ with zero rebound).
   - **Physical Consequence:** Adding $d_{\text{fold},s}\,\gamma_{\text{fold},s}$ directly to $\Gamma_i$ in Section 3.5.1 (plus adding torn-spar drag $\Delta C_{D,\text{broken}} = 0.25\sin\gamma_{\text{fold},s}$) automatically collapses that wing's vertical lift ($\propto \cos\gamma_{\text{fold}}$) and induces a violent asymmetric rolling spin toward the failed wing!

#### Table 5.1 — Unified Structural Material Tier Reference Table (5 Canonical `MaterialTier` IDs)

| Canonical `MaterialTier` ID | Description | Base Unbraced $M_{\text{ult,base}}$ ($\text{N}\cdot\text{m}$) | Bulk Density $\rho_{\text{mat}}$ ($\text{kg/m}^3$) | Young's Modulus $E$ ($\text{GPa}$) | Effective $\sigma_{\text{ult}}$ ($\text{MPa}$) | Wall Ratio $\beta_w$ | Joint Factor $k_{\text{joint}}$ | Wing Areal Density $\rho_A$ ($\text{kg/m}^2$) |
| :--- | :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| `cardboard_foam` | Corrugated Cardboard / EPS Foam Core | **380** | 120 | 0.18 | 3.5 | 0.50 (solid) | 0.50 | 1.8 |
| `pvc_coroplast` | Schedule 40 PVC Spar + Coroplast / Plastic | **550** | 1400 | 2.8 | 42.0 | 0.10 | 0.55 | 3.4 |
| `wood_bamboo_mylar` | Spruce / Bamboo Spar + Mylar / Fabric | **1,800** | 480 | 10.5 | 55.0 | 0.18 | 0.65 | 2.6 |
| `aluminum_ripstop` | 6061-T6 Aluminum Tube + Ripstop / Dacron | **3,200** | 2700 | 69.0 | 240.0 | 0.045 | 0.78 | 2.4 |
| `carbon_mylar` | Carbon Fiber (CFRP) Spar + Mylar / Foam | **5,400** | 1550 | 135.0 | 550.0 | 0.040 | 0.82 | 1.5 |

*(Note: Wing half-panel mass estimate $m_{\text{wing,half}} = \rho_A\,S_{\text{half}} \cdot (1 + 0.015\,AR_{\text{geom}}) \cdot (0.75 + 0.25\,s_{\text{reinf}})$, capturing both the square–cube aspect-ratio penalty and spar reinforcement weight.)*

---

## 6. Atmosphere, Wind, Turbulence & Water Entry Hydrodynamics

### 6.1 Air Density

Given ambient temperature $T_C$ ($^\circ\text{C}$, $T = T_C + 273.15\,\text{K}$), barometric pressure $P$ (default $101325\,\text{Pa}$), and relative humidity $RH \in [0, 1]$ (default $0.50$):
$$P_{\text{sat}} = 610.78 \exp\!\left(\frac{17.27\,T_C}{T_C + 237.3}\right), \qquad P_v = RH \cdot P_{\text{sat}}, \qquad P_d = P - P_v$$
$$\rho = \frac{P_d}{287.058\,T} + \frac{P_v}{461.495\,T} \quad [\text{kg/m}^3]$$
*(At ISA sea-level $15^\circ\text{C}$, dry: $\rho = 1.225\,\text{kg/m}^3$; typical warm harbor $25^\circ\text{C}$, $60\%\,RH$: $\rho = 1.175\,\text{kg/m}^3$.)*

---

### 6.2 Steady Wind, Vertical Wind Shear & Harbor Ridge Updraft

- **Meteorological UI-to-Physics Wind Sign Mapping (`windSpeedMs` $V_w$, `windDirectionDeg` $\psi_w$):**
  Following `03-simulator-architecture-and-ux.md`, `windDirectionDeg` $\psi_w$ is the **wind-from** azimuth relative to the ramp centerline ($0^\circ$ = pure headwind from $+X_W$, $90^\circ$ = crosswind from starboard $+Y_W$, $180^\circ$ = pure tailwind from $-X_W$):
  $$W_{\text{head}} = V_w\cos\psi_w, \qquad W_{\text{cross}} = -V_w\sin\psi_w$$
  $$\mathbf{w}_{\text{ref}} = \begin{bmatrix} -W_{\text{head}} \\ W_{\text{cross}} \\ 0 \end{bmatrix} = \begin{bmatrix} -V_w\cos\psi_w \\ -V_w\sin\psi_w \\ 0 \end{bmatrix}$$
  at canonical reference altitude $z_{\text{ref}} = 10.0\,\text{m}$. *(Sign check: $\psi_w = 0^\circ \implies w_{W,X} = -V_w$ blowing toward $-X_W$, increasing airspeed; $\psi_w = 90^\circ \implies w_{W,Y} = -V_w$ blowing from starboard toward port, yielding $v_a = v - w_{W,Y} > 0 \implies \beta > 0$.)*

- **Logarithmic Marine Boundary-Layer Shear ($z_0 = 0.001\,\text{m}$, $z_{\text{ref}} = 10.0\,\text{m}$):**
  At altitude $h = \max(-Z_W,\, 0.20\,\text{m})$ above open harbor water:
  $$\mathbf{w}_{\text{horiz}}(h) = \mathbf{w}_{\text{ref}} \cdot \frac{\ln(h / z_0)}{\ln(z_{\text{ref}} / z_0)}$$
  *(At $h = 9\,\text{m}$ ramp lip: $98.9\%$ of $W_{\text{ref}}$; at $h = 1\,\text{m}$ above water: $75.0\%$ of $W_{\text{ref}}$—so descending into a headwind produces realistic wind-shear airspeed loss near the water!)*

- **Optional Pier-Edge / Waterfront Ridge Updraft (`pierUpdraftMs` $w_{\text{up},0} \ge 0$):**
  Onshore breeze deflected upward over a vertical seawall/pier edge generates a localized harbor ridge updraft ($w_{\text{up},0} \approx 0.15\text{--}0.35\,\text{m/s}$ in onshore breezes, default $0.0\,\text{m/s}$ in calm conditions):
  $$w_{\text{up}}(X_W, h) = \begin{cases} w_{\text{up},0}\,\exp\!\left(-\dfrac{X_W}{60.0}\right)\min\!\left(1,\, \dfrac{h}{1.5}\right) & \text{if } X_W > 0 \\ 0 & \text{if } X_W \le 0 \end{cases}$$
  $$\mathbf{w}_{\text{mean}}(\mathbf{p}_W) = \mathbf{w}_{\text{horiz}}(h) + \begin{bmatrix} 0 \\ 0 \\ -w_{\text{up}}(X_W, h) \end{bmatrix}$$
  *(Upward air motion has $-Z_W$ component in NED; subtracting $\mathbf{w}_{\text{mean}}$ in $\mathbf{v}_{\text{rel}} = \mathbf{v} - \mathbf{w}$ adds $+w_{\text{up}}$ to $w_a$, gently increasing AoA and reducing sink rate!)*

---

### 6.3 Gust Turbulence (MIL-HDBK-1797 Dryden / Ornstein–Uhlenbeck Filter)

Total local wind velocity is $\mathbf{w}_W(\mathbf{p}_W, t) = \mathbf{w}_{\text{mean}}(\mathbf{p}_W) + \mathbf{w}_{\text{gust}}(t)$.

1. **Low-Altitude Length Scales & Intensities** (converted from MIL-F-8785C feet to SI meters, $h_g = \max(h, 2.0\,\text{m})$):
   $$L_w = h_g, \qquad L_u = L_v = \frac{h_g}{(0.177 + 0.00270\,h_g)^{1.2}}$$
   Use the canonical dimensional config parameter `turbulenceSigmaMs` ($\sigma_{\text{turb}} \ge 0\,\text{m/s}$; $0$ calm, $0.3\text{--}0.5\,\text{m/s}$ typical harbor breeze, $1.2+\,\text{m/s}$ gusty):
   $$\sigma_w = \sigma_{\text{turb}}, \qquad \sigma_u = \sigma_v = \frac{\sigma_w}{(0.177 + 0.00270\,h_g)^{0.4}}$$
   *(For convenience when only a dimensionless severity $I_{\text{gust}} \in [0, 3]$ is provided, compute $\sigma_{\text{turb}} = 0.10\,\max(\|\mathbf{w}_{\text{ref}}\|,\, 2.0)\,I_{\text{gust}}$.)*

2. **Exact Discrete-Time State Update** (seedable PRNG Gaussian draws $\xi_u, \xi_v, \xi_w \sim \mathcal{N}(0, 1)$):
   Let effective advection speed $V_{\text{adv}} = \max(V_a,\, \|\mathbf{w}_{\text{ref}}\|,\, 2.0)$ and correlation times $\tau_k = L_k / V_{\text{adv}}$ ($k \in \{u, v, w\}$).
   - **Exact 1st-Order Ornstein–Uhlenbeck Form** (exact unconditional variance $\sigma_k^2$ at any $\Delta t$, ideal for 6-DOF & Monte Carlo):
     $$w_{g,k}(t + \Delta t) = e^{-\Delta t / \tau_k}\,w_{g,k}(t) + \sigma_k\sqrt{1 - e^{-2\Delta t / \tau_k}}\,\xi_k$$
   - **Optional 2nd-Order Transverse Dryden Form** (for $k \in \{v, w\}$, matching exact MIL-HDBK-1797 $S_{vv}(\omega), S_{ww}(\omega)$ spectra):
     $$\begin{bmatrix} \dot{x}_{1,k} \\ \dot{x}_{2,k} \end{bmatrix} = \begin{bmatrix} 0 & 1 \\ -\frac{1}{\tau_k^2} & -\frac{2}{\tau_k} \end{bmatrix} \begin{bmatrix} x_{1,k} \\ x_{2,k} \end{bmatrix} + \begin{bmatrix} 0 \\ \sigma_k \sqrt{\frac{1}{\pi\,\tau_k}} \end{bmatrix} \frac{\xi_k}{\sqrt{\Delta t}}, \qquad w_{g,k} = \frac{1}{\tau_k} x_{1,k} + \sqrt{3}\,x_{2,k}$$
   - Optional spatial gust-gradient roll torque across wingspan: $p_g \sim \mathcal{N}(0, (\sigma_w / b)^2)$ filtered with $\tau_p = b / (2 V_{\text{adv}})$, adding $\Delta w_{\text{gust},i} = p_g\,y_i$ across wing strips.

---

### 6.4 Water Entry Hydrodynamics & Official Splash Scoring Rule

Water surface lies at $Z_W = 0$ with density $\rho_w = 1025\,\text{kg/m}^3$ (seawater; $1000\,\text{kg/m}^3$ freshwater).

#### 1. Official Flugtag Distance Scoring Rule
Monitor all craft and pilot bounding/contact nodes $\mathcal{N}_{\text{hull}}$ (fuselage nose, tail, wingtips, landing gear, pilot). At the first step $t_n \to t_{n+1}$ where $\max_{k \in \mathcal{N}_{\text{hull}}} Z_{k}(t_{n+1}) \ge 0$ (having started above water $Z_k(t_n) < 0$):
- Linearly interpolate the exact water-contact fraction $f_s \in [0, 1]$ for the first-touching node $k^*$:
  $$f_s = \frac{-Z_{k^*}(t_n)}{Z_{k^*}(t_{n+1}) - Z_{k^*}(t_n)}, \qquad t_{\text{splash}} = t_n + f_s\,\Delta t$$
- **Official Flight Distance:**
  $$D_{\text{official}} = X_{k^*}(t_{\text{splash}}) = X_{k^*}(t_n) + f_s\left(X_{k^*}(t_{n+1}) - X_{k^*}(t_n)\right)$$
  Also record $X_{\text{CG,splash}}$, lateral drift $Y_{\text{CG,splash}}$, air time $t_{\text{air}} = t_{\text{splash}} - t_{\text{lip}}$ (where $t_{\text{lip}}$ is the instant $X_{\text{CG}}$ crosses $0$), and splash impact energy $E_{\text{splash}} = \frac{1}{2}m_{\text{tot}}\|\mathbf{v}_W(t_{\text{splash}})\|^2$.

#### 2. Post-Contact Hydrodynamic Forces (Buoyancy, Slamming Impulse & Water Drag)
Represent the craft's submerged volume and wetted areas via $M$ hydrodynamic nodes (nose, mid-fuselage, tail, left/right wingtips, pilot), each with characteristic radius $r_{h,m}$, volume $\mathcal{V}_{h,m}$, and reference area $A_{h,m} = \pi r_{h,m}^2$. For each node with depth $d_m = \max(0,\, Z_m)$:

- **Submersion fraction:** $\chi_m = \operatorname{clamp}\!\left(\frac{d_m}{2 r_{h,m}},\, 0,\, 1\right)$.
- **Hydrostatic Buoyancy** (upward along $-Z_W$):
  $$\mathbf{F}_{\text{buoy},m,W} = \begin{bmatrix} 0 \\ 0 \\ -\rho_w\,g\,\mathcal{V}_{h,m}\,\chi_m \end{bmatrix}$$
- **Water-Entry Slamming Force** (von Kármán added-mass impact pulse on downward entry $\dot{Z}_m > 0$):
  $$\mathbf{F}_{\text{slam},m,W} = \begin{bmatrix} 0 \\ 0 \\ -\frac{1}{2}\,\rho_w\,C_{\text{slam}}\,A_{h,m}\,\max(0,\, \dot{Z}_m)^2\,\exp\!\left(-\dfrac{d_m}{r_{h,m}}\right) \end{bmatrix}, \qquad C_{\text{slam}} = 2.5$$
- **Hydrodynamic Drag & Linear Viscous Damping:**
  $$\mathbf{F}_{\text{wdrag},m,W} = -\chi_m\left(\frac{1}{2}\,\rho_w\,C_{D,w}\,A_{h,m}\,\|\mathbf{v}_m\| + c_{w,\text{lin}}\right)\mathbf{v}_m$$
  with $C_{D,w} = 1.1$ and $c_{w,\text{lin}} = 40\,\text{N}\cdot\text{s/m}$ (damps low-speed bobbing cleanly).
- **Impulse Stability Guard:** Cap per-node slamming/drag force magnitude so a single substep cannot reverse node velocity: $\|\mathbf{F}_{\text{hydro},m}\| \le 0.8\,\frac{m_{\text{tot}}}{M}\,\frac{\|\mathbf{v}_m\|}{\Delta t_{\text{sub}}}$.
- Accumulate $\mathbf{F}_{\text{hydro},W} = \sum_m \mathbf{F}_{\text{hydro},m,W}$ and $\mathbf{M}_{\text{hydro},b} = \sum_m \mathbf{r}_{h,m,b} \times (\mathbf{R}_{WB}\,\mathbf{F}_{\text{hydro},m,W})$.

---

## 7. Numerical Integration, Sub-Stepping & Edge-Case Guards

### 7.1 Fixed-Timestep RK4 & Adaptive Contact Sub-Stepping

1. **Primary Integrator:** Classical 4th-order Runge–Kutta (RK4) with fixed macro-timestep:
   - **6-DOF Interactive / Telemetry Mode:** $\Delta t = 1/240\,\text{s}$ ($4.167\,\text{ms}$).
   - **3-DOF Batch Sweep / Monte Carlo Mode:** $\Delta t = 1/120\,\text{s}$ ($8.333\,\text{ms}$).
   - *Stability justification:* Aerodynamic short-period frequencies are $\omega_{\text{sp}} \lesssim 15\,\text{rad/s}$ ($\omega\Delta t \approx 0.06 \ll 2.78$ RK4 stability limit).
2. **Contact / Water Sub-Stepping:**
   Whenever any landing-gear node is near the ramp ($X_k \le R_w + 0.1$ and $Z_k + R_w \ge Z_{\text{deck}} - 0.15$) OR any hydrodynamic node is near/in water ($Z_m \ge -0.10$), subdivide the macro-step into $N_{\text{sub}} = 4$ RK4 substeps ($\Delta t_{\text{sub}} = \Delta t / 4 = 1/960\,\text{s} \approx 1.04\,\text{ms}$). This guarantees smooth, non-oscillatory resolution of stiff contact springs ($\omega_n \approx 30\text{--}60\,\text{rad/s}$), ramp-lip tip-off transients, and water-entry slamming impulses.
3. **Quaternion Normalization:**
   Normalize $\mathbf{q} \leftarrow \mathbf{q} / \max(\|\mathbf{q}\|, 10^{-12})$ at the start of every derivative evaluation (before computing $\mathbf{R}_{BW}$) AND after every completed RK4 step. If $q_w < 0$, optionally keep continuity (do not flip sign mid-step).
4. **Turbulence Synchronization:**
   Draw white-noise samples $\xi_k$ **once per macro-step** (frozen across RK4 stages $k_1\dots k_4$) so RK4 order-4 accuracy is preserved and deterministic replay is exact for a given PRNG seed.

### 7.2 Mandatory Edge-Case Guards (Zero-NaN Contract)

| Hazard | Mathematical Guard |
| :--- | :--- |
| Zero airspeed ($V_a \to 0$) | Never divide by $V_a$ or $V_{\perp}$; always use $\max(V, 10^{-6})$. Dynamic pressure $q = \frac{1}{2}\rho V^2$ naturally drives forces to $0$. |
| Zero Reynolds number | Clamp $Re \in [10^3,\, 5\times 10^6]$ before evaluating $\ln(Re)$ or $Re^{-\kappa_D}$. |
| Domain error in $\arcsin$/$\arccos$ | Always wrap arguments in $\operatorname{clamp}(x, -1, 1)$. |
| Singular / tiny inertia tensor | Enforce diagonal floor $I_{xx}, I_{yy}, I_{zz} \ge 0.25\,\text{kg}\cdot\text{m}^2$ and check $\det(\mathbf{I}_b) > 10^{-4}$ before inverting. |
| Extreme tumbling angular rates | Aerodynamic strip damping bounds $\boldsymbol{\omega}_b$ physically; add hard safety clamp $\|\boldsymbol{\omega}_b\| \le 40\,\text{rad/s}$. |
| Ground-effect height singularity | Clamp $h_{\text{eff}} \ge 0.05\,b$ and wind-shear $h \ge 0.20\,\text{m}$. |
| Discontinuous detachment/failure | Apply Section 1.4 CG-shift kinematics on cart release; latch `wingBroken[s]` monotonically (never "unbreak" mid-flight). |

---

## 8. Reference Parameter Tables & Unit-Test Verification Checks

### 8.1 Pilot & Fuselage / Novelty Body Reference Parameters

| Configuration | Mass (kg) | Frontal Area $S_x$ ($\text{m}^2$) | $C_{D,x}$ | Side Area $S_y$ ($\text{m}^2$) | $C_{D,y}$ | Plan Area $S_z$ ($\text{m}^2$) | $C_{D,z}$ |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| **Pilot — `prone` (Harness)** | 75 | 0.20 | 0.85 | 0.55 | 1.10 | 0.70 | 1.15 |
| **Pilot — `crouched` (Armpit-Hang / Tucked)** | 75 | 0.34 | 0.92 | 0.52 | 1.10 | 0.55 | 1.15 |
| **Pilot — `seated` (Upright)** | 75 | 0.50 | 1.05 | 0.55 | 1.10 | 0.40 | 1.15 |
| **Pilot — `standing`** | 75 | 0.72 | 1.15 | 0.48 | 1.15 | 0.20 | 1.10 |
| **Streamlined Ultralight Pod** | 12 | 0.30 | 0.14 | 0.85 | 0.65 | 0.85 | 0.65 |
| **Open Hang-Glider Frame** | 8 | 0.15 | 0.90 | 0.25 | 1.00 | 0.25 | 1.00 |
| **Novelty "Flying Couch / Piano"** | 85 | 1.65 | 1.18 | 1.80 | 1.20 | 2.10 | 1.25 |
| **Attached `wheeled_cart` Gear** | 22 | 0.28 | 1.10 | 0.35 | 1.10 | 0.60 | 1.15 |

### 8.2 Physical Constants Summary

| Symbol | Meaning | Value | Units |
| :--- | :--- | :---: | :---: |
| $g$ | Standard gravitational acceleration | $9.80665$ | $\text{m/s}^2$ |
| $\rho_0$ | ISA sea-level air density ($15^\circ\text{C}$, dry) | $1.2250$ | $\text{kg/m}^3$ |
| $\mu_0$ | Reference air dynamic viscosity ($0^\circ\text{C}$) | $1.716 \times 10^{-5}$ | $\text{Pa}\cdot\text{s}$ |
| $\rho_w$ | Seawater density (freshwater: $1000$) | $1025.0$ | $\text{kg/m}^3$ |
| $z_0$ | Harbor water aerodynamic roughness length | $0.001$ | $\text{m}$ |
| $R_d, R_v$ | Specific gas constants (dry air, water vapor) | $287.058,\; 461.495$ | $\text{J/(kg}\cdot\text{K)}$ |

### 8.3 Analytical Verification & Sanity-Test Checklist

Engineers and verification scripts should validate the implemented engine against these closed-form benchmarks:

1. **Ballistic Brick Check (Zero Wings, Zero Drag):** Launching a $150\,\text{kg}$ mass horizontally at $V_0 = 8.0\,\text{m/s}$ from $H_{\text{ramp}} = 9.144\,\text{m}$ ($30\,\text{ft}$) with aero disabled must hit $Z_W = 0$ at $t_{\text{air}} = \sqrt{2 H_{\text{ramp}}/g} = 1.3656\,\text{s}$ and $D_{\text{official}} = V_0 t_{\text{air}} = 10.925\,\text{m}$ within $< 10^{-4}\,\text{m}$.
2. **Steady-Glide $L/D$ Equilibrium:** A trimmed ultralight glider ($m = 115\,\text{kg}, b = 9.1\,\text{m}, S = 14.0\,\text{m}^2$, `selig_s1223` or `clark_y`, $SM = 0.12$) initialized in free air at $V_a = 10.5\,\text{m/s}$ must settle into a steady glide slope $\gamma = -\arctan(1 / (L/D)_{\text{eff}})$ with constant airspeed and pitch attitude ($|\dot{q}| < 10^{-3}\,\text{rad/s}^2$).
3. **Ramp Push Coupled-Inertia Asymptotic Limit:** With 4 varsity pushers ($v_{0,\text{ind}} = 8.6\,\text{m/s}, m_{\text{pusher}} = 78\,\text{kg}, a_H = 0.0$), $m = 115\text{--}140\,\text{kg}$, flat $22\,\text{m}$ effective run, pneumatic tires ($\mu_r = 0.012$), coupled-inertia launch velocity must monotonically converge below $v_{0,\text{ind}}$, reaching $7.5\text{--}8.4\,\text{m/s}$ at the lip (and $4.8\text{--}5.8\,\text{m/s}$ for casual crews on heavy casters).
4. **Ramp-Lip Tip-Off Verification:** Comparing a slow wheeled launch ($V_{\text{lip}} \approx 5.5\,\text{m/s}$, wheelbase $L_{\text{wb}} = 2.4\,\text{m}$) with `wheeled_cart` vs `hand_carried` must exhibit a strong negative pitch rate $q_{\text{lip}} \in [-1.5, -0.5]\,\text{rad/s}$ solely from rear-wheel overhang torque, reducing range substantially compared to the clean `hand_carried` launch.
5. **Full-Envelope Tumble & Monotonic-Stall Stability:** Sweeping all 8 airfoils over $[-180^\circ, +180^\circ]$ must exhibit zero `NaN`/`Infinity` values and a strictly monotonic post-stall $C_L$ drop across $\alpha_{s,3D}^\pm$; dropping a craft vertically belly-first ($\alpha = +90^\circ$), nose-first, and inverted backward ($\alpha = \pm 175^\circ$) from $h = 50\,\text{m}$ for $5\,\text{s}$ must preserve $\|\mathbf{q}\| = 1 \pm 10^{-10}$ and bounded terminal velocity $V_t \approx \sqrt{2 m g / (\rho S C_{D,90})}$.
6. **3-DOF vs 6-DOF Exact Parity:** With symmetric geometry, zero crosswind, and zero roll/yaw inputs, the 6-DOF and 3-DOF integrators must agree on $D_{\text{official}}$ and $t_{\text{air}}$ to within $< 0.01\,\text{m}$.
7. **Structural Spar Failure:** An $8.5\text{--}9.0\,\text{m}$ unbraced `cardboard_foam` ($M_{\text{ult,base}} = 380\,\text{N}\cdot\text{m}$) or `pvc_coroplast` ($550\,\text{N}\cdot\text{m}$) wing under an energetic pull-up/flare must exceed $\eta_{\text{load}} \ge 1.0$, trigger wing folding, and induce an uncommanded roll divergence; the same geometry with `aluminum_ripstop` ($3,200\,\text{N}\cdot\text{m}$) or `carbon_mylar` ($5,400\,\text{N}\cdot\text{m}$) must survive with $\eta_{\text{load}} < 0.6$.
8. **Record-Chaser Calibration Anchor (*The Chicken Whisperers*, Long Beach 2013 WR = $78.64\,\text{m}$ / $258\,\text{ft}$):** A lightweight ($m_{\text{tot}} \approx 95\text{--}115\,\text{kg}$) swept tailless flying wing ($b \approx 8.53\,\text{m}$ / $28\,\text{ft}$ modern rule, $S \approx 13\text{--}15\,\text{m}^2$, `reflex_flying_wing` airfoil, wingtip winglets $e \approx 0.95$, `crouched` armpit-hang pilot, clean `detachable_dolly` / `hand_carried` launch at $7.8\text{--}8.6\,\text{m/s}$) with `water_flare` must achieve **$65\text{--}85\,\text{m}$** ($215\text{--}280\,\text{ft}$). *(Physical energy note: while a $2\text{--}3\,\text{m/s}$ onshore headwind is essential to clear $V_{\text{stall}}$ at the ramp lip without dive-loss, steady headwind reduces ground-referenced glide ratio by $V_g / V_a$; consequently, matching the $78.64\,\text{m}$ record from Long Beach's $6.7\,\text{m}$ effective deck+cart launch height—rather than a taller $8.5\text{--}9.1\,\text{m}$ pier—relies on the realistic harbor pier-edge ridge updraft `pierUpdraftMs` $\approx +0.25\text{--}0.35\,\text{m/s}$ combined with winglet span efficiency and ground-effect water flare.)*
