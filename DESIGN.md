# Red Bull Flugtag Interactive Physics Simulator — Master Design & Architecture Blueprint

> **Status:** `VERIFIED PASS` (v1.1 Cross-Spec Reconciled · 0 Blockers · 0 Major Findings)  
> **Scope:** Executive engineering & product blueprint synthesizing real-world Flugtag data, 6-DOF/3-DOF flight dynamics, interactive UX/software architecture, and numerical calibration verification.

---

## Document Suite & Source of Truth

| Artifact | Path | Role |
| :--- | :--- | :--- |
| **Master Blueprint** | [`DESIGN.md`](./DESIGN.md) | Executive synthesis, canonical shared contract, verified scorecard, and build roadmap *(this document)* |
| **Real-World Reference** | [`docs/01-real-world-flugtag-data.md`](./docs/01-real-world-flugtag-data.md) | Official rulesets, pier geometry, historical flight records (73 citations), failure modes, human push biomechanics |
| **Physics & Flight Dynamics** | [`docs/02-aerodynamics-and-flight-dynamics.md`](./docs/02-aerodynamics-and-flight-dynamics.md) | Self-contained v1.1 6-DOF & 3-DOF equations of motion, low-$Re$ polars, tip-off contact, spar failure, hydrodynamics |
| **Architecture & UX Spec** | [`docs/03-simulator-architecture-and-ux.md`](./docs/03-simulator-architecture-and-ux.md) | Draft 2020-12 JSON Schema, 8 presets, push/wind/pilot controls, 3D viewport & forensics workbench, TypeScript interfaces |
| **Verification Report** | [`docs/04-verification-and-calibration-report.md`](./docs/04-verification-and-calibration-report.md) | Independent numerical verification results, audit closure matrix (`PASS`), and implementation notes |
| **Calibration Suite** | [`verify/calibration_check.py`](./verify/calibration_check.py) | Standalone Python 3.12 stdlib numerical verifier reproducing all benchmarks and invariants (`exit 0`) |

---

## 1. Product Vision & Core Loop

The **Red Bull Flugtag Interactive Physics Simulator** lets users design human-powered flying machines, configure push crews and coastal pier conditions, launch off a 6–10 m ramp into water, and diagnose or optimize every meter of flight.

- **Sub-3-Second Iteration Loop:** Pick a preset $\to$ adjust wingspan, CG, airfoil, material, or push crew $\to$ **LAUNCH** $\to$ inspect force vectors, stall shading, wing flex, and automated **"Why It Crashed" Forensics** $\to$ apply a 1-click fix or pin as a Ghost for A/B comparison.
- **Progressive Disclosure:**
  1. **Quick Build:** High-impact intuitive sliders (Preset, Wingspan, Wing Type, Material & Bracing, Pilot Posture, Pusher Count & Tier, Headwind).
  2. **Aero Engineer:** Full parametric geometry (taper, sweep, dihedral, incidence, washout, static reflex `trimDeg`, winglets, H/V-stab geometry, boom length, CG ballast, launch gear wheelbase/radius/snag).
  3. **Sandbox ("No Rules"):** Unlocks arbitrary spans, 1–8 pushers, extreme ramps/winds, and experimental configurations while tagging runs as `SANDBOX` to keep official-rule records pure.

---

## 2. Real-World Red Bull Flugtag Baseline (`01`)

### Official Rulesets Supported by the Live Compliance Validator
| `RulesetId` | Max Wingspan | Max Length | Max Height | Mass Limit | Team Limit | Key Safety Rules |
| :--- | :---: | :---: | :---: | :---: | :---: | :--- |
| `redbull_us_modern` *(Default)* | `8.53 m` (28 ft) | `6.10 m` (20 ft) | `3.05 m` (10 ft) | `181.4 kg` (400 lb) **incl. pilot** | 1 Pilot + ≤ 4 Pushers | Human power only; floats; open cockpit (unstrapped) |
| `redbull_us_classic` *(Pre-2013)* | `9.14 m` (30 ft) | `9.14 m` (30 ft) | `Uncapped` *(tall carts allowed)* | `204.1 kg` (450 lb) **incl. pilot** | 1 Pilot + ≤ 4 Pushers | Human power only; floats; open cockpit |
| `redbull_intl_eu_au` | `8.00 m` (26.2 ft) | `6.00 m` (19.7 ft) | `3.00 m` (9.8 ft) | `180.0 kg` **craft-only** | 1 Pilot + ≤ 4 Pushers | Human power only; buoyant/non-toxic |
| `sandbox` | Unlimited (`18 m`) | Unlimited (`9 m`) | Unlimited | Unlimited | 1–8 Pushers | Unlocks all caps; badges runs `SANDBOX` |

### Ramp, Wind & Human Pushing Reality
- **Launch Piers:** Deck height `6.0–9.14 m` (20–30 ft; Long Beach 2013 high-tide deck `6.1 m` + `0.6 m` cart $\approx 6.7\text{ m}$ effective; standard US pier `8.53 m` / 28 ft), deck length `24–31 m` (`~22 m` effective push run), width `6.0 m` default, sharp 90° drop-off lip.
- **World Record Benchmark:** *The Chicken Whisperers* (Long Beach, 2013) flew **78.64 m (258 ft)** in `~9–11 s` with a 28 ft (`8.53 m`) swept tailless flying wing with large wingtip winglets, `~98–110 kg` total mass, semi-crouched armpit-hang pilot, onshore sea breeze (`~2.5 m/s`), harbor ridge updraft (`+0.25–0.35 m/s`), and ground-effect flare.
- **Human Pushing Biomechanics:** Linear Morin–Samozino sprint force-velocity curves coupled with the pushers' own accelerated body mass (`78 kg/pusher`), pusher aero drag (`0.48 m²/pusher`), and Ringelmann coordination losses yield realistic 22 m lip speeds of **4.8–5.8 m/s** (casual/heavy), **6.4–7.2 m/s** (recreational), **7.6–8.4 m/s** (varsity/trained), **8.8–9.6 m/s** (Olympic-tier ultralight), and **2.8–3.6 m/s** (wood skids).

---

## 3. Verified Physics Core & Canonical Shared Contract (`02` v1.1)

### 3.1 Coordinate Frames & Three.js Renderer Adapter
- **World Frame $\mathcal{W}$ (Runway-Aligned NED):** Origin `(0, 0, 0)` at water level directly beneath the ramp exit lip on centerline; `+X_W` downrange, `+Y_W` starboard, `+Z_W` **down** (`altitudeM = -Z_W`).
- **Body Frame $\mathcal{B}$ (Aerospace FRD):** `+x_b` nose, `+y_b` right wing, `+z_b` belly; angular rates `[p, q, r]` = `+roll right`, `+pitch UP`, `+yaw right`.
- **Exact Right-Handed `NED → Three.js Y-up` Adapter ($\det C = +1$):**
  $$\mathbf{v}_{\text{gl}} = (X_W,\; -Z_W,\; Y_W), \qquad \mathbf{q}_{\text{gl}} = (q_x,\; -q_z,\; q_y,\; q_w)$$
  Craft meshes are authored locally with `+x_mesh` = nose (`+x_b`), `+y_mesh` = up (`-z_b`), `+z_mesh` = right wing (`+y_b`).

### 3.2 Key Physical Models
1. **Rigid-Body & Integrator:** 13-state quaternion 6-DOF RK4 at fixed `dt = 1/240 s` (with `4×` contact/splash sub-stepping) plus a bit-consistent 6-state 3-DOF longitudinal RK4 fast path at `dt = 1/120 s` for high-throughput parameter sweeps.
2. **Coupled Push Dynamics & $C^1$ Ramp-Lip Tip-Off:** Exact two-body transmitted hand force $F_{\text{hands}}$ coupling $m_{\text{eff}} = m_{\text{tot}} + S_{\text{rel}} N_p m_{\text{pusher}}$ and pusher aero drag; $C^1$-continuous multi-point wheel rollover at $X_{\text{trans}} = -R_w \sin(\text{slopeDeg})$ so overhanging gravity/normal moments naturally generate realistic Flugtag tip-off nose-dives; detachable dolly mass/CG conservation and optional `cartSnagFactor` impulse.
3. **Full-Envelope Low-$Re$ Aerodynamics ($Re \sim 1.5\times 10^5–1.5\times 10^6$):**
   - **8 Canonical `AirfoilId` Polars:** `clark_y`, `eppler_423`, `selig_s1223`, `naca_4412`, `naca_0012`, `reflex_flying_wing` ($C_{m0}=+0.028, C_{D0}=0.011, C_{L,\max}=1.60$), `rogallo_flex`, `flat_plate`.
   - **3D Stall-Angle Delay & Monotonic Viterna Blending:** $\alpha_{s,3D}^\pm = \alpha_{s,2D}^\pm + C_{L,\max,3D}^\pm / (\pi AR_{\text{eff}} e)$ with Viterna anchored to $0.88\min(|C_{L,\max,3D}|, |C_{L,\text{att}}(\alpha_{s,3D})|)$, guaranteeing strictly monotonic post-stall lift drop and zero NaN/Inf across $[-180^\circ, +180^\circ]$.
   - **Multi-Strip Panel Breakdown:** Swept/dihedral wing strips ($x_i, z_i$), Prandtl–Munk biplane/tandem interference, winglet Oswald $e$-boost (`+10–18%`, up to `0.95`), wing-to-tail downwash, V-tail ruddervators & cruciform tails, and bluff-body/pilot drag (`prone`, `crouched`, `seated`, `standing`).
4. **Ground Effect:** Wieselsberger/Hoerner $\phi_{\text{GE}}(h/b)$ blended over both ramp deck and water surface, capturing induced-drag reduction, lift-slope boost, and tail trim shift.
5. **Unified 5-Material Structural Spar Failure:**
   $$M_{\text{ult}} = M_{\text{ult,base}} \cdot k_{\text{brace}} \cdot s_{\text{reinf}} \cdot \frac{(t/c)}{0.12}$$
   - `M_ult,base`: `cardboard_foam` (**380**), `pvc_coroplast` (**550**), `wood_bamboo_mylar` (**1,800**), `aluminum_ripstop` (**3,200**), `carbon_mylar` (**5,400 N·m**).
   - `bracingType`: `none` ($k_{\text{brace}} = 1.0$), `wire` ($2.5$, $+2.5\text{ kg}$), `strut` ($3.2$, $+4.5\text{ kg}$). Exceeding 100% triggers a dynamic root-hinge wing-fold ODE and asymmetric lift collapse.
6. **Atmosphere, Pilot Autopilots & Hydrodynamics:** Humid-air density $\rho(T, RH, P)$, marine log wind shear ($z_0 = 0.001\text{ m}, z_{\text{ref}} = 10.0\text{ m}$), Dryden/OU gusts (`turbulenceSigmaMs`), optional harbor `pierUpdraftMs`, 5 canonical pilot modes (`hands_off`, `hold_target_aoa`, `optimal_glide`, `water_flare`, `manual`) using 1g-support wing-AoA PI+D control (`flare` below $\max(1.8\text{ m}, 0.38\,b)$), and multi-node splashdown scoring at first water contact ($Z_W \ge 0$).

### 3.3 Explicit Cross-Spec Sign & Implementation Notes (Zero-Ambiguity Checklist)
Implementers of `@flugtag/sim-core` must enforce these exact mappings verified in `04` §3:
1. **Static Reflex/Elevator Trim Sign (`trimDeg` $\to$ $\delta_{\text{trim}}$):** UI `trimDeg > 0` means *trailing-edge up / nose-up reflex*, whereas `02` §5.2 flap deflection $\delta > 0$ is *trailing-edge down*; map $\delta_{\text{trim}} = -\text{trimDeg} \cdot \frac{\pi}{180}$.
2. **Ramp Slope & Meteorological Wind Signs:** UI `slopeDeg > 0` (uphill) maps to $\gamma_{\text{ramp}} = -\text{slopeDeg}$; meteorological `windDirectionDeg` ($\psi_w = 0^\circ$ headwind, $90^\circ$ from starboard) maps to $W_{\text{head}} = V_w\cos\psi_w$ and $W_{\text{cross}} = -V_w\sin\psi_w$ ($W_{\text{cross}} > 0$ port $\to$ starboard $+Y_W$).
3. **Ramp Surface Baseline (`painted_wood_dry`):** Include `painted_wood_dry` (`k_shoe = 1.00, k_roll = 1.00, k_skid = 1.00`) alongside `wet_plywood`, `astro_turf`, and `smooth_aluminum` in `rampContact.ts`.
4. **Preset #1 Launch-Cradle Trim (`presets.ts`):** Set Preset #1 (*The Chicken Whisperers*) default launch-cradle incidence to **`incidenceDeg = +9.5°`** and **`trimDeg = +4.0°`** (reflecting the real 2013 nose-high launch dolly) so its out-of-the-box Long Beach launch reproduces **79.64 m (261.3 ft)**.

---

## 4. Interactive UX, Presets & Experimentation Workbench (`03` v1.1)

### 4.1 Curated Starting Presets (8 Flugtag Archetypes)
| # | Preset Name | Layout & Airfoil | Span / Area | Material & Bracing | Pilot & Gear | Airborne Mass | Calibrated Target Range |
| :-: | :--- | :--- | :---: | :---: | :---: | :---: | :--- |
| 1 | **The Chicken Whisperers** *(2013 WR)* | `flying_wing` · `reflex_flying_wing` (`+9.5°` inc, `+4.0°` trim, `0.95 m` winglets) | `8.53 m` / `14.07 m²` | `aluminum_ripstop` (`none`) | `crouched` · `detachable_dolly` | `98 kg` | **75–80 m** (Long Beach 6.7 m) / **84 m** (8.5 m pier) |
| 2 | **Breeze Rider** *(Rogallo)* | `monoplane` · `rogallo_flex` (`32°` sweep) | `8.40 m` / `11.55 m²` | `aluminum_ripstop` (`wire`) | `prone` · `hand_carried` | `100 kg` | **36–52 m** |
| 3 | **Barnstormer Biplane** | `biplane` · `clark_y` (equal dual wings) | `7.20 m` / `16.56 m²` | `wood_bamboo_mylar` (`strut`) | `seated` · `wheeled_cart` | `143 kg` | **24–38 m** (`36.5 m` verified) |
| 4 | **Stealth Manta** *(Swept Wing)* | `flying_wing` · `reflex_flying_wing` (`+2.0°` trim, `0.65 m` winglets) | `8.20 m` / `11.07 m²` | `wood_bamboo_mylar` (`none`) | `prone` · `detachable_dolly` | `104 kg` | **42–58 m** (CG-sensitive) |
| 5 | **Grand Piano / Flying Couch** | `monoplane` · `flat_plate` (high-drag novelty brick) | `3.80 m` / `4.18 m²` | `pvc_coroplast` (`none`) | `seated` · `wheeled_cart` (`2.2 m` wb) | `178 kg` | **5–15 m** (tip-off plunge) |
| 6 | **Featherweight Origami** | `monoplane` · `eppler_423` (fragility challenge) | `8.50 m` / `9.78 m²` | `cardboard_foam` (`none`) | `prone` · `detachable_dolly` | `83 kg` | **45–62 m** gentle / **~10 m SNAP!** hard push |
| 7 | **Tandem Dragonfly** | `tandem` · `clark_y` (`-3°` decalage) | `7.60 m` / `11.13 m²` | `aluminum_ripstop` (`none`) | `crouched` · `skids` | `116 kg` | **25–42 m** |
| 8 | **Carbon Albatross** *(T-Tail)* | `monoplane` · `selig_s1223` (`t_tail`, `AR=8.29`) | `8.50 m` / `8.71 m²` | `carbon_mylar` (`none`) | `prone` · `detachable_dolly` | `90 kg` | **63–75 m** (`64.7 m` verified) |

### 4.2 Viewport, Physics Overlays, Forensics & Batch Labs
- **3D/2.5D Viewport (Three.js WebGL2):** Parametric airfoil-lofted craft meshes updated in `< 2 ms` while dragging sliders, animated waterfront pier/windsock/buoys (including a glowing **78.64 m World Record Buoy**), animated push crew, and **5 cameras** (`chase`, `side_broadcast` 2.5D ortho, auto `0.25x` `ramp_lip_slomo`, `free_orbit`, `pilot_pov`).
- **6 Toggleable Real-Time Overlays:** 3D Force Vectors (Lift/Drag/Weight/Push/Tail), per-strip AoA/Stall wing coloring, Wingtip Vortex ribbons, Structural Wing Flex & Stress Heatmap (with dynamic spar-snap hinge animation), Ground-Effect shimmer, and CG/AC/Neutral Point X-Ray.
- **Scrubbable Telemetry & Automated Forensics ("Why It Crashed"):** Canvas2D (`uPlot`) synchronized charts (`Altitude vs Distance`, `Airspeed vs V_stall`, `AoA vs α_s,3D`, `L/D & Root Load %`) bi-directionally scrubbed with the 3D scene, paired with a 9-rule Forensics Engine (`RAMP_TIP_OFF_NOSE_DIVE`, `AFT_CG_PITCH_UP_STALL`, `INSUFFICIENT_LAUNCH_SPEED`, `WING_SPAR_OVERLOAD`, `ASYMMETRIC_ROLL_SPIN`, `HIGH_DRAG_BRICK`, `PREMATURE_FLARE_STALL`, `CART_SNAG_DRAG`, `CLEAN_OPTIMAL_GLIDE`) offering **1-click "Apply Fix & Re-Launch"** patches.
- **Experimentation Lab:**
  - **5-Slot Ghost A/B Comparison:** Synchronized translucent ghosts (toggle Lip-Exit Sync vs Push-Start Sync) + parameter/outcome Delta Matrix.
  - **2D Design-Space Sweep Heatmaps:** `10×10` to `40×40` grids across any 2 parameters (e.g., *Push Power vs Wingspan*, *CG Offset vs Incidence*), contour isolines, red spar-failure crosshatching, and **click-any-cell-to-fly**.
  - **Monte Carlo Wind & Launch Robustness (`N = 100–1000`):** Seeded wind/heading/gust/crew jitter distributions with `P10 / P50 / P90` stats, survival rate, histogram/CDF, and 1-click replay of extreme trial seeds.

---

## 5. Decoupled Software Architecture & Performance Budgets

```text
@flugtag/web (React 19 + Zustand + Tailwind + uPlot + Web Worker Pool)
   │  Immutable Config & Lab Jobs          ▲ 60Hz liveFrameBus (Zero React re-renders)
   ▼                                       │ Transferable Float32Array Sweep Chunks
@flugtag/sim-core (Pure Deterministic TS, Zero DOM, Xoshiro128**, 6-DOF 240Hz / 3-DOF 120Hz)
   │  NED/FRD SimState Snapshot
   ▼
@flugtag/renderer (Three.js WebGL2, coordAdapter.ts, Parametric Mesh Builder, Overlays, Ghosts)
```

| Subsystem | Hard Budget | Strategy |
| :--- | :---: | :--- |
| **Live Physics (6-DOF @ 240 Hz)** | `< 0.5 ms / frame` | Zero-GC scratch `Float64Array` math, `1°` polar LUTs, `ISimKernel` boundary for optional Rust/WASM drop-in |
| **3D Render (5 Ghosts + Overlays)** | `< 8.0 ms` (**60 FPS**) | `<= 120` draw calls, `<= 80k` tris, instanced buoys, GPU vertex flex/stall shader, zero React commits during flight |
| **Headless 2D Sweeps** | `>= 1,000 runs / sec` | `min(8, cores-1)` Web Workers, chunked work-stealing (16-run tiles), 3-DOF fast path (`4,000–6,000 runs/s`), Transferables |
| **Monte Carlo (`N = 100`)** | `< 250 ms` wall-clock | Parallel worker wave with monotonic `jobEpoch` instant cancellation |
| **Sharing & Persistence** | `~500 char` URL | Native `deflate-raw` + `base64url` shareable craft permalinks; Draft 2020-12 JSON Schema import/export; CSV telemetry |

---

## 6. Verified Numerical Calibration Scorecard (`04` v1.1 Final)

Direct output from `python3 /home/antigravity/flugtag-sim/verify/calibration_check.py` (exit `0`, zero blockers/majors):

| Test / Benchmark | v1.1 Verified Result | Real-World / Analytical Target | Verdict |
| :--- | :--- | :--- | :---: |
| **0A: Vacuum Ballistic Parity** | $D = 10.924772\,\text{m}$ (`err = 9.71e-6 m`, `E_err = 4.39e-15`) | $10.924781\,\text{m}$ (`<1e-4 m`) | **PASS** |
| **0B: All 8 Airfoils ($-180^\circ \to +180^\circ$)** | **0 NaN / 0 Inf**; **8/8 strictly monotonic stall drops** (`-0.036` to `-0.253`) | Smooth, monotonic, singularity-free | **PASS** |
| **0C: 50 m Extreme Tumble Drops** | **0 NaN / 0 Inf** (`+90°`, `-85°`, `+175°` inverted tumble) | Bounded, stable | **PASS** |
| **6: RK4 `dt` Convergence & Work-Energy** | `|240Hz-480Hz| = 0.0111 m` (79.6 m glide) & `0.0003 m` (tip-off); `W-E = 3.66e-13` | `<0.05 m`, `<1e-8` | **PASS** |
| **B1: Preset #1 *Chicken Whisperers* (WR)** | **79.64 m (261.3 ft), 9.22 s, L/D 11.82 (max 13.74)** from Long Beach `6.7 m`; **83.92 m** from `8.5 m` | **78.64 m (258 ft)** actual WR (`70–85 m`) | **PASS** |
| **B1b: Preset #8 *Carbon Albatross*** | **64.67 m (212.2 ft), 8.67 s, max L/D 12.64** (`8.5 m` pier) | `63–75 m` | **PASS** |
| **B2: Amateur Glider & *Barnstormer Biplane*** | **21.76–32.58 m** (amateur) · **36.54 m** (*Barnstormer Biplane*) | `24–38 m` | **PASS** |
| **B3: Preset #5 *Flying Couch* Brick** | **5.12–9.40 m** (`5.47 m` wood skids, `1.31–1.33 s`) | `5–15 m` ballistic/tip-off | **PASS** |
| **B4: Push Power (1–4 × 4 Tiers, Coupled)** | **5.22–8.75 m/s** (`14.29 m` stall-exit $\to$ `39.88 m` flyable) | `01` Table 5.4 (`4.8–9.6 m/s`) | **PASS** |
| **B5A: Ramp-Lip Tip-Off Nose-Dive** | `q_lip = -39.3 °/s`, `-80.5°` pitch, **8.28 m** vs **15.71 m** `hand_carried` | `q_lip ∈ [-1.5, -0.5] rad/s` | **PASS** |
| **B5B: Aft-CG Pitch-Up Stall & Flip** | `SM = -0.235` $\implies$ `+52.6°` pitch, `116.2°` AoA, **8.06 m** vs **32.58 m** stable | Divergence $>+45^\circ$, `<14 m` | **PASS** |
| **B5C: Structural Wing-Spar Snap (`8.5 m`)** | `cardboard_foam` (`142.2%`, **9.55 m**) & unbraced `pvc_coroplast` (`105.9%`, **54.77 m**) **SNAP**; wire-braced PVC (`37.9%`), wood (`28.4%`), Al (`15.9%`), carbon (`9.4%`) **SURVIVE (`66.3–68.5 m`)** | Fragile/PVC snap; braced/Al/C survive | **PASS** |

---

## 7. Phased Implementation Roadmap

1. **Phase 1 — Headless Physics Core & CI Calibration (`@flugtag/sim-core`):** Implement `CraftConfig`/`PushCrewConfig`/`EnvironmentConfig`, `massModel.ts`, 6-DOF & 3-DOF RK4 engines, 8 airfoils, 8 presets, and compliance validator. *Exit:* 100% parity with `calibration_check.py`, `0` NaNs across 1,000 stress configs, `>= 1,000 runs/s` headless throughput.
2. **Phase 2 — Parametric 3D Hangar & Live Flight (`@flugtag/renderer` + `@flugtag/web`):** Three.js waterfront + `coordAdapter.ts`, `< 2 ms` lofted airfoil mesh builder, Quick/Engineer Hangar UI, CG/NP mini-diagram, Compliance Badge + Sandbox toggle, Push Crew & Ramp/Weather panels, autopilots + manual control (`0.5x` assist + `ControlTape`). *Exit:* Locked `60 FPS` live flight; sub-3s Edit $\to$ Launch loop.
3. **Phase 3 — Physics Overlays, Scrubbable Telemetry & Forensics:** Force vectors, strip stall shader, structural wing flex & spar-snap hinge animation, vortex ribbons, ground-effect shimmer, auto `0.25x` Ramp-Lip Slow-Mo cam, synchronized `uPlot` charts, and 9-rule Forensics Engine with 1-click fixes. *Exit:* Bi-directional chart-to-3D scrubbing; every failure mode triggers its exact diagnosis.
4. **Phase 4 — Ghost Comparison, 2D Sweep Heatmaps & Monte Carlo Lab:** 5-slot Ghost manager + Delta Matrix, chunked Transferable `SweepWorkerPool`, interactive 2D heatmaps (contours, failure crosshatch, click-to-fly), and Monte Carlo `N = 100–1000` robustness lab with extreme-seed replay. *Exit:* 400-run sweep `< 0.5 s`, 100-run MC `< 0.25 s`, zero UI jank.
5. **Phase 5 — Audio, Shareable Permalinks & Production Hardening:** Procedural WebAudio (push sprint, airspeed wind, spar snap, splash), `base64url` shareable craft links, JSON/CSV import-export, SI/Imperial toggle, colorblind-safe Viridis palettes, and Lighthouse `>= 90` regression gates.
