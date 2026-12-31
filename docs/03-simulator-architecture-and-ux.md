# Red Bull Flugtag Interactive Physics Simulator — Software Architecture & UX Specification

> **Document Owner:** Simulator Systems Architect & UX/Product Designer  
> **Companion Documents:**  
> - `01-real-world-flugtag-data.md` — Real-world rules, ramp geometry, calibration benchmarks, and human pushing biomechanics  
> - `02-aerodynamics-and-flight-dynamics.md` — Exact 6-DOF/3-DOF equations of motion, low-Re airfoil polars, structural failure, and hydrodynamics  
> **Status:** Implementation-Ready Specification (v1.1 — Cross-Spec Reconciled with `01`, `02`, and `04`)

---

## Executive Summary & Design Philosophy

The **Red Bull Flugtag Interactive Physics Simulator** is a browser-native engineering sandbox and flight laboratory where users design human-powered flying contraptions, configure human push crews and waterfront launch conditions, and launch them off a 6–10 m pier into open water.

### Core UX & Product Pillars
1. **Immediate Fun, Uncompromising Physics ("Arcade Loop, Aerospace Core"):** A first-time user can pick a preset, drag a *Wingspan* or *Push Crew* slider, hit **LAUNCH**, and understand why their craft soared 75 m or nose-dived 9 m off the pier within 3 seconds. Power users can expand *Engineer Mode* to tune washout twist, airfoil polars, static margin, and run 1,600-point 2D parameter sweeps.
2. **Progressive Disclosure Across 3 Skill Tiers:**
   - **Quick Build (Default):** High-leverage intuitive controls (Preset, Wingspan, Wing Type, Material Tier, Pilot Posture, Pusher Count & Athletics, Wind).
   - **Aero Engineer:** Full parametric geometry (chord taper, sweep, dihedral, incidence, washout, static reflex/elevator trim, winglets, H/V-stab sizing, boom length, CG ballast slider, airfoil selection, launch cart wheelbase/radius/snag & release timing).
   - **Sandbox ("No Rules"):** Unlocks non-compliant dimensions, exotic launch speeds, extreme ramps/winds, and arbitrary mass/materials while visibly badging runs to protect official-rule benchmarks.
3. **See the Invisible Forces:** Aerodynamics becomes intuitive when rendered directly in 3D space—live lift/drag/weight/push vectors, wing-strip stall coloring, structural bend/stress heatmaps, wingtip vortex ribbons, ground-effect shimmer, and an automated **"Why It Crashed" Flight Forensics** card with one-click design fixes.
4. **Deterministic, Decoupled Engineering Core:** The physics engine (`@flugtag/sim-core`) is pure, deterministic, zero-DOM TypeScript backed by fixed-timestep RK4 integration, seedable PRNG streams, Struct-of-Arrays (SoA) telemetry buffers, and a multi-threaded Web Worker pool capable of **60 FPS live 3D simulation** and **1,000+ headless flights/second** for sweeps and Monte Carlo robustness analysis.

---

## 1. Craft Parametric Design System & Presets

### 1.1 Parametric Craft Data Model & JSON Schema

Every craft in the simulator is fully defined by a self-contained, versioned JSON document (`CraftConfig`). Structural mass, inertia tensor, aerodynamic center (AC), center of gravity (CG), neutral point (NP), static margin, and wing-root ultimate bending moment ($M_{\text{ult}}$) are **computed deterministically** from geometry + material tier + pilot + launch gear (with optional ballast/CG trim), preventing physically impossible "zero-mass giant carbon wings" unless Sandbox overrides are enabled.

Advanced geometric fields (e.g., `fuselage.planAreaM2`, `fuselage.volumeM3`, `launchGear.wheelRadiusM`, `launchGear.trackWidthM`) have deterministic archetype-based defaults in the UI so casual users never have to type them, while exposing every parameter required by `02-aerodynamics-and-flight-dynamics.md` with strict schema validation.

#### JSON Schema (Draft 2020-12)

```json
{
  "$schema": "https://json-schema.org/draft/2020-12/schema",
  "$id": "https://flugtag-sim.local/schemas/craft-config.v1.json",
  "title": "CraftConfig",
  "description": "Parametric configuration for a Red Bull Flugtag human-powered craft.",
  "type": "object",
  "additionalProperties": false,
  "required": [
    "schemaVersion",
    "id",
    "name",
    "wing",
    "tail",
    "fuselage",
    "structure",
    "pilot",
    "launchGear"
  ],
  "properties": {
    "schemaVersion": { "type": "integer", "const": 1 },
    "id": { "type": "string", "minLength": 1, "maxLength": 64 },
    "name": { "type": "string", "minLength": 1, "maxLength": 80 },
    "description": { "type": "string", "maxLength": 300 },
    "liveryColor": { "type": "string", "pattern": "^#[0-9A-Fa-f]{6}$" },

    "wing": {
      "type": "object",
      "additionalProperties": false,
      "required": [
        "layout",
        "spanM",
        "rootChordM",
        "tipChordM",
        "sweepDeg",
        "dihedralDeg",
        "incidenceDeg",
        "washoutDeg",
        "trimDeg",
        "airfoil",
        "aileronMaxDeg",
        "controlChordFraction",
        "wingletHeightM",
        "mountXOffsetM",
        "mountZOffsetM"
      ],
      "properties": {
        "layout": {
          "type": "string",
          "enum": ["monoplane", "biplane", "tandem", "flying_wing"]
        },
        "spanM": { "type": "number", "minimum": 1.5, "maximum": 18.0 },
        "rootChordM": { "type": "number", "minimum": 0.4, "maximum": 4.0 },
        "tipChordM": { "type": "number", "minimum": 0.15, "maximum": 3.5 },
        "sweepDeg": { "type": "number", "minimum": -15.0, "maximum": 45.0 },
        "dihedralDeg": { "type": "number", "minimum": -10.0, "maximum": 20.0 },
        "incidenceDeg": { "type": "number", "minimum": -5.0, "maximum": 18.0 },
        "washoutDeg": { "type": "number", "minimum": -10.0, "maximum": 5.0 },
        "trimDeg": {
          "type": "number",
          "minimum": -15.0,
          "maximum": 15.0,
          "description": "Static pitch/elevon reflex trim deflection (deg; positive = trailing-edge up / nose-up reflex)."
        },
        "airfoil": {
          "type": "string",
          "enum": [
            "clark_y",
            "eppler_423",
            "selig_s1223",
            "naca_4412",
            "naca_0012",
            "reflex_flying_wing",
            "rogallo_flex",
            "flat_plate"
          ]
        },
        "aileronMaxDeg": { "type": "number", "minimum": 0.0, "maximum": 35.0 },
        "controlChordFraction": {
          "type": "number",
          "minimum": 0.1,
          "maximum": 0.4,
          "description": "Flap/aileron/elevon chord ratio c_f/c (default 0.25)."
        },
        "wingletHeightM": {
          "type": "number",
          "minimum": 0.0,
          "maximum": 1.6,
          "description": "Wingtip vertical winglet height (0 = none; provides yaw stability and +10-18% Oswald efficiency boost)."
        },
        "mountXOffsetM": { "type": "number", "minimum": -2.0, "maximum": 2.0 },
        "mountZOffsetM": { "type": "number", "minimum": -0.5, "maximum": 2.2 },
        "secondaryWing": {
          "type": "object",
          "description": "Required when layout is 'biplane' or 'tandem'.",
          "additionalProperties": false,
          "required": ["spanRatio", "chordRatio", "gapM", "staggerM", "decalageDeg"],
          "properties": {
            "spanRatio": { "type": "number", "minimum": 0.4, "maximum": 1.2 },
            "chordRatio": { "type": "number", "minimum": 0.4, "maximum": 1.2 },
            "gapM": { "type": "number", "minimum": 0.0, "maximum": 2.5 },
            "staggerM": { "type": "number", "minimum": -3.5, "maximum": 3.5 },
            "decalageDeg": { "type": "number", "minimum": -8.0, "maximum": 8.0 }
          }
        }
      }
    },

    "tail": {
      "type": "object",
      "additionalProperties": false,
      "required": [
        "type",
        "hStabAreaM2",
        "hStabAspectRatio",
        "hStabIncidenceDeg",
        "hStabZOffsetM",
        "vStabAreaM2",
        "vStabAspectRatio",
        "boomLengthM",
        "elevatorMaxDeg",
        "rudderMaxDeg"
      ],
      "properties": {
        "type": {
          "type": "string",
          "enum": ["none", "conventional", "t_tail", "v_tail", "cruciform"]
        },
        "hStabAreaM2": { "type": "number", "minimum": 0.0, "maximum": 5.0 },
        "hStabAspectRatio": { "type": "number", "minimum": 1.5, "maximum": 8.0 },
        "hStabIncidenceDeg": { "type": "number", "minimum": -12.0, "maximum": 8.0 },
        "hStabZOffsetM": {
          "type": "number",
          "minimum": -1.0,
          "maximum": 2.0,
          "description": "Vertical height of horizontal tail above wing root plane (m; positive upward, e.g. +0.9 m for T-tail)."
        },
        "vStabAreaM2": { "type": "number", "minimum": 0.0, "maximum": 3.5 },
        "vStabAspectRatio": { "type": "number", "minimum": 0.8, "maximum": 5.0 },
        "boomLengthM": { "type": "number", "minimum": 0.0, "maximum": 6.0 },
        "elevatorMaxDeg": { "type": "number", "minimum": 0.0, "maximum": 35.0 },
        "rudderMaxDeg": { "type": "number", "minimum": 0.0, "maximum": 35.0 }
      }
    },

    "fuselage": {
      "type": "object",
      "additionalProperties": false,
      "required": [
        "archetype",
        "lengthM",
        "widthM",
        "heightM",
        "frontalAreaM2",
        "sideAreaM2",
        "planAreaM2",
        "volumeM3",
        "dragCoeffCd0",
        "bodyMassKg",
        "cgTrimOffsetM",
        "enclosedCockpit"
      ],
      "properties": {
        "archetype": {
          "type": "string",
          "enum": [
            "minimal_boom",
            "streamlined_pod",
            "open_truss",
            "novelty_couch",
            "novelty_piano",
            "novelty_bathtub",
            "novelty_custom"
          ]
        },
        "lengthM": { "type": "number", "minimum": 1.2, "maximum": 9.0 },
        "widthM": { "type": "number", "minimum": 0.12, "maximum": 3.0 },
        "heightM": { "type": "number", "minimum": 0.12, "maximum": 2.5 },
        "frontalAreaM2": { "type": "number", "minimum": 0.08, "maximum": 3.5 },
        "sideAreaM2": { "type": "number", "minimum": 0.2, "maximum": 6.0 },
        "planAreaM2": { "type": "number", "minimum": 0.15, "maximum": 8.0 },
        "volumeM3": { "type": "number", "minimum": 0.04, "maximum": 6.0 },
        "dragCoeffCd0": { "type": "number", "minimum": 0.06, "maximum": 1.6 },
        "dragCoeffCdY": { "type": "number", "minimum": 0.2, "maximum": 2.0 },
        "dragCoeffCdZ": { "type": "number", "minimum": 0.2, "maximum": 2.0 },
        "bodyMassKg": { "type": "number", "minimum": 0.0, "maximum": 180.0 },
        "cgTrimOffsetM": {
          "type": "number",
          "minimum": -1.0,
          "maximum": 1.0,
          "description": "Positive shifts CG forward toward nose; negative aft toward tail."
        },
        "enclosedCockpit": {
          "type": "boolean",
          "description": "Triggers Red Bull safety rule violation if true."
        }
      }
    },

    "structure": {
      "type": "object",
      "additionalProperties": false,
      "required": ["materialTier", "bracingType", "sparReinforcement"],
      "properties": {
        "materialTier": {
          "type": "string",
          "enum": [
            "cardboard_foam",
            "pvc_coroplast",
            "wood_bamboo_mylar",
            "aluminum_ripstop",
            "carbon_mylar"
          ]
        },
        "bracingType": {
          "type": "string",
          "enum": ["none", "wire", "strut"],
          "description": "Structural bracing multiplier k_brace: none=1.0, wire=2.5 (kingpost + wires, +2.5 kg), strut=3.2 (rigid struts, +4.5 kg)."
        },
        "sparReinforcement": {
          "type": "number",
          "minimum": 0.5,
          "maximum": 2.0,
          "description": "Multiplier s_reinf on spar cross-section (scales both spar mass and ultimate bending load)."
        }
      }
    },

    "pilot": {
      "type": "object",
      "additionalProperties": false,
      "required": ["position", "massKg", "pilotXOffsetM", "controlType"],
      "properties": {
        "position": {
          "type": "string",
          "enum": ["prone", "crouched", "seated", "standing"]
        },
        "massKg": { "type": "number", "minimum": 45.0, "maximum": 130.0 },
        "pilotXOffsetM": { "type": "number", "minimum": -1.5, "maximum": 1.5 },
        "controlType": {
          "type": "string",
          "enum": ["none", "weight_shift", "aero_surfaces", "hybrid"]
        }
      }
    },

    "launchGear": {
      "type": "object",
      "additionalProperties": false,
      "required": [
        "type",
        "wheelbaseM",
        "trackWidthM",
        "wheelRadiusM",
        "frontAxleXOffsetM",
        "gearHeightM",
        "gearMassKg",
        "rollingResistanceCrr",
        "detachesAtLip",
        "cartSnagFactor"
      ],
      "properties": {
        "type": {
          "type": "string",
          "enum": ["wheeled_cart", "skids", "detachable_dolly", "hand_carried"]
        },
        "wheelbaseM": { "type": "number", "minimum": 0.3, "maximum": 3.5 },
        "trackWidthM": { "type": "number", "minimum": 0.4, "maximum": 3.0 },
        "wheelRadiusM": { "type": "number", "minimum": 0.04, "maximum": 0.45 },
        "frontAxleXOffsetM": { "type": "number", "minimum": -0.5, "maximum": 2.5 },
        "gearHeightM": { "type": "number", "minimum": 0.1, "maximum": 1.8 },
        "gearMassKg": { "type": "number", "minimum": 0.0, "maximum": 60.0 },
        "rollingResistanceCrr": { "type": "number", "minimum": 0.005, "maximum": 0.45 },
        "detachesAtLip": { "type": "boolean" },
        "cartSnagFactor": {
          "type": "number",
          "minimum": 0.0,
          "maximum": 1.0,
          "description": "0.0 = clean lip release; >0 injects realistic cart-separation snag drag/pitch-down impulse (02 §2.3.5)."
        }
      }
    }
  }
}
```

### 1.2 Engineering Reference Tables (Material Tiers, Pilot Posture & Gear Defaults)

These parameter tables drive both the live **Craft Studio Mass/Strength Estimator** and the core physics engine (`02-aerodynamics-and-flight-dynamics.md`), keeping UI estimates and simulation dynamics 100% consistent.

#### Structural Material Tiers (Unified with `02` Table 5.1)

| `materialTier` | Display Name | Wing Areal Density ($\text{kg/m}^2$) | Spar Linear Mass ($\text{kg/m}$) | Boom Linear Mass ($\text{kg/m}$) | Flex Stiffness Factor ($EI/EI_{\text{ref}}$) | Base Unbraced Ultimate Moment $M_{\text{ult,base}}$ ($\text{N}\cdot\text{m}$)* | Buoyancy Margin | Typical Cost / Vibe |
| :--- | :--- | :---: | :---: | :---: | :---: | :---: | :---: | :--- |
| `cardboard_foam` | Cardboard & Pink EPS Foam | 1.15 | 0.45 | 0.40 | 0.25 | **380** | High (+) | Fragile garage build |
| `pvc_coroplast` | PVC Pipe & Coroplast | 2.60 | 1.25 | 1.10 | 0.55 | **550** | Moderate (+) | Heavy novelty / DIY |
| `wood_bamboo_mylar` | Spruce/Bamboo & Mylar | 1.65 | 0.85 | 0.80 | 1.00 | **1,800** | High (+) | Classic aero club |
| `aluminum_ripstop` | 6061 Aluminum Tube & Ripstop | 1.35 | 0.95 | 0.65 | 1.45 | **3,200** | Neutral (needs foam floats) | Hang glider grade |
| `carbon_mylar` | Carbon Fiber Spar & Mylar | 0.85 | 0.55 | 0.35 | 2.60 | **5,400** | High (+) | Record-chaser aerospace |

*\*Unified Root Bending Strength Formula (identical to `02` §5.3):*
$$M_{\text{ult}} = M_{\text{ult,base}} \cdot k_{\text{brace}} \cdot s_{\text{reinf}} \cdot \frac{(t/c)}{0.12}, \qquad k_{\text{brace}} = \begin{cases} 1.0 & \text{bracingType = 'none' (unbraced cantilever)} \\ 2.5 & \text{bracingType = 'wire' (kingpost + flying wires, }+2.5\text{ kg)} \\ 3.2 & \text{bracingType = 'strut' (rigid compression struts, }+4.5\text{ kg)} \end{cases}$$

#### Pilot Posture Drag & Control Characteristics

| `position` | Effective Pilot $C_D A$ ($\text{m}^2$) | Vertical CG Offset ($\text{m}$, up from datum) | Weight-Shift Pitch Authority | Notes |
| :--- | :---: | :---: | :---: | :--- |
| `prone` | `0.18` | `0.00` | High (`±0.28 m` shift) | Hang-glider / record-chaser optimal |
| `crouched` | `0.38` | `+0.25` | Moderate (`±0.18 m` shift) | Semi-crouched / armpit-hang (*Chicken Whisperers*, open cockpits) |
| `seated` | `0.52` | `+0.35` | Low (`±0.10 m` shift) | Biplanes, couches, novelty chairs |
| `standing` | `0.85` | `+0.65` | Minimal (`±0.08 m` shift) | Maximum drag; high CG increases tip-off pitch inertia |

#### Launch Gear Friction & Separation Profiles

| `launchGear.type` | Default $C_{rr}$ / $\mu$ | Default Mass ($\text{kg}$) | Default `wheelRadiusM` / `trackWidthM` | Detaches at Lip? | Ramp-Lip Tip-Off Behavior |
| :--- | :---: | :---: | :---: | :---: | :--- |
| `hand_carried` | `0.00` (pilot/crew sprint) | `0.0` | `0.05 m / 0.8 m` (nominal) | N/A | Zero rolling friction; pilot carries wing (feasible when craft mass `< 38 kg`); zero wheelbase overhang tip-off |
| `detachable_dolly` | `0.012` (pneumatic bicycle/cart) | `12.0` | `0.20 m / 1.4 m` | `true` | Dolly brakes or drops cleanly at lip (`cartSnagFactor = 0.0` default); craft flies free without cart drag/weight |
| `wheeled_cart` | `0.025` (caster/scooter wheels) | `22.0` | `0.10 m / 1.5 m` | `false` | Stays attached in flight; long wheelbase creates severe nose-down pitch torque as front wheels clear the lip |
| `skids` | `0.30` (bare/waxed wood skids) | `8.0` | `0.05 m / 1.2 m` | `false` | High launch drag requiring strong push crew, but low aero drag in flight |

---

### 1.3 Curated Starting Presets (8 Flugtag Archetypes)

All presets are calibrated against real-world Flugtag flights (`01-real-world-flugtag-data.md` & `04-verification-and-calibration-report.md`). Seven are 100% compliant with **US Modern Red Bull Rules** (`<= 8.53 m` span, `<= 181.4 kg` total mass); presets span every aerodynamic regime and failure mode.

| # | Preset Name | Layout & Airfoil | Span / Root–Tip Chord | Tail / Winglets & Boom | Fuselage / Body | Material Tier & Bracing | Pilot & Mass | Launch Gear | Craft / Airborne Total Mass | Target Glide ($L/D$) & Expected Range* | Learning Purpose |
| :-: | :--- | :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :--- |
| 1 | **The Chicken Whisperers** *(2013 World Record)* | `flying_wing` · `reflex_flying_wing` · `20°` sweep, `+3.0°` inc, `-4.5°` washout, `+2.5°` `trimDeg` | `8.53 m` (28 ft) · `2.25 / 1.05 m` ($S=14.07\text{ m}^2$, $AR=5.17$) | `none` · large wingtip winglets (`wingletHeightM: 0.95 m`, $e \approx 0.95$) | `minimal_boom` (`Cd0=0.14`, `3 kg` nose fairing) | `aluminum_ripstop` (foam/balsa/Al/Mylar composite, `none`, `spar: 1.1`) | `crouched` (armpit-hang) · `68 kg` · `hybrid` | `detachable_dolly` (`12 kg`, `0.6 m` cart, detaches) | `30 kg` / `98 kg` (airborne; `110 kg` launch) | $L/D \approx 11–13.3$ · **65–81 m** (Long Beach 6.7 m w/ breeze+updraft) / **~85 m** (8.5 m pier) | Authentic 2013 Long Beach WR (78.64 m); demonstrates swept reflex stability, winglets, harbor updraft & ground-effect flare |
| 2 | **Breeze Rider** *(Rogallo Hang Glider)* | `monoplane` · `rogallo_flex` · `32°` sweep, `+6°` inc, `-5°` washout, `+1.5°` `trimDeg` | `8.40 m` · `2.40 / 0.35 m` ($S=11.55\text{ m}^2$, $AR=6.11$) | `none` (tailless flexible reflex) | `minimal_boom` (`Cd0=0.15`, `2 kg`) | `aluminum_ripstop` (`wire`, `spar: 1.0`) | `prone` · `72 kg` · `weight_shift` | `hand_carried` (`0 kg`) | `28 kg` / `100 kg` | $L/D \approx 8–10$ · **36–52 m** | Gentle stall, intuitive weight-shift flying, zero cart tip-off |
| 3 | **Barnstormer Biplane** *(Classic Dual-Wing)* | `biplane` · `clark_y` · `spanRatio: 1.0`, `chordRatio: 1.0`, gap `1.35 m`, stagger `+0.35 m`, decalage `-1.5°` | `7.20 m` · `1.15 / 1.15 m` (2 equal wings, $S_{\text{tot}}=16.56\text{ m}^2$) | `conventional` · H: `1.80 m²`, V: `0.95 m²` · `3.1 m` boom (`2.5 kg`) | `open_truss` (`Cd0=0.45`, `12 kg`) | `wood_bamboo_mylar` (`strut`, `spar: 1.0`) | `seated` · `75 kg` · `aero_surfaces` | `wheeled_cart` (`16 kg`, fixed) | `68 kg` / `143 kg` | $L/D \approx 5.5–7$ · **24–38 m** | Huge dual-wing area lifts off slowly; demonstrates Prandtl–Munk biplane interference & fixed-cart drag |
| 4 | **Stealth Manta** *(Composite Swept Wing)* | `flying_wing` · `reflex_flying_wing` · `22°` sweep, `-5.5°` washout, `4°` dihedral, `+2.0°` `trimDeg` | `8.20 m` · `1.95 / 0.75 m` ($S=11.07\text{ m}^2$, $AR=6.07$) | `none` · winglets (`wingletHeightM: 0.65 m`, V `0.55 m²`) | `streamlined_pod` (`Cd0=0.18`, `8 kg`) | `wood_bamboo_mylar` (`none`, `spar: 1.2`) | `prone` · `70 kg` · `aero_surfaces` | `detachable_dolly` (`12 kg`, detaches) | `34 kg` / `104 kg` (airborne) | $L/D \approx 10–12$ · **42–58 m** | Sensitive pitch stability; shifting CG aft by `12 cm` triggers dramatic pitch-up stall & tumble |
| 5 | **Grand Piano / Flying Couch** *(Novelty Brick)* | `monoplane` · `flat_plate` · `+2°` inc, `0°` dihedral | `3.80 m` · `1.10 / 1.10 m` ($S=4.18\text{ m}^2$, $AR=3.45$) | `conventional` · H: `0.60 m²`, V: `0.40 m²` · `1.8 m` boom (`2.0 kg`) | `novelty_couch` (`Cd0=1.18`, $A_f=1.85\text{ m}^2$, `68 kg`) | `pvc_coroplast` (`none`, `spar: 1.1`) | `seated` · `82 kg` · `none` | `wheeled_cart` (`24 kg`, `2.2 m` wheelbase, fixed) | `96 kg` / `178 kg` | $L/D \approx 1.2–1.8$ · **6–15 m** | Comical Flugtag classic; showcases ramp-lip tip-off nose-dive & near-ballistic plunge |
| 6 | **Featherweight Origami** *(Foam Fragility Challenge)* | `monoplane` · `eppler_423` · `+5°` inc, `2°` dihedral | `8.50 m` · `1.45 / 0.85 m` ($S=9.78\text{ m}^2$, $AR=7.39$) | `conventional` · H: `1.10 m²`, V: `0.55 m²` · `3.4 m` boom (`1.4 kg`) | `minimal_boom` (`Cd0=0.16`, `2 kg`) | `cardboard_foam` (`none`, `spar: 1.0`, $M_{\text{ult}}\approx 440\text{ N}\cdot\text{m}$) | `prone` · `64 kg` · `aero_surfaces` | `detachable_dolly` (`10 kg`, detaches) | `19 kg` / `83 kg` (airborne) | $L/D \approx 11–13$ · **45–62 m** *(or 9–14 m snap!)* | **Engineering challenge:** gentle varsity push flies 50+ m; Olympic push or abrupt flare snaps the foam spar mid-air (`>100%` load)! |
| 7 | **Tandem Dragonfly** *(Dual-Wing Tandem)* | `tandem` · `clark_y` · `spanRatio: 0.85`, `chordRatio: 0.85`, `stagger: -2.4 m`, `gap: 0.25 m`, `decalage: -3.0°` | `7.60 m` · `0.95 / 0.75 m` (front $6.46\text{ m}^2$, rear $4.67\text{ m}^2$, $S_{\text{tot}}=11.13\text{ m}^2$) | `conventional` (V-fin only: H `0 m²`, V `0.85 m²`) | `open_truss` (`Cd0=0.32`, `10 kg`) | `aluminum_ripstop` (`none`, `spar: 1.0`) | `crouched` · `72 kg` · `aero_surfaces` | `skids` (`8 kg`, fixed) | `44 kg` / `116 kg` | $L/D \approx 7–9$ · **25–42 m** | Showcases stall-resistant front-wing-first pitch recovery and high wood-skid launch friction trade-offs |
| 8 | **Carbon Albatross** *(T-Tail Sailplane)* | `monoplane` · `selig_s1223` · `+4.5°` inc, `-2°` washout, `3°` dihedral | `8.50 m` · `1.35 / 0.70 m` ($S=8.71\text{ m}^2$, $AR=8.29$) | `t_tail` · H: `1.15 m²` (`-2°`, `hStabZOffsetM: 0.95 m`), V: `0.65 m²` · `3.6 m` boom (`1.3 kg`) | `minimal_boom` (`Cd0=0.12`, `4.5 kg` fairing + hardware `3.2 kg`) | `carbon_mylar` (`none`, `spar: 1.15`) | `prone` · `66 kg` · `hybrid` | `detachable_dolly` (`10 kg`, detaches) | `24 kg` / `90 kg` (airborne) | $L/D \approx 12.5–14$ · **63–75 m** (8.5 m pier) | High-AR tailed sailplane alternative to Preset #1; demonstrates clean high-lift low-Re aerodynamics and tall T-tail damping |

*\*Expected range assumes standard 8.5 m pier, 4 trained pushers, 2 m/s headwind, `water_flare` autopilot unless venue conditions are noted.*

---

### 1.4 Red Bull Rule-Compliance Validator & "Sandbox / No Rules" Toggle

A pure validator function (`validateCompliance`) runs synchronously on every slider tick (< 0.05 ms) and drives a prominent **Compliance Badge** in the top bar.

#### Supported Rulesets

| `RulesetId` | Max Wingspan | Max Length | Max Height | Weight Limit | Crew Limit | Special Constraints |
| :--- | :---: | :---: | :---: | :---: | :---: | :--- |
| `redbull_us_modern` *(Default)* | `8.53 m` (28 ft) | `6.10 m` (20 ft) | `3.05 m` (10 ft) | `181.4 kg` (400 lb) **incl. pilot** | 1 Pilot + ≤ 4 Pushers | Human-powered only; positive buoyancy; open cockpit (`enclosedCockpit === false`) |
| `redbull_us_classic` *(Pre-2013 Legacy)* | `9.14 m` (30 ft) | `9.14 m` (30 ft; city var. `6.1–9.1 m`) | `Uncapped` *(5.5 m tall carts historically allowed)* | `204.1 kg` (450 lb) **incl. pilot** | 1 Pilot + ≤ 4 Pushers | Human-powered only; positive buoyancy; open cockpit |
| `redbull_intl_eu_au` | `8.00 m` (26.2 ft) | `6.00 m` (19.7 ft) | `3.00 m` (9.8 ft) | `180.0 kg` **craft-only** (excl. pilot) | 1 Pilot + ≤ 4 Pushers | Human-powered only; environmentally safe / buoyant |
| `sandbox` | Unlimited (`18 m`) | Unlimited (`9 m`) | Unlimited | Unlimited | 1–8 Pushers + Boost | Disables rule gates; tags flights/exports as `SANDBOX` |

#### Compliance Badge UX States
- **Green Pill (`OFFICIAL LEGAL`):** All hard rules pass. Hover/click opens a crisp checklist showing margins (e.g., `Span: 8.53 / 8.53 m`, `Total Mass: 110 / 181.4 kg`).
- **Red Pill (`RULE VIOLATION (2)`):** Appears if user edits a value past official limits while in an official ruleset. Clicking highlights the offending sliders in red with a one-click **"Clamp to Legal"** button OR **"Switch to Sandbox Mode"** button.
- **Amber Pill (`SANDBOX · NO RULES`):** Clear visual mode toggle in the top toolbar. Unlocks extended slider bounds (e.g., 18 m span, 25 m ramp height, 8 Olympic pushers, custom $C_{D0}$ overrides) while preventing sandbox runs from overwriting official-ruleset Personal Bests.

---

## 2. Pushing Power & Launch Environment Controls

### 2.1 Interactive Push-Crew Configurator

Launch velocity at the ramp lip is often the #1 bottleneck in real Flugtag flights. The Push-Crew panel uses the exact **coupled pusher-inertia Morin–Samozino/Hill force-velocity model** from `01` §5 and `02` §2.2 ($m_{\text{eff}} = m_{\text{tot}} + N_p m_{\text{pusher}}$ plus pusher aerodynamic drag while hands remain on the craft).

#### Crew Archetypes & Biomechanical Parameters (Unified with `02` Table 2.1)

| `archetype` | Label | Peak Static Force / Pusher $F_0$ ($\text{N}$) | Unloaded Sprint Max $v_{\max}$ ($\text{m/s}$) | Skill Sync `crewSkillSync` ($s_{\text{sync}} \in [0,1]$)* | Fatigue Constant `fatigueTauS` ($\tau_f$, s) | Typical 4-Pusher Lip Speed (100–115 kg craft, 22 m run) |
| :--- | :--- | :---: | :---: | :---: | :---: | :---: |
| `office_amateurs` | Office Crew (Casual) | `420 N` | `6.5 m/s` | `0.25` ($\eta_{\text{coord}} \approx 0.77$) | `8.5 s` | `~5.3–5.8 m/s` |
| `club_runners` | Weekend Athletes | `540 N` | `7.8 m/s` | `0.50` ($\eta_{\text{coord}} \approx 0.84$) | `11.0 s` | `~6.4–7.0 m/s` |
| `varsity_athletes` | Varsity Track / Rugby | `680 N` | `9.0 m/s` | `0.78` ($\eta_{\text{coord}} \approx 0.90$) | `13.5 s` | `~7.5–8.2 m/s` |
| `olympic_sprinters` | Olympic Bobsled Push | `850 N` | `10.4 m/s` | `0.95` ($\eta_{\text{coord}} \approx 0.95$) | `16.0 s` | `~8.6–9.3 m/s` |
| `custom` | Custom Force-Velocity | `200–1000 N` slider | `4.5–11.5 m/s` slider | `0.00–1.00` slider | `6.0–25.0 s` slider | User-defined |

*\*`crewSkillSync` ($s_{\text{sync}}$) maps directly into `02` §2.2's Ringelmann multi-pusher coordination efficiency $\eta_{\text{coord}}(N_p, s_{\text{sync}})$.*

#### Push-Crew Controls & Mechanics
1. **Pusher Count (`1–5` official; `1–8` sandbox):** Visual stick-athlete icons appear immediately behind the craft on the 3D ramp deck. *(Note: Under Red Bull rules, 5 active pushers is legal only when `launchGear.type === 'hand_carried'` where the pilot + 4 ground crew all sprint; otherwise max 4 pushers + 1 seated/prone/crouched pilot).*
2. **Crew Coordination (`crewSkillSync`, `0.0–1.0`) & Biomechanics (Engineer Mode):**
   - Low `crewSkillSync` reduces effective longitudinal push force via Ringelmann loss $\eta_{\text{coord}}$ AND injects a deterministic seeded lateral/yaw torque perturbation during the push so uncoordinated crews risk drifting crooked off the lip.
   - Engineer Mode exposes `pusherMassKg` (default `78 kg`), `hillCurvature` ($a_H$, default `0.0` linear Morin–Samozino matching `01` §5.1, tunable `0.0–0.25`), and `handleOffsetM` (push application point $\mathbf{r}_{\text{push},b}$ affecting deck pitching moment).
3. **Launch Release & Lip Technique:**
   - `releaseDistanceBeforeLipM` (`0.0 m` to `3.0 m`): Distance before the pier edge where pushers let go / brake to avoid falling off. Releasing early (`2.5 m`) costs `~0.5–1.0 m/s` of exit speed; releasing right at the lip (`0.2 m`) maximizes speed.
   - `dollyReleaseMode`: `'auto_at_lip' | 'early_braked' | 'manual_trigger'`.
   - `lipHeaveImpulse`: Toggle for an upward/forward final push heave at the edge (modeled as a bounded hand impulse in `02` §2.2: meaningful `+0.25–0.35 m/s` boost on light `< 40 kg` hand-carried wings, negligible on heavy novelty bricks).
4. **Runway Approach Length (`runwayApproachM`):** Slider from `8.0 m` up to `ramp.lengthM` (default `22.0 m` effective run), visualizing the starting chalk line on the 3D deck.
5. **Pre-Launch Speed Margin Gauge (Live Feedback):**
   - Runs a fast 1D coupled-inertia ramp acceleration integration in real time (< 0.1 ms) as sliders move, displaying:
     - **Predicted Lip Speed ($V_{\text{exit}}$):** e.g., `7.9 m/s (28.4 km/h)`
     - **Craft Stall Speed ($V_{\text{stall}}$):** e.g., `8.7 m/s (31.3 km/h)`
     - **Airspeed Margin (incl. Headwind):** `+1.7 m/s (FLYABLE)` in green, `±0.5 m/s (MARGINAL)` in amber, or `< 0 m/s (STALL / BALLISTIC DROP)` in red.

---

### 2.2 Ramp & Waterfront Environment Configurator

#### Venue Presets
- **Long Beach 2013 (World Record Venue):** `6.7 m` (22 ft) effective pier height (`6.1 m` high-tide deck + `0.6 m` cart), `30.0 m` deck (`6.0 m` width), `0°` flat lip, `2.5 m/s` onshore headwind, `+0.30 m/s` harbor ridge updraft (`pierUpdraftMs`), `22 °C`.
- **Standard US 28-ft Pier:** `8.53 m` (28 ft) height, `30.5 m` (100 ft) deck (`6.0 m` width), `0°` lip, `1.5 m/s` headwind, `+0.10 m/s` ridge updraft, `20 °C`.
- **Minneapolis Riverfront (22-ft):** `6.7 m` height, `24.0 m` deck (`6.0 m` width), `0°` lip, `3.0 m/s` gusty crosswind (`35°`), `0.0 m/s` updraft, `24 °C`.
- **Vienna Danube Classic:** `8.0 m` height, `28.0 m` deck (`6.0 m` width), `0°` lip, `2.0 m/s` headwind, `+0.15 m/s` updraft, `18 °C`.

#### Tunable Parameters & Canonical Sign Conventions
- **Ramp Geometry:**
  - `heightM`: `6.0–10.0 m` official (`3.0–25.0 m` sandbox)
  - `lengthM`: `20.0–35.0 m` official (`10.0–60.0 m` sandbox)
  - `widthM`: `6.0 m` default (`4.0–9.5 m`, matching `01` §2.1 & `02` §2.1, visualized with safety edge stripes)
  - `slopeDeg`: `-3.0°` (downhill assist) to `+5.0°` (uphill). **Physics Sign Contract:** UI `slopeDeg > 0` means uphill, so `02`'s downhill ramp angle maps explicitly via $\gamma_{\text{ramp}} = -\text{slopeDeg}$.
  - `lipKickerDeg`: `0.0°` (standard flat pier) to `+12.0°` (ski-jump kicker lip — sandbox/custom experiment)
  - `surface`: `painted_wood_dry` ($1.0\times C_{rr}$, traction `1.0x`), `wet_plywood` ($1.15\times C_{rr}$, pusher traction `0.82x`), `astro_turf` ($1.45\times C_{rr}$, traction `1.05x`), `smooth_aluminum` ($0.80\times C_{rr}$, traction `0.78x`).
- **Atmosphere & Wind (Aligned with `02` §6):**
  - `windSpeedMs`: `0.0–12.0 m/s` (`0–25 m/s` sandbox) measured at standard meteorological reference height `z_ref = 10.0 m` above water.
  - `windDirectionDeg` ($\psi_w$): Interactive **360° Meteorological Wind Compass Dial** (`0°` = pure headwind blowing *from* ahead toward the ramp, `90°` = crosswind blowing *from* starboard, `180°` = tailwind, `270°` = crosswind *from* port), visually synced with an animated windsock at the pier lip! **Physics Sign Contract (NED World Frame):**
    $$W_{\text{head}} = V_w \cos\psi_w, \qquad W_{\text{cross}} = -V_w \sin\psi_w \quad (\text{where } W_{\text{cross}} > 0 \text{ blows port}\to\text{starboard } +Y_W)$$
  - `turbulenceSigmaMs`: Dimensional Dryden/OU gust RMS intensity $\sigma_u$ (`0.0` calm, `0.35 m/s` light, `0.85 m/s` moderate, `1.50 m/s` gusty).
  - `pierUpdraftMs`: Optional harbor/pier-edge onshore ridge updraft (`0.0–0.6 m/s`, default `0.0` calm or `+0.25–0.35 m/s` in coastal headwind presets).
  - `windShearEnabled`: Toggle for logarithmic marine vertical wind profile above water surface (`z_0 = 0.001 m`, `z_ref = 10.0 m` matching `02` §6.2).
  - `temperatureC` (`0–40 °C`), `relativeHumidity` (`0.0–1.0`, default `0.65`), and `barometricPressurePa` (default `101325 Pa`), driving humid-air density $\rho$ live in `02` §6.1.

---

### 2.3 Pilot Flight Modes (Automated & Interactive Manual)

Users can toggle between **Deterministic Autopilot Strategies** (essential for fair A/B design comparisons and parameter sweeps) and **Interactive Real-Time Manual Control** (for hands-on fun and testing pilot skill).

#### 1. Automated Flight Strategies (`PilotFlightMode`)
| Mode ID | Display Name | Control Law Summary (Aligned with `02` §5.2.3) | Best Used For |
| :--- | :--- | :--- | :--- |
| `hands_off` | Hands-Off (Free Flight) | Zero elevator/aileron/weight-shift input ($\delta_e = 0, \delta_a = 0$, static `trimDeg` only). | Testing pure inherent static & dynamic stability and ramp-lip tip-off behavior. |
| `hold_target_aoa` | Hold Target AoA | PI+D pitch controller driving **wing AoA** $\alpha_w = \alpha_{\text{body}} + \bar{\iota}_w \to \alpha_{\text{target}}$ (user slider `0°–18°`, default `8.0°`) + roll-leveling ($\phi \to 0^\circ$). | Exploring lift-curve trade-offs and finding the exact 3D stall boundary. |
| `optimal_glide` | Optimal Glide Controller | Tracks wing AoA $\alpha_w$ using a **1g-support floor** $\alpha_{\text{cmd}} = \operatorname{clamp}(\max(\alpha_{(L/D)\max}, \alpha_{1g}(V_a)),\; \alpha_{(L/D)\max},\; 0.82\,\alpha_{s,3D})$ with PI+D trim control and roll-leveling—preventing low-pier launches from diving into the water when $V_{\text{lip}} < V_{(L/D)\max}$. | Fair A/B design comparisons and 2D parameter sweeps without pilot-skill noise. |
| `water_flare` | Pro Glide + Water Flare | Runs `optimal_glide` until altitude $h < \max(1.8\text{ m}, 0.38 \cdot b)$ (ground-effect cushion), then smoothly ramps target $\alpha_w$ toward `0.88 * alpha_{s,3D}` to convert excess kinetic energy into extra floating distance before splashdown. | Maximizing world-record distance (mimicking the Chicken Whisperers' ground-effect skim!). |

#### 2. Interactive Real-Time Manual Pilot Control
- **Seamless Takeover:** Users can launch directly in `manual` mode OR press any flight key mid-flight during an autopilot run to immediately take manual control (`MANUAL OVERRIDE` badge flashes).
- **Input Bindings:**
  - `S` / `↓` (Pull back / Pitch UP / Shift weight aft) and `W` / `↑` (Push forward / Pitch DOWN / Shift weight forward) — includes an **"Invert Pitch" toggle** (default: Flight-Sim `S/↓` = Pitch Up, with arcade toggle).
  - `A` / `←` and `D` / `→`: Roll / Bank left & right (ailerons or weight shift; coupled yaw if rudder-equipped).
  - `Space`: During ramp run = optional manual dolly brake/release; in flight = hold to engage **Flare Assist**.
  - **Gamepad API & Touch Virtual Stick:** Native analog axis support for smooth pitch/roll; on touch devices, a translucent bottom-right thumbstick appears only during active manual flight.
- **Flight Assist Slow-Mo (`0.5x` / `0.75x` / `1.0x`):** Since real Flugtag flights last only 2–10 seconds, a `0.5x` simulation-speed toggle lets manual pilots actually react to ramp tip-off and wind gusts without arcade-ifying the physics.
- **Deterministic Input Recording:** Manual control inputs are quantized to the simulation step (`step`, `input: { pitchCmd, rollCmd, yawCmd, releaseTrigger }`) and stored as a lightweight `ControlTapeEvent[]`. Any manual flight can therefore be replayed identically, pinned as a Ghost, or exported in JSON!

---

## 3. Experimentation, Testing & Analysis Workbench

### 3.1 Workspace Layout & Navigation Architecture

The interface uses a **single-viewport studio architecture** with zero disruptive page reloads, organized into three top-level tabs sharing the same live simulation state:

```text
+---------------------------------------------------------------------------------------------------+
| [FLUGTAG SIM]  Preset: [Chicken Whisperer v]  Rules: [US Modern: OFFICIAL LEGAL]  [Sandbox: OFF] |
| Tabs: [ 1. Hangar & Flight ]  [ 2. Comparison & Sweeps Lab ]  [ 3. Share / JSON ]    [? Help]    |
+---------------------------------+-----------------------------------------------------------------+
| LEFT INSPECTOR (340px, tabbed)  | MAIN 3D / 2.5D VIEWPORT (Flex 1)                                |
| [Craft] [Crew] [Ramp/Wind]      | +-------------------------------------------------------------+ |
|                                 | | HUD TOP: Dist 74.2 m (243 ft) | Air 7.8s | V_lip 8.9 m/s | | |
| - Tier: (Quick | Engineer)      | |          L/D 13.4 | Load 64% | vs WR -4.4 m               | |
| - Wing Layout, Span, Airfoil    | +-------------------------------------------------------------+ |
| - CG vs NP Mini-Diagram (SVG)   |                                                                 |
| - Material Tier & Wire Bracing  |     [ 3D Waterfront Scene: Pier, Animated Crew, Parametric     |
| - Pilot Posture & Mass          |       Craft, Distance Buoys, Force Vectors, Vortex Trails ]    |
| - Launch Gear & Wheelbase       |                                                                 |
|                                 | Cam: [Chase][Side][Lip SloMo][Orbit]  Overlays: [Vec][AoA][Flex]|
| +-----------------------------+ |                                                                 |
| | Pre-Launch Check:           | | [ > LAUNCH ]  [ || ]  [0.25x|0.5x|1x]  [+ Pin Ghost (2/5)]      |
| | Mass: 92 kg | Margin: +14%  | | Timeline: 0.0s ======|=======================o 8.2s (Splash!)   |
| | V_lip 8.9 vs V_stall 6.4m/s | +-----------------------------------------------------------------+
| | [    LAUNCH FLIGHT    ]     | BOTTOM DRAWER (Collapsible, 240px): TELEMETRY & FORENSICS         |
| +-----------------------------+ | [Trajectory Z(x)] [Airspeed & AoA] [L/D & Load%] | WHY IT CRASHED|
|                                 | (Synchronized scrubbable uPlot/Canvas charts)    | + 1-Click Fix |
+---------------------------------+-----------------------------------------------------------------+
```

### 3.2 3D / 2.5D Simulation Viewport Specification

#### Rendering Technology Choice: Three.js (WebGL2) with Orthographic 2.5D Toggle
Rather than maintaining separate 2D and 3D renderers, the viewport uses **Three.js (WebGL2)** with crisp stylized engineering shaders:
- **Parametric Live Mesh Generator:** Moving any craft slider (`spanM`, `rootChordM`, `tipChordM`, `sweepDeg`, `dihedralDeg`, `airfoil`, `wingletHeightM`, `tail.type`, `fuselage.archetype`) rebuilds the craft's `BufferGeometry` in `< 2 ms`, giving immediate visual feedback in the Hangar before launch!
- **Real Airfoil Cross-Sections:** Wing meshes are lofted directly from the actual normalized `(x/c, y/c)` airfoil coordinate profiles (`Clark Y`, `Eppler 423`, `Selig S1223`, `NACA 4412`, `NACA 0012`, `Reflex Flying Wing`, `Rogallo`, `Flat Plate`), so users visually *see* the aggressive camber of a Selig S1223 or S-reflex tail of a flying wing versus a flat novelty slab.
- **Waterfront Reference Environment:** Procedurally shaded pier ramp with meter/foot distance ticks painted on the deck, animated windsock, floating distance buoys every `10 m` (or `25 ft`), a glowing gold **World Record Buoy at `78.64 m` (258 ft)**, dynamic water surface with splash particle bursts on impact, and animated pusher silhouettes sprinting behind the craft.

#### Camera Modes
1. **`chase` (Default Live):** Critically damped spring-arm camera trailing behind and slightly above-right of the craft, smoothly tracking flight path without dizzying roll-lock.
2. **`side_broadcast` (2.5D Orthographic Profile):** Switches to a low-FOV / orthographic side-on camera parallel to the trajectory plane with an overlaid distance & altitude grid (`X` downrange and `h = -Z_W` altitude in meters/feet)—ideal for comparing glide angles and ghost trajectories!
3. **`ramp_lip_slomo` (Tip-Off Inspector):** Fixed broadcast camera perched near the end of the pier (NED world coordinates `X_W = +3 m, Y_W = +8 m` starboard, `Z_W = -(rampHeight + 1.5 m)`). Automatically engages `0.25x` slow-motion when the craft nose enters `X_W ∈ [-2 m, +6 m]`, then resumes `1.0x`—specifically engineered to spotlight ramp-lip tip-off and cart detachment!
4. **`free_orbit` (Inspection & Hangar):** Full orbit/pan/zoom centered on the craft's CG. Works both pre-flight in the Hangar and mid-flight while paused or scrubbing the timeline.
5. **`pilot_pov` (First-Person):** Positioned at the pilot's eye point with a minimalist translucent pitch ladder & AoA indexer HUD for manual flights.

#### Real-Time Physics Overlays (Independently Toggleable)

| Overlay | Visual Implementation | Pedagogical / Engineering Insight |
| :--- | :--- | :--- |
| **3D Force Vectors** (`vectors`) | Scaled 3D arrow meshes anchored at CG/AC: **Lift** (cyan `#06B6D4`), **Drag** (orange `#F97316`), **Weight** (amber `#FACC15`), **Push Force** (emerald `#22C55E`), and **Tail Pitch Force** (magenta `#D946EF`). Length scales logarithmically/linearly with magnitude (capped cleanly). | Instantly shows why lift drops below weight during stall, or how high drag kills momentum on novelty craft. |
| **AoA & Airflow Stall Coloring** (`airflowStall`) | Per-strip vertex color uniform across left/right wing panels (8–12 strips per semi-span) & tail: **Deep Teal** ($\alpha < 0.65 \alpha_{\text{stall}}$) $\to$ **Amber** ($0.65–0.95 \alpha_{\text{stall}}$) $\to$ **Pulsing Crimson** ($\alpha \ge \alpha_{\text{stall}}$, separated flow) + animated short airflow streamlines. | Visually exposes **root-first vs. tip-first stall**, washout benefits, and asymmetric roll-stall during crosswinds! |
| **Wing-Tip Vortex & Smoke Trails** (`vortexTrails`) | Dual dynamic ribbon meshes extruded from both wingtips; ribbon opacity & spiral radius scale with instantaneous $C_L$ and induced drag; switches to turbulent dashed puffs when tip strip stalls. | Makes induced drag, aspect ratio efficiency, and ground-effect vortex suppression tangible. |
| **Wing Structural Flex & Stress Heatmap** (`structuralFlex`) | Custom vertex shader displaces wing vertices upward along span following cantilever beam deflection $w(y) \propto (M_{\text{root}} / EI) \cdot y^2 (3L - y)$, while shading spar region from **Cool Blue (`0%`) $\to$ Yellow (`60%`) $\to$ Flashing Red (`90%+`)**. If load hits `100%`, the failing wing splits into a hinged broken sub-mesh that folds upward with a crisp crack audio cue! | Teaches the classic aerospace weight-vs-strength trade-off (`Featherweight Origami` challenge). |
| **Ground-Effect Shimmer** (`groundEffect`) | Translucent cyan ring/ripple shader projected onto the ramp deck and water directly below the wing when $h/b < 1.0$, scaling opacity with the Wieselsberger drag-reduction factor $(1 - \phi_{\text{GE}})$. | Rewards low skimming flights near the water surface and explains why last-second flares add 10–15 m. |
| **CG / AC / Neutral Point X-Ray** (`stabilityXray`) | Renders craft hull at 35% opacity and illuminates 3D marker spheres: **CG** (black/yellow quadrant sphere), **Wing AC** (cyan), **Neutral Point (NP)** (violet), and a connecting stability bar turning green (stable, CG ahead of NP) or red (unstable, CG behind NP). | Makes longitudinal static margin immediately obvious without needing an aerospace degree. |

---

### 3.3 Telemetry & Post-Flight Forensics Workbench

#### Live & Post-Flight Scoreboard
- **Official Distance:** Measured horizontally from ramp lip (`X_W = 0`) to **first craft/pilot water contact** (`Z_W >= 0`, i.e., `altitudeM <= 0`), displayed in **both** primary and secondary units (user toggle: `SI (m, m/s, kg)` or `Imperial (ft, mph, lb)`, e.g., `74.2 m / 243.4 ft`).
- **Key Metrics Strip:** Air Time (`s`), Lip Exit Speed (`m/s`), Max Altitude (`m`), Mean Glide Ratio (`L/D`), Peak Wing Load (`% of M_ult`), Impact Speed (`m/s`), and **Delta vs. Personal Best & World Record (`78.64 m`)**.

#### Synchronized Interactive Telemetry Plots
Rendered on high-DPI Canvas (`uPlot` or lightweight custom Canvas2D renderer—never SVG DOM nodes—so 60 FPS live updates cost `< 0.5 ms`):
1. **Trajectory Profile (`altitudeM = -Z_W` vs `xM`):** Side-view flight path including ramp deck profile, ground-effect band (`altitudeM < 0.5 b`), water line (`altitudeM = 0`), ghost flight curves (dashed, color-matched), and key event pins (`Lip Exit`, `Peak Alt`, `Stall Onset`, `Spar Snap`, `Splashdown`).
2. **Airspeed vs. Time (`V_air`, `V_ground` vs `t`):** Includes horizontal dashed `V_stall` curve (dynamically adjusted for load factor $n$!).
3. **Angle of Attack vs. Time (`α` vs `t`):** Shaded crimson stall danger zones (`α > α_{s,3D}` and `α < α_{s,3D}^-`), plus pitch angle `θ` overlay.
4. **Aerodynamic Efficiency & Structural Load (`L/D` & `Root Load %` vs `t`):** Dual-axis plot with a bold red `100%` spar failure ceiling line.
- **Bi-Directional Scrubbing:** Hovering or dragging along any chart scrubs the 3D viewport, force vectors, wing flex, and HUD readouts to that exact timestamp (down to `1/60 s` telemetry frame resolution)!

#### Automated Flight Forensics Engine ("Why It Crashed")
Immediately upon splashdown, a deterministic analyzer (`analyzeFlight(frames, summary, craft, crew, env)`) inspects the recorded telemetry trace and classifies primary and secondary root causes, surfacing a concise **"Flight Forensics Card"** with exact evidence and **one-click "Apply Fix & Re-Launch"** actions:

| Diagnostic Code | Detection Criteria (Exact Telemetry Rules) | Plain-English Explanation | One-Click Recommended Fixes |
| :--- | :--- | :--- | :--- |
| `RAMP_TIP_OFF_NOSE_DIVE` | Between `x = -wheelbase` and `x = +2.5 m`: pitch rate $q < -25^\circ/\text{s}$ AND nose pitches below $-18^\circ$ within `0.6 s` of lip exit. | *"Front wheels dropped off the pier while the rear wheels were still pushing up, pitching your nose straight into the water."* | `Switch to Detachable Dolly`, `Shorten Wheelbase (-40%)`, or `+1 Pusher` |
| `AFT_CG_PITCH_UP_STALL` | Static margin `< +3% MAC` (or negative) AND uncommanded $q > +20^\circ/\text{s}$ leading to $\alpha > \alpha_{s,3D} + 4^\circ$ before `x = 15 m`. | *"Center of gravity is too far aft—the craft pitched nose-up out of control and stalled immediately."* | `Shift CG Forward (+0.15 m)` or `Increase H-Stab Area (+25%)` |
| `INSUFFICIENT_LAUNCH_SPEED` | Lip exit airspeed $V_{\text{air,lip}} < 1.05 \cdot V_{\text{stall}}$ AND craft never achieves positive $L/W > 0.85$. | *"Launch speed (`5.4 m/s`) was below your stall speed (`7.1 m/s`), so the wings never generated enough lift to glide."* | `Upgrade Crew (+1 Tier)`, `Switch Airfoil to Selig S1223`, or `Reduce Craft Mass` |
| `WING_SPAR_OVERLOAD` | Peak root bending moment ratio `maxLoadPct >= 100%` (spar fracture event triggered at $t_{\text{fail}}$). | *"Wing root load hit `114%` of cardboard/foam strength at `t = 1.8 s`, snapping the main spar mid-air."* | `Add Wire Bracing (+2.5x Strength)`, `Add Strut Bracing (+3.2x)`, or `Upgrade Material Tier` |
| `ASYMMETRIC_ROLL_SPIN` | Max absolute bank angle $|\phi| > 45^\circ$ prior to splashdown with asymmetric left/right wing stall delta $> 3^\circ$. | *"Crosswind or uneven wingtip stall rolled the craft sideways into a spiral dive."* | `Add Dihedral (+3°)`, `Add Washout (-3°)`, or `Enlarge Vertical Tail / Winglets` |
| `HIGH_DRAG_BRICK` | Mean airborne $L/D < 2.8$ AND fuselage/pilot parasitic drag accounts for `> 60%` of total drag. | *"High frontal drag (`Cd0·A = 2.1 m²`) bled off forward speed like a parachute—this flight was mostly a ballistic arc."* | `Switch Pilot to Prone`, `Streamline Body`, or `Increase Wingspan` |
| `PREMATURE_FLARE_STALL` | Flight reached steady glide ($L/D > 5$) then stalled ($\alpha > \alpha_{s,3D}$) at altitude `altitudeM > 2.2 m` due to aggressive pitch-up. | *"Pulled up too hard too high above the water, stalling the wing and dropping straight down."* | `Use Auto Water-Flare Mode` or `Lower Target AoA (-2°)` |
| `CART_SNAG_DRAG` | `launchGear.cartSnagFactor > 0.05` (or dolly failed to detach cleanly past `x = +1.5 m`) producing an exit velocity drop $\Delta V > 1.0\text{ m/s}$ or snag pitch-down impulse $\Delta q < -15^\circ/\text{s}$ at the lip. | *"The launch cart snagged during separation at the pier edge, killing airspeed and jerking the nose downward."* | `Zero Cart Snag Factor (Clean Release)`, `Use Early-Braked Dolly`, or `Switch to Hand-Carried` |
| `CLEAN_OPTIMAL_GLIDE` | No stall, no spar failure, $|\phi| < 15^\circ$, mean $L/D \ge 80\%$ of theoretical $(L/D)_{\max}$. | *"Textbook aerodynamic glide! To push further, optimize launch speed, reduce weight, or exploit ground-effect flare."* | `Try Water-Flare Strategy` or `Run 2D Sweep (Span vs Push)` |

---

### 3.4 A/B Comparison & Batch Experimentation Lab

#### 1. Ghost-Trajectory Overlay System (Up to 5 Simultaneous Runs)
- **Pinning:** After any flight, clicking **`+ Pin as Ghost`** freezes a compact `GhostRecord` (config snapshot, summary metrics, downsampled 30 Hz pose trajectory `[t, x, y, z, qx, qy, qz, qw]`, color slot `#1–#5`).
- **3D & 2D Visualization:**
  - All active ghosts render as translucent colored wireframes/silhouettes flying alongside the active craft in real time, plus colored 3D ribbon trails and dashed curves on the Trajectory chart.
  - **Sync Alignment Toggle:** Align ghosts either by **`t = 0` at Ramp Lip Exit** (best for comparing glide performance independent of ramp run time) OR **`t = 0` at Start of Push** (best for seeing how stronger pushers accelerate faster down the deck).
- **A/B Delta Matrix:** Clean table comparing the active craft against every pinned ghost: changed parameters (`Span: 7.5 → 8.5 m`, `Pushers: 3 → 4`) alongside color-coded result deltas (`+14.8 m`, `+1.9 s air time`, `-12% wing load`).

#### 2. 2D Design-Space Sweeps & Interactive Heatmaps
Users can systematically map performance across any two parameters without manual guesswork:
- **Curated Sweep Presets (1-Click Setup):**
  1. *Push Power (Force / Crew Size) vs. Wingspan* — exposes the classic sweet spot where larger wings add lift until drag/weight/spar-breakage take over!
  2. *CG Trim Offset vs. Wing Incidence Angle* — visualizes the narrow stable glide corridor bounded by nose-dive on one side and pitch-up stall on the other.
  3. *Launch Speed vs. Ramp Height* — maps how much extra pier height compensates for weaker pushers.
  4. *Headwind Speed vs. Airfoil / Wing Loading* — shows how light high-lift wings gain massive range in a headwind.
- **Custom Axes & Grid:** Pick any two numeric `CraftConfig` / `PushCrewConfig` / `EnvironmentConfig` fields, set min/max bounds, resolution (`10×10 = 100`, `20×20 = 400`, `40×40 = 1,600` runs), and solver fidelity (`3-DOF Fast Longitudinal` default ~2,000 runs/s, or `Full 6-DOF` ~600 runs/s).
- **Visualization & Interaction:**
  - Progressive tile-by-tile Canvas heatmap rendering as Web Workers stream batches back (live progress bar + Cancel button).
  - Metric selector: `Distance (m)`, `Air Time (s)`, `Peak Wing Load (%)`, `Lip Exit Speed (m/s)`, or `Failure Mode (Categorical Color Map)`.
  - **Failure Boundary Overlay:** Diagonal red cross-hatching over cells where the wing spar snapped (`maxLoadPct >= 100%`) and white dotted contour isolines (e.g., `20 m`, `40 m`, `60 m`, `78.6 m WR`).
  - **Click-to-Fly Integration:** Clicking any cell loads those exact `(X, Y)` parameter values into the main Hangar & launches a live 3D flight immediately!

#### 3. Monte Carlo Wind & Launch Robustness Lab
Real waterfronts are gusty and push crews aren't robots. The Monte Carlo tab tests whether a record-breaking craft is actually reliable or a fragile glass cannon:
- **Perturbation Inputs:** Sample count $N \in \{50, 100, 250, 500, 1000\}$ (default `N = 100`), base PRNG seed (for 100% reproducible results), wind speed std-dev ($\sigma_w$, e.g. `±1.2 m/s`), wind heading std-dev ($\sigma_\psi$, e.g. `±15°`), gust turbulence variation, and pusher sync/release jitter (`±0.25 m` release timing, `±5%` push force).
- **Outputs:**
  - **Percentile Cards:** `P10` (worst-case robust floor), `P50` (median), `P90` (lucky gust upside), Mean & Std-Dev, and **Clean Flight Survival Rate (%)** (no spar fracture, no roll-over).
  - **Histogram + Cumulative Distribution Function (CDF)** plot with World Record reference marker.
  - **Failure Mode Breakdown Bar:** e.g., `74% Clean Glide · 16% Asymmetric Roll Spin · 10% Spar Overload`.
  - **1-Click Inspect Extreme Trials:** Buttons for **`Fly P10 Trial (Worst Case)`**, **`Fly P50 Trial`**, and **`Fly P90 Trial (Best Case)`** that inject that exact trial's PRNG seed and wind realization into the 3D viewport!

---

## 4. Software Architecture & Engineering Blueprint

### 4.1 High-Level Decoupled Architecture

The system enforces strict unidirectional boundaries between three packages so the physics core can be unit-tested in Node.js, calibrated against real-world Flugtag benchmarks in CI, executed headless in parallel Web Workers, and rendered at locked 60 FPS in WebGL2 with zero React frame drops.

```mermaid
flowchart LR
    subgraph UI["@flugtag/web (React 19 + Zustand + Tailwind)"]
        Store["App Store\n(Craft, Crew, Env, Ghosts, UI)"]
        Studio["Hangar & Controls\n(Sliders, Validator, Presets)"]
        Charts["Telemetry & Lab UI\n(uPlot Canvas, Heatmaps, Forensics)"]
    end

    subgraph Bridge["Main-Thread Frame Bridge (Zero-React-Rerender Loop)"]
        SimLoop["RAF Accumulator Loop\n(Fixed dt=1/240s, Interp alpha)"]
        WorkerPool["SweepWorkerPool\n(N-1 Web Workers + Transferables)"]
    end

    subgraph Core["@flugtag/sim-core (Pure Deterministic TS / Optional WASM)"]
        MassAero["Geometry -> Mass/Inertia\n& Static Margin Compiler"]
        Physics6["6-DOF Quaternion RK4 Engine\n(Strip Aero + Tip-Off + Spar + Hydro)"]
        Physics3["3-DOF Fast Longitudinal Kernel\n(Batch Sweeps Fast Path)"]
        Forensics["Flight Forensics &\nCompliance Validator"]
        PRNG["Seedable PRNG\n(Mulberry32 / Xoshiro128**)"]
    end

    subgraph Render["@flugtag/renderer (Three.js WebGL2)"]
        MeshGen["Parametric Lofted\nCraft Mesh Builder"]
        Scene["Waterfront Scene, Ghosts,\nCameras & Particles"]
        Overlays["Force Vectors, Stall Shader,\nWing Flex & Vortex Ribbons"]
    end

    Studio --> Store
    Store -->|Immutable Config| SimLoop
    Store -->|Sweep / MC Job| WorkerPool
    Store -->|Geometry Rebuild| MeshGen
    SimLoop -->|step / snapshot| Physics6
    Physics6 --> MassAero
    Physics6 --> PRNG
    WorkerPool -->|Batch Runs| Physics3
    WorkerPool -->|Batch Runs| Physics6
    SimLoop -->|Live SimState| Scene
    SimLoop -->|Live SimState| Overlays
    SimLoop -->|60Hz TelemetryRing| Charts
    Physics6 -->|FlightSummary| Forensics
    Forensics --> Store
    WorkerPool -->|Float32Array Results| Charts
```

#### Architecture Decision Record: TypeScript-First Core with Optional Rust/WASM Kernel Boundary
- **Decision:** Implement `@flugtag/sim-core` in **strict, zero-allocation TypeScript** using preallocated `Float64Array` / scratch vectors (no per-step `new Vec3()` object allocations), wrapped behind an `ISimKernel` interface so a Rust/WASM drop-in can accelerate massive sweeps (`> 10,000` runs) later without touching UI, worker orchestration, or renderer code.
- **Why TypeScript-First Wins Here:**
  1. **Performance is already well above target:** A single 10-second Flugtag flight at `dt = 1/120 s` (3-DOF fast path) is only `1,200` RK4 steps (`~0.8–1.5 ms` in V8/SpiderMonkey JIT). Across a 6-worker pool, that yields **4,000–7,000 flights/second** in pure TypeScript—exceeding the `1,000+ runs/sec` target by 4–7×! Even full 6-DOF at `dt = 1/240 s` (`2,400` steps, `~4–6 ms`/flight) achieves **1,000–1,500 flights/sec** across 6–8 workers.
  2. **Zero build friction & instant inspectability:** Shared types across core, worker, CLI calibration scripts, and UI with zero WASM marshaling bugs, tiny bundle size (`< 45 KB` gzipped for entire physics engine), and effortless debugging.
  3. **Determinism guarantees:** Fixed timestep (`1/240 s`), pure IEEE-754 `Float64` math, deterministic table-lookup polars, and explicit seedable PRNG (`Xoshiro128**`) guarantee bit-identical trajectories across replays, ghosts, and workers.

---

### 4.2 Module & Directory Layout

```text
flugtag-sim/
├── docs/
│   ├── 01-real-world-flugtag-data.md
│   ├── 02-aerodynamics-and-flight-dynamics.md
│   ├── 03-simulator-architecture-and-ux.md
│   └── 04-verification-and-calibration-report.md
├── verify/
│   └── calibration_check.py              # Independent Python 3 numerical calibration suite
├── packages/
│   ├── sim-core/                         # Pure deterministic TS, ZERO DOM/WebGL imports
│   │   ├── src/
│   │   │   ├── types/
│   │   │   │   ├── craft.ts              # CraftConfig, AirfoilId, MaterialTierId
│   │   │   │   ├── environment.ts        # PushCrewConfig, EnvironmentConfig, PilotControllerConfig
│   │   │   │   ├── simulation.ts         # SimState, TelemetryFrame, FlightSummary
│   │   │   │   ├── experiments.ts        # SweepConfig, SweepResult, MonteCarloConfig/Result
│   │   │   │   └── compliance.ts         # RulesetId, ComplianceReport
│   │   │   ├── data/
│   │   │   │   ├── airfoils.ts           # 8 canonical polar tables + (x/c, y/c) geometry coords
│   │   │   │   ├── materials.ts          # Unified 5-tier densities, EI, M_ult_base, k_brace
│   │   │   │   ├── presets.ts            # 8 curated Flugtag craft + venue + crew presets
│   │   │   │   └── rulesets.ts           # Red Bull US Modern, US Classic, Intl, Sandbox
│   │   │   ├── physics/
│   │   │   │   ├── math.ts               # Mutable Vec3/Quat/Mat3 scratch ops (zero-GC)
│   │   │   │   ├── prng.ts               # Xoshiro128** + Box-Muller + trial substreams
│   │   │   │   ├── massModel.ts          # Parametric geometry -> mass, CG, inertia, AC, NP
│   │   │   │   ├── aeroStrip.ts          # Low-Re polar lookup, 3D stall shift, Viterna, strips, GE
│   │   │   │   ├── rampContact.ts        # Coupled pusher F-v, C^1 wheel rollover, lip tip-off, snag
│   │   │   │   ├── structure.ts          # Wing root bending moment, flex ratio, spar failure
│   │   │   │   ├── atmosphere.ts         # Humid-air density, wind shear (z0=0.001m), Dryden gusts
│   │   │   │   ├── hydrodynamics.ts      # Water contact detection, splash drag & buoyancy
│   │   │   │   ├── pilotController.ts    # 1g-support wing-AoA PI+D autopilots + ControlTape
│   │   │   │   ├── engine6dof.ts         # Full 6-DOF quaternion RK4 integrator (240 Hz, NED/FRD)
│   │   │   │   └── engine3dof.ts         # Longitudinal 3-DOF RK4 fast path for sweeps (120 Hz)
│   │   │   ├── analysis/
│   │   │   │   ├── compliance.ts         # validateCompliance()
│   │   │   │   ├── forensics.ts          # analyzeFlight() ("Why It Crashed" diagnostics)
│   │   │   │   ├── telemetryBuffer.ts    # Struct-of-Arrays (SoA) ring/trace buffer
│   │   │   │   └── runner.ts             # Headless single-flight, 2D sweep & MC runners
│   │   │   └── index.ts
│   │   └── tests/
│   │       ├── calibration.test.ts       # Validates presets against real-world Flugtag data
│   │       ├── invariants.test.ts        # Energy, determinism, quaternion norm, NaN guards
│   │       └── benchmarks.bench.ts       # Throughput verification (>1000 runs/s)
│   │
│   ├── renderer/                         # Three.js WebGL2 viewport (zero React imports)
│   │   ├── src/
│   │   │   ├── coordAdapter.ts           # Canonical NED/FRD -> Three.js Y-up transform adapter
│   │   │   ├── FlugtagViewport.ts        # Top-level controller: mount, resize, render(state)
│   │   │   ├── craftMeshBuilder.ts       # Procedural airfoil-lofted wings, tail, novelty bodies
│   │   │   ├── environmentScene.ts       # Pier ramp, animated water shader, buoys, windsock
│   │   │   ├── pusherRig.ts              # Procedural animated push-crew runners on deck
│   │   │   ├── cameraRig.ts              # Chase, Side-Broadcast (Ortho), Lip Slo-Mo, Orbit, POV
│   │   │   ├── overlays/
│   │   │   │   ├── forceVectors.ts       # 3D Lift/Drag/Weight/Push arrows
│   │   │   │   ├── wingStressShader.ts   # Vertex bend + stall/stress heatmap material
│   │   │   │   ├── vortexRibbons.ts      # Wingtip vortex trail buffer geometry
│   │   │   │   └── groundEffect.ts       # Water/deck air-cushion shimmer decal
│   │   │   ├── ghostManager.ts           # Up to 5 translucent synchronized ghost meshes + trails
│   │   │   └── audioEngine.ts            # Optional WebAudio procedural wind/whoosh/snap/splash
│   │   └── index.ts
│   │
│   └── web/                              # React 19 + Vite + Tailwind + Zustand application
│       ├── src/
│       │   ├── store/
│       │   │   ├── useSimStore.ts        # Config, presets, ruleset, ghosts, lab state
│       │   │   ├── liveFrameBus.ts       # Non-React mutable ref/pub-sub for 60 FPS canvas/HUD
│       │   │   └── urlCodec.ts           # Shareable base64url craft permalink encoder/decoder
│       │   ├── workers/
│       │   │   ├── sim.worker.ts         # Dedicated Web Worker running headless batches
│       │   │   └── workerPool.ts         # Pool scheduler, chunking, progress, AbortController
│       │   ├── components/
│   │   │   ├── layout/                   # TopBar, ComplianceBadge, ModeTabs
│   │   │   ├── studio/                   # CraftInspector, StabilityMiniDiagram, CrewPanel, EnvPanel
│   │   │   ├── viewport/                 # ViewportCanvas, HudOverlay, CameraToolbar, TimelineScrubber
│   │   │   ├── telemetry/                # TelemetryCharts (uPlot), ForensicsCard, EventTimeline
│   │   │   └── lab/                      # GhostComparisonTable, SweepHeatmapCanvas, MonteCarloPanel
│   │   ├── App.tsx
│   │   └── main.tsx
└── package.json                          # pnpm workspace root
```

---

### 4.3 Core TypeScript Interfaces & Coordinate Frame Contract

#### Canonical Coordinate Frame & Three.js Renderer Adapter Contract (`BLOCKER-4` Resolution)

To guarantee zero sign ambiguity between `02-aerodynamics-and-flight-dynamics.md`, `@flugtag/sim-core`, `@flugtag/renderer`, and UI plots, the entire simulation core (`SimState`) uses `02`'s exact aerospace frames:

1. **World Frame $\mathcal{W}$ (Runway-Aligned NED, Right-Handed):**
   - **Origin `(0, 0, 0)`:** At water level (`Z_W = 0`) directly beneath the ramp exit lip (`X_W = 0`), on the ramp centerline (`Y_W = 0`).
   - **Axes:** `+X_W` = downrange (flight direction away from pier), `+Y_W` = starboard (right), `+Z_W` = **down** (so an airborne craft at 8 m altitude has `Z_W = -8.0 m`).
2. **Body Frame $\mathcal{B}$ (Aerospace FRD, Right-Handed):**
   - **Axes:** `+x_b` = nose forward, `+y_b` = right (starboard) wing, `+z_b` = belly down.
   - **Rates & Euler Angles (ZYX `yaw -> pitch -> roll`):** `angularVelocityRadS = { x: p, y: q, z: r }` where `+p` = roll right-wing down, `+q` = pitch nose UP, `+r` = yaw nose RIGHT (starboard). `pitchDeg > 0` = nose up; `rollDeg > 0` = right wing down; `yawDeg > 0` = nose right.
3. **Exact Right-Handed `NED -> Three.js Y-up` Adapter (`@flugtag/renderer/src/coordAdapter.ts`):**
   - Craft meshes are built in Three.js local coordinates with `+x_mesh` = nose (`+x_b`), `+y_mesh` = top/up (`-z_b`), `+z_mesh` = right wing (`+y_b`).
   - The world-to-WebGL basis change $C = \begin{bmatrix} 1 & 0 & 0 \\ 0 & 0 & -1 \\ 0 & 1 & 0 \end{bmatrix}$ has $\det(C) = +1$ (proper right-handed rotation of $-90^\circ$ about $+X$), yielding exact one-line adapters for every position, force vector, and quaternion:
     $$\mathbf{v}_{\text{gl}} = (X_W,\; -Z_W,\; Y_W), \qquad \mathbf{q}_{\text{gl}} = (q_x,\; -q_z,\; q_y,\; q_w)$$
   - **UI / Telemetry Convenience Fields:** `SimState` and `TelemetryFrame` explicitly expose derived `altitudeM = -positionM.z` (`>= 0` above water) alongside NED `positionM`, so charts plot upward altitude directly without sign errors.

```typescript
// ============================================================================
// 1. CRAFT CONFIGURATION
// ============================================================================

export type WingLayout = 'monoplane' | 'biplane' | 'tandem' | 'flying_wing';

export type AirfoilId =
  | 'clark_y'
  | 'eppler_423'
  | 'selig_s1223'
  | 'naca_4412'
  | 'naca_0012'
  | 'reflex_flying_wing'
  | 'rogallo_flex'
  | 'flat_plate';

export type TailType = 'none' | 'conventional' | 't_tail' | 'v_tail' | 'cruciform';

export type FuselageArchetype =
  | 'minimal_boom'
  | 'streamlined_pod'
  | 'open_truss'
  | 'novelty_couch'
  | 'novelty_piano'
  | 'novelty_bathtub'
  | 'novelty_custom';

export type MaterialTierId =
  | 'cardboard_foam'
  | 'pvc_coroplast'
  | 'wood_bamboo_mylar'
  | 'aluminum_ripstop'
  | 'carbon_mylar';

export type BracingType = 'none' | 'wire' | 'strut';
export type PilotPosition = 'prone' | 'crouched' | 'seated' | 'standing';
export type ControlType = 'none' | 'weight_shift' | 'aero_surfaces' | 'hybrid';
export type LaunchGearType = 'wheeled_cart' | 'skids' | 'detachable_dolly' | 'hand_carried';

export interface SecondaryWingConfig {
  spanRatio: number;          // Multiplier on primary wing span (0.4 - 1.2)
  chordRatio: number;         // Multiplier on primary wing chord (0.4 - 1.2)
  gapM: number;               // Vertical separation (m)
  staggerM: number;           // Longitudinal offset (+ ahead, - aft) (m)
  decalageDeg: number;        // Incidence difference relative to primary wing (deg)
}

export interface WingConfig {
  layout: WingLayout;
  spanM: number;              // Wingtip-to-wingtip span b (m)
  rootChordM: number;         // Root chord c_r (m)
  tipChordM: number;          // Tip chord c_t (m)
  sweepDeg: number;           // Quarter-chord sweep angle Lambda (deg, + swept back)
  dihedralDeg: number;        // Dihedral angle Gamma (deg, + upward)
  incidenceDeg: number;       // Wing mounting incidence relative to body X (deg)
  washoutDeg: number;         // Tip twist relative to root (deg, negative = washout)
  trimDeg: number;            // Static pitch/elevon reflex trim (+ = TE up / nose-up reflex)
  airfoil: AirfoilId;
  aileronMaxDeg: number;      // Max aileron/elevon roll deflection (deg, default 20)
  controlChordFraction: number; // Control surface chord ratio c_f/c (default 0.25)
  wingletHeightM: number;     // Wingtip vertical winglet height (m, 0 = none)
  mountXOffsetM: number;      // Wing quarter-chord X relative to structural datum (m)
  mountZOffsetM: number;      // Wing vertical offset above datum (m, + up; converted to -z in FRD)
  secondaryWing?: SecondaryWingConfig;
}

export interface TailConfig {
  type: TailType;
  hStabAreaM2: number;
  hStabAspectRatio: number;
  hStabIncidenceDeg: number;  // Negative = typical downward trim lift
  hStabZOffsetM: number;      // Vertical offset above wing root plane (+ up, e.g. +0.95 m T-tail)
  vStabAreaM2: number;
  vStabAspectRatio: number;   // Default 2.0
  boomLengthM: number;        // Distance from wing AC to tail AC (m)
  elevatorMaxDeg: number;
  rudderMaxDeg: number;
}

export interface FuselageConfig {
  archetype: FuselageArchetype;
  lengthM: number;
  widthM: number;             // Fuselage width W_f (m; defines wing root y_root = W_f/2)
  heightM: number;            // Fuselage height H_f (m)
  frontalAreaM2: number;      // S_x frontal projected area (m^2)
  sideAreaM2: number;         // S_y lateral projected area (m^2)
  planAreaM2: number;         // S_z top/bottom planform area (m^2)
  volumeM3: number;           // V_f displaced volume for Munk moment & buoyancy (m^3)
  dragCoeffCd0: number;       // Longitudinal bluff-body drag C_Dx
  dragCoeffCdY?: number;      // Lateral crossflow drag C_Dy (default 1.2)
  dragCoeffCdZ?: number;      // Vertical crossflow drag C_Dz (default 1.2)
  bodyMassKg: number;         // Novelty structure / fairing / ballast mass
  cgTrimOffsetM: number;      // User CG tuning shift (+ forward, - aft)
  enclosedCockpit: boolean;
}

export interface StructureConfig {
  materialTier: MaterialTierId;
  bracingType: BracingType;   // 'none' (1.0x), 'wire' (2.5x), 'strut' (3.2x)
  sparReinforcement: number;  // s_reinf (0.5 - 2.0) scaling spar mass & M_ult
}

export interface PilotConfig {
  position: PilotPosition;
  massKg: number;
  pilotXOffsetM: number;      // Pilot CG position relative to structural datum (m)
  controlType: ControlType;
}

export interface LaunchGearConfig {
  type: LaunchGearType;
  wheelbaseM: number;         // Front-to-rear contact length (drives ramp tip-off!)
  trackWidthM: number;        // Lateral wheel spacing for 6-DOF roll support (m)
  wheelRadiusM: number;       // Wheel radius R_w for C^1 ramp-lip rollover (m)
  frontAxleXOffsetM: number;  // Front axle X ahead of structural datum (m)
  gearHeightM: number;        // Height of structural datum above ramp deck (m)
  gearMassKg: number;
  rollingResistanceCrr: number;
  detachesAtLip: boolean;
  cartSnagFactor: number;     // 0.0 = clean release; >0 models cart snag impulse (02 §2.3.5)
}

export interface CraftConfig {
  schemaVersion: 1;
  id: string;
  name: string;
  description?: string;
  liveryColor: string;
  wing: WingConfig;
  tail: TailConfig;
  fuselage: FuselageConfig;
  structure: StructureConfig;
  pilot: PilotConfig;
  launchGear: LaunchGearConfig;
}

/** Pre-flight derived aerodynamic & mass properties shown live in Craft Studio */
export interface DerivedCraftMetrics {
  craftAirborneMassKg: number;
  craftLaunchMassKg: number;       // Includes detachable dolly while on ramp
  totalLaunchMassKg: number;       // Craft + pilot + gear
  totalAirborneMassKg: number;     // Craft + pilot (+ fixed gear if !detachesAtLip)
  wingAreaM2: number;
  meanAeroChordM: number;
  aspectRatio: number;
  oswaldEfficiency: number;        // Includes winglet boost if wingletHeightM > 0
  wingLoadingKgM2: number;
  cgXFromDatumM: number;
  neutralPointXFromDatumM: number;
  staticMarginFractionMAC: number; // (x_cg - x_np) / MAC; > 0.05 is stably nose-heavy
  estimatedStallSpeedMs: number;
  estimatedMaxLD: number;
  rootUltimateMomentNm: number;
  buoyancyMarginKg: number;        // > 0 means craft floats
  inertiaTensorKgM2: { Ixx: number; Iyy: number; Izz: number; Ixz: number };
}

// ============================================================================
// 2. PUSH CREW, LAUNCH ENVIRONMENT & PILOT CONTROLLER
// ============================================================================

export type CrewArchetype =
  | 'office_amateurs'
  | 'club_runners'
  | 'varsity_athletes'
  | 'olympic_sprinters'
  | 'custom';

export type DollyReleaseMode = 'auto_at_lip' | 'early_braked' | 'manual_trigger';

export interface PushCrewConfig {
  numPushers: number;                // 1 - 5 (1 - 8 in Sandbox)
  archetype: CrewArchetype;
  peakForcePerPusherN: number;       // F_0 per pusher (N)
  maxSprintSpeedMs: number;          // v_max per pusher (m/s)
  crewSkillSync: number;             // s_sync in [0, 1] -> Ringelmann eta_coord(N_p, s_sync)
  fatigueTauS: number;               // Fatigue decay time constant tau_f (8 - 16 s)
  pusherMassKg: number;              // Mean pusher mass coupled into ramp EOM (default 78 kg)
  hillCurvature: number;             // Hyperbolic F-v curvature a_H (default 0.0 linear; 0..0.25)
  handleOffsetM: Vec3;               // Push force application offset r_push_b in FRD (m)
  runwayApproachM: number;           // Starting distance behind ramp lip (m, default 22 m)
  releaseDistanceBeforeLipM: number; // Distance before X_W=0 where crew stops pushing (m)
  dollyReleaseMode: DollyReleaseMode;
  lipHeaveImpulse: boolean;          // Final upward/forward toss at pier edge (02 §2.2)
}

export type RampSurfaceId =
  | 'painted_wood_dry'
  | 'wet_plywood'
  | 'astro_turf'
  | 'smooth_aluminum';

export interface RampConfig {
  venueName: string;
  heightM: number;                   // Deck lip altitude above water (6.0 - 10.0 m)
  lengthM: number;                   // Total deck length (20.0 - 35.0 m)
  widthM: number;                    // Deck width (default 6.0 m)
  slopeDeg: number;                  // UI grade (+ uphill, - downhill; 02 gamma_ramp = -slopeDeg)
  lipKickerDeg: number;              // Final 1.5 m lip angle (0 deg standard)
  surface: RampSurfaceId;
}

export interface WeatherConfig {
  windSpeedMs: number;               // Mean wind at z_ref = 10.0 m (m/s)
  windDirectionDeg: number;          // 0=headwind, 90=from starboard, 180=tailwind (02 W_head/W_cross)
  turbulenceSigmaMs: number;         // Dryden/OU gust RMS intensity sigma_u (m/s)
  pierUpdraftMs: number;             // Harbor/pier-edge ridge updraft (+ up, 0.0 - 0.6 m/s)
  windShearEnabled: boolean;         // Log profile above water (z_0 = 0.001 m, z_ref = 10.0 m)
  temperatureC: number;              // Air temperature (0 - 40 C)
  relativeHumidity: number;          // 0.0 - 1.0 (default 0.65)
  barometricPressurePa: number;      // Sea-level pressure (default 101325 Pa)
  airDensityKgM3: number;            // Derived humid-air density rho (02 §6.1)
}

export interface EnvironmentConfig {
  ramp: RampConfig;
  weather: WeatherConfig;
  gravityMs2: number;                // Default 9.80665
  seed: number;                      // Deterministic PRNG seed for gusts & jitter
}

export type PilotFlightMode =
  | 'hands_off'
  | 'hold_target_aoa'
  | 'optimal_glide'
  | 'water_flare'
  | 'manual';

export interface PilotControllerConfig {
  mode: PilotFlightMode;
  targetAoADeg: number;              // Wing AoA target used in 'hold_target_aoa'
  flareTriggerAltitudeM: number;     // Optional override (default max(1.8 m, 0.38 * b))
  invertManualPitch: boolean;
  manualTimeScale: 0.5 | 0.75 | 1.0;
}

export interface ManualControlInput {
  pitchCmd: number;                  // [-1, +1] (+1 = pitch nose up)
  rollCmd: number;                   // [-1, +1] (+1 = bank right)
  yawCmd: number;                    // [-1, +1] (+1 = yaw right)
  releaseTrigger: boolean;           // Manual dolly release / flare button
}

export interface ControlTapeEvent {
  step: number;                      // Fixed-dt simulation step index
  input: ManualControlInput;
}

// ============================================================================
// 3. COMPLIANCE VALIDATION
// ============================================================================

export type RulesetId =
  | 'redbull_us_modern'
  | 'redbull_us_classic'
  | 'redbull_intl_eu_au'
  | 'sandbox';

export interface ComplianceIssue {
  code:
    | 'SPAN_EXCEEDED'
    | 'LENGTH_EXCEEDED'
    | 'HEIGHT_EXCEEDED'
    | 'MASS_EXCEEDED'
    | 'CREW_EXCEEDED'
    | 'NON_BUOYANT'
    | 'ENCLOSED_COCKPIT'
    | 'NON_HUMAN_PROPULSION';
  severity: 'error' | 'warning';
  message: string;
  actualValue: number;
  limitValue: number;
  unit: string;
}

export interface ComplianceReport {
  ruleset: RulesetId;
  isCompliant: boolean;
  isSandbox: boolean;
  issues: ComplianceIssue[];
}

// ============================================================================
// 4. SIMULATION STATE, TELEMETRY & FORENSICS
// ============================================================================

export type FlightPhase =
  | 'ready'
  | 'ramp_push'
  | 'ramp_tip_off'
  | 'airborne'
  | 'splashdown'
  | 'submerged_settled';

export interface Vec3 {
  x: number;
  y: number;
  z: number;
}

export interface Quat {
  x: number;
  y: number;
  z: number;
  w: number;
}

export interface WingStripState {
  spanFraction: number;              // -1 (left/port tip) to +1 (right/starboard tip)
  localAoADeg: number;
  cl: number;
  cd: number;
  stallFraction: number;             // 0 (attached) -> 1 (fully stalled)
}

export interface SimState {
  step: number;
  timeS: number;
  phase: FlightPhase;

  // 6-DOF Rigid Body State (Runway-Aligned NED: +X downrange, +Y starboard, +Z down)
  positionM: Vec3;                   // NED world position [X_W, Y_W, Z_W]
  altitudeM: number;                 // Derived UI altitude above water (-positionM.z)
  velocityMs: Vec3;                  // NED world velocity [V_X, V_Y, V_Z]
  orientation: Quat;                 // Body-FRD -> World-NED unit quaternion (q_gl = [qx,-qz,qy,qw])
  angularVelocityRadS: Vec3;         // Body-FRD rates [p (roll-R), q (pitch-UP), r (yaw-R)]

  // Derived Aerospace Euler Angles (ZYX convention)
  pitchDeg: number;                  // + nose up
  rollDeg: number;                   // + right wing down
  yawDeg: number;                    // + nose right (starboard)

  // Aerodynamics & Wind
  airspeedMs: number;
  groundSpeedMs: number;
  aoaDeg: number;                    // Body AoA (deg)
  wingAoADeg: number;                // Mean wing AoA = body AoA + incidence (deg)
  sideslipDeg: number;
  liftToDrag: number;
  groundEffectFactor: number;        // phi_GE in (0, 1]; 1.0 = out of GE
  windVectorMs: Vec3;                // NED world wind velocity [W_X, W_Y, W_Z]

  // Force Vectors (World NED Frame, Newtons; converted via coordAdapter for 3D arrows)
  forcesN: {
    lift: Vec3;
    drag: Vec3;
    weight: Vec3;
    push: Vec3;
    rampNormal: Vec3;
    hydro: Vec3;
  };

  // Structural Health & Flex
  wingRootMomentNm: number;
  wingLoadRatio: number;             // wingRootMomentNm / rootUltimateMomentNm (1.0 = break!)
  wingTipDeflectionM: number;        // Visual upward elastic flex displacement
  sparBroken: boolean;
  brokenWingSide: 'none' | 'left' | 'right' | 'both';

  // Gear & Control
  dollyAttached: boolean;
  frontGearOnRamp: boolean;
  rearGearOnRamp: boolean;
  activeControl: ManualControlInput;
  wingStrips: WingStripState[];      // Per-strip stall state for wing shader

  // Running Official Score State
  lipExitTimeS: number | null;
  lipExitSpeedMs: number | null;
  firstWaterContactXM: number | null;
  firstWaterContactTimeS: number | null;
}

/** Compact per-frame telemetry record stored at 60 Hz for plotting & scrubbing */
export interface TelemetryFrame {
  timeS: number;
  phase: FlightPhase;
  xM: number;                        // NED X_W (downrange distance from lip)
  yM: number;                        // NED Y_W (starboard lateral offset)
  zM: number;                        // NED Z_W (+ down; water at 0)
  altitudeM: number;                 // Derived -Z_W (+ up; plotted on trajectory chart)
  qx: number;                        // Body-FRD -> World-NED quaternion
  qy: number;
  qz: number;
  qw: number;
  airspeedMs: number;
  groundSpeedMs: number;
  aoaDeg: number;
  wingAoADeg: number;
  stallAoADeg: number;               // 3D shifted stall angle alpha_{s,3D}
  pitchDeg: number;
  rollDeg: number;
  yawDeg: number;
  liftToDrag: number;
  wingLoadRatio: number;
  groundEffectFactor: number;
  sparBroken: boolean;
  // Compact force magnitudes for scrubbing 3D overlays without re-simulating
  liftN: number;
  dragN: number;
  pushN: number;
}

export type FailureDiagnosticCode =
  | 'CLEAN_OPTIMAL_GLIDE'
  | 'RAMP_TIP_OFF_NOSE_DIVE'
  | 'AFT_CG_PITCH_UP_STALL'
  | 'INSUFFICIENT_LAUNCH_SPEED'
  | 'WING_SPAR_OVERLOAD'
  | 'ASYMMETRIC_ROLL_SPIN'
  | 'HIGH_DRAG_BRICK'
  | 'PREMATURE_FLARE_STALL'
  | 'CART_SNAG_DRAG';

export interface ForensicRecommendation {
  label: string;                     // e.g., "Switch to Detachable Dolly"
  description: string;
  patch: Partial<{
    craft: Record<string, unknown>;  // Deep-partial patch applied on 1-click "Try Fix"
    crew: Partial<PushCrewConfig>;
    pilotController: Partial<PilotControllerConfig>;
  }>;
}

export interface FlightForensicsReport {
  primaryCode: FailureDiagnosticCode;
  secondaryCodes: FailureDiagnosticCode[];
  headline: string;
  explanation: string;
  keyEventTimeS: number | null;
  recommendations: ForensicRecommendation[];
}

export interface FlightSummary {
  runId: string;
  ruleset: RulesetId;
  isCompliant: boolean;
  seed: number;

  // Official Scoreboard Metrics
  officialDistanceM: number;         // Horizontal X from lip (0) to first water contact
  officialDistanceFt: number;
  airTimeS: number;                  // firstWaterContactTimeS - lipExitTimeS
  totalSimTimeS: number;

  // Peak & Aggregate Performance
  lipExitSpeedMs: number;
  lipExitAirspeedMs: number;
  lipExitPitchDeg: number;
  lipExitPitchRateDegS: number;
  maxAltitudeM: number;
  maxAirspeedMs: number;
  meanAirborneLD: number;
  peakWingLoadRatio: number;
  sparBroken: boolean;
  sparBreakTimeS: number | null;
  impactSpeedMs: number;
  maxAbsRollDeg: number;
  timeStalledS: number;

  forensics: FlightForensicsReport;
}

// ============================================================================
// 5. BATCH EXPERIMENTATION (2D SWEEPS & MONTE CARLO)
// ============================================================================

export interface SweepAxisSpec {
  paramPath: string;                 // Dot-path, e.g. 'craft.wing.spanM' or 'crew.numPushers'
  label: string;
  unit: string;
  min: number;
  max: number;
  steps: number;                     // e.g., 10 to 40
  integerOnly?: boolean;
}

export type SolverFidelity = 'fast_3dof' | 'full_6dof';

export interface SweepConfig {
  id: string;
  baseCraft: CraftConfig;
  baseCrew: PushCrewConfig;
  baseEnv: EnvironmentConfig;
  basePilotController: PilotControllerConfig;
  xAxis: SweepAxisSpec;
  yAxis: SweepAxisSpec;
  fidelity: SolverFidelity;
}

export interface SweepResult {
  sweepId: string;
  xValues: Float32Array;             // Length Nx
  yValues: Float32Array;             // Length Ny
  // Row-major [iy * Nx + ix] flat TypedArrays for zero-copy Worker transfer:
  distancesM: Float32Array;
  airTimesS: Float32Array;
  lipSpeedsMs: Float32Array;
  peakWingLoadRatios: Float32Array;
  sparBrokenFlags: Uint8Array;       // 0 or 1
  primaryFailureCodes: Uint8Array;   // Enum index into FailureDiagnosticCode[]
  bestCell: {
    ix: number;
    iy: number;
    xValue: number;
    yValue: number;
    distanceM: number;
  };
  elapsedMs: number;
  runsPerSecond: number;
}

export interface MonteCarloConfig {
  id: string;
  baseCraft: CraftConfig;
  baseCrew: PushCrewConfig;
  baseEnv: EnvironmentConfig;
  basePilotController: PilotControllerConfig;
  trials: number;                    // Default 100 (up to 1000)
  baseSeed: number;
  windSpeedSigmaMs: number;
  windDirSigmaDeg: number;
  pushForceSigmaFraction: number;    // e.g., 0.05 (±5% crew effort jitter)
  releasePosSigmaM: number;          // e.g., 0.25 m
  fidelity: SolverFidelity;
}

export interface MonteCarloResult {
  id: string;
  trials: number;
  distancesM: Float32Array;
  seeds: Uint32Array;
  sparBrokenFlags: Uint8Array;
  primaryFailureCodes: Uint8Array;
  percentiles: {
    p10M: number;
    p50M: number;
    p90M: number;
    meanM: number;
    stdDevM: number;
    minM: number;
    maxM: number;
  };
  survivalRate: number;              // Fraction of runs without spar break or severe roll-over
  failureCounts: Record<FailureDiagnosticCode, number>;
  exemplarSeeds: {
    p10TrialSeed: number;
    p50TrialSeed: number;
    p90TrialSeed: number;
  };
  elapsedMs: number;
  runsPerSecond: number;
}
```

---

### 4.4 Performance Budgets & Scaling Architecture

#### Target Budgets (Mid-Range Laptop / Integrated GPU, e.g., Apple M1 or Intel Iris Xe)

| Subsystem | Metric | Hard Budget | Engineering Strategy |
| :--- | :--- | :---: | :--- |
| **Live Physics (6-DOF)** | CPU time per 60 Hz frame (`4 × 1/240s` RK4 substeps) | `< 0.5 ms` | Zero heap allocations in `step()`; preallocated scratch `Float64Array` vectors; bilinear lookup tables for airfoil polars (`1°` resolution) instead of runtime trig/spline solves. |
| **3D Viewport (Three.js)** | Frame render time with 5 ghosts + all overlays | `< 8.0 ms` (locked `60 FPS`) | `<= 120` draw calls, `<= 80k` triangles; instanced distance buoys; single merged `BufferGeometry` per craft; GPU vertex shader for wing bend & stall coloring; `devicePixelRatio` capped at `2.0`. |
| **UI & Telemetry Plots** | Main-thread React reconciliation during flight | `0` React commits/frame | Live flight loop runs outside React via `liveFrameBus.ts`; HUD numbers update via direct DOM/ref throttling at 20 Hz; telemetry plots render directly to Canvas2D via `uPlot`. |
| **Headless 2D Sweeps** | Throughput for `20×20` (`400` runs) or `40×40` (`1,600` runs) | `>= 1,000 runs/sec` | Pool of `min(8, hardwareConcurrency - 1)` Web Workers; default `fast_3dof` kernel at `dt = 1/120 s` (~1,000 steps/flight $\approx 1.0\text{ ms}$ single-core $\to 4,000–6,000\text{ runs/s}$ on 6 workers); full `6-DOF` achieves `~1,000–1,500 runs/s` on 6–8 workers; results returned as Transferable `Float32Array` chunks every 50 ms. |
| **Monte Carlo (`N = 100`)** | End-to-end wall-clock latency | `< 250 ms` | Runs across worker pool in a single chunked wave; renders live histogram immediately. |
| **Memory & Bundle** | Initial JS payload / Heap during 10-flight session | `< 400 KB` gz / `< 180 MB` RAM | Tree-shaken Three.js imports; telemetry trace capped at `1,800` frames (30 s @ 60 Hz, ~160 KB/flight); ghosts store pose-only `Float32Array` (~12 KB/ghost). |

#### Web Worker Protocol (`SweepWorkerPool`)
- **Chunked Work-Stealing:** A 400-cell sweep is split into tiles of `16` runs and dispatched dynamically to idle workers so fast crashes (`2 s` flights) don't leave straggler workers stalled behind long `10 s` gliders.
- **Zero-Copy Transfers:** Workers pack completed batches into `Float32Array` / `Uint8Array` buffers and transfer ownership (`postMessage(payload, [buf.buffer])`), avoiding structured-clone overhead.
- **Instant Cancellation:** Changing a parameter or clicking **Cancel** increments a monotonic `jobEpoch` and signals workers to abort cleanly within `< 10 ms`.

---

### 4.5 Data Persistence, Shareable Links & Accessibility

- **Shareable Craft Permalinks:** Clicking **Share Craft** compresses `{ craft, crew, env, pilotController }` using `deflate-raw` (native browser `CompressionStream`) + `base64url` into `?design=...` (`~450–700` characters). Anyone opening the link loads the exact craft, crew, weather, and PRNG seed.
- **JSON Import / Export:** Export/import `CraftConfig` JSON (validated against the Draft 2020-12 JSON Schema with friendly error messages) plus CSV export of `TelemetryFrame[]` for external analysis in Python/MATLAB/Excel.
- **Unit Toggle & Colorblind Accessibility:** Global `SI (m, kg, m/s)` ↔ `Imperial (ft, lb, mph)` switch (stored internally in SI always); all heatmaps use perceptually uniform, colorblind-safe colormaps (`Viridis` / `Cividis` for distance, high-contrast hatch patterns for structural breakage rather than relying on red/green alone); full keyboard navigation for sliders and flight controls.

---

## 5. Phased Implementation Roadmap

### Phase 1: Deterministic Physics Core & Real-World Calibration (`@flugtag/sim-core`)
- Implement `CraftConfig`, `PushCrewConfig`, `EnvironmentConfig`, `SimState`, and `massModel.ts`.
- Implement full 6-DOF quaternion RK4 engine (`engine6dof.ts`) per `02-aerodynamics-and-flight-dynamics.md` (coupled pusher inertia, 8 low-Re airfoil polar tables, 3D stall-angle shift + Viterna blending, strip aero, ground effect, $C^1$ ramp-lip tip-off, structural wing-root load/breakage, Dryden wind gusts, water hydrodynamics) + `engine3dof.ts` fast path.
- Build compliance validator (`validateCompliance`) and all 8 craft presets.
- **Exit Criteria:** Node.js CI test suite passes conservation/determinism invariants (`0` NaNs across 1,000 randomized stress configs), **The Chicken Whisperers (2013 WR)** preset calibrates within `65–81 m` from Long Beach's `6.7 m` effective launch height (`~85 m` from `8.5 m` pier), **Flying Couch** within `6–15 m`, **Featherweight Origami** snaps under Olympic push + sharp flare, and headless benchmark hits `>= 1,000 runs/sec` on multi-core Node/Worker test.

### Phase 2: Parametric 3D Hangar & Live Single-Flight Experience (`@flugtag/renderer` + `@flugtag/web`)
- Build Three.js waterfront scene (pier ramp, distance buoys, World Record marker, water shader, windsock) and live parametric `craftMeshBuilder.ts` lofting real airfoil sections.
- Implement Zustand store, Hangar Inspector (Quick & Engineer tiers), live CG/NP stability mini-diagram, Compliance Badge + Sandbox toggle, Push Crew & Ramp/Wind controls.
- Wire 60 FPS non-React simulation bridge (`liveFrameBus.ts`), Chase & Side-Broadcast cameras, automated pilot modes, and interactive manual pitch/roll controls with `0.5x` slow-mo and `ControlTape` recording.
- **Exit Criteria:** Smooth locked 60 FPS live flight; live craft geometry updates in `< 5 ms` while dragging sliders; sub-3-second Edit → Launch → Splashdown loop.

### Phase 3: Visual Physics Overlays, Telemetry & Flight Forensics
- Implement toggleable 3D overlays: Force Vectors, per-strip AoA/Stall wing shader, Wing Structural Flex & Spar-Snap animation, Wingtip Vortex ribbons, Ground-Effect shimmer, and CG/NP X-Ray mode.
- Add Ramp-Lip Slow-Mo (`0.25x` auto-trigger) and Pilot POV cameras.
- Build scrubbable Canvas2D telemetry plots (`Trajectory`, `Airspeed`, `AoA`, `L/D & Load%`) bi-directionally synced with the 3D timeline scrubber.
- Ship `analyzeFlight()` Forensics Engine with "Why It Crashed" diagnostic cards and 1-click "Apply Fix & Re-Launch" patches.
- **Exit Criteria:** Scrubbing any chart updates 3D pose, vectors, and wing flex cleanly; every failure mode preset triggers its expected forensic diagnosis and actionable fix.

### Phase 4: Ghost Comparison, 2D Sweeps & Monte Carlo Worker Lab
- Implement `GhostManager` (up to 5 pinned ghosts with Lip-Sync vs Push-Sync alignment and A/B Delta table).
- Build `SweepWorkerPool` with Transferable buffers, chunked progress streaming, and cancellation.
- Implement 2D Design-Space Heatmap viewer (contours, spar-breakage crosshatching, click-any-cell-to-fly) and Monte Carlo Robustness tab (`N = 100–1000`, P10/P50/P90 stats, histogram/CDF, 1-click replay of extreme seeds).
- **Exit Criteria:** `20×20` (400-run) 2D sweep completes in `< 0.5 s` in browser; `N = 100` Monte Carlo completes in `< 0.25 s`; zero UI jank during background worker execution.

### Phase 5: Polish, Audio, Shareable URLs & Performance Verification
- Add procedural WebAudio soundscape (pusher footsteps/grunts, rushing wind pitch-scaled to airspeed, structural creak/snap, water splash).
- Implement `base64url` shareable craft permalinks, JSON config import/export, CSV telemetry export, and SI/Imperial toggle.
- Profile draw calls, GC pauses, and mobile/touch responsiveness; lock performance regression benchmarks in CI.
- **Exit Criteria:** Lighthouse performance `>= 90`, sustained `60 FPS` with 5 ghosts + overlays active, shareable URL round-trips identically to the exact centimeter of official flight distance.
