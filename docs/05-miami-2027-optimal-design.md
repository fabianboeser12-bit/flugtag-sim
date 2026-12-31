# Red Bull Flugtag Miami 2027 — Optimal Competition Craft Engineering Dossier (*Biscayne Manta-27*)

**Document ID:** `05-miami-2027-optimal-design.md`  
**Owner:** `miami-dossier` (built on `optimize_miami_2027.py` & verified v1.1 physics core `calibration_check.py`)  
**Target Event:** Red Bull Flugtag Miami 2027 — Bayfront Park, Biscayne Bay (`301 Biscayne Blvd, Miami, FL 33132`)  
**Verification Code:** [`optimize_miami_2027.py`](file:///home/antigravity/flugtag-sim/verify/optimize_miami_2027.py) (reusing [`calibration_check.py`](file:///home/antigravity/flugtag-sim/verify/calibration_check.py); exact parity check `err = 0.000e+00 m`, `N = 400` Monte Carlo trials, pure Python 3 stdlib)  
**Unit Convention:** SI primary with Imperial equivalents in parentheses (or side-by-side table columns).

---

## Executive Summary

To win **Red Bull Flugtag Miami 2027** outright—dominating **Flight Distance** while leaving ample visual canvas for **10/10 Creativity and Showmanship**—an engineering team cannot simply copy the 2013 Long Beach world-record glider (*The Chicken Whisperers*, 78.64 m / 258 ft). Miami's hot, humid subtropical air ($\rho \approx 1.155\text{ kg/m}^3$, `-5.72%` below ISA), Bayfront Park's prevailing east-southeast (ESE) sea breeze coupled with Brickell skyline gust eddies, tidal deck-height variation (`20–30 ft`, with the October 2026 Miami USCG deck certified at **22 ft / 6.71 m**), and post-2012 US rules prohibiting head-first prone launch positions create a distinct multi-objective design optimum.

Through full 3-DOF longitudinal strip-theory optimization, Dryden/Ornstein–Uhlenbeck gust sweeps, 2.5g discrete-gust structural proof checks, and **400 randomized Miami race-day Monte Carlo flights**, this dossier locks the optimal 100%-legal competition craft: the ***Biscayne Manta-27***.

- **Winning Architecture:** Unbraced **Carbon / 7075-T6 Aluminum swept tailless flying wing** (`8.50 m / 27.89 ft` span, `14.66 m²` area, `26.0°` sweep, `-4.5°` washout, `reflex_flying_wing` airfoil) with **1.00 m split wingtip winglets** (`+0.65 m` upper / `-0.35 m` lower) and a **crouched armpit-hang pilot bay** launched from a **1.75 m high-CG detachable rolling dolly**.
- **Predicted Miami Distance (Design Atmosphere `29.5°C / 75% RH`, Rehearsed 4-Crew, `n_strips = 12`):**
  - **22 ft (`6.71 m`) Bayfront Pier (2026 USCG Standard):** **`68.0 m` (`223.2 ft`)** Calm (`0.5 m/s`) · **`79.3 m` (`260.1 ft`)** Light Onshore (`2.5 m/s`) · **`81.9 m` (`268.6 ft`)** ESE Sea Breeze (`4.5 m/s`) — **exceeding the 258 ft World Record in normal Miami afternoon breeze!**
  - **28 ft (`8.53 m`) Standard US Pier:** **`79.3 m` (`260.2 ft`)** Calm · **`98.2 m` (`322.3 ft`)** Light Onshore · **`97.2 m` (`318.8 ft`)** ESE Sea Breeze.
  - **30 ft (`9.14 m`) Historic Miami 2013 Pier:** **`84.8 m` (`278.4 ft`)** Calm · **`106.2 m` (`348.3 ft`)** Light Onshore · **`103.2 m` (`338.7 ft`)** ESE Sea Breeze.
- **Monte Carlo Race-Day Reliability (`N = 200` per pier, winds `0–6 m/s`, crosswinds `±45°`, turbulence `0–2.5 m/s`, pilot `55–75 kg`, temp `26–32°C`):**
  - **22 ft Pier:** **P10 = `30.4 m` (`100 ft`)**, **P50 = `72.0 m` (`236 ft`)**, **P90 = `87.0 m` (`285 ft`)**; **`0/200` spar snaps**, **`0/200` pitch flips**; beats Miami's 2013 winning distance (`120 ft`) in **`84.5%`** of randomized weather/crew draws and beats the `258 ft` World Record in **`26.0%`**.
  - **28 ft Pier:** **P10 = `46.8 m` (`154 ft`)**, **P50 = `86.4 m` (`283 ft`)**, **P90 = `111.4 m` (`366 ft`)**; **`0/200` spar snaps**, **`0/200` pitch flips**; beats Miami 2013 in **`93.5%`** and the World Record in **`67.5%`**.

---

## 1. Executive Spec Sheet & 2027 US Rule Compliance

### 1.1 Locked *Biscayne Manta-27* Technical Specification

| Parameter | Metric (SI) | Imperial (US) | Engineering Rationale / Notes |
| :--- | :--- | :--- | :--- |
| **Craft Designation** | `Biscayne Manta-27` | `Biscayne Manta-27` | Preset #9 (`biscayne_manta_2027`) |
| **Configuration** | Tailless swept flying wing | Tailless swept flying wing | Eliminates tail boom mass/drag; maximizes area & $e$ in 28×20×10 ft box |
| **Airfoil Section** | `reflex_flying_wing` ($t/c = 12\%$) | 12% reflexed flying-wing section | Built-in trailing-edge reflex ($\alpha_{L0}=-1.8^\circ, C_{m0}>0$) |
| **Wingspan ($b$)** | **8.50 m** | **27.89 ft** (`27 ft 10.6 in`) | `3.4 cm` (`1.3 in`) build margin under `28.0 ft` cap |
| **Root Chord ($c_r$)** | **2.35 m** | **7.71 ft** (`92.5 in`) | Deep center section accommodates crouched armpit bay + thick spar |
| **Tip Chord ($c_t$)** | **1.10 m** | **3.61 ft** (`43.3 in`) | Taper ratio $\lambda = 0.468$; delays tip stall & boosts structural depth |
| **Mean Aerodynamic Chord ($\bar{c}$)** | **1.80 m** | **5.91 ft** (`70.9 in`) | Reference chord for static margin ($SM$) |
| **Planform Wing Area ($S$)** | **14.66 m²** | **157.8 ft²** | Clears calm-air hot-Miami stall cliff (`+4.2%` larger than 2013 WR) |
| **Aspect Ratio ($AR$) / Oswald ($e_w$)** | **4.93** / **0.935** | **4.93** / **0.935** | Split winglets raise effective $AR_{\text{eff}} \approx 6.0$ |
| **Quarter-Chord Sweep ($\Lambda_{c/4}$)** | **26.0°** | **26.0°** | Maximizes yaw damping & elevon pitch lever arm within `3.56 m` length |
| **Dihedral ($\Gamma$) / Linear Washout ($\epsilon_t$)** | **+2.0°** / **-4.5°** | **+2.0°** / **-4.5°** | Gentle spiral stability without excessive crosswind roll coupling; benign root-first stall |
| **Split Wingtip Winglets ($h_{\text{WL}}$)** | **1.00 m** (`+0.65 m` up / `-0.35 m` down) | **3.28 ft** (`+25.6 in` / `-13.8 in`) | Twin articulated rudders (`±24°`, total $S_V = 1.36\,\text{m}^2$); saves `35 cm` vertical clearance |
| **Cradle Incidence ($i_w$) / Reflex Trim ($\delta_{\text{trim}}$)** | **+9.5°** / **+4.5°** (TE-up) | **+9.5°** / **+4.5°** | Immediate $L \approx W$ lift generation at ramp lip; zero dive burn |
| **Static Margin ($SM$) / CG Datum ($x_{\text{CG,S}}$)** | **+9.5% MAC** (`+0.095`) / **`+0.0726 m`** | **+6.7 in** fwd of NP | Sweet spot between glide efficiency and Brickell skyline gust resistance |
| **Controls** | Outboard elevons (`30% c`, `±22°`) + twist-grip winglet rudders (`±24°`) | Dual mechanical pushrods / Spectra cables | Full 3-axis authority (`control_mode = "elevon"`); backup weight shift `±0.20 m` |
| **Pilot Position** | **Crouched armpit-hang** (open bottom) | **Crouched armpit-hang** | 100% compliant with post-2012 US rules (no prone/head-first DQ risk, instant water egress) |
| **Airframe Mass ($m_{\text{airframe}}$)** | **29.1 kg** (`29.104 kg`) | **64.2 lb** | Carbon/7075-Al hybrid spar, XPS foam ribs, heat-shrunk Mylar skin |
| **Equipped Pilot Mass ($m_{\text{pilot}}$)** | **63.5 kg** (`62.0` + `1.5` gear) | **140.0 lb** | Athletic pilot + Red Bull helmet & PFD |
| **Airborne Flying Mass ($m_{\text{air}}$)** | **92.6 kg** | **204.2 lb** | Wing loading $W/S = 61.9\,\text{N/m}^2$ (`1.29 lb/ft²`) |
| **Detachable Launch Dolly ($m_{\text{cart}}$)** | **12.0 kg** | **26.5 lb** | 6061-Al frame, 4× 20" BMX slick tires ($C_{rr}=0.009$), stops at `x = +0.20 m` |
| **Total Launch Mass ($m_{\text{launch}}$)** | **104.6 kg** | **230.6 lb** | `76.8 kg` (`169.4 lb`) below 400 lb cap |
| **Overall Nose-to-Tail Length ($L$)** | **3.56 m** | **11.67 ft** | `2.54 m` (`8.33 ft`) below 20.0 ft cap |
| **Overall Height on Dolly ($H_{\text{tot}}$)** | **2.87 m** | **9.41 ft** | **`18.0 cm` (`7.1 in`) below 10.0 ft cap** (`gear_height = 1.75 m`) |
| **Stall Speed (Miami Design vs ISA)** | **8.77 m/s** vs **8.51 m/s** | **19.6 mph** vs **19.0 mph** | Miami `29.5°C, 75% RH, 1015 hPa` ($\rho = 1.1549\,\text{kg/m}^3$) |
| **Ultimate Root Moment ($M_{\text{ult}}$)** | **6,210 N·m** | **4,580 ft·lb** | Unbraced carbon/7075-Al (`s_reinf = 1.15`) |
| **2.5g Gust + Flare Proof Safety Factor** | **7.34×** (`846 N·m`, `13.6%` load) | **7.34×** | Nominal flight peak load only `8.8%`; worst-case 400-trial MC SF = **`3.64×`** |

### 1.2 2027 US Red Bull Flugtag Rule Compliance Matrix

Verified against official Red Bull Flugtag US 2026 Miami/Minneapolis rules and the USCG October 2026 Bayfront Park Federal Register filing (`91 FR 63497`, Doc. `2026-20491`):

| Rule Requirement | Official US Limit | *Biscayne Manta-27* Design | Margin / Verification | Status |
| :--- | :--- | :--- | :--- | :---: |
| **Max Wingspan** | `8.534 m` (`28.0 ft`) | **`8.50 m`** (`27.89 ft`) | **`-3.4 cm`** (`-1.3 in`) — survives scrutineer tape-measure tolerances | **PASS** |
| **Max Length (Nose-to-Tail)** | `6.096 m` (`20.0 ft`) | **`3.56 m`** (`11.67 ft`) | **`-2.54 m`** (`-8.33 ft`) | **PASS** |
| **Max Height (Pilot Crouched on Cart)** | `3.048 m` (`10.0 ft`) | **`2.87 m`** (`9.41 ft`) | **`-18.0 cm`** (`-7.1 in`) — accounts for tire pressure & deck unevenness | **PASS** |
| **Max Combined Weight (Craft + Pilot)** | `181.4 kg` (`400.0 lb`) | **`92.6 kg`** airborne / **`104.6 kg`** w/ dolly | **`-76.8 kg`** (`-169.4 lb`) even if scrutineers weigh dolly on scale | **PASS** |
| **Pilot Position & Egress** | Good crouch; **no head-first prone**, **no straps/harness**, **no enclosed capsule** | Open-bottom padded armpit bay; pilot hangs upright-crouched with immediate drop-out | Zero straps, zero latches, zero rigging wires near pilot | **PASS** |
| **Propulsion / Stored Energy** | Human muscle + gravity only; no motors, batteries, elastic bands, springs, catapults | Pure gravity glide + 4-pusher sprint; rigid mechanical linkage only | Zero stored elastic or electrical energy | **PASS** |
| **Original Homemade Build** | Built from scratch by team (no adapted hang gliders or aircraft) | Custom hot-wire XPS ribs, hand-bonded carbon/7075-Al spar, DIY Mylar skin | Documented build log + shop photos for tech inspection | **PASS** |
| **Positive Buoyancy & Marine Safety** | Must float; non-toxic, water-resistant, non-fragmenting; no sharp cockpit edges | `~0.14 m³` sealed closed-cell XPS foam (`~135 kg` buoyancy for `29.1 kg` airframe = **4.6×**) + sealed dolly tubes | Marine epoxy/tape; foam-padded cockpit bay; zero loose debris | **PASS** |
| **Team Size, Age & Swim Test** | 5 total (`1 pilot ≥ 18` + `4 pushers ≥ 16`), helmet + PFD, 100-yd unaided swim | 5-person rehearsed athletic squad; quick-shed rashguard swim costumes | Full compliance | **PASS** |
| **22-ft FAQ Contingency (Optional)** | Some event FAQs state `"< 22 ft wide"` | Removable outboard `0.925 m` tip sleeves shrink span to **`6.65 m` (`21.8 ft`)** in 10 min | Still flies **`32.1 m` (`105 ft`)** on 22 ft / **`44.4 m` (`146 ft`)** on 28 ft (`[4E]`) | **READY** |

### 1.3 Predicted Performance Matrix Across Pier Heights & Miami Wind Regimes

Direct 240 Hz RK4 (`n_wing_strips_half = 12`, `water_flare` autopilot, Miami Design Atmosphere `29.5°C / 75% RH / 1015 hPa`, rehearsed 4-pusher crew `CREW_MIAMI_VARSITY`, `optimize_miami_2027.py` Section `[4A]`):

| Bayfront Park Deck Height Scenario | Calm (`0.5 m/s`, `0°`, `0.0 m/s` updraft) | Light Onshore (`2.5 m/s`, `10°`, `+0.15 m/s` updraft) | ESE Sea Breeze (`4.5 m/s`, `15°`, `+0.25 m/s` updraft) |
| :--- | :---: | :---: | :---: |
| **20 ft (`6.10 m`) — October King Tide Low-Clearance** | `30.8 m` (`101.0 ft`, `3.2 s`) | **`74.0 m`** (`242.8 ft`, `9.0 s`) | **`77.6 m`** (`254.5 ft`, `11.7 s`) |
| **22 ft (`6.71 m`) — Modern US / Miami 2026 USCG Pier** | **`68.0 m`** (`223.2 ft`, `7.1 s`)* | **`79.3 m`** (`260.1 ft`, `9.6 s`) | **`81.9 m`** (`268.6 ft`, `12.3 s`) |
| **28 ft (`8.53 m`) — Standard US Pier** | **`79.3 m`** (`260.2 ft`, `8.1 s`) | **`98.2 m`** (`322.3 ft`, `11.5 s`) | **`97.2 m`** (`318.8 ft`, `14.2 s`) |
| **30 ft (`9.14 m`) — Historic Miami 2013 Pier** | **`84.8 m`** (`278.4 ft`, `8.6 s`) | **`106.2 m`** (`348.3 ft`, `12.4 s`) | **`103.2 m`** (`338.7 ft`, `15.0 s`) |

> **\*Aerodynamic Bifurcation Note on 22 ft Dead-Calm Air:** In dead-calm air (`0.5 m/s`) on a `22 ft` pier, the craft leaves the lip at $V_g = 7.82\,\text{m/s}$ ($V_a = 8.31\,\text{m/s}$), which is **`0.46 m/s` below Miami stall speed (`8.77 m/s`)**. At full spanwise resolution (`n_strips = 12` in `[4A]`), the craft accelerates cleanly through the dive pull-out and glides **`68.0 m` (`223.2 ft`)**; however, at coarser `n_strips = 6` discretization (Sections `[4C]`/`[3D]`, analogous to slight wing warp or a `0.25 m/s` push shortfall), that exact point sits right on a pull-out cliff where early water contact cuts distance to **`33.8 m` (`111 ft`)**. Meanwhile, with even a modest `2.5 m/s` (`5.6 mph`) onshore breeze—or on a `28 ft` pier—both `n_strips = 12` (`79.3 / 98.2 m`) and `n_strips = 6` (`78.6 / 97.0 m`) converge within `1.2%`! **Engineering takeaway:** Do not sacrifice push-crew sprint training or pilot mass discipline; crossing $V_a \ge 9.0\,\text{m/s}$ at the lip completely eliminates the 22 ft calm-air cliff.

---

## 2. Red Bull Flugtag Miami History & Why Miami Is Aerodynamically Different

### 2.1 Real-World Red Bull Flugtag Miami Benchmarks (Bayfront Park / Biscayne Bay)

Red Bull Flugtag has a storied waterfront history at **Bayfront Park (`301 Biscayne Blvd`)**, launching eastward off a cantilevered steel-truss flight deck directly into the Intracoastal waters of Biscayne Bay:

| Miami Edition | Date & Crowd | Verified Deck Height | Notable Winner & Distance | Strategic Takeaway for 2027 |
| :--- | :--- | :---: | :--- | :--- |
| **Miami 2010** | July 10, 2010 (North American tour opener) | ~25 ft (`7.6 m`) reported | Winning flight distance **54 ft (`16.5 m`)** (Red Bull guest James Stewart fell short on a motorless motorcycle) | Heavy theme builds rarely clear 60 ft in humid July air |
| **Miami 2013** | Sept 21, 2013 (`94,000` spectators; 5-city National Flugtag) | **30 ft (`9.14 m`)** ramp | **1st Place:** *The Flying Dead Zombie Attack* (Tampa Bay brain glider) — **120 ft (`36.6 m`)**; UM ASME *Enalpria* flew **60 ft (`18.3 m`)** | Same day *The Chicken Whisperers* flew **258 ft (`78.64 m`)** in Long Beach, CA. Clearing `120 ft` decisively wins Miami's distance benchmark |
| **Miami 2026** | Oct 31, 2026 (Halloween; `40,000` spectators; 24 competing + 5 honorary teams from `>200` applicants) | **22 ft (`6.71 m`)** confirmed by USCG Federal Register `91 FR 63497` & Univ. of Miami Engineering *(press recaps colloquially cited 30 ft)* | **1st Overall:** **KidSuper** (fashion-forward pencil costumes & skit, *not* longest flight); **2nd:** Miami's **Abuela Avengers** (*La Chancla*); **3rd:** Rockledge's **Yellow Brick Flyers**; People's Choice: *The Flying Anvils* | **Crucial Scoring Lesson:** Because judges weight **Distance + Creativity + Showmanship equally**, a sterile white sailplane can lose overall to a theatrical crowd favorite. We MUST pair a `260+ ft` airframe with a **zero-drag, 10/10 Miami theme & skit** (Section 6) |

### 2.2 Three Physical Factors That Make Miami Uniquely Challenging

#### 1. The Hot, Humid Subtropical Air Density Penalty ($\rho \approx 1.155\text{ kg/m}^3$)
Water vapor has a lower molar mass (`18.02 g/mol`) than dry air (`28.97 g/mol`), so Miami's combination of `29.5°C` (`85.1°F`) solar-heated deck air and `75% RH` Biscayne Bay humidity significantly thins the air compared to ISA (`1.225 kg/m³`) or even Long Beach, CA (`1.188 kg/m³`). From `optimize_miami_2027.py` Sections `[1]` and `[4B]`:

| Atmospheric Condition | Air Density $\rho$ ($\text{kg/m}^3$) | $\Delta\rho$ vs ISA | $V_{\text{stall}}$ Multiplier | *Biscayne Manta-27* $V_{\text{stall}}$ | 22 ft Pier (`2.5 m/s` Onshore) | 28 ft Pier (`2.5 m/s` Onshore) |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: |
| **ISA Cool Dry** (`15.0°C`, `0% RH`, `1013.25 hPa`) | `1.2250` | `+0.00%` | `1.0000×` | `8.51 m/s` | `81.63 m` (`267.8 ft`) | `101.56 m` (`333.2 ft`) |
| **Long Beach 2013 Baseline** (`22.0°C`, `65% RH`) | `1.1883` | `-3.00%` | `1.0153×` | `8.64 m/s` | `80.10 m` (`262.8 ft`) | `99.33 m` (`325.9 ft`) |
| **Miami Cool Nov Morning** (`26.0°C`, `70% RH`, `1015 hPa`) | `1.1716` | `-4.36%` | `1.0225×` | `8.70 m/s` | — | — |
| **Miami Design Point** (`29.5°C`, `75% RH`, `1015 hPa`) | **`1.1549`** | **`-5.72%`** | **`1.0299×`** | **`8.77 m/s`** | **`78.62 m`** (`257.9 ft`)* | **`97.05 m`** (`318.4 ft`)* |
| **Miami Hot Humid** (`30.0°C`, `75% RH`, `1013.25 hPa`) | `1.1505` | `-6.08%` | `1.0318×` | `8.79 m/s` | — | — |
| **Miami Peak Heatwave** (`32.5°C`, `80% RH`, `1012 hPa`) | `1.1366` | `-7.22%` | `1.0382×` | `8.84 m/s` | `77.83 m` (`255.4 ft`) | `95.77 m` (`314.2 ft`) |

*\*Note: Section `[4B]` evaluates all four atmospheres consistently at `n_strips = 6` (`240 Hz`) to isolate pure psychrometric sensitivity: Miami's `-5.72%` density drop costs **`3.01 m` (`9.9 ft`) on a 22 ft pier** and **`4.51 m` (`14.8 ft`) on a 28 ft pier** compared to ISA (`3.80 m / 5.79 m` lost in a `32.5°C` heatwave). Crucially, look at Section `[2]` below: dropping the 2013 Long Beach WR craft (`14.1 m²`, `98.0 kg`, Miami $V_{\text{stall}} = 9.10\,\text{m/s}$) directly into calm Miami heat causes it to plummet to **`26.4 m` (`86.6 ft`)**! Increasing wing area to **`14.66 m²`** while cutting airborne mass to **`92.6 kg`** buys back `0.33 m/s` of stall speed and restores full calm-air pull-out.*

#### 2. Bayfront Park ESE Trade Winds, Brickell Skyline Eddies & Tidal Deck Height
- **Favorable East-Facing Launch Axis:** Bayfront Park's pier faces roughly East into Biscayne Bay (`~085°–105°`), aligning cleanly with South Florida's prevailing late-morning/afternoon **ESE onshore sea breeze (`2.5–4.5 m/s`, `10°–15°` oblique)**. A `2.5 m/s` onshore breeze adds instant lip airspeed (`7.82 -> 10.24 m/s`, well above `8.77 m/s` stall) plus a modest `+0.15 m/s` pier-wall ridge updraft right past the lip.
- **Brickell / Downtown Miami Mechanical Eddies:** Immediately behind and southwest of Bayfront Park stands a dense wall of 150–260 m high-rise towers along Biscayne Blvd. When synoptic wind shifts oblique (`30°–45°` cold-front or passing cumulus outflow), turbulent wakes produce sudden velocity fluctuations ($\sigma_u = 1.0\text{–}1.8\,\text{m/s}$). A lightly damped flying wing with $SM < +6\%$ risks violent nose-up gust stalls; locking **$SM = +9.5\%$ MAC** and **$26.0^\circ$ sweep** keeps pitch excursions bounded (`0/200` flips in Monte Carlo).
- **Biscayne Bay King Tides:** October–November Miami events coincide with South Florida's seasonal **King Tides**, which can raise Biscayne Bay water level by `0.4–0.6 m` (`1.5–2.0 ft`), turning a nominal `22 ft` pier into an effective `20 ft` (`6.10 m`) drop. Designing the craft to fly `74.0–77.6 m` (`243–255 ft`) even from a `20 ft` King Tide deck (`[4A]`) provides massive venue insurance.

#### 3. Optimizing Inside the Post-2012 10 ft (`3.05 m`) Legal Height Envelope
Pre-2013 record crafts used 15–18 ft rolling scaffold towers to manufacture altitude. Post-2012 US rules cap total height on the launch cart at **`10.0 ft` (`3.048 m`)**. Inside this vertical box, two distance multipliers directly compete:
1. **Launch Dolly CG Elevation ($h_{\text{CG}}$):** Every `+10 cm` of initial CG elevation is multiplied by effective glide ratio ($L/D \approx 11\text{–}12$) into **`+1.1–1.2 m` (`+3.6–4.0 ft`) of extra distance**.
2. **Wingtip Winglet Height ($h_{\text{WL}}$):** Tall vertical winglets suppress tip vortices under the 28 ft span cap, boosting Oswald efficiency from $e = 0.792$ (`0 m` winglet) to $e = 0.935$ (`1.00 m` winglet)—worth **`+11–16 m`**.

**The *Biscayne Manta-27* Solution — 65/35 Split Winglets:** Traditional upward-only winglets (`1.00 m` all above the tip) force the dolly down to `h_CG <= 1.55 m` to clear `3.05 m`. By splitting our `1.00 m` winglet into **`+0.65 m` upper fin and `-0.35 m` lower ventral fin** (both still clearing the deck by `> 1.3 m` on the dolly and clearing water until final flare!), we recover `35 cm` of vertical headroom—raising the launch dolly CG to **`1.75 m`** while keeping total height at **`2.87 m` (`9.41 ft`)** with a generous **`+18.0 cm` (`+7.1 in`)** scrutineer margin!

---

## 3. Quantitative Trade Study & Sensitivity Analysis

All tables in this section are reproduced directly from [`optimize_miami_2027.py`](file:///home/antigravity/flugtag-sim/verify/optimize_miami_2027.py) executed against the verified v1.1 3-DOF core (`calibration_check.py`). The composite optimization metric weights Miami's three wind regimes (`25%` Calm `0.5 m/s`, `40%` Light Onshore `2.5 m/s`, `35%` ESE Sea Breeze `4.5 m/s`) averaged equally across `22 ft` and `28 ft` piers.

### 3.1 Architecture Trade Study (`[2]` — Strict 2027 Miami Rules, `29.5°C / 75% RH`, `240 Hz`)

| Candidate Architecture | $S$ ($\text{m}^2$) | Airborne Mass ($\text{kg}$) | $H_{\text{tot}}$ ($\text{m}$) | Miami $V_{\text{st}}$ ($\text{m/s}$) | 22 ft Calm | 22 ft `2.5` | 22 ft `4.5` | 28 ft Calm | 28 ft `2.5` | 28 ft `4.5` | **Comp.** | **2.5g SF** | Verdict |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :--- |
| **A1: Swept Flying Wing (Crouched LEGAL)** | **15.7** | **93.6** | **2.83** | **8.48** | **67.1 m** | **78.1 m** | **79.5 m** | **79.3 m** | **97.6 m** | **96.0 m** | **84.2 m** | **7.67×** | **WINNER (100% Legal)** |
| **A2:** Swept Flying Wing *(Prone — DQ Risk)* | 15.7 | 93.6 | 2.83 | 8.48 | 67.0 m | 80.9 m | 82.8 m | 81.2 m | 103.7 m | 102.5 m | 87.9 m | 7.64× | **REJECTED** (violates crouch/no-head-first rule for only `+3.7 m`) |
| **B1:** T-Tail Sailplane (`selig_s1223`) | 11.5 | 93.2 | 2.72 | 8.26 | 66.9 m | 71.6 m | 65.9 m | 81.3 m | 83.7 m | 74.6 m | 74.2 m | 5.25× | `-10.0 m` vs A1; tail drag & high-$C_{D0}$ camber hurt in sea breeze |
| **B2:** T-Tail Sailplane (`eppler_423`) | 12.3 | 94.0 | 2.72 | 8.29 | 68.7 m | 73.9 m | 68.5 m | 83.7 m | 86.5 m | 78.7 m | 76.9 m | 5.38× | Best tailed craft, still **`-7.3 m`** behind A1 |
| **C:** Carbon Biplane Box-Wing (`clark_y`) | 22.1 | 110.6 | 2.68 | 7.79 | 67.9 m | 72.0 m | 66.6 m | 80.6 m | 82.4 m | 74.0 m | 74.0 m | 23.59× | Low stall speed, but Prandtl–Munk interference + strut drag kill glide |
| **Ref:** 2013 WR *Chicken Whisperers* (in Miami) | 14.1 | 98.0 | 3.04 | 9.10 | **26.4 m** | 74.4 m | 82.3 m | 73.6 m | 91.8 m | 97.1 m | 77.1 m | 3.80× | Stalls off 22 ft calm lip in Miami heat; only `0.8 cm` height margin |

**Key Architectural Finding:** Under a hard `28 ft` span cap, **A1 (Crouched Swept Flying Wing)** beats the best high-lift T-tail sailplane (`B2`) by **`+7.3 m` composite** (`+11.1 m` on `28 ft / 2.5 m/s`) because every gram and square meter of wetted area goes into the primary lifting wing and tip winglets rather than a non-lifting tail boom and horizontal stabilizer. Meanwhile, going **Prone (A2)** buys only `+2.8 m` on a 22 ft pier (`+3.7 m` composite) while exposing the team to immediate **safety scrutineer disqualification** under US Red Bull Flugtag's explicit *"pilot must be in a good crouch position"* / no head-first launch rule.

### 3.2 Wing Planform, Chord & Aspect Ratio Sweep (`[3A]` — Span `8.50 m`, Sweep `24°`)

| $c_r$ ($\text{m}$) | $c_t$ ($\text{m}$) | $\lambda$ | $S$ ($\text{m}^2$) | $AR$ | $m_{\text{air}}$ ($\text{kg}$) | Miami $V_{\text{st}}$ ($\text{m/s}$) | 22 ft Calm | 22 ft `2.5` | 22 ft `4.5` | 28 ft `2.5` | **Comp.** | Mean $L/D$ |
| :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| 1.80 | 0.80 | 0.44 | 11.05 | 6.54 | 89.2 | 9.87 | 23.1 m | 76.2 m | 85.5 m | 93.7 m | 73.12 m | 12.49 |
| 2.00 | 0.90 | 0.45 | 12.32 | 5.86 | 90.3 | 9.41 | 26.4 m | 77.8 m | 84.6 m | 96.3 m | 79.85 m | 12.07 |
| 2.15 | 1.00 | 0.47 | 13.39 | 5.40 | 91.4 | 9.08 | 29.5 m | 78.4 m | 83.1 m | 97.4 m | 80.18 m | 11.75 |
| 2.25 | 1.05 | 0.47 | 14.02 | 5.15 | 92.0 | 8.90 | 31.9 m | 78.6 m | 82.3 m | 97.6 m | 80.40 m | 11.57 |
| **2.35** | **1.10** | **0.47** | **14.66** | **4.93** | **92.6** | **8.73** | **67.1 m** | **78.5 m** | **81.4 m** | **97.6 m** | **84.62 m** | **11.39** |
| 2.45 | 1.15 | 0.47 | 15.30 | 4.72 | 93.2 | 8.57 | 67.2 m | 78.3 m | 80.4 m | 97.2 m | 84.24 m | 11.21 |
| 2.55 | 1.20 | 0.47 | 15.94 | 4.53 | 93.8 | 8.43 | 66.0 m | 77.9 m | 79.3 m | 96.6 m | 83.64 m | 11.03 |
| 2.70 | 1.30 | 0.48 | 17.00 | 4.25 | 94.8 | 8.21 | 65.8 m | 77.2 m | 77.4 m | 95.5 m | 82.66 m | 10.74 |
| 2.90 | 1.40 | 0.48 | 18.27 | 3.95 | 96.1 | 7.97 | 65.3 m | 76.1 m | 74.7 m | 94.0 m | 81.18 m | 10.43 |

**Sharp Optimum at `c_root = 2.35 m, c_tip = 1.10 m` (`S = 14.66 m²`):** Below `14.02 m²`, high $AR$ looks seductive on paper (`L/D = 12.49`), yet `22 ft Calm` collapses from `67.1 m` to `23–32 m` because stall speed exceeds `8.90 m/s`! Above `14.66 m²`, falling aspect ratio ($AR < 4.7$) and extra wing mass steadily erode sea-breeze penetration (`81.4 -> 74.7 m`).

### 3.3 Sweep Angle & Linear Washout Trade-Off (`[3B]`)

| Sweep ($\Lambda_{c/4}$) | Washout ($\epsilon_t$) | Overall Length ($\text{m}$) | Miami $V_{\text{st}}$ ($\text{m/s}$) | 22 ft Calm | 22 ft `2.5` | 22 ft `4.5` | **Comp.** | Gusty ($\sigma=1.5$) Avg |
| :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| 16.0° | -4.5° | 3.06 | 8.62 | 25.5 m | 70.6 m | 79.9 m | 69.41 m | 56.1 m |
| 18.0° | -4.5° | 3.15 | 8.64 | 27.1 m | 72.8 m | 81.1 m | 76.03 m | 56.9 m |
| 20.0° | -4.5° | 3.25 | 8.67 | 28.8 m | 74.8 m | 81.7 m | 77.75 m | 58.2 m |
| 22.0° | -3.5° | 3.35 | 8.70 | 29.5 m | 75.8 m | 82.6 m | 78.59 m | 59.0 m |
| 22.0° | -4.5° | 3.35 | 8.70 | 30.8 m | 76.7 m | 82.0 m | 79.15 m | 68.2 m |
| 22.0° | -5.5° | 3.35 | 8.70 | 33.0 m | 77.2 m | 80.9 m | 79.56 m | 68.1 m |
| 24.0° | -3.5° | 3.45 | 8.73 | 31.1 m | 77.5 m | 83.0 m | 79.98 m | 69.4 m |
| 24.0° | -4.5° | 3.45 | 8.73 | 33.5 m | 78.3 m | 82.0 m | 80.43 m | 69.7 m |
| 24.0° | -5.5° | 3.45 | 8.73 | 67.1 m | 78.6 m | 80.7 m | 84.45 m | 69.8 m |
| 26.0° | -3.5° | 3.56 | 8.77 | 33.0 m | 78.4 m | 82.3 m | 80.27 m | 70.1 m |
| **26.0°** | **-4.5°** | **3.56** | **8.77** | **67.8 m** | **78.9 m** | **81.0 m** | **84.58 m** | **70.6 m** |
| 26.0° | -5.5° | 3.56 | 8.77 | 66.3 m | 78.9 m | 79.4 m | 83.78 m | 70.3 m |
| 28.0° | -4.5° | 3.73 | 8.80 | 68.3 m | 79.1 m | 79.9 m | 84.13 m | 71.2 m |

**Why `26.0°` Sweep + `-4.5°` Washout Wins:** Sweeping from `20°` to `26°` lengthens the outboard elevon and winglet-rudder moment arm by `+31 cm`, amplifying flare control authority and pitch damping (`Gust_1.5m` jumps from `58.2 m` to **`70.6 m`**) without incurring the `28°` spanwise-flow lift penalty (`-1.1 m` in sea breeze).

### 3.4 10 ft (`3.05 m`) Legal Height Envelope Optimization (`[3C]`)

| Vertical Stack Configuration | Dolly $h_{\text{CG}}$ ($\text{m}$) | Winglet $h_{\text{WL}}$ ($\text{m}$) | Upper Frac | $H_{\text{tot}}$ ($\text{m}$) | Margin to `3.05 m` | Oswald $e_w$ | 22 ft Calm | 22 ft `2.5` | 22 ft `4.5` | 28 ft `2.5` | **Comp.** |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| Low Cart, No Winglet | 0.90 | 0.00 | 1.00 | 1.37 | `+168.0 cm` | 0.792 | 33.6 m | 67.6 m | 68.1 m | 81.3 m | 68.56 m |
| Low Cart, Tall Top WL | 1.20 | 0.98 | 1.00 | 2.65 | `+40.0 cm` | 0.935 | 31.7 m | 74.7 m | 77.6 m | 91.8 m | 76.27 m |
| Std CW Cart, Top WL | 1.55 | 0.95 | 1.00 | 2.97 | `+8.0 cm` | 0.934 | 66.9 m | 77.6 m | 79.9 m | 95.5 m | 83.30 m |
| High Dolly, Short WL | 1.75 | 0.55 | 1.00 | 2.77 | `+28.0 cm` | 0.874 | 67.4 m | 77.0 m | 77.9 m | 94.1 m | 82.23 m |
| Opt Split WL (68/32) | 1.68 | 0.98 | 0.68 | 2.81 | `+23.3 cm` | 0.935 | 67.7 m | 78.8 m | 80.9 m | 97.0 m | 84.40 m |
| **Max Legal Split WL (Selected)** | **1.75** | **1.00** | **0.65** | **2.87** | **`+18.0 cm`** | **0.935** | **68.0 m** | **79.3 m** | **81.4 m** | **97.7 m** | **84.97 m** |
| Ultra-High Split WL *(tip-over ergonomic cap)* | 1.80 | 1.00 | 0.60 | 2.87 | `+18.0 cm` | 0.935 | 68.3 m | 79.8 m | 81.7 m | 98.4 m | 85.43 m |

**Result:** Selecting **`gear_height = 1.75 m`** with **`1.00 m` 65/35 split winglets** captures `+16.4 m` over an un-wingleted low cart and `+1.67 m` over the 2013 WR stack while **more than doubling scrutineer height margin** (`+18.0 cm` vs `+8.0 cm`) and keeping the pilot entry height ergonomic for the 4-pusher sprint.

### 3.5 Cradle Incidence, Reflex Trim & Dolly Release Stop (`[3D]`)

| Incidence ($i_w$) | Static Reflex Trim | $V_{\text{lip}}$ ($\text{m/s}$) | $q_{\text{lip}}$ ($\text{°/s}$) | $\theta_{\text{lip}}$ ($\text{°}$) | 22 ft Calm | 22 ft `2.5` | 22 ft `4.5` | **Comp.** |
| :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| 7.5° | +4.5° | 7.98 | -1.6°/s | -0.2° | 30.8 m | 77.4 m | 84.0 m | 79.95 m |
| 8.5° | +4.5° | 7.98 | -2.1°/s | -0.2° | 32.7 m | 78.4 m | 83.1 m | 80.54 m |
| 8.5° | +5.5° | 7.98 | -1.2°/s | -0.2° | 67.8 m | 79.1 m | 82.0 m | 84.92 m |
| **9.5°** | **+4.5°** | **7.97** | **-1.9°/s** | **-0.2°** | **67.9 m** | **79.1 m** | **81.9 m** | **85.05 m** |
| 9.5° | +5.5° | 7.97 | -1.6°/s | -0.2° | 68.2 m | 79.5 m | 80.8 m | 84.87 m |
| 10.5° | +4.5° | 7.95 | -2.5°/s | -0.2° | 68.2 m | 79.4 m | 79.6 m | 84.53 m |
| 11.5° | +4.5° | 7.94 | -2.3°/s | -0.2° | 68.5 m | 79.4 m | 76.5 m | 82.91 m |

**Dolly Stop Position Sensitivity (`x_cart_stop`, `240 Hz`):**

| Dolly Stop $x_{\text{stop}}$ ($\text{m}$ past lip for front axle) | Calm $V_{\text{lip}}$ ($\text{m/s}$) | Lip Pitch Rate $q_{\text{lip}}$ | Calm Dist (`n=6`) | `2.5 m/s` Dist | Tip-Off Assessment |
| :---: | :---: | :---: | :---: | :---: | :--- |
| `-0.15 m` (stops early) | 7.95 | `+3.4 °/s` | 32.6 m | 77.9 m | Slight nose-up pop |
| `-0.05 m` | 7.95 | `+3.1 °/s` | 32.8 m | 78.1 m | Slight nose-up pop |
| `+0.10 m` | 7.96 | `+0.5 °/s` | 33.3 m | 78.4 m | Neutral |
| **`+0.20 m` (Selected)** | **7.96** | **`-2.0 °/s`** | **33.8 m** | **78.6 m** | **Zero-tip-off optimum (`|q_lip| < 8 °/s`)** |
| `+0.55 m` (overhangs lip) | 7.99 | `-12.3 °/s` | 68.0 m | 79.5 m | Moderate nose-down kick (risky in gust/snag) |
| `+0.85 m` (severe overhang) | 8.00 | `-16.9 °/s` | 68.1 m | 80.2 m | High tip-off risk (`q_lip = -16.9 °/s`) |

### 3.6 CG / Static Margin Sweep — Distance vs. Skyline Gust Stability (`[3E]`)

Evaluated across calm/breeze flights plus `N = 12` severe Brickell gust trials (`4.5 m/s` breeze + `sigma_turb = 1.8 m/s` Dryden turbulence):

| Static Margin ($SM$) | $x_{\text{CG,S}}$ ($\text{m}$) | 22 ft Calm | 22 ft `2.5` | 22 ft `4.5` | Gust Mean (`1.8 m/s`) | **Gust P10** | Max Pitch | Exceeds `±42°` | Engineering Assessment |
| :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :--- |
| `+0.020` | `-0.062` | 64.4 m | 65.8 m | 59.0 m | 40.9 m | 20.9 m | `+38.6°` | 25.0% | Under-damped; severe gust porpoising |
| `+0.040` | `-0.026` | 65.3 m | 70.3 m | 64.4 m | 49.4 m | 26.2 m | `+33.7°` | 8.3% | Marginal gust recovery |
| `+0.060` | `+0.010` | 68.8 m | 76.3 m | 72.1 m | 55.9 m | 30.5 m | `+42.0°` | 16.7% | Pitch-up gust spikes |
| `+0.080` | `+0.046` | 68.1 m | 80.5 m | 78.7 m | 67.8 m | 49.3 m | `+36.6°` | 16.7% | Fast, but 2/12 high-angle excursions |
| **`+0.095` (Locked)** | **`+0.073`** | **67.9 m** | **79.1 m** | **81.9 m** | **66.0 m** | **`50.2 m`** | **`+34.6°`** | **8.3%*** | **Peak Gust P10 (`50.2 m`); `0/200` flips in full MC!** |
| `+0.110` | `+0.100` | 28.8 m | 75.2 m | 82.7 m | 65.0 m | 46.2 m | `+29.2°` | 8.3% | Too nose-heavy — collapses calm 22 ft pull-out |
| `+0.130` | `+0.136` | 25.2 m | 71.3 m | 78.8 m | 60.4 m | 37.0 m | `+42.2°` | 8.3% | Excessive trim drag; nose-heavy |
| `+0.160` | `+0.190` | 23.1 m | 27.9 m | 69.8 m | 52.4 m | 29.3 m | `+38.8°` | 8.3% | Unrecoverable nose-heavy lawn dart |

*\*Note on `[3E]` screening vs `[5]` full Monte Carlo:* In the extreme `sigma = 1.8 m/s` screening burst (`12` trials), the single `8.3%` (`1/12`) threshold trip at `SM = +0.095` was a steep nose-down downdraft excursion (`min_pitch < -42°`), **not** a pitch-up backflip (`MaxPitch` stayed safely at `+34.6°`). In the full `N = 200` per-pier Monte Carlo (`[5]`), `SM = +0.095` achieves **`0/200` pitch flips (`> +45°`) on both 22 ft and 28 ft piers**.

### 3.7 Material, Spar Reinforcement & Budget Build Trade-Off (`[3F]`)

Tested under the **Extreme 2.5g Miami Gust + Olympic Push + Flare Proof Case** (`5.5 m/s` ESE breeze + sudden 1-cosine `+3.5 m/s` headwind & `+2.8 m/s` vertical updraft right after lip exit):

| Material Tier & Bracing | $m_{\text{air}}$ ($\text{kg}$) | $M_{\text{ult}}$ ($\text{N}\cdot\text{m}$) | Nom. Load % | Proof Moment ($\text{N}\cdot\text{m}$) | Proof Load % | **2.5g SF** | 22 ft `2.5` | 28 ft `2.5` | Status |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| Carbon/7075-Al (`s=1.00`) | 92.3 | 5,400 | 10.1% | 845 | 15.7% | 6.39× | 79.5 m | 98.5 m | PASS |
| **Carbon/7075-Al (`s=1.15`, Locked)** | **92.6** | **6,210** | **8.8%** | **846** | **13.6%** | **7.34×** | **79.3 m** | **98.2 m** | **PASS (Selected)** |
| Carbon/7075-Al (`s=1.30`) | 93.0 | 7,020 | 7.8% | 848 | 12.1% | 8.28× | 79.1 m | 97.9 m | PASS |
| **6061/7075-Al Budget (`s=1.15`)** | 100.2 | 3,680 | 15.5% | 876 | 23.8% | 4.20× | **75.1 m** | **91.5 m** | PASS (`-4.2 m` / half cost) |
| 6061-Al + Wire Brace (`s=1.00`) | 102.2 | 8,000 | 7.5% | 918 | 11.5% | 8.71× | 74.2 m | 90.1 m | PASS (wire drag penalty) |
| Spruce/Bamboo Unbraced (`s=1.20`) | 103.8 | 2,160 | 25.9% | 886 | 41.0% | 2.44× | 73.4 m | 88.7 m | PASS (lowest margin) |
| Spruce/Bamboo + Wire (`s=1.00`) | 105.7 | 4,500 | 12.8% | 918 | 20.4% | 4.90× | 72.8 m | 87.6 m | PASS |

### 3.8 Push-Crew Sprint Speed, Pilot Mass & Brickell Crosswind Sensitivities (`[4C]`, `[4D]`, `[4F]`)

#### Push-Crew Biomechanical Sensitivity (`[4C]`, `n_strips = 6`)

| 4-Pusher Crew Tier | $V_{\text{lip}}$ ($\text{m/s}$) | $t_{\text{run}}$ ($\text{s}$) | 22 ft Calm | 22 ft `2.5 m/s` | 28 ft Calm | 28 ft `2.5 m/s` |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: |
| Office / Casual (`F0=450 N, v0=6.5 m/s`) | 5.67 | 5.58 s | `14.5 m` (`48 ft`) | `22.6 m` (`74 ft`) | `17.9 m` (`59 ft`) | `63.1 m` (`207 ft`) |
| Recreational Fit (`F0=580 N, v0=7.6 m/s`) | 6.68 | 4.78 s | `21.0 m` (`69 ft`) | `63.7 m` (`209 ft`) | `25.3 m` (`83 ft`) | `78.7 m` (`258 ft`) |
| Varsity Athletes (`F0=700 N, v0=8.6 m/s`) | 7.57 | 4.26 s | `28.8 m` (`95 ft`) | `75.0 m` (`246 ft`) | `75.4 m` (`247 ft`) | `93.0 m` (`305 ft`) |
| **Miami Rehearsed (`F0=740 N, v0=8.9 m/s`)** | **7.82** | **4.14 s** | **`33.8 m` (`111 ft`)*** | **`78.6 m` (`258 ft`)** | **`78.4 m` (`257 ft`)** | **`97.0 m` (`318 ft`)** |
| Olympic Bobsled (`F0=900 N, v0=9.8 m/s`) | 8.68 | 3.73 s | **`77.1 m` (`253 ft`)** | **`89.9 m` (`295 ft`)** | **`93.7 m` (`307 ft`)** | **`107.7 m` (`353 ft`)** |

*\*Note: `68.0 m` (`223.2 ft`) at `n_strips = 12` in `[4A]`; see Section 1.3 bifurcation analysis. Jumping from an untrained office crew (`5.67 m/s`) to a rehearsed athletic crew (`7.82 m/s`) adds **`+56.0 m` (`+184 ft`)** on a 22 ft pier!*

#### Pilot Mass Sensitivity (`[4D]`, `2.5 m/s` Onshore, `n_strips = 6`)

| Equipped Pilot Mass (incl. `1.5 kg` PFD/Helmet) | Airborne Mass | Miami $V_{\text{st}}$ | 22 ft Pier | 28 ft Pier | Sensitivity Slope |
| :---: | :---: | :---: | :---: | :---: | :--- |
| `55.0 kg` (`121.3 lb`) | `84.1 kg` | `8.36 m/s` | `83.7 m` (`274.6 ft`) | `103.8 m` (`340.5 ft`) | **`-0.53 m` per `+1 kg`** (22 ft) |
| `60.0 kg` (`132.3 lb`) | `89.1 kg` | `8.60 m/s` | `80.7 m` (`264.9 ft`) | `100.2 m` (`328.6 ft`) | **`-0.79 m` per `+1 kg`** (28 ft) |
| **`63.5 kg` (`140.0 lb`, Design Baseline)** | **`92.6 kg`** | **`8.77 m/s`** | **`78.6 m` (`257.9 ft`)** | **`97.0 m` (`318.4 ft`)** | Optimal athletic pilot target |
| `68.0 kg` (`149.9 lb`) | `97.1 kg` | `8.98 m/s` | `76.1 m` (`249.8 ft`) | `93.1 m` (`305.5 ft`) | Still exceeds 250 ft on 22 ft! |
| `75.0 kg` (`165.3 lb`) | `104.1 kg` | `9.30 m/s` | `73.0 m` (`239.6 ft`) | `87.9 m` (`288.5 ft`) | Noticeable dive-pullout loss |

#### Brickell `45°` Cold-Front Crosswind Stress Test (`[4F]` — `5.0 m/s @ 45°`, $W_{\text{head}}=W_{\text{cross}}=3.54\,\text{m/s}$, $\sigma=1.5\,\text{m/s}$, `N=12`)
- **22 ft Pier:** Mean = **`52.8 m` (`173.1 ft`)**, Min = `34.0 m`, Max = `103.6 m` (`crab_factor = 0.990`).
- **28 ft Pier:** Mean = **`67.1 m` (`220.2 ft`)**, Min = `44.2 m`, Max = `114.8 m` (`crab_factor = 0.990`).

### 3.9 Monte Carlo Race-Day Gust Robustness (`[5]` — `N = 400` Seeded Trials)

Distributions sampled simultaneously across every trial: Wind `0–6 m/s` (mode `3.0 m/s`), Wind Direction `-45°..+45°` (mode `+10°`), Dryden Turbulence $\sigma_u \in [0, 2.5]\,\text{m/s}$, Pier Updraft `-0.15..+0.40 m/s`, Temp `26–32°C`, RH `65–80%`, Pilot Mass `55–75 kg`, Crew Strength `0.80–1.12×`, Crew Sync delta `-0.15..+0.07`, and `25%` probability of non-zero cart snag (`0–0.04`):

| Metric (`N = 200` Trials per Deck) | **22 ft (`6.71 m`) Bayfront Pier** | **28 ft (`8.53 m`) Bayfront Pier** |
| :--- | :---: | :---: |
| **Mean Distance ± 1$\sigma$** | **`65.3 ± 21.8 m`** (`214.1 ft`) | **`83.7 ± 24.0 m`** (`274.7 ft`) |
| **P5 / P10 (Worst-Decile Floor)** | `25.7 m` / **`30.4 m` (`100 ft`)** | `34.2 m` / **`46.8 m` (`154 ft`)** |
| **P25 / P50 (Median) / P75** | `49.7 m` / **`72.0 m` (`236 ft`)** / `79.0 m` | `73.3 m` / **`86.4 m` (`283 ft`)** / `97.9 m` |
| **P90 (Favorable Breeze Upside)** | **`87.0 m` (`285 ft`)** | **`111.4 m` (`366 ft`)** |
| **Structural Spar Snaps** | **`0 / 200`** (`0.0%`) | **`0 / 200`** (`0.0%`) |
| **Pitch-Up Flips (`> +45°`)** | **`0 / 200`** (`0.0%`) | **`0 / 200`** (`0.0%`) |
| **Steep Nose-Down Tip-Offs (`< -35°`)** | `5 / 200` (`2.5%` — weak crew + heavy pilot + snag tail) | `16 / 200` (`8.0%` — steep downdraft dive recoveries) |
| **P95 / Max Peak Spar Load % (Min SF)** | `17.1%` / **`22.0%` (`Min SF = 4.54×`)** | `18.1%` / **`27.5%` (`Min SF = 3.64×`)** |
| **Prob. of Beating Miami 2013 Win (`120 ft / 36.6 m`)** | **`84.5%`** | **`93.5%`** |
| **Prob. of Beating World Record (`258 ft / 78.64 m`)** | **`26.0%`** | **`67.5%`** |

---

## 4. Buildable Engineering BOM, Weight Budget (to 0.1 kg), Cost & Structural Proof-Test Plan

### 4.1 Itemized Bill of Materials, Exact Mass Budget & Estimated Cost

Mass roll-ups match `optimize_miami_2027.py` Section `[7]` exact BOM outputs (`airframe = 29.104 kg`, `airborne = 92.604 kg`, `launch = 104.604 kg`) to `0.1 kg`:

| Sub-Assembly & Component | Specification & Off-the-Shelf Sourcing | Mass ($\text{kg}$) | Mass ($\text{lb}$) | Est. Cost (USD) |
| :--- | :--- | :---: | :---: | :---: |
| **1. Wing Structure, Ribs & Skin** *(Sim group: `12.463 kg`)* | | **12.5** | **27.5** | **\$960** |
| — Hot-wire CNC XPS Foam Ribs (28 ribs, 30 cm spacing) | 1" (`25 mm`) Owens Corning Foamular 250 closed-cell XPS (`28 kg/m³`), lightning-holed | 4.3 | 9.5 | \$180 |
| — Leading-Edge Foam D-Box Shell (`0–22% c`) | 12 mm bent XPS sheet + 2-ply 50 g/m² fiberglass/epoxy tape at root nose | 3.4 | 7.5 | \$240 |
| — Trailing-Edge Carbon/Spruce Spar & Elevon Hinge Strips | 6×6 mm pultruded carbon pultrusion TE + 1.2 m × 2 outboard elevons (`30% c`) | 2.1 | 4.6 | \$220 |
| — Heat-Shrunk Mylar Wing Covering & Double-Sided Bonding | `2 mil` (`50 µm`) metallized/clear heat-shrink Mylar film (`~32 m²` top + bottom) + 3M 9474LE tape | 1.9 | 4.2 | \$210 |
| — Structural Marine Epoxy, Microballoons & Fiber Tape | West System 105/206 marine epoxy fillets & root rib shear webs | 0.8 | 1.8 | \$110 |
| **2. Primary & Secondary Spars** *(Sim group: `7.013 kg`)* | | **7.0** | **15.5** | **\$1,480** |
| — Main Spar Tubes (Left & Right, 2-piece plug-in) | Roll-wrapped 3K/UD Carbon tube `63.5 mm` OD × `2.0 mm` wall (`2.5" × 0.08"`), `2 × 4.25 m` (Rock West) | 4.2 | 9.3 | \$940 |
| — Center Carry-Through Joiner Sleeve (`26°` Dihedral/Sweep Box) | Machined `7075-T6` aluminum tube (`59.0 mm` OD × `4.0 mm` wall, `1.2 m` welded/gusseted swept V-box) + AN6 quick-pins | 1.9 | 4.2 | \$360 |
| — Aft Auxiliary / Torsion Spar (`65% c`) | Pultruded carbon tube `25 mm` OD × `1.5 mm` wall (`2 × 3.8 m`) | 0.9 | 2.0 | \$180 |
| **3. Split Wingtip Winglets & Rudders** *(Sim group: `2.428 kg`)* | | **2.4** | **5.4** | **\$260** |
| — Left & Right Split Winglets (`1.00 m` tall, `+0.65 / -0.35 m`) | 25 mm hot-wire NACA 0010 XPS foam core, thin carbon-strip spar, Mylar skin (`S_V = 1.36 m²`) | 1.8 | 4.0 | \$140 |
| — Carbon Root Gusset Mounts & Twin Rudders (`±24°`) | Bolt-on wingtip plates + low-friction hinges + bungee-free dual-pull Spectra return cables | 0.6 | 1.3 | \$120 |
| **4. Center Pilot Bay, Controls & Livery** *(Sim group: `7.200 kg`)* | | **7.2** | **15.9** | **\$520** |
| — Armpit-Hang Pilot Saddle Frame (Open-Bottom U-Cradle) | Welded `6061-T6` `32 mm` tubing with `50 mm` closed-cell EVA marine foam padding (zero straps!) | 3.4 | 7.5 | \$190 |
| — Streamlined Nose Fairing (Open Chin/Bottom) | Thin-shell XPS + Mylar nose cone shielding pilot chest (`C_D0 = 0.17`) | 1.8 | 4.0 | \$110 |
| — Twist-Grip Controls, Pushrods & Pulleys | Dual-grip pitch/roll elevon bar + thumb/twist rudder cables (bicycle shift cables + low-friction housing) | 1.1 | 2.4 | \$130 |
| — Supplemental Flotation & Zero-Drag Art Deco Graphics | Sealed wing-root foam blocks + ultra-lightweight translucent vinyl/airbrush Art Deco Manta graphics | 0.9 | 2.0 | \$90 |
| **SUBTOTAL — AIRFRAME EMPTY MASS** | *Exact simulator mass: `29.104 kg`* | **29.1** | **64.2** | **\$3,220** |
| **5. Pilot & Mandatory Safety Gear** | Athletic pilot (`62.0 kg`) + event helmet & PFD (`1.5 kg`) | **63.5** | **140.0** | — |
| **SUBTOTAL — AIRBORNE FLYING MASS** | *Wing loading `61.9 N/m²` (`1.29 lb/ft²`)* | **92.6** | **204.2** | **\$3,220** |
| **6. Detachable Zero-Tip-Off Launch Dolly** *(stays on deck)* | | **12.0** | **26.5** | **\$580** |
| — High-CG Spaceframe Chassis (`1.75 m` CG cradle, `1.45 m` WB) | `6061-T6` thin-wall square/round Al tubing + diagonal cross-bracing (`1.80 m` wide track) | 6.6 | 14.6 | \$260 |
| — 4× 20" (`0.50 m` OD) BMX High-Pressure Slick Wheels | Fixed-direction rigid forks (ZERO swivel casters!), sealed bearings, `85 psi` slicks (`C_rr = 0.009`) | 4.0 | 8.8 | \$220 |
| — Open-Top HDPE/EVA Wing Cradle Pads & Front Wheel-Stop Bar | Slip-free forward launch cradle at `+9.5°` incidence + foam pool-noodle internal flotation | 1.4 | 3.1 | \$100 |
| **TOTAL LAUNCH MASS & PRIMARY CARBON BUILD COST** | *Includes `~10%` shop consumables/hardware contingency (`+$380`)* | **104.6** | **230.6** | **\$3,800–\$4,180** |

> **Budget Build Path (`6061/7075-Al`, Section `[3F]`):** Replacing the carbon main/aft spars with `2.5" × 0.065"` `6061-T6` / `7075-T6` aircraft aluminum tubing cuts build cost to **~\$1,850–\$2,200** while raising airborne mass by only `+7.6 kg` (`100.2 kg`). It still passes the 2.5g Miami gust proof test with **`SF = 4.20×`** (`M_ult = 3,680 N·m`) and flies **`75.1 m` (`246 ft`)** on 22 ft / **`91.5 m` (`300 ft`)** on 28 ft!

### 4.2 Structural Safety Factors & 2.5g Inverted Sandbag Proof-Test Plan

The wing root bending moment in flight is governed by non-wing mass ($m_{\text{non-wing}} = m_{\text{pilot}} + m_{\text{center}} = 63.5 + 7.2 = 70.7\,\text{kg}$, weight $W_{\text{nw}} = 693.6\,\text{N}$) carried across the `8.50 m` span.

| Load Case | Peak Root Moment $M_{\text{root}}$ | Capacity $M_{\text{ult}}$ | Load Ratio | Safety Factor (SF) |
| :--- | :---: | :---: | :---: | :---: |
| **Nominal Miami `2.5 m/s` Glide & Flare (`[4]`)** | `546 N·m` | `6,210 N·m` | `8.8%` | **11.37×** |
| **Extreme 2.5g Miami Gust + Olympic Push + Flare (`[3F]`)** | `846 N·m` | `6,210 N·m` | `13.6%` | **7.34×** |
| **Worst-Case 400-Trial Monte Carlo Peak (`[5]`, 28 ft)** | `1,708 N·m` | `6,210 N·m` | `27.5%` | **3.64×** |
| **Static 2.5g Inverted Sandbag Proof Test (Shop Qualification)** | **`1,610 N·m`** | `6,210 N·m` | **`25.9%`** | **3.86×** |

#### Mandatory Pre-Event Inverted Sandbag Proof-Test Protocol (3 Weeks Before Race Day)
1. **Fixture:** Invert the assembled bare-frame wing (before final Mylar shrink so every glue joint is visible) onto two padded wooden sawhorses placed directly under the center `7075-T6` carry-through saddle (`y = ±0.35 m`). Place soft catch-blocks `25 cm` beneath each wingtip.
2. **Target Total Proof Load (`2.5g`):** $L_{\text{proof}} = 2.5 \times W_{\text{nw}} = 2.5 \times 693.6\,\text{N} = 1{,}734\,\text{N}$ (**`176.8 kg` / `390 lb`**, i.e., **`88.4 kg` / `195 lb` per wing half**), applied via cloth sandbags distributed along the main spar quarter-chord line in trapezoidal chord-weighted stations:
   - Station `y = 1.0 m`: `28 kg` (`62 lb`) per side
   - Station `y = 2.0 m`: `25 kg` (`55 lb`) per side
   - Station `y = 3.0 m`: `21 kg` (`46 lb`) per side
   - Station `y = 3.8 m`: `14.4 kg` (`32 lb`) per side
   - *Resulting root moment:* $M_{\text{root,test}} = 9.81 \times (28\cdot 0.65 + 25\cdot 1.65 + 21\cdot 2.65 + 14.4\cdot 3.45) = \mathbf{1{,}617\,\text{N}\cdot\text{m}}$ (nearly double the `846 N·m` simulated 2.5g gust moment!).
3. **Pass/Fail Acceptance Criteria:** Load symmetrically in 25% increments (`0.6g -> 1.25g -> 1.9g -> 2.5g`), holding `2.5g` for **60 seconds**:
   - **PASS:** Zero cracking/creaking sounds, zero carbon-sleeve slipping or epoxy crazing, wingtip vertical deflection $\delta_{\text{tip}} \le 180\,\text{mm}$ (`4.2%` semi-span), zero permanent set (`< 3 mm`) upon unloading, and smooth full-range elevon/rudder actuation *while under 1.5g load* (proving zero control-binding under flex!).
4. **Flotation Proof Check:** Float the completed airframe (or a `1:1` representative spar/foam bay test block) in saltwater to verify positive buoyancy (`~135 kg` foam displacement vs `29.1 kg` empty mass = **4.6× reserve**) and zero water absorption.

---

## 5. Launch Cart Geometry, 4-Pusher Choreography, Flight/Flare Profile & Hill-Test Plan

### 5.1 Detachable Zero-Tip-Off Launch Dolly Design

Real-world Flugtag postmortems prove that launch-cart snags and sequential front-wheel drop-off ("tip-off") ruin more engineered gliders than any other failure mode (`01` §4.1, §4.5). Our `12.0 kg` dolly eliminates both:

- **Footprint & Wheels:** `1.45 m` wheelbase (`front_axle_x_from_cg = +0.725 m`), `1.80 m` wide track (resists crosswind tipping on the exposed Bayfront Park deck), fitted with **four fixed-axis `20 in` (`0.50 m` OD) BMX slick wheels** at `85 psi` ($C_{rr} = 0.009$). **Zero swivel casters** (swivel shimmy causes deck veering and `+25%` drag).
- **High-CG Open Cradle (`h_CG = 1.75 m`):** Two forward-swept padded U-chocks support the wing spar root at **`+9.5°` nose-up incidence**, with slick HDPE rub strips facing forward and **zero vertical pins, latches, or rear lip obstructions**. Once wing lift exceeds weight (or the dolly brakes at `x_cart_stop = +0.20 m`), the craft slides forward and lifts cleanly out of the cradle with zero pitching snag (`cart_snag_factor = 0.0`).
- **Ergonomic Chest-Height Push Bar (`x = -0.85 m`, `1.30 m` above deck):** Places all four pushers at optimal horizontal sprint-drive angle (`z_push_b = +0.35 m` relative to craft CG), preventing the dolly from wheelieing or diving under `2,600+ N` peak acceleration.
- **Deck-Edge Braking (`x_cart_stop = +0.20 m`):** Front wheels engage either a team-installed low `5 cm` rubber wheel-stop chock (if venue-permitted) or dual rear-pusher foot-brake/holdback tethers stopped right at the `22 m` paint mark—halting the dolly smoothly on the deck with **`q_lip = -2.0°/s`** (virtually zero tip-off). Sealed foam noodles inside all dolly tubes guarantee floatability if safety crew rolls it into the bay afterward.

### 5.2 4-Pusher Sprint Choreography (`22.0 m` Run, `4.14 s` to `7.82 m/s`)

| Deck Distance (`x`) | Time (`t`) | Speed ($V_g$) | Crew Action & Callout |
| :---: | :---: | :---: | :--- |
| `0.0 m` (Staging) | `0.00 s` | `0.0 m/s` | Skit ends; crew sheds show blazers onto staging mat in 3 s. **Pushers 1 & 2** (inner power sprinters, 40-yd `< 5.0 s`) grip center bar; **Pushers 3 & 4** (wing stabilizers) grip outboard dolly bars (`y = ±0.9 m`). Pilot in crouch bay, toes lightly touching dolly foot-peg, hands on elevon/rudder grips, eyes fixed on Biscayne Bay horizon. |
| `0.0 -> 6.0 m` | `0.0 -> 1.6 s` | `0 -> 4.8 m/s` | Callout **"SET — DRIVE!"** Deep forward lean (`45°` shin angle), synchronized explosive drive; outboard pushers keep wing level against any ESE crosswind gust. |
| `6.0 -> 18.0 m` | `1.6 -> 3.6 s` | `4.8 -> 7.6 m/s` | Full upright sprint stride (`~3.8 strides/s`). At `15 m`, aerodynamic lift reaches `~65%` of craft weight—dolly becomes noticeably light; crew **must NOT push downward** on the bar. |
| `18.0 -> 21.2 m` | `3.6 -> 4.05 s` | `7.6 -> 7.82 m/s` | Callout **"RELEASE — HANDS OFF!"** Smoothly taper push force over `0.75 m` (`x_rel = -0.20 m`) without yanking sideways; inner pushers step hard-brake on rear dolly crossbar at `21.2 m` while outer pushers pull back clear of the lip. |
| `22.0 m` (Lip) | `4.14 s` | **`7.82 m/s`** (`10.24 m/s` airspeed) | Craft separates effortlessly off open HDPE cradle at `-0.2°` pitch, `q_lip = -2.0°/s`. Pilot tucks knees tightly upward into open fairing (`pilot_Sx = 0.20 m²`). |

### 5.3 Second-by-Second Flight & Water-Flare Telemetry Profile (`[6]`)

Direct 240 Hz RK4 simulation of *Biscayne Manta-27* in Miami Design Atmosphere (`29.5°C / 75% RH`, `2.5 m/s` Onshore Breeze at `10°`, `+0.15 m/s` pier updraft, `n_strips = 6` trajectory telemetry):

#### A. 22 ft (`6.71 m`) Bayfront Pier — `78.61 m` (`257.9 ft`) in `9.43 s` *(79.3 m / 260.1 ft at `n=12`)*

| $t_{\text{air}}$ ($\text{s}$) | $X$ ($\text{m}$) | CG Alt ($\text{m}$) | $V_g$ ($\text{m/s}$) | $V_a$ ($\text{m/s}$) | $V_z$ ($\text{m/s}$) | Wing $\alpha$ | Pitch $\theta$ | Inst. $L/D$ | Load % | Flight Phase & Pilot Cue |
| :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :--- |
| `0.00` | `0.03` | `8.44` | `7.82` | `10.24` | `-0.26` | `+9.8°` | `-0.0°` | `12.16` | `4.3%` | **Lip Exit:** Immediate clean lift (`V_a > V_st`); knees tucked |
| `1.00` | `7.84` | `7.67` | `7.87` | `10.26` | `-1.07` | `+13.1°` | `-1.2°` | `10.67` | `5.8%` | **Transition:** Gentle nose-down trim to build speed margin |
| `2.00` | `15.84` | `6.32` | `8.41` | `10.74` | `-1.57` | `+12.3°` | `-4.3°` | `11.03` | `6.2%` | **Energy Build:** Smooth acceleration toward best-glide airspeed |
| `3.00` | `24.45` | `4.67` | `9.12` | `11.36` | `-1.66` | `+11.1°` | `-5.4°` | `11.63` | `6.6%` | **Cruise Glide:** Stable `11.4 m/s` airspeed; micro-rudder tracking |
| `4.00` | `33.73` | `3.13` | `9.65` | `11.80` | `-1.37` | `+10.2°` | `-4.5°` | `12.25` | `6.9%` | **Ground Effect Entry ($h/b = 0.37$):** Induced drag begins dropping |
| `5.00` | `43.43` | `2.04` | `9.77` | `11.81` | `-0.65` | `+11.2°` | `+0.1°` | `12.51` | `7.3%` | **Begin Water Flare:** Smooth back-pressure on elevons; sink halves |
| `6.00` | `52.90` | `1.98` | `9.02` | `11.04` | `+0.44` | `+12.7°` | `+7.1°` | `12.07` | `6.9%` | **Zoom Cushion:** Kinetic energy converts into level float over water |
| `7.00` | `61.24` | `2.55` | `7.69` | `9.78` | `+0.46` | `+14.6°` | `+9.4°` | `10.90` | `5.8%` | **Apex of Flare:** Hold high-lift pitch without stalling (`< 18°`) |
| `8.00` | `68.45` | `2.54` | `6.93` | `9.02` | `-0.59` | `+16.5°` | `+4.8°` | `10.05` | `5.1%` | **Final Skim:** Relax elevon slightly to prevent deep tip-stall |
| `9.00` | `75.45` | `1.28` | `7.54` | `9.42` | `-1.83` | `+15.9°` | `-3.2°` | `11.02` | `5.2%` | **Toe-Lift Skim:** Lift feet high for official water-break measurement |
| **`9.43`** | **`78.67`** | **`0.45`** | `8.09` | `9.69` | `-2.04` | `+15.3°` | `-4.6°` | **`13.18`** | `5.6%` | **Splashdown (`78.61 m` official):** Gentle shallow water entry |

#### B. 28 ft (`8.53 m`) Bayfront Pier — `97.03 m` (`318.3 ft`) in `11.24 s` *(98.2 m / 322.3 ft at `n=12`)*

| $t_{\text{air}}$ ($\text{s}$) | $X$ ($\text{m}$) | CG Alt ($\text{m}$) | $V_g$ ($\text{m/s}$) | $V_a$ ($\text{m/s}$) | $V_z$ ($\text{m/s}$) | Wing $\alpha$ | Pitch $\theta$ | Inst. $L/D$ | Load % | Flight Phase & Pilot Cue |
| :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :--- |
| `0.00` | `0.02` | `10.26` | `7.82` | `10.29` | `-0.25` | `+9.7°` | `-0.0°` | `12.16` | `4.3%` | **Lip Exit:** `+1.82 m` extra altitude vs 22 ft pier |
| `2.00` | `15.79` | `8.17` | `8.36` | `10.76` | `-1.55` | `+12.3°` | `-4.2°` | `10.97` | `6.2%` | **Acceleration:** Establishing best-glide speed |
| `4.00` | `33.56` | `4.97` | `9.59` | `11.86` | `-1.42` | `+10.2°` | `-4.7°` | `11.97` | `7.0%` | **Steady Best Glide:** Peak speed `12.0 m/s` approaching `5 s` |
| `6.00` | `52.96` | `2.97` | `9.71` | `11.84` | `-0.62` | `+10.0°` | `-0.9°` | `12.43` | `6.9%` | **Ground Effect Cushion:** Sustained `L/D > 12.2` |
| `8.00` | `71.44` | `2.47` | `8.58` | `10.67` | `-0.01` | `+12.5°` | `+4.6°` | `11.69` | `6.4%` | **Level Float:** Zero sink (`-0.01 m/s`) at `2.47 m` height! |
| `10.00` | `87.39` | `1.79` | `7.70` | `9.69` | `-0.85` | `+14.9°` | `+2.1°` | `11.06` | `5.6%` | **Extended Flare:** Passing `285 ft` mark with smooth descent |
| **`11.25`** | **`97.06`** | **`0.45`** | `8.11` | `9.73` | `-1.16` | `+15.1°` | `+0.4°` | **`13.58`** | `5.8%` | **Splashdown (`97.03 m` official):** Ultra-soft `-1.16 m/s` touchdown |

### 5.4 Four-Phase Pre-Event Hill-Test & Trim Validation Plan

*Never bring an unflown craft to Bayfront Park.* Follow the same progressive test discipline that enabled *The Chicken Whisperers*' 2013 World Record:

1. **Phase 1 — Static CG Hang-Test & Control Throw Verification (Week -4):** Suspend the fully equipped pilot (wearing helmet + PFD) in the armpit bay from a single overhead beam sling at `x_CG = +0.073 m` (`+9.5% MAC`). Verify level hang attitude (`±1°`), symmetric left/right lateral balance (`< 2°` roll), elevon throws (`±22°`), static reflex (`+4.5°` TE-up), and rudder throws (`±24°`).
2. **Phase 2 — Flat-Ground Dolly Taxi & Separation Runs (Week -3):** On a smooth empty parking lot or grassy airfield in a `3–4 m/s` headwind, practice 4-pusher acceleration runs up to `8.0 m/s` (`18 mph`) and verify smooth, snag-free vertical lift-off from the `+9.5°` open HDPE cradle at `x_cart_stop = +0.20 m`.
3. **Phase 3 — Low Coastal Training-Hill Foot-Launched Trim Hops (Week -2):** At a `5–8 m` gentle grassy slope or coastal sand dune (e.g., Vista View Park slope in Davie, FL or wide beach berm during steady `3–4 m/s` onshore breeze), perform 6–10 short `1.5 m`-altitude foot-launched glides (`20–40 m` hops). Confirm: (a) clean pitch self-trim without nose-up tuck or nose-down dive, (b) responsive winglet-rudder steering, and (c) gentle flare right above ground. Adjust lead/ballast trim tape in `200 g` steps if needed (`±1 cm` CG shift = `±0.55% MAC`).
4. **Phase 4 — Full Dress-Rehearsal Skit + 22 m Timed Sprint (Week -1):** Tape an exact `22.0 m × 6.0 m` flight deck on flat asphalt. Practice the **45-second showmanship skit -> 3-second costume shed -> 4.1-second full-speed sprint -> clean dolly halt** until timing variance is `< 0.10 s` and lip speed exceeds `7.8 m/s` (verified via GPS sports radar or smartphone `240 fps` gate video).

---

## 6. Crowd-Pleasing Zero-Drag Miami Theme Concept (*"MANTA 305 — ART DECO NEON RAY"*)

Because Miami 2026 proved that **Creativity + Showmanship represent 67% of the official scorecard** (KidSuper won 1st overall over farther-flying crafts), our aesthetic strategy is strict **Aerodynamic-Theatrical Decoupling**: *put 100% of the bulky props on the detachable launch dolly (which stays on the deck!) and put 100% of the visual magic on the wing's zero-drag translucent skin and pre-flight dance!*

- **The Flying Craft — *"MANTA 305" (Bioluminescent Biscayne Bay Art Deco Manta Ray)*:**
  - A swept `28 ft` flying wing with `26°` sweep, curved elliptical winglet tips, and open center fairing **naturally forms the unmistakable silhouette of a giant Caribbean Manta Ray**!
  - **Zero-Drag Livery:** Translucent turquoise/neon-teal (`#00B5B8`) heat-shrunk Mylar upper skin with Sunset Coral (`#FF4D8D`) Art Deco geometric chevrons and metallic gold (`#F5C542`) leading-edge pinstripes—weighing `< 0.4 kg` total with **zero surface roughness penalty** (`0.000` extra $C_{D0}$).
  - **Split Winglets as South Beach Lifeguard Fins:** Painted in classic Miami Beach Art Deco pastel stripes (`#00B5B8` / `#FF4D8D` / `#FFFFFF`), doubling as high-contrast visual drama for shoreline photographers and broadcast helicopters.
- **The Detachable Dolly — *"SOUTH BEACH LIFEGUARD TOWER #305"*:**
  - Lightweight corrugated-foam Art Deco lifeguard-stand skirt panels clipped onto the **lower dolly sides** (below the wing, zero airflow interference during push, completely left behind on the deck at `x_cart_stop = +0.20 m`!). Spectators see an iconic Miami Beach lifeguard tower charging down the pier before a glowing giant Manta Ray erupts off the top and glides **260–320 ft across Biscayne Bay**!
- **45-Second Showmanship Skit & Quick-Shed Sprint Wardrobe:**
  - All 5 crew wear high-visibility **Miami Vice Neon Pastel Blazers + oversized retro sunglasses** over tight-fitting **hydrodynamic teal rashguards, swim shorts, and grippy dry-deck athletic track shoes** ($\mu_{\text{shoe}} \ge 1.05$).
  - Opening 35 s: High-energy choreographed Baywatch/Miami-305 dance mashup (Gloria Estefan *"Conga"* $\to$ Pitbull *"Fireball"*), engaging the 40,000-person Bayfront Park crowd with coordinated clap cues.
  - Final 10 s: Synchronized theatrical blazer-toss onto the rear staging zone ("*Sharks spotted—launch the Manta!*"), snapping immediately into disciplined bobsled sprint posture. **Result:** Zero soggy costume drag, zero snag hazard, 10/10 Creativity & Showmanship potential, and `260+ ft` distance dominance.

---

## 7. Ready-to-Load Simulator Preset JSON (Preset #9 — *Biscayne Manta-27*)

Both JSON blocks below are exported verbatim from [`optimize_miami_2027.py`](file:///home/antigravity/flugtag-sim/verify/optimize_miami_2027.py) Sections `[7A]` and `[7B]`.

### 7.1 Canonical Draft 2020-12 `CraftConfig` JSON (`docs/03-simulator-architecture-and-ux.md` v1.1 Schema — `[7A]`)

```json
{
  "schemaVersion": 1,
  "id": "biscayne_manta_2027",
  "name": "Biscayne Manta-27 (Miami 2027 Optimal)",
  "description": "Strict-legal 28ft Carbon/7075-Al swept flying wing with split winglets and crouched armpit bay optimized for hot/humid Bayfront Park sea breezes.",
  "liveryColor": "#00B5B8",
  "wing": {
    "layout": "flying_wing",
    "spanM": 8.5,
    "rootChordM": 2.35,
    "tipChordM": 1.1,
    "sweepDeg": 26.0,
    "dihedralDeg": 2.0,
    "incidenceDeg": 9.5,
    "washoutDeg": -4.5,
    "trimDeg": 4.5,
    "airfoil": "reflex_flying_wing",
    "aileronMaxDeg": 22.0,
    "controlChordFraction": 0.3,
    "wingletHeightM": 1.0,
    "mountXOffsetM": 0.76,
    "mountZOffsetM": 0.32
  },
  "tail": {
    "type": "none",
    "hStabAreaM2": 0.0,
    "hStabAspectRatio": 4.5,
    "hStabIncidenceDeg": 0.0,
    "hStabZOffsetM": 0.0,
    "vStabAreaM2": 1.36,
    "vStabAspectRatio": 1.4,
    "boomLengthM": 0.0,
    "elevatorMaxDeg": 0.0,
    "rudderMaxDeg": 24.0
  },
  "fuselage": {
    "archetype": "minimal_boom",
    "lengthM": 3.56,
    "widthM": 0.55,
    "heightM": 0.72,
    "frontalAreaM2": 0.176,
    "sideAreaM2": 0.42,
    "planAreaM2": 0.34,
    "volumeM3": 0.12,
    "dragCoeffCd0": 0.17,
    "dragCoeffCdY": 0.85,
    "dragCoeffCdZ": 0.9,
    "bodyMassKg": 7.2,
    "cgTrimOffsetM": 0.171,
    "enclosedCockpit": false
  },
  "structure": {
    "materialTier": "carbon_mylar",
    "bracingType": "none",
    "sparReinforcement": 1.15
  },
  "pilot": {
    "position": "crouched",
    "massKg": 63.5,
    "pilotXOffsetM": 0.073,
    "controlType": "aero_surfaces"
  },
  "launchGear": {
    "type": "detachable_dolly",
    "wheelbaseM": 1.45,
    "trackWidthM": 1.8,
    "wheelRadiusM": 0.25,
    "frontAxleXOffsetM": 0.725,
    "gearHeightM": 1.75,
    "gearMassKg": 12.0,
    "rollingResistanceCrr": 0.009,
    "detachesAtLip": true,
    "cartSnagFactor": 0.0
  }
}
```

### 7.2 Runtime Simulator Preset JSON (`[7B]` — Drop-In for 2D Aero Lab & 3D Game Mode)

Direct `makeDefaultCraft(...)` payload compatible with both [`app/flugtag_simulator.html`](file:///home/antigravity/flugtag-sim/app/flugtag_simulator.html) and [`app/flugtag_3d_game.html`](file:///home/antigravity/flugtag-sim/app/flugtag_3d_game.html):

```json
{
  "id": "biscayne_manta_2027",
  "name": "Biscayne Manta-27 (Miami 2027 Optimal)",
  "tag": "Miami 2027 · Carbon/Al Flying Wing",
  "livery": "#00B5B8",
  "layout": "flying_wing",
  "visual_style": "flying_wing",
  "span": 8.5,
  "root_chord": 2.35,
  "tip_chord": 1.1,
  "sweep_deg": 26.0,
  "dihedral_deg": 2.0,
  "incidence_deg": 9.5,
  "washout_deg": -4.5,
  "trim_deg": 4.5,
  "airfoil_id": "reflex_flying_wing",
  "wing_x_root_c4": 0.76,
  "wing_z_root": -0.32,
  "winglet_height_m": 1.0,
  "is_biplane": false,
  "is_tandem": false,
  "tail_type": "none",
  "S_t": 0.0,
  "AR_t": 4.5,
  "tail_incidence_deg": 0.0,
  "tail_x_ac": -3.4,
  "tail_z_ac": -0.3,
  "eta_t": 0.9,
  "tail_airfoil_id": "naca_0012",
  "elevator_max_deg": 0.0,
  "control_cf_c": 0.3,
  "elevon_max_deg": 22.0,
  "m_airframe": 29.1,
  "m_pilot": 63.5,
  "m_wing_half": 10.95,
  "x_cg_S": 0.0726,
  "z_cg_S": 0.14,
  "Iyy": 66.45,
  "pilot_posture": "crouched",
  "pilot_weight_shift_max": 0.2,
  "control_mode": "elevon",
  "fuselage_archetype": "minimal_boom",
  "fuselage_Sx": 0.1763,
  "fuselage_CDx": 0.17,
  "fuselage_Sz": 0.34,
  "fuselage_CDz": 0.9,
  "fuselage_vol": 0.12,
  "fuselage_L_over_D": 4.8,
  "fuselage_width": 0.55,
  "pilot_Sx": 0.2,
  "pilot_CDx": 0.76,
  "pilot_Sz": 0.45,
  "pilot_CDz": 1.1,
  "fixed_gear_CDA": 0.0,
  "material_id": "carbon_mylar",
  "bracing_type": "none",
  "spar_reinforcement": 1.15,
  "gear_mode": "detachable_dolly",
  "m_cart": 12.0,
  "wheelbase": 1.45,
  "front_axle_x_from_cg": 0.725,
  "gear_height": 1.75,
  "wheel_radius": 0.25,
  "mu_roll": 0.009,
  "x_cart_stop": 0.2,
  "cart_snag_factor": 0.0,
  "hull_bottom_z_b": 0.45,
  "hull_nose_x_b": 1.325,
  "hull_tail_x_b": -2.21
}
```

### 7.3 Companion `PRESETS` Wrapper & Miami Bayfront Park Venue Definitions

To add **Preset #9 (*Biscayne Manta-27*)** directly to `PRESETS` and `VENUES` in both apps:

```js
// Recommended Miami Bayfront Park Venue entries for VENUES:
miami_bayfront_22: {
  name: 'Miami Bayfront Park (22 ft USCG)',
  H_ramp: 6.71, L_ramp: 30.0, L_run: 22.0, slope_deg: 0.0,
  wind_speed_ms: 2.5, wind_dir_deg: 10.0, pier_updraft_ms: 0.15,
  updraft_decay_x: 75.0, wind_shear: true, z0: 0.001,
  T_C: 29.5, RH: 0.75, P_Pa: 101500.0, turbulence_sigma_ms: 0.60
},
miami_bayfront_28: {
  name: 'Miami Bayfront Park (28 ft Std Pier)',
  H_ramp: 8.53, L_ramp: 30.0, L_run: 22.0, slope_deg: 0.0,
  wind_speed_ms: 2.5, wind_dir_deg: 10.0, pier_updraft_ms: 0.15,
  updraft_decay_x: 75.0, wind_shear: true, z0: 0.001,
  T_C: 29.5, RH: 0.75, P_Pa: 101500.0, turbulence_sigma_ms: 0.60
}

// Companion crewOverride for PRESETS[8] ("9. Biscayne Manta-27"):
crewOverride: {
  name: 'Miami Rehearsed 4-Crew', num_pushers: 4,
  F0_ind: 740.0, v0_ind: 8.9, crew_skill_sync: 0.88, fatigue_tau_s: 13.5,
  mu_shoe: 1.05, pusher_mass_kg: 80.0, hill_curvature: 0.0,
  x_rel: -0.20, d_rel: 0.75, z_push_b: 0.35, x_push_b: -0.85,
  lip_heave_impulse: false
}
```
