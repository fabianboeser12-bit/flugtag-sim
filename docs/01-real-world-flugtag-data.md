# Real-World Red Bull Flugtag Data & Human-Launch Biomechanics Reference

**Document Owner:** `flugtag-researcher`  
**Target Consumers:** Physics Engine (`02-aerodynamics-and-flight-dynamics.md`), Simulator Architecture (`03-simulator-architecture-and-ux.md`), and Calibration/Verification Suite  
**Unit Convention:** SI primary with imperial equivalents in parentheses (or side-by-side table columns).

---

## 1. Official Red Bull Flugtag Rules & Constraints

Red Bull Flugtag (German for *"Flight Day"*, originated in Vienna, Austria in 1992 after the 1971 Selsey "Birdman Rally" format) enforces strict physical, safety, and propulsion constraints that directly govern craft design space. Rules have tightened over time—most notably reducing maximum wingspan and launch-cart height after 2012 for safety—and vary modestly by host country and venue [1, 2, 3].

### 1.1 Dimensional, Mass & Crew Limits Across Rule Eras and Regions

| Rule Parameter | Modern US Standard (2013–2026) | Tight-Deck US Venues (e.g., Boston/Louisville 2016, Milwaukee 2022) | Legacy US Standard (2002–2012) | Australia / Typical EU & Int'l (e.g., Vienna, Dubai, Sydney) | Compact Asia / Tight Urban (e.g., Hong Kong 2016) |
| :--- | :--- | :--- | :--- | :--- | :--- |
| **Max Wingspan** | **8.53 m** (28 ft) [1, 4] | **7.32 m** (24 ft) [5, 6, 7] | **9.14 m** (30 ft) [2, 8] | **8.0–10.0 m** (26.2–32.8 ft) [2, 9] | **6.0 m** (19.7 ft) [10] |
| **Max Length (Nose-to-Tail)** | **6.10 m** (20 ft) [1, 4] | **4.88–6.10 m** (16–20 ft) [5] | ~6.1–9.1 m (20–30 ft) | **6.0–10.0 m** (19.7–32.8 ft) | **6.0 m** (19.7 ft) [10] |
| **Max Height** | **3.05 m** (10 ft, pilot crouched) [1, 3] | **2.44 m** (8 ft) [5] | Rarely capped pre-2012; tall carts up to 5.5 m (18 ft) used [3] | **3.0 m** (9.8 ft) | **3.0 m** (9.8 ft) [10] |
| **Max Weight** | **181.4 kg** (400 lb) *incl. pilot* [1, 4] | **181.4–199.6 kg** (400–440 lb) *incl. pilot* [5, 6] | **204.1 kg** (450 lb) *incl. pilot* [2, 8] | **150–180 kg** (330–397 lb) *craft only* (AUS/EU) [2, 9] | **100 kg** (220 lb) *craft only* [10] |
| **Max Wheelbase / Track Width** | Constrained by ramp width (~4–6 m / 13–20 ft) | ~4.0 m (13.1 ft) | ~4.0–6.0 m | **4.0 m** (13.1 ft) [9, 11] | ~3.0–4.0 m |
| **Team Size** | **5 total:** 1 pilot + 4 ground crew (pushers) [1, 4] | **5 total:** 1 pilot + 4 pushers [5, 6] | **5 total:** 1 pilot + 4 pushers | **4–5 total:** 1 pilot + 3–4 pushers [2, 9] | **4 total:** 1 pilot + 3 pushers [10] |
| **Age Requirement** | Pilot $\ge$ 18 yr; ground crew $\ge$ 16–18 yr [1, 4] | $\ge$ 18 yr [6] | $\ge$ 18 yr | $\ge$ 16–18 yr | $\ge$ 18 yr |

> **Simulator Rule-Validator Default Profile (`US_MODERN`):** Max wingspan `8.53 m` (28 ft), max length `6.10 m` (20 ft), max height `3.05 m` (10 ft), max combined mass (craft + pilot) `181.4 kg` (400 lb), crew size `1 pilot + 4 pushers` (5 total). Historical/international presets (`US_LEGACY_2010`, `EU_METRIC`, `SANDBOX`) can expose the alternate bounds above.

### 1.2 Propulsion, Energy & Construction Restrictions

1. **Strictly Human-Powered:** Only human muscle power and gravity are permitted. No engines, electric motors, batteries, rockets, compressed gas, flywheels, springs, bungees/elastic bands, catapults, slingshots, ropes, or pulleys for stored mechanical energy [1, 2, 3].
2. **Original Homemade Construction:** Crafts must be designed and built by the team from scratch; adapting a commercial hang glider, paraglider, sailplane, or light aircraft is prohibited [1].
3. **Buoyancy & Environmental Compliance:** Because every craft lands in a river, harbor, or lake and is recovered by salvage crews, the entire craft (and any launch cart that enters the water) must be **unsinkable** (positive buoyancy via foam, wood, sealed hollow tubes, or flotation inserts) [1, 2, 9]. Materials must be non-toxic, water-resistant (avoiding rapid waterlogging), and non-fragmenting (no loose debris, glass, or hazardous sharp edges around the cockpit) [1, 2].
4. **Pilot Safety & Escape Constraints:**
   - The pilot **must not be strapped in, harnessed, or enclosed** in any cockpit/capsule that impedes immediate underwater egress [1, 3, 4].
   - Post-2012 US rules explicitly prohibit head-first pilot launch positions and exposed rigging/support wires near the pilot [3].
   - Mandatory event-supplied helmet and personal flotation device (PFD / life jacket); all jumping participants must be able to swim **91.4 m (100 yd)** unaided [1, 4].
   - Costumes must not obstruct vision, breathing, or swimming, nor snag on airframe structure [1].

### 1.3 Launch Cart / Trolley Rules

- **Purpose:** Most Flugtag entries sit on a wheeled launch cart/dolly (or integrated undercarriage) pushed down the deck by the 4-person crew, though lightweight gliders can also be foot-launched or launched off a low rolling cradle [3, 12].
- **Height Cap Tightening (Post-2012):** Prior to 2013, teams exploited unrestrictive height rules with towering scaffold/pyramid launch carts (e.g., 3.0–5.5 m / 10–18 ft tall in Twin Cities 2010 and Mainz 2012) to gain extra potential energy [3, 13]. Post-2012 Red Bull safety regulations strictly enforce the **3.05 m (10 ft)** overall height envelope above the flight deck, limiting modern launch carts to **~0.4–0.75 m (1.3–2.5 ft)** deck clearance (e.g., *The Chicken Whisperers*' 0.61 m / 2 ft cart) [1, 3].
- **Cart Disposition:** Carts either stop at the deck edge (via pusher holdback or a low wheel-stop/release) while the craft separates cleanly, or roll into the water if unrestrained—in which case the cart itself must float and counts toward safety inspection [1, 14]. Crucially, if a craft fails to separate cleanly from a falling cart, the cart's mass and nose-down torque drag the craft immediately into the water [14].

### 1.4 Official Competition Scoring & Distance Measurement

Teams are judged by a celebrity/technical panel across **three equally weighted criteria** (commonly scored out of 10 points each per judge, or 50 total points across a 5-judge panel) [5, 15, 16]:

1. **Flight Distance:** Horizontal distance from the **leading edge (lip) of the flight deck** to the point of **first water contact**. In official competition rules, distance is measured to where the **pilot** (or pilot-bearing craft nose/body) first breaks the water surface, spotted via calibrated floating buoy markers, shoreline triangulation, and/or overhead video/laser telemetry [13, 17, 18]. (Detached parts thrown ahead of the pilot do not count; pilots often lift their feet/toes to squeeze extra decimeters out of low skims [19].)
2. **Creativity of the Craft:** Visual theme, craftsmanship, and originality.
3. **Showmanship:** A mandatory **30–60 second pre-flight skit/dance** performed on the flight deck with music and costumes prior to the push run [20, 21].

> **Note for Simulator Scoring:** Because overall event winners can fly short distances if they ace showmanship (e.g., *Flight of the Roxbury* won Pittsburgh 2017 overall with 78 ft while *Survivor Tractor* won distance with 121 ft [14]), the simulator should treat **horizontal flight distance ($x_{\text{splash}}$ from ramp lip)** as the primary physics performance metric, while optionally displaying a Flugtag-style distance score alongside air time and glide ratio.

---

## 2. Ramp Geometry & Launch Environment

Red Bull Flugtag flight decks are temporary engineered steel-scaffolding/truss piers cantilevered over water, erected by specialist event-structure contractors (e.g., NÜSSLI in Europe) [11]. Geometry varies significantly across venues due to shoreline topography, water depth, and tidal range.

### 2.1 Flight Deck Dimensions

| Parameter | Standard US Range | Typical European / Int'l Range | Documented Venue Examples | Simulator Default |
| :--- | :--- | :--- | :--- | :--- |
| **Deck Height Above Water ($H_{\text{ramp}}$)** | **6.7–9.1 m** (22–30 ft) | **6.0–9.0 m** (19.7–29.5 ft) | **6.0 m (19.7 ft):** London Hyde Park (2008), Zurich (2016), Dubai, Singapore, Kyiv [11, 22, 23, 24]<br>**6.7 m (22 ft):** Pittsburgh (2017), Ottawa (2013), Louisville (2016), Minneapolis/Miami (2026); Long Beach (2013) was ~20 ft at high tide (+2 ft cart $\approx$ 22 ft) [1, 3, 6, 14, 25]<br>**7.3–7.6 m (24–25 ft):** Boston (2016), Nashville (2017), Portland (2008) [7, 26, 27]<br>**8.2–8.5 m (27–28 ft):** Milwaukee (2022), Tampa (2024), Portland (2015), Red Bull standard metric 8.5 m [15, 28, 29, 30]<br>**9.0–9.1 m (29.5–30 ft):** Twin Cities (2010, 2019), Tampa (2011), Long Beach nominal (2013), Dun Laoghaire Ireland (2018) [31, 32, 33, 34] | **8.5 m** (27.9 ft) standard; configurable **6.0–9.5 m** |
| **Total Deck / Runway Length ($L_{\text{deck}}$)** | **24.4–30.5 m** (80–100 ft) | **25.0–31.0 m** (82–102 ft) | Baltimore (2006) USCG filing: **24.4 m (80 ft)** [35]; Kyiv (2020): **30.0 m (98.4 ft)** [24]; Zurich (2016) NÜSSLI build: **31.0 m (101.7 ft)** runway + 25 m access ramp [11] | **30.0 m** (98.4 ft) total; **22–25 m** usable push run after staging craft |
| **Effective Acceleration Run ($L_{\text{run}}$)** | **18.0–25.0 m** (59–82 ft) | **18.0–26.0 m** (59–85 ft) | Staging area + 3–6 m craft length leaves ~20–25 m of forward travel for CG to reach the lip | **22.0 m** (72.2 ft) |
| **Deck Width ($W_{\text{deck}}$)** | **6.0–9.1 m** (20–30 ft) | **4.0–6.0 m** (13–20 ft) | Zurich (2016) NÜSSLI ramp: **4.0 m (13.1 ft)** wide (constraining wheelbase $\le$ 4 m) [9, 11]; US decks typically wider (~6–9 m) for skit staging & wide carts | **6.0 m** (19.7 ft) |
| **Deck Slope ($\theta_{\text{ramp}}$)** | **0° (flat/level)** | **0° (flat/level)** | Level horizontal platform (access ramp up to the deck is separate; launch deck itself is flat) [1, 11]. Simulator may allow optional $-2°$ to $+5°$ experimental slope | **0.0°** (flat) |
| **Water Depth Below Deck** | $\ge$ **3.0 m** (10 ft) | $\ge$ **3.0 m** (10 ft) | Zurich NÜSSLI runway built 3 m deep into water [11] | $\ge$ 3.0 m |

### 2.2 Deck Surface Material, Traction & Friction

Flugtag flight decks are surfaced with **painted marine-grade plywood / phenolic-coated stage decking** (often overlaid with branded PVC vinyl banner sheets or thin anti-slip grip paint/turf strips) over modular steel scaffolding [11]. This creates a critical engineering trade-off between **pusher shoe traction** and **cart rolling/sliding resistance**:

| Contact Interface | Dry Deck ($\mu_s$ / $\mu_k$ or $C_{rr}$) | Wet / Spray-Damp Deck | Engineering Notes & Sources |
| :--- | :--- | :--- | :--- |
| **Athletic Shoes on Anti-Slip Plywood / Stage Deck** | $\mu_s \approx 0.75\text{–}0.95$ | $\mu_s \approx 0.45\text{–}0.65$ | Limits max horizontal ground reaction force per pusher to $F_{h,\max} \le \mu_s m_p g$ (~550–750 N dry; drops sharply if wet or wearing novelty costumes/flippers). |
| **Inflated Pneumatic Bicycle / Kart Tires** ($d \approx 30\text{–}50\text{ cm}$) | $C_{rr} = 0.008\text{–}0.015$ | $C_{rr} = 0.010\text{–}0.018$ | Lowest rolling resistance; rolls cleanly over plywood panel seams [36, 37]. Preferred by record-seeking teams. |
| **Hard Polyurethane / Nylon Caster Wheels** ($d \approx 7.5\text{–}15\text{ cm}$) | $C_{rr} = 0.020\text{–}0.045$ | $C_{rr} = 0.025\text{–}0.050$ | Sensitive to plywood seams/gaps; swivel caster shimmy or misalignment adds 10–30% extra drag and causes yaw veering [38, 39]. |
| **Soft Rubber / Low-Pressure Utility Wheels** | $C_{rr} = 0.025\text{–}0.050$ | $C_{rr} = 0.030\text{–}0.055$ | High viscoelastic hysteresis loss under 150–200 kg total load [36]. |
| **Wood / Painted Plywood Skids on Plywood** | $\mu_k = 0.25\text{–}0.40$ | $\mu_k = 0.20\text{–}0.30$ | Catastrophically high drag: 150 kg craft produces 370–590 N sliding friction, consuming 30–50% of crew push force [40]. |
| **PVC / HDPE Skids on Plywood** | $\mu_k = 0.15\text{–}0.25$ | $\mu_k = 0.12\text{–}0.20$ | Still 10–20$\times$ worse than pneumatic wheels. |

### 2.3 Ramp End Lip Geometry

- **Square Drop-Off Edge:** Standard Flugtag flight decks end in a **sharp 90° cantilevered drop-off** with no ski-jump upward kicker [11, 28].
- **Optional Low Toe-Rail / Wheel-Stop:** Some venues place a low painted visual edge stripe or small optional removable chock/stop (0–5 cm) if a team wants to halt a launch cart, though many teams roll directly off the flat edge or lift-separate prior to the edge [14, 18].
- **Tip-Off Kinematics:** Because the deck ends abruptly, any wheeled craft whose wheelbase $L_{\text{wb}}$ crosses the lip loses front-wheel normal support while the rear wheels are still supported. Over the overhanging distance $\Delta x \in [0, L_{\text{wb}}]$, gravity acting through the CG creates a strong **nose-down pitching torque** $\tau_y \approx -m_c g (x_{\text{CG}} - x_{\text{rear}})$ unless aerodynamic lift already balances weight or the craft is released cleanly at or above flying speed! (See §4.1.)

### 2.4 Typical Waterside Wind & Micrometeorology Environment

Flugtag venues are always sited at **coastal harbors, riverfronts, or urban lakes** (e.g., Rainbow Harbor in Long Beach, Lake Michigan in Milwaukee/Chicago, Mississippi River in St. Paul, Rhine River in Mainz, Biscayne Bay in Miami, Serpentine in London). Typical daytime summer/early-autumn competition conditions (12:00–16:00 local time):

| Environmental Parameter | Calm / Inland River | Typical Afternoon Sea/Lake Breeze | Breezy / Gusty Waterfront | Notes for Simulator |
| :--- | :--- | :--- | :--- | :--- |
| **Mean Wind Speed at 10 m ($V_{10}$)** | 0.5–2.0 m/s (1–4 kt) | **2.5–5.5 m/s** (5–11 kt / 6–12 mph) | 6.0–9.0 m/s (12–17 kt / 13–20 mph) | Events pause or delay above ~10–12 m/s (20–25 kt) for safety. |
| **Gust Factor / Turbulence Intensity ($I_u$)** | 10–15% | 15–25% ($\pm 1.0\text{–}2.0\text{ m/s}$) | 25–35% ($\pm 2.5\text{–}4.0\text{ m/s}$) | Urban skylines & waterfront grandstands generate mechanical eddies. |
| **Vertical Wind Shear** | Logarithmic profile over open water: $z_0 \approx 0.0002\text{–}0.001\text{ m}$ | $V(z) = V_{10} \frac{\ln(z/z_0)}{\ln(10/z_0)}$ | Strong shear gradient in lowest 0–3 m above water | Airspeed drops ~15–25% as craft descends from 9 m deck to 1 m above water. |
| **Pier / Platform Aerodynamic Effect** | Negligible in calm air | **Updraft (ridge lift) at leading edge** in headwind: $w_{\text{up}} \approx 0.1\text{–}0.4\text{ m/s}$ | **Leeward recirculation / downdraft** in tailwind: $w_{\text{down}} \approx -0.3\text{ to }-0.8\text{ m/s}$ | Onshore headwind striking the vertical pier/scaffolding wall deflects upward right past the lip, helping well-trimmed gliders [28, 41]. |
| **Air Density ($\rho$)** | 1.15–1.225 kg/m³ | Typical warm-day sea level: **1.18–1.20 kg/m³** (22–28 °C) | High humidity/heat (e.g., Miami/Nashville 32 °C): **1.14–1.16 kg/m³** | ISA standard `1.225 kg/m³` (15 °C) is a clean baseline; allow temperature adjustment. |

---

## 3. Benchmark Real-World Flights & Records

### 3.1 World Record: *The Chicken Whisperers* — 78.64 m (258 ft)

- **Event & Date:** National Red Bull Flugtag, Rainbow Harbor, Long Beach, California — **September 21, 2013** (110,000 spectators; still the standing world record as of 2026) [2, 4, 28, 42].
- **Team:** Five aerospace and mechanical engineers from **Zee.Aero** (Palo Alto, CA, an electric VTOL aviation startup), including pilot **Laura Shane** (Stanford BS '08 / MS '09 Mechanical Engineering) and team manager/builder/pusher **Nate Herse** [3, 43, 44].
- **Official Distance:** **78.64 m (258 ft)** (reported as 78.5 m / 78.6 m in some rounded metric press releases; 258.0 ft exact = 78.638 m) [28, 42, 45].
- **Rule Regime & Launch Geometry:**
  - Built under the **tightened post-2012 US rules**: max wingspan **8.53 m (28 ft)**, max length **6.10 m (20 ft)**, max height **3.05 m (10 ft)**, max weight **181.4 kg (400 lb)** incl. pilot, no pilot harness, no head-first orientation, no support wires, no ropes/pulleys [3, 46].
  - **Actual Effective Launch Height:** Only **~6.7 m (22 ft)**! As Nate Herse documented, the Long Beach platform sat at **~6.1 m (20 ft)** above the harbor due to **high tide**, and the team used a compliant **0.61 m (2 ft)** tall launch cart (compared to the previous German record's ~13.7 m / 45 ft combined platform + tall-cart height) [3]. With the pilot suspended upright/crouched from armpits under the wing, the wing/CG elevation at release was approximately **7.2–7.8 m (23.6–25.6 ft)** above water.
- **Craft Architecture & Engineering Specs:**
  - **Configuration:** High-aspect-ratio **swept tailless flying wing** with **large vertical winglets** at both tips (maximizing span efficiency under the 28 ft span cap) [3, 47].
  - **Wingspan ($b$):** Built right up to the **~8.5 m (28 ft)** limit [3, 46].
  - **Materials:** Lightweight rigid structure built over 4 months using **extruded foam ribs/cores, balsa wood, aluminum tubing spars** (sized for ~235 lb per side / ~500 lb total joint bending moment capacity—roughly 2.5–3.0 g load factor!), and **heat-shrunk Mylar film** skin for a smooth, drum-tight airfoil surface [28, 47, 48, 49].
  - **Estimated Mass & Wing Loading:** Ultra-light empty airframe (~35–50 kg / 77–110 lb) + lightweight athletic pilot (~55–65 kg / 121–143 lb) $\implies$ **total flying mass ~95–115 kg (210–255 lb)**—well under the 181.4 kg (400 lb) ceiling. With estimated wing area $S \approx 12.5\text{–}15.0\text{ m}^2$ (mean chord $\bar{c} \approx 1.5\text{–}1.75\text{ m}$, $AR \approx 4.9\text{–}5.8$), wing loading was extraordinarily low: **$W/S \approx 65\text{–}90\text{ N/m}^2$ (1.35–1.9 lb/ft²)**, yielding a stall speed of **$V_{\text{stall}} \approx 8.0\text{–}9.5\text{ m/s}$ (18–21 mph)** at $C_{L,\max} \approx 1.4\text{–}1.6$.
  - **Pilot Position & Flight Control:** **Foot-launched / armpit-suspended ("Lilienthal-style")** upright/semi-crouched position inside the wing center opening (allowing safe pre-event flight testing at a coastal hang-gliding training hill to trim CG, pitch stability, and control authority) [3, 47]. Pitch trim via limited weight shift; directional yaw/roll steering via **twist-grip controls actuating twin rudders on the winglets** [3, 28, 47].
- **Launch & Weather Conditions:**
  - Warm, sunny afternoon at Long Beach Rainbow Harbor [50]. Pilot Laura Shane explicitly credited a favorable onshore harbor breeze: *"I was lucky to catch a nice wind after takeoff and I was able to steer the craft, using grip-controlled rudders in the back of the structure, to go even further"* [28, 45].
  - **Aerodynamic Calibration Reconstruction:** Achieving 78.64 m from a ~7.2–7.8 m CG drop corresponds to a **ground-referenced distance-to-height ratio of ~10.1–10.9:1** (and ~11.7:1 relative to the 6.7 m cart-deck height). Because a pushed launch reaches $v_g \approx 7.5\text{–}8.5\text{ m/s}$, a **2.0–3.5 m/s (4.5–8 mph) light onshore headwind** raises launch airspeed to **10.0–11.5 m/s**—above stall immediately at the ramp edge—eliminating dive-loss altitude burn. Combined with clean winglet span efficiency ($e \approx 0.90\text{–}0.95$), **ground effect** over the final 3–4 m ($h/b < 0.5$ boosting effective $L/D$ by ~15–25% to $L/D_{\text{eff}} \approx 10.5\text{–}12.5$), and active rudder/flare piloting, the craft glided smoothly for **~9–11 seconds** before touching down cleanly [28, 47].

### 3.2 Other High-Performing Record & Podium Flights

| Team / Craft | Event & Year | Official Distance | Ramp / Launch Height | Known Craft & Launch Characteristics | Implied Distance / Height Ratio |
| :--- | :--- | :--- | :--- | :--- | :--- |
| **The Chicken Whisperers** *(World Record)* | Long Beach, CA (2013) | **78.64 m** (258 ft) [42] | ~6.7 m (22 ft) effective [3] | 28 ft swept tailless flying wing, foam/balsa/Al/Mylar, winglets + twist-grip rudders, armpit-hang, 2 ft cart, light onshore breeze [3, 28, 47]. | **~10.5–11.7 : 1** |
| **Die Rückkehr der Teichfighter** *(European Record / Former WR)* | Mainz, Germany (2012) | **69.79 m** (229 ft) [2, 28, 51] | ~8.2 m (27 ft) deck + ~5.5 m (18 ft) tall cart $\approx$ **13.7 m (45 ft)** [3] | Built under legacy ~9.1 m (30 ft) span limit; high-elevation rolling cart launch gave huge potential-energy advantage [3]. | **~5.1 : 1** *(total drop)* / **~8.5 : 1** *(deck)* |
| **Major Trouble and the Dirty Dixies** *(Former WR)* | Twin Cities / St. Paul, MN (2010) | **63.09 m** (207 ft) [2, 8, 31] | **9.14 m** (30 ft) deck (+ tall launch cart) [13, 31] | Legacy 30 ft / 450 lb rules; rigid high-lift glider pushed off Mississippi River deck in front of 90,000 spectators [8, 13]. | **~6.9 : 1** *(deck)* |
| **Austria 2000 Record Holder** *(Former WR, 2000–2010)* | Vienna / Austria (2000) | **59.44 m** (195 ft) [8, 9] | ~6.0–9.0 m (20–30 ft) | Held world record for a decade prior to 2010 [8, 9]. | **~6.6–9.9 : 1** |
| **Team iii** *(Baar, Switzerland)* | Zurich, Switzerland (2016) | **55.5 m** (182 ft) [42] | **6.0 m** (19.7 ft) NÜSSLI ramp [11] | Dedicated clean glider launched from a giant rolling wheel accelerated down a 31 m runway over Lake Zurich [11, 42]. | **~9.25 : 1** |
| **Rocky Top Rocket** *(Former US Record)* | Nashville, TN (2007) | **47.24 m** (155 ft) [2, 27] | ~7.6–9.1 m (25–30 ft) | Giant flying banjo with aerodynamic wing; held US record from 2007–2010 [2, 52]. | **~5.2–6.2 : 1** |
| **The Cullinan Bird** *(London Record)* | Hyde Park, London (2008) | **39.5 m** (129.6 ft) [22, 53] | **6.0 m** (19.7 ft) ramp [22, 54] | Hang-glider-style wing launched into the Serpentine; beat all 40+ London entries [22, 53]. | **~6.6 : 1** |
| **Survivor Tractor** | Pittsburgh, PA (2017) | **36.88 m** (121 ft) [14] | **6.71 m** (22 ft) deck [14] | Large purple flying tractor with substantial wing lifting surface; longest flight at Pittsburgh 2017 [14]. | **~5.5 : 1** |
| **Tampa Baywatch** | Tampa, FL (2008) | **33.22 m** (109 ft) [29, 32] | **9.14 m** (30 ft) deck [32] | Engineered glider; won Tampa 2008 overall [29]. | **~3.6 : 1** |

### 3.3 Typical Mediocre / Amateur Glider & Ultralight Entries (~18–35 m / 60–115 ft)

Competent amateur engineering builds (student aerospace teams, RC hobbyists, or well-built hang-glider/biplane/canard derivatives) that achieve stable flight without record-level optimization typically achieve effective distance-to-height ratios of **2.5:1 to 4.5:1**, translating to **18–35 m (60–115 ft)** depending on deck height:

- **Team Ground Control** (Nashville 2017, 1st place overall): **24.7 m (81 ft)** from a 24–25 ft ramp — documented *Instructables* canard/ground-effect build (1" 6061-T6 aluminum spar, polyiso foam ribs, 3 mil lamination film, tested to 18 mph / 8.0 m/s takeoff speed on a zip-line/boat tow), explicitly measuring a **~3:1 real-world glide ratio** [12, 55].
- **Flight of the Roxbury** (Pittsburgh 2017, aerospace engineers from McLean, VA): **23.8 m (78 ft)** from a 22 ft (6.7 m) ramp (~3.5:1) [14].
- **Victims of Soi-cumstance** (Baltimore 2006): **24.7 m (81 ft)**; **F-10-75** fireman helmet: **22.9 m (75 ft)** [56].
- **International Typical Event Winners (Wikipedia / Red Bull archives):** Sukoró, Hungary (**45.3 m**); Taichung, Taiwan (**32.75 m**); Bratislava, Slovakia (**32.0 m**); Prague & Rotterdam (**30.0 m**); Istanbul (**26.9 m**); Vancouver 2006 (**26.2 m / 86 ft**); Dubai (**26.0 m**); Jeddah (**25.0 m**); Wellington, NZ (**23.5 m**); Marseille (**23.0 m**); Sydney (**18.2–22.0 m**) [2, 57].

### 3.4 Novelty / "Flying Brick" / Comical Entries (~3–16 m / 10–52 ft)

The majority of Flugtag entrants prioritize theme and comedy over aerodynamics (e.g., flying couches, pianos, toilets, tacos, hot dogs, pugs, bathtubs). As university engineering and news reports consistently note, **"most flights are much shorter, often under 30 feet (~9 m)"** [58]:

- **Pure Ballistic Physics Sanity Check:** An unwinged or stalled craft pushed off height $H$ at horizontal speed $v_0$ falls in $t_{\text{fall}} \approx \sqrt{2H/g}$ (vacuum):
  - From $H = 6.7\text{ m}$ (22 ft): $t_{\text{fall}} = 1.17\text{ s}$. At $v_0 = 5.0\text{–}6.5\text{ m/s}$, vacuum range is **5.9–7.6 m (19–25 ft)**; with bluff-body drag ($C_D A \approx 1.5\text{–}3.0\text{ m}^2$), actual horizontal impact distance is **5.0–7.0 m (16–23 ft)**.
  - From $H = 8.5\text{ m}$ (28 ft): $t_{\text{fall}} = 1.32\text{ s}$. At $v_0 = 5.0\text{–}7.0\text{ m/s}$, vacuum range is **6.6–9.2 m (22–30 ft)**; with drag, **5.5–8.5 m (18–28 ft)**.
  - From $H = 9.14\text{ m}$ (30 ft): $t_{\text{fall}} = 1.36\text{ s}$. At $v_0 = 5.0\text{–}7.0\text{ m/s}$, range with drag is **6.0–9.0 m (20–30 ft)**.
- **Documented Short & Novelty Flights:**
  - **Blank Space** (Hong Kong 2016, *Mars Attacks!* UFO): **15.0 m (49 ft)** [42].
  - **Cincinnati 2023 1st Place Biplane**: **15.5 m (51 ft)**; **Team Emboss** (dragonfly): **10.0 m (33 ft)**; **Team May We Help** (untested monoplane): **9.0 m (30 ft)** [59].
  - **Cleveland State University *Flying Vikings*** (2023): **11.9 m (39 ft)** [60]; **2004 X-Wing Glider**: **11.9 m (39 ft)** [2].
  - **Pink Panther** (Dun Laoghaire, Ireland 2018, 9 m ramp): **12.0 m (39 ft)** [34]; **Vienna / Kyiv** novelty winners: **12.0 m (39 ft)** [2].
  - **Tel Aviv (10.5 m)**, **Kuwait (11.0 m)**, **Bogotá (8.0 m)**, **The Need for Speed (7.9 m / 26 ft)** [2].
  - **Nissan Take on Flight** (Nashville 2017, 30 ft ramp, nose-dive on launch): **6.4 m (21 ft)** [55].
  - **Air Pug** (Portland 2015, unwinged pug) & heavy bricks / cart snags: **~3–7 m (10–23 ft)** [16, 42].

---

## 4. Observed Real-World Flugtag Failure Modes

Analysis of competition footage, team postmortems, and aerospace engineering theses reveals **five recurring failure modes** that an ultra-accurate Flugtag simulator must reproduce organically from first-principles physics rather than scripted animations:

### 4.1 Ramp-Lip Pitch-Down ("Tip-Off" Nose-Dive)
- **Observation:** The single most common Flugtag failure—even among engineered gliders (e.g., *Nissan Take on Flight* in Nashville 2017, which dove straight nose-first to 6.4 m / 21 ft despite CAD/simulator modeling [55]).
- **Root Physics:**
  1. **Sequential Wheel Unloading:** As the front wheels cross the sharp 90° deck lip while the rear wheels remain on the deck, the normal force shifts aft of the CG, applying an impulsive **nose-down pitching torque** $\tau_{\text{tip}} = -N_{\text{rear}}(x_{\text{CG}} - x_{\text{rear}})$ over $\Delta t \approx L_{\text{wb}} / v_{\text{edge}}$ (typically 0.15–0.35 s).
  2. **Sub-Stall Launch Speed:** If $v_{\text{edge}} < V_{\text{stall}}$, wing lift is insufficient to oppose gravity ($L < W$), causing rapid downward flight-path angle $\gamma < 0$ and forward CG nose-drop before the pilot can react (*"the launch off the platform happened so fast he didn't have time to throw his weight to the back of the wing"* [55]).
  3. **Dive-Recovery Altitude Loss:** Crafts launched below flying speed must pitch down to accelerate to $V_{\text{glide}}$, burning 50–75% of the scarce 6–9 m launch altitude before pulling out [13].

### 4.2 Aft-CG Pitch-Up Stall & Backflip ("Loop-Out")
- **Observation:** Crafts with heavy decorative tails, rearward pilot seating, or wings mounted too far forward pitch violently nose-up upon leaving the deck, stall past $\alpha_{\text{stall}} \approx 14°\text{–}18°$, lose forward velocity, and either pancake flat or flip upside down into the water (e.g., *Team Emboss* explicitly feared their extended dragonfly tail would flip them backward [59]; London 2008 live report noted backflipping launches off the Serpentine ramp [53]).
- **Root Physics:** Negative static margin ($x_{\text{CG}} > x_{\text{NP}}$, so $\partial C_m / \partial \alpha > 0$) creates divergent pitch-up instability. Furthermore, even with neutral/positive static margin, excessive initial positive wing incidence ($\theta_0 > 12°$) combined with a strong headwind gust causes immediate deep stall and tail-slide.

### 4.3 Structural Wing Fold / Spar Failure
- **Observation:** Foam, cardboard, PVC, or unbraced thin-lumber wings frequently clap upward ("wing fold") right as the craft hits free air at the ramp lip or during pull-out flare, dropping lift instantaneously to near zero.
- **Root Physics:** At launch/pull-out ($n = L/W \approx 1.2\text{–}2.0\text{ g}$), the wing root bending moment for an elliptical/rectangular lift distribution over semi-span $b/2$ is:
  $$M_{\text{root}} \approx \frac{n \cdot W_{\text{fuselage+pilot}}}{2} \cdot \left(\frac{4}{3\pi} \text{ to } \frac{1}{4}\right) b \approx 0.21\text{–}0.25 \cdot n \cdot m_{\text{non-wing}} g \cdot b$$
  For a 100 kg pilot + fuselage on an 8.5 m span at $n = 1.5\text{ g}$, $M_{\text{root}} \approx 2,600\text{–}3,100\text{ N}\cdot\text{m}$! Cheap PVC pipe (Schedule 40 1.5" PVC yield bending moment $\sim 180\text{–}250\text{ N}\cdot\text{m}$) or unreinforced extruded foam ($< 100\text{ N}\cdot\text{m}$) fails immediately unless structurally braced with wire/struts or built around aluminum/carbon box spars (*The Chicken Whisperers* explicitly designed their wing-root joint for ~235 lb per side / ~500 lb total bending load [48]). Torsional divergence (wing twist increasing tip AoA) also breaks weakly skinned foam wings.

### 4.4 Asymmetric Roll / Yaw Spin & Pusher Torque
- **Observation:** Crafts veer sideways off the deck or roll sharply onto one wingtip immediately after launch, cartwheeling into the water.
- **Root Physics:**
  1. **Asymmetric Pusher Force:** Unequal force from left vs. right pushers (or one pusher tripping/slowing) imparts a yaw rate $r \ne 0$ and sideslip $\beta \ne 0$ at launch.
  2. **Crosswind & Dihedral/Weathercock Coupling:** A 3–5 m/s crosswind creates strong sideslip ($\beta \approx 20°\text{–}35°$ at 7 m/s launch speed!), rolling the windward wing up if dihedral is excessive or yawing the nose off-axis if vertical tail area is imbalanced.
  3. **Wing Warp & Asymmetric Stall:** Heat-shrinking film or sloppy rib alignment warps one wing panel to a higher incidence angle [12], causing one wing to stall first at low launch speed and triggering an unrecoverable incipient spin.

### 4.5 Launch Cart Snagging, Wheel Failure & Premature Separation
- **Observation:** One of the highest-frequency real-world failures:
  - *The Wright Burgh'ers* (Pittsburgh 2017): a cart wheel dislodged during the run-up, aborting launch speed [14].
  - *Pittsburgh 2017 unnamed mechanics team*: failed to separate from the cart and *"plunged off the pier nose down with the cart"* [14].
  - *Jacksonville Student Chapter*: *"We built the wheel assembly last, at the last minute, and this was our downfall"* [61].
  - *Ultra Gliders* (Switzerland): pilot launched forward ahead of the snagged craft, leaving the airframe behind on the deck [19].
  - *RC Groups builder postmortem*: sideways steering torque during takeoff run cracked the seat support [13].
- **Root Physics:** Swivel caster flutter, wheel-deck seam jamming, asymmetric brake/chock impact at the lip, or cradle friction preventing clean upward lift-off couples heavy cart inertia directly into the airframe, inducing severe pitch-down/yaw moments or arresting velocity before the lip.

---

## 5. Human Pushing Biomechanics & Launch Velocity Physics

Launch speed at the ramp edge ($v_{\text{edge}}$) is the most sensitive controllable variable in Red Bull Flugtag: aerodynamic lift scales with $v^2$, and kinetic energy scales with $v^2$. Modeling human push propulsion accurately requires coupling **sprint force-velocity biomechanics** with **coupled pusher-plus-craft inertia**, **multi-pusher coordination losses**, and **rolling/sliding friction**.

### 5.1 Single-Pusher Horizontal Force-Velocity Relationship

Human maximal horizontal sprinting mechanics are rigorously characterized by the **linear macroscopic horizontal Force-Velocity (F-v) relationship** established by Samozino et al. (2016) and Morin et al. (2019) [62, 63, 64]:

$$F_{h}(v) = F_0 \left(1 - \frac{v}{v_0}\right), \qquad P_h(v) = F_h(v)\cdot v, \qquad P_{\max} = \frac{F_0 \, v_0}{4}$$

where:
- $F_0$ [N] (or normalized $f_0 = F_0 / m_p$ [N/kg]) is the theoretical maximal horizontal ground reaction force at $v = 0$.
- $v_0$ [m/s] is the theoretical maximal unloaded sprinting velocity.
- $P_{\max}$ [W] (or $p_{\max} = P_{\max} / m_p$ [W/kg]) is peak horizontal mechanical power, achieved at $v = 0.5 \, v_0$.

#### Normative Unloaded Sprint F-v Parameters by Population Tier [62, 63, 65, 66]

| Crew Archetype | Body Mass $m_p$ (kg) | Relative $f_0$ (N/kg) | Peak Horiz. Force $F_0$ (N) | Unloaded $v_0$ (m/s) | Effective Push $v_{0,\text{push}}$ (m/s)* | Peak Power $P_{\max}$ (W/kg / W) | Typical 30 m Unloaded Time (s) |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| **Casual / Office Amateurs** (costumed, non-athletes) | 70–80 | **4.5–6.0** | 340–450 | 6.2–7.5 | **5.6–6.8** | 7.0–11.0 (525–825 W) | 5.2–6.0 |
| **Active Recreational / College Club** | 72–82 | **6.2–7.5** | 470–600 | 7.6–8.8 | **7.0–8.1** | 12.0–16.5 (900–1300 W) | 4.5–5.0 |
| **Trained / Varsity Team-Sport Athletes** | 75–88 | **7.5–8.8** | 600–760 | 8.8–9.8 | **8.1–9.0** | 16.5–21.5 (1350–1800 W) | 4.1–4.5 |
| **Elite Sprinters / Olympic Bobsled Pushers** | 85–100 | **9.0–11.0** | 810–1050 | 9.8–11.5 | **9.0–10.3** | 22.0–30.0 (2000–2800 W) | 3.7–4.0 |

*\*Hands-on pushing posture penalty:* Pushing a craft restricts arm swing, forces forward trunk lean, and requires visual/spatial clearance around wings and struts, reducing effective maximum pushing velocity $v_{0,\text{push}}$ by roughly **7–12%** relative to free sprinting (empirical elite bobsleigh push-start velocities reach **4.0 ± 0.2 m/s** after steps 1–2, **6.2 ± 0.3 m/s** at 10 m, and **7.8 ± 0.5 to 9.2 m/s** at 30 m behind a ~170–210 kg sled [67, 68]).

### 5.2 Velocity Drop-Off Under Load & Coupled Inertia Physics

In resisted sled pushing (high sliding friction $\mu \approx 0.3\text{–}0.5$), velocity decrement scales roughly linearly with load: e.g., pulling/pushing a resistive sled of 50% body mass produces a **40–45% velocity decrement** ($V_{\text{dec}}$) [69].

However, on a **low-friction wheeled Flugtag cart** ($C_{rr} \approx 0.01\text{–}0.04$), the primary load during a 20–25 m sprint is **inertial mass** rather than sliding friction! Because each pusher must accelerate **both** their own body mass $m_p$ and their fraction of the craft+pilot+cart mass $m_c$, the coupled longitudinal equation of motion for $N$ pushers ($N \in [1, 5]$, where $N=5$ only if the pilot also foot-runs) is:

$$\left(m_c + \sum_{i=1}^{N} m_{p,i}\right) \frac{dv}{dt} = \eta_{\text{coord}}(N) \sum_{i=1}^{N} F_{0,i}\left(1 - \frac{v}{v_{0,\text{push},i}}\right) - F_{\text{fric}}(v) - F_{\text{aero}}(v) + m_{\text{tot}} g \sin\theta_{\text{ramp}}$$

subject to the **traction limit** on the deck:
$$F_{h,i}(v) \le \mu_{\text{shoe}} \, m_{p,i} \, g$$

where:
- $F_{\text{fric}}(v) = C_{rr} \cdot \max(0, m_c g \cos\theta_{\text{ramp}} - L(v))$ for wheeled carts (note: as aerodynamic lift $L(v)$ builds during the run, normal force and rolling resistance decrease!), or $\mu_k \cdot \max(0, m_c g \cos\theta_{\text{ramp}} - L(v))$ for skids.
- $F_{\text{aero}}(v) = \frac{1}{2}\rho (v + V_{\text{headwind}})^2 \left(C_{D,\text{craft}} S + N \cdot C_D A_{\text{pusher}}\right)$, with $C_D A_{\text{pusher}} \approx 0.45\text{–}0.60\text{ m}^2$ per upright/leaning runner.
- **Last-Meter Deceleration / Braking Factor:** On an elevated 6–9 m pier, casual pushers instinctively hesitate or shorten strides **1.5–3.0 m before the drop-off** if they are trying not to fall in (though Red Bull encourages/requires pushers to jump in after launch [55]), whereas trained crews drive all the way to the lip and release cleanly. Modeling a `release_margin` of `0.0–2.5 m` captures this real-world effect.

### 5.3 Multi-Pusher Coordination Efficiency ($\eta_{\text{coord}}$)

When multiple people push a single rigid structure simultaneously, total effective horizontal force is strictly less than $N \times F_{\text{solo}}$ due to:
1. **Force-Peak Desynchronization:** Out-of-phase foot strikes cause alternating lateral/yaw perturbations and lower peak impulse; synchronized bobsled force peaks measurably improve start velocity and split times [70].
2. **Spatial / Ergonomic Interference:** Crowding behind a narrow fuselage or under low wings forces awkward handholds and off-axis pushing angles ($\cos\phi < 1$).
3. **Ringelmann Coordination & Motivation Loss:** Classic Ringelmann (1913) / Kravitz & Martin (1986) group-effort scaling shows per-person mechanical output drops monotonically with group size for untrained teams: **100%** ($N=1$), **93%** ($N=2$), **85%** ($N=3$), **77%** ($N=4$), and **70%** ($N=5$) [71, 72]. Trained athletic teams (e.g., rugby packs, bobsled crews) mitigate motivation loss and improve timing synchronization through rehearsal, achieving higher coordination efficiency [70, 73].

| Number of Pushers ($N$) | Casual / Untrained Crew $\eta_{\text{coord}}(N)$ | Rehearsed / Athletic Crew $\eta_{\text{coord}}(N)$ | Effective Equivalent Solo Pushers ($N \cdot \eta$, Casual / Trained) |
| :---: | :---: | :---: | :---: |
| **1** | 1.00 | 1.00 | 1.00 / 1.00 |
| **2** | 0.92 | 0.96 | 1.84 / 1.92 |
| **3** | 0.84 | 0.92 | 2.52 / 2.76 |
| **4** *(standard Flugtag)* | **0.77** | **0.88–0.92** | **3.08 / 3.52–3.68** |
| **5** *(4 crew + foot-running pilot)* | 0.70 | 0.84–0.88 | 3.50 / 4.20–4.40 |

### 5.4 Realistic Ramp-Edge Launch Velocities ($v_{\text{edge}}$) Over $L_{\text{run}} = 22\text{ m}$ (Flat Deck, Calm Air)

Integrating the coupled F-v equation above across representative Flugtag craft masses ($m_c = 50\text{–}250\text{ kg}$ incl. pilot & cart), running gears, and crew archetypes yields the following physical launch-speed envelopes:

| Scenario | Crew ($N$ pushers) | Craft + Pilot + Cart Mass $m_c$ | Gear ($C_{rr}$ or $\mu_k$) | Launch Speed $v_{\text{edge}}$ | Speed (mph) | Time to Lip (s) |
| :--- | :--- | :---: | :---: | :---: | :---: | :---: |
| **Heavy Brick on Skids** (casual) | 4 Casual ($m_p=75\text{ kg}$) | 200 kg (441 lb) | Wood skids ($\mu_k=0.35$) | **2.8–3.6 m/s** | 6.3–8.1 mph | 6.5–8.0 s |
| **Heavy Novelty Craft on Casters** (casual) | 4 Casual | 180 kg (397 lb) | Casters ($C_{rr}=0.04$) | **4.8–5.5 m/s** | 10.7–12.3 mph | 4.6–5.2 s |
| **Typical Amateur Glider on Wheels** (recreational) | 4 Recreational ($m_p=77\text{ kg}$) | 140 kg (309 lb) | Pneumatic ($C_{rr}=0.015$) | **6.4–7.2 m/s** | 14.3–16.1 mph | 3.8–4.2 s |
| **Solo Foot-Launch Glider** (trained pilot) | 1 Trained ($m_p=70\text{ kg}$) | 45 kg craft (115 kg tot) | Foot-launch ($C_{rr}=0$) | **6.5–7.4 m/s** | 14.5–16.6 mph | 3.8–4.3 s |
| **Record-Chaser Ultralight** (trained crew) | 4 Trained ($m_p=80\text{ kg}$) | 115 kg (254 lb) | Pneumatic ($C_{rr}=0.010$) | **7.6–8.4 m/s** | 17.0–18.8 mph | 3.4–3.7 s |
| **Olympic Bobsled-Tier Crew + Ultralight** (upper physical bound) | 4 Elite ($m_p=90\text{ kg}$) | 100 kg (220 lb) | Pneumatic ($C_{rr}=0.008$) | **8.8–9.6 m/s** | 19.7–21.5 mph | 3.0–3.3 s |
| **Overweight Sandbox Craft (250 kg)** (casual vs trained) | 4 Casual / 4 Trained | 250 kg (551 lb) | Pneumatic ($C_{rr}=0.015$) | **4.6–5.2 / 6.8–7.5 m/s** | 10.3–11.6 / 15.2–16.8 mph | 4.9 / 3.9 s |

> **Key Physical Takeaway:** On a flat 22 m push run in calm air, even an elite 4-person human crew pushing a 100–120 kg glider physically tops out around **8.0–9.5 m/s (18–21 mph)**—right near the stall speed of a 28 ft glider! A **2–3 m/s headwind** raises launch airspeed to **10–12.5 m/s (22–28 mph)**, which is why coastal headwinds (plus low wing loading and low-friction wheels) make or break long Flugtag flights.

---

## 6. Calibration Benchmark Table (Physics Engine & Verifier Targets)

The physics engine (`02-aerodynamics-and-flight-dynamics.md`) and automated verification suite should reproduce the following **eight reference calibration regimes** within their documented real-world tolerances:

| # | Benchmark Archetype & Real-World Anchor | Rule / Deck Setup ($H_{\text{ramp}}$, $L_{\text{run}}$) | Craft Specs ($b$, $S$, $m_{\text{tot}}$, $C_{D0}$, $L/D_{\text{eff}}$) | Launch Crew & Wind ($v_{\text{edge}}$, $V_{\text{headwind}}$) | Target Distance Range | Target Air Time | Expected Physics Behavior / Verification Assertion |
| :-: | :--- | :--- | :--- | :--- | :---: | :---: | :--- |
| **B1** | **World Record Ultralight Flying Wing**<br>*(Anchor: The Chicken Whisperers, Long Beach 2013 — 78.64 m)* | $H = 7.2\text{ m}$ eff. CG (22 ft cart+tide)<br>$L_{\text{run}} = 22\text{ m}$ | $b = 8.53\text{ m}$ (28 ft), $S = 14.0\text{ m}^2$<br>$m = 105\text{ kg}$ (45 craft + 60 pilot)<br>$C_{D0} \approx 0.038$, $L/D_{\text{eff}} \approx 10.5\text{–}12$ (w/ winglets + GE) | 4 Trained pushers, pneumatic cart<br>$v_{\text{edge}} \approx 7.8\text{–}8.4\text{ m/s}$<br>$V_w = +2.5\text{ m/s}$ headwind (+0.2 m/s pier updraft) | **72–85 m**<br>(236–279 ft)<br>*(Target: ~78.6 m)* | **8.5–11.0 s** | Immediate above-stall departure (no dive loss); smooth shallow glide; ground-effect flare in final 3 m. |
| **B2** | **World Record Ultralight (Calm Standard Deck)**<br>*(Standardized 8.5 m calm-air reference)* | $H = 8.5\text{ m}$ (28 ft)<br>$L_{\text{run}} = 22\text{ m}$ | Same as B1 ($b = 8.53\text{ m}$, $S = 14.0\text{ m}^2$, $m = 105\text{ kg}$, $L/D_{\text{eff}} \approx 9.5\text{–}11$) | 4 Trained pushers, pneumatic cart<br>$v_{\text{edge}} \approx 8.0\text{ m/s}$<br>$V_w = 0.0\text{ m/s}$ (calm) | **65–82 m**<br>(213–269 ft) | **7.5–10.0 s** | Slight initial dip (~1.5 m) to trim speed, then steady glide into ground effect. |
| **B3** | **Legacy High-Cart / High-Deck Record Glider**<br>*(Anchor: Twin Cities 2010 — 63.1 m; Mainz 2012 — 69.8 m)* | $H = 9.14\text{ m}$ (30 ft) to $12\text{ m}$ eff.<br>$L_{\text{run}} = 22\text{ m}$ | $b = 9.14\text{ m}$ (30 ft), $S = 16.0\text{ m}^2$<br>$m = 135\text{ kg}$ (60 craft + 75 pilot)<br>$C_{D0} \approx 0.055$, $L/D_{\text{eff}} \approx 6.5\text{–}7.5$ | 4 Trained pushers, tall cart<br>$v_{\text{edge}} \approx 7.2\text{–}7.8\text{ m/s}$<br>$V_w = 0\text{–}1.5\text{ m/s}$ | **58–72 m**<br>(190–236 ft) | **6.5–9.0 s** | Higher wing loading requires modest dive-out from high cart before establishing ~7:1 glide. |
| **B4** | **Competent Hang-Glider / Rogallo / Biplane**<br>*(Anchor: London 2008 Cullinan Bird — 39.5 m; Pittsburgh 2017 Survivor Tractor — 36.9 m)* | $H = 6.7\text{–}8.5\text{ m}$ (22–28 ft)<br>$L_{\text{run}} = 22\text{ m}$ | $b = 7.5\text{–}8.5\text{ m}$, $S = 13\text{–}16\text{ m}^2$<br>$m = 140\text{ kg}$ (65 craft + 75 pilot)<br>$C_{D0} \approx 0.09\text{–}0.12$, $L/D_{\text{eff}} \approx 4.0\text{–}5.5$ | 4 Recreational pushers, pneumatic<br>$v_{\text{edge}} \approx 6.5\text{–}7.2\text{ m/s}$<br>$V_w = 0\text{–}1.5\text{ m/s}$ | **30–45 m**<br>(98–148 ft) | **4.0–6.0 s** | Moderate drag & draggy pilot/struts cap glide ratio; visibly glides past ballistic zone. |
| **B5** | **Mediocre Amateur / Student Glider**<br>*(Anchor: Nashville 2017 Ground Control — 24.7 m; Pittsburgh Roxbury — 23.8 m)* | $H = 7.5\text{ m}$ (25 ft)<br>$L_{\text{run}} = 20\text{ m}$ | $b = 6.5\text{–}7.5\text{ m}$, $S = 11\text{ m}^2$<br>$m = 155\text{ kg}$ (80 craft + 75 pilot)<br>$C_{D0} \approx 0.14\text{–}0.18$, $L/D_{\text{eff}} \approx 2.8\text{–}3.5$ | 4 Recreational pushers, casters<br>$v_{\text{edge}} \approx 5.8\text{–}6.5\text{ m/s}$<br>$V_w = 0\text{ m/s}$ | **18–28 m**<br>(59–92 ft) | **2.5–4.0 s** | Noticeable initial drop to gain airspeed; brief stabilized glide before splashdown. |
| **B6** | **Novelty "Flying Brick" (No Effective Wing)**<br>*(Anchor: Cincinnati/Dublin/Vienna novelty entries — 8–12 m; Air Pug)* | $H = 8.5\text{ m}$ (28 ft)<br>$L_{\text{run}} = 20\text{ m}$ | $b = 2.0\text{–}3.5\text{ m}$ (cosmetic), $S = 3\text{ m}^2$<br>$m = 175\text{ kg}$ (100 craft + 75 pilot)<br>$C_D A \approx 2.2\text{ m}^2$, $L/D < 0.8$ | 4 Casual pushers, small casters<br>$v_{\text{edge}} \approx 4.8\text{–}5.5\text{ m/s}$<br>$V_w = 0\text{ m/s}$ | **6.0–10.5 m**<br>(20–34 ft) | **1.3–1.6 s** | Pure near-ballistic parabolic plunge with slight aerodynamic drag deceleration; zero sustained glide. |
| **B7** | **Failure Mode: Ramp-Lip Tip-Off / Cart Snag**<br>*(Anchor: Nashville 2017 Nissan Take on Flight — 6.4 m / 21 ft)* | $H = 8.5\text{–}9.1\text{ m}$ (28–30 ft)<br>$L_{\text{run}} = 20\text{ m}$ | Forward CG (+10% MAC fwd) or long wheelbase ($L_{\text{wb}} = 2.5\text{ m}$) crossing lip below $V_{\text{stall}}$ | 4 Casual pushers<br>$v_{\text{edge}} \approx 5.0\text{–}6.0\text{ m/s}$<br>No pilot pitch-up reaction | **5.0–9.0 m**<br>(16–30 ft) | **1.2–1.5 s** | Pitch angle rapidly exceeds $-35°$ to $-60°$ nose-down within 0.5 s of lip clearance; spears nose-first into water. |
| **B8** | **Failure Mode: Structural Spar Snap / Aft-CG Flip**<br>*(Anchor: Foam/PVC wing fold & London/Cincinnati tail-heavy flips)* | $H = 8.5\text{ m}$ (28 ft)<br>$L_{\text{run}} = 22\text{ m}$ | **Subcase 8a:** 8.5 m span, unbraced PVC/foam spar ($M_{\text{fail}} < 500\text{ N}\cdot\text{m}$)<br>**Subcase 8b:** Aft CG ($SM < -5\%$) | 4 Trained pushers<br>$v_{\text{edge}} \approx 7.5\text{ m/s}$ | **8a:** **8–15 m**<br>**8b:** **6–14 m** | **1.4–2.2 s** | **8a:** Wing root bending moment exceeds yield right after launch, folding wings and terminating lift.<br>**8b:** Pitch diverges past $+45°$ to $+90°$, stalling and tumbling backward into water. |

---

## 7. References & Primary Sources

1. Red Bull USA, *"Red Bull Flugtag Minneapolis — Official Rules (2026),"* https://www.redbull.com/us-en/events/red-bull-flugtag-minneapolis/red-bull-flugtag-2026-rules
2. Wikipedia, *"Red Bull Flugtag"* (competition history, international/US regional limits & distance records), https://en.wikipedia.org/wiki/Red_Bull_Flugtag
3. Nate Herse (Team Manager & Mechanical Engineer, *The Chicken Whisperers* / Zee.Aero), engineering project summary (2013 Long Beach rules, 22 ft effective launch height due to high tide + 2 ft cart, foot-launch testing, twist-grip rudders, vs. 45 ft German launch height), https://malakye.com/profile/nate-herse-499866
4. CraveDFW, *"Red Bull Flugtag Returns to DFW — Official Rules (2025),"* https://cravedfw.com/2025/04/24/red-bull-flugtag-returns-to-dfw-after-12-years-on-september-13-team-applications-now-open/
5. Urban Milwaukee, *"Launching Homemade Aircraft Into Lake Michigan (Red Bull Flugtag Milwaukee 2022 Rules),"* https://urbanmilwaukee.com/2022/07/05/launching-homemade-aircrafts-into-lake-michigan/
6. Louisville Metro Government Press Release, *"Red Bull Flugtag Louisville 2016 (22 ft deck, 24 ft span, 440 lb limit),"* https://louisvilleky.gov/news/prepare-takeoff-red-bull-flugtag-coming-louisville
7. Northeastern University News, *"Red Bull Flugtag Boston 2016 (24 ft deck, 24 ft span, 400 lb limit),"* https://news.northeastern.edu/2016/08/19/take-5-watch-high-flying-hot-dog-cruise-into-the-charles-river/
8. PR Newswire, *"Red Bull Flugtag Twin Cities Soars to World Record Heights (207 ft, 2010; prior 195 ft Austria 2000 record),"* https://www.prnewswire.com/news-releases/red-bull-flugtag-twin-cities-soars-to-world-record-heights-99181544.html
9. Gulf News, *"Red Bull Flugtag Dubai Tech Specs & Rules (6 m ramp, 180 kg craft, 4 m max wheelbase, 59.4 m 2000 Austria record),"* https://gulfnews.com/general/red-bull-flugtag-fun-1.466794
10. South China Morning Post, *"41 flights to take off from Hong Kong's Kai Tak runway (6 m × 6 m × 3 m, 100 kg, 1 pilot + 3 crew),"* https://www.scmp.com/lifestyle/article/2048281/41-flights-take-hong-kongs-kai-tak-runway-weekend
11. NÜSSLI Group, *"Red Bull Flugtag Zurich 2016 Ramp Engineering Specifications (31 m runway, 25 m × 6 m × 4 m ramp),"* https://www.nussli.com/en/projects/red-bull-flugtag
12. Instructables (*Team Ground Control*, Nashville 2017 winner), *"Homemade Aircraft for Under $1000 (FlugTag Style)"* (aluminum spar, polyiso foam, 18 mph tow test, 3:1 glide ratio, 81 ft from 25 ft), https://www.instructables.com/How-to-Build-a-Homemade-Aircraft-for-Under-1000-Re/
13. RC Groups Aerospace Builder Thread, *"Red Bull Flugtag Airfoil & Launch Analysis"* (tall carts, launch speed vs dive-loss, pilot water-touch measurement), https://www.rcgroups.com/forums/showthread.php?1670199-Red-Bull-Flugtag-Airfoil
14. AOPA Pilot Magazine (Oct 2017), *"A Wish For Wings That Work"* (Pittsburgh 2017: 22 ft deck, *Survivor Tractor* 121 ft, *Flight of the Roxbury* 78 ft, cart wheel failure & nose-down plunge with cart), https://www.aopa.org/news-and-media/all-news/2017/october/pilot/wish-for-wings
15. FOX6 News Milwaukee (July 2022), *"Flugtag at Milwaukee's Veterans Park (27 ft platform, 50-point judge score),"* https://www.fox6now.com/news/red-bull-flugtag-milwaukee-veterans-park
16. Sullivan & Sutton (2014), *"Design of a Red Bull Flugtag Aircraft (RBFG-1),"* San Jose State University MSAE Thesis (nonplanar C-wing efficiency, cockpit water-entry safety, competition parameters), https://www.sjsu.edu/ae/docs/project-thesis/Sullivan.Sutton.S14.pdf
17. Infinity Plus One, *"Live Scoring for Red Bull Flugtag,"* https://www.infinity-plus-one.pro/case-flugtag
18. Alden Rowlyk (2026), *"Red Bull Flugtag Engineering Postmortem (CG, structural testing, launch base separation),"* https://aldenrowlyk.com/projects/flugtag/
19. VoiceTube / Red Bull Compilation Transcript, *"100 Funniest Flights & Crashes From Red Bull Flugtag,"* https://www.voicetube.com/videos/217918
20. Red Bull Canada / Cision News (2013), *"Red Bull Flugtag Ottawa-Gatineau (22 ft deck, 30 s pre-flight skit),"* https://news.cision.com/red-bull-canada/r/final-countdown-to-liftoff--red-bull-flugtag-ottawa-gatineau-takes-flight-saturday--july-27,c9444303
21. Bend Bulletin (2008), *"Portland Red Bull Flugtag (24 ft pier, 1-minute skit),"* https://bendbulletin.com/2008/08/08/for-one-local-its-oregon-or-bust-at-portlands-red-bull-flugtag-competition/
22. British Hang Gliding & Paragliding Association (BHPA) Skywings Archive (Aug 2008), *"London Red Bull Flugtag Record (39.5 m from 6 m ramp, The Cullinan Bird),"* https://www.bhpa.co.uk/news/archive.php?page=7&month=Aug&year=2008&menu=2008
23. SuperAdrianMe (2012), *"Red Bull Flugtag Singapore (6 m deck) & Mainz 69.79 m record by Die Rückkehr der Teichfighter,"* https://www.superadrianme.com/event-2/red-bull-flugtag-coming-to-siloso-beach-sentosa-in-october/
24. Ukraine Kiev Tour (2020), *"Red Bull Flugtag Kyiv (30 m ramp-runway at 6 m height),"* https://ukraine-kiev-tour.com/2020/kiev-red-bull-flugtag.html
25. University of Miami College of Engineering News (Nov 2026), *"Ready, Set, Flugtag Miami (22 ft ramp, 28 ft span, 20 ft length, 400 lb),"* https://news.miami.edu/coe/stories/2026/11/ready-set-flugtag.html
26. Nashville Scene (2017), *"Red Bull Flugtag Nashville (24 ft deck),"* https://www.nashvillescene.com/red-bull-flugtag-returns-to-nashville/article_31c2344d-6e23-53cf-b58d-aa3be5f1b270.html
27. Bend Bulletin (July 2008), *"Red Bull Flugtag Portland (25 ft deck, Nashville 155 ft record),"* https://bendbulletin.com/2008/07/18/when-pigs-fly/
28. Red Bull International (2020), *"Inspired By: The Chicken Whisperers — The day a daring amateur aviator swooped into the history books,"* https://www.redbull.com/int-en/chicken-whisperers-red-bull-flugtag-inspired-by
29. Creative Loafing Tampa (2024), *"Red Bull Flugtag Tampa (27 ft deck; 2008 109 ft & 2011 50 ft winners),"* https://www.cltampa.com/arts/red-bull-flugtag-returns-to-the-tampa-convention-center-this-fall-18079076/
30. KGW News (2015), *"Red Bull Flugtag Portland (28 ft flight deck),"* https://www.kgw.com/article/features/red-bulls-flugtag-took-over-portland-saturday/283-67136135
31. KARE 11 (2019), *"Red Bull Flugtag Twin Cities (30 ft platform, 207 ft record),"* https://www.kare11.com/article/news/local/news-at-4/red-bull-flugtag-returns-to-twin-cities/89-252e11ae-2564-4d70-959f-7dabe3bba765
32. Patch (2011), *"Red Bull Flugtag Tampa (30 ft deck above Seddon Channel),"* https://patch.com/florida/newportrichey/ev--red-bull-flugtag-flying-day-competition-cbf04ea0
33. Los Angeles Times (Sept 21, 2013), *"Red Bull Flugtag lands in Long Beach for a world record (258 ft),"* https://www.latimes.com/local/lanow/la-xpm-2013-sep-21-la-me-ln-flugtab-20130921-story.html
34. Extra.ie (May 2018), *"Red Bull Flugtag Dun Laoghaire Harbour (9 m flight deck, 12 m winning flight),"* https://extra.ie/2018/05/21/entertainment/gallery-the-bold-and-the-brave-of-the-red-bull-flugtag-event-in-dun-laoghaire
35. U.S. Coast Guard / Federal Register Vol. 71 No. 158 (Aug 16, 2006), *"Special Local Regulations: Red Bull Flugtag Baltimore (80-foot-long flight deck),"* https://www.govinfo.gov/content/pkg/FR-2006-08-16/pdf/E6-13424.pdf
36. Wikipedia & x-engineer.org, *"Rolling Resistance Coefficients (pneumatic tires $C_{rr} = 0.01\text{–}0.02$),"* https://en.wikipedia.org/wiki/Rolling_resistance & https://x-engineer.org/rolling-resistance/
37. Afrilcate Engineering Reference, *"Coefficient of Rolling Friction,"* https://afrilcate.com/coefficient-of-rolling-friction/
38. Holkie Caster Engineering (2025), *"The Physics of Rolling Resistance: Stem Casters (ASTM F2267),"* https://holkie.com/blogs/applications-industries/the-physics-of-rolling-resistance-why-stem-casters-move-smoothly
39. University of Florida MAE Design Lab, *"EML2322L Drive Wheel & Caster Bearing Resistance Factor,"* https://web.mae.ufl.edu/designlab/motors/EML2322L%20Drive%20Wheel%20Motor%20Torque%20Calculations.pdf
40. Engineering ToolBox, *"Friction Coefficients for Common Materials and Surfaces,"* https://www.engineeringtoolbox.com/friction-coefficients-d_778.html
41. PR Newswire (Sept 22, 2013), *"National Red Bull Flugtag Five-City Results (wind effects & 258 ft record),"* https://www.prnewswire.com/news-releases/national-red-bull-flugtag-homemade-flying-competition-makes-countrywide-splash-with-five-events-in-one-day-224743802.html
42. Red Bull Canada (2022), *"These are the top 5 Red Bull Flugtag flights of all time"* (*Chicken Whisperers* 78.64 m, *Team iii* 55.5 m, *Blank Space* 15 m, *Air Pug*), https://www.redbull.com/ca-en/best-flugtag-flights
43. Stanford Magazine, *"The Dish — Laura Shane ('08, MS '09) & The Chicken Whisperers,"* https://stanfordmag.org/contents/the-dish-13505
44. Red Bull Australia (2021), *"What's the World Record in Red Bull Flugtag? 78.5m,"* https://www.redbull.com/au-en/what-s-the-world-record-in-red-bull-flugtag-78.5m
45. Red Bull MEA (2015), *"Red Bull Flugtag: Will Dubai break the world record (Laura Shane quote on wind & rudders),"* https://www.redbull.com/mea-en/will-dubai-break-the-world-record
46. Long Beach Post (Sept 23, 2013), *"IN PICTURES: 2013 Red Bull Flugtag in Long Beach,"* https://lbpost.com/esd/hi-lo/in-pictures-2013-red-bull-flugtag-in-long-beach/
47. Boom Supersonic News (2019), *"Boom Employees Take to the Skies in Bizarre Aircraft"* (*Chicken Whisperers* engineer describing armpit-hang piloting & winglet rudders), https://boomsupersonic.com/news/boom-employees-take-to-the-skies-in-bizarre-aircraft
48. YouTube Technical Presentation (Nov 2013), *"Flugtag world record designers tell their secrets"* (*Chicken Whisperers* wing-root bending moment design ~235 lb/side, training hill flight tests), https://www.youtube.com/watch?v=esVPq9rwufk
49. YouTube Testing Video, *"Chicken Whisperers 2013 Flugtag Craft Testing"* (foam, Mylar, balsa, aluminum construction), https://www.youtube.com/watch?v=blYHRQ3Vf6o
50. ZU Media (Sept 28, 2013), *"Long Beach one of five US cities in first national Flugtag,"* https://zunews.com/2013/09/long-beach-one-of-five-us-cities-in-first-national-flugtag/
51. WHYY News (2012), *"Competing flying machines take part in Flugtag (Mainz 229 ft record),"* https://whyy.org/articles/competing-flying-machines-take-part-in-flugtag-show-in-camden/
52. Hackaday (2008), *"Red Bull Flugtag Portland (62 ft winner; 155 ft Nashville banjo US record),"* https://hackaday.com/2008/08/02/red-bull-flugtag-portland/
53. Wikinews (June 7, 2008), *"Second Red Bull Flugtag London lands in Hyde Park (Cullinan Bird distance win, backflip crash),"* https://en.wikinews.org/wiki/Second_%22Red_Bull_Flugtag_London%22_lands_in_Hyde_Park
54. Imperial College London News (2008), *"Those magnificent men and women in their flying machines (6 m Hyde Park ramp, 59 m record),"* https://www.imperial.ac.uk/news/37954/those-magnificent-women-their-flying-machines-/
55. CNET Roadshow (Oct 5, 2017), *"Building a Red Bull Flugtag flying machine is flugging difficult"* (*Nissan Take on Flight* 21 ft nose-dive postmortem; *Team Ground Control* 81 ft win), https://www.cnet.com/roadshow/car-culture/building-a-red-bull-flugtag-flying-machine-is-flugging-difficult/
56. HoboTrashcan (Oct 2006), *"Red Bull Flugtag Baltimore (81 ft, 75 ft flights),"* https://www.hobotrashcan.com/2006/10/26/hanging-around-red-bull-flugtag/
57. Red Bull Canada / Cision (2013), *"Canadian Distance Record (86 ft / 26.2 m Vancouver 2006),"* https://news.cision.com/red-bull-canada/r/sally-s-leap-of-faith--breaks-canadian-distance-record-to-soar-into-victory-at-red-bull-flutag-ottaw,c9446386
58. University of Cincinnati News (Aug 2025), *"Will Red Bull give the 1819 UC Flugtag team its wings? (typical flights under 30 ft),"* https://www.uc.edu/news/articles/2025/08/will-red-bull-give-the-1819-uc-flugtag-team-its-wings.html
59. Scholastic Science World (May 2024), *"Crazy Contraptions Take Flight"* (Cincinnati 2023 results: 51 ft biplane, 33 ft dragonfly, 30 ft monoplane), https://scienceworld.scholastic.com/issues/2023-24/050624/crazy-contraptions-take-flight.html
60. Cleveland State University Engineering News (Sept 2023), *"Vikings Take Flight at Red Bull Flugtag (39 ft),"* https://engineering.csuohio.edu/news/cs/vikings-take-flight-red-bull-flugtag
61. SAME Jacksonville Post Newsletter (Jan 2013), *"Jax Student Chapter Competes in Flugtag Event (wheel assembly failure lesson),"* https://samejax.starchapter.com/images/downloads/Newsletters/engaffect___2013_01.pdf
62. Morin, J.-B. & Samozino, P. (2016/2017), *"Sprint Acceleration Force-Velocity-Power Profiling ($F_0 = 3\text{–}12\text{ N/kg}$, $v_0 = 5\text{–}12\text{ m/s}$, $P_{\max} = 6\text{–}30\text{ W/kg}$),"* https://jbmorin.net/2017/12/13/a-spreadsheet-for-sprint-acceleration-force-velocity-power-profiling/
63. Samozino, P. et al. (2016), *"A simple method for measuring power, force, velocity properties, and mechanical effectiveness in sprint running,"* *Scandinavian Journal of Medicine & Science in Sports*, https://www.researchgate.net/publication/277020032_A_simple_method_for_measuring_power_force_velocity_properties_and_mechanical_effectiveness_in_sprint_running_Simple_method_to_compute_sprint_mechanics
64. Frontiers in Sports and Active Living (2024), *"Anthropometric and mechanical factors determining sprint ($F_0 = 7.07 \pm 0.82\text{ N/kg}$, $v_0 = 9.18 \pm 0.54\text{ m/s}$, $P_{\max} = 16.23 \pm 2.19\text{ W/kg}$),"* https://www.frontiersin.org/journals/sports-and-active-living/articles/10.3389/fspor.2024.1480973/full
65. Semantic Scholar Review (2022), *"A Brief Review of Selected Biomechanical Variables for Sport ($F_0 = 6\text{–}10\text{ N/kg}$, $v_0 = 6\text{–}11\text{ m/s}$, $P_{\max} = 11\text{–}25\text{ W/kg}$),"* https://pdfs.semanticscholar.org/f2a2/5965b6e8ca3e69ec3db532686630b382e005.pdf
66. ResearchGate (2023), *"Normative spatiotemporal and ground reaction force data for sprinting (non-sprinters 8.53 m/s vs sprinters 9.62 m/s),"* https://www.researchgate.net/publication/374575046_Normative_spatiotemporal_and_ground_reaction_force_data_for_female_and_male_sprinting
67. Goldmann, J.-P., Pohlen, J. & Zedler, M. (2024), *"Forefoot Bending Stiffness in the Bobsleigh Push-Start"* (ISBS Proceedings: running speeds 4.0 m/s at contacts 1–2, 6.2 m/s at 10 m, 7.8 ± 0.5 m/s at 30 m), https://commons.nmu.edu/cgi/viewcontent.cgi?article=2888&context=isbs
68. SciSpace / Sports Biomechanics, *"The Bobsled Push Start: Influence on Race Outcome and Push Performance,"* https://scispace.com/pdf/the-bobsled-push-start-influence-on-race-outcome-and-push-4mbmawb01v.pdf
69. Journal of Human Kinetics (2025), *"Randomized Controlled Trial of Unresisted vs. Heavy Resisted Sprint Training (50% BM sled $V_{\text{dec}} = 40.8\text{–}45.3\%$),"* https://jhk.termedia.pl/A-Randomized-Controlled-Trial-of-Unresisted-vs-Heavy-Resisted-Sprint-Training-Programs,200121,0,2.html
70. Lopes et al., *"Two-Man Bobsled Push Start Analysis (synchronized force peaks effect on start speed),"* https://www.researchgate.net/publication/301334255_Two-Man_Bobsled_Push_Start_Analysis
71. Ringelmann (1913) / Kravitz & Martin (1986), *"Ringelmann Effect Force-Scaling Curve (1: 100%, 2: 93%, 3: 85%, 4: 77%, 5: 70%),"* summarized in https://yukaichou.com/behavioral-analysis/social-loafing-ringelmann-latane-group-productivity/
72. Sitraka Engineering Summary, *"Ringelmann's Rope Effort Curve,"* https://sitraka.lu/machine-learning/ai-history-winters-and-jobs/
73. PMC / Sports Medicine Review (2023), *"A Review of the Biomechanical Determinants of Rugby Scrummaging (multi-player force summation & coordination loss),"* https://pmc.ncbi.nlm.nih.gov/articles/PMC9924573/
