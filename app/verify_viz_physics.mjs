#!/usr/bin/env node
/**
 * Verification Script for /home/antigravity/flugtag-sim/app/flugtag_simulator.html
 * Extracts and tests the EXACT embedded JS physics core against v1.1 calibration_check.py benchmarks.
 */

import fs from 'node:fs';
import vm from 'node:vm';
import path from 'node:path';

const htmlPath = path.resolve('/home/antigravity/flugtag-sim/app/flugtag_simulator.html');
const html = fs.readFileSync(htmlPath, 'utf8');

console.log('==========================================================================================');
console.log('FLUGTAG SIMULATOR HTML — PHYSICS CORE & STANDALONE VERIFICATION SUITE');
console.log('==========================================================================================');

let failures = 0;
function assert(cond, msg) {
  if (!cond) {
    console.error(`  [FAIL] ${msg}`);
    failures++;
  } else {
    console.log(`  [PASS] ${msg}`);
  }
}

// 1. Offline / Zero-CDN Check & Full <script> Syntax Check
const externalLinks = html.match(/https?:\/\/[^\s"'<>]+/g) || [];
assert(externalLinks.length === 0, `Zero external CDN/HTTP dependencies (found ${externalLinks.length})`);

const scriptMatch = html.match(/<script>([\s\S]*?)<\/script>/);
assert(!!scriptMatch, 'Found embedded <script> block in HTML');
try {
  new vm.Script(scriptMatch[1], { filename: 'flugtag_simulator.html' });
  assert(true, 'Full embedded <script> parses with zero JS syntax errors');
} catch (err) {
  assert(false, `JS syntax error in <script>: ${err.message}`);
  process.exit(1);
}

// 2. Extract exact physics core between markers
const startTag = '// === FLUGTAG_PHYSICS_CORE_START ===';
const endTag = '// === FLUGTAG_PHYSICS_CORE_END ===';
const sIdx = html.indexOf(startTag);
const eIdx = html.indexOf(endTag);
assert(sIdx !== -1 && eIdx > sIdx, 'Located FLUGTAG_PHYSICS_CORE markers');

const coreCode = html.slice(sIdx, eIdx + endTag.length) + `
return { G, DEG, RAD, AIRFOILS, MATERIALS, BRACING_FACTORS, CREW_ARCHETYPES, VENUES, PRESETS,
  makeDefaultCraft, evaluateSectionPolar, oswaldEfficiency, computeSparProperties,
  buildStripsAndMetrics, simulate3DOF, validateCompliance, analyzeFlight };
`;
const core = new Function(coreCode)();

const {
  G, DEG, RAD, AIRFOILS, MATERIALS, CREW_ARCHETYPES, VENUES, PRESETS,
  makeDefaultCraft, evaluateSectionPolar, oswaldEfficiency, buildStripsAndMetrics,
  simulate3DOF, validateCompliance, analyzeFlight
} = core;

const clone = (x) => JSON.parse(JSON.stringify(x));

// 3. Test 0A: Analytical Ballistic Vacuum Check
console.log('\n[TEST 0A] Analytical Ballistic Vacuum Check');
const vacCraft = makeDefaultCraft({
  m_airframe: 75, m_pilot: 75, hull_bottom_z_b: 0, hull_nose_x_b: 0, hull_tail_x_b: 0, gear_mode: 'hand_carried'
});
const envVac = Object.assign({}, VENUES.std_us_28, { H_ramp: 9.144, wind_speed_ms: 0, pier_updraft_ms: 0 });
const rVac = simulate3DOF(vacCraft, CREW_ARCHETYPES.varsity_athletes, envVac, {
  dt: 1 / 240, disable_aero: true, initial_free_air: true, init_state: [0, -9.144, 8.0, 0, 0, 0], pilot_mode: 'hands_off'
});
const dExact = 8.0 * Math.sqrt(2 * 9.144 / G);
const vacErr = Math.abs(rVac.official_distance_m - dExact);
assert(!rVac.has_nan && vacErr < 1e-4, `Vacuum ballistic D=${rVac.official_distance_m.toFixed(6)} m (exact ${dExact.toFixed(6)} m, err=${vacErr.toExponential(2)}, E_err=${rVac.energy_rel_err.toExponential(2)})`);

// 4. Test 0B: All 8 Canonical Airfoils [-180°, +180°] Zero-NaN & Monotonic Stall Drop
console.log('\n[TEST 0B] All 8 Canonical Airfoils [-180°, +180°] Sweep');
let polarNans = 0, polarNonMono = 0;
for (const [afId, af] of Object.entries(AIRFOILS)) {
  const AR_t = 5.5;
  const e_t = oswaldEfficiency(AR_t, 0.7, 0.0, af.cd0_ref);
  for (let deg = -180; deg <= 180; deg++) {
    for (const Re_t of [1.5e5, 5e5, 1.2e6]) {
      const pol = evaluateSectionPolar(af, deg * DEG, Re_t, AR_t, AR_t, e_t, 0.0, 1.0, 0.0, 0.30);
      if (!Number.isFinite(pol[0]) || !Number.isFinite(pol[1]) || !Number.isFinite(pol[2])) polarNans++;
    }
  }
  const as3d = evaluateSectionPolar(af, 0, 5e5, AR_t, AR_t, e_t, 0, 1, 0, 0.3)[4] * RAD;
  const clPre = evaluateSectionPolar(af, (as3d - 1) * DEG, 5e5, AR_t, AR_t, e_t, 0, 1, 0, 0.3)[0];
  const clPost = evaluateSectionPolar(af, (as3d + 3) * DEG, 5e5, AR_t, AR_t, e_t, 0, 1, 0, 0.3)[0];
  if (clPost >= clPre) polarNonMono++;
}
assert(Object.keys(AIRFOILS).length === 8 && polarNans === 0 && polarNonMono === 0,
  `All 8 airfoils monotonic post-stall & zero NaN across [-180°, +180°] (NaNs=${polarNans}, nonMono=${polarNonMono})`);

// 5. All 8 Curated Presets Smoke & Calibration Verification
console.log('\n[PRESETS] Running All 8 Curated Presets (240 Hz RK4)');
const presetResults = {};
for (const p of PRESETS) {
  const env = Object.assign(clone(VENUES[p.venue]), p.envOverride || {});
  const res = simulate3DOF(clone(p.craft), clone(p.crewOverride), env, { dt: 1 / 240, pilot_mode: p.pilotMode });
  const diag = analyzeFlight(res, p.craft, p.crewOverride);
  const comp = validateCompliance(p.craft, p.crewOverride, env, false);
  presetResults[p.id] = res;
  console.log(`  ${p.shortName.padEnd(23)} | Dist=${res.official_distance_m.toFixed(2).padStart(6)} m (${(res.official_distance_m * 3.28084).toFixed(1).padStart(5)} ft) | AirT=${res.air_time_s.toFixed(2)}s | V_lip=${res.lip_speed_ms.toFixed(2)} | L/D=${res.mean_LD.toFixed(1).padStart(4)} | Load=${(res.peak_load_ratio * 100).toFixed(0).padStart(3)}% | Snap=${String(res.spar_broken).padEnd(5)} | Legal=${comp.isCompliant} | ${diag.code}`);
  assert(!res.has_nan && res.official_distance_m > 2.0, `${p.shortName}: zero NaN & valid flight`);
}

// 6. Specific Calibrated Benchmarks vs calibration_check.py
console.log('\n[CALIBRATION CHECKS vs Python v1.1 Reference]');
const cwRes = presetResults.chicken_whisperers;
assert(cwRes.official_distance_m >= 70.0 && cwRes.official_distance_m <= 82.0,
  `Chicken Whisperers WR (LB 2013): ${cwRes.official_distance_m.toFixed(2)} m in [70, 82] m (Py ref: 79.64 m)`);

const caRes = presetResults.carbon_albatross;
assert(caRes.official_distance_m >= 60.0 && caRes.official_distance_m <= 76.0,
  `Carbon Albatross (Std 8.5m): ${caRes.official_distance_m.toFixed(2)} m in [60, 76] m (Py ref: 64.67 m)`);

const biRes = presetResults.barnstormer_biplane;
assert(biRes.official_distance_m >= 24.0 && biRes.official_distance_m <= 40.0,
  `Barnstormer Biplane (Std 8.5m): ${biRes.official_distance_m.toFixed(2)} m in [24, 40] m (Py ref: 36.54 m)`);

// Amateur Glider reference from calibration_check.py
const amat = makeDefaultCraft({
  name: 'Amateur Glider', span: 8.20, root_chord: 2.00, tip_chord: 1.60, sweep_deg: 2.0, dihedral_deg: 3.0,
  incidence_deg: 6.0, washout_deg: -2.0, trim_deg: 0.0, airfoil_id: 'eppler_423',
  wing_x_root_c4: 0.10, wing_z_root: -0.30, tail_type: 'conventional', S_t: 1.80, AR_t: 4.0,
  tail_incidence_deg: -3.5, tail_x_ac: -3.20, tail_z_ac: -0.35, eta_t: 0.90,
  m_airframe: 45.0, m_pilot: 75.0, m_wing_half: 15.0, x_cg_S: -0.02, z_cg_S: 0.15, Iyy: 125.0,
  control_mode: 'elevator', fuselage_Sx: 0.62, fuselage_CDx: 0.80, fuselage_Sz: 1.05, fuselage_CDz: 1.05,
  fuselage_vol: 0.40, fuselage_L_over_D: 3.5, fuselage_width: 0.75,
  pilot_Sx: 0.50, pilot_CDx: 1.05, pilot_Sz: 0.40, pilot_CDz: 1.15, fixed_gear_CDA: 0.18,
  material_id: 'wood_bamboo_mylar', bracing_type: 'wire', spar_reinforcement: 1.0,
  gear_mode: 'wheeled_cart', m_cart: 0.0, wheelbase: 1.50, front_axle_x_from_cg: 0.75,
  gear_height: 0.80, wheel_radius: 0.18, mu_roll: 0.015, hull_bottom_z_b: 0.75, hull_nose_x_b: 1.30, hull_tail_x_b: -3.20
});
const envAmat = Object.assign(clone(VENUES.std_us_28), { wind_speed_ms: 0.0, pier_updraft_ms: 0.0 });
const rAmat = simulate3DOF(amat, CREW_ARCHETYPES.varsity_athletes, envAmat, { dt: 1 / 240, pilot_mode: 'water_flare' });
assert(rAmat.official_distance_m >= 23.0 && rAmat.official_distance_m <= 36.0,
  `Amateur Glider (calm, varsity): ${rAmat.official_distance_m.toFixed(2)} m (Py ref: 24.22 m)`);

const fcRes = presetResults.flying_couch;
assert(fcRes.official_distance_m >= 4.5 && fcRes.official_distance_m <= 12.0,
  `Flying Couch (Casual, wb=2.2m): ${fcRes.official_distance_m.toFixed(2)} m in [4.5, 12] m (Py ref: 5.12 m)`);

// 7. Failure Mode 5A: Ramp-Lip Tip-Off Nose Dive
const cTw = clone(amat); cTw.wheelbase = 2.40; cTw.front_axle_x_from_cg = 1.20; cTw.mu_roll = 0.035; cTw.gear_mode = 'wheeled_cart';
const cTh = clone(amat); cTh.gear_mode = 'hand_carried';
const rTw = simulate3DOF(cTw, CREW_ARCHETYPES.office_amateurs, envAmat, { dt: 1 / 240, pilot_mode: 'hands_off' });
const rTh = simulate3DOF(cTh, CREW_ARCHETYPES.office_amateurs, envAmat, { dt: 1 / 240, pilot_mode: 'hands_off' });
assert(rTw.lip_pitch_rate_dps < -25.0 && rTw.official_distance_m < rTh.official_distance_m - 4.0,
  `Tip-Off Nose-Dive: wheeled=${rTw.official_distance_m.toFixed(2)} m (q_lip=${rTw.lip_pitch_rate_dps.toFixed(1)}°/s) vs hand=${rTh.official_distance_m.toFixed(2)} m (Py ref: 8.28 vs 15.71 m)`);

// 8. Failure Mode 5B: Aft-CG Pitch-Up Stall & Flip
const cgBase = makeDefaultCraft({
  span: 8.50, root_chord: 1.95, tip_chord: 1.35, sweep_deg: 2.0, dihedral_deg: 3.0, incidence_deg: 5.0, washout_deg: -2.0,
  trim_deg: 0.0, airfoil_id: 'clark_y', wing_x_root_c4: 0.10, wing_z_root: -0.25,
  tail_type: 'conventional', S_t: 1.60, AR_t: 4.5, tail_incidence_deg: -2.5, tail_x_ac: -3.50, tail_z_ac: -0.45, eta_t: 0.92,
  m_airframe: 38.0, m_pilot: 68.0, m_wing_half: 11.0, x_cg_S: +0.02, z_cg_S: 0.05, Iyy: 95.0, control_mode: 'elevator',
  fuselage_Sx: 0.22, fuselage_CDx: 0.22, fuselage_Sz: 0.60, fuselage_CDz: 0.85, fuselage_vol: 0.22, fuselage_L_over_D: 5.0, fuselage_width: 0.55,
  pilot_Sx: 0.22, pilot_CDx: 0.85, pilot_Sz: 0.65, pilot_CDz: 1.15, material_id: 'aluminum_ripstop', bracing_type: 'none', spar_reinforcement: 1.0,
  gear_mode: 'detachable_dolly', m_cart: 12.0, wheelbase: 1.50, front_axle_x_from_cg: 0.75, gear_height: 0.85, wheel_radius: 0.20, mu_roll: 0.012,
  x_cart_stop: 0.65, hull_bottom_z_b: 0.55, hull_nose_x_b: 1.30, hull_tail_x_b: -3.50
});
const cgAft = clone(cgBase); cgAft.x_cg_S = -0.52;
const env2hw = Object.assign(clone(VENUES.std_us_28), { wind_speed_ms: 2.0, pier_updraft_ms: 0.0 });
const rCgStb = simulate3DOF(cgBase, CREW_ARCHETYPES.varsity_athletes, env2hw, { dt: 1 / 240, pilot_mode: 'hands_off' });
const rCgAft = simulate3DOF(cgAft, CREW_ARCHETYPES.varsity_athletes, env2hw, { dt: 1 / 240, pilot_mode: 'hands_off' });
assert(rCgAft.static_margin_mac < -0.15 && rCgAft.max_pitch_deg > 40.0 && rCgAft.official_distance_m < 14.0,
  `Aft-CG Flip: stable=${rCgStb.official_distance_m.toFixed(2)} m vs aft=${rCgAft.official_distance_m.toFixed(2)} m (max_pitch=+${rCgAft.max_pitch_deg.toFixed(1)}°, Py ref: 8.06 m / +52.6°)`);

// 9. Failure Mode 5C: Cardboard & Unbraced PVC Spar Snap vs Wire-Braced Survival
const origRes = presetResults.featherweight_origami;
const origPvc = clone(PRESETS.find(p => p.id === 'featherweight_origami').craft);
origPvc.material_id = 'pvc_coroplast';
const origPvcWire = clone(origPvc); origPvcWire.bracing_type = 'wire';
const envLoad = Object.assign(clone(VENUES.std_us_28), { wind_speed_ms: 2.5, pier_updraft_ms: 0.0 });
const rPvc = simulate3DOF(origPvc, CREW_ARCHETYPES.olympic_sprinters, envLoad, { dt: 1 / 240, pilot_mode: 'water_flare' });
const rPvcWire = simulate3DOF(origPvcWire, CREW_ARCHETYPES.olympic_sprinters, envLoad, { dt: 1 / 240, pilot_mode: 'water_flare' });
assert(origRes.spar_broken && origRes.official_distance_m < 14.0 && rPvc.spar_broken && !rPvcWire.spar_broken && rPvcWire.official_distance_m > 60.0,
  `Unified Spar Snap: cardboard snapped t=${origRes.spar_break_time_s.toFixed(2)}s (${origRes.official_distance_m.toFixed(2)}m, Py 9.55m) | PVC snapped (${rPvc.official_distance_m.toFixed(2)}m, Py 54.77m) | PVC+wire survived (${rPvcWire.official_distance_m.toFixed(2)}m, Py 68.54m)`);

// 10. Gust Turbulence Determinism Check
const envGust = Object.assign(clone(VENUES.minneapolis), { seed: 42 });
const rG1 = simulate3DOF(clone(PRESETS[0].craft), clone(PRESETS[0].crewOverride), envGust, { dt: 1 / 240, pilot_mode: 'water_flare' });
const rG2 = simulate3DOF(clone(PRESETS[0].craft), clone(PRESETS[0].crewOverride), envGust, { dt: 1 / 240, pilot_mode: 'water_flare' });
assert(!rG1.has_nan && rG1.official_distance_m === rG2.official_distance_m,
  `Dryden/OU Gust Determinism: seed=42 exact match (${rG1.official_distance_m.toFixed(4)} m === ${rG2.official_distance_m.toFixed(4)} m)`);

// 11. 10x10 Sweep Speed Benchmark (100 full flights at dt=1/120s)
const t0 = performance.now();
let sweepNans = 0;
for (let i = 0; i < 100; i++) {
  const c = clone(PRESETS[0].craft);
  c.span = 4.5 + (i % 10) * 0.45;
  const cr = clone(PRESETS[0].crewOverride);
  cr.F0_ind = 400 + Math.floor(i / 10) * 55;
  const rs = simulate3DOF(c, cr, clone(VENUES.long_beach), { dt: 1 / 120, pilot_mode: 'water_flare' });
  if (rs.has_nan) sweepNans++;
}
const dtMs = performance.now() - t0;
assert(sweepNans === 0 && dtMs < 5000, `10×10 Batch Sweep (100 flights): ${dtMs.toFixed(1)} ms (${Math.round(100 / (dtMs / 1000))} runs/sec), NaNs=${sweepNans}`);

console.log('\n==========================================================================================');
console.log(`VERIFICATION RESULT: ${failures === 0 ? 'ALL PASSED ✅' : `${failures} FAILED ❌`}`);
console.log('==========================================================================================');
process.exit(failures === 0 ? 0 : 1);
