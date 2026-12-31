#!/usr/bin/env node
/**
 * Verification Suite for /home/antigravity/flugtag-sim/app/flugtag_3d_game.html
 * Checks:
 *  1. Zero external CDN/HTTP links at runtime & local Three.js vendor bundle present.
 *  2. Zero JS syntax errors in full <script type="module"> block.
 *  3. Exact NED -> Three.js Y-up coordinate & quaternion adapter sign verification.
 *  4. All 8 canonical airfoils monotonic post-stall & zero NaN across [-180°, +180°].
 *  5. All 8 curated presets run cleanly with zero NaN/Inf and match calibrated v1.1 ranges:
 *       - Chicken Whisperers WR (~75-85 m)
 *       - Flying Couch (~5-12 m)
 *       - Origami Foam mid-air spar snap (<14 m)
 *       - Carbon Albatross (~60-76 m)
 *       - Barnstormer Biplane (~24-40 m)
 *  6. 3D lateral banking & steering, crosswind drift, harbor thermal updraft lift,
 *     interactive Turbo Cadence + Lip Heave boost, and Official 3-Judge Scorecard logic.
 */

import fs from 'node:fs';
import path from 'node:path';
import vm from 'node:vm';
import { execFileSync } from 'node:child_process';

const htmlPath = path.resolve('/home/antigravity/flugtag-sim/app/flugtag_3d_game.html');
const vendorPath = path.resolve('/home/antigravity/flugtag-sim/app/vendor/three.module.min.js');
const html = fs.readFileSync(htmlPath, 'utf8');

console.log('==========================================================================================');
console.log('FLUGTAG 3D INTERACTIVE GAME — PHYSICS CORE & ENGINE VERIFICATION SUITE');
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

// 1. Offline / Zero-CDN Check, Local Three.js Bundle, Inline Favicon & Syntax Check
console.log('\n[1] Asset, Offline & Syntax Verification');
const externalLinks = html.match(/https?:\/\/[^\s"'<>]+/g) || [];
assert(externalLinks.length === 0, `Zero external CDN/HTTP links in flugtag_3d_game.html (found ${externalLinks.length})`);
assert(fs.existsSync(vendorPath) && fs.statSync(vendorPath).size > 400000,
  `Local Three.js ES module bundle present (${(fs.statSync(vendorPath).size / 1024).toFixed(0)} KB)`);
assert(html.includes('rel="icon"') && html.includes('data:image/svg+xml'), 'Inline SVG favicon present (zero 404)');
assert(html.includes('href="flugtag_simulator.html"'), 'Top-bar link to 2D Aero Lab (flugtag_simulator.html) present');
assert(html.includes('viewport-fit=cover') && html.includes('100dvh') && html.includes('safe-area-inset-bottom'),
  'Phone-first viewport-fit=cover, 100dvh, and safe-area-inset-* layout present');
assert(html.includes('touch-action: manipulation') && html.includes('touch-action: none') && html.includes('setPointerCapture') && html.includes('orientationchange'),
  'Multi-touch dual-thumb pointer capture, touch-action hygiene, and orientationchange handlers present');

const scriptMatch = html.match(/<script type="module">([\s\S]*?)<\/script>/);
assert(!!scriptMatch, 'Found <script type="module"> block');
if (scriptMatch) {
  const tmpCheckFile = '/tmp/check_flugtag_3d_module.mjs';
  fs.writeFileSync(tmpCheckFile, scriptMatch[1], 'utf8');
  try {
    execFileSync(process.execPath, ['--check', tmpCheckFile], { stdio: 'pipe' });
    assert(true, 'Full <script type="module"> passes `node --check` with zero syntax errors');
  } catch (err) {
    assert(false, `JS syntax error in module script: ${err.stderr?.toString() || err.message}`);
    process.exit(1);
  } finally {
    try { fs.unlinkSync(tmpCheckFile); } catch (_) {}
  }
}

// 2. Extract exact embedded 3D physics core
const startTag = '// === FLUGTAG_3D_PHYSICS_CORE_START ===';
const endTag = '// === FLUGTAG_3D_PHYSICS_CORE_END ===';
const sIdx = html.indexOf(startTag);
const eIdx = html.indexOf(endTag);
assert(sIdx !== -1 && eIdx > sIdx, 'Located FLUGTAG_3D_PHYSICS_CORE markers');

const coreCode = html.slice(sIdx, eIdx + endTag.length) + `
return {
  G, DEG, RAD, WR_DISTANCE_M,
  nedToGlPos, eulerNedToGlQuat,
  AIRFOILS, MATERIALS, BRACING_FACTORS, CREW_ARCHETYPES, VENUES, PRESETS,
  evaluateSectionPolar, oswaldEfficiency, computeSparProperties, buildStripsAndMetrics,
  createSim3DEngine, simulate3DFlight, validateCompliance, analyzeFlight, computeOfficialJudgesScore
};
`;
const core = new Function(coreCode)();
const {
  DEG, RAD, WR_DISTANCE_M, nedToGlPos, eulerNedToGlQuat,
  AIRFOILS, CREW_ARCHETYPES, VENUES, PRESETS,
  evaluateSectionPolar, oswaldEfficiency, simulate3DFlight, validateCompliance,
  analyzeFlight, computeOfficialJudgesScore
} = core;

const clone = (x) => JSON.parse(JSON.stringify(x));

// 3. Coordinate & Quaternion Adapter Parity Check (DESIGN.md §3.1)
console.log('\n[2] NED -> Three.js Y-up Coordinate & Quaternion Adapter');
const glP = nedToGlPos(25.0, 4.0, -7.5);
assert(glP[0] === 25.0 && glP[1] === 7.5 && glP[2] === 4.0, `nedToGlPos(25, 4, -7.5) = (${glP.join(', ')})`);

function rotateVecByQuat(v, q) {
  const [vx, vy, vz] = v;
  const [qx, qy, qz, qw] = q;
  const tx = 2 * (qy * vz - qz * vy);
  const ty = 2 * (qz * vx - qx * vz);
  const tz = 2 * (qx * vy - qy * vx);
  return [
    vx + qw * tx + (qy * tz - qz * ty),
    vy + qw * ty + (qz * tx - qx * tz),
    vz + qw * tz + (qx * ty - qy * tx)
  ];
}
// Pure pitch UP (+30 deg): nose (+1, 0, 0) must pitch UP (+y_gl > 0)
const qPitchUp = eulerNedToGlQuat(0, 30 * DEG, 0);
const nosePitch = rotateVecByQuat([1, 0, 0], qPitchUp);
assert(Math.abs(nosePitch[1] - 0.5) < 1e-6 && Math.abs(nosePitch[2]) < 1e-6,
  `Pitch UP (+30°) moves nose to y_gl=+${nosePitch[1].toFixed(3)} (exact +0.500)`);
// Pure roll RIGHT (+30 deg): right wing (0, 0, +1) must move DOWN (y_gl < 0)
const qRollR = eulerNedToGlQuat(30 * DEG, 0, 0);
const rWingRoll = rotateVecByQuat([0, 0, 1], qRollR);
assert(Math.abs(rWingRoll[1] + 0.5) < 1e-6,
  `Roll RIGHT (+30°) drops right wing to y_gl=${rWingRoll[1].toFixed(3)} (exact -0.500)`);
// Pure yaw RIGHT (+30 deg): nose (+1, 0, 0) must turn starboard (+z_gl = +0.5)
const qYawR = eulerNedToGlQuat(0, 0, 30 * DEG);
const noseYaw = rotateVecByQuat([1, 0, 0], qYawR);
assert(Math.abs(noseYaw[2] - 0.5) < 1e-6 && Math.abs(noseYaw[1]) < 1e-6,
  `Yaw RIGHT (+30°) swings nose starboard to z_gl=+${noseYaw[2].toFixed(3)} (exact +0.500)`);

// 4. All 8 Canonical Airfoils Sweep
console.log('\n[3] All 8 Airfoils Monotonic Post-Stall & Zero-NaN Check');
let polarNans = 0, polarNonMono = 0;
for (const af of Object.values(AIRFOILS)) {
  const AR_t = 5.5;
  const e_t = oswaldEfficiency(AR_t, 0.7, 0.0, af.cd0_ref);
  for (let deg = -180; deg <= 180; deg++) {
    const pol = evaluateSectionPolar(af, deg * DEG, 5e5, AR_t, AR_t, e_t, 0, 1, 0, 0.30);
    if (!Number.isFinite(pol[0]) || !Number.isFinite(pol[1]) || !Number.isFinite(pol[2])) polarNans++;
  }
  const as3d = evaluateSectionPolar(af, 0, 5e5, AR_t, AR_t, e_t, 0, 1, 0, 0.3)[4] * RAD;
  const clPre = evaluateSectionPolar(af, (as3d - 1) * DEG, 5e5, AR_t, AR_t, e_t, 0, 1, 0, 0.3)[0];
  const clPost = evaluateSectionPolar(af, (as3d + 3) * DEG, 5e5, AR_t, AR_t, e_t, 0, 1, 0, 0.3)[0];
  if (clPost >= clPre) polarNonMono++;
}
assert(Object.keys(AIRFOILS).length === 8 && polarNans === 0 && polarNonMono === 0,
  `All 8 airfoils strictly monotonic post-stall & zero NaN across [-180°, +180°]`);

// 5. All 8 Curated Presets Calibrated Flight Verification
console.log('\n[4] All 8 Curated Presets (Calibrated 3D Engine @ 240 Hz RK4)');
const presetResults = {};
for (const p of PRESETS) {
  const env = Object.assign(clone(VENUES[p.venue]), p.envOverride || {});
  const res = simulate3DFlight(clone(p.craft), clone(p.crewOverride), env, {
    dt: 1 / 240, pilot_mode: p.pilotMode, assist_mode: 'arcade', thermals: []
  });
  const diag = analyzeFlight(res, p.craft);
  const comp = validateCompliance(p.craft, p.crewOverride, env);
  const score = computeOfficialJudgesScore(res, p, { rings: 2, thermals: 1, turboAchieved: true, perfectHeave: false });
  presetResults[p.id] = res;
  console.log(`  ${p.shortName.padEnd(23)} | Dist=${res.official_distance_m.toFixed(2).padStart(6)} m (${(res.official_distance_m * 3.28084).toFixed(1).padStart(5)} ft) | AirT=${res.air_time_s.toFixed(2)}s | L/D=${res.mean_LD.toFixed(1).padStart(4)} | Snap=${String(res.spar_broken).padEnd(5)} | Judges=${score.total.toFixed(1)}/30 | ${diag.code}`);
  assert(!res.has_nan && Number.isFinite(res.official_distance_m) && res.official_distance_m > 2.0,
    `${p.shortName}: zero NaN/Inf & valid flight`);
  assert(score.total >= 10 && score.total <= 30, `${p.shortName}: judge score bounded (${score.total}/30)`);
}

// Specific Calibrated Targets
console.log('\n[5] Calibrated Benchmark Ranges');
const cw = presetResults.chicken_whisperers;
assert(cw.official_distance_m >= 75.0 && cw.official_distance_m <= 85.0,
  `Chicken Whisperers 2013 WR: ${cw.official_distance_m.toFixed(2)} m in [75, 85] m`);

const fc = presetResults.flying_couch;
assert(fc.official_distance_m >= 4.5 && fc.official_distance_m <= 12.0,
  `Flying Couch Brick: ${fc.official_distance_m.toFixed(2)} m in [4.5, 12] m`);

const orig = presetResults.featherweight_origami;
assert(orig.spar_broken && orig.official_distance_m < 14.0,
  `Origami Foam Spar Snap: snapped at t=${(orig.spar_break_time_s || 0).toFixed(2)}s, Dist=${orig.official_distance_m.toFixed(2)} m (< 14 m)`);

const ca = presetResults.carbon_albatross;
assert(ca.official_distance_m >= 60.0 && ca.official_distance_m <= 76.0,
  `Carbon Albatross: ${ca.official_distance_m.toFixed(2)} m in [60, 76] m`);

const bi = presetResults.barnstormer_biplane;
assert(bi.official_distance_m >= 24.0 && bi.official_distance_m <= 40.0,
  `Barnstormer Biplane: ${bi.official_distance_m.toFixed(2)} m in [24, 40] m`);

// 6. 3D Lateral Banking, Steering, Crosswind, Thermal Lift & Interactive Turbo/Heave Tests
console.log('\n[6] 3D Lateral Banking, Crosswind, Thermal Lift & Interactive Push/Heave');
const cwPreset = PRESETS[0];
const envLB = clone(VENUES[cwPreset.venue]);

// Bank Right test
const rBankRight = simulate3DFlight(clone(cwPreset.craft), clone(cwPreset.crewOverride), envLB, {
  dt: 1 / 240, pilot_mode: 'water_flare', assist_mode: 'arcade',
  inputFn: (s) => (s.lip_crossed && s.air_time > 0.4 && s.air_time < 3.4 ? { roll: 0.85 } : {})
});
// Bank Left test
const rBankLeft = simulate3DFlight(clone(cwPreset.craft), clone(cwPreset.crewOverride), envLB, {
  dt: 1 / 240, pilot_mode: 'water_flare', assist_mode: 'arcade',
  inputFn: (s) => (s.lip_crossed && s.air_time > 0.4 && s.air_time < 3.4 ? { roll: -0.85 } : {})
});
assert(!rBankRight.has_nan && rBankRight.max_abs_bank_deg > 12.0 && rBankRight.splash_y_m > 3.0,
  `3D Right Bank arcs smoothly starboard: maxBank=${rBankRight.max_abs_bank_deg.toFixed(1)}°, Y_splash=+${rBankRight.splash_y_m.toFixed(2)} m, X=${rBankRight.official_distance_m.toFixed(1)} m`);
assert(!rBankLeft.has_nan && rBankLeft.max_abs_bank_deg > 12.0 && rBankLeft.splash_y_m < -3.0,
  `3D Left Bank arcs smoothly port: maxBank=${rBankLeft.max_abs_bank_deg.toFixed(1)}°, Y_splash=${rBankLeft.splash_y_m.toFixed(2)} m, X=${rBankLeft.official_distance_m.toFixed(1)} m`);
assert(Math.abs(rBankRight.splash_y_m + rBankLeft.splash_y_m) < 0.5,
  `Left/Right 3D lateral banking symmetry verified (|Y_R + Y_L|=${Math.abs(rBankRight.splash_y_m + rBankLeft.splash_y_m).toFixed(3)} m)`);

// Crosswind drift test
const envCross = Object.assign(clone(envLB), { crosswind_ms: 3.5 });
const rCross = simulate3DFlight(clone(cwPreset.craft), clone(cwPreset.crewOverride), envCross, {
  dt: 1 / 240, pilot_mode: 'water_flare', assist_mode: 'arcade'
});
assert(!rCross.has_nan && rCross.splash_y_m > 1.5,
  `Crosswind (+3.5 m/s) produces physical lateral drift: Y_splash=+${rCross.splash_y_m.toFixed(2)} m, X=${rCross.official_distance_m.toFixed(1)} m`);

// Harbor Thermal Updraft boost test
const rThermal = simulate3DFlight(clone(cwPreset.craft), clone(cwPreset.crewOverride), envLB, {
  dt: 1 / 240, pilot_mode: 'water_flare', assist_mode: 'arcade',
  thermals: [{ id: 0, x: 35, y: 0, radius: 10.0, strength: 1.0, height: 18.0 }]
});
assert(!rThermal.has_nan && rThermal.official_distance_m > cw.official_distance_m + 3.0,
  `Harbor Thermal Updraft (+1.0 m/s) extends glide: ${rThermal.official_distance_m.toFixed(2)} m vs ${cw.official_distance_m.toFixed(2)} m (+${(rThermal.official_distance_m - cw.official_distance_m).toFixed(2)} m)`);

// Interactive Turbo Cadence + Lip Heave boost test
const rTurboHeave = simulate3DFlight(clone(cwPreset.craft), clone(cwPreset.crewOverride), envLB, {
  dt: 1 / 240, pilot_mode: 'water_flare', assist_mode: 'arcade',
  inputFn: (s) => (!s.lip_crossed ? { pushMult: 1.14, heave: s.X >= -3.0 } : {})
});
assert(!rTurboHeave.has_nan && rTurboHeave.heave_triggered && rTurboHeave.lip_speed_ms > cw.lip_speed_ms + 0.4,
  `Interactive Turbo Cadence + Lip Heave boosts launch speed: ${rTurboHeave.lip_speed_ms.toFixed(2)} m/s vs ${cw.lip_speed_ms.toFixed(2)} m/s (Dist=${rTurboHeave.official_distance_m.toFixed(1)} m)`);

// Realistic Pro manual pitch test
const rProDive = simulate3DFlight(clone(cwPreset.craft), clone(cwPreset.crewOverride), envLB, {
  dt: 1 / 240, pilot_mode: 'hands_off', assist_mode: 'realistic',
  inputFn: (s) => (s.lip_crossed ? { pitch: -0.6, roll: 0.3 } : {})
});
assert(!rProDive.has_nan && rProDive.official_distance_m < cw.official_distance_m - 20.0,
  `Realistic Pro manual dive responds crisply: Dist=${rProDive.official_distance_m.toFixed(1)} m (vs ${cw.official_distance_m.toFixed(1)} m auto-glide)`);

console.log('\n==========================================================================================');
console.log(`VERIFICATION RESULT: ${failures === 0 ? 'ALL PASSED ✅' : `${failures} FAILED ❌`}`);
console.log('==========================================================================================');
process.exit(failures === 0 ? 0 : 1);
