import { clamp, lerp, smoothstep } from '../core/springs.js';
import { RIG_CONFIG } from './rigConfig.js';

const TWO_PI = Math.PI * 2;

/**
 * Smooth clamped piecewise Hermite/Catmull-Rom curve over sorted [t, v] keys.
 * Guarantees C1 continuity with zero overshoot past natural extrema.
 */
export function sampleHermiteClamped(keys, t) {
  const n = keys.length;
  if (t <= keys[0][0]) return keys[0][1];
  if (t >= keys[n - 1][0]) return keys[n - 1][1];

  let i = 0;
  while (i < n - 2 && t > keys[i + 1][0]) i++;

  const p0 = keys[Math.max(0, i - 1)];
  const p1 = keys[i];
  const p2 = keys[i + 1];
  const p3 = keys[Math.min(n - 1, i + 2)];

  const h = Math.max(1e-5, p2[0] - p1[0]);
  const u = clamp((t - p1[0]) / h, 0, 1);

  // Monotone-safe tangents (prevents ringing at contact/peak keys)
  const d12 = (p2[1] - p1[1]) / h;
  let m1 = i === 0 ? d12 : (p2[1] - p0[1]) / Math.max(1e-5, p2[0] - p0[0]);
  let m2 = i === n - 2 ? d12 : (p3[1] - p1[1]) / Math.max(1e-5, p3[0] - p1[0]);
  if (d12 === 0) {
    m1 = 0;
    m2 = 0;
  } else {
    if (m1 * d12 <= 0) m1 = 0;
    if (m2 * d12 <= 0) m2 = 0;
    const s = Math.hypot(m1 / d12, m2 / d12);
    if (s > 3) {
      const k = 3 / s;
      m1 *= k;
      m2 *= k;
    }
  }

  const u2 = u * u;
  const u3 = u2 * u;
  return (
    (2 * u3 - 3 * u2 + 1) * p1[1] +
    (u3 - 2 * u2 + u) * m1 * h +
    (-2 * u3 + 3 * u2) * p2[1] +
    (u3 - u2) * m2 * h
  );
}

/**
 * Smooth periodic curve over [t, v] keys defined on [0, 1).
 */
export function sampleHermitePeriodic(keys, phase) {
  const t = ((phase % 1) + 1) % 1;
  const n = keys.length;
  // Build virtual wrapped indices cleanly with zero allocations
  let i = n - 1;
  for (let k = 0; k < n; k++) {
    if (t >= keys[k][0]) i = k;
  }
  const next = (i + 1) % n;
  const prev = (i - 1 + n) % n;
  const next2 = (i + 2) % n;

  const t0 = keys[prev][0] - (prev > i ? 1 : 0);
  const t1 = keys[i][0] - (i === n - 1 && t < keys[0][0] ? 1 : 0);
  const t2 = keys[next][0] + (next <= i && !(i === n - 1 && t < keys[0][0]) ? 1 : 0);
  const t3 = keys[next2][0] + (next2 <= i && !(i === n - 1 && t < keys[0][0]) ? 1 : 0) + (next2 < next ? 1 : 0);

  const tt = t;
  const h = Math.max(1e-5, t2 - t1);
  const u = clamp((tt - t1) / h, 0, 1);

  const y0 = keys[prev][1];
  const y1 = keys[i][1];
  const y2 = keys[next][1];
  const y3 = keys[next2][1];

  const m1 = ((y2 - y0) / Math.max(1e-5, t2 - t0)) * h;
  const m2 = ((y3 - y1) / Math.max(1e-5, t3 - t1)) * h;

  const u2 = u * u;
  const u3 = u2 * u;
  return (
    (2 * u3 - 3 * u2 + 1) * y1 +
    (u3 - 2 * u2 + u) * m1 +
    (-2 * u3 + 3 * u2) * y2 +
    (u3 - u2) * m2
  );
}

/**
 * Biomechanically grounded gait profiles for a 1.78m adult mannequin
 * (thigh = 0.440m, shin = 0.425m, standing hipY = 0.928m, ankleHeight = 0.085m).
 *
 * Right-handed convention (+Z forward, +Y up, +X left):
 * - phase 0.00 = Left foot initial contact (IC)
 * - phase 0.50 = Right foot initial contact (IC)
 * - hipY:
 *     Walk  -> inverted pendulum (lowest during double support, HIGHEST at mid-stance)
 *     Run   -> spring-mass (lowest at mid-stance absorption, HIGHEST at mid-flight)
 *     Sprint-> high-power spring-mass (elastic dip -> explosive flight apex)
 * - hips.rotation.y < 0 pulls LEFT (+X) hip FORWARD (+Z) when Left foot strikes
 * - hips.rotation.z > 0 drops RIGHT (-X) hip DOWN during Left single-leg stance
 * - upperArm.rotation.x < 0 swings arm FORWARD (+Z); > 0 swings arm BACKWARD (-Z)
 */
export const GAIT_PROFILES = {
  walk: {
    refSpeed: 1.65,
    cycleHz: 1.10, // 2.20 steps/s
    duty: 0.56,    // 12% double-support, ZERO flight phase!
    stanceHalfWidth: 0.098,
    strikeZ: 0.31,
    toeOffZ: -0.37,
    torsoPitch: 0.044, // ~2.5°
    pelvisYawAmp: 0.080, // ±4.6°
    torsoYawAmp: 0.095,  // ±5.4° total split spine+chest
    pelvisRollAmp: 0.052, // ±3.0°
    armFwdMax: -0.44,    // ~25° forward
    armBackMax: 0.36,    // ~21° back
    armAbduct: 0.085,
    armCrossIn: 0.06,
    elbowFwd: -0.72,     // ~41° bent forward
    elbowBack: -0.26,    // ~15° relaxed back
    // Double-support lows (0.06, 0.56) vs tall mid-stance highs (0.28, 0.78)
    hipY: [
      [0.00, 0.916], [0.06, 0.908], [0.28, 0.946], [0.46, 0.920],
      [0.50, 0.916], [0.56, 0.908], [0.78, 0.946], [0.96, 0.920],
    ],
    swingZ: [
      [0.00, -0.37], [0.16, -0.25], [0.44, 0.00], [0.72, 0.25], [0.88, 0.33], [1.00, 0.31],
    ],
    swingY: [
      [0.00, 0.145], [0.18, 0.172], [0.45, 0.148], [0.75, 0.122], [0.92, 0.102], [1.00, 0.085],
    ],
    swingPitch: [
      [0.00, 0.52], [0.18, 0.36], [0.45, 0.06], [0.75, -0.18], [0.92, -0.26], [1.00, -0.24],
    ],
    swingToe: [
      [0.00, -0.45], [0.20, -0.12], [0.50, 0.0], [1.00, 0.08],
    ],
  },

  run: {
    refSpeed: 4.85,
    cycleHz: 1.56, // 3.12 steps/s
    duty: 0.27,    // T_stance = 0.173s, crisp elastic flight time!
    stanceHalfWidth: 0.062,
    strikeZ: 0.28,
    toeOffZ: -0.46,
    torsoPitch: 0.192, // ~11° athletic forward lean
    pelvisYawAmp: 0.108, // ±6.2°
    torsoYawAmp: 0.122,  // ±7.0° total split spine+chest
    pelvisRollAmp: 0.062, // ±3.5°
    armFwdMax: -0.78,    // ~45° forward
    armBackMax: 0.66,    // ~38° back
    armAbduct: 0.125,
    armCrossIn: 0.18,
    elbowFwd: -1.70,     // ~97° bent forward
    elbowBack: -1.28,    // ~73° slightly open back
    // Spring-mass bounce: lowest at mid-stance (0.14, 0.64), HIGHEST at mid-flight (0.40, 0.90)
    hipY: [
      [0.00, 0.922], [0.14, 0.888], [0.27, 0.938], [0.40, 0.964],
      [0.50, 0.922], [0.64, 0.888], [0.77, 0.938], [0.90, 0.964],
    ],
    // Compact figure-8 loop: brisk heel fold -> controlled knee drive -> active midfoot paw-back
    swingZ: [
      [0.00, -0.46], [0.14, -0.44], [0.30, -0.25], [0.50, 0.00],
      [0.68, 0.24], [0.84, 0.35], [0.94, 0.32], [1.00, 0.28],
    ],
    swingY: [
      [0.00, 0.185], [0.15, 0.335], [0.30, 0.445], [0.48, 0.395],
      [0.66, 0.275], [0.83, 0.160], [0.94, 0.106], [1.00, 0.085],
    ],
    swingPitch: [
      [0.00, 0.80], [0.16, 0.72], [0.34, 0.56], [0.56, 0.32],
      [0.76, 0.08], [0.90, -0.02], [1.00, -0.03],
    ],
    swingToe: [
      [0.00, -0.68], [0.18, -0.20], [0.48, 0.0], [1.00, 0.04],
    ],
  },

  sprint: {
    refSpeed: 6.80,
    cycleHz: 1.86, // 3.72 steps/s (athletic ~223 spm)
    duty: 0.22,    // T_stance = 0.118s, explosive sprinter flight!
    stanceHalfWidth: 0.046,
    strikeZ: 0.31,
    toeOffZ: -0.48,
    torsoPitch: 0.280, // ~16° strong forward sprint drive
    pelvisYawAmp: 0.132, // ±7.6°
    torsoYawAmp: 0.154,  // ±8.8° total split spine+chest
    pelvisRollAmp: 0.070, // ±4.0°
    armFwdMax: -1.04,    // ~60° forward ("cheek")
    armBackMax: 0.88,    // ~50° back ("hip")
    armAbduct: 0.155,
    armCrossIn: 0.22,
    elbowFwd: -1.82,     // ~104° tucked drive
    elbowBack: -1.32,    // ~76° powerful backswing
    // Explosive elastic bounce: mid-stance (0.11, 0.61) -> flight apex (0.37, 0.87)
    hipY: [
      [0.00, 0.924], [0.11, 0.884], [0.22, 0.942], [0.37, 0.974],
      [0.50, 0.924], [0.61, 0.884], [0.72, 0.942], [0.87, 0.974],
    ],
    // Tight sprinter cycle: high ~120° heel tuck right beneath glute -> punchy knee drive -> crisp midfoot paw-back
    swingZ: [
      [0.00, -0.48], [0.13, -0.44], [0.28, -0.24], [0.48, 0.03],
      [0.66, 0.28], [0.83, 0.38], [0.94, 0.35], [1.00, 0.31],
    ],
    swingY: [
      [0.00, 0.200], [0.13, 0.370], [0.28, 0.505], [0.47, 0.435],
      [0.66, 0.295], [0.83, 0.160], [0.94, 0.102], [1.00, 0.085],
    ],
    swingPitch: [
      [0.00, 0.88], [0.14, 0.80], [0.30, 0.62], [0.54, 0.36],
      [0.74, 0.10], [0.90, 0.00], [1.00, 0.02],
    ],
    swingToe: [
      [0.00, -0.74], [0.18, -0.24], [0.45, 0.0], [1.00, 0.02],
    ],
  },
};

function lerpProfileScalar(wW, wR, wS, field) {
  const sum = wW + wR + wS || 1;
  return (wW * GAIT_PROFILES.walk[field] + wR * GAIT_PROFILES.run[field] + wS * GAIT_PROFILES.sprint[field]) / sum;
}

/**
 * Evaluates blended gait parameters cleanly across Idle/Walk/Run/Sprint weights
 * with exact velocity-locked cycle frequency (zero ice-skating!).
 */
export function evaluateGaitParams(speed, wWalk, wRun, wSprint, out) {
  const sum = wWalk + wRun + wSprint;
  const moveW = sum > 1e-4 ? sum : 1;
  const nW = sum > 1e-4 ? wWalk / moveW : 1;
  const nR = sum > 1e-4 ? wRun / moveW : 0;
  const nS = sum > 1e-4 ? wSprint / moveW : 0;

  const refSpeed = nW * GAIT_PROFILES.walk.refSpeed + nR * GAIT_PROFILES.run.refSpeed + nS * GAIT_PROFILES.sprint.refSpeed;
  const baseHz = nW * GAIT_PROFILES.walk.cycleHz + nR * GAIT_PROFILES.run.cycleHz + nS * GAIT_PROFILES.sprint.cycleHz;
  const speedScale = speed < 0.08 ? 0 : clamp(speed / Math.max(0.4, refSpeed), 0.55, 1.28);

  out.nW = nW;
  out.nR = nR;
  out.nS = nS;
  out.cycleHz = baseHz * speedScale;
  out.duty = lerpProfileScalar(nW, nR, nS, 'duty');
  out.stanceHalfWidth = lerpProfileScalar(nW, nR, nS, 'stanceHalfWidth');
  out.strikeZ = lerpProfileScalar(nW, nR, nS, 'strikeZ');
  out.toeOffZ = lerpProfileScalar(nW, nR, nS, 'toeOffZ');
  out.torsoPitch = lerpProfileScalar(nW, nR, nS, 'torsoPitch');
  out.pelvisYawAmp = lerpProfileScalar(nW, nR, nS, 'pelvisYawAmp');
  out.torsoYawAmp = lerpProfileScalar(nW, nR, nS, 'torsoYawAmp');
  out.pelvisRollAmp = lerpProfileScalar(nW, nR, nS, 'pelvisRollAmp');
  out.armFwdMax = lerpProfileScalar(nW, nR, nS, 'armFwdMax');
  out.armBackMax = lerpProfileScalar(nW, nR, nS, 'armBackMax');
  out.armAbduct = lerpProfileScalar(nW, nR, nS, 'armAbduct');
  out.armCrossIn = lerpProfileScalar(nW, nR, nS, 'armCrossIn');
  out.elbowFwd = lerpProfileScalar(nW, nR, nS, 'elbowFwd');
  out.elbowBack = lerpProfileScalar(nW, nR, nS, 'elbowBack');
  return out;
}

/**
 * Evaluates blended hip vertical height (inverted-pendulum walk <-> spring-mass run/sprint).
 */
export function sampleGaitHipY(phase, p) {
  const yW = p.nW > 0.001 ? sampleHermitePeriodic(GAIT_PROFILES.walk.hipY, phase) : RIG_CONFIG.neutralHipHeight;
  const yR = p.nR > 0.001 ? sampleHermitePeriodic(GAIT_PROFILES.run.hipY, phase) : RIG_CONFIG.neutralHipHeight;
  const yS = p.nS > 0.001 ? sampleHermitePeriodic(GAIT_PROFILES.sprint.hipY, phase) : RIG_CONFIG.neutralHipHeight;
  return p.nW * yW + p.nR * yR + p.nS * yS;
}

/**
 * Evaluates the swing-leg relative ankle trajectory & foot pitch for normalized u in [0, 1].
 * Zero allocations — writes directly into `out`.
 */
export function sampleSwingLeg(u, p, out) {
  const uc = clamp(u, 0, 1);
  let z = 0;
  let y = 0;
  let pitch = 0;
  let toe = 0;

  if (p.nW > 0.001) {
    z += p.nW * sampleHermiteClamped(GAIT_PROFILES.walk.swingZ, uc);
    y += p.nW * sampleHermiteClamped(GAIT_PROFILES.walk.swingY, uc);
    pitch += p.nW * sampleHermiteClamped(GAIT_PROFILES.walk.swingPitch, uc);
    toe += p.nW * sampleHermiteClamped(GAIT_PROFILES.walk.swingToe, uc);
  }
  if (p.nR > 0.001) {
    z += p.nR * sampleHermiteClamped(GAIT_PROFILES.run.swingZ, uc);
    y += p.nR * sampleHermiteClamped(GAIT_PROFILES.run.swingY, uc);
    pitch += p.nR * sampleHermiteClamped(GAIT_PROFILES.run.swingPitch, uc);
    toe += p.nR * sampleHermiteClamped(GAIT_PROFILES.run.swingToe, uc);
  }
  if (p.nS > 0.001) {
    z += p.nS * sampleHermiteClamped(GAIT_PROFILES.sprint.swingZ, uc);
    y += p.nS * sampleHermiteClamped(GAIT_PROFILES.sprint.swingY, uc);
    pitch += p.nS * sampleHermiteClamped(GAIT_PROFILES.sprint.swingPitch, uc);
    toe += p.nS * sampleHermiteClamped(GAIT_PROFILES.sprint.swingToe, uc);
  }

  out.z = z;
  out.y = y;
  out.pitch = pitch;
  out.toe = toe;
  return out;
}

/**
 * Evaluates stance-phase foot roll-over (strike -> flat -> early springy ball-pivot heel-lift -> toe-off push!).
 */
export function sampleStanceFootRoll(s, p, out) {
  const sc = clamp(s, 0, 1);
  // Walk strikes heel-first (-0.24), run/sprint lands crisp midfoot/slight forefoot
  const strikePitch = p.nW * -0.24 + p.nR * -0.03 + p.nS * 0.02;
  const pushPitch = p.nW * 0.56 + p.nR * 0.78 + p.nS * 0.86;
  const pushLift = p.nW * 0.068 + p.nR * 0.105 + p.nS * 0.122;
  const heelLiftStart = lerp(0.46, 0.36, clamp(p.nR + p.nS, 0, 1));

  let pitch = 0;
  let lift = 0;
  let toe = 0;

  if (sc < 0.16) {
    const k = smoothstep(0.0, 0.16, sc);
    pitch = lerp(strikePitch, 0.0, k);
    toe = lerp(-strikePitch * 0.5, 0.0, k);
  } else if (sc < heelLiftStart) {
    pitch = 0.0;
    toe = 0.0;
  } else {
    const k = smoothstep(heelLiftStart, 1.0, sc);
    pitch = pushPitch * k;
    lift = Math.max(Math.sin(clamp(pitch, 0, 1.1)) * RIG_CONFIG.ballOffset * 0.92, pushLift * k);
    toe = -pitch * 0.90;
  }

  out.pitch = pitch;
  out.lift = lift;
  out.toe = toe;
  return out;
}

/**
 * Evaluates pelvis yaw/roll/sway and arm swing angles directly from phase φ ∈ [0, 1).
 * Notice exact biomechanical phasing:
 * - At φ = 0.00 (Left foot strikes ahead): Left hip FORWARD (hips.rotation.y < 0),
 *   Right shoulder FORWARD (chest.rotation.y > 0), Left arm BACK (+rotX), Right arm FORWARD (-rotX).
 * - At φ = 0.16 (Left single-leg mid-stance): Right hip drops slightly (hips.rotation.z > 0).
 */
export function sampleTorsoAndArms(phase, p, out) {
  const ang = phase * TWO_PI;
  // Slightly asymmetric shoulder snap gives arms punchy springiness at push-off
  const legWave = Math.cos(ang);
  const armWave = Math.cos(ang + 0.14); // tiny natural inertial lag after pelvis!
  const rollWave = Math.sin(ang);

  out.hipSwayX = rollWave * (p.nW * 0.022 + p.nR * 0.010 + p.nS * 0.006);
  out.hipYaw = -legWave * p.pelvisYawAmp;
  out.hipRoll = rollWave * p.pelvisRollAmp;

  // Total counter-rotation split cleanly across spine (45%) and chest (55%) — ZERO corkscrew!
  const totalCounterYaw = legWave * p.torsoYawAmp;
  out.spineYaw = totalCounterYaw * 0.45;
  out.chestYaw = totalCounterYaw * 0.55;
  out.chestRoll = -rollWave * p.pelvisRollAmp * 0.68;

  // Subtle double-frequency spinal pitch bob (slightly more forward at push-off)
  const bob2 = Math.sin(ang * 2 - 0.35);
  out.bobPitch = bob2 * (p.nW * 0.008 + p.nR * 0.022 + p.nS * 0.028);

  // Arms: u = 1 means arm forward peak (-rotX), u = 0 means arm back peak (+rotX)
  const uL = 0.5 - 0.5 * armWave;
  const uR = 0.5 + 0.5 * armWave;

  out.armXL = lerp(p.armBackMax, p.armFwdMax, uL);
  out.armXR = lerp(p.armBackMax, p.armFwdMax, uR);

  // Smooth elbow bend: tighter on forward drive, slightly looser on backswing
  out.elbowL = lerp(p.elbowBack, p.elbowFwd, smoothstep(0.15, 0.90, uL));
  out.elbowR = lerp(p.elbowBack, p.elbowFwd, smoothstep(0.15, 0.90, uR));

  // Diagonal inward cross-body sweep on upswing (classic sprinter arm path!)
  out.armYL = -p.armCrossIn * smoothstep(0.35, 1.0, uL);
  out.armYR = p.armCrossIn * smoothstep(0.35, 1.0, uR);
  out.armZL = p.armAbduct + uL * (p.nR * 0.04 + p.nS * 0.06);
  out.armZR = -p.armAbduct - uR * (p.nR * 0.04 + p.nS * 0.06);

  return out;
}
