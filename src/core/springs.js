/**
 * Critically-damped spring math, framerate-independent damping,
 * angle utilities, and smooth easing functions.
 *
 * Every transition in the animation system routes through these helpers
 * so motion stays C1/C2 continuous across variable refresh rates.
 */

export const TWO_PI = Math.PI * 2;

export function clamp(value, min, max) {
  return value < min ? min : value > max ? max : value;
}

export function lerp(a, b, t) {
  return a + (b - a) * t;
}

export function inverseLerp(a, b, v) {
  return a === b ? 0 : clamp((v - a) / (b - a), 0, 1);
}

/**
 * Cubic Hermite smoothstep (C1 continuous).
 */
export function smoothstep(edge0, edge1, x) {
  const t = clamp((x - edge0) / (edge1 - edge0), 0, 1);
  return t * t * (3 - 2 * t);
}

/**
 * Quintic smootherstep (C2 continuous: zero 1st and 2nd derivatives at ends).
 * Ideal for foot swing arcs and pose blend ramps.
 */
export function smootherstep(t) {
  const x = clamp(t, 0, 1);
  return x * x * x * (x * (x * 6 - 15) + 10);
}

/**
 * Wraps an angle in radians to (-PI, PI].
 */
export function wrapAngle(angle) {
  let a = (angle + Math.PI) % TWO_PI;
  if (a < 0) a += TWO_PI;
  return a - Math.PI;
}

export function deltaAngle(from, to) {
  return wrapAngle(to - from);
}

/**
 * Framerate-independent exponential damping (always monotonic, no overshoot).
 * `lambda` is the responsiveness rate (higher = snappier).
 */
export function expDamp(current, target, lambda, dt) {
  return lerp(current, target, 1 - Math.exp(-lambda * dt));
}

export function expDampAngle(current, target, lambda, dt) {
  return current + deltaAngle(current, target) * (1 - Math.exp(-lambda * dt));
}

/**
 * Exact analytical critically-damped spring step (no overshoot, smooth velocity).
 * Matches the Game Programming Gems 4 / Unity SmoothDamp formulation.
 */
export function smoothDamp(current, target, state, smoothTime, dt, maxSpeed = Infinity) {
  const safeSmooth = Math.max(0.0001, smoothTime);
  const omega = 2 / safeSmooth;
  const x = omega * dt;
  const exp = 1 / (1 + x + 0.48 * x * x + 0.235 * x * x * x);

  let change = current - target;
  const maxChange = maxSpeed * safeSmooth;
  if (Number.isFinite(maxChange)) {
    change = clamp(change, -maxChange, maxChange);
  }
  const adjustedTarget = current - change;

  const temp = (state.velocity + omega * change) * dt;
  state.velocity = (state.velocity - omega * temp) * exp;
  let output = adjustedTarget + (change + temp) * exp;

  // Prevent overshooting if target crossed during a large step
  if ((target - current > 0) === (output > target)) {
    output = target;
    state.velocity = dt > 0 ? (output - target) / dt : 0;
  }

  return output;
}

/**
 * Critically-damped angular spring (handles -PI/PI wrap seamlessly).
 */
export function smoothDampAngle(current, target, state, smoothTime, dt, maxSpeed = Infinity) {
  const adjustedTarget = current + deltaAngle(current, target);
  return smoothDamp(current, adjustedTarget, state, smoothTime, dt, maxSpeed);
}

/**
 * Lightweight stateful 1D spring helper.
 */
export class SpringScalar {
  constructor(initial = 0) {
    this.value = initial;
    this.velocity = 0;
  }

  step(target, smoothTime, dt, maxSpeed = Infinity) {
    this.value = smoothDamp(this.value, target, this, smoothTime, dt, maxSpeed);
    return this.value;
  }

  reset(value = 0) {
    this.value = value;
    this.velocity = 0;
  }
}

/**
 * Lightweight stateful angular spring helper.
 */
export class SpringAngle {
  constructor(initial = 0) {
    this.value = initial;
    this.velocity = 0;
  }

  step(target, smoothTime, dt, maxSpeed = Infinity) {
    this.value = wrapAngle(
      smoothDampAngle(this.value, target, this, smoothTime, dt, maxSpeed)
    );
    return this.value;
  }

  reset(value = 0) {
    this.value = wrapAngle(value);
    this.velocity = 0;
  }
}

/**
 * Lightweight stateful 3D critically-damped spring helper.
 */
export class SpringVec3 {
  constructor(x = 0, y = 0, z = 0) {
    this.x = new SpringScalar(x);
    this.y = new SpringScalar(y);
    this.z = new SpringScalar(z);
  }

  step(tx, ty, tz, smoothTime, dt, maxSpeed = Infinity) {
    this.x.step(tx, smoothTime, dt, maxSpeed);
    this.y.step(ty, smoothTime, dt, maxSpeed);
    this.z.step(tz, smoothTime, dt, maxSpeed);
  }

  reset(x = 0, y = 0, z = 0) {
    this.x.reset(x);
    this.y.reset(y);
    this.z.reset(z);
  }
}

// ------------------------------------------------------------------
// Exact Critically-Damped Primitives & 2026 Smooth Movement Model
// (Daniel Holden / UE 5.7 Mover — zero-allocation, SI meters, Y-up)
// ------------------------------------------------------------------
export const LN2 = 0.69314718056;

export function fastNegExp(x) {
  return 1.0 / (1.0 + x + 0.48 * x * x + 0.235 * x * x * x);
}

export function halflifeToHalfDamping(halflife, eps = 1e-5) {
  return (2.0 * LN2) / (halflife + eps);
}

export function damperExactScalar(x, goal, halflife, dt, eps = 1e-5) {
  const alpha = 1.0 - fastNegExp((LN2 * dt) / (halflife + eps));
  return x + (goal - x) * alpha;
}

export function simpleSpringDamperExact(state, xGoal, halflife, dt) {
  const y = halflifeToHalfDamping(halflife);
  const j0 = state.x - xGoal;
  const j1 = state.v + j0 * y;
  const eydt = fastNegExp(y * dt);
  state.x = eydt * (j0 + j1 * dt) + xGoal;
  state.v = eydt * (state.v - j1 * y * dt);
}

/**
 * Steps planar movement using Holden's 2026 Smooth Movement Model:
 * - turnStrength pulls intermediate velocity direction toward input WITHOUT bleeding linear speed
 * - directionalAcceleration balances tight lateral cuts vs forward-pushed arcs
 * - Asymmetric half-lives: look-ahead compensated accel vs crisp uncompensated decel
 * - Exact critically-damped tracking + double-spring S-curve facing rotation
 */
export function stepSmoothMovement(s, desVx, desVz, desYaw, dt, p) {
  const desMag = Math.hypot(desVx, desVz);
  let immMag = Math.hypot(s.vxImm, s.vzImm);

  // 1. Speed-preserving heading turn pull on intermediate velocity
  if (p.turnStrength > 1e-8 && desMag > 1e-8 && immMag > 1e-8) {
    const targetDirX = (desVx / desMag) * immMag;
    const targetDirZ = (desVz / desMag) * immMag;
    const turnHl = 1.0 / p.turnStrength;
    s.vxImm = damperExactScalar(s.vxImm, targetDirX, turnHl, dt);
    s.vzImm = damperExactScalar(s.vzImm, targetDirZ, turnHl, dt);
    immMag = Math.hypot(s.vxImm, s.vzImm);
  }

  // 2. Asymmetric lateral & directional acceleration
  const diffX = desVx - s.vxImm;
  const diffZ = desVz - s.vzImm;
  const diffMag = Math.hypot(diffX, diffZ);
  const isAccel = desMag + 1e-4 > immMag;

  const latMag = isAccel ? (1.0 - p.directionalAcceleration) * p.acceleration : p.deceleration;
  const dirMag = isAccel ? p.directionalAcceleration * p.acceleration : 0.0;

  let accX = diffMag < latMag * dt ? diffX / Math.max(dt, 1e-5) : (diffX / (diffMag + 1e-8)) * latMag;
  let accZ = diffMag < latMag * dt ? diffZ / Math.max(dt, 1e-5) : (diffZ / (diffMag + 1e-8)) * latMag;

  if (desMag > 1e-8) {
    accX += (desVx / desMag) * dirMag;
    accZ += (desVz / desMag) * dirMag;
  }

  // 3. Look-ahead lag compensation & magnitude clamping
  const velHl = isAccel ? p.accelHalflife : p.decelHalflife;
  const comp = isAccel ? p.accelCompensation : p.decelCompensation;
  const lag = dt + comp * (velHl / LN2);

  const diffDotDiff = diffX * diffX + diffZ * diffZ;
  let nextVx = (diffX * accX * dt + diffZ * accZ * dt) < diffDotDiff ? s.vxImm + dt * accX : desVx;
  let nextVz = (diffX * accX * dt + diffZ * accZ * dt) < diffDotDiff ? s.vzImm + dt * accZ : desVz;
  let trackVx = (diffX * accX * lag + diffZ * accZ * lag) < diffDotDiff ? s.vxImm + lag * accX : desVx;
  let trackVz = (diffX * accX * lag + diffZ * accZ * lag) < diffDotDiff ? s.vzImm + lag * accZ : desVz;

  const maxMag = Math.max(immMag, desMag);
  const nextMag = Math.hypot(nextVx, nextVz);
  if (nextMag > maxMag && nextMag > 1e-8) {
    const k = maxMag / nextMag;
    nextVx *= k;
    nextVz *= k;
  }
  const trackMag = Math.hypot(trackVx, trackVz);
  if (trackMag > maxMag && trackMag > 1e-8) {
    const k = maxMag / trackMag;
    trackVx *= k;
    trackVz *= k;
  }

  // 4. Exact critically-damped spring tracking on actual velocity
  const y = halflifeToHalfDamping(velHl);
  const eydt = fastNegExp(y * dt);

  const j0x = s.vx - trackVx;
  const j1x = s.ax + j0x * y;
  s.vx = eydt * (j0x + j1x * dt) + trackVx;
  s.ax = eydt * (s.ax - j1x * y * dt);

  const j0z = s.vz - trackVz;
  const j1z = s.az + j0z * y;
  s.vz = eydt * (j0z + j1z * dt) + trackVz;
  s.az = eydt * (s.az - j1z * y * dt);

  s.vxImm = nextVx;
  s.vzImm = nextVz;

  // Clamp tiny asymptotic trailing velocities below 0.01 m/s to exact zero
  if (desMag < 1e-5 && Math.hypot(s.vx, s.vz) < 0.01) {
    s.vx = 0;
    s.vz = 0;
    s.ax = 0;
    s.az = 0;
    s.vxImm = 0;
    s.vzImm = 0;
  }

  // 5. Double-spring S-curve facing rotation (only when steering target is provided)
  if (desYaw !== null && desYaw !== undefined) {
    const yr = halflifeToHalfDamping(p.rotationHalflife);
    const er = fastNegExp(yr * dt);

    const dImm = wrapAngle(s.yawImm - desYaw);
    const j1Imm = s.angVelImm + dImm * yr;
    s.yawImm = wrapAngle(er * (dImm + j1Imm * dt) + desYaw);
    s.angVelImm = er * (s.angVelImm - j1Imm * yr * dt);

    const dAct = wrapAngle(s.yaw - s.yawImm);
    const j1Act = s.angVel + dAct * yr;
    s.yaw = wrapAngle(er * (dAct + j1Act * dt) + s.yawImm);
    s.angVel = er * (s.angVel - j1Act * yr * dt);
  }
}

// Module-level scratch objects for zero-allocation Skew Warping
const _swCurr = { x: 0, y: 0, z: 0 };
const _swNext = { x: 0, y: 0, z: 0 };
const _swEnd = { x: 0, y: 0, z: 0 };

/**
 * Allocation-free Proportional Skew Warping (PDF pp. 20–21):
 * Preserves authored L-curve / arc timing while hitting arbitrary world targets
 * with zero residual error and safe time-fraction fallback on zero-delta axes.
 */
export function computeSkewWarpedRootDelta(
  sampleFn,
  tPrev,
  tCurr,
  tWindowEnd,
  worldCurrX,
  worldCurrY,
  worldCurrZ,
  worldTgtX,
  worldTgtY,
  worldTgtZ,
  outDelta
) {
  const dtStep = Math.max(tCurr - tPrev, 0.0);
  const dtRem = Math.max(tWindowEnd - tPrev, 1e-5);
  const clampedCurr = Math.min(tCurr, tWindowEnd);

  sampleFn(tPrev, _swCurr);
  sampleFn(clampedCurr, _swNext);
  sampleFn(tWindowEnd, _swEnd);

  const adx = _swNext.x - _swCurr.x;
  const ady = _swNext.y - _swCurr.y;
  const adz = _swNext.z - _swCurr.z;

  const arx = _swEnd.x - _swCurr.x;
  const ary = _swEnd.y - _swCurr.y;
  const arz = _swEnd.z - _swCurr.z;

  const wrx = worldTgtX - worldCurrX;
  const wry = worldTgtY - worldCurrY;
  const wrz = worldTgtZ - worldCurrZ;

  const frac = Math.min(1.0, dtStep / dtRem);

  outDelta.x = Math.abs(arx) > 1e-4 ? adx * (wrx / arx) : wrx * frac;
  outDelta.y = Math.abs(ary) > 1e-4 ? ady * (wry / ary) : wry * frac;
  outDelta.z = Math.abs(arz) > 1e-4 ? adz * (wrz / arz) : wrz * frac;
  return outDelta;
}
