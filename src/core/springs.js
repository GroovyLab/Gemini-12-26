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
