import * as THREE from 'three';
import { clamp, lerp, smootherstep, smoothstep } from '../core/springs.js';
import { LOCOMOTION_CONFIG, RIG_CONFIG } from './rigConfig.js';

const _targetWorld = new THREE.Vector3();
const _poleWorld = new THREE.Vector3();
const _jointWorld = new THREE.Vector3();
const _hipWorld = new THREE.Vector3();
const _invRootQuat = new THREE.Quaternion();
const _localNorm = new THREE.Vector3();

function stepJointSpring(state, key, target, stiffness, damping, dt, minVal = -Infinity, maxVal = Infinity, restitution = 0.24) {
  const x = state[key];
  const v = state[`${key}V`];
  const acc = (target - x) * stiffness - v * damping;
  let nv = v + acc * dt;
  let nx = x + nv * dt;
  if (nx < minVal) {
    nx = minVal;
    if (nv < 0) nv *= -restitution;
  } else if (nx > maxVal) {
    nx = maxVal;
    if (nv > 0) nv *= -restitution;
  }
  state[key] = nx;
  state[`${key}V`] = nv;
}

/**
 * Rotation-only wall penetration guard (P0-3 / P0-1 safe):
 * Checks if a distal limb joint (knee/ankle/elbow) penetrated behind the solid wall plane
 * and softly nudges the controlling pitch angle outward so segments NEVER clip concrete.
 */
function clampThighPitchForWall(root, boneName, wallX, wallZ, nx, nz, minClear, s, key, dt) {
  root.bones[boneName].getWorldPosition(_jointWorld);
  const signedDist = (_jointWorld.x - wallX) * nx + (_jointWorld.z - wallZ) * nz;
  if (signedDist < minClear) {
    const pen = minClear - signedDist;
    // Rotate thigh backward away from the front-facing wall (+rotation.x swings leg toward -Z)
    s[key] = clamp(s[key] + Math.min(0.45, pen * 2.8), -2.05, 1.05);
    if (s[`${key}V`] < 0) s[`${key}V`] *= -0.25;
  }
  void dt;
}

function clampArmForWall(rig, boneName, wallX, wallZ, nx, nz, minClear, s, suffix, side) {
  rig.bones[boneName].getWorldPosition(_jointWorld);
  const signedDist = (_jointWorld.x - wallX) * nx + (_jointWorld.z - wallZ) * nz;
  if (signedDist < minClear) {
    const pen = minClear - signedDist;
    _invRootQuat.copy(rig.root.quaternion).invert();
    _localNorm.set(nx, 0, nz).applyQuaternion(_invRootQuat);
    const pitchKey = `arm${suffix}Pitch`;
    const abdKey = `arm${suffix}Abd`;
    if (_localNorm.z < -0.20) {
      s[pitchKey] = clamp(s[pitchKey] + Math.min(0.55, pen * 3.2), -2.55, 1.25);
    } else if (_localNorm.z > 0.20) {
      s[pitchKey] = clamp(s[pitchKey] - Math.min(0.55, pen * 3.2), -2.55, 1.25);
    }
    if (side * _localNorm.x < -0.20) {
      const nudge = Math.min(0.55, pen * 3.0) * (-side);
      s[abdKey] = clamp(s[abdKey] + nudge, side === 1 ? 0.05 : -1.78, side === 1 ? 1.78 : -0.05);
    }
    if (s[`elbow${suffix}`] > -0.55) {
      s[`elbow${suffix}`] = clamp(s[`elbow${suffix}`] - Math.min(0.45, pen * 2.4), -1.85, -0.12);
    }
  }
}

function clampLegUpForFloor(rig, boneName, floorY, minClear, s, thighKey, shinKey) {
  rig.bones[boneName].getWorldPosition(_jointWorld);
  if (_jointWorld.y < floorY + minClear) {
    const pen = floorY + minClear - _jointWorld.y;
    // In prone posture (hipPitch > 0), +thighPitch lifts knee/foot UP toward the sky
    s[thighKey] = clamp(s[thighKey] + Math.min(0.60, pen * 3.4), -2.05, 1.05);
    if (shinKey) {
      s[shinKey] = clamp(s[shinKey] + Math.min(0.35, pen * 1.8), 0.04, 2.25);
    }
    if (s[`${thighKey}V`] < 0) s[`${thighKey}V`] = 0;
  }
}

/**
 * Next-gen Euphoria-inspired Active Ragdoll solver (zero-allocation, strict FK rotations only):
 * - 2-substep semi-implicit Euler integration for rock-solid wall bounces & ground collapses
 * - Deterministic impact-torque physics derived from collision normal, approach & fall speed
 * - Air-drag limb trailing during wall-slide falls (arms whip upward, knees trail loosely)
 * - Asymmetric staggered hand latch during edge catches (lead palm grabs first, trail lags ~60ms!)
 * - Real concrete floor collapse (hipY drops to ~0.20m prone/side-sprawl with bounce + friction)
 *   followed by a 3-beat IK-planted push-up & knee-tuck Get-Up straight into running!
 * - World wall-plane & floor-plane contact clamping (zero bone translation edits -> 0.0000mm FK err!)
 */
export class ActiveRagdoll {
  constructor() {
    this.state = {};
    this.reset();
  }

  reset() {
    const keys = [
      'hipY', 'hipZ', 'hipPitch', 'hipRoll', 'hipYaw',
      'spinePitch', 'spineRoll', 'spineYaw',
      'chestPitch', 'chestRoll', 'chestYaw',
      'neckPitch', 'neckYaw',
      'armLPitch', 'armLAbd', 'elbowL',
      'armRPitch', 'armRAbd', 'elbowR',
      'thighLPitch', 'thighLAbd', 'shinL',
      'thighRPitch', 'thighRAbd', 'shinR',
      'footL', 'footR',
    ];
    for (let i = 0; i < keys.length; i++) {
      const k = keys[i];
      this.state[k] = k === 'hipY' ? RIG_CONFIG.neutralHipHeight : 0;
      this.state[`${k}V`] = 0;
    }
    this.state.elbowL = -0.35;
    this.state.elbowR = -0.42;
    this.energy = 0;
    this.mode = 'wall'; // 'wall' | 'edge' | 'ground'
    this.leadSide = 1;  // +1 left, -1 right (deterministic from impact angle!)
    this.getupProgress = 0;
    this.impactStrength = 0.7;
    this.pendingFloorBounce = false;
  }

  /**
   * Injects deterministic physics impulses from wall slam, ledge catch, or floor sprawl.
   * localNx/localNz: wall outward normal in character-local space (+Z forward, +X left).
   */
  triggerImpact({ kind = 'wall', strength = 0.7, localNx = 0, localNz = -1, fallSpeed = 0, forwardSpeed = 0, leadSide = 1 }) {
    const s = this.state;
    const mag = clamp(strength, 0.25, 1.35);
    const fallF = clamp(fallSpeed / 8.0, 0, 1.3);
    const spdF = clamp(forwardSpeed / 7.0, 0, 1.3);
    this.mode = kind;
    this.impactStrength = mag;
    this.getupProgress = 0;
    // Deterministic side from lateral normal (never random flip against impact!)
    this.leadSide = Math.abs(localNx) > 0.12 ? (localNx >= 0 ? -1 : 1) : (leadSide || 1);
    const sd = this.leadSide;

    if (kind === 'edge') {
      // Mid-air chest/forearm ledge collision:
      // Upper torso slams hard against coping -> pelvis whips forward under momentum,
      // head dips slightly then lifts, trailing leg kicks slightly later than lead leg!
      s.hipYV -= 2.8 * mag + fallF * 1.6;
      s.hipZV += 0.9 * mag + spdF * 0.6;
      s.hipPitchV += -3.2 * mag - spdF * 1.6;
      s.hipRollV += sd * 1.8 * mag;
      s.hipYawV += -sd * 1.5 * mag;
      s.spinePitchV += -4.6 * mag - spdF * 1.5;
      s.chestPitchV += -5.4 * mag;
      s.spineRollV += sd * 2.1 * mag;
      s.neckPitchV += 3.8 * mag; // realistic downward chin-lag on chest slap before looking up
      s.neckYawV += -sd * 1.6 * mag;
      // Legs pendulum loosely under edge momentum (asymmetric swing)
      s.thighLPitchV += -(sd === 1 ? 3.8 : 2.6) * mag - spdF * 1.2;
      s.thighRPitchV += -(sd === -1 ? 3.8 : 2.6) * mag - spdF * 1.2;
      s.shinLV += 4.6 * mag;
      s.shinRV += 3.5 * mag;
      s.thighLAbdV += 1.5 * mag;
      s.thighRAbdV -= 1.5 * mag;
      // Arms snap up toward lip asymmetrically
      s.armLPitchV += -(sd === 1 ? 4.4 : 3.2) * mag;
      s.armRPitchV += -(sd === -1 ? 4.4 : 3.2) * mag;
    } else if (kind === 'wall') {
      // Full-body mid-air wall collision:
      // Facing wall (localNz < 0) whips chest/head backward from wall face while limbs rebound wide
      const faceHit = localNz <= 0 ? 1 : -1;
      const latSign = Math.abs(localNx) > 0.08 ? Math.sign(localNx) : sd;
      s.hipYV -= 1.8 * mag + fallF * 1.1;
      s.hipZV -= faceHit * (0.45 * mag);
      s.hipPitchV += -faceHit * (4.4 * mag + spdF * 1.4);
      s.hipRollV += latSign * 4.2 * mag;
      s.hipYawV += latSign * 2.6 * mag;
      s.spinePitchV += -faceHit * (6.2 * mag + spdF * 1.2);
      s.chestPitchV += -faceHit * 7.0 * mag;
      s.spineRollV += latSign * 4.8 * mag;
      s.chestRollV += latSign * 3.8 * mag;
      s.neckPitchV += faceHit * 4.4 * mag; // head lags into wall whip without exceeding clamps!
      s.neckYawV += latSign * 2.8 * mag;
      // Arms rebound wide & upward — never bunched against chest
      s.armLPitchV += -6.6 * mag - fallF * 1.2;
      s.armRPitchV += -5.2 * mag - fallF * 1.0;
      s.armLAbdV += 5.8 * mag;
      s.armRAbdV -= 5.2 * mag;
      s.elbowLV += -3.6 * mag;
      s.elbowRV += -2.8 * mag;
      // Knees bend & splay slightly on rebound
      s.thighLPitchV += -2.2 * mag;
      s.thighRPitchV += -1.5 * mag;
      s.shinLV += 5.4 * mag;
      s.shinRV += 4.0 * mag;
      s.thighLAbdV += 2.4 * mag;
      s.thighRAbdV -= 2.0 * mag;
    } else {
      // Real concrete floor sprawl/collapse: hips slam low, chest flattens prone/sideways, bounce!
      this.pendingFloorBounce = true;
      s.hipYV -= 5.8 * mag + fallF * 2.8;
      s.hipPitchV += 6.2 * mag + fallF * 1.6;
      s.hipRollV += sd * 3.2 * mag;
      s.hipYawV += sd * 1.8 * mag;
      s.spinePitchV += 7.4 * mag;
      s.chestPitchV += 5.6 * mag;
      s.neckPitchV += -3.4 * mag;
      s.armLPitchV += -5.2 * mag;
      s.armRPitchV += -4.2 * mag;
      s.armLAbdV += 5.4 * mag;
      s.armRAbdV -= 5.0 * mag;
      s.thighLPitchV += 2.2 * mag;
      s.thighRPitchV += 1.6 * mag;
      s.shinLV += 3.8 * mag;
      s.shinRV += 3.0 * mag;
    }
    this.energy = 1.0;
  }

  /**
   * 2-substep semi-implicit Euler active-ragdoll solver.
   * phase: 'impact' | 'fall' | 'settle' | 'getup'
   * getupT: normalized [0..1] progress through the 3-beat floor collapse -> brace -> sprint-rise!
   */
  step(dt, phase, fallVy = 0, wallGripFactor = 0, getupT = 0) {
    this.getupProgress = clamp(getupT, 0, 1);
    const subDt = dt * 0.5;
    this._substep(subDt, phase, fallVy, wallGripFactor);
    this._substep(subDt, phase, fallVy, wallGripFactor);
  }

  _substep(dt, phase, fallVy, wallGripFactor) {
    const s = this.state;
    const isImpact = phase === 'impact';
    const isFalling = phase === 'fall';
    const isGround = phase === 'getup' || this.mode === 'ground';
    const isEdge = this.mode === 'edge';
    const settling = phase === 'settle';
    const gT = this.getupProgress;
    const sd = this.leadSide;

    // Authentic Euphoria muscle tone: limp during impact/fall -> reflex activation during catch/getup
    const tone = isImpact ? 0.14 : isFalling ? 0.12 : settling ? lerp(0.45, 1.25, wallGripFactor) : lerp(0.18, 1.35, smoothstep(0.22, 0.85, gT));
    const dampMul = isImpact ? 0.58 : isFalling ? 0.65 : settling ? 1.08 : lerp(0.75, 1.15, smoothstep(0.22, 0.85, gT));

    const fallDrag = clamp(-fallVy / 7.5, 0, 1);

    let hipTargetY;
    let hipTargetZ = 0;
    let hipTargetPitch;
    let hipTargetRoll = 0;
    let spineTargetPitch;
    let chestTargetPitch;
    let armTargetLPitch;
    let armTargetRPitch;
    let armTargetLAbd;
    let armTargetRAbd;
    let elbowTargetL;
    let elbowTargetR;
    let thighTargetL;
    let thighTargetR;
    let shinTargetL;
    let shinTargetR;

    if (isGround) {
      // 3-beat floor collapse -> asymmetric hand-plant brace -> crouched sprint drive!
      if (gT < 0.28) {
        // Beat 1: Flat prone/side sprawl ON concrete (hipPitch + thigh ≈ 1.50..1.58 lies flat backward with toes slightly lifted!)
        hipTargetY = 0.22;
        hipTargetPitch = 0.78;   // ~45° torso lean
        hipTargetRoll = sd * 0.26; // roll slightly onto stronger hip
        spineTargetPitch = 0.34;
        chestTargetPitch = 0.16;
        armTargetLPitch = -0.82;
        armTargetRPitch = -0.64;
        armTargetLAbd = 0.92;
        armTargetRAbd = -0.86;
        elbowTargetL = -0.62;
        elbowTargetR = -0.48;
        thighTargetL = 0.74;
        thighTargetR = 0.82;
        shinTargetL = 0.34;
        shinTargetR = 0.26;
      } else if (gT < 0.64) {
        // Beat 2: Brace & roll up (support hand plants on floor, lead knee hikes cleanly under chest, trail leg stays extended behind!)
        const k = smootherstep((gT - 0.28) / 0.36);
        hipTargetY = lerp(0.22, 0.56, k);
        hipTargetPitch = lerp(0.78, 0.52, k);
        hipTargetRoll = sd * lerp(0.26, -0.06, k);
        spineTargetPitch = lerp(0.34, 0.34, k);
        chestTargetPitch = lerp(0.16, 0.18, k);
        armTargetLPitch = lerp(-0.82, sd === 1 ? -0.95 : -0.52, k);
        armTargetRPitch = lerp(-0.64, sd === -1 ? -0.95 : -0.52, k);
        armTargetLAbd = lerp(0.92, 0.34, k);
        armTargetRAbd = lerp(-0.86, -0.34, k);
        elbowTargetL = lerp(-0.62, -0.92, k);
        elbowTargetR = lerp(-0.48, -0.92, k);
        thighTargetL = lerp(0.74, sd === 1 ? -1.42 : 0.42, k);
        thighTargetR = lerp(0.82, sd === -1 ? -1.42 : 0.42, k);
        shinTargetL = lerp(0.34, sd === 1 ? 1.05 : 0.52, k);
        shinTargetR = lerp(0.26, sd === -1 ? 1.05 : 0.52, k);
      } else {
        // Beat 3: Athletic push-off rise directly into crouched sprint drive (hipY = 0.86m!)
        const k = smootherstep((gT - 0.64) / 0.36);
        hipTargetY = lerp(0.56, 0.86, k);
        hipTargetPitch = lerp(0.52, 0.22, k);
        hipTargetRoll = lerp(-sd * 0.06, 0, k);
        spineTargetPitch = lerp(0.34, 0.20, k);
        chestTargetPitch = lerp(0.18, 0.12, k);
        armTargetLPitch = lerp(sd === 1 ? -0.95 : -0.52, -0.32, k);
        armTargetRPitch = lerp(sd === -1 ? -0.95 : -0.52, -0.22, k);
        armTargetLAbd = lerp(0.34, 0.14, k);
        armTargetRAbd = lerp(-0.34, -0.14, k);
        elbowTargetL = lerp(-0.92, -1.25, k);
        elbowTargetR = lerp(-0.92, -1.25, k);
        thighTargetL = lerp(sd === 1 ? -1.42 : 0.42, -0.34, k);
        thighTargetR = lerp(sd === -1 ? -1.42 : 0.42, -0.18, k);
        shinTargetL = lerp(sd === 1 ? 1.05 : 0.52, 0.48, k);
        shinTargetR = lerp(sd === -1 ? 1.05 : 0.52, 0.36, k);
      }
    } else if (isEdge) {
      // Mid-air ledge catch -> dampened gravity pendulum hang -> asymmetric reflex grab!
      hipTargetY = settling ? lerp(0.84, 0.90, wallGripFactor) : 0.82;
      hipTargetZ = settling ? -0.04 : -0.08;
      hipTargetPitch = settling ? lerp(-0.14, 0.08, wallGripFactor) : -0.18;
      spineTargetPitch = settling ? lerp(-0.08, 0.18, wallGripFactor) : -0.12;
      chestTargetPitch = settling ? lerp(-0.04, 0.16, wallGripFactor) : -0.08;
      armTargetLPitch = -1.78;
      armTargetRPitch = -1.72;
      armTargetLAbd = 0.24;
      armTargetRAbd = -0.24;
      elbowTargetL = -0.52;
      elbowTargetR = -0.66;
      // Legs dangle slightly behind vertical (positive thighX keeps knees OUTSIDE concrete!)
      thighTargetL = 0.08 + (sd === 1 ? -0.14 : 0.04);
      thighTargetR = 0.12 + (sd === -1 ? -0.14 : 0.04);
      shinTargetL = 0.42 + (settling ? 0.22 : 0.10);
      shinTargetR = 0.34 + (settling ? 0.18 : 0.08);
    } else {
      // Wall slam + falling air-drag limb trailing!
      hipTargetY = lerp(0.86, 0.78, fallDrag);
      hipTargetZ = -0.06;
      hipTargetPitch = lerp(-0.22, 0.08, fallDrag);
      spineTargetPitch = lerp(-0.20, 0.22, fallDrag);
      chestTargetPitch = lerp(-0.14, 0.18, fallDrag);
      // Arms trail loosely UP overhead during fast fall (air drag!)
      armTargetLPitch = lerp(-1.35, -2.35, fallDrag);
      armTargetRPitch = lerp(-1.18, -2.18, fallDrag);
      armTargetLAbd = lerp(0.76, 1.12, fallDrag);
      armTargetRAbd = lerp(-0.72, -1.06, fallDrag);
      elbowTargetL = lerp(-0.78, -0.35, fallDrag);
      elbowTargetR = lerp(-0.62, -0.45, fallDrag);
      // Legs dangle slightly backward with flexed knees — NEVER stabbing forward into wall!
      thighTargetL = 0.06 - fallDrag * 0.16;
      thighTargetR = 0.14 - fallDrag * 0.10;
      shinTargetL = 0.62 + fallDrag * 0.28;
      shinTargetR = 0.46 + fallDrag * 0.22;
    }

    // Gravity torque dragging lower limbs downward while falling
    const gravTorque = isFalling ? 3.8 : isImpact ? 2.6 : 0.2;
    s.hipPitchV += gravTorque * 0.16 * dt;
    s.thighLPitchV += gravTorque * 0.12 * dt;
    s.thighRPitchV += gravTorque * 0.10 * dt;

    // Concrete floor impact bounce on first contact frame
    if (isGround && this.pendingFloorBounce && s.hipY < 0.24 && s.hipYV < -0.5) {
      s.hipYV *= -0.22;
      this.pendingFloorBounce = false;
    }

    // Step articulated spring-damper hierarchy
    stepJointSpring(s, 'hipY', hipTargetY, (isGround ? 52 : 36) * Math.max(0.5, tone), 7.6 * dampMul, dt, 0.16, 0.99, 0.22);
    stepJointSpring(s, 'hipZ', hipTargetZ, 26 * Math.max(0.4, tone), 6.2 * dampMul, dt, -0.24, 0.24);
    stepJointSpring(s, 'hipPitch', hipTargetPitch, 32 * Math.max(0.35, tone), 5.6 * dampMul, dt, -0.78, 1.32);
    stepJointSpring(s, 'hipRoll', hipTargetRoll, 26 * Math.max(0.3, tone), 5.4 * dampMul, dt, -0.72, 0.72);
    stepJointSpring(s, 'hipYaw', 0, 22 * Math.max(0.3, tone), 5.0 * dampMul, dt, -0.78, 0.78);

    stepJointSpring(s, 'spinePitch', spineTargetPitch, 28 * Math.max(0.3, tone), 5.0 * dampMul, dt, -0.68, 0.88);
    stepJointSpring(s, 'spineRoll', 0, 24 * Math.max(0.28, tone), 4.8 * dampMul, dt, -0.55, 0.55);
    stepJointSpring(s, 'spineYaw', 0, 20 * Math.max(0.28, tone), 4.8 * dampMul, dt, -0.62, 0.62);

    stepJointSpring(s, 'chestPitch', chestTargetPitch, 26 * Math.max(0.28, tone), 4.8 * dampMul, dt, -0.62, 0.78);
    stepJointSpring(s, 'chestRoll', 0, 22 * Math.max(0.28, tone), 4.8 * dampMul, dt, -0.48, 0.48);
    stepJointSpring(s, 'chestYaw', 0, 20 * Math.max(0.28, tone), 4.8 * dampMul, dt, -0.55, 0.55);

    // Strictly clamped anatomical head/neck limits (P0-2!)
    const neckTargetPitch = isEdge ? -0.34 : isGround ? lerp(-0.12, -0.34, gT) : -0.08;
    stepJointSpring(s, 'neckPitch', neckTargetPitch, 26 * Math.max(0.35, tone), 5.6 * dampMul, dt, LOCOMOTION_CONFIG.neckPitchUpMax, LOCOMOTION_CONFIG.neckPitchDownMax);
    stepJointSpring(s, 'neckYaw', 0, 20 * Math.max(0.35, tone), 5.4 * dampMul, dt, -LOCOMOTION_CONFIG.neckYawMax, LOCOMOTION_CONFIG.neckYawMax);

    // Arms stay wide and loose when limp — never crowding chest/neck
    const armTone = isEdge ? lerp(0.55, 1.45, wallGripFactor) : Math.max(0.28, tone * 0.78);
    const minAbdL = isEdge ? 0.14 : isGround && gT > 0.65 ? 0.08 : 0.48;
    const maxAbdR = isEdge ? -0.14 : isGround && gT > 0.65 ? -0.08 : -0.48;
    stepJointSpring(s, 'armLPitch', armTargetLPitch, 24 * armTone, 4.6 * dampMul, dt, -2.55, 1.25);
    stepJointSpring(s, 'armRPitch', armTargetRPitch, 22 * armTone, 4.4 * dampMul, dt, -2.55, 1.25);
    stepJointSpring(s, 'armLAbd', armTargetLAbd, 24 * armTone, 4.8 * dampMul, dt, minAbdL, 1.78);
    stepJointSpring(s, 'armRAbd', armTargetRAbd, 24 * armTone, 4.8 * dampMul, dt, -1.78, maxAbdR);
    stepJointSpring(s, 'elbowL', elbowTargetL, 26 * Math.max(0.35, tone), 5.2 * dampMul, dt, -1.85, -0.12);
    stepJointSpring(s, 'elbowR', elbowTargetR, 26 * Math.max(0.35, tone), 5.2 * dampMul, dt, -1.85, -0.12);

    // Legs (looser damping so calves kick & follow naturally!)
    const legTone = Math.max(0.26, tone);
    stepJointSpring(s, 'thighLPitch', thighTargetL, 22 * legTone, 4.4 * dampMul, dt, -2.05, 1.05);
    stepJointSpring(s, 'thighRPitch', thighTargetR, 20 * legTone, 4.2 * dampMul, dt, -2.05, 1.05);
    stepJointSpring(s, 'thighLAbd', isEdge ? 0.22 : 0.18, 22 * legTone, 4.6 * dampMul, dt, -0.22, 0.95);
    stepJointSpring(s, 'thighRAbd', isEdge ? -0.20 : -0.16, 22 * legTone, 4.6 * dampMul, dt, -0.95, 0.22);
    stepJointSpring(s, 'shinL', shinTargetL, 22 * legTone, 4.4 * dampMul, dt, 0.04, 2.25);
    stepJointSpring(s, 'shinR', shinTargetR, 20 * legTone, 4.2 * dampMul, dt, 0.04, 2.25);
    stepJointSpring(s, 'footL', isGround ? 0.18 : 0.34, 22 * legTone, 5.0 * dampMul, dt, -0.65, 0.92);
    stepJointSpring(s, 'footR', isGround ? 0.22 : 0.38, 22 * legTone, 5.0 * dampMul, dt, -0.65, 0.92);

    const vSum =
      Math.abs(s.hipPitchV) + Math.abs(s.spinePitchV) + Math.abs(s.chestPitchV) +
      Math.abs(s.thighLPitchV) + Math.abs(s.thighRPitchV) +
      Math.abs(s.armLPitchV) + Math.abs(s.armRPitchV);
    this.energy = clamp(vSum / 16.0, 0, 1);
  }

  /**
   * Writes pure FK joint rotations (0.0000mm joint error!) + world wall/floor contact enforcement
   * + asymmetric staggered Edge-Catch Hand IK / Get-Up Floor-Hand IK.
   */
  applyToRig(rig, solveArmIK, edgeInfo = null, wallContact = null, floorY = 0, level = null, solveLegIK = null) {
    const s = this.state;
    const b = rig.bones;
    const sd = this.leadSide;

    b.hips.position.set(0, s.hipY, s.hipZ);
    b.hips.rotation.order = 'YXZ';
    b.hips.rotation.set(s.hipPitch, s.hipYaw, s.hipRoll);

    b.spine.rotation.order = 'YXZ';
    b.spine.rotation.set(s.spinePitch, s.spineYaw, s.spineRoll);

    b.chest.rotation.order = 'YXZ';
    b.chest.rotation.set(s.chestPitch, s.chestYaw, s.chestRoll);

    b.neck.rotation.order = 'YXZ';
    b.neck.rotation.set(s.neckPitch * 0.52, s.neckYaw * 0.48, 0);
    b.head.rotation.order = 'YXZ';
    b.head.rotation.set(s.neckPitch * 0.48, s.neckYaw * 0.52, 0);

    b.upperArmL.rotation.order = 'ZYX';
    b.upperArmR.rotation.order = 'ZYX';
    b.upperArmL.rotation.set(s.armLPitch, 0, s.armLAbd);
    b.upperArmR.rotation.set(s.armRPitch, 0, s.armRAbd);
    b.forearmL.rotation.set(s.elbowL, 0, 0);
    b.forearmR.rotation.set(s.elbowR, 0, 0);
    b.handL.rotation.set(-0.18, 0, 0);
    b.handR.rotation.set(-0.18, 0, 0);

    b.thighL.rotation.order = 'ZYX';
    b.thighR.rotation.order = 'ZYX';
    b.thighL.rotation.set(s.thighLPitch, 0, s.thighLAbd);
    b.thighR.rotation.set(s.thighRPitch, 0, s.thighRAbd);
    b.shinL.rotation.set(s.shinL, 0, 0);
    b.shinR.rotation.set(s.shinR, 0, 0);
    b.footL.rotation.set(s.footL, 0, 0);
    b.footR.rotation.set(s.footR, 0, 0);
    b.toeL.rotation.set(-0.18, 0, 0);
    b.toeR.rotation.set(-0.18, 0, 0);

    rig.root.updateMatrixWorld(true);

    // Rotation-only wall penetration guard: keeps knees, shins, AND arms strictly OUTSIDE solid concrete!
    if (wallContact) {
      clampThighPitchForWall(rig, 'shinL', wallContact.wallX, wallContact.wallZ, wallContact.nx, wallContact.nz, 0.085, s, 'thighLPitch', 0.016);
      clampThighPitchForWall(rig, 'shinR', wallContact.wallX, wallContact.wallZ, wallContact.nx, wallContact.nz, 0.085, s, 'thighRPitch', 0.016);
      clampThighPitchForWall(rig, 'footL', wallContact.wallX, wallContact.wallZ, wallContact.nx, wallContact.nz, 0.075, s, 'thighLPitch', 0.016);
      clampThighPitchForWall(rig, 'footR', wallContact.wallX, wallContact.wallZ, wallContact.nx, wallContact.nz, 0.075, s, 'thighRPitch', 0.016);
      b.thighL.rotation.set(s.thighLPitch, 0, s.thighLAbd);
      b.thighR.rotation.set(s.thighRPitch, 0, s.thighRAbd);

      if (!edgeInfo) {
        clampArmForWall(rig, 'forearmL', wallContact.wallX, wallContact.wallZ, wallContact.nx, wallContact.nz, 0.075, s, 'L', 1);
        clampArmForWall(rig, 'handL', wallContact.wallX, wallContact.wallZ, wallContact.nx, wallContact.nz, 0.065, s, 'L', 1);
        clampArmForWall(rig, 'forearmR', wallContact.wallX, wallContact.wallZ, wallContact.nx, wallContact.nz, 0.075, s, 'R', -1);
        clampArmForWall(rig, 'handR', wallContact.wallX, wallContact.wallZ, wallContact.nx, wallContact.nz, 0.065, s, 'R', -1);
        b.upperArmL.rotation.set(s.armLPitch, 0, s.armLAbd);
        b.upperArmR.rotation.set(s.armRPitch, 0, s.armRAbd);
        b.forearmL.rotation.set(s.elbowL, 0, 0);
        b.forearmR.rotation.set(s.elbowR, 0, 0);
      }
      rig.root.updateMatrixWorld(true);
    }

    // Floor contact guard: keep hips, chest, head, shins, feet & toes strictly above concrete!
    if (this.mode === 'ground') {
      // During Beat 1 sprawl, first pitch knees/feet upward off concrete rotation-only so hips stay low
      if (this.getupProgress < 0.34) {
        clampLegUpForFloor(rig, 'shinL', floorY, 0.070, s, 'thighLPitch', null);
        clampLegUpForFloor(rig, 'footL', floorY, 0.085, s, 'thighLPitch', 'shinL');
        clampLegUpForFloor(rig, 'shinR', floorY, 0.070, s, 'thighRPitch', null);
        clampLegUpForFloor(rig, 'footR', floorY, 0.085, s, 'thighRPitch', 'shinR');
        b.thighL.rotation.set(s.thighLPitch, 0, s.thighLAbd);
        b.thighR.rotation.set(s.thighRPitch, 0, s.thighRAbd);
        b.shinL.rotation.set(s.shinL, 0, 0);
        b.shinR.rotation.set(s.shinR, 0, 0);
        rig.root.updateMatrixWorld(true);
      }

      // Hard mathematical backstop: zero bone ever sinks below floorY across all 3 beats!
      b.hips.getWorldPosition(_hipWorld);
      let liftY = Math.max(0, (floorY + 0.16) - _hipWorld.y);
      b.chest.getWorldPosition(_jointWorld);
      liftY = Math.max(liftY, (floorY + 0.15) - _jointWorld.y);
      b.head.getWorldPosition(_jointWorld);
      liftY = Math.max(liftY, (floorY + 0.14) - _jointWorld.y);
      b.shinL.getWorldPosition(_jointWorld);
      liftY = Math.max(liftY, (floorY + 0.065) - _jointWorld.y);
      b.shinR.getWorldPosition(_jointWorld);
      liftY = Math.max(liftY, (floorY + 0.065) - _jointWorld.y);
      b.footL.getWorldPosition(_jointWorld);
      liftY = Math.max(liftY, (floorY + 0.082) - _jointWorld.y);
      b.footR.getWorldPosition(_jointWorld);
      liftY = Math.max(liftY, (floorY + 0.082) - _jointWorld.y);
      b.toeL.getWorldPosition(_jointWorld);
      liftY = Math.max(liftY, (floorY + 0.030) - _jointWorld.y);
      b.toeR.getWorldPosition(_jointWorld);
      liftY = Math.max(liftY, (floorY + 0.030) - _jointWorld.y);
      if (liftY > 0.001) {
        s.hipY += liftY;
        b.hips.position.y = s.hipY;
        rig.root.updateMatrixWorld(true);
      }
      // During beat 2 (getup brace), plant support hand squarely onto concrete via IK (outside any wall!)
      if (solveArmIK && this.getupProgress >= 0.24 && this.getupProgress <= 0.80) {
        const braceBlend = Math.sin(clamp((this.getupProgress - 0.24) / 0.56, 0, 1) * Math.PI);
        if (braceBlend > 0.18) {
          const sfx = sd === 1 ? 'L' : 'R';
          _poleWorld.set(0, 0.4, -1).applyQuaternion(rig.root.quaternion).normalize();
          _targetWorld.set(sd * 0.26, 0.045 + (1 - braceBlend) * 0.16, 0.30);
          rig.root.localToWorld(_targetWorld);
          _targetWorld.y = Math.max(floorY + 0.045, _targetWorld.y);
          if (wallContact) {
            const wd = (_targetWorld.x - wallContact.wallX) * wallContact.nx + (_targetWorld.z - wallContact.wallZ) * wallContact.nz;
            if (wd < 0.085) {
              const push = 0.085 - wd;
              _targetWorld.x += wallContact.nx * push;
              _targetWorld.z += wallContact.nz * push;
            }
          }
          solveArmIK(sfx, _targetWorld, _poleWorld);
          b[`hand${sfx}`].rotation.set(-0.95 * braceBlend, 0, 0);
        }
      }
    }

    // Asymmetric staggered Reflex Edge Grab: lead palm latches FIRST, trailing hand slaps ~60ms later!
    if (edgeInfo && edgeInfo.grip > 0.10 && solveArmIK) {
      const leftX = -edgeInfo.nz;
      const leftZ = edgeInfo.nx;
      _poleWorld.set(edgeInfo.nx * 0.78, -0.25, edgeInfo.nz * 0.78).normalize();
      for (const [suffix, side] of [['L', 1], ['R', -1]]) {
        const isLead = side === sd;
        const localGrip = clamp(isLead ? edgeInfo.grip * 1.15 : (edgeInfo.grip - 0.20) / 0.80, 0, 1);
        if (localGrip <= 0.06) continue;
        const hx = edgeInfo.ledgeX + leftX * (side * 0.25);
        const hz = edgeInfo.ledgeZ + leftZ * (side * 0.25);
        const surf = level ? level.sampleLedgeSurface(hx, hz, edgeInfo.topY) : { y: edgeInfo.topY };
        const hy = surf.y + 0.045 + (1 - localGrip) * 0.16;
        solveArmIK(suffix, _targetWorld.set(hx, hy, hz), _poleWorld);
        b[`hand${suffix}`].rotation.set(-0.38 * localGrip, 0, 0);
      }
    }

    // Suppress unused parameter lint cleanly if solveLegIK not needed
    void solveLegIK;
  }
}
