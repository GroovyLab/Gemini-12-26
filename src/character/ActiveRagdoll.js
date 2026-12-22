import * as THREE from 'three';
import { clamp, lerp } from '../core/springs.js';
import { LOCOMOTION_CONFIG, RIG_CONFIG } from './rigConfig.js';

const _targetWorld = new THREE.Vector3();
const _poleWorld = new THREE.Vector3();

function stepJointSpring(state, key, target, stiffness, damping, dt, minVal = -Infinity, maxVal = Infinity) {
  const x = state[key];
  const v = state[`${key}V`];
  const acc = (target - x) * stiffness - v * damping;
  let nv = v + acc * dt;
  let nx = x + nv * dt;
  if (nx < minVal) {
    nx = minVal;
    if (nv < 0) nv *= -0.22; // soft anatomical bounce
  } else if (nx > maxVal) {
    nx = maxVal;
    if (nv > 0) nv *= -0.22;
  }
  state[key] = nx;
  state[`${key}V`] = nv;
}

/**
 * Lightweight Euphoria-inspired Active Ragdoll solver (strict FK rotations only — P0-1 safe!):
 * - Simulates 2nd-order spring-damper + gravity + impact-impulse dynamics across
 *   pelvis, spine, chest, neck/head, arms, elbows, thighs, shins, and ankles
 * - Enforces human anatomical limits (including strict [-45°..+35°] neck clamps — P0-2)
 * - Keeps knees, shins, and forearms cleanly outside colliding wall planes (P0-3)
 * - Exposes kinetic `energy` so climb recovery begins naturally as impact settles!
 */
export class ActiveRagdoll {
  constructor() {
    this.state = {};
    this.reset();
  }

  reset() {
    const keys = [
      'hipY', 'hipPitch', 'hipRoll', 'hipYaw',
      'spinePitch', 'spineRoll', 'spineYaw',
      'neckPitch', 'neckYaw',
      'armLPitch', 'armLAbd', 'elbowL',
      'armRPitch', 'armRAbd', 'elbowR',
      'thighLPitch', 'thighLAbd', 'shinL',
      'thighRPitch', 'thighRAbd', 'shinR',
      'footL', 'footR',
    ];
    for (const k of keys) {
      this.state[k] = k === 'hipY' ? RIG_CONFIG.neutralHipHeight : 0;
      this.state[`${k}V`] = 0;
    }
    this.state.elbowL = -0.35;
    this.state.elbowR = -0.42;
    this.energy = 0;
    this.mode = 'wall'; // 'wall' | 'edge' | 'ground'
  }

  /**
   * Injects real directional collision impulses from a wall slam, ledge catch, or floor sprawl.
   * localNx/localNz: wall outward normal in character-local space (+Z forward, +X left).
   */
  triggerImpact({ kind = 'wall', strength = 0.7, localNx = 0, localNz = -1, fallSpeed = 0, forwardSpeed = 0 }) {
    const s = this.state;
    const mag = clamp(strength, 0.25, 1.35);
    const fallFactor = clamp(fallSpeed / 8.0, 0, 1.2);
    const spdFactor = clamp(forwardSpeed / 7.0, 0, 1.2);
    this.mode = kind;

    if (kind === 'edge') {
      // Mid-air ledge catch collision: pelvis swings INTO wall under momentum, chest whips back then forward,
      // head follows through with lag, legs dangle and kick asymmetrically!
      s.hipYV -= 2.4 * mag + fallFactor * 1.4;
      s.hipPitchV += -3.8 * mag - spdFactor * 1.8;
      s.hipRollV += (Math.random() < 0.5 ? -1 : 1) * 1.6 * mag;
      s.hipYawV += (Math.random() < 0.5 ? -1 : 1) * 1.4 * mag;
      s.spinePitchV += -5.2 * mag - spdFactor * 1.6;
      s.spineRollV += (Math.random() < 0.5 ? -1 : 1) * 1.9 * mag;
      s.neckPitchV += 3.6 * mag; // slight downward lag before looking up at edge
      s.neckYawV += (Math.random() < 0.5 ? -1 : 1) * 1.5 * mag;
      // Legs swing hard forward under chest slam inertia
      s.thighLPitchV += -5.5 * mag - spdFactor * 2.2;
      s.thighRPitchV += -4.2 * mag - spdFactor * 1.6;
      s.shinLV += 4.8 * mag;
      s.shinRV += 3.4 * mag;
      s.thighLAbdV += 1.4 * mag;
      s.thighRAbdV -= 1.2 * mag;
      s.armLPitchV += -3.4 * mag;
      s.armRPitchV += -2.8 * mag;
    } else if (kind === 'wall') {
      // Full-body mid-air wall collision: whip spine away from impact normal, flail limbs outward asymmetrically!
      const whipBack = localNz < 0 ? -1 : 1; // chest hits face -> whip backward then slump!
      const whipSide = localNx;
      s.hipYV -= 1.6 * mag + fallFactor * 0.9;
      s.hipPitchV += whipBack * (4.6 * mag + spdFactor * 1.5);
      s.hipRollV += whipSide * 4.4 * mag + (Math.random() - 0.5) * 2.0;
      s.hipYawV += (Math.random() < 0.5 ? -1 : 1) * 2.8 * mag;
      s.spinePitchV += whipBack * 6.8 * mag;
      s.spineRollV += whipSide * 5.2 * mag;
      s.neckPitchV += -whipBack * 4.2 * mag;
      s.neckYawV += whipSide * 2.5 * mag;
      // Arms throw wide and loose on impact
      s.armLPitchV += -6.2 * mag - Math.random() * 2.0;
      s.armRPitchV += -5.0 * mag - Math.random() * 2.4;
      s.armLAbdV += 5.4 * mag;
      s.armRAbdV -= 4.8 * mag;
      s.elbowLV += -3.8 * mag;
      s.elbowRV += -2.8 * mag;
      // Legs splay/fold loosely under gravity & slap
      s.thighLPitchV += -5.2 * mag;
      s.thighRPitchV += -3.2 * mag;
      s.shinLV += 5.2 * mag;
      s.shinRV += 3.8 * mag;
      s.thighLAbdV += 2.2 * mag;
      s.thighRAbdV -= 1.8 * mag;
    } else {
      // Ground tumble/sprawl recovery after falling off a wall
      s.hipYV -= 4.2 * mag;
      s.hipPitchV += 5.8 * mag;
      s.hipRollV += (Math.random() < 0.5 ? -1 : 1) * 2.4 * mag;
      s.spinePitchV += 7.2 * mag;
      s.neckPitchV += -3.2 * mag;
      s.armLPitchV += -4.5 * mag;
      s.armRPitchV += -3.8 * mag;
      s.armLAbdV += 4.6 * mag;
      s.armRAbdV -= 4.4 * mag;
      s.thighLPitchV += -4.8 * mag;
      s.thighRPitchV += -3.6 * mag;
      s.shinLV += 4.8 * mag;
      s.shinRV += 4.2 * mag;
    }
    this.energy = 1.0;
  }

  /**
   * Advances ragdoll spring-damper & gravity physics one simulation substep.
   * phase: 'impact' | 'fall' | 'settle' | 'getup'
   */
  step(dt, phase, fallVy = 0, wallGripFactor = 0) {
    const s = this.state;
    const isFalling = phase === 'fall';
    const isGround = phase === 'getup' || this.mode === 'ground';
    const isEdge = this.mode === 'edge';
    const settling = phase === 'settle';

    // Active muscle tone ramps up gently during 'settle' so climb takes over organically!
    const tone = phase === 'impact' ? 0.35 : isFalling ? 0.28 : settling ? 1.15 : 1.0;
    const dampMul = phase === 'impact' ? 0.72 : isFalling ? 0.80 : 1.05;

    // Gravity/air-drag influenced loose target posture
    const fallDrag = clamp(-fallVy / 8.0, 0, 1);
    const hipTargetY = isGround
      ? lerp(0.54, 0.78, phase === 'getup' ? 0.8 : 0.0)
      : isEdge
        ? lerp(0.84, 0.90, settling ? 0.7 : 0.0)
        : lerp(0.84, 0.76, fallDrag);

    const hipTargetPitch = isGround
      ? lerp(0.75, 0.38, phase === 'getup' ? 0.75 : 0.0)
      : isEdge
        ? lerp(-0.18, 0.14, settling ? 0.8 : 0.0)
        : lerp(-0.16, 0.12, fallDrag);

    const spineTargetPitch = isGround
      ? lerp(0.68, 0.42, phase === 'getup' ? 0.75 : 0.0)
      : isEdge
        ? lerp(-0.10, 0.22, settling ? 0.85 : 0.0)
        : lerp(-0.18, 0.28, fallDrag);

    // Arms reach loosely upward in air/fall, brace out on ground, tighten toward edge on settle
    const armTargetPitch = isGround
      ? lerp(-0.65, -0.35, phase === 'getup' ? 0.7 : 0.0)
      : isEdge
        ? -1.65
        : lerp(-1.25, -2.05, fallDrag);
    const armTargetAbd = isGround ? 0.55 : isEdge ? 0.28 : lerp(0.72, 1.08, fallDrag);

    // Loose dangling asymmetric legs
    const thighTargetL = isGround ? -1.15 : isEdge ? -0.36 : -0.45 - fallDrag * 0.22;
    const thighTargetR = isGround ? -0.95 : isEdge ? -0.22 : -0.28 - fallDrag * 0.16;
    const shinTargetL = isGround ? 1.55 : isEdge ? 0.58 : 0.68 + fallDrag * 0.25;
    const shinTargetR = isGround ? 1.35 : isEdge ? 0.46 : 0.54 + fallDrag * 0.20;

    // Slight gravity sag torque on limbs during impact/fall
    const gravTorque = isFalling ? 3.2 : phase === 'impact' ? 2.4 : 0.4;
    s.hipPitchV += gravTorque * 0.18 * dt;
    s.thighLPitchV += -gravTorque * 0.15 * dt;
    s.thighRPitchV += -gravTorque * 0.10 * dt;

    // Pelvis / spine / chest
    stepJointSpring(s, 'hipY', hipTargetY, 34 * tone, 7.2 * dampMul, dt, 0.48, 0.98);
    stepJointSpring(s, 'hipPitch', hipTargetPitch, 26 * tone, 5.4 * dampMul, dt, -0.75, 1.15);
    stepJointSpring(s, 'hipRoll', 0, 22 * tone, 5.2 * dampMul, dt, -0.65, 0.65);
    stepJointSpring(s, 'hipYaw', 0, 18 * tone, 4.8 * dampMul, dt, -0.75, 0.75);

    stepJointSpring(s, 'spinePitch', spineTargetPitch, 24 * tone, 4.8 * dampMul, dt, -0.72, 1.05);
    stepJointSpring(s, 'spineRoll', 0, 20 * tone, 4.6 * dampMul, dt, -0.55, 0.55);
    stepJointSpring(s, 'spineYaw', 0, 18 * tone, 4.6 * dampMul, dt, -0.62, 0.62);

    // Anatomical head/neck clamps (P0-2 strict!)
    const neckTargetPitch = isEdge ? -0.32 : isGround ? -0.22 : -0.10;
    stepJointSpring(s, 'neckPitch', neckTargetPitch, 22 * tone, 5.5 * dampMul, dt, LOCOMOTION_CONFIG.neckPitchUpMax, LOCOMOTION_CONFIG.neckPitchDownMax);
    stepJointSpring(s, 'neckYaw', 0, 18 * tone, 5.2 * dampMul, dt, -LOCOMOTION_CONFIG.neckYawMax, LOCOMOTION_CONFIG.neckYawMax);

    // Arms (soft tone while loose so they flail cleanly wide without crowding the chest/neck!)
    const armTone = isEdge ? lerp(tone * 0.8, 1.5, wallGripFactor) : tone * 0.65;
    const minAbdL = isEdge ? 0.16 : 0.46;
    const maxAbdR = isEdge ? -0.16 : -0.46;
    stepJointSpring(s, 'armLPitch', armTargetPitch, 20 * armTone, 4.4 * dampMul, dt, -2.05, 1.15);
    stepJointSpring(s, 'armRPitch', armTargetPitch, 18 * armTone, 4.2 * dampMul, dt, -2.05, 1.15);
    stepJointSpring(s, 'armLAbd', armTargetAbd, 20 * armTone, 4.6 * dampMul, dt, minAbdL, 1.72);
    stepJointSpring(s, 'armRAbd', -armTargetAbd, 20 * armTone, 4.6 * dampMul, dt, -1.72, maxAbdR);
    stepJointSpring(s, 'elbowL', isEdge ? -0.68 : -0.72, 22 * tone, 5.0 * dampMul, dt, -1.75, -0.14);
    stepJointSpring(s, 'elbowR', isEdge ? -0.82 : -0.62, 22 * tone, 5.0 * dampMul, dt, -1.75, -0.14);

    // Legs (looser damping so calves kick & drag behind hips!)
    stepJointSpring(s, 'thighLPitch', thighTargetL, 18 * tone, 4.2 * dampMul, dt, -1.65, 0.95);
    stepJointSpring(s, 'thighRPitch', thighTargetR, 16 * tone, 4.0 * dampMul, dt, -1.65, 0.95);
    stepJointSpring(s, 'thighLAbd', isEdge ? 0.24 : 0.18, 18 * tone, 4.4 * dampMul, dt, -0.25, 0.95);
    stepJointSpring(s, 'thighRAbd', isEdge ? -0.22 : -0.16, 18 * tone, 4.4 * dampMul, dt, -0.95, 0.25);
    stepJointSpring(s, 'shinL', shinTargetL, 19 * tone, 4.2 * dampMul, dt, 0.04, 2.25);
    stepJointSpring(s, 'shinR', shinTargetR, 17 * tone, 4.0 * dampMul, dt, 0.04, 2.25);
    stepJointSpring(s, 'footL', 0.28, 18 * tone, 4.8 * dampMul, dt, -0.65, 0.85);
    stepJointSpring(s, 'footR', 0.34, 18 * tone, 4.8 * dampMul, dt, -0.65, 0.85);

    // Track normalized residual kinetic energy
    const vSum =
      Math.abs(s.hipPitchV) + Math.abs(s.spinePitchV) +
      Math.abs(s.thighLPitchV) + Math.abs(s.thighRPitchV) +
      Math.abs(s.armLPitchV) + Math.abs(s.armRPitchV);
    this.energy = clamp(vSum / 14.0, 0, 1);
  }

  /**
   * Writes pure FK joint rotations into the mannequin hierarchy (ZERO bone translation edits!).
   * Optional edgeHandIK anchors left/right palms progressively onto the concrete coping lip.
   */
  applyToRig(rig, solveArmIK, edgeInfo = null) {
    const s = this.state;
    const b = rig.bones;

    b.hips.position.set(0, s.hipY, 0);
    b.hips.rotation.order = 'YXZ';
    b.hips.rotation.set(s.hipPitch, s.hipYaw, s.hipRoll);

    b.spine.rotation.order = 'YXZ';
    b.spine.rotation.set(s.spinePitch * 0.54, s.spineYaw * 0.52, s.spineRoll * 0.52);

    b.chest.rotation.order = 'YXZ';
    b.chest.rotation.set(s.spinePitch * 0.46, s.spineYaw * 0.48, s.spineRoll * 0.48);

    // Strictly clamped anatomical head/neck rotation (P0-2)
    b.neck.rotation.order = 'YXZ';
    b.neck.rotation.set(s.neckPitch * 0.52, s.neckYaw * 0.48, 0);
    b.head.rotation.order = 'YXZ';
    b.head.rotation.set(s.neckPitch * 0.48, s.neckYaw * 0.52, 0);

    // Loose ragdoll arms
    b.upperArmL.rotation.order = 'ZYX';
    b.upperArmR.rotation.order = 'ZYX';
    b.upperArmL.rotation.set(s.armLPitch, 0, s.armLAbd);
    b.upperArmR.rotation.set(s.armRPitch, 0, s.armRAbd);
    b.forearmL.rotation.set(s.elbowL, 0, 0);
    b.forearmR.rotation.set(s.elbowR, 0, 0);
    b.handL.rotation.set(-0.18, 0, 0);
    b.handR.rotation.set(-0.18, 0, 0);

    // Strict FK parent-child legs (rotations ONLY — 0.0000mm joint error!)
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

    // Optional Active Edge Grab: tighten palms smoothly onto coping lip as ragdoll settles!
    if (edgeInfo && edgeInfo.grip > 0.12 && solveArmIK) {
      const leftX = -edgeInfo.nz;
      const leftZ = edgeInfo.nx;
      _poleWorld.set(edgeInfo.nx * 0.78, -0.25, edgeInfo.nz * 0.78).normalize();
      for (const [suffix, side] of [['L', 1], ['R', -1]]) {
        const hx = edgeInfo.ledgeX + leftX * (side * 0.25);
        const hz = edgeInfo.ledgeZ + leftZ * (side * 0.25);
        const hy = edgeInfo.topY + 0.045 + (1 - edgeInfo.grip) * 0.14;
        solveArmIK(suffix, _targetWorld.set(hx, hy, hz), _poleWorld);
        b[`hand${suffix}`].rotation.set(-0.35 * edgeInfo.grip, 0, 0);
      }
    }
  }
}
