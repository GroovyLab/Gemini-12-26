import * as THREE from 'three';
import {
  SpringScalar,
  clamp,
  deltaAngle,
  expDamp,
  expDampAngle,
  lerp,
  smootherstep,
  smoothstep,
} from '../core/springs.js';
import { GAIT_CONFIG, LOCOMOTION_CONFIG, RIG_CONFIG, TRAVERSAL_CONFIG } from './rigConfig.js';
import { isAnyParkourMode, isLedgeTraversalMode } from './LocomotionState.js';
import { solveTwoBoneIK } from './ik.js';
import { ActiveRagdoll } from './ActiveRagdoll.js';
import { SkeletonDeadBlender } from './DeadBlender.js';
import {
  evaluateGaitParams,
  sampleGaitHipY,
  sampleStanceFootRoll,
  sampleSwingLeg,
  sampleTorsoAndArms,
} from './LocomotionGait.js';

const TWO_PI = Math.PI * 2;

const _gaitParams = {
  nW: 1, nR: 0, nS: 0,
  cycleHz: 1.08, duty: 0.56, stanceHalfWidth: 0.098,
  strikeZ: 0.30, toeOffZ: -0.37,
  torsoPitch: 0.044, pelvisYawAmp: 0.08, torsoYawAmp: 0.095, pelvisRollAmp: 0.052,
  armFwdMax: -0.44, armBackMax: 0.36, armAbduct: 0.085, armCrossIn: 0.06,
  elbowFwd: -0.72, elbowBack: -0.26,
};
const _swingSample = { z: 0, y: 0, pitch: 0, toe: 0 };
const _stanceRoll = { pitch: 0, lift: 0, toe: 0 };
const _torsoArms = {
  hipSwayX: 0, hipYaw: 0, hipRoll: 0,
  spineYaw: 0, chestYaw: 0, chestRoll: 0, bobPitch: 0,
  armXL: 0, armXR: 0, elbowL: -0.3, elbowR: -0.3,
  armYL: 0, armYR: 0, armZL: 0.09, armZR: -0.09,
};

const _hipWorld = new THREE.Vector3();
const _targetWorld = new THREE.Vector3();
const _poleWorld = new THREE.Vector3();
const _poleL = new THREE.Vector3();
const _poleR = new THREE.Vector3();
const _kneeWorld = new THREE.Vector3();
const _clampedAnkleWorld = new THREE.Vector3();
const _upperQuat = new THREE.Quaternion();
const _lowerQuat = new THREE.Quaternion();
const _footQuat = new THREE.Quaternion();
const _rootQuat = new THREE.Quaternion();
const _parentWorldQuat = new THREE.Quaternion();
const _eulerTmp = new THREE.Euler(0, 0, 0, 'YXZ');
const _localPos = new THREE.Vector3();
const _lookWorld = new THREE.Vector3();
const _headPos = new THREE.Vector3();
const _toLook = new THREE.Vector3();
const _chestQuatInv = new THREE.Quaternion();

function createFootState(side, startX) {
  return {
    side,
    worldX: startX,
    worldY: RIG_CONFIG.ankleHeight,
    worldZ: side === 1 ? 0.04 : -0.04, // subtle 8cm asymmetric idle stance
    plantX: startX,
    plantZ: side === 1 ? 0.04 : -0.04,
    idleX: startX,
    idleZ: side === 1 ? 0.04 : -0.04,
    offX: 0,
    offY: 0,
    offZ: 0,
    inStance: true,
    surfaceY: 0,
    surfNx: 0,
    surfNy: 1,
    surfNz: 0,
    yaw: 0,
    pitch: 0,
    roll: 0,
    toeBend: 0,
    swinging: false,
    swingTime: 0,
    swingDuration: 0.22,
    leadAheadTime: 0,
    startX,
    startY: 0,
    startZ: 0,
    startYaw: 0,
    targetX: startX,
    targetY: 0,
    targetZ: 0,
    targetYaw: 0,
    peakHeight: 0.14,
    contactWeight: 1,
    liftRatio: 0,
    strikeFired: false,
  };
}

function sampleCurve(keys, t) {
  if (t <= keys[0][0]) return keys[0][1];
  const last = keys.length - 1;
  if (t >= keys[last][0]) return keys[last][1];
  for (let i = 0; i < last; i++) {
    const [t0, v0] = keys[i];
    const [t1, v1] = keys[i + 1];
    if (t >= t0 && t <= t1) {
      const k = (t - t0) / Math.max(1e-5, t1 - t0);
      return v0 + (v1 - v0) * smootherstep(k);
    }
  }
  return keys[last][1];
}

function climbStepWave(phase) {
  const p = ((phase % 1) + 1) % 1;
  if (p < 0.56) {
    return { pos: lerp(0.5, -0.5, p / 0.56), lift: 0 };
  }
  const u = (p - 0.56) / 0.44;
  return { pos: lerp(-0.5, 0.5, smootherstep(u)), lift: Math.sin(u * Math.PI) };
}

/**
 * Biomechanics-driven procedural 2-bone IK animator:
 * - Strict FK parent-child leg hierarchy (rotations only, zero limb separation — P0-1)
 * - Clamped anatomical neck/head Look-At during climbs & hangs (P0-2)
 * - Ledge-Hand IK & Wall-Contact Foot IK ray snapping (Section 5A)
 * - Distinct multi-beat animators for Vault, Low Mantle, Forearm Slam, Mid Catch,
 *   Overhead Dead-Hang, and vertical Wall Climb
 * - Velocity-indexed airborne poses + anticipatory ledge reach (P1-4 / P2-2)
 * - Wingspan heavy stumble recovery & crouched sprint drive exit (P1-1 / P1-4)
 */
export class GaitAnimator {
  constructor(rig) {
    this.rig = rig;
    this.onDustEvent = null;
    this.ragdoll = new ActiveRagdoll();
    this._boundSolveArmIK = this._solveArmWorldIK.bind(this);
    this._edgeGrabInfo = { ledgeX: 0, ledgeZ: 0, nx: 0, nz: 1, topY: 0, grip: 0 };
    this._wallContactInfo = { wallX: 0, wallZ: 0, nx: 0, nz: 1 };

    this.leftFoot = createFootState(1, RIG_CONFIG.hipHalfWidth);
    this.rightFoot = createFootState(-1, -RIG_CONFIG.hipHalfWidth);

    this.gaitPhase = 0;
    this.idleTime = 0;
    this.lastSteppedSide = -1;
    this.stepCooldown = 0;
    this.jumpLeadSide = 1;
    this.playbackTimeScale = 1.0;

    // Allocation-free Skeleton Dead Blending (Holden 2023 / UE 5.3+ per-DOF decay half-life)
    this._lastMode = 'idle';
    this.deadBlender = new SkeletonDeadBlender(this.rig.bones);

    this.airBlendSpring = new SpringScalar(0);
    this.landDipSpring = new SpringScalar(0);
    this.stopBraceSpring = new SpringScalar(0);
    this.pivotDipSpring = new SpringScalar(0);

    this.headLeadSpring = new SpringScalar(0);
    this.chestLeadSpring = new SpringScalar(0);
    this.armBraceSpring = new SpringScalar(0);

    this.impulsePitchSpring = new SpringScalar(0);
    this.impulseRollSpring = new SpringScalar(0);
    this.impulseDropSpring = new SpringScalar(0);
    this.impulseArmSpring = new SpringScalar(0);
    this.edgeArmFlareSpring = new SpringScalar(0);
    this.parkourJoltSpring = new SpringScalar(0);
    this.stumbleWingspanSpring = new SpringScalar(0);
    this.stumblePitchSpring = new SpringScalar(0);

    this.hipYSpring = new SpringScalar(RIG_CONFIG.neutralHipHeight);
    this.hipSwaySpring = new SpringScalar(0);
    this.hipTwistSpring = new SpringScalar(0);
    this.hipTiltSpring = new SpringScalar(0);
    this.spineTwistSpring = new SpringScalar(0);
    this.spinePitchSpring = new SpringScalar(0);
    this.chestTwistSpring = new SpringScalar(0);
    this.chestRollSpring = new SpringScalar(0);
    this.headCounterYawSpring = new SpringScalar(0);

    this.armSwingLSpring = new SpringScalar(0);
    this.armSwingRSpring = new SpringScalar(0);
    this.elbowLSpring = new SpringScalar(-0.28);
    this.elbowRSpring = new SpringScalar(-0.34);
    this.armAbductLSpring = new SpringScalar(0.09);
    this.armAbductRSpring = new SpringScalar(-0.09);
    this.wristLSpring = new SpringScalar(-0.06);
    this.wristRSpring = new SpringScalar(-0.06);

    this.airFootLX = new SpringScalar(RIG_CONFIG.hipHalfWidth);
    this.airFootLY = new SpringScalar(RIG_CONFIG.ankleHeight);
    this.airFootLZ = new SpringScalar(0);
    this.airFootRX = new SpringScalar(-RIG_CONFIG.hipHalfWidth);
    this.airFootRY = new SpringScalar(RIG_CONFIG.ankleHeight);
    this.airFootRZ = new SpringScalar(0);
    this.airPitchLSpring = new SpringScalar(0);
    this.airPitchRSpring = new SpringScalar(0);

    this.footDebug = {
      left: { world: new THREE.Vector3(), target: new THREE.Vector3(), swinging: false, contact: 1 },
      right: { world: new THREE.Vector3(), target: new THREE.Vector3(), swinging: false, contact: 1 },
    };
  }

  reset(x = 0, z = 0, yaw = 0, y = 0) {
    const lx = Math.cos(yaw) * RIG_CONFIG.hipHalfWidth;
    const lz = -Math.sin(yaw) * RIG_CONFIG.hipHalfWidth;
    const fx = Math.sin(yaw);
    const fz = Math.cos(yaw);

    // Subtle 8cm asymmetric natural idle stance
    Object.assign(this.leftFoot, createFootState(1, x + lx + fx * 0.04));
    this.leftFoot.worldZ = z + lz + fz * 0.04;
    this.leftFoot.plantX = this.leftFoot.worldX;
    this.leftFoot.plantZ = this.leftFoot.worldZ;
    this.leftFoot.idleX = this.leftFoot.worldX;
    this.leftFoot.idleZ = this.leftFoot.worldZ;
    this.leftFoot.surfaceY = y;
    this.leftFoot.worldY = y + RIG_CONFIG.ankleHeight;
    this.leftFoot.yaw = yaw + 0.06;
    this.leftFoot.targetX = this.leftFoot.worldX;
    this.leftFoot.targetZ = this.leftFoot.worldZ;
    this.leftFoot.targetY = y;

    Object.assign(this.rightFoot, createFootState(-1, x - lx - fx * 0.04));
    this.rightFoot.worldZ = z - lz - fz * 0.04;
    this.rightFoot.plantX = this.rightFoot.worldX;
    this.rightFoot.plantZ = this.rightFoot.worldZ;
    this.rightFoot.idleX = this.rightFoot.worldX;
    this.rightFoot.idleZ = this.rightFoot.worldZ;
    this.rightFoot.surfaceY = y;
    this.rightFoot.worldY = y + RIG_CONFIG.ankleHeight;
    this.rightFoot.yaw = yaw - 0.08;
    this.rightFoot.targetX = this.rightFoot.worldX;
    this.rightFoot.targetZ = this.rightFoot.worldZ;
    this.rightFoot.targetY = y;

    this.gaitPhase = 0;
    this.idleTime = 0;
    this.lastSteppedSide = -1;
    this.stepCooldown = 0;
    this._lastMode = 'idle';
    this.deadBlender.reset();

    this.airBlendSpring.reset(0);
    this.landDipSpring.reset(0);
    this.stopBraceSpring.reset(0);
    this.pivotDipSpring.reset(0);
    this.headLeadSpring.reset(0);
    this.chestLeadSpring.reset(0);
    this.armBraceSpring.reset(0);
    this.impulsePitchSpring.reset(0);
    this.impulseRollSpring.reset(0);
    this.impulseDropSpring.reset(0);
    this.impulseArmSpring.reset(0);
    this.edgeArmFlareSpring.reset(0);
    this.parkourJoltSpring.reset(0);
    this.stumbleWingspanSpring.reset(0);
    this.stumblePitchSpring.reset(0);
    this.ragdoll.reset();

    this.hipYSpring.reset(RIG_CONFIG.neutralHipHeight);
    this.hipSwaySpring.reset(0.012);
    this.hipTwistSpring.reset(0);
    this.hipTiltSpring.reset(0);
    this.spineTwistSpring.reset(0);
    this.spinePitchSpring.reset(0);
    this.chestTwistSpring.reset(0);
    this.chestRollSpring.reset(0);
    this.headCounterYawSpring.reset(0);
    this.armSwingLSpring.reset(0.04);
    this.armSwingRSpring.reset(-0.04);
    this.elbowLSpring.reset(-0.28);
    this.elbowRSpring.reset(-0.34);
    this.armAbductLSpring.reset(0.09);
    this.armAbductRSpring.reset(-0.09);
    this.wristLSpring.reset(-0.06);
    this.wristRSpring.reset(-0.06);
  }

  _emitDust(x, y, z, count, intensity, dirX = 0, dirZ = 0) {
    if (this.onDustEvent) {
      this.onDustEvent(x, y, z, count, intensity, dirX, dirZ);
    }
  }

  _getCurrentGaitParams(loco) {
    const g = GAIT_CONFIG;
    const l = LOCOMOTION_CONFIG;
    const wW = loco.walkWeight;
    const wR = loco.runWeight;
    const wS = loco.sprintWeight;
    const wI = loco.idleWeight;
    const sum = wI + wW + wR + wS || 1;

    const baseCadence =
      loco.speed < 0.08
        ? 0
        : lerp(
            lerp(g.walkCadence * 0.72, g.walkCadence, smoothstep(0.2, l.walkSpeed, loco.speed)),
            lerp(g.runCadence, g.sprintCadence, smoothstep(l.runSpeed, l.sprintSpeed, loco.speed)),
            smoothstep(l.walkSpeed, l.runSpeed, loco.speed)
          );

    const refSpeed = Math.max(0.25, wW * l.walkSpeed + wR * l.runSpeed + wS * l.sprintSpeed + wI * l.walkSpeed);
    this.playbackTimeScale = loco.speed < 0.08 ? 1.0 : clamp(loco.speed / refSpeed, 0.72, 1.38);

    return {
      stanceHalfWidth:
        (wI * g.stanceHalfWidthIdle +
          wW * g.stanceHalfWidthWalk +
          wR * g.stanceHalfWidthRun +
          wS * g.stanceHalfWidthSprint) /
        sum,
      cadence: baseCadence * lerp(1.0, this.playbackTimeScale, 0.35),
      duty: (wI * 0.85 + wW * g.walkDuty + wR * g.runDuty + wS * g.sprintDuty) / sum,
      stepHeight: (wI * 0.065 + wW * g.walkStepHeight + wR * g.runStepHeight + wS * g.sprintStepHeight) / sum,
    };
  }

  _sampleSurface(level, x, z, refY) {
    if (!level) return { height: 0, nx: 0, ny: 1, nz: 0 };
    return level.getGroundInfoAt(x, z, refY, 0.44, 0.06);
  }

  _sampleFootPlane(level, foot, refY) {
    const sinY = Math.sin(foot.yaw);
    const cosY = Math.cos(foot.yaw);
    const heelX = foot.worldX - sinY * RIG_CONFIG.heelOffset;
    const heelZ = foot.worldZ - cosY * RIG_CONFIG.heelOffset;
    const toeX = foot.worldX + sinY * (RIG_CONFIG.ballOffset + RIG_CONFIG.toeLength * 0.5);
    const toeZ = foot.worldZ + cosY * (RIG_CONFIG.ballOffset + RIG_CONFIG.toeLength * 0.5);

    const midInfo = this._sampleSurface(level, foot.worldX, foot.worldZ, refY);
    const heelY = level ? level.getGroundHeightAt(heelX, heelZ, refY, 0.44, 0.02) : 0;
    const toeY = level ? level.getGroundHeightAt(toeX, toeZ, refY, 0.44, 0.02) : 0;

    const diff = toeY - heelY;
    let slopePitch = 0;
    let surfaceY = midInfo.height;
    if (Math.abs(diff) < 0.22 && Math.abs(diff) > 0.008) {
      const span = RIG_CONFIG.heelOffset + RIG_CONFIG.ballOffset + RIG_CONFIG.toeLength * 0.5;
      slopePitch = clamp(-Math.atan2(diff, span), -0.45, 0.45);
      surfaceY = Math.max(midInfo.height, (heelY + toeY) * 0.5) + Math.abs(Math.sin(slopePitch)) * 0.026;
    }

    const leftX = cosY;
    const leftZ = -sinY;
    const nLeft = midInfo.nx * leftX + midInfo.nz * leftZ;
    const slopeRoll = clamp(Math.atan2(-nLeft, Math.max(0.2, midInfo.ny)), -0.32, 0.32);

    return { surfaceY, slopePitch, slopeRoll, nx: midInfo.nx, ny: midInfo.ny, nz: midInfo.nz };
  }

  _computeIdealFootWorld(loco, level, side, stanceHalfWidth, lookAheadTime) {
    const yaw = loco.yawSpring.value;
    const leftX = Math.cos(yaw);
    const leftZ = -Math.sin(yaw);
    const x = loco.position.x + leftX * (side * stanceHalfWidth) + loco.velocity.x * lookAheadTime;
    const z = loco.position.z + leftZ * (side * stanceHalfWidth) + loco.velocity.z * lookAheadTime;
    const info = this._sampleSurface(level, x, z, loco.position.y + (loco.autoStepActive ? 0.55 : 0));
    return { x, y: info.height, z, yaw };
  }

  _startStep(foot, target, duration, peakHeight, leadAheadTime = 0) {
    foot.swinging = true;
    foot.swingTime = 0;
    foot.swingDuration = clamp(duration, 0.135, 0.46);
    foot.leadAheadTime = leadAheadTime;
    foot.startX = foot.worldX;
    foot.startZ = foot.worldZ;
    foot.startY = foot.surfaceY;
    foot.startYaw = foot.yaw;
    foot.targetX = target.x;
    foot.targetZ = target.z;
    foot.targetY = target.y;
    foot.targetYaw = target.yaw;
    foot.peakHeight = peakHeight;
    foot.contactWeight = 0;
    this.lastSteppedSide = foot.side;
  }

  _updateFootSwing(foot, dt, loco, level, stanceHalfWidth) {
    foot.swingTime += dt;
    const rawT = clamp(foot.swingTime / foot.swingDuration, 0, 1);

    if (rawT < 0.88) {
      const remainingToLand = Math.max(0, (1 - rawT) * foot.swingDuration);
      const predictedLookAhead = remainingToLand + (foot.leadAheadTime || 0);
      const ideal = this._computeIdealFootWorld(loco, level, foot.side, stanceHalfWidth, predictedLookAhead);
      const steerRate = lerp(18.0, 8.0, rawT / 0.88);
      foot.targetX = expDamp(foot.targetX, ideal.x, steerRate, dt);
      foot.targetZ = expDamp(foot.targetZ, ideal.z, steerRate, dt);
      foot.targetY = expDamp(foot.targetY, ideal.y, 18, dt);
      foot.targetYaw = expDampAngle(foot.targetYaw, ideal.yaw, steerRate, dt);
    }

    const isRun = smoothstep(1.9, 4.9, loco.speed);
    const horizT = lerp(smootherstep(rawT), Math.pow(smootherstep(rawT), 0.90), isRun * 0.65);
    foot.worldX = lerp(foot.startX, foot.targetX, horizT);
    foot.worldZ = lerp(foot.startZ, foot.targetZ, horizT);
    foot.yaw = foot.startYaw + deltaAngle(foot.startYaw, foot.targetYaw) * horizT;

    const underY = level ? level.getGroundHeightAt(foot.worldX, foot.worldZ, loco.position.y, 0.50, 0.02) : 0;
    const baseFloor = Math.max(lerp(foot.startY, foot.targetY, horizT), underY);

    // High rear heel recovery kick (P2-1: bends trailing knee ~115° rather than straight scissors!)
    const arcPow = lerp(0.86, 0.60, isRun);
    const arc = Math.sin(Math.pow(rawT, arcPow) * Math.PI);
    const extraStepClearance = Math.max(0, foot.targetY - foot.startY) * 0.45;
    foot.liftRatio = arc;
    foot.worldY = baseFloor + RIG_CONFIG.ankleHeight + arc * (foot.peakHeight + extraStepClearance);

    const speedFactor = smoothstep(0.5, 6.2, loco.speed);
    const pushAngle = 0.46 + speedFactor * 0.34;
    const whipAngle = 0.38 + speedFactor * 0.38;
    const strikeAngle = -0.16 + speedFactor * 0.04;
    const targetPitch = rawT < 0.38
      ? lerp(pushAngle, whipAngle, smoothstep(0.0, 0.38, rawT))
      : lerp(whipAngle, strikeAngle, smoothstep(0.38, 0.90, rawT));
    foot.pitch = expDamp(foot.pitch, targetPitch, 26, dt);
    foot.roll = expDamp(foot.roll, 0, 18, dt);

    const targetToe = rawT < 0.28 ? lerp(-0.50, 0.0, rawT / 0.28) : 0.0;
    foot.toeBend = expDamp(foot.toeBend, targetToe, 20, dt);

    if (rawT >= 1.0) {
      foot.swinging = false;
      const plane = this._sampleFootPlane(level, foot, loco.position.y);
      foot.surfaceY = plane.surfaceY;
      foot.surfNx = plane.nx;
      foot.surfNy = plane.ny;
      foot.surfNz = plane.nz;
      foot.worldY = foot.surfaceY + RIG_CONFIG.ankleHeight;
      foot.liftRatio = 0;
      foot.contactWeight = 1;

      if (loco.speed > 4.9 && loco.isGrounded) {
        const s = clamp((loco.speed - 4.7) / 2.8, 0.25, 0.85);
        this._emitDust(foot.worldX, foot.surfaceY, foot.worldZ, 2, s, -Math.sin(foot.yaw) * 0.4, -Math.cos(foot.yaw) * 0.4);
      }
    }
  }

  _updateStanceFoot(foot, loco, level, dt) {
    if ((loco.locoMode === 'stop' || loco.locoMode === 'pivot') && loco.speed > 1.8 && foot.side === loco.stopFootSide) {
      const skidFactor = loco.locoMode === 'stop' ? 0.16 : 0.11;
      foot.worldX += loco.velocity.x * skidFactor * dt;
      foot.worldZ += loco.velocity.z * skidFactor * dt;
    }

    if (level && loco.position.y > 0.18 && loco.edgeInfo && loco.edgeInfo.weight > 0.08) {
      const clamped = level.clampFootToLedge(foot.worldX, foot.worldZ, loco.position.x, loco.position.z, loco.position.y);
      if (clamped.clamped) {
        foot.worldX = expDamp(foot.worldX, clamped.x, 22, dt);
        foot.worldZ = expDamp(foot.worldZ, clamped.z, 22, dt);
      }
    }

    const plane = this._sampleFootPlane(level, foot, loco.position.y);
    foot.surfaceY = plane.surfaceY;
    foot.surfNx = plane.nx;
    foot.surfNy = plane.ny;
    foot.surfNz = plane.nz;

    const yaw = loco.yawSpring.value;
    const fwdX = Math.sin(yaw);
    const fwdZ = Math.cos(yaw);
    const relFwd = (foot.worldX - loco.position.x) * fwdX + (foot.worldZ - loco.position.z) * fwdZ;

    const moving = smoothstep(0.25, 1.8, loco.speed);
    let animPitch = 0;
    let targetToe = 0;
    let extraLift = 0;

    if (loco.locoMode === 'stop' && foot.side === loco.stopFootSide && loco.speed > 1.2) {
      animPitch = -0.26 * loco.modeIntensity;
      targetToe = 0.22 * loco.modeIntensity;
    } else if (relFwd > 0.05 && moving > 0.1) {
      const t = clamp((relFwd - 0.05) / 0.28, 0, 1);
      animPitch = -t * (0.18 - loco.runWeight * 0.04) * moving;
      targetToe = -animPitch;
    } else if (relFwd < -0.04 && moving > 0.1) {
      const t = clamp((-relFwd - 0.04) / 0.30, 0, 1);
      const roll = smoothstep(0, 1, t);
      animPitch = roll * (0.38 + loco.runWeight * 0.26 + loco.sprintWeight * 0.34) * moving;
      targetToe = -animPitch * 0.95;
      extraLift = Math.sin(animPitch) * RIG_CONFIG.ballOffset * 0.65;
    }

    foot.pitch = expDamp(foot.pitch, plane.slopePitch + animPitch, 28, dt);
    foot.roll = expDamp(foot.roll, plane.slopeRoll, 24, dt);
    foot.toeBend = expDamp(foot.toeBend, targetToe, 24, dt);
    foot.worldY = foot.surfaceY + RIG_CONFIG.ankleHeight + extraLift;
    foot.contactWeight = 1;
    foot.liftRatio = 0;
  }

  _updateSteppingLogic(dt, loco, level, params) {
    const { stanceHalfWidth, cadence, duty, stepHeight } = params;
    const isRunning = smoothstep(LOCOMOTION_CONFIG.walkSpeed, LOCOMOTION_CONFIG.runSpeed, loco.speed);
    const isSprinting = smoothstep(LOCOMOTION_CONFIG.runSpeed, LOCOMOTION_CONFIG.sprintSpeed, loco.speed);
    const stepPeriod = cadence > 0.1 ? 1 / cadence : 0.42;
    const cyclePeriod = stepPeriod * 2;
    const stanceDuration = clamp(cyclePeriod * duty, 0.14, 0.56);
    const swingDuration = clamp(cyclePeriod * (1 - duty), 0.16, lerp(0.42, 0.34, isSprinting));

    // P2-1 sprint stride clamp: prevents over-extended 130° splits!
    const maxReachSpan = lerp(0.32, 0.40, isRunning);
    const idealHalfSpan = clamp(loco.speed * stanceDuration * 0.48, 0.09, maxReachSpan);
    const leadAheadTime = loco.speed > 0.25 ? Math.min(idealHalfSpan / Math.max(0.25, loco.speed), 0.20) : 0;

    this.stepCooldown = Math.max(0, this.stepCooldown - dt);

    const yaw = loco.yawSpring.value;
    const fwdX = Math.sin(yaw);
    const fwdZ = Math.cos(yaw);

    const idealL = this._computeIdealFootWorld(loco, level, 1, stanceHalfWidth, 0);
    const idealR = this._computeIdealFootWorld(loco, level, -1, stanceHalfWidth, 0);

    const errL = Math.hypot(this.leftFoot.worldX - idealL.x, this.leftFoot.worldZ - idealL.z);
    const errR = Math.hypot(this.rightFoot.worldX - idealR.x, this.rightFoot.worldZ - idealR.z);
    const relFwdL = (this.leftFoot.worldX - loco.position.x) * fwdX + (this.leftFoot.worldZ - loco.position.z) * fwdZ;
    const relFwdR = (this.rightFoot.worldX - loco.position.x) * fwdX + (this.rightFoot.worldZ - loco.position.z) * fwdZ;
    const yawErrL = Math.abs(deltaAngle(this.leftFoot.yaw, idealL.yaw));
    const yawErrR = Math.abs(deltaAngle(this.rightFoot.yaw, idealR.yaw));

    // Rear hip extension clamp (-25° ≈ -0.37m behind hip!)
    const moveThreshold = lerp(0.09, idealHalfSpan * 0.88, smoothstep(0.08, 0.85, loco.speed));
    const maxSafeStanceReach = Math.max(0.38, Math.min(0.49, idealHalfSpan * 1.22));
    const yawThreshold = 0.44;

    const bothStance = !this.leftFoot.swinging && !this.rightFoot.swinging;
    const minInterval = stepPeriod * lerp(0.72, 0.58, isRunning);

    const allowEmergency = this.stepCooldown <= stepPeriod * 0.28;
    const lForced = !this.leftFoot.swinging && (
      (allowEmergency && errL > maxSafeStanceReach && relFwdL < 0.04) ||
      (relFwdL < -0.40)
    );
    const rForced = !this.rightFoot.swinging && (
      (allowEmergency && errR > maxSafeStanceReach && relFwdR < 0.04) ||
      (relFwdR < -0.40)
    );

    const lastFoot = this.lastSteppedSide === 1 ? this.leftFoot : this.rightFoot;
    const lastSwingProg = lastFoot.swinging ? lastFoot.swingTime / lastFoot.swingDuration : 1;
    const canOverlap = (isRunning > 0.15 || loco.speed > 2.2) && lastSwingProg > lerp(0.62, 0.44, isSprinting);

    if (lForced || rForced || ((bothStance || canOverlap) && this.stepCooldown <= 0)) {
      const lNeeds = lForced || (!this.leftFoot.swinging && (errL > moveThreshold || yawErrL > yawThreshold));
      const rNeeds = rForced || (!this.rightFoot.swinging && (errR > moveThreshold || yawErrR > yawThreshold));

      if (lNeeds || rNeeds) {
        let pickLeft;
        if (lNeeds && rNeeds) {
          const scoreL = errL + yawErrL * 0.25 + (this.lastSteppedSide === -1 ? 0.32 : 0);
          const scoreR = errR + yawErrR * 0.25 + (this.lastSteppedSide === 1 ? 0.32 : 0);
          pickLeft = scoreL >= scoreR;
        } else {
          pickLeft = lNeeds;
        }

        const otherIsFresh = pickLeft
          ? this.rightFoot.swinging && this.rightFoot.swingTime < stepPeriod * 0.44
          : this.leftFoot.swinging && this.leftFoot.swingTime < stepPeriod * 0.44;
        const emergencyOverride = (pickLeft && relFwdL < -0.44) || (!pickLeft && relFwdR < -0.44);

        if (!otherIsFresh || emergencyOverride) {
          const chosen = pickLeft ? this.leftFoot : this.rightFoot;
          const activeLead = loco.speed > 0.25 ? leadAheadTime : 0;
          const scaledDur = loco.speed > 0.3 ? swingDuration : 0.20;
          const target = this._computeIdealFootWorld(
            loco,
            level,
            chosen.side,
            stanceHalfWidth,
            loco.speed > 0.25 ? scaledDur + activeLead : 0
          );
          const stepDist = Math.hypot(target.x - chosen.worldX, target.z - chosen.worldZ);
          const scaledHeight = stepHeight * clamp(stepDist / 0.26, 0.45, 1.15);
          const finalDur = loco.speed > 0.3 ? swingDuration : clamp(0.19 + stepDist * 0.12, 0.17, 0.26);
          this._startStep(chosen, target, finalDur, scaledHeight, activeLead);
          this.stepCooldown = minInterval;
        }
      }
    }

    if (this.leftFoot.swinging) this._updateFootSwing(this.leftFoot, dt, loco, level, stanceHalfWidth);
    else this._updateStanceFoot(this.leftFoot, loco, level, dt);

    if (this.rightFoot.swinging) this._updateFootSwing(this.rightFoot, dt, loco, level, stanceHalfWidth);
    else this._updateStanceFoot(this.rightFoot, loco, level, dt);
  }

  /**
   * Phase-locked biomechanical foot solver:
   * - World-locked stance feet (0.00 mm/frame slide) with heel-strike -> ball pivot toe-off lift
   * - Continuous Hermite figure-8 swing trajectory with toe-off continuity offset (zero snaps)
   * - Terrain height tracking for ramps/stairs/autoStep blocks
   */
  _updatePhaseLockedFoot(foot, legPhase, p, dt, loco, level, moveBlend, yaw, fwdX, fwdZ, leftX, leftZ) {
    const idleTargetX = loco.position.x + leftX * (foot.side * RIG_CONFIG.hipHalfWidth) + fwdX * (foot.side * 0.04);
    const idleTargetZ = loco.position.z + leftZ * (foot.side * RIG_CONFIG.hipHalfWidth) + fwdZ * (foot.side * 0.04);

    if (moveBlend < 0.025) {
      // Quiet standing stance: keep feet planted; only re-center softly on in-place pivots
      const dx = foot.plantX - idleTargetX;
      const dz = foot.plantZ - idleTargetZ;
      const err = Math.hypot(dx, dz);
      if (err > 0.24) {
        foot.plantX = expDamp(foot.plantX, idleTargetX, 10, dt);
        foot.plantZ = expDamp(foot.plantZ, idleTargetZ, 10, dt);
      }
      foot.worldX = foot.plantX;
      foot.worldZ = foot.plantZ;
      foot.yaw = expDampAngle(foot.yaw, yaw + foot.side * 0.06, 6, dt);
      const plane = this._sampleFootPlane(level, foot, loco.position.y);
      foot.surfaceY = plane.surfaceY;
      foot.surfNx = plane.nx;
      foot.surfNy = plane.ny;
      foot.surfNz = plane.nz;
      foot.worldY = plane.surfaceY + RIG_CONFIG.ankleHeight;
      foot.pitch = expDamp(foot.pitch, plane.slopePitch, 18, dt);
      foot.roll = expDamp(foot.roll, plane.slopeRoll, 18, dt);
      foot.toeBend = expDamp(foot.toeBend, 0, 18, dt);
      foot.swinging = false;
      foot.inStance = true;
      foot.contactWeight = 1;
      foot.liftRatio = 0;
      return;
    }

    const inStance = legPhase < p.duty;
    const refGroundY = loco.position.y + (loco.autoStepActive ? 0.55 : 0);

    if (inStance) {
      if (!foot.inStance) {
        // Touchdown: lock planted world XZ straight under landing ankle (zero snap!)
        let px = foot.worldX;
        let pz = foot.worldZ;
        if (level && loco.position.y > 0.18 && loco.edgeInfo && loco.edgeInfo.weight > 0.08) {
          const cl = level.clampFootToLedge(px, pz, loco.position.x, loco.position.z, loco.position.y);
          px = cl.x;
          pz = cl.z;
        }
        foot.plantX = px;
        foot.plantZ = pz;
        foot.yaw = yaw;
        foot.inStance = true;
        foot.swinging = false;
        foot.offX = 0;
        foot.offY = 0;
        foot.offZ = 0;

        if (loco.speed > 4.2 && loco.isGrounded) {
          const dustStr = clamp((loco.speed - 4.0) / 3.0, 0.22, 0.80);
          const gH = level ? level.getGroundHeightAt(px, pz, refGroundY, 0.44, 0.02) : loco.groundHeight;
          this._emitDust(px, gH, pz, 2, dustStr, -fwdX * 0.45, -fwdZ * 0.45);
        }
      }

      // Stop/pivot controlled skid OR emergency max-reach clamp so leg never pops straight
      if ((loco.locoMode === 'stop' || loco.locoMode === 'pivot') && loco.speed > 1.8 && foot.side === loco.stopFootSide) {
        const skid = loco.locoMode === 'stop' ? 0.14 : 0.09;
        foot.plantX += loco.velocity.x * skid * dt;
        foot.plantZ += loco.velocity.z * skid * dt;
      }
      const rx = foot.plantX - loco.position.x;
      const rz = foot.plantZ - loco.position.z;
      const rDist = Math.hypot(rx, rz);
      const maxSpan = 0.52;
      if (rDist > maxSpan) {
        const pull = maxSpan / rDist;
        foot.plantX = loco.position.x + rx * pull;
        foot.plantZ = loco.position.z + rz * pull;
      }

      // Keep edge feet clamped safely on elevated platforms
      if (level && loco.position.y > 0.18 && loco.edgeInfo && loco.edgeInfo.weight > 0.08) {
        const cl = level.clampFootToLedge(foot.plantX, foot.plantZ, loco.position.x, loco.position.z, loco.position.y);
        if (cl.clamped) {
          foot.plantX = expDamp(foot.plantX, cl.x, 22, dt);
          foot.plantZ = expDamp(foot.plantZ, cl.z, 22, dt);
        }
      }

      // Keep planted foot on its anatomical side during sharp 180° slow/walk reversals (prevents leg crossing!)
      if (Math.abs(loco.yawRate) > 2.2) {
        const latProj = (foot.plantX - loco.position.x) * leftX + (foot.plantZ - loco.position.z) * leftZ;
        const minLat = foot.side === 1 ? 0.02 : -0.02;
        if ((foot.side === 1 && latProj < minLat) || (foot.side === -1 && latProj > minLat)) {
          const fix = minLat - latProj;
          foot.plantX += leftX * fix * 0.45;
          foot.plantZ += leftZ * fix * 0.45;
        }
      }

      foot.worldX = foot.plantX;
      foot.worldZ = foot.plantZ;
      const plane = this._sampleFootPlane(level, foot, loco.position.y);
      foot.surfaceY = plane.surfaceY;
      foot.surfNx = plane.nx;
      foot.surfNy = plane.ny;
      foot.surfNz = plane.nz;

      const s = legPhase / Math.max(0.01, p.duty);
      sampleStanceFootRoll(s, p, _stanceRoll);

      // Blend foot roll softly during stop/slow walk
      const stopBrake = loco.locoMode === 'stop' && foot.side === loco.stopFootSide ? loco.modeIntensity : 0;
      const pitchOut = lerp(plane.slopePitch + _stanceRoll.pitch * moveBlend, plane.slopePitch - 0.18 * stopBrake, stopBrake * 0.7);
      const toeOut = lerp(_stanceRoll.toe * moveBlend, 0.14 * stopBrake, stopBrake * 0.7);

      foot.worldY = foot.surfaceY + RIG_CONFIG.ankleHeight + _stanceRoll.lift * moveBlend * (1 - stopBrake * 0.8);
      foot.pitch = expDamp(foot.pitch, pitchOut, 55, dt);
      foot.roll = expDamp(foot.roll, plane.slopeRoll, 24, dt);
      foot.toeBend = expDamp(foot.toeBend, toeOut, 44, dt);
      foot.contactWeight = s < 0.72 ? 1.0 : lerp(1.0, 0.25, (s - 0.72) / 0.28);
      foot.liftRatio = 0;
    } else {
      const u = clamp((legPhase - p.duty) / Math.max(0.01, 1 - p.duty), 0, 1);
      sampleSwingLeg(u, p, _swingSample);

      const scaleZ = lerp(0.35, 1.0, moveBlend);
      const relZ = _swingSample.z * scaleZ;
      const idealX = loco.position.x + leftX * (foot.side * p.stanceHalfWidth) + fwdX * relZ;
      const idealZ = loco.position.z + leftZ * (foot.side * p.stanceHalfWidth) + fwdZ * relZ;
      const groundY = level
        ? level.getGroundHeightAt(idealX, idealZ, refGroundY, 0.50, 0.02)
        : loco.groundHeight;
      const idealY = groundY + lerp(RIG_CONFIG.ankleHeight, _swingSample.y, moveBlend);

      if (foot.inStance) {
        // Leaving stance: store exact continuity offset so toe-off has ZERO pop!
        foot.offX = foot.worldX - idealX;
        foot.offY = foot.worldY - idealY;
        foot.offZ = foot.worldZ - idealZ;
        foot.inStance = false;
        foot.swinging = true;
        this.lastSteppedSide = foot.side;
      }

      const offDecay = Math.pow(1 - smoothstep(0.0, 0.42, u), 2);
      const targetX = idealX + foot.offX * offDecay;
      const targetZ = idealZ + foot.offZ * offDecay;
      const targetY = Math.max(groundY + RIG_CONFIG.ankleHeight * 0.92, idealY + foot.offY * offDecay);

      // Smoothly draw feet toward idle stance while decelerating below 0.55 m/s
      const settleMix = smoothstep(0.05, 0.55, loco.speed);
      foot.worldX = lerp(idleTargetX, targetX, settleMix);
      foot.worldZ = lerp(idleTargetZ, targetZ, settleMix);
      foot.worldY = targetY;
      foot.surfaceY = groundY;
      foot.targetX = idealX;
      foot.targetZ = idealZ;
      foot.targetY = groundY;
      foot.yaw = expDampAngle(foot.yaw, yaw, 18, dt);
      foot.pitch = expDamp(foot.pitch, _swingSample.pitch * moveBlend, 28, dt);
      foot.roll = expDamp(foot.roll, 0, 18, dt);
      foot.toeBend = expDamp(foot.toeBend, _swingSample.toe * moveBlend, 24, dt);
      foot.contactWeight = 0;
      foot.liftRatio = clamp((_swingSample.y - RIG_CONFIG.ankleHeight) / 0.36, 0, 1) * moveBlend;
    }
  }

  _syncFeetOnLanding(loco, level, stanceHalfWidth, impact = 0.4) {
    const yaw = loco.yawSpring.value;
    const leftX = Math.cos(yaw);
    const leftZ = -Math.sin(yaw);
    const fwdX = Math.sin(yaw);
    const fwdZ = Math.cos(yaw);
    const widenedHalf = stanceHalfWidth + impact * 0.08;
    const lead = clamp(loco.speed * 0.032 + impact * 0.05, 0.03, 0.24);

    // Sync phase cleanly to lead foot initial contact so running resumes seamlessly!
    this.gaitPhase = this.jumpLeadSide === 1 ? 0.02 : 0.52;

    const leadFoot = this.jumpLeadSide === 1 ? this.leftFoot : this.rightFoot;
    const trailFoot = this.jumpLeadSide === 1 ? this.rightFoot : this.leftFoot;

    for (const [f, mult] of [[leadFoot, 1], [trailFoot, -0.55]]) {
      f.swinging = false;
      f.inStance = mult > 0;
      f.offX = 0;
      f.offY = 0;
      f.offZ = 0;
      let fx = loco.position.x + leftX * (f.side * widenedHalf) + fwdX * lead * mult;
      let fz = loco.position.z + leftZ * (f.side * widenedHalf) + fwdZ * lead * mult;
      if (level && loco.position.y > 0.18) {
        const clamped = level.clampFootToLedge(fx, fz, loco.position.x, loco.position.z, loco.position.y);
        fx = clamped.x;
        fz = clamped.z;
      }
      f.worldX = fx;
      f.worldZ = fz;
      f.plantX = fx;
      f.plantZ = fz;
      f.yaw = yaw;
      const plane = this._sampleFootPlane(level, f, loco.position.y);
      f.surfaceY = plane.surfaceY;
      f.surfNx = plane.nx;
      f.surfNy = plane.ny;
      f.surfNz = plane.nz;
      f.worldY = plane.surfaceY + RIG_CONFIG.ankleHeight;
      f.pitch = plane.slopePitch + (mult > 0 ? -0.14 - impact * 0.06 : 0.10 + impact * 0.05);
      f.roll = plane.slopeRoll;
      f.toeBend = mult > 0 ? 0.16 * impact : -0.14 * impact;
    }
  }

  _solveArmWorldIK(suffix, targetWorld, poleWorld) {
    const bones = this.rig.bones;
    const shoulder = bones[`shoulder${suffix}`];
    const upperArm = bones[`upperArm${suffix}`];
    const forearm = bones[`forearm${suffix}`];

    shoulder.updateWorldMatrix(true, false);
    shoulder.getWorldPosition(_hipWorld);
    solveTwoBoneIK(
      _hipWorld,
      targetWorld,
      RIG_CONFIG.upperArmLength,
      RIG_CONFIG.forearmLength,
      poleWorld,
      _kneeWorld,
      _upperQuat,
      _lowerQuat,
      _clampedAnkleWorld
    );

    shoulder.getWorldQuaternion(_parentWorldQuat);
    _parentWorldQuat.invert();
    upperArm.quaternion.copy(_parentWorldQuat).multiply(_upperQuat);
    upperArm.updateWorldMatrix(true, false);

    upperArm.getWorldQuaternion(_parentWorldQuat);
    _parentWorldQuat.invert();
    forearm.quaternion.copy(_parentWorldQuat).multiply(_lowerQuat);
  }

  _solveLegWorldIK(suffix, targetWorld, footPitch, footYaw, footRoll, toeBend) {
    const poleYaw = footYaw + (suffix === 'L' ? 0.045 : -0.045);
    _poleWorld.set(Math.sin(poleYaw), 0.14, Math.cos(poleYaw)).normalize();
    this._solveLegWorldIKCustomPole(suffix, targetWorld, _poleWorld, footPitch, footYaw, footRoll, toeBend);
  }

  /**
   * STRICT FK HIERARCHICAL ROTATION-ONLY Two-Bone IK (P0-1):
   * thigh (child of hipSocket) -> shin (child of thigh) -> foot (child of shin) -> toe.
   * ZERO .position writes on thigh, shin, or foot! Segments can NEVER detach!
   */
  _solveLegWorldIKCustomPole(suffix, targetWorld, poleWorld, footPitch, footYaw, footRoll, toeBend) {
    const bones = this.rig.bones;
    const hipSocket = bones[`hipSocket${suffix}`];
    const thigh = bones[`thigh${suffix}`];
    const shin = bones[`shin${suffix}`];
    const footBone = bones[`foot${suffix}`];
    const toeBone = bones[`toe${suffix}`];

    hipSocket.updateWorldMatrix(true, false);
    hipSocket.getWorldPosition(_hipWorld);

    solveTwoBoneIK(
      _hipWorld,
      targetWorld,
      RIG_CONFIG.thighLength,
      RIG_CONFIG.shinLength,
      poleWorld,
      _kneeWorld,
      _upperQuat,
      _lowerQuat,
      _clampedAnkleWorld
    );

    hipSocket.getWorldQuaternion(_parentWorldQuat);
    _parentWorldQuat.invert();
    thigh.quaternion.copy(_parentWorldQuat).multiply(_upperQuat);
    thigh.updateWorldMatrix(true, false);

    thigh.getWorldQuaternion(_parentWorldQuat);
    _parentWorldQuat.invert();
    shin.quaternion.copy(_parentWorldQuat).multiply(_lowerQuat);
    shin.updateWorldMatrix(true, false);

    _eulerTmp.set(footPitch, footYaw, footRoll, 'YXZ');
    _footQuat.setFromEuler(_eulerTmp);
    shin.getWorldQuaternion(_parentWorldQuat);
    _parentWorldQuat.invert();
    footBone.quaternion.copy(_parentWorldQuat).multiply(_footQuat);
    toeBone.rotation.set(toeBend, 0, 0);
  }

  /**
   * Anatomical neck/head Look-At with strict human clamps (P0-2):
   * Pitch clamped strictly within [-45° upward (-0.785 rad), +35° downward (+0.611 rad)]
   * Yaw clamped within ±70° (±1.222 rad).
   */
  _applyNeckHeadLookAt(targetWorld) {
    const c = LOCOMOTION_CONFIG;
    const chest = this.rig.bones.chest;
    const neck = this.rig.bones.neck;
    const head = this.rig.bones.head;

    chest.updateWorldMatrix(true, false);
    neck.getWorldPosition(_headPos);
    chest.getWorldQuaternion(_chestQuatInv).invert();

    _toLook.subVectors(targetWorld, _headPos);
    if (_toLook.lengthSq() < 1e-5) {
      neck.rotation.set(0, 0, 0);
      head.rotation.set(0, 0, 0);
      return;
    }
    _toLook.applyQuaternion(_chestQuatInv).normalize();

    const yaw = clamp(Math.atan2(_toLook.x, _toLook.z), -c.neckYawMax, c.neckYawMax);
    const horiz = Math.hypot(_toLook.x, _toLook.z);
    // Right-handed +Z forward: +rotation.x looks DOWN (-Y), -rotation.x looks UP (+Y)
    const rawPitch = -Math.atan2(_toLook.y, Math.max(0.05, horiz));
    const totalPitch = clamp(rawPitch, c.neckPitchUpMax, c.neckPitchDownMax);

    neck.rotation.order = 'YXZ';
    head.rotation.order = 'YXZ';
    neck.rotation.set(totalPitch * 0.52, yaw * 0.48, 0);
    head.rotation.set(totalPitch * 0.48, yaw * 0.52, 0);
  }

  /**
   * Helper to snap a climbing/hanging foot to the actual vertical wall face (Section 5A).
   */
  _solveWallFootIK(suffix, level, wallX, wallZ, nx, nz, side, fy, poleWorld, yaw) {
    const leftX = -nz;
    const leftZ = nx;
    const rayOx = wallX + nx * 0.42 + leftX * (side * 0.19);
    const rayOz = wallZ + nz * 0.42 + leftZ * (side * 0.19);
    const hit = level ? level.raycastHorizontalWall(rayOx, fy, rayOz, -nx, -nz, 0.55) : null;
    const shoeOffset = 0.085;
    if (hit) {
      _targetWorld.set(hit.x + hit.nx * shoeOffset, fy, hit.z + hit.nz * shoeOffset);
    } else {
      _targetWorld.set(wallX + nx * shoeOffset + leftX * (side * 0.19), fy, wallZ + nz * shoeOffset + leftZ * (side * 0.19));
    }
    this._solveLegWorldIKCustomPole(suffix, _targetWorld, poleWorld, 0.30, yaw, 0, -0.32);
  }

  // ------------------------------------------------------------------
  // Dedicated Multi-Beat Traversal Animators (Sections 2, 4, 5)
  // ------------------------------------------------------------------

  /** Tier 2: Athletic Speed Vault (lateral whip + palm fulcrum) & Kong Two-Hand Dive Vault */
  _animateVault(loco, level) {
    const p = loco.parkour;
    const isKong = p.vaultStyle === 'kong';
    const t = clamp(loco.modeTimer / Math.max(0.01, loco.modeDuration), 0, 1);
    const yaw = loco.yawSpring.value;
    const root = this.rig.root;
    const h = p.handSide;
    const leftX = -p.nz;
    const leftZ = p.nx;
    const jolt = this.parkourJoltSpring.value;

    root.position.set(loco.position.x, loco.position.y, loco.position.z);
    root.quaternion.copy(loco.quaternion);
    root.updateMatrixWorld(true);

    if (isKong) {
      // --- KONG / TWO-HAND DIVE VAULT (sprint into solid waist-high box) ---
      const hipY = sampleCurve([
        [0.00, 0.86], [0.18, 0.68], [0.44, 0.72], [0.68, 0.80], [1.00, 0.86],
      ], t) + jolt * 0.05;
      const hipPitch = sampleCurve([
        [0.00, 0.34], [0.22, 0.86], [0.48, 0.74], [0.76, 0.42], [1.00, 0.26],
      ], t);
      const spinePitch = sampleCurve([
        [0.00, 0.30], [0.24, 0.56], [0.54, 0.32], [0.80, 0.24], [1.00, 0.18],
      ], t);

      this.rig.bones.hips.position.set(0, hipY, 0);
      this.rig.bones.hips.rotation.order = 'YXZ';
      this.rig.bones.hips.rotation.set(hipPitch, 0, 0);
      this.rig.bones.spine.rotation.order = 'YXZ';
      this.rig.bones.spine.rotation.set(spinePitch * 0.55, 0, 0);
      this.rig.bones.chest.rotation.order = 'YXZ';
      this.rig.bones.chest.rotation.set(spinePitch * 0.45, 0, 0);
      root.updateMatrixWorld(true);

      _lookWorld.set(p.landX - p.nx * 1.8, p.topY + 0.35, p.landZ - p.nz * 1.8);
      this._applyNeckHeadLookAt(_lookWorld);

      // Twin palms lock dead-still onto box front lip [0.14..0.54], then snap push downward
      const armPole = _poleWorld.set(p.nx * 0.72, -0.32, p.nz * 0.72).normalize();
      const palmBlend = t < 0.15
        ? smoothstep(0.0, 0.15, t)
        : t > 0.52
          ? 1 - smoothstep(0.52, 0.72, t)
          : 1;
      for (const [sfx, s] of [['L', 1], ['R', -1]]) {
        const hx = p.wallX - p.nx * 0.16 + leftX * (s * 0.26);
        const hz = p.wallZ - p.nz * 0.16 + leftZ * (s * 0.26);
        const surf = level ? level.sampleLedgeSurface(hx, hz, p.topY) : { y: p.topY };
        if (palmBlend > 0.08) {
          _targetWorld.set(hx, surf.y + 0.045 + (1 - palmBlend) * 0.20, hz);
          this._solveArmWorldIK(sfx, _targetWorld, armPole);
          const wristSnap = t < 0.46 ? -0.78 * palmBlend : lerp(-0.78, 0.28, (t - 0.46) / 0.26);
          this.rig.bones[`hand${sfx}`].rotation.set(wristSnap, 0, 0);
        } else {
          const u = this.rig.bones[`upperArm${sfx}`];
          u.rotation.order = 'ZYX';
          u.rotation.set(t < 0.2 ? -1.15 : -0.45, 0, s * 0.18);
          this.rig.bones[`forearm${sfx}`].rotation.set(t < 0.2 ? -0.65 : -1.25, 0, 0);
          this.rig.bones[`hand${sfx}`].rotation.set(-0.08, 0, 0);
        }
      }

      // Tight knee tuck straight BETWEEN the arms -> athletic landing split!
      root.updateMatrixWorld(true);
      const leadSfx = h === 1 ? 'L' : 'R';
      const trailSfx = h === 1 ? 'R' : 'L';
      const kneePole = _poleL.set(0, 0.28, 0.96).applyQuaternion(root.quaternion).normalize();
      const leadZ = sampleCurve([[0.0, 0.20], [0.22, -0.30], [0.50, 0.24], [0.76, 0.34], [1.0, 0.22]], t);
      const leadY = sampleCurve([[0.0, 0.14], [0.22, 0.56], [0.48, 0.68], [0.74, 0.36], [1.0, 0.09]], t);
      _targetWorld.set(h * 0.11, leadY, leadZ);
      root.localToWorld(_targetWorld);
      this._solveLegWorldIKCustomPole(leadSfx, _targetWorld, kneePole, lerp(0.55, -0.04, t), yaw, 0, 0);

      const trailZ = sampleCurve([[0.0, -0.26], [0.24, -0.40], [0.54, 0.12], [0.80, 0.06], [1.0, -0.22]], t);
      const trailY = sampleCurve([[0.0, 0.12], [0.24, 0.58], [0.52, 0.64], [0.78, 0.34], [1.0, 0.16]], t);
      _targetWorld.set(-h * 0.11, trailY, trailZ);
      root.localToWorld(_targetWorld);
      this._solveLegWorldIKCustomPole(trailSfx, _targetWorld, kneePole, lerp(0.62, 0.28, t), yaw, 0, 0);
    } else {
      // --- SPEED VAULT (single-hand fulcrum + lateral parallel whip + sprint split touchdown) ---
      const hipY = sampleCurve([
        [0.00, 0.86], [0.16, 0.62], [0.44, 0.62], [0.74, 0.80], [1.00, 0.86],
      ], t) + jolt * 0.04;
      const hipPitch = sampleCurve([
        [0.00, 0.24], [0.20, 0.56], [0.48, 0.60], [0.76, 0.36], [1.00, 0.22],
      ], t);
      const hipRoll = -h * sampleCurve([
        [0.00, 0.0], [0.18, 0.56], [0.46, 0.92], [0.70, 0.46], [1.00, 0.04],
      ], t);
      const hipYaw = -h * sampleCurve([
        [0.00, 0.0], [0.24, 0.30], [0.52, 0.24], [0.84, 0.04], [1.00, 0.0],
      ], t);
      const sideDir = -h;

      this.rig.bones.hips.position.set(sideDir * sampleCurve([[0, 0], [0.44, 0.12], [1, 0]], t), hipY, 0);
      this.rig.bones.hips.rotation.order = 'YXZ';
      this.rig.bones.hips.rotation.set(hipPitch, hipYaw, hipRoll);
      this.rig.bones.spine.rotation.order = 'YXZ';
      this.rig.bones.spine.rotation.set(0.18, h * 0.14, -hipRoll * 0.22);
      this.rig.bones.chest.rotation.order = 'YXZ';
      this.rig.bones.chest.rotation.set(0.16, h * 0.16, -hipRoll * 0.16);
      root.updateMatrixWorld(true);

      _lookWorld.set(p.landX - p.nx * 1.8, p.topY + 0.25, p.landZ - p.nz * 1.8);
      this._applyNeckHeadLookAt(_lookWorld);

      const plantSuffix = h === 1 ? 'L' : 'R';
      const freeSuffix = h === 1 ? 'R' : 'L';
      const plantBlend = t < 0.14
        ? smoothstep(0.0, 0.14, t)
        : t > 0.50
          ? 1 - smoothstep(0.50, 0.70, t)
          : 1;

      const handSurf = level ? level.sampleLedgeSurface(p.handAnchorX, p.handAnchorZ, p.topY) : { y: p.topY };
      const armPole = _poleWorld.set(p.nx * 0.65, -0.28, p.nz * 0.65).normalize();
      if (plantBlend > 0.06) {
        _targetWorld.set(p.handAnchorX, handSurf.y + 0.045 + (1 - plantBlend) * 0.22, p.handAnchorZ);
        this._solveArmWorldIK(plantSuffix, _targetWorld, armPole);
        const wristFlick = t < 0.44 ? -0.76 * plantBlend : lerp(-0.76, 0.26, (t - 0.44) / 0.24);
        this.rig.bones[`hand${plantSuffix}`].rotation.set(wristFlick, 0, 0);
      } else {
        const upper = this.rig.bones[`upperArm${plantSuffix}`];
        upper.rotation.order = 'ZYX';
        upper.rotation.set(t < 0.2 ? -0.72 : -0.35, 0, h * 0.22);
        this.rig.bones[`forearm${plantSuffix}`].rotation.set(-1.12, 0, 0);
        this.rig.bones[`hand${plantSuffix}`].rotation.set(-0.08, 0, 0);
      }

      // Free arm sweeps proudly UP/OUT/FORWARD via world-space IK counterbalance (zero rail dip!)
      const armFlare = sampleCurve([[0, 0.0], [0.22, 0.92], [0.54, 1.0], [0.84, 0.28], [1.0, 0.0]], t);
      if (armFlare > 0.08) {
        const freeSh = this.rig.bones[`shoulder${freeSuffix}`];
        freeSh.getWorldPosition(_hipWorld);
        const targetFreeX = _hipWorld.x + leftX * (sideDir * lerp(0.14, 0.44, armFlare)) - p.nx * lerp(0.12, 0.26, armFlare);
        const targetFreeZ = _hipWorld.z + leftZ * (sideDir * lerp(0.14, 0.44, armFlare)) - p.nz * lerp(0.12, 0.26, armFlare);
        const targetFreeY = Math.max(p.topY + 0.38 * armFlare, _hipWorld.y + lerp(-0.18, 0.16, armFlare));
        const freePole = _poleL.set(leftX * sideDir * 0.85, 0.35, leftZ * sideDir * 0.85).normalize();
        this._solveArmWorldIK(freeSuffix, _targetWorld.set(targetFreeX, targetFreeY, targetFreeZ), freePole);
        this.rig.bones[`hand${freeSuffix}`].rotation.set(-0.12, 0, 0);
      } else {
        const freeUpper = this.rig.bones[`upperArm${freeSuffix}`];
        freeUpper.rotation.order = 'ZYX';
        freeUpper.rotation.set(-0.36, 0, sideDir * 0.16);
        this.rig.bones[`forearm${freeSuffix}`].rotation.set(-1.18, 0, 0);
        this.rig.bones[`hand${freeSuffix}`].rotation.set(-0.08, 0, 0);
      }

      // Lateral tucked leg whip with knee pole aligned OUTWARD along sideDir (zero twisting / barrier clipping!)
      root.updateMatrixWorld(true);
      const latWhip = Math.sin(clamp((t - 0.08) / 0.68, 0, 1) * Math.PI);
      const poleSide = _poleL.set(sideDir * 0.72 * latWhip, 0.22 + 0.24 * latWhip, lerp(0.95, 0.54, latWhip)).applyQuaternion(root.quaternion).normalize();

      const leadSfx = sideDir === 1 ? 'L' : 'R';
      const trailSfx = sideDir === 1 ? 'R' : 'L';
      const leadX = sideDir * sampleCurve([[0, 0.08], [0.20, 0.34], [0.44, 0.56], [0.72, 0.26], [1.0, 0.06]], t);
      const leadY = sampleCurve([[0, 0.12], [0.20, 0.66], [0.44, 0.82], [0.68, 0.60], [0.84, 0.28], [1.0, 0.09]], t);
      const leadZ = sampleCurve([[0, 0.22], [0.42, 0.16], [0.76, 0.28], [1.0, 0.22]], t);
      _targetWorld.set(leadX, leadY, leadZ);
      root.localToWorld(_targetWorld);
      this._solveLegWorldIKCustomPole(leadSfx, _targetWorld, poleSide, lerp(0.32, -0.02, t), yaw, 0, 0);

      const trailX = sideDir * sampleCurve([[0, -0.08], [0.26, 0.26], [0.50, 0.50], [0.74, 0.18], [1.0, -0.06]], t);
      const trailY = sampleCurve([[0, 0.10], [0.24, 0.64], [0.48, 0.82], [0.68, 0.62], [0.84, 0.28], [1.0, 0.18]], t);
      const trailZ = sampleCurve([[0, -0.22], [0.46, 0.04], [0.78, -0.08], [1.0, -0.24]], t);
      _targetWorld.set(trailX, trailY, trailZ);
      root.localToWorld(_targetWorld);
      this._solveLegWorldIKCustomPole(trailSfx, _targetWorld, poleSide, lerp(0.45, 0.36, t), yaw, 0, 0);
    }

    if (this.rig.contactShadow) {
      const dist = loco.distanceToGround;
      this.rig.contactShadow.position.y = -dist + 0.008;
      this.rig.contactShadow.scale.setScalar(clamp(1.0 - dist * 0.22, 0.45, 1.0));
      this.rig.contactShadow.material.opacity = clamp(1.0 - dist * 0.34, 0.22, 0.9);
    }
  }

  /** Tiers 3–6: Shared helper dispatching distinct biomechanics per ledge tier */
  _animateLedgeTraversal(loco, level) {
    const p = loco.parkour;
    const t = p.startFromClimb
      ? lerp(0.32, 1.0, clamp(loco.modeTimer / Math.max(0.01, loco.modeDuration * 0.68), 0, 1))
      : clamp(loco.modeTimer / Math.max(0.01, loco.modeDuration), 0, 1);

    const yaw = loco.yawSpring.value;
    const root = this.rig.root;
    const jolt = this.parkourJoltSpring.value;
    const side = p.handSide || 1;
    const leftX = -p.nz;
    const leftZ = p.nx;

    root.position.set(loco.position.x, loco.position.y, loco.position.z);
    root.quaternion.copy(loco.quaternion);
    root.updateMatrixWorld(true);

    // Tier-specific torso/hip profiles — exits cleanly at 0.82–0.86m into our tall LocomotionGait sprint!
    let hipY = 0.88;
    let hipPitch = 0.12;
    let hipRoll = 0;
    let spinePitch = 0.15;
    let hipSway = 0;

    if (p.tier === 'lowMantle') {
      hipY = sampleCurve([[0.0, 0.86], [0.22, 0.78], [0.58, 0.76], [0.78, 0.80], [1.0, 0.86]], t) + jolt * 0.06;
      hipPitch = sampleCurve([[0.0, 0.22], [0.35, 0.38], [0.68, 0.36], [1.0, 0.26]], t);
      spinePitch = sampleCurve([[0.0, 0.20], [0.35, 0.38], [0.68, 0.38], [1.0, 0.28]], t);
      hipSway = side * sampleCurve([[0, 0], [0.45, 0.05], [1, 0]], t);
    } else if (p.tier === 'forearmSlam') {
      hipY = sampleCurve([[0.0, 0.88], [0.14, 0.82], [0.34, 0.86], [0.58, 0.80], [0.76, 0.80], [1.0, 0.86]], t) + jolt * 0.10;
      hipPitch = sampleCurve([[0.0, 0.14], [0.16, 0.32], [0.42, 0.20], [0.66, 0.36], [1.0, 0.26]], t);
      spinePitch = sampleCurve([[0.0, 0.18], [0.16, 0.38], [0.44, 0.26], [0.68, 0.38], [1.0, 0.28]], t);
      hipRoll = side * sampleCurve([[0, 0], [0.52, 0.10], [0.76, -0.06], [1, 0]], t);
    } else if (p.tier === 'midCatch') {
      hipY = sampleCurve([[0.0, 0.88], [0.20, 0.84], [0.52, 0.82], [0.74, 0.80], [1.0, 0.86]], t) + jolt * 0.08;
      hipPitch = sampleCurve([[0.0, 0.04], [0.32, 0.22], [0.65, 0.36], [1.0, 0.24]], t);
      spinePitch = sampleCurve([[0.0, 0.06], [0.34, 0.24], [0.65, 0.38], [1.0, 0.26]], t);
      hipSway = side * sampleCurve([[0, 0], [0.38, -0.045], [0.68, 0.05], [1, 0]], t);
    } else {
      hipY = sampleCurve([[0.0, 0.90], [0.18, 0.88], [0.36, 0.86], [0.64, 0.82], [0.80, 0.80], [1.0, 0.86]], t) + jolt * 0.10;
      hipPitch = sampleCurve([[0.0, -0.06], [0.22, -0.06], [0.48, 0.20], [0.72, 0.34], [1.0, 0.24]], t);
      spinePitch = sampleCurve([[0.0, -0.04], [0.24, -0.04], [0.50, 0.24], [0.74, 0.36], [1.0, 0.26]], t);
      hipSway = side * sampleCurve([[0, 0], [0.48, 0.04], [0.70, -0.04], [1, 0]], t);
    }

    this.rig.bones.hips.position.set(hipSway, hipY, 0);
    this.rig.bones.hips.rotation.order = 'YXZ';
    this.rig.bones.hips.rotation.set(hipPitch, 0, hipRoll);
    this.rig.bones.spine.rotation.set(spinePitch * 0.54, 0, -hipRoll * 0.35);
    this.rig.bones.chest.rotation.set(spinePitch * 0.46, 0, -hipRoll * 0.25);
    root.updateMatrixWorld(true);

    // P0-2: Damped anatomical Look-At targeting surface ahead of the edge!
    _lookWorld.set(
      p.ledgeX - p.nx * 0.40,
      p.topY + 0.25,
      p.ledgeZ - p.nz * 0.40
    );
    this._applyNeckHeadLookAt(_lookWorld);

    // Ledge-Hand IK (snaps palms/forearms directly onto probed ledge surface heights!)
    const palmPole = _poleWorld.set(p.nx * 0.78, -0.25, p.nz * 0.78).normalize();
    const releaseAll = smoothstep(0.76, 0.94, t);
    for (const [suffix, s] of [['L', 1], ['R', -1]]) {
      const stagger = p.tier === 'lowMantle' ? (s === side ? 0.0 : 0.08)
        : p.tier === 'midCatch' ? (s === side ? -0.05 : 0.06)
        : (s === side ? 0.0 : 0.05);
      const localRel = smoothstep(0.74 + stagger, 0.92 + stagger, t);
      const latOff = s * (p.tier === 'forearmSlam' ? 0.29 : 0.24);
      const slideIn = p.tier === 'forearmSlam'
        ? lerp(0.24, 0.14, smoothstep(0.45, 0.72, t))
        : smoothstep(0.42 + stagger, 0.68 + stagger, t) * 0.16;
      const hx = p.wallX - p.nx * (0.06 + slideIn) + leftX * latOff;
      const hz = p.wallZ - p.nz * (0.06 + slideIn) + leftZ * latOff;
      const surf = level ? level.sampleLedgeSurface(hx, hz, p.topY) : { y: p.topY };
      const hy = surf.y + 0.045 + localRel * 0.22;

      if (releaseAll < 0.92) {
        this._solveArmWorldIK(suffix, _targetWorld.set(hx, hy, hz), palmPole);
        const wristAngle = p.tier === 'forearmSlam' && t < 0.45 ? -1.15 : lerp(-0.22, -0.92, slideIn / 0.18);
        this.rig.bones[`hand${suffix}`].rotation.set(wristAngle, 0, 0);
      } else {
        const u = this.rig.bones[`upperArm${suffix}`];
        u.rotation.order = 'ZYX';
        u.rotation.set(-0.35, 0, s * 0.14);
        this.rig.bones[`forearm${suffix}`].rotation.set(-0.85, 0, 0);
        this.rig.bones[`hand${suffix}`].rotation.set(-0.08, 0, 0);
      }
    }

    // Leg choreography: wall-contact foot IK during rise -> Foot IK glued to topY on final 30% (P1-2!)
    const onRoof = smoothstep(0.65, 0.74, t);
    const frogLeft = _poleL.set(-p.nx * 0.35 + leftX * 0.90, 0.22, -p.nz * 0.35 + leftZ * 0.90).normalize();
    const poleL = frogLeft;
    const poleR = _poleR.set(-p.nx * 0.35 - leftX * 0.90, 0.22, -p.nz * 0.35 - leftZ * 0.90).normalize();

    if (onRoof > 0.2) {
      // P1-2: Re-engage exact topY Foot IK during final 30% so zero levitation gap!
      for (const [suffix, s] of [['L', 1], ['R', -1]]) {
        const isLead = s === side;
        const stepFwd = isLead ? sampleCurve([[0.65, -0.02], [0.80, 0.18], [1.0, 0.14]], t) : sampleCurve([[0.65, -0.18], [0.88, 0.04], [1.0, -0.12]], t);
        const straddle = p.tier === 'forearmSlam' ? sampleCurve([[0.65, 0.44], [0.80, 0.36], [1.0, 0.12]], t) : 0.12;
        const footWorldX = loco.position.x + leftX * (s * straddle) - p.nx * stepFwd;
        const footWorldZ = loco.position.z + leftZ * (s * straddle) - p.nz * stepFwd;
        const footGroundY = level ? level.getGroundHeightAt(footWorldX, footWorldZ, p.topY + 0.2, 0.35, 0.05) : p.topY;
        const liftClear = !isLead ? Math.sin(clamp((t - 0.65) / 0.28, 0, 1) * Math.PI) * 0.20 : 0;
        const targetY = lerp(Math.max(p.topY, footGroundY) + RIG_CONFIG.ankleHeight + liftClear, p.topY + RIG_CONFIG.ankleHeight + liftClear, 0.85);
        this._solveLegWorldIK(suffix, _targetWorld.set(footWorldX, targetY, footWorldZ), 0, yaw, 0, 0);
      }
    } else if (p.tier === 'overheadHang' || p.tier === 'midCatch') {
      // Wall-foot friction scramble steps actively pressing against concrete face!
      const scrPhase = t * (p.tier === 'overheadHang' ? 2.4 : 1.4);
      const wL = climbStepWave(scrPhase);
      const wR = climbStepWave(scrPhase + 0.5);
      const fyL = Math.max(0.18, loco.position.y + 0.18 + wL.pos * 0.24 + (side === 1 && p.tier === 'midCatch' ? 0.18 : 0));
      const fyR = Math.max(0.18, loco.position.y + 0.18 + wR.pos * 0.24 + (side === -1 && p.tier === 'midCatch' ? 0.18 : 0));
      this._solveWallFootIK('L', level, p.wallX, p.wallZ, p.nx, p.nz, 1, fyL, poleL, yaw);
      this._solveWallFootIK('R', level, p.wallX, p.wallZ, p.nx, p.nz, -1, fyR, poleR, yaw);
    } else if (p.tier === 'forearmSlam') {
      // Shock-dangle slap -> wall kick -> wide lateral leg straddle (~60° abduction)
      const kick = Math.sin(clamp((t - 0.22) / 0.35, 0, 1) * Math.PI) * 0.16;
      const straddleOut = smoothstep(0.45, 0.65, t) * 0.32;
      for (const [suffix, s, pole] of [['L', 1, poleL], ['R', -1, poleR]]) {
        const fy = Math.max(0.16, loco.position.y + 0.16 + kick + (s === side ? 0.10 : 0));
        const rayOx = p.wallX + p.nx * 0.44 + leftX * (s * (0.20 + straddleOut));
        const rayOz = p.wallZ + p.nz * 0.44 + leftZ * (s * (0.20 + straddleOut));
        const hit = level ? level.raycastHorizontalWall(rayOx, fy, rayOz, -p.nx, -p.nz, 0.55) : null;
        if (hit && straddleOut < 0.18) {
          _targetWorld.set(hit.x + hit.nx * 0.085, fy, hit.z + hit.nz * 0.085);
        } else {
          _targetWorld.set(rayOx - p.nx * 0.30, fy, rayOz - p.nz * 0.30);
        }
        this._solveLegWorldIKCustomPole(suffix, _targetWorld, pole, 0.32, yaw, 0, -0.3);
      }
    } else {
      // lowMantle: immediate high knee (>100°) driving straight toward top lip!
      for (const [suffix, s] of [['L', 1], ['R', -1]]) {
        const isLead = s === side;
        const localY = isLead ? sampleCurve([[0, 0.18], [0.45, 0.48], [0.65, 0.44]], t) : sampleCurve([[0, 0.06], [0.65, 0.22]], t);
        const localZ = isLead ? sampleCurve([[0, 0.04], [0.55, 0.28], [0.65, 0.26]], t) : sampleCurve([[0, -0.14], [0.65, 0.06]], t);
        _targetWorld.set(s * 0.14, localY, localZ);
        root.localToWorld(_targetWorld);
        this._solveLegWorldIK(suffix, _targetWorld, 0.14, yaw, 0, 0);
      }
    }

    if (this.rig.contactShadow) {
      this.rig.contactShadow.position.y = 0.008;
      this.rig.contactShadow.scale.setScalar(1.0);
      this.rig.contactShadow.material.opacity = onRoof * 0.92;
    }
  }

  /** Vertical wall climb with real horizontal Wall-Contact Foot IK rays & clamped head look-at */
  _animateClimb(loco, level) {
    const p = loco.parkour;
    const yaw = loco.yawSpring.value;
    const root = this.rig.root;

    root.position.set(loco.position.x, loco.position.y, loco.position.z);
    root.quaternion.copy(loco.quaternion);
    root.updateMatrixWorld(true);

    const handL = climbStepWave(loco.climbPhase);
    const handR = climbStepWave(loco.climbPhase + 0.5);
    const footL = climbStepWave(loco.climbPhase + 0.5);
    const footR = climbStepWave(loco.climbPhase);

    const sway = (handL.pos - handR.pos) * -0.028;
    const effortBob = (handL.lift + handR.lift) * 0.030;

    this.rig.bones.hips.position.set(sway, 0.90 + effortBob, 0);
    this.rig.bones.hips.rotation.order = 'YXZ';
    this.rig.bones.hips.rotation.set(-0.06, (handL.pos - handR.pos) * 0.06, sway * 0.8);
    this.rig.bones.spine.rotation.set(-0.04, -(handL.pos - handR.pos) * 0.05, -sway * 0.5);
    this.rig.bones.chest.rotation.set(-0.06, -(handL.pos - handR.pos) * 0.04, 0);
    root.updateMatrixWorld(true);

    // P0-2: Look upward toward the ledge edge (strictly clamped within -45°..+35°!)
    _lookWorld.set(
      p.wallX - p.nx * 0.35,
      Math.min(p.topY + 0.25, loco.position.y + 2.05),
      p.wallZ - p.nz * 0.35
    );
    this._applyNeckHeadLookAt(_lookWorld);

    const leftX = -p.nz;
    const leftZ = p.nx;
    const faceOffX = p.wallX + p.nx * 0.095;
    const faceOffZ = p.wallZ + p.nz * 0.095;
    const poleArm = _poleWorld.set(p.nx * 0.85, -0.35, p.nz * 0.85).normalize();

    for (const [suffix, side, w] of [['L', 1, handL], ['R', -1, handR]]) {
      const lift = w.lift * 0.14;
      const hx = faceOffX + p.nx * lift + leftX * (side * 0.24);
      const hz = faceOffZ + p.nz * lift + leftZ * (side * 0.24);
      const hy = Math.min(p.topY + 0.04, loco.position.y + 1.48 + w.pos * 0.24);
      this._solveArmWorldIK(suffix, _targetWorld.set(hx, hy, hz), poleArm);
      this.rig.bones[`hand${suffix}`].rotation.set(-0.25, 0, 0);
    }

    const poleL = _poleL.set(-p.nx * 0.30 + leftX * 0.92, 0.24, -p.nz * 0.30 + leftZ * 0.92).normalize();
    const poleR = _poleR.set(-p.nx * 0.30 - leftX * 0.92, 0.24, -p.nz * 0.30 - leftZ * 0.92).normalize();
    this._solveWallFootIK('L', level, p.wallX, p.wallZ, p.nx, p.nz, 1, Math.max(0.16, loco.position.y + 0.30 + footL.pos * 0.24), poleL, yaw);
    this._solveWallFootIK('R', level, p.wallX, p.wallZ, p.nx, p.nz, -1, Math.max(0.16, loco.position.y + 0.30 + footR.pos * 0.24), poleR, yaw);

    if (this.rig.contactShadow) {
      this.rig.contactShadow.material.opacity = 0.0;
    }
  }

  /** Horizontal Wall Run (PDF Priority 3): lean away from wall normal, ray-snapped angled stride soles, dynamic arm pump */
  _animateWallRun(loco, level) {
    const wr = loco.wallRun;
    const yaw = loco.yawSpring.value;
    const root = this.rig.root;
    const ph = loco.wallRunPhase;

    root.position.set(loco.position.x, loco.position.y, loco.position.z);
    root.quaternion.copy(loco.quaternion);
    root.updateMatrixWorld(true);

    const bob = Math.sin(ph * TWO_PI * 2) * 0.032;
    const leanAway = wr.wallSide * -0.32; // positive Z tilts head away from left wall
    const swing = Math.sin(ph * TWO_PI);

    this.rig.bones.hips.position.set(wr.wallSide * -0.05, 0.88 + bob, 0);
    this.rig.bones.hips.rotation.order = 'YXZ';
    this.rig.bones.hips.rotation.set(0.18, swing * 0.14, leanAway * 0.65);
    this.rig.bones.spine.rotation.order = 'YXZ';
    this.rig.bones.spine.rotation.set(0.16, -swing * 0.16, leanAway * 0.35);
    this.rig.bones.chest.rotation.order = 'YXZ';
    this.rig.bones.chest.rotation.set(0.14, -swing * 0.18, leanAway * 0.20);
    root.updateMatrixWorld(true);

    // Look ahead along wall tangent
    _lookWorld.set(
      loco.position.x + wr.tx * 2.4 + wr.nx * 0.25,
      loco.position.y + 1.62,
      loco.position.z + wr.tz * 2.4 + wr.nz * 0.25
    );
    this._applyNeckHeadLookAt(_lookWorld);

    // Arms: vigorous sprint drive with outer arm flared slightly wider for wall-run balance
    const outerIsRight = wr.wallSide === -1;
    const armL = this.rig.bones.upperArmL;
    const armR = this.rig.bones.upperArmR;
    armL.rotation.order = 'ZYX';
    armR.rotation.order = 'ZYX';
    armL.rotation.set(swing * 0.85 - 0.15, -0.08, outerIsRight ? 0.14 : 0.42);
    armR.rotation.set(-swing * 0.85 - 0.15, 0.08, outerIsRight ? -0.42 : -0.14);
    this.rig.bones.forearmL.rotation.set(-1.45 - swing * 0.22, 0, -0.05);
    this.rig.bones.forearmR.rotation.set(-1.45 + swing * 0.22, 0, 0.05);
    this.rig.bones.handL.rotation.set(-0.08, 0, 0);
    this.rig.bones.handR.rotation.set(-0.08, 0, 0);

    // Legs: angled wall-stride soles ray-snapped straight onto vertical wall face
    const wL = climbStepWave(ph);
    const wR = climbStepWave(ph + 0.5);
    const poleL = _poleL.set(wr.nx * 0.65 + wr.tx * 0.55, 0.25, wr.nz * 0.65 + wr.tz * 0.55).normalize();
    const poleR = _poleR.set(wr.nx * 0.65 + wr.tx * 0.55, 0.25, wr.nz * 0.65 + wr.tz * 0.55).normalize();

    const footConfigs = [
      ['L', 1, wL, poleL],
      ['R', -1, wR, poleR],
    ];
    for (let i = 0; i < 2; i++) {
      const [suffix, side, w, pole] = footConfigs[i];
      const stride = w.pos * 0.38;
      const fy = loco.position.y + 0.18 + w.lift * 0.18 + (side === (outerIsRight ? -1 : 1) ? -0.05 : 0.05);
      const rx = loco.position.x + wr.tx * stride;
      const rz = loco.position.z + wr.tz * stride;
      const hit = level ? level.raycastHorizontalWall(rx, fy, rz, -wr.nx, -wr.nz, 0.78) : null;
      const offOut = 0.085 + w.lift * 0.15 + (side === (outerIsRight ? -1 : 1) ? 0.06 : 0.0);
      if (hit) {
        _targetWorld.set(hit.x + hit.nx * offOut, fy, hit.z + hit.nz * offOut);
      } else {
        _targetWorld.set(rx - wr.nx * (0.28 - offOut), fy, rz - wr.nz * (0.28 - offOut));
      }
      this._solveLegWorldIKCustomPole(suffix, _targetWorld, pole, 0.22 - w.pos * 0.26, yaw, leanAway * 0.9, -0.18);
    }

    if (this.rig.contactShadow) {
      const dist = loco.distanceToGround;
      this.rig.contactShadow.position.y = -dist + 0.008;
      this.rig.contactShadow.scale.setScalar(clamp(1.0 - dist * 0.22, 0.35, 0.95));
      this.rig.contactShadow.material.opacity = clamp(0.75 - dist * 0.28, 0.10, 0.75);
    }
  }

  _updateGaitPhase(dt, loco, params) {
    if (params.cadence > 0.05 && loco.isGrounded) {
      const targetCycleFreq = params.cadence * 0.5;
      this.gaitPhase = (this.gaitPhase + targetCycleFreq * dt) % 1;

      let phaseHint = null;
      if (this.leftFoot.swinging) phaseHint = 0.25 + (this.leftFoot.swingTime / this.leftFoot.swingDuration) * 0.48;
      else if (this.rightFoot.swinging) phaseHint = (0.75 + (this.rightFoot.swingTime / this.rightFoot.swingDuration) * 0.48) % 1;
      if (phaseHint !== null) {
        let diff = phaseHint - this.gaitPhase;
        if (diff > 0.5) diff -= 1;
        if (diff < -0.5) diff += 1;
        this.gaitPhase = (this.gaitPhase + diff * (1 - Math.exp(-9.5 * dt)) + 1) % 1;
      }
    }
  }

  /**
   * Dead Blending post-pass (Holden 2023 / UE 5.3+):
   * Continuously tracks displayed pose angular/linear velocity and extrapolates smoothly
   * across rapid re-interruptions with hemisphere-tracked quaternion slerp (P0-1 safe!).
   */
  _applyPoseFade(dt) {
    this.deadBlender.update(dt);
  }

  update(dt, loco, level) {
    this.idleTime += dt;

    // Trigger Dead Blending on mode switches involving parkour, wallRun, or ragdoll
    if (this._lastMode !== loco.locoMode) {
      if (isAnyParkourMode(this._lastMode) || isAnyParkourMode(loco.locoMode)) {
        const cfg = TRAVERSAL_CONFIG[loco.locoMode] || TRAVERSAL_CONFIG[this._lastMode];
        const blendDur = this._lastMode === 'ragdoll' || loco.locoMode === 'ragdoll'
          ? 0.28
          : loco.locoMode === 'wallRun' || this._lastMode === 'wallRun'
            ? 0.16
            : (cfg && cfg.blendSec ? cfg.blendSec : 0.22);
        this.deadBlender.triggerTransition(blendDur);
        // When exiting ground push-up back into standing/running, sync feet cleanly under hips
        if (this._lastMode === 'ragdoll' && loco.isGrounded) {
          const gp = evaluateGaitParams(loco.speed, loco.walkWeight, loco.runWeight, loco.sprintWeight, _gaitParams);
          this._syncFeetOnLanding(loco, level, gp.stanceHalfWidth, 0.30);
        }
      }
      this._lastMode = loco.locoMode;
    }

    // Contact beat dust & jolt springs
    if (loco.ragdollEvent) {
      const re = loco.ragdollEvent;
      this.ragdoll.triggerImpact(re);
      this._emitDust(re.x, re.y, re.z, re.kind === 'ground' ? 12 : 7, 0.78 + re.strength * 0.85, re.nx * 0.60, re.nz * 0.60);
    }
    if (loco.justVaulted && loco.parkour) {
      this._emitDust(loco.parkour.wallX, loco.parkour.topY, loco.parkour.wallZ, 4, 0.72, -loco.parkour.nx * 0.5, -loco.parkour.nz * 0.5);
    }
    if (loco.justMantled && loco.parkour) {
      this._emitDust(loco.parkour.wallX, loco.parkour.topY, loco.parkour.wallZ, 4, 0.65, 0, 0);
    }
    if (loco.justGrabbedWall && loco.parkour) {
      this._emitDust(loco.parkour.wallX, loco.position.y + 1.2, loco.parkour.wallZ, 3, 0.55, loco.parkour.nx * 0.5, loco.parkour.nz * 0.5);
    }
    if (loco.parkourImpact) {
      const pi = loco.parkourImpact;
      const mult = pi.kind === 'catch' ? -6.2 : pi.kind === 'plant' ? -4.4 : -3.4;
      this.parkourJoltSpring.velocity += mult * pi.strength;
      if (pi.kind === 'plant' && loco.parkour && loco.parkour.vaultStyle === 'kong') {
        const lx = -pi.nz * 0.26;
        const lz = pi.nx * 0.26;
        this._emitDust(pi.x + lx, pi.y, pi.z + lz, 4, 0.62 + pi.strength * 0.5, pi.nx * 0.35, pi.nz * 0.35);
        this._emitDust(pi.x - lx, pi.y, pi.z - lz, 4, 0.62 + pi.strength * 0.5, pi.nx * 0.35, pi.nz * 0.35);
      } else {
        this._emitDust(pi.x, pi.y, pi.z, pi.kind === 'catch' ? 6 : 4, 0.55 + pi.strength * 0.75, pi.nx * 0.4, pi.nz * 0.4);
      }
    }
    this.parkourJoltSpring.step(0, 0.14, dt);

    if (loco.locoMode === 'wallRun' && loco.wallRun) {
      this._animateWallRun(loco, level);
      this._applyPoseFade(dt);
      return;
    }

    if (loco.locoMode === 'ragdoll' && loco.ragdoll) {
      const r = loco.ragdoll;
      const root = this.rig.root;
      root.position.set(loco.position.x, loco.position.y, loco.position.z);
      root.quaternion.copy(loco.quaternion);
      root.updateMatrixWorld(true);

      const getupT = r.phase === 'getup' ? clamp(r.phaseTimer / Math.max(0.1, r.settleDur), 0, 1) : 0;
      this.ragdoll.step(dt, r.phase, r.slideVy, r.grip, getupT);

      let edgeInfo = null;
      if (r.kind === 'edge') {
        edgeInfo = this._edgeGrabInfo;
        edgeInfo.ledgeX = r.ledgeX;
        edgeInfo.ledgeZ = r.ledgeZ;
        edgeInfo.nx = r.wallNx;
        edgeInfo.nz = r.wallNz;
        edgeInfo.topY = r.topY;
        edgeInfo.grip = r.grip;
      }
      let wallContact = null;
      if (r.target) {
        const wDist = (loco.position.x - r.wallX) * r.wallNx + (loco.position.z - r.wallZ) * r.wallNz;
        if (r.kind === 'wall' || r.kind === 'edge' || wDist < 1.05) {
          wallContact = this._wallContactInfo;
          wallContact.wallX = r.wallX;
          wallContact.wallZ = r.wallZ;
          wallContact.nx = r.wallNx;
          wallContact.nz = r.wallNz;
        }
      }
      const needArmIK = r.kind === 'edge' || r.phase === 'getup';
      this.ragdoll.applyToRig(
        this.rig,
        needArmIK ? this._boundSolveArmIK : null,
        edgeInfo,
        wallContact,
        loco.groundHeight,
        level
      );

      if (this.rig.contactShadow) {
        const dist = loco.distanceToGround;
        this.rig.contactShadow.position.y = -dist + 0.008;
        this.rig.contactShadow.scale.setScalar(clamp(1.0 - dist * 0.20, 0.45, 1.05));
        this.rig.contactShadow.material.opacity = clamp(0.95 - dist * 0.30, 0.15, 0.95);
      }
      this._applyPoseFade(dt);
      return;
    }

    if (loco.locoMode === 'vault' && loco.parkour) {
      this._animateVault(loco, level);
      this._applyPoseFade(dt);
      return;
    }
    if (isLedgeTraversalMode(loco.locoMode) && loco.parkour) {
      this._animateLedgeTraversal(loco, level);
      this._applyPoseFade(dt);
      return;
    }
    if (loco.locoMode === 'climb' && loco.parkour) {
      this._animateClimb(loco, level);
      this._applyPoseFade(dt);
      return;
    }

    const yaw = loco.yawSpring.value;
    const fwdX = Math.sin(yaw);
    const fwdZ = Math.cos(yaw);
    const leftX = Math.cos(yaw);
    const leftZ = -Math.sin(yaw);

    const p = evaluateGaitParams(loco.speed, loco.walkWeight, loco.runWeight, loco.sprintWeight, _gaitParams);
    const moveBlend = smoothstep(0.08, 0.58, loco.speed);

    if (loco.isGrounded && loco.speed >= 0.08) {
      this.gaitPhase = (this.gaitPhase + p.cycleHz * dt) % 1;
    }

    if (loco.isGrounded) {
      this._updatePhaseLockedFoot(this.leftFoot, this.gaitPhase, p, dt, loco, level, moveBlend, yaw, fwdX, fwdZ, leftX, leftZ);
      this._updatePhaseLockedFoot(this.rightFoot, (this.gaitPhase + 0.5) % 1, p, dt, loco, level, moveBlend, yaw, fwdX, fwdZ, leftX, leftZ);
    }

    const lFwd = (this.leftFoot.worldX - loco.position.x) * fwdX + (this.leftFoot.worldZ - loco.position.z) * fwdZ;
    const rFwd = (this.rightFoot.worldX - loco.position.x) * fwdX + (this.rightFoot.worldZ - loco.position.z) * fwdZ;

    if (loco.justStarted) {
      this.impulsePitchSpring.velocity += 2.2 * loco.modeIntensity;
      this.impulseDropSpring.velocity -= 0.35 * loco.modeIntensity;
      this._emitDust(loco.position.x, loco.groundHeight, loco.position.z, 3, 0.45 + loco.modeIntensity * 0.35, -fwdX, -fwdZ);
    }
    if (loco.justStopped) {
      loco.stopFootSide = lFwd >= rFwd ? 1 : -1;
      this.impulsePitchSpring.velocity -= 2.4 * loco.modeIntensity;
      this.impulseArmSpring.velocity += 2.8 * loco.modeIntensity;
      const plant = loco.stopFootSide === 1 ? this.leftFoot : this.rightFoot;
      this._emitDust(plant.worldX, plant.surfaceY, plant.worldZ, 5, 0.65 + loco.modeIntensity * 0.55, fwdX * 0.8, fwdZ * 0.8);
    }
    if (loco.justPivoted) {
      loco.stopFootSide = loco.pivotTurnSign === 1 ? -1 : 1;
      this.impulsePitchSpring.velocity -= 1.8 * loco.modeIntensity;
      this.impulseRollSpring.velocity += loco.pivotTurnSign * -2.2 * loco.modeIntensity;
      this.impulseDropSpring.velocity -= 0.8 * loco.modeIntensity;
      this.impulseArmSpring.velocity += 2.9 * loco.modeIntensity;
      this._emitDust(loco.position.x, loco.groundHeight, loco.position.z, 6, 0.75 + loco.modeIntensity * 0.55, loco.velocity.x * 0.25, loco.velocity.z * 0.25);
    }
    if (loco.bumpEvent) {
      const b = loco.bumpEvent;
      this.impulsePitchSpring.velocity += b.localZ * 6.5 * b.strength;
      this.impulseRollSpring.velocity += -b.localX * 5.2 * b.strength;
      this.impulseDropSpring.velocity -= 1.3 * b.strength;
      this.impulseArmSpring.velocity += 5.2 * b.strength;
      this._emitDust(b.worldX, loco.groundHeight, b.worldZ, 4, 0.55 + b.strength * 0.65, b.nx, b.nz);
    }
    if (loco.justJumped) {
      this.jumpLeadSide = this.lastSteppedSide === 1 ? -1 : 1;
      this.landDipSpring.velocity += 1.65;
      this.impulsePitchSpring.velocity += 1.6;
      this._emitDust(loco.position.x, loco.groundHeight, loco.position.z, 5, 0.72, -fwdX * 0.45, -fwdZ * 0.45);
    }
    if (loco.justLanded) {
      const impact = clamp(loco.landImpactSpeed / 10.0, 0.22, 1.0);
      const heavyCurve = impact * impact * 0.55 + impact * 0.45;
      this.landDipSpring.value = Math.min(this.landDipSpring.value, -0.095 * heavyCurve);
      this.landDipSpring.velocity = -5.2 * heavyCurve;
      this.impulsePitchSpring.velocity += 5.0 * heavyCurve;
      this.impulseArmSpring.velocity += 6.0 * heavyCurve;
      this.edgeArmFlareSpring.velocity += 4.6 * heavyCurve;
      this._syncFeetOnLanding(loco, level, p.stanceHalfWidth, heavyCurve);
      this._emitDust(loco.position.x, loco.groundHeight, loco.position.z, Math.round(5 + heavyCurve * 9), 0.65 + heavyCurve * 1.0, 0, 0);
    }
    if (loco.heavyStumbleEvent) {
      const s = loco.heavyStumbleEvent.strength;
      this.stumbleWingspanSpring.value = Math.max(this.stumbleWingspanSpring.value, 1.0);
      this.stumblePitchSpring.value = Math.max(this.stumblePitchSpring.value, s * 0.85);
      this.landDipSpring.value = Math.min(this.landDipSpring.value, -lerp(0.18, 0.30, s));
    }
    if (loco.landingEdgeHit) {
      const e = loco.landingEdgeHit;
      const inLocalX = e.nx * leftX + e.nz * leftZ;
      const inLocalZ = e.nx * fwdX + e.nz * fwdZ;
      this.impulsePitchSpring.velocity += -inLocalZ * 5.8 * e.strength;
      this.impulseRollSpring.velocity += inLocalX * 4.8 * e.strength;
      this.landDipSpring.velocity -= 1.6 * e.strength;
      this.edgeArmFlareSpring.velocity += 7.2 * e.strength;
      this._emitDust(loco.position.x - e.nx * 0.22, loco.groundHeight, loco.position.z - e.nz * 0.22, 6, 0.78 + e.strength * 0.65, -e.nx * 0.6, -e.nz * 0.6);
    }

    const airBlend = this.airBlendSpring.step(loco.isGrounded ? 0 : 1, loco.isGrounded ? 0.085 : 0.052, dt);
    const landDip = this.landDipSpring.step(0, 0.205, dt);
    const stopBrace = this.stopBraceSpring.step(loco.locoMode === 'stop' ? loco.modeIntensity : 0, 0.09, dt);
    const pivotDip = this.pivotDipSpring.step(loco.locoMode === 'pivot' ? loco.modeIntensity : 0, 0.08, dt);

    const impPitch = this.impulsePitchSpring.step(0, 0.175, dt);
    const impRoll = this.impulseRollSpring.step(0, 0.185, dt);
    const impDrop = this.impulseDropSpring.step(0, 0.145, dt);
    const impArm = clamp(this.impulseArmSpring.step(0, 0.19, dt), 0, 1.15);
    const edgeTargetFlare = loco.isGrounded && loco.edgeInfo ? loco.edgeInfo.weight * (0.26 + Math.abs(Math.sin(this.idleTime * 2.8)) * 0.06) : 0;
    const edgeFlare = clamp(this.edgeArmFlareSpring.step(edgeTargetFlare, 0.14, dt), 0, 1.25);

    const stumbleActive = loco.stumbleTimer > 0 ? clamp(loco.stumbleTimer / loco.stumbleDuration, 0, 1) * loco.stumbleStrength : 0;
    const stumbleWing = this.stumbleWingspanSpring.step(stumbleActive, 0.18, dt);
    const stumblePitch = this.stumblePitchSpring.step(stumbleActive * 0.72, 0.16, dt);

    const headLead = this.headLeadSpring.step(loco.headLeadYaw, 0.062, dt);
    const chestLead = this.chestLeadSpring.step(loco.chestLeadYaw, 0.095, dt);
    const armBrace = this.armBraceSpring.step(Math.max(stopBrace * 0.80, pivotDip * 0.72, impArm * 0.68, edgeFlare * 0.42), 0.09, dt);

    const root = this.rig.root;
    root.position.set(loco.position.x, loco.position.y, loco.position.z);
    root.quaternion.copy(loco.quaternion);
    root.updateMatrixWorld(true);

    // Evaluate phase-locked athletic curves (Walk inverted pendulum <-> Run/Sprint spring-mass!)
    sampleTorsoAndArms(this.gaitPhase, p, _torsoArms);
    const gaitHipY = sampleGaitHipY(this.gaitPhase, p);
    const breathWave = Math.sin(this.idleTime * TWO_PI * 0.25);
    const weightShift = (0.012 + Math.sin(this.idleTime * 0.55) * 0.008) * (1 - moveBlend);
    const groundActive = moveBlend * (1 - airBlend);
    const runBlend = smoothstep(LOCOMOTION_CONFIG.walkSpeed, LOCOMOTION_CONFIG.runSpeed, loco.speed);

    const idleHipY = RIG_CONFIG.neutralHipHeight + breathWave * 0.005;
    const transitionDrop = stopBrace * 0.055 + pivotDip * 0.075;
    const gatherDip = loco.locoMode === 'jumpGather' ? 0.105 : 0;
    const startDrop = loco.locoMode === 'start' ? 0.032 * loco.modeIntensity : 0;
    const driveCrouch = loco.driveSprintTimer > 0 ? clamp(loco.driveSprintTimer / 0.36, 0, 1) * 0.075 : 0;

    const riseFactor = smoothstep(-0.5, 4.5, loco.velocity.y);
    const airHipY = RIG_CONFIG.neutralHipHeight + lerp(-0.025, 0.05, riseFactor);

    const targetHipY = Math.max(
      0.56,
      lerp(lerp(idleHipY, gaitHipY, moveBlend), airHipY, airBlend) -
        transitionDrop -
        gatherDip -
        startDrop -
        driveCrouch +
        landDip +
        impDrop
    );
    // Crisp vertical tracking so spring-mass flight bounce never smears out!
    const hipYSmooth = landDip < -0.05 || gatherDip > 0 ? 0.030 : 0.036;
    this.hipYSpring.step(targetHipY, hipYSmooth, dt);

    const targetHipSway =
      (weightShift + _torsoArms.hipSwayX * moveBlend) * (1 - airBlend);
    // Right-hand-rule verified: hipYaw < 0 pushes LEFT hip forward when Left leg strikes!
    const targetHipTwist =
      _torsoArms.hipYaw * groundActive +
      airBlend * this.jumpLeadSide * -0.10;
    const targetHipTilt =
      (_torsoArms.hipRoll * moveBlend + weightShift * 0.7) * (1 - airBlend) +
      airBlend * this.jumpLeadSide * -0.05;

    this.hipSwaySpring.step(targetHipSway, 0.075, dt);
    this.hipTwistSpring.step(targetHipTwist, 0.062, dt);
    this.hipTiltSpring.step(targetHipTilt, 0.068, dt);

    const freefallFactor = !loco.isGrounded && loco.airTime > 0.15 && loco.velocity.y < -1.0
      ? smoothstep(-1.0, -5.0, loco.velocity.y)
      : 0;
    const freefallPitch = freefallFactor * 0.34;

    const wallIntoDot = Math.max(0, -(fwdX * loco.wallProx.nx + fwdZ * loco.wallProx.nz));
    const wallClearScale = 1 - clamp(loco.wallProx.weight * wallIntoDot * 1.4, 0, 1);
    const drivePitchAdd = loco.driveSprintTimer > 0
      ? clamp(loco.driveSprintTimer / 0.36, 0, 1) * 0.32 * wallClearScale
      : 0;

    const clampedBank = clamp(loco.leanRollSpring.value, -LOCOMOTION_CONFIG.maxBankAngle, LOCOMOTION_CONFIG.maxBankAngle);

    const hips = this.rig.bones.hips;
    hips.position.set(this.hipSwaySpring.value, this.hipYSpring.value, 0);
    hips.rotation.order = 'YXZ';
    hips.rotation.set(
      loco.leanPitchSpring.value * 0.30 + Math.min(0, landDip) * -1.1 + impPitch * 0.20 + stumblePitch * 0.36 + drivePitchAdd * 0.32 + gatherDip * 1.35,
      this.hipTwistSpring.value,
      this.hipTiltSpring.value + clampedBank * 0.42 + impRoll * 0.18
    );

    // Clean S-curve counter-twist split across spine (45%) + chest (55%) — zero corkscrew!
    const targetSpineTwist = clamp(_torsoArms.spineYaw * groundActive + chestLead * 0.42, -0.18, 0.18);
    const targetChestTwist = clamp(_torsoArms.chestYaw * groundActive + chestLead * 0.58, -0.20, 0.20);
    const targetSpinePitch =
      loco.leanPitchSpring.value * 0.70 +
      _torsoArms.bobPitch * groundActive +
      breathWave * 0.012 * (1 - moveBlend) * (1 - airBlend) +
      Math.min(0, landDip) * -1.7 +
      impPitch * 0.65 +
      stumblePitch * 0.85 +
      drivePitchAdd * 0.68 +
      freefallPitch * airBlend +
      gatherDip * 1.7;
    const targetChestRoll = clamp(_torsoArms.chestRoll * groundActive + clampedBank * 0.58 + impRoll * 0.58, -0.26, 0.26);

    this.spineTwistSpring.step(targetSpineTwist, 0.068, dt);
    this.spinePitchSpring.step(targetSpinePitch, 0.085, dt);
    this.chestTwistSpring.step(targetChestTwist, 0.062, dt);
    this.chestRollSpring.step(targetChestRoll, 0.075, dt);

    this.rig.bones.spine.rotation.order = 'YXZ';
    this.rig.bones.spine.rotation.set(
      this.spinePitchSpring.value * 0.50,
      this.spineTwistSpring.value,
      -this.hipTiltSpring.value * 0.28 + impRoll * 0.16
    );

    this.rig.bones.chest.rotation.order = 'YXZ';
    this.rig.bones.chest.rotation.set(
      this.spinePitchSpring.value * 0.50 + breathWave * 0.018 * (1 - moveBlend) * (1 - airBlend),
      this.chestTwistSpring.value,
      this.chestRollSpring.value
    );

    // Anatomical head/neck counter-stabilization strictly clamped [-45°..+35°]
    const targetHeadCounterYaw = clamp(-loco.yawRate * 0.09, -0.16, 0.16);
    this.headCounterYawSpring.step(targetHeadCounterYaw, 0.085, dt);
    const lowerTorsoYaw = this.hipTwistSpring.value + this.spineTwistSpring.value + this.chestTwistSpring.value;
    const desiredHeadLocalYaw = clamp(headLead - lowerTorsoYaw * 0.88 + this.headCounterYawSpring.value, -LOCOMOTION_CONFIG.neckYawMax, LOCOMOTION_CONFIG.neckYawMax);
    const desiredHeadLocalPitch = clamp(
      -loco.leanPitchSpring.value * 0.42 - stumblePitch * 0.55 - drivePitchAdd * 0.42 - breathWave * 0.012 * (1 - moveBlend) * (1 - airBlend) - impPitch * 0.20,
      LOCOMOTION_CONFIG.neckPitchUpMax,
      LOCOMOTION_CONFIG.neckPitchDownMax
    );
    this.rig.bones.neck.rotation.order = 'YXZ';
    this.rig.bones.neck.rotation.set(desiredHeadLocalPitch * 0.52, desiredHeadLocalYaw * 0.48, -clampedBank * 0.30);
    this.rig.bones.head.rotation.order = 'YXZ';
    this.rig.bones.head.rotation.set(desiredHeadLocalPitch * 0.48, desiredHeadLocalYaw * 0.52, -clampedBank * 0.22);

    // Athletic phase-locked arms & elbows (zero 180° windmill, diagonal inward drive!)
    const idleArmL = 0.04;
    const idleArmR = -0.04;
    const idleElbowL = -0.28 + breathWave * 0.014;
    const idleElbowR = -0.34 + breathWave * 0.014;

    let targetArmL = lerp(idleArmL, _torsoArms.armXL, moveBlend);
    let targetArmR = lerp(idleArmR, _torsoArms.armXR, moveBlend);
    let targetArmYL = lerp(0, _torsoArms.armYL, moveBlend);
    let targetArmYR = lerp(0, _torsoArms.armYR, moveBlend);
    let targetElbowL = lerp(idleElbowL, _torsoArms.elbowL, moveBlend);
    let targetElbowR = lerp(idleElbowR, _torsoArms.elbowR, moveBlend);

    const turnArmBias = clamp(loco.yawRate * 0.075, -0.14, 0.14) * runBlend;
    let targetAbductL = lerp(0.09 + breathWave * 0.010, _torsoArms.armZL, moveBlend) + Math.max(0, turnArmBias);
    let targetAbductR = lerp(-0.09 - breathWave * 0.010, _torsoArms.armZR, moveBlend) + Math.min(0, turnArmBias);

    // Wall-proximity arm tuck
    const wp = loco.wallProx.weight;
    if (wp > 0.02) {
      targetArmL *= 1 - wp * 0.62;
      targetArmR *= 1 - wp * 0.62;
      targetElbowL = lerp(targetElbowL, -1.35, wp * 0.50);
      targetElbowR = lerp(targetElbowR, -1.35, wp * 0.50);
      targetAbductL = lerp(targetAbductL, 0.06, wp * 0.62);
      targetAbductR = lerp(targetAbductR, -0.06, wp * 0.62);
    }

    // Dropped athletic counterbalance on sharp pivots/stops (eliminates bunched high shoulders!)
    if (armBrace > 0.01) {
      targetArmL = lerp(targetArmL, -0.22, armBrace * 0.58);
      targetArmR = lerp(targetArmR, -0.22, armBrace * 0.58);
      targetElbowL = lerp(targetElbowL, -1.12, armBrace * 0.58);
      targetElbowR = lerp(targetElbowR, -1.12, armBrace * 0.58);
      targetAbductL += armBrace * 0.24;
      targetAbductR -= armBrace * 0.24;
    }

    if (edgeFlare > 0.01 && airBlend < 0.3) {
      const ef = edgeFlare * (1 - airBlend);
      targetAbductL += ef * 0.44;
      targetAbductR -= ef * 0.44;
      targetElbowL = lerp(targetElbowL, -0.62, ef * 0.52);
      targetElbowR = lerp(targetElbowR, -0.62, ef * 0.52);
    }

    if (stumbleWing > 0.02 && airBlend < 0.35) {
      const wf = stumbleWing * (1 - airBlend);
      const wobble = Math.sin(this.idleTime * 11.5) * 0.14 * wf;
      targetAbductL = lerp(targetAbductL, TRAVERSAL_CONFIG.heavyStumble.armAbduction + wobble, wf);
      targetAbductR = lerp(targetAbductR, -TRAVERSAL_CONFIG.heavyStumble.armAbduction + wobble, wf);
      targetElbowL = lerp(targetElbowL, -0.45, wf * 0.85);
      targetElbowR = lerp(targetElbowR, -0.45, wf * 0.85);
      targetArmL = lerp(targetArmL, -0.25 + wobble, wf * 0.65);
      targetArmR = lerp(targetArmR, -0.25 - wobble, wf * 0.65);
    }

    if (airBlend > 0.01) {
      const lead = this.jumpLeadSide;
      const vy = loco.velocity.y;
      const ascentW = smoothstep(1.0, 3.2, vy);
      const descentW = smoothstep(-0.8, -3.8, vy);
      const apexW = clamp(1 - ascentW - descentW, 0, 1);
      const windmill = Math.sin(this.idleTime * 7.2) * 0.22 * descentW;

      const airArmDriveL = lead === 1 ? 0.52 : -0.92;
      const airArmDriveR = lead === -1 ? 0.52 : -0.92;
      const airArmL = airArmDriveL * ascentW + (-0.26 + windmill * 0.5) * apexW + (-0.48 + windmill) * descentW;
      const airArmR = airArmDriveR * ascentW + (-0.26 - windmill * 0.5) * apexW + (-0.48 - windmill) * descentW;
      const spread = 0.26 * ascentW + 1.05 * apexW + 1.20 * descentW;

      targetArmL = lerp(targetArmL, airArmL, airBlend);
      targetArmR = lerp(targetArmR, airArmR, airBlend);
      targetArmYL *= 1 - airBlend;
      targetArmYR *= 1 - airBlend;
      targetElbowL = lerp(targetElbowL, lerp(-1.18, -0.58, descentW), airBlend);
      targetElbowR = lerp(targetElbowR, lerp(-1.18, -0.58, descentW), airBlend);
      targetAbductL = lerp(targetAbductL, spread, airBlend);
      targetAbductR = lerp(targetAbductR, -spread, airBlend);
    }

    const targetWristL = -0.05 + (targetArmL - this.armSwingLSpring.value) * 0.24;
    const targetWristR = -0.05 + (targetArmR - this.armSwingRSpring.value) * 0.24;

    this.armSwingLSpring.step(targetArmL, 0.052, dt);
    this.armSwingRSpring.step(targetArmR, 0.052, dt);
    this.elbowLSpring.step(clamp(targetElbowL, -2.02, -0.18), 0.058, dt);
    this.elbowRSpring.step(clamp(targetElbowR, -2.02, -0.18), 0.058, dt);
    const abdSmooth = stumbleWing > 0.15 ? 0.055 : 0.085;
    this.armAbductLSpring.step(targetAbductL, abdSmooth, dt);
    this.armAbductRSpring.step(targetAbductR, abdSmooth, dt);
    this.wristLSpring.step(clamp(targetWristL, -0.35, 0.30), 0.07, dt);
    this.wristRSpring.step(clamp(targetWristR, -0.35, 0.30), 0.07, dt);

    const upperArmL = this.rig.bones.upperArmL;
    const upperArmR = this.rig.bones.upperArmR;
    upperArmL.rotation.order = 'ZYX';
    upperArmR.rotation.order = 'ZYX';
    upperArmL.rotation.set(this.armSwingLSpring.value, targetArmYL, this.armAbductLSpring.value);
    upperArmR.rotation.set(this.armSwingRSpring.value, targetArmYR, this.armAbductRSpring.value);

    this.rig.bones.forearmL.rotation.set(this.elbowLSpring.value, 0, -runBlend * 0.05);
    this.rig.bones.forearmR.rotation.set(this.elbowRSpring.value, 0, runBlend * 0.05);
    this.rig.bones.handL.rotation.set(this.wristLSpring.value, 0, 0.03);
    this.rig.bones.handR.rotation.set(this.wristRSpring.value, 0, -0.03);

    // Anticipatory Ledge Reach
    if (airBlend > 0.25 && loco.anticipatoryLedge) {
      const al = loco.anticipatoryLedge;
      const alLeftX = -al.nz;
      const alLeftZ = al.nx;
      root.updateMatrixWorld(true);
      const poleA = _poleWorld.set(al.nx * 0.65, -0.25, al.nz * 0.65).normalize();
      for (const [sfx, s] of [['L', 1], ['R', -1]]) {
        _targetWorld.set(al.ledgeX + alLeftX * (s * 0.23), al.topY + 0.08, al.ledgeZ + alLeftZ * (s * 0.23));
        this._solveArmWorldIK(sfx, _targetWorld, poleA);
      }
    }

    // Velocity-indexed airborne legs
    const vy = loco.velocity.y;
    const ascentW = smoothstep(1.0, 3.2, vy);
    const descentW = smoothstep(-0.8, -3.8, vy);
    const apexW = clamp(1 - ascentW - descentW, 0, 1);
    const lead = this.jumpLeadSide;

    const leadLocalZ = 0.42 * ascentW + 0.28 * apexW + 0.20 * descentW;
    const leadLocalY = 0.40 * ascentW + 0.24 * apexW + 0.08 * descentW;
    const trailLocalZ = -0.32 * ascentW - 0.20 * apexW - 0.12 * descentW;
    const trailLocalY = 0.16 * ascentW + 0.20 * apexW + 0.16 * descentW;

    this.airFootLX.step(p.stanceHalfWidth + 0.03, 0.08, dt);
    this.airFootRX.step(-p.stanceHalfWidth - 0.03, 0.08, dt);
    this.airFootLY.step(lead === 1 ? leadLocalY : trailLocalY, 0.075, dt);
    this.airFootLZ.step(lead === 1 ? leadLocalZ : trailLocalZ, 0.075, dt);
    this.airFootRY.step(lead === -1 ? leadLocalY : trailLocalY, 0.075, dt);
    this.airFootRZ.step(lead === -1 ? leadLocalZ : trailLocalZ, 0.075, dt);
    this.airPitchLSpring.step(lead === 1 ? lerp(0.24, -0.16, descentW) : lerp(0.55, 0.10, descentW), 0.08, dt);
    this.airPitchRSpring.step(lead === -1 ? lerp(0.24, -0.16, descentW) : lerp(0.55, 0.10, descentW), 0.08, dt);

    root.updateMatrixWorld(true);
    _rootQuat.copy(root.quaternion);

    const legList = [
      ['L', this.leftFoot, this.airFootLX.value, this.airFootLY.value, this.airFootLZ.value, this.airPitchLSpring.value],
      ['R', this.rightFoot, this.airFootRX.value, this.airFootRY.value, this.airFootRZ.value, this.airPitchRSpring.value],
    ];
    for (let i = 0; i < 2; i++) {
      const [suffix, foot, ax, ay, az, ap] = legList[i];
      _targetWorld.set(foot.worldX, foot.worldY, foot.worldZ);
      if (airBlend > 0.001) {
        const airWorld = _localPos.set(ax, ay, az);
        root.localToWorld(airWorld);
        _targetWorld.lerp(airWorld, airBlend);
      }
      const bYaw = airBlend > 0.01 ? foot.yaw + deltaAngle(foot.yaw, yaw) * airBlend : foot.yaw;
      this._solveLegWorldIK(
        suffix,
        _targetWorld,
        lerp(foot.pitch, ap, airBlend),
        bYaw,
        lerp(foot.roll, 0, airBlend),
        lerp(foot.toeBend, 0, airBlend)
      );
    }

    if (this.rig.contactShadow) {
      const dist = loco.distanceToGround;
      const scale = clamp(1.0 - dist * 0.22, 0.45, 1.05);
      this.rig.contactShadow.position.y = -dist + 0.008;
      this.rig.contactShadow.scale.set(scale, 1, scale * 1.1);
      this.rig.contactShadow.material.opacity = clamp(1.0 - dist * 0.34, 0.22, 1.0);
    }

    this._applyPoseFade(dt);

    this.footDebug.left.world.set(this.leftFoot.worldX, this.leftFoot.worldY, this.leftFoot.worldZ);
    this.footDebug.left.target.set(this.leftFoot.targetX, this.leftFoot.targetY + RIG_CONFIG.ankleHeight, this.leftFoot.targetZ);
    this.footDebug.left.swinging = this.leftFoot.swinging;
    this.footDebug.left.contact = this.leftFoot.contactWeight;

    this.footDebug.right.world.set(this.rightFoot.worldX, this.rightFoot.worldY, this.rightFoot.worldZ);
    this.footDebug.right.target.set(this.rightFoot.targetX, this.rightFoot.targetY + RIG_CONFIG.ankleHeight, this.rightFoot.targetZ);
    this.footDebug.right.swinging = this.rightFoot.swinging;
    this.footDebug.right.contact = this.rightFoot.contactWeight;
  }
}
