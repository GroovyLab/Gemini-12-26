import * as THREE from 'three';
import {
  SpringScalar,
  TWO_PI,
  clamp,
  deltaAngle,
  expDamp,
  expDampAngle,
  lerp,
  smootherstep,
  smoothstep,
} from '../core/springs.js';
import { solveTwoBoneIK } from './ik.js';
import { GAIT_CONFIG, RIG_CONFIG } from './rigConfig.js';

const _hipWorld = new THREE.Vector3();
const _targetWorld = new THREE.Vector3();
const _poleWorld = new THREE.Vector3();
const _kneeWorld = new THREE.Vector3();
const _clampedAnkleWorld = new THREE.Vector3();
const _upperQuat = new THREE.Quaternion();
const _lowerQuat = new THREE.Quaternion();
const _rootQuat = new THREE.Quaternion();
const _invRootQuat = new THREE.Quaternion();
const _localPos = new THREE.Vector3();
const _footQuat = new THREE.Quaternion();
const _eulerTmp = new THREE.Euler();

function createFootState(sideSign, initOffsetX) {
  return {
    side: sideSign, // +1 left, -1 right
    worldX: initOffsetX,
    worldY: RIG_CONFIG.ankleHeight,
    worldZ: 0,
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
    swingDuration: 0.24,
    startX: initOffsetX,
    startZ: 0,
    startY: 0,
    startYaw: 0,
    targetX: initOffsetX,
    targetZ: 0,
    targetY: 0,
    targetYaw: 0,
    peakHeight: 0.14,

    contactWeight: 1,
    liftRatio: 0,
  };
}

/**
 * GTA-inspired procedural character animator:
 * - Transition-aware locomotion (Start lunge, L/R Stop heel-dig brace, 180° Plant-and-Cut pivot)
 * - World-locked stance feet with exact slope-normal conforming Foot IK
 * - Separated Upper / Lower body mask with anticipatory Head -> Chest -> Hip look-at
 * - Lightweight systemic physics impulse layer (wall bumps, heavy landings, sharp cuts)
 * - Teardrop heel-whip running gait & golden 85-95° elbow drive
 */
export class GaitAnimator {
  constructor(rig) {
    this.rig = rig;
    this.leftFoot = createFootState(1, RIG_CONFIG.hipHalfWidth);
    this.rightFoot = createFootState(-1, -RIG_CONFIG.hipHalfWidth);

    this.gaitPhase = 0;
    this.idleTime = 0;
    this.lastSteppedSide = -1;
    this.stepCooldown = 0;
    this.onDustEvent = null;

    // Airborne & landing compression state
    this.airBlendSpring = new SpringScalar(0);
    this.landDipSpring = new SpringScalar(0);
    this.jumpLeadSide = 1;

    // Transition pose springs
    this.stopBraceSpring = new SpringScalar(0);
    this.pivotDipSpring = new SpringScalar(0);

    // Upper-body look-at anticipation (head turns BEFORE chest, chest BEFORE hips!)
    this.headLeadSpring = new SpringScalar(0);
    this.chestLeadSpring = new SpringScalar(0);
    this.armBraceSpring = new SpringScalar(0);

    // Systemic physics reaction springs (wall bumps, hard stops, sudden cuts)
    this.impulsePitchSpring = new SpringScalar(0);
    this.impulseRollSpring = new SpringScalar(0);
    this.impulseDropSpring = new SpringScalar(0);
    this.impulseArmSpring = new SpringScalar(0);

    // Pelvis & torso secondary motion springs
    this.hipYSpring = new SpringScalar(RIG_CONFIG.neutralHipHeight);
    this.hipSwaySpring = new SpringScalar(0);
    this.hipTwistSpring = new SpringScalar(0);
    this.hipTiltSpring = new SpringScalar(0);
    this.spineTwistSpring = new SpringScalar(0);
    this.spinePitchSpring = new SpringScalar(0);
    this.chestTwistSpring = new SpringScalar(0);
    this.chestRollSpring = new SpringScalar(0);
    this.headCounterYawSpring = new SpringScalar(0);

    // Arm & wrist springs
    this.armSwingLSpring = new SpringScalar(0);
    this.armSwingRSpring = new SpringScalar(0);
    this.elbowLSpring = new SpringScalar(-0.18);
    this.elbowRSpring = new SpringScalar(-0.18);
    this.armAbductLSpring = new SpringScalar(0.085);
    this.armAbductRSpring = new SpringScalar(-0.085);
    this.wristLSpring = new SpringScalar(-0.06);
    this.wristRSpring = new SpringScalar(-0.06);

    // Airborne leg local target springs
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

    Object.assign(this.leftFoot, createFootState(1, x + lx));
    this.leftFoot.worldZ = z + lz;
    this.leftFoot.surfaceY = y;
    this.leftFoot.worldY = y + RIG_CONFIG.ankleHeight;
    this.leftFoot.yaw = yaw;
    this.leftFoot.targetX = this.leftFoot.worldX;
    this.leftFoot.targetZ = this.leftFoot.worldZ;
    this.leftFoot.targetY = y;

    Object.assign(this.rightFoot, createFootState(-1, x - lx));
    this.rightFoot.worldZ = z - lz;
    this.rightFoot.surfaceY = y;
    this.rightFoot.worldY = y + RIG_CONFIG.ankleHeight;
    this.rightFoot.yaw = yaw;
    this.rightFoot.targetX = this.rightFoot.worldX;
    this.rightFoot.targetZ = this.rightFoot.worldZ;
    this.rightFoot.targetY = y;

    this.gaitPhase = 0;
    this.idleTime = 0;
    this.lastSteppedSide = -1;
    this.stepCooldown = 0;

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

    this.hipYSpring.reset(RIG_CONFIG.neutralHipHeight);
    this.hipSwaySpring.reset(0);
    this.hipTwistSpring.reset(0);
    this.hipTiltSpring.reset(0);
    this.spineTwistSpring.reset(0);
    this.spinePitchSpring.reset(0);
    this.chestTwistSpring.reset(0);
    this.chestRollSpring.reset(0);
    this.headCounterYawSpring.reset(0);
    this.armSwingLSpring.reset(0);
    this.armSwingRSpring.reset(0);
    this.elbowLSpring.reset(-0.18);
    this.elbowRSpring.reset(-0.18);
    this.armAbductLSpring.reset(0.085);
    this.armAbductRSpring.reset(-0.085);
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
    const wW = loco.walkWeight;
    const wR = loco.runWeight;
    const wS = loco.sprintWeight;
    const wI = loco.idleWeight;
    const sum = wI + wW + wR + wS || 1;

    const stanceHalfWidth =
      (wI * g.stanceHalfWidthIdle +
        wW * g.stanceHalfWidthWalk +
        wR * g.stanceHalfWidthRun +
        wS * g.stanceHalfWidthSprint) /
      sum;

    const cadence =
      loco.speed < 0.08
        ? 0
        : lerp(
            lerp(g.walkCadence * 0.72, g.walkCadence, smoothstep(0.25, 2.35, loco.speed)),
            lerp(g.runCadence, g.sprintCadence, smoothstep(5.85, 8.55, loco.speed)),
            smoothstep(2.35, 5.85, loco.speed)
          );

    const duty =
      (wI * 0.85 + wW * g.walkDuty + wR * g.runDuty + wS * g.sprintDuty) / sum;

    const stepHeight =
      (wI * 0.065 + wW * g.walkStepHeight + wR * g.runStepHeight + wS * g.sprintStepHeight) /
      sum;

    return { stanceHalfWidth, cadence, duty, stepHeight };
  }

  _sampleSurface(level, x, z, refY) {
    if (!level) return { height: 0, nx: 0, ny: 1, nz: 0 };
    return level.getGroundInfoAt(x, z, refY, 0.44, 0.08);
  }

  /**
   * Computes exact slope-conforming pitch & roll offsets so a planted foot
   * lies flush against any sloped ramp or uneven ground normal.
   */
  _computeSlopeAngles(foot) {
    const cosY = Math.cos(foot.yaw);
    const sinY = Math.sin(foot.yaw);
    // Project surface normal into foot local forward (+Z) and left (+X) axes
    const nFwd = foot.surfNx * sinY + foot.surfNz * cosY;
    const nLeft = foot.surfNx * cosY - foot.surfNz * sinY;
    const nUp = Math.max(0.2, foot.surfNy);

    // Positive pitch tilts toes down; negative nFwd means slope rises ahead -> pitch toes up (-)
    const slopePitch = clamp(Math.atan2(nFwd, nUp), -0.48, 0.48);
    // Positive roll tilts left edge down
    const slopeRoll = clamp(Math.atan2(-nLeft, nUp), -0.35, 0.35);
    return { slopePitch, slopeRoll };
  }

  _computeIdealFootWorld(loco, level, side, stanceHalfWidth, lookAheadTime) {
    const yaw = loco.yawSpring.value;
    const leftX = Math.cos(yaw);
    const leftZ = -Math.sin(yaw);

    const x = loco.position.x + leftX * (side * stanceHalfWidth) + loco.velocity.x * lookAheadTime;
    const z = loco.position.z + leftZ * (side * stanceHalfWidth) + loco.velocity.z * lookAheadTime;
    const info = this._sampleSurface(level, x, z, loco.position.y);

    return { x, y: info.height, z, yaw };
  }

  _startStep(foot, target, duration, peakHeight) {
    foot.swinging = true;
    foot.swingTime = 0;
    foot.swingDuration = clamp(duration, 0.135, 0.34);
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

  _updateFootSwing(foot, dt, loco, level, stanceHalfWidth, swingDur) {
    foot.swingTime += dt;
    const rawT = clamp(foot.swingTime / foot.swingDuration, 0, 1);

    if (rawT < 0.72) {
      const remaining = (1 - rawT) * swingDur * 0.46;
      const ideal = this._computeIdealFootWorld(loco, level, foot.side, stanceHalfWidth, remaining);
      const steerRate = lerp(14.0, 3.0, rawT / 0.72);
      foot.targetX = expDamp(foot.targetX, ideal.x, steerRate, dt);
      foot.targetZ = expDamp(foot.targetZ, ideal.z, steerRate, dt);
      foot.targetY = expDamp(foot.targetY, ideal.y, 16, dt);
      foot.targetYaw = expDampAngle(foot.targetYaw, ideal.yaw, steerRate, dt);
    }

    const isRun = smoothstep(2.0, 5.2, loco.speed);

    // Faster early whip + active paw-back deceleration near landing
    const horizT = lerp(smootherstep(rawT), Math.pow(smootherstep(rawT), 0.90), isRun * 0.65);
    foot.worldX = lerp(foot.startX, foot.targetX, horizT);
    foot.worldZ = lerp(foot.startZ, foot.targetZ, horizT);
    foot.yaw = foot.startYaw + deltaAngle(foot.startYaw, foot.targetYaw) * horizT;

    const baseFloor = lerp(foot.startY, foot.targetY, horizT);

    // Asymmetric teardrop heel-whip arc
    const arcPow = lerp(0.86, 0.66, isRun);
    const arc = Math.sin(Math.pow(rawT, arcPow) * Math.PI);
    const extraStepClearance = Math.max(0, foot.targetY - foot.startY) * 0.42;
    foot.liftRatio = arc;
    foot.worldY = baseFloor + RIG_CONFIG.ankleHeight + arc * (foot.peakHeight + extraStepClearance);

    const speedFactor = smoothstep(0.5, 6.5, loco.speed);
    const pushAngle = 0.44 + speedFactor * 0.30;
    const whipAngle = 0.34 + speedFactor * 0.32;
    const strikeAngle = -0.18 + speedFactor * 0.04;
    let targetPitch;
    if (rawT < 0.38) {
      targetPitch = lerp(pushAngle, whipAngle, smoothstep(0.0, 0.38, rawT));
    } else {
      targetPitch = lerp(whipAngle, strikeAngle, smoothstep(0.38, 0.90, rawT));
    }
    foot.pitch = expDamp(foot.pitch, targetPitch, 26, dt);
    foot.roll = expDamp(foot.roll, 0, 18, dt);

    const targetToe = rawT < 0.28 ? lerp(-0.50, 0.0, rawT / 0.28) : 0.0;
    foot.toeBend = expDamp(foot.toeBend, targetToe, 20, dt);

    if (rawT >= 1.0) {
      foot.swinging = false;
      const landed = this._sampleSurface(level, foot.worldX, foot.worldZ, loco.position.y);
      foot.surfaceY = landed.height;
      foot.surfNx = landed.nx;
      foot.surfNy = landed.ny;
      foot.surfNz = landed.nz;
      foot.worldY = foot.surfaceY + RIG_CONFIG.ankleHeight;
      foot.liftRatio = 0;
      foot.contactWeight = 1;

      // Subtle tactile dust puff on brisk run/sprint footfalls!
      if (loco.speed > 5.4 && loco.isGrounded) {
        const s = clamp((loco.speed - 5.2) / 3.4, 0.25, 0.85);
        this._emitDust(foot.worldX, foot.surfaceY, foot.worldZ, 2, s, -Math.sin(foot.yaw) * 0.4, -Math.cos(foot.yaw) * 0.4);
      }
    }
  }

  _updateStanceFoot(foot, loco, level, dt) {
    // Hard-stop / Pivot intentional micro-skid (GTA 6 sprint stop weight!)
    if ((loco.locoMode === 'stop' || loco.locoMode === 'pivot') && loco.speed > 1.8 && foot.side === loco.stopFootSide) {
      const skidFactor = loco.locoMode === 'stop' ? 0.16 : 0.11;
      foot.worldX += loco.velocity.x * skidFactor * dt;
      foot.worldZ += loco.velocity.z * skidFactor * dt;
    }

    // Exact surface height & normal under this planted foot
    const info = this._sampleSurface(level, foot.worldX, foot.worldZ, loco.position.y);
    foot.surfaceY = info.height;
    foot.surfNx = info.nx;
    foot.surfNy = info.ny;
    foot.surfNz = info.nz;

    const { slopePitch, slopeRoll } = this._computeSlopeAngles(foot);

    const yaw = loco.yawSpring.value;
    const fwdX = Math.sin(yaw);
    const fwdZ = Math.cos(yaw);
    const relFwd = (foot.worldX - loco.position.x) * fwdX + (foot.worldZ - loco.position.z) * fwdZ;

    const moving = smoothstep(0.25, 1.8, loco.speed);
    let animPitch = 0;
    let targetToe = 0;
    let extraLift = 0;

    if (loco.locoMode === 'stop' && foot.side === loco.stopFootSide && loco.speed > 1.2) {
      // Strong heel-dig braking angle on leading stop foot!
      animPitch = -0.26 * loco.modeIntensity;
      targetToe = 0.22 * loco.modeIntensity;
    } else if (relFwd > 0.05 && moving > 0.1) {
      const t = clamp((relFwd - 0.05) / 0.28, 0, 1);
      animPitch = -t * (0.18 - loco.runWeight * 0.04) * moving;
      targetToe = -animPitch;
    } else if (relFwd < -0.04 && moving > 0.1) {
      const t = clamp((-relFwd - 0.04) / 0.34, 0, 1);
      const roll = smoothstep(0, 1, t);
      animPitch = roll * (0.38 + loco.runWeight * 0.26 + loco.sprintWeight * 0.34) * moving;
      targetToe = -animPitch * 0.95;
      extraLift = Math.sin(animPitch) * RIG_CONFIG.ballOffset * 0.65;
    }

    // Add exact terrain slope tilt so feet sit flush on sloped ramps!
    foot.pitch = expDamp(foot.pitch, slopePitch + animPitch, 26, dt);
    foot.roll = expDamp(foot.roll, slopeRoll, 22, dt);
    foot.toeBend = expDamp(foot.toeBend, targetToe, 24, dt);
    foot.worldY = foot.surfaceY + RIG_CONFIG.ankleHeight + extraLift;
    foot.contactWeight = 1;
    foot.liftRatio = 0;
  }

  _updateSteppingLogic(dt, loco, level, params) {
    const { stanceHalfWidth, cadence, duty, stepHeight } = params;
    const isRunning = smoothstep(2.0, 4.8, loco.speed);
    const stepPeriod = cadence > 0.1 ? 1 / cadence : 0.38;
    const swingDuration = clamp(stepPeriod * (1 - duty * 0.56), 0.145, 0.32);
    const lookAheadTime = swingDuration * lerp(0.54, 0.44, isRunning);

    this.stepCooldown = Math.max(0, this.stepCooldown - dt);

    const idealL = this._computeIdealFootWorld(loco, level, 1, stanceHalfWidth, 0);
    const idealR = this._computeIdealFootWorld(loco, level, -1, stanceHalfWidth, 0);

    const errL = Math.hypot(this.leftFoot.worldX - idealL.x, this.leftFoot.worldZ - idealL.z);
    const errR = Math.hypot(this.rightFoot.worldX - idealR.x, this.rightFoot.worldZ - idealR.z);
    const yawErrL = Math.abs(deltaAngle(this.leftFoot.yaw, idealL.yaw));
    const yawErrR = Math.abs(deltaAngle(this.rightFoot.yaw, idealR.yaw));

    const moveThreshold = lerp(
      0.09,
      lerp(0.22, 0.34, smoothstep(1.5, 7.8, loco.speed)),
      smoothstep(0.08, 0.85, loco.speed)
    );
    const maxSafeStanceReach = lerp(0.44, 0.56, isRunning);
    const yawThreshold = 0.44;

    const bothStance = !this.leftFoot.swinging && !this.rightFoot.swinging;
    const minInterval = isRunning > 0.25 ? stepPeriod * 0.45 : stepPeriod * 0.42;

    const lForced = !this.leftFoot.swinging && errL > maxSafeStanceReach;
    const rForced = !this.rightFoot.swinging && errR > maxSafeStanceReach;

    const otherSwingProg = this.leftFoot.swinging
      ? this.leftFoot.swingTime / this.leftFoot.swingDuration
      : this.rightFoot.swinging
        ? this.rightFoot.swingTime / this.rightFoot.swingDuration
        : 1;
    const canOverlap =
      isRunning > 0.2 && otherSwingProg > lerp(0.48, 0.34, smoothstep(5.0, 8.2, loco.speed));

    if (lForced || rForced || ((bothStance || canOverlap) && this.stepCooldown <= 0)) {
      const lNeeds = lForced || (!this.leftFoot.swinging && (errL > moveThreshold || yawErrL > yawThreshold));
      const rNeeds = rForced || (!this.rightFoot.swinging && (errR > moveThreshold || yawErrR > yawThreshold));

      if (lNeeds || rNeeds) {
        let pickLeft;
        if (lNeeds && rNeeds) {
          const scoreL = errL + yawErrL * 0.25 + (this.lastSteppedSide === -1 ? 0.08 : 0);
          const scoreR = errR + yawErrR * 0.25 + (this.lastSteppedSide === 1 ? 0.08 : 0);
          pickLeft = scoreL >= scoreR;
        } else {
          pickLeft = lNeeds;
        }

        const chosen = pickLeft ? this.leftFoot : this.rightFoot;
        const target = this._computeIdealFootWorld(
          loco,
          level,
          chosen.side,
          stanceHalfWidth,
          loco.speed > 0.25 ? lookAheadTime : 0
        );

        const stepDist = Math.hypot(target.x - chosen.worldX, target.z - chosen.worldZ);
        const scaledHeight = stepHeight * clamp(stepDist / 0.26, 0.45, 1.12);
        const scaledDur =
          loco.speed > 0.3 ? swingDuration : clamp(0.19 + stepDist * 0.12, 0.17, 0.26);

        this._startStep(chosen, target, scaledDur, scaledHeight);
        this.stepCooldown = minInterval;
      }
    }

    if (this.leftFoot.swinging) {
      this._updateFootSwing(this.leftFoot, dt, loco, level, stanceHalfWidth, swingDuration);
    } else {
      this._updateStanceFoot(this.leftFoot, loco, level, dt);
    }

    if (this.rightFoot.swinging) {
      this._updateFootSwing(this.rightFoot, dt, loco, level, stanceHalfWidth, swingDuration);
    } else {
      this._updateStanceFoot(this.rightFoot, loco, level, dt);
    }
  }

  _syncFeetOnLanding(loco, level, stanceHalfWidth) {
    const yaw = loco.yawSpring.value;
    const leftX = Math.cos(yaw);
    const leftZ = -Math.sin(yaw);
    const fwdX = Math.sin(yaw);
    const fwdZ = Math.cos(yaw);
    const lead = clamp(loco.speed * 0.032, 0, 0.22);

    const leadFoot = this.jumpLeadSide === 1 ? this.leftFoot : this.rightFoot;
    const trailFoot = this.jumpLeadSide === 1 ? this.rightFoot : this.leftFoot;

    leadFoot.swinging = false;
    leadFoot.worldX = loco.position.x + leftX * (leadFoot.side * stanceHalfWidth) + fwdX * lead;
    leadFoot.worldZ = loco.position.z + leftZ * (leadFoot.side * stanceHalfWidth) + fwdZ * lead;
    const li = this._sampleSurface(level, leadFoot.worldX, leadFoot.worldZ, loco.position.y);
    leadFoot.surfaceY = li.height;
    leadFoot.surfNx = li.nx;
    leadFoot.surfNy = li.ny;
    leadFoot.surfNz = li.nz;
    leadFoot.worldY = li.height + RIG_CONFIG.ankleHeight;
    leadFoot.yaw = yaw;
    leadFoot.pitch = -0.10;

    trailFoot.swinging = false;
    trailFoot.worldX = loco.position.x + leftX * (trailFoot.side * stanceHalfWidth) - fwdX * lead * 0.5;
    trailFoot.worldZ = loco.position.z + leftZ * (trailFoot.side * stanceHalfWidth) - fwdZ * lead * 0.5;
    const ti = this._sampleSurface(level, trailFoot.worldX, trailFoot.worldZ, loco.position.y);
    trailFoot.surfaceY = ti.height;
    trailFoot.surfNx = ti.nx;
    trailFoot.surfNy = ti.ny;
    trailFoot.surfNz = ti.nz;
    trailFoot.worldY = ti.height + RIG_CONFIG.ankleHeight;
    trailFoot.yaw = yaw;
    trailFoot.pitch = 0.08;
  }

  _updateGaitPhase(dt, loco, params) {
    if (params.cadence > 0.05 && loco.isGrounded) {
      const targetCycleFreq = params.cadence * 0.5;
      this.gaitPhase = (this.gaitPhase + targetCycleFreq * dt) % 1;

      let phaseHint = null;
      if (this.leftFoot.swinging) {
        phaseHint = 0.25 + (this.leftFoot.swingTime / this.leftFoot.swingDuration) * 0.48;
      } else if (this.rightFoot.swinging) {
        phaseHint = (0.75 + (this.rightFoot.swingTime / this.rightFoot.swingDuration) * 0.48) % 1;
      }
      if (phaseHint !== null) {
        let diff = phaseHint - this.gaitPhase;
        if (diff > 0.5) diff -= 1;
        if (diff < -0.5) diff += 1;
        this.gaitPhase = (this.gaitPhase + diff * (1 - Math.exp(-9.5 * dt)) + 1) % 1;
      }
    }
  }

  update(dt, loco, level) {
    this.idleTime += dt;
    const params = this._getCurrentGaitParams(loco);
    const yaw = loco.yawSpring.value;
    const fwdX = Math.sin(yaw);
    const fwdZ = Math.cos(yaw);

    // Track which foot is leading (for L/R Stop-Run variant selection!)
    const lFwd = (this.leftFoot.worldX - loco.position.x) * fwdX + (this.leftFoot.worldZ - loco.position.z) * fwdZ;
    const rFwd = (this.rightFoot.worldX - loco.position.x) * fwdX + (this.rightFoot.worldZ - loco.position.z) * fwdZ;

    // ------------------------------------------------------------------
    // Trigger transition & physics-impulse events
    // ------------------------------------------------------------------
    if (loco.justStarted) {
      // Subtle forward lunge impulse + quick launch puff!
      this.impulsePitchSpring.velocity += 2.6 * loco.modeIntensity;
      this.impulseDropSpring.velocity -= 0.45 * loco.modeIntensity;
      this._emitDust(loco.position.x, loco.groundHeight, loco.position.z, 3, 0.45 + loco.modeIntensity * 0.35, -fwdX, -fwdZ);
    }

    if (loco.justStopped) {
      // Select Left or Right leading foot for the dedicated Stop-Run brake pose!
      loco.stopFootSide = lFwd >= rFwd ? 1 : -1;
      this.impulsePitchSpring.velocity -= 2.9 * loco.modeIntensity;
      this.impulseArmSpring.velocity += 4.2 * loco.modeIntensity;
      const plant = loco.stopFootSide === 1 ? this.leftFoot : this.rightFoot;
      this._emitDust(plant.worldX, plant.surfaceY, plant.worldZ, 5, 0.65 + loco.modeIntensity * 0.55, fwdX * 0.8, fwdZ * 0.8);
    }

    if (loco.justPivoted) {
      // Plant-and-cut 180° pivot: physical recoil + lateral roll + skid puff!
      loco.stopFootSide = loco.pivotTurnSign === 1 ? -1 : 1;
      this.impulsePitchSpring.velocity -= 2.2 * loco.modeIntensity;
      this.impulseRollSpring.velocity += loco.pivotTurnSign * -3.6 * loco.modeIntensity;
      this.impulseDropSpring.velocity -= 1.15 * loco.modeIntensity;
      this.impulseArmSpring.velocity += 5.0 * loco.modeIntensity;
      this._emitDust(loco.position.x, loco.groundHeight, loco.position.z, 6, 0.75 + loco.modeIntensity * 0.55, loco.velocity.x * 0.25, loco.velocity.z * 0.25);
    }

    if (loco.bumpEvent) {
      // Systemic collision reaction driven by exact impact angle & speed!
      const b = loco.bumpEvent;
      this.impulsePitchSpring.velocity += b.localZ * 6.5 * b.strength;
      this.impulseRollSpring.velocity += -b.localX * 6.0 * b.strength;
      this.impulseDropSpring.velocity -= 1.3 * b.strength;
      this.impulseArmSpring.velocity += 6.2 * b.strength;
      this._emitDust(b.worldX, loco.groundHeight, b.worldZ, 4, 0.55 + b.strength * 0.65, b.nx, b.nz);
    }

    if (loco.justJumped) {
      this.jumpLeadSide = this.lastSteppedSide === 1 ? -1 : 1;
      this.landDipSpring.velocity += 0.9;
      this._emitDust(loco.position.x, loco.groundHeight, loco.position.z, 4, 0.65, 0, 0);
    }

    if (loco.justLanded) {
      const impact = clamp(loco.landImpactSpeed / 12.0, 0.2, 1.0);
      this.landDipSpring.value = Math.min(this.landDipSpring.value, -0.045 * impact);
      this.landDipSpring.velocity = -1.8 * impact;
      this.impulsePitchSpring.velocity += 3.2 * impact;
      this.impulseArmSpring.velocity += 4.6 * impact;
      this._syncFeetOnLanding(loco, level, params.stanceHalfWidth);
      this._emitDust(loco.position.x, loco.groundHeight, loco.position.z, Math.round(4 + impact * 5), 0.55 + impact * 0.85, 0, 0);
    }

    // Step transition & physics impulse springs
    const airBlend = this.airBlendSpring.step(loco.isGrounded ? 0 : 1, loco.isGrounded ? 0.06 : 0.052, dt);
    const landDip = this.landDipSpring.step(0, 0.135, dt);
    const stopBrace = this.stopBraceSpring.step(loco.locoMode === 'stop' ? loco.modeIntensity : 0, 0.09, dt);
    const pivotDip = this.pivotDipSpring.step(loco.locoMode === 'pivot' ? loco.modeIntensity : 0, 0.08, dt);

    const impPitch = this.impulsePitchSpring.step(0, 0.15, dt);
    const impRoll = this.impulseRollSpring.step(0, 0.16, dt);
    const impDrop = this.impulseDropSpring.step(0, 0.13, dt);
    const impArm = clamp(this.impulseArmSpring.step(0, 0.17, dt), 0, 1.2);

    // Upper-body look-at anticipation (head leads FASTEST, chest follows, hips last!)
    const headLead = this.headLeadSpring.step(loco.headLeadYaw, 0.062, dt);
    const chestLead = this.chestLeadSpring.step(loco.chestLeadYaw, 0.095, dt);
    const armBrace = this.armBraceSpring.step(
      Math.max(stopBrace * 0.9, pivotDip * 0.85, impArm * 0.8),
      0.085,
      dt
    );

    if (loco.isGrounded) {
      this._updateSteppingLogic(dt, loco, level, params);
    }
    this._updateGaitPhase(dt, loco, params);

    // Position and orient character root
    const root = this.rig.root;
    root.position.set(loco.position.x, loco.position.y, loco.position.z);
    root.rotation.set(0, yaw, 0);
    root.updateMatrixWorld(true);

    const breathWave = Math.sin(this.idleTime * 1.65);
    const weightShift = Math.sin(this.idleTime * 0.65) * 0.013 * loco.idleWeight;
    const legSeparation = lFwd - rFwd;

    const moving = (1 - loco.idleWeight) * (1 - airBlend);
    const runBlend = smoothstep(2.0, 5.4, loco.speed);
    const sprintBlend = smoothstep(5.4, 8.3, loco.speed);

    // Pelvis height constraint & dynamic vertical oscillation
    const maxReach = (RIG_CONFIG.thighLength + RIG_CONFIG.shinLength) * 0.94;
    const reqDropL = Math.max(0, Math.hypot(lFwd, params.stanceHalfWidth * 0.15) - 0.16);
    const reqDropR = Math.max(0, Math.hypot(rFwd, params.stanceHalfWidth * 0.15) - 0.16);
    const maxReqHorizontal = Math.max(reqDropL, reqDropR);
    const strideDrop =
      Math.min(
        0.095,
        Math.max(0, maxReach - Math.sqrt(Math.max(0.25, maxReach * maxReach - maxReqHorizontal * maxReqHorizontal))) * 0.85
      ) *
      (1 - airBlend);

    const bobPhase = this.gaitPhase * TWO_PI * 2;
    const walkBob = -Math.cos(bobPhase) * 0.024 * loco.walkWeight;
    const runBob = Math.sin(bobPhase - 0.35) * (0.048 + sprintBlend * 0.022) * (loco.runWeight + loco.sprintWeight);
    const idleBob = breathWave * 0.005 * loco.idleWeight;
    const crouchRunOffset = (loco.runWeight * 0.042 + loco.sprintWeight * 0.064) * (1 - airBlend);
    const transitionDrop = stopBrace * 0.075 + pivotDip * 0.105;

    const riseFactor = smoothstep(-0.5, 4.5, loco.velocity.y);
    const airHipOffset = lerp(-0.02, 0.055, riseFactor) * airBlend;

    const targetHipY =
      RIG_CONFIG.neutralHipHeight -
      strideDrop -
      crouchRunOffset -
      transitionDrop +
      (walkBob + runBob + idleBob) * (1 - airBlend) +
      airHipOffset +
      landDip +
      impDrop;

    this.hipYSpring.step(targetHipY, 0.055, dt);

    const swingFactor = clamp(legSeparation / 0.68, -1.35, 1.35) * (1 - airBlend);
    const phaseSin = Math.sin(this.gaitPhase * TWO_PI);

    const targetHipSway =
      (weightShift + (phaseSin * 0.026 * loco.walkWeight + phaseSin * 0.012 * loco.runWeight)) *
      (1 - airBlend);
    const targetHipTwist =
      swingFactor * (0.12 * loco.walkWeight + 0.14 * loco.runWeight + 0.17 * loco.sprintWeight) +
      airBlend * this.jumpLeadSide * -0.14;
    const targetHipTilt =
      ((this.leftFoot.liftRatio - this.rightFoot.liftRatio) * -0.058 * moving + weightShift * 0.8) *
        (1 - airBlend) +
      airBlend * this.jumpLeadSide * -0.06;

    this.hipSwaySpring.step(targetHipSway, 0.095, dt);
    this.hipTwistSpring.step(targetHipTwist, 0.085, dt);
    this.hipTiltSpring.step(targetHipTilt, 0.095, dt);

    // Hips
    const hips = this.rig.bones.hips;
    hips.position.set(this.hipSwaySpring.value, this.hipYSpring.value, 0);
    hips.rotation.order = 'YXZ';
    hips.rotation.set(
      loco.leanPitchSpring.value * 0.34 + Math.min(0, landDip) * -1.4 + impPitch * 0.25,
      this.hipTwistSpring.value,
      this.hipTiltSpring.value + loco.leanRollSpring.value * 0.44 + impRoll * 0.22
    );

    // Upper-body layer: Spine & Chest counter-rotate + LEAD into new heading!
    const targetSpineTwist = -targetHipTwist * 0.82 + chestLead * 0.45;
    const targetChestTwist = -targetHipTwist * 0.90 + chestLead * 0.55;
    const stepLeanPulse = Math.sin(bobPhase) * 0.032 * (loco.runWeight + loco.sprintWeight) * (1 - airBlend);
    const targetSpinePitch =
      loco.leanPitchSpring.value * 0.66 +
      stepLeanPulse +
      breathWave * 0.014 * loco.idleWeight * (1 - airBlend) +
      Math.min(0, landDip) * -2.1 +
      impPitch * 0.72;
    const targetChestRoll =
      -this.hipTiltSpring.value * 0.68 + loco.leanRollSpring.value * 0.56 + impRoll * 0.78;

    this.spineTwistSpring.step(targetSpineTwist, 0.09, dt);
    this.spinePitchSpring.step(targetSpinePitch, 0.105, dt);
    this.chestTwistSpring.step(targetChestTwist, 0.082, dt);
    this.chestRollSpring.step(targetChestRoll, 0.095, dt);

    this.rig.bones.spine.rotation.order = 'YXZ';
    this.rig.bones.spine.rotation.set(
      this.spinePitchSpring.value * 0.52,
      this.spineTwistSpring.value,
      -this.hipTiltSpring.value * 0.32 + impRoll * 0.18
    );

    this.rig.bones.chest.rotation.order = 'YXZ';
    this.rig.bones.chest.rotation.set(
      this.spinePitchSpring.value * 0.48 + breathWave * 0.018 * loco.idleWeight * (1 - airBlend),
      this.chestTwistSpring.value,
      this.chestRollSpring.value
    );

    // Head stabilization + FAST anticipatory look-at into the intended direction!
    const targetHeadCounterYaw = clamp(-loco.yawRate * 0.10, -0.18, 0.18);
    this.headCounterYawSpring.step(targetHeadCounterYaw, 0.09, dt);

    const lowerTorsoYaw = this.hipTwistSpring.value + this.spineTwistSpring.value + this.chestTwistSpring.value;
    const desiredHeadLocalYaw = headLead - lowerTorsoYaw * 0.85 + this.headCounterYawSpring.value;
    this.rig.bones.neck.rotation.order = 'YXZ';
    this.rig.bones.neck.rotation.set(
      -loco.leanPitchSpring.value * 0.36 + Math.min(0, landDip) * 1.1 - impPitch * 0.28,
      clamp(desiredHeadLocalYaw * 0.48, -0.45, 0.45),
      -loco.leanRollSpring.value * 0.35 - impRoll * 0.25
    );
    this.rig.bones.head.rotation.order = 'YXZ';
    this.rig.bones.head.rotation.set(
      -loco.leanPitchSpring.value * 0.34 - breathWave * 0.012 * loco.idleWeight * (1 - airBlend) - impPitch * 0.20,
      clamp(desiredHeadLocalYaw * 0.52, -0.48, 0.48),
      -loco.leanRollSpring.value * 0.25 - impRoll * 0.18
    );

    // Arm drive + independent upper-body bracing mask (stops, cuts, bumps, landings!)
    const armGain = lerp(0.58, lerp(1.18, 1.48, sprintBlend), runBlend) * moving;
    let targetArmL = swingFactor * armGain;
    let targetArmR = -swingFactor * armGain;

    const baseElbow = lerp(-0.18, lerp(-1.46, -1.62, sprintBlend), runBlend);
    let targetElbowL =
      baseElbow + swingFactor * (0.18 + 0.14 * runBlend) * moving + breathWave * 0.012 * loco.idleWeight * (1 - airBlend);
    let targetElbowR =
      baseElbow - swingFactor * (0.18 + 0.14 * runBlend) * moving + breathWave * 0.012 * loco.idleWeight * (1 - airBlend);

    // Counterbalance flare during sharp turns
    const turnArmBias = clamp(loco.yawRate * 0.09, -0.18, 0.18) * runBlend;
    let targetAbductL = 0.08 + runBlend * 0.055 + Math.max(0, turnArmBias) + breathWave * 0.01 * loco.idleWeight;
    let targetAbductR = -0.08 - runBlend * 0.055 + Math.min(0, turnArmBias) - breathWave * 0.01 * loco.idleWeight;

    // Layer independent arm bracing for hard stops, 180° cuts, and wall bumps
    if (armBrace > 0.01) {
      targetArmL = lerp(targetArmL, -0.58, armBrace * 0.72);
      targetArmR = lerp(targetArmR, -0.58, armBrace * 0.72);
      targetElbowL = lerp(targetElbowL, -1.05, armBrace * 0.72);
      targetElbowR = lerp(targetElbowR, -1.05, armBrace * 0.72);
      targetAbductL += armBrace * 0.34;
      targetAbductR -= armBrace * 0.34;
    }

    // Airborne counterbalance pose
    if (airBlend > 0.01) {
      const lead = this.jumpLeadSide;
      const fallFactor = smoothstep(0.5, -5.0, loco.velocity.y);
      const airDriveArm = lerp(-1.15, -0.82, fallFactor);
      const airBackArm = lerp(0.62, -0.35, fallFactor);

      targetArmL = lerp(targetArmL, lead === 1 ? airBackArm : airDriveArm, airBlend);
      targetArmR = lerp(targetArmR, lead === 1 ? airDriveArm : airBackArm, airBlend);
      targetElbowL = lerp(targetElbowL, lerp(-1.25, -0.82, fallFactor), airBlend);
      targetElbowR = lerp(targetElbowR, lerp(-1.25, -0.82, fallFactor), airBlend);
      targetAbductL = lerp(targetAbductL, lerp(0.22, 0.42, fallFactor), airBlend);
      targetAbductR = lerp(targetAbductR, lerp(-0.22, -0.42, fallFactor), airBlend);
    }

    const targetWristL = -0.06 + (targetArmL - this.armSwingLSpring.value) * 0.35;
    const targetWristR = -0.06 + (targetArmR - this.armSwingRSpring.value) * 0.35;

    this.armSwingLSpring.step(targetArmL, 0.072, dt);
    this.armSwingRSpring.step(targetArmR, 0.072, dt);
    this.elbowLSpring.step(targetElbowL, 0.078, dt);
    this.elbowRSpring.step(targetElbowR, 0.078, dt);
    this.armAbductLSpring.step(targetAbductL, 0.105, dt);
    this.armAbductRSpring.step(targetAbductR, 0.105, dt);
    this.wristLSpring.step(clamp(targetWristL, -0.42, 0.35), 0.08, dt);
    this.wristRSpring.step(clamp(targetWristR, -0.42, 0.35), 0.08, dt);

    const upperArmL = this.rig.bones.upperArmL;
    const upperArmR = this.rig.bones.upperArmR;
    upperArmL.rotation.order = 'ZYX';
    upperArmR.rotation.order = 'ZYX';
    upperArmL.rotation.set(this.armSwingLSpring.value, -runBlend * 0.10, this.armAbductLSpring.value);
    upperArmR.rotation.set(this.armSwingRSpring.value, runBlend * 0.10, this.armAbductRSpring.value);

    this.rig.bones.forearmL.rotation.set(this.elbowLSpring.value, 0, -runBlend * 0.06);
    this.rig.bones.forearmR.rotation.set(this.elbowRSpring.value, 0, runBlend * 0.06);
    this.rig.bones.handL.rotation.set(this.wristLSpring.value, 0, 0.03);
    this.rig.bones.handR.rotation.set(this.wristRSpring.value, 0, -0.03);

    // Airborne leg targets
    const speedAir = clamp(loco.speed / 7.5, 0, 1);
    const fallBlend = smoothstep(1.2, -5.5, loco.velocity.y);
    const lead = this.jumpLeadSide;

    const leadLocalZ = lerp(0.30 + speedAir * 0.12, 0.16, fallBlend);
    const leadLocalY = lerp(0.36, 0.14, fallBlend);
    const trailLocalZ = lerp(-0.28 - speedAir * 0.10, -0.14, fallBlend);
    const trailLocalY = lerp(0.18, 0.06, fallBlend);

    this.airFootLX.step(params.stanceHalfWidth + 0.02, 0.08, dt);
    this.airFootRX.step(-params.stanceHalfWidth - 0.02, 0.08, dt);
    this.airFootLY.step(lead === 1 ? leadLocalY : trailLocalY, 0.075, dt);
    this.airFootLZ.step(lead === 1 ? leadLocalZ : trailLocalZ, 0.075, dt);
    this.airFootRY.step(lead === -1 ? leadLocalY : trailLocalY, 0.075, dt);
    this.airFootRZ.step(lead === -1 ? leadLocalZ : trailLocalZ, 0.075, dt);
    this.airPitchLSpring.step(lead === 1 ? lerp(0.28, -0.15, fallBlend) : lerp(0.58, 0.10, fallBlend), 0.08, dt);
    this.airPitchRSpring.step(lead === -1 ? lerp(0.28, -0.15, fallBlend) : lerp(0.58, 0.10, fallBlend), 0.08, dt);

    root.updateMatrixWorld(true);
    _rootQuat.copy(root.quaternion);
    _invRootQuat.copy(_rootQuat).invert();

    this._solveLegIK(
      'L',
      this.leftFoot,
      yaw,
      airBlend,
      this.airFootLX.value,
      this.airFootLY.value,
      this.airFootLZ.value,
      this.airPitchLSpring.value
    );
    this._solveLegIK(
      'R',
      this.rightFoot,
      yaw,
      airBlend,
      this.airFootRX.value,
      this.airFootRY.value,
      this.airFootRZ.value,
      this.airPitchRSpring.value
    );

    if (this.rig.contactShadow) {
      const dist = loco.distanceToGround;
      const scale = clamp(1.0 - dist * 0.22, 0.45, 1.05);
      this.rig.contactShadow.position.y = -dist + 0.008;
      this.rig.contactShadow.scale.set(scale, 1, scale * 1.1);
      this.rig.contactShadow.material.opacity = clamp(1.0 - dist * 0.34, 0.22, 1.0);
    }

    this.footDebug.left.world.set(this.leftFoot.worldX, this.leftFoot.worldY, this.leftFoot.worldZ);
    this.footDebug.left.target.set(this.leftFoot.targetX, this.leftFoot.targetY + RIG_CONFIG.ankleHeight, this.leftFoot.targetZ);
    this.footDebug.left.swinging = this.leftFoot.swinging;
    this.footDebug.left.contact = this.leftFoot.contactWeight;

    this.footDebug.right.world.set(this.rightFoot.worldX, this.rightFoot.worldY, this.rightFoot.worldZ);
    this.footDebug.right.target.set(this.rightFoot.targetX, this.rightFoot.targetY + RIG_CONFIG.ankleHeight, this.rightFoot.targetZ);
    this.footDebug.right.swinging = this.rightFoot.swinging;
    this.footDebug.right.contact = this.rightFoot.contactWeight;
  }

  _solveLegIK(suffix, foot, characterYaw, airBlend, airX, airY, airZ, airPitch) {
    const bones = this.rig.bones;
    const root = this.rig.root;
    const hipSocket = bones[`hipSocket${suffix}`];
    const thigh = bones[`thigh${suffix}`];
    const shin = bones[`shin${suffix}`];
    const footBone = bones[`foot${suffix}`];
    const toeBone = bones[`toe${suffix}`];

    hipSocket.getWorldPosition(_hipWorld);
    _targetWorld.set(foot.worldX, foot.worldY, foot.worldZ);

    if (airBlend > 0.001) {
      const airWorld = _localPos.set(airX, airY, airZ);
      root.localToWorld(airWorld);
      _targetWorld.lerp(airWorld, airBlend);
    }

    const poleYaw = characterYaw + foot.side * 0.045;
    _poleWorld.set(Math.sin(poleYaw), 0.14, Math.cos(poleYaw)).normalize();

    solveTwoBoneIK(
      _hipWorld,
      _targetWorld,
      RIG_CONFIG.thighLength,
      RIG_CONFIG.shinLength,
      _poleWorld,
      _kneeWorld,
      _upperQuat,
      _lowerQuat,
      _clampedAnkleWorld
    );

    _localPos.copy(_hipWorld);
    root.worldToLocal(_localPos);
    thigh.position.copy(_localPos);
    thigh.quaternion.copy(_invRootQuat).multiply(_upperQuat);

    _localPos.copy(_kneeWorld);
    root.worldToLocal(_localPos);
    shin.position.copy(_localPos);
    shin.quaternion.copy(_invRootQuat).multiply(_lowerQuat);

    _localPos.copy(_clampedAnkleWorld);
    root.worldToLocal(_localPos);
    footBone.position.copy(_localPos);

    const blendedPitch = lerp(foot.pitch, airPitch, airBlend);
    const blendedRoll = lerp(foot.roll, 0, airBlend);
    const blendedYaw = airBlend > 0.01 ? foot.yaw + deltaAngle(foot.yaw, characterYaw) * airBlend : foot.yaw;
    _eulerTmp.set(blendedPitch, blendedYaw, blendedRoll, 'YXZ');
    _footQuat.setFromEuler(_eulerTmp);
    footBone.quaternion.copy(_invRootQuat).multiply(_footQuat);

    toeBone.rotation.set(lerp(foot.toeBend, 0, airBlend), 0, 0);
  }
}
