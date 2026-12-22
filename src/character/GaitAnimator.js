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
import { GAIT_CONFIG, LOCOMOTION_CONFIG, RIG_CONFIG } from './rigConfig.js';

const _hipWorld = new THREE.Vector3();
const _targetWorld = new THREE.Vector3();
const _poleWorld = new THREE.Vector3();
const _kneeWorld = new THREE.Vector3();
const _clampedAnkleWorld = new THREE.Vector3();
const _upperQuat = new THREE.Quaternion();
const _lowerQuat = new THREE.Quaternion();
const _rootQuat = new THREE.Quaternion();
const _invRootQuat = new THREE.Quaternion();
const _parentWorldQuat = new THREE.Quaternion();
const _localPos = new THREE.Vector3();
const _footQuat = new THREE.Quaternion();
const _eulerTmp = new THREE.Euler();

function createFootState(sideSign, initOffsetX) {
  return {
    side: sideSign,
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
 * Evaluates a smooth C2 keyframe curve defined as [[t, value], ...].
 * Enables rich, staggered, overlapping human parkour poses without linear stiffness.
 */
function sampleCurve(keys, t) {
  if (t <= keys[0][0]) return keys[0][1];
  const last = keys.length - 1;
  if (t >= keys[last][0]) return keys[last][1];
  for (let i = 0; i < last; i++) {
    const [t0, v0] = keys[i];
    const [t1, v1] = keys[i + 1];
    if (t <= t1) {
      const u = (t - t0) / Math.max(1e-5, t1 - t0);
      return lerp(v0, v1, smootherstep(u));
    }
  }
  return keys[last][1];
}

/**
 * Rock-climber hold-and-reach waveform:
 * Holds solidly on grip for ~58% of cycle while body pulls past,
 * then lifts out & arcs smoothly up to the next hold for ~42%.
 * Returns { pos: -1..1 along climb axis, lift: 0..1 perpendicular outward }.
 */
function climbStepWave(phase) {
  const p = ((phase % 1) + 1) % 1;
  if (p < 0.58) {
    // Locked solidly against wall, drifting downward relative to rising torso
    const u = p / 0.58;
    return { pos: lerp(1, -1, u), lift: 0 };
  }
  // Lift off grip, arc smoothly outward & reach up to the next hold
  const u = (p - 0.58) / 0.42;
  return {
    pos: lerp(-1, 1, smootherstep(u)),
    lift: Math.sin(u * Math.PI),
  };
}

/**
 * GTA- & parkour-inspired procedural character animator:
 * - Dedicated transitions: Start lunge, L/R Stop heel-dig, 180° Plant-and-Cut pivot
 * - Dual-point heel+toe slope-conforming Foot IK (zero ramp clipping or hovering!)
 * - Wall-proximity arm brush / anti-clipping tuck
 * - Speed-Vault, Ledge Mantle, and Hand-over-Hand Wall Climb with world-space hand IK!
 * - Separated Upper/Lower body mask with anticipatory Head -> Chest -> Hip look-at
 * - Systemic physics impulse reactions (wall bumps, heavy landings, sharp cuts)
 */
export class GaitAnimator {
  constructor(rig) {
    this.rig = rig;
    this.leftFoot = createFootState(1, RIG_CONFIG.hipHalfWidth);
    this.rightFoot = createFootState(-1, -RIG_CONFIG.hipHalfWidth);

    this.gaitPhase = 0;
    this.playbackTimeScale = 1.0;
    this.idleTime = 0;
    this.lastSteppedSide = -1;
    this.stepCooldown = 0;
    this.onDustEvent = null;

    // Cross-fade snapshot state so parkour & mode transitions never pop for 1 frame
    this._lastMode = 'idle';
    this._fadeTime = 1.0;
    this._fadeDuration = 0.13;
    this._snapHipPos = new THREE.Vector3();
    this._snapQuats = {};
    this._snapPos = {};
    for (const name of Object.keys(this.rig.bones)) {
      this._snapQuats[name] = new THREE.Quaternion();
      this._snapPos[name] = new THREE.Vector3();
    }

    this.airBlendSpring = new SpringScalar(0);
    this.landDipSpring = new SpringScalar(0);
    this.jumpLeadSide = 1;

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
    this.landWideSpring = new SpringScalar(0);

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
    this.elbowLSpring = new SpringScalar(-0.18);
    this.elbowRSpring = new SpringScalar(-0.18);
    this.armAbductLSpring = new SpringScalar(0.085);
    this.armAbductRSpring = new SpringScalar(-0.085);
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
    this.edgeArmFlareSpring.reset(0);
    this.parkourJoltSpring.reset(0);
    this.landWideSpring.reset(0);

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

    // Velocity-scaled animation playback rate (matches actual ground speed so slow jogs and fast sprints stay locked)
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

  /**
   * Dual-point heel + toe ground sampling so feet conform flush onto ramps,
   * crests, and bottom entries with ZERO sinking or hovering!
   */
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

    // Only compute ramp pitch when heel and toe lie on a continuous sloped surface (< 0.22m diff)
    const diff = toeY - heelY;
    let slopePitch = 0;
    let surfaceY = midInfo.height;
    if (Math.abs(diff) < 0.22 && Math.abs(diff) > 0.008) {
      const span = RIG_CONFIG.heelOffset + RIG_CONFIG.ballOffset + RIG_CONFIG.toeLength * 0.5;
      slopePitch = clamp(-Math.atan2(diff, span), -0.45, 0.45);
      // Lift slightly along the cosine/sine thickness so neither sole corner sinks!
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
    const info = this._sampleSurface(level, x, z, loco.position.y);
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

    // Predict where the hip will be at touchdown + desired forward lead (never pull the target behind the hip!)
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

    const isRun = smoothstep(2.0, 5.2, loco.speed);
    const horizT = lerp(smootherstep(rawT), Math.pow(smootherstep(rawT), 0.90), isRun * 0.65);
    foot.worldX = lerp(foot.startX, foot.targetX, horizT);
    foot.worldZ = lerp(foot.startZ, foot.targetZ, horizT);
    foot.yaw = foot.startYaw + deltaAngle(foot.startYaw, foot.targetYaw) * horizT;

    // Sample actual ground beneath moving foot so swing never clips THROUGH a rising ramp!
    const underY = level ? level.getGroundHeightAt(foot.worldX, foot.worldZ, loco.position.y, 0.46, 0.02) : 0;
    const baseFloor = Math.max(lerp(foot.startY, foot.targetY, horizT), underY);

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
    if (rawT < 0.38) targetPitch = lerp(pushAngle, whipAngle, smoothstep(0.0, 0.38, rawT));
    else targetPitch = lerp(whipAngle, strikeAngle, smoothstep(0.38, 0.90, rawT));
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

      if (loco.speed > 5.4 && loco.isGrounded) {
        const s = clamp((loco.speed - 5.2) / 3.4, 0.25, 0.85);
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

    // Keep planted feet firmly on solid surface when balancing near an elevated ledge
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
      const t = clamp((-relFwd - 0.04) / 0.34, 0, 1);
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
    // Biomechanical duty factor is the fraction of a FULL 2-step gait cycle (L->L) a foot stays planted
    const cyclePeriod = stepPeriod * 2;
    const stanceDuration = clamp(cyclePeriod * duty, 0.135, 0.56);
    const swingDuration = clamp(cyclePeriod * (1 - duty), 0.16, lerp(0.42, 0.34, isSprinting));

    // Reach-safe half-span from hip (matches real human knee/hip geometry so stance never over-extends)
    const maxReachSpan = lerp(0.36, 0.48, isRunning);
    const idealHalfSpan = clamp(loco.speed * stanceDuration * 0.50, 0.09, maxReachSpan);
    const leadAheadTime = loco.speed > 0.25 ? Math.min(idealHalfSpan / Math.max(0.25, loco.speed), 0.22) : 0;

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

    const moveThreshold = lerp(0.09, idealHalfSpan * 0.90, smoothstep(0.08, 0.85, loco.speed));
    const maxSafeStanceReach = Math.max(0.42, Math.min(0.62, idealHalfSpan * 1.28));
    const yawThreshold = 0.44;

    const bothStance = !this.leftFoot.swinging && !this.rightFoot.swinging;
    // Keep L & R strictly alternating while matching real flight-phase overlap at higher speeds
    const minInterval = stepPeriod * lerp(0.72, 0.58, isRunning);

    const allowEmergency = this.stepCooldown <= stepPeriod * 0.28;
    const lForced = !this.leftFoot.swinging && (
      (allowEmergency && errL > maxSafeStanceReach && relFwdL < 0.04) ||
      (errL > maxSafeStanceReach * 1.48)
    );
    const rForced = !this.rightFoot.swinging && (
      (allowEmergency && errR > maxSafeStanceReach && relFwdR < 0.04) ||
      (errR > maxSafeStanceReach * 1.48)
    );

    const lastFoot = this.lastSteppedSide === 1 ? this.leftFoot : this.rightFoot;
    const lastSwingProg = lastFoot.swinging ? lastFoot.swingTime / lastFoot.swingDuration : 1;
    // Allow true running flight phase once the previously launched foot has progressed sufficiently
    const canOverlap = (isRunning > 0.15 || loco.speed > 2.2) && lastSwingProg > lerp(0.62, 0.44, isSprinting);

    if (lForced || rForced || ((bothStance || canOverlap) && this.stepCooldown <= 0)) {
      const lNeeds = lForced || (!this.leftFoot.swinging && (errL > moveThreshold || yawErrL > yawThreshold));
      const rNeeds = rForced || (!this.rightFoot.swinging && (errR > moveThreshold || yawErrR > yawThreshold));

      if (lNeeds || rNeeds) {
        let pickLeft;
        if (lNeeds && rNeeds) {
          // Strongly favor strict L/R alternation when both legs qualify
          const scoreL = errL + yawErrL * 0.25 + (this.lastSteppedSide === -1 ? 0.32 : 0);
          const scoreR = errR + yawErrR * 0.25 + (this.lastSteppedSide === 1 ? 0.32 : 0);
          pickLeft = scoreL >= scoreR;
        } else {
          pickLeft = lNeeds;
        }

        // Extra anti-double-step guard when moving forward steadily
        const otherIsFresh =
          (pickLeft ? this.rightFoot.swinging && this.rightFoot.swingTime < stepPeriod * 0.45 : this.leftFoot.swinging && this.leftFoot.swingTime < stepPeriod * 0.45);
        const emergencyOverride = (pickLeft && errL > maxSafeStanceReach * 1.48) || (!pickLeft && errR > maxSafeStanceReach * 1.48);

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
          const scaledHeight = stepHeight * clamp(stepDist / 0.26, 0.45, 1.12);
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

  _syncFeetOnLanding(loco, level, stanceHalfWidth, impact = 0.4) {
    const yaw = loco.yawSpring.value;
    const leftX = Math.cos(yaw);
    const leftZ = -Math.sin(yaw);
    const fwdX = Math.sin(yaw);
    const fwdZ = Math.cos(yaw);
    // Slightly wider, staggered athletic stance to soak vertical shock cleanly
    const widenedHalf = stanceHalfWidth + impact * 0.068;
    const lead = clamp(loco.speed * 0.036 + impact * 0.06, 0.02, 0.25);

    const leadFoot = this.jumpLeadSide === 1 ? this.leftFoot : this.rightFoot;
    const trailFoot = this.jumpLeadSide === 1 ? this.rightFoot : this.leftFoot;

    for (const [f, mult] of [[leadFoot, 1], [trailFoot, -0.58]]) {
      f.swinging = false;
      let fx = loco.position.x + leftX * (f.side * widenedHalf) + fwdX * lead * mult;
      let fz = loco.position.z + leftZ * (f.side * widenedHalf) + fwdZ * lead * mult;
      if (level && loco.position.y > 0.18) {
        const clamped = level.clampFootToLedge(fx, fz, loco.position.x, loco.position.z, loco.position.y);
        fx = clamped.x;
        fz = clamped.z;
      }
      f.worldX = fx;
      f.worldZ = fz;
      f.yaw = yaw;
      const plane = this._sampleFootPlane(level, f, loco.position.y);
      f.surfaceY = plane.surfaceY;
      f.surfNx = plane.nx;
      f.surfNy = plane.ny;
      f.surfNz = plane.nz;
      f.worldY = plane.surfaceY + RIG_CONFIG.ankleHeight;
      f.pitch = plane.slopePitch + (mult > 0 ? -0.16 - impact * 0.08 : 0.10 + impact * 0.06);
      f.roll = plane.slopeRoll;
      f.toeBend = mult > 0 ? 0.18 * impact : -0.14 * impact;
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

  _solveLegWorldIKCustomPole(suffix, targetWorld, poleWorld, footPitch, footYaw, footRoll, toeBend) {
    const bones = this.rig.bones;
    const root = this.rig.root;
    const hipSocket = bones[`hipSocket${suffix}`];
    const thigh = bones[`thigh${suffix}`];
    const shin = bones[`shin${suffix}`];
    const footBone = bones[`foot${suffix}`];
    const toeBone = bones[`toe${suffix}`];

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

    _eulerTmp.set(footPitch, footYaw, footRoll, 'YXZ');
    _footQuat.setFromEuler(_eulerTmp);
    footBone.quaternion.copy(_invRootQuat).multiply(_footQuat);
    toeBone.rotation.set(toeBend, 0, 0);
  }

  // ------------------------------------------------------------------
  // Dedicated Multi-Beat Human Parkour Animators
  // ------------------------------------------------------------------
  _animateVault(loco) {
    const p = loco.parkour;
    const t = clamp(loco.modeTimer / Math.max(0.01, loco.modeDuration), 0, 1);
    const yaw = loco.yawSpring.value;
    const root = this.rig.root;
    const h = p.handSide; // +1 left hand plants, -1 right hand plants

    root.position.set(loco.position.x, loco.position.y, loco.position.z);
    root.rotation.set(0, yaw, 0);
    root.updateMatrixWorld(true);

    // 5-beat overlapping human bench vault (1.08s):
    // gather -> weight-absorbing hand plant -> staggered scissor sweep -> push-off -> cushioned absorb
    const hipY = sampleCurve([
      [0.00, 0.88], [0.16, 0.78], [0.34, 0.90], [0.54, 0.94], [0.74, 0.86], [0.88, 0.76], [1.00, 0.89]
    ], t);
    const hipPitch = sampleCurve([
      [0.00, 0.14], [0.18, 0.34], [0.40, 0.44], [0.64, 0.36], [0.84, 0.18], [1.00, 0.14]
    ], t);
    const hipRoll = sampleCurve([
      [0.00, 0.00], [0.22, h * 0.18], [0.46, h * 0.44], [0.68, h * 0.28], [0.86, 0.04], [1.00, 0.00]
    ], t);
    const hipYaw = sampleCurve([
      [0.00, 0.00], [0.26, -h * 0.22], [0.52, -h * 0.34], [0.76, -h * 0.12], [1.00, 0.00]
    ], t);

    const spinePitch = sampleCurve([
      [0.00, 0.10], [0.18, 0.28], [0.44, 0.32], [0.72, 0.22], [0.88, 0.20], [1.00, 0.12]
    ], t);
    const spineYaw = sampleCurve([
      [0.00, 0.00], [0.28, h * 0.14], [0.54, h * 0.22], [0.80, 0.06], [1.00, 0.00]
    ], t);
    const headPitch = sampleCurve([
      [0.00, -0.05], [0.18, -0.26], [0.48, -0.32], [0.78, -0.18], [1.00, -0.06]
    ], t);

    const jolt = this.parkourJoltSpring.value;
    this.rig.bones.hips.position.set(-h * sampleCurve([[0,0],[0.45,0.08],[0.78,0.02],[1,0]], t), hipY + jolt * 0.085, 0);
    this.rig.bones.hips.rotation.order = 'YXZ';
    this.rig.bones.hips.rotation.set(hipPitch - jolt * 0.14, hipYaw, hipRoll);
    this.rig.bones.spine.rotation.set((spinePitch - jolt * 0.18) * 0.55, spineYaw * 0.55, -hipRoll * 0.32);
    this.rig.bones.chest.rotation.set((spinePitch - jolt * 0.18) * 0.45, spineYaw * 0.65, -hipRoll * 0.24);
    this.rig.bones.neck.rotation.set(headPitch * 0.55, -spineYaw * 0.4, 0);
    this.rig.bones.head.rotation.set(headPitch * 0.45, -spineYaw * 0.35, 0);
    root.updateMatrixWorld(true);
    _rootQuat.copy(root.quaternion);
    _invRootQuat.copy(_rootQuat).invert();

    const plantSuffix = h === 1 ? 'L' : 'R';
    const freeSuffix = h === 1 ? 'R' : 'L';
    const leftX = -p.nz;
    const leftZ = p.nx;

    // Planting palm locks SOLIDLY onto the bench surface during [0.16..0.68], reaches in before, lifts off after!
    const plantBlend = sampleCurve([
      [0.00, 0.0], [0.16, 1.0], [0.64, 1.0], [0.80, 0.0], [1.00, 0.0]
    ], t);
    const plantX = p.wallX - p.nx * 0.24 + leftX * (h * 0.16);
    const plantZ = p.wallZ - p.nz * 0.24 + leftZ * (h * 0.16);
    const plantY = p.topY + 0.06;

    if (plantBlend > 0.05) {
      const armPole = _poleWorld.set(p.nx * 0.72 + leftX * (h * 0.35), 0.18, p.nz * 0.72 + leftZ * (h * 0.35)).normalize();
      const target = _targetWorld.set(plantX, plantY + (1 - plantBlend) * 0.26, plantZ);
      this._solveArmWorldIK(plantSuffix, target, armPole);
      this.rig.bones[`hand${plantSuffix}`].rotation.set(-0.65 * plantBlend, 0, 0);
    } else {
      const upper = this.rig.bones[`upperArm${plantSuffix}`];
      upper.rotation.order = 'ZYX';
      upper.rotation.set(sampleCurve([[0,-0.45],[0.15,-1.05],[0.80,-0.75],[1.0,-0.35]], t), 0, h * 0.18);
      this.rig.bones[`forearm${plantSuffix}`].rotation.set(sampleCurve([[0,-0.85],[0.8,-1.15],[1,-0.95]], t), 0, 0);
      this.rig.bones[`hand${plantSuffix}`].rotation.set(-0.1, 0, 0);
    }

    // Free arm sweeps forward & outward for expressive athletic counterbalance
    const freeUpper = this.rig.bones[`upperArm${freeSuffix}`];
    freeUpper.rotation.order = 'ZYX';
    freeUpper.rotation.set(
      sampleCurve([[0, 0.35], [0.24, -0.65], [0.52, -1.28], [0.78, -0.75], [1.0, 0.28]], t),
      0,
      -h * sampleCurve([[0, 0.12], [0.25, 0.38], [0.52, 0.68], [0.80, 0.28], [1.0, 0.12]], t)
    );
    this.rig.bones[`forearm${freeSuffix}`].rotation.set(
      sampleCurve([[0, -1.15], [0.50, -0.72], [1.0, -1.22]], t),
      0,
      0
    );

    // Staggered SCISSOR legs: lead leg sweeps cleanly sideways over bench FIRST, trail leg follows ~0.10s behind!
    const sideDir = -h;
    const leadSfx = sideDir === 1 ? 'L' : 'R';
    const trailSfx = sideDir === 1 ? 'R' : 'L';

    // Lead leg (higher, earlier peak!)
    const leadX = sideDir * sampleCurve([[0, 0.10], [0.20, 0.22], [0.44, 0.56], [0.68, 0.38], [0.86, 0.12], [1.0, 0.10]], t);
    const leadY = sampleCurve([[0, 0.08], [0.18, 0.26], [0.42, 0.66], [0.64, 0.50], [0.84, 0.10], [1.0, 0.09]], t);
    const leadZ = sampleCurve([[0, 0.14], [0.22, -0.18], [0.46, 0.16], [0.70, 0.34], [0.88, 0.18], [1.0, 0.06]], t);
    _targetWorld.set(leadX, leadY, leadZ);
    root.localToWorld(_targetWorld);
    this._solveLegWorldIK(leadSfx, _targetWorld, sampleCurve([[0,-0.15],[0.45,0.42],[0.80,-0.18],[1.0,0.0]], t), yaw, 0, 0);

    // Trailing leg (follows ~0.11 later!)
    const trailX = -sideDir * 0.10 + sideDir * sampleCurve([[0, 0.0], [0.30, 0.16], [0.56, 0.50], [0.78, 0.28], [0.92, 0.02], [1.0, 0.0]], t);
    const trailY = sampleCurve([[0, 0.10], [0.26, 0.18], [0.54, 0.62], [0.74, 0.44], [0.90, 0.10], [1.0, 0.09]], t);
    const trailZ = sampleCurve([[0, -0.20], [0.30, -0.28], [0.58, -0.02], [0.80, 0.18], [0.94, 0.08], [1.0, -0.08]], t);
    _targetWorld.set(trailX, trailY, trailZ);
    root.localToWorld(_targetWorld);
    this._solveLegWorldIK(trailSfx, _targetWorld, sampleCurve([[0,0.38],[0.54,0.52],[0.84,-0.12],[1.0,0.08]], t), yaw, 0, 0);

    if (this.rig.contactShadow) {
      const dist = loco.distanceToGround;
      this.rig.contactShadow.position.y = -dist + 0.008;
      this.rig.contactShadow.scale.setScalar(clamp(1.0 - dist * 0.22, 0.45, 1.0));
      this.rig.contactShadow.material.opacity = clamp(1.0 - dist * 0.34, 0.25, 0.9);
    }
  }

  _animateMantle(loco) {
    const p = loco.parkour;
    // Start straight at Beat 3 (pull-up) when flowing out of wall climbing!
    const t = p.startFromClimb
      ? lerp(0.28, 1.0, clamp(loco.modeTimer / Math.max(0.01, loco.modeDuration * 0.72), 0, 1))
      : clamp(loco.modeTimer / Math.max(0.01, loco.modeDuration), 0, 1);

    const yaw = loco.yawSpring.value;
    const root = this.rig.root;

    root.position.set(loco.position.x, loco.position.y, loco.position.z);
    root.rotation.set(0, yaw, 0);
    root.updateMatrixWorld(true);

    // 6-beat human ledge grab -> hang swing -> pause/look up -> pull-up heave -> knee hook & palm press -> stand!
    const hipY = sampleCurve([
      [0.00, 0.88], [0.16, 0.86], [0.32, 0.84], [0.56, 0.82], [0.74, 0.78], [0.88, 0.88], [1.00, RIG_CONFIG.neutralHipHeight]
    ], t);
    const hipPitch = sampleCurve([
      [0.00, -0.10], [0.18, -0.14], [0.32, -0.06], [0.54, 0.18], [0.72, 0.46], [0.86, 0.18], [1.00, 0.00]
    ], t);
    const spinePitch = sampleCurve([
      [0.00, -0.08], [0.20, -0.12], [0.36, -0.02], [0.56, 0.28], [0.74, 0.42], [0.88, 0.14], [1.00, 0.02]
    ], t);
    const headPitch = sampleCurve([
      [0.00, -0.42], [0.24, -0.52], [0.48, -0.36], [0.70, -0.34], [0.86, -0.10], [1.00, 0.00]
    ], t);

    // Subtle lateral effort shift when hooking the LEFT leg up onto the ledge!
    const hipSway = sampleCurve([
      [0.00, 0.00], [0.32, 0.00], [0.56, -0.035], [0.72, 0.045], [0.88, 0.015], [1.00, 0.00]
    ], t);

    const jolt = this.parkourJoltSpring.value;
    this.rig.bones.hips.position.set(hipSway, hipY + jolt * 0.11, 0);
    this.rig.bones.hips.rotation.order = 'YXZ';
    this.rig.bones.hips.rotation.set(hipPitch - jolt * 0.22, 0, sampleCurve([[0,0],[0.62,0.06],[0.76,-0.08],[1,0]], t));
    this.rig.bones.spine.rotation.set((spinePitch - jolt * 0.24) * 0.55, 0, 0);
    this.rig.bones.chest.rotation.set((spinePitch - jolt * 0.24) * 0.45, 0, 0);
    this.rig.bones.neck.rotation.set(headPitch * 0.55, 0, 0);
    this.rig.bones.head.rotation.set(headPitch * 0.45, 0, 0);
    root.updateMatrixWorld(true);
    _rootQuat.copy(root.quaternion);
    _invRootQuat.copy(_rootQuat).invert();

    const leftX = -p.nz;
    const leftZ = p.nx;

    // BOTH palms stay locked solidly on the exact ledge edge until Beat 5 (0.80 -> 0.96 release!)
    const palmRelease = smoothstep(0.80, 0.97, t);
    const palmSlideIn = smoothstep(0.46, 0.72, t) * 0.14; // Palms slide flat onto deck during press
    const palmPole = _poleWorld.set(p.nx * 0.78, -0.25, p.nz * 0.78).normalize();
    for (const [suffix, side] of [['L', 1], ['R', -1]]) {
      if (palmRelease < 0.94) {
        const hx = p.wallX - p.nx * (0.08 + palmSlideIn) + leftX * (side * 0.25);
        const hz = p.wallZ - p.nz * (0.08 + palmSlideIn) + leftZ * (side * 0.25);
        const hy = p.topY + 0.045 + palmRelease * 0.20;
        this._solveArmWorldIK(suffix, _targetWorld.set(hx, hy, hz), palmPole);
        this.rig.bones[`hand${suffix}`].rotation.set(lerp(-0.20, -0.95, palmSlideIn / 0.14), 0, 0);
      } else {
        const u = this.rig.bones[`upperArm${suffix}`];
        u.rotation.order = 'ZYX';
        u.rotation.set(lerp(-0.25, 0, (palmRelease - 0.94) / 0.06), 0, side * 0.09);
        this.rig.bones[`forearm${suffix}`].rotation.set(-0.18, 0, 0);
        this.rig.bones[`hand${suffix}`].rotation.set(-0.06, 0, 0);
      }
    }

    // Dangling legs -> swing during hang -> wall brace -> LEFT KNEE HOOK onto deck -> stand!
    const swingZ = sampleCurve([
      [0.00, -0.06], [0.16, 0.08], [0.28, -0.14], [0.46, 0.06], [0.68, 0.28], [0.84, 0.08], [1.00, 0.0]
    ], t);

    // Left leg hooks UP onto the top deck first (0.54-0.78)!
    const lY = sampleCurve([
      [0.00, 0.08], [0.20, 0.16], [0.40, 0.28], [0.64, 0.46], [0.78, 0.14], [0.90, RIG_CONFIG.ankleHeight], [1.00, RIG_CONFIG.ankleHeight]
    ], t);
    const lZ = sampleCurve([
      [0.00, -0.05], [0.22, 0.10], [0.42, 0.16], [0.66, 0.34], [0.80, 0.16], [0.92, 0.02], [1.00, 0.00]
    ], t);
    _targetWorld.set(0.14, lY, lZ + swingZ * 0.35);
    root.localToWorld(_targetWorld);
    this._solveLegWorldIK('L', _targetWorld, sampleCurve([[0,0.45],[0.30,0.28],[0.68,-0.16],[1,0]], t), yaw, 0, 0);

    // Right leg trails/pushes against the wall face then lifts cleanly OVER the front lip onto the deck!
    const rY = sampleCurve([
      [0.00, 0.04], [0.22, 0.08], [0.44, 0.14], [0.64, 0.30], [0.76, 0.44], [0.88, 0.18], [0.96, RIG_CONFIG.ankleHeight], [1.00, RIG_CONFIG.ankleHeight]
    ], t);
    const rZ = sampleCurve([
      [0.00, -0.10], [0.22, 0.04], [0.44, -0.12], [0.64, -0.20], [0.76, -0.10], [0.88, 0.04], [0.96, 0.00], [1.00, 0.00]
    ], t);
    _targetWorld.set(-0.14, rY, rZ + swingZ * 0.30);
    root.localToWorld(_targetWorld);
    this._solveLegWorldIK('R', _targetWorld, sampleCurve([[0,0.52],[0.45,0.40],[0.72,0.16],[0.88,-0.08],[1,0]], t), yaw, 0, 0);

    if (this.rig.contactShadow) {
      this.rig.contactShadow.position.y = 0.008;
      this.rig.contactShadow.scale.setScalar(1.0);
      this.rig.contactShadow.material.opacity = smoothstep(0.68, 0.96, t) * 0.95;
    }
  }

  _animateClimb(loco) {
    const p = loco.parkour;
    const yaw = loco.yawSpring.value;
    const root = this.rig.root;

    root.position.set(loco.position.x, loco.position.y, loco.position.z);
    root.rotation.set(0, yaw, 0);
    root.updateMatrixWorld(true);

    // Stepped lock-and-heave rock-climber cycle (holds firmly while torso pulls past!)
    const handL = climbStepWave(loco.climbPhase);
    const handR = climbStepWave(loco.climbPhase + 0.5);
    const footL = climbStepWave(loco.climbPhase + 0.5);
    const footR = climbStepWave(loco.climbPhase);

    // Pelvis shifts smoothly toward the actively pulling side + subtle heave bob
    const sway = (handL.pos - handR.pos) * -0.028;
    const effortBob = (handL.lift + handR.lift) * 0.032;

    this.rig.bones.hips.position.set(sway, 0.90 + effortBob, 0);
    this.rig.bones.hips.rotation.order = 'YXZ';
    this.rig.bones.hips.rotation.set(-0.08, (handL.pos - handR.pos) * 0.06, sway * 0.8);
    this.rig.bones.spine.rotation.set(-0.06, -(handL.pos - handR.pos) * 0.05, -sway * 0.5);
    this.rig.bones.chest.rotation.set(-0.09, -(handL.pos - handR.pos) * 0.04, 0);
    // Head looks UP toward the reaching hand / top edge!
    this.rig.bones.neck.rotation.set(-0.36, (handL.lift - handR.lift) * 0.14, 0);
    this.rig.bones.head.rotation.set(-0.28, (handL.lift - handR.lift) * 0.12, 0);
    root.updateMatrixWorld(true);
    _rootQuat.copy(root.quaternion);
    _invRootQuat.copy(_rootQuat).invert();

    const leftX = -p.nz;
    const leftZ = p.nx;
    const faceOffX = p.wallX + p.nx * 0.095;
    const faceOffZ = p.wallZ + p.nz * 0.095;
    const poleArm = _poleWorld.set(p.nx * 0.85, -0.35, p.nz * 0.85).normalize();

    for (const [suffix, side, w] of [['L', 1, handL], ['R', -1, handR]]) {
      const lift = w.lift * 0.14;
      const hx = faceOffX + p.nx * lift + leftX * (side * 0.25);
      const hz = faceOffZ + p.nz * lift + leftZ * (side * 0.25);
      const hy = Math.min(p.topY + 0.04, loco.position.y + 1.48 + w.pos * 0.24);
      this._solveArmWorldIK(suffix, _targetWorld.set(hx, hy, hz), poleArm);
      this.rig.bones[`hand${suffix}`].rotation.set(-0.25, 0, 0);
    }

    for (const [suffix, side, w] of [['L', 1, footL], ['R', -1, footR]]) {
      const lift = w.lift * 0.13;
      const fx = faceOffX + p.nx * (0.04 + lift) + leftX * (side * 0.19);
      const fz = faceOffZ + p.nz * (0.04 + lift) + leftZ * (side * 0.19);
      const fy = Math.max(0.14, loco.position.y + 0.30 + w.pos * 0.24);

      _poleWorld.set(
        -p.nx * 0.30 + leftX * (side * 0.92),
        0.24,
        -p.nz * 0.30 + leftZ * (side * 0.92)
      ).normalize();
      this._solveLegWorldIKCustomPole(suffix, _targetWorld.set(fx, fy, fz), _poleWorld, 0.28, yaw, 0, -0.28);
    }

    if (this.rig.contactShadow) {
      this.rig.contactShadow.material.opacity = 0.0;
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

  _capturePoseSnapshot() {
    for (const [name, bone] of Object.entries(this.rig.bones)) {
      this._snapQuats[name].copy(bone.quaternion);
      this._snapPos[name].copy(bone.position);
    }
    this._fadeTime = 0;
  }

  _applyPoseFade(dt) {
    if (this._fadeTime >= this._fadeDuration) return;
    this._fadeTime += dt;
    const alpha = smootherstep(clamp(this._fadeTime / this._fadeDuration, 0, 1));
    for (const [name, bone] of Object.entries(this.rig.bones)) {
      bone.quaternion.slerpQuaternions(this._snapQuats[name], bone.quaternion, alpha);
      if (name === 'hips' || name.startsWith('thigh') || name.startsWith('shin') || name.startsWith('foot')) {
        bone.position.lerpVectors(this._snapPos[name], bone.position, alpha);
      }
    }
  }

  update(dt, loco, level) {
    this.idleTime += dt;

    // Trigger smooth bone cross-fade whenever switching into or out of parkour modes
    const isParkourMode = (m) => m === 'vault' || m === 'mantle' || m === 'climb';
    if (this._lastMode !== loco.locoMode) {
      if (isParkourMode(this._lastMode) || isParkourMode(loco.locoMode)) {
        this._capturePoseSnapshot();
      }
      this._lastMode = loco.locoMode;
    }

    // Trigger dust & jolt events on parkour transitions and exact contact beats!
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
      const mult = pi.kind === 'catch' ? -5.8 : pi.kind === 'plant' ? -4.2 : -3.2;
      this.parkourJoltSpring.velocity += mult * pi.strength;
      this._emitDust(pi.x, pi.y, pi.z, pi.kind === 'catch' ? 6 : 4, 0.55 + pi.strength * 0.75, pi.nx * 0.4, pi.nz * 0.4);
    }
    this.parkourJoltSpring.step(0, 0.14, dt);

    // Delegate cleanly to dedicated parkour animators with cross-fade!
    if (loco.locoMode === 'vault' && loco.parkour) {
      this._animateVault(loco);
      this._applyPoseFade(dt);
      return;
    }
    if (loco.locoMode === 'mantle' && loco.parkour) {
      this._animateMantle(loco);
      this._applyPoseFade(dt);
      return;
    }
    if (loco.locoMode === 'climb' && loco.parkour) {
      this._animateClimb(loco);
      this._applyPoseFade(dt);
      return;
    }

    const params = this._getCurrentGaitParams(loco);
    const yaw = loco.yawSpring.value;
    const fwdX = Math.sin(yaw);
    const fwdZ = Math.cos(yaw);

    if (loco.isGrounded) {
      this._updateSteppingLogic(dt, loco, level, params);
    }
    this._updateGaitPhase(dt, loco, params);

    // Compute leg positions AFTER stepping update (eliminates 1-substep leg-to-arm phase lag!)
    const lFwd = (this.leftFoot.worldX - loco.position.x) * fwdX + (this.leftFoot.worldZ - loco.position.z) * fwdZ;
    const rFwd = (this.rightFoot.worldX - loco.position.x) * fwdX + (this.rightFoot.worldZ - loco.position.z) * fwdZ;

    if (loco.justStarted) {
      this.impulsePitchSpring.velocity += 2.6 * loco.modeIntensity;
      this.impulseDropSpring.velocity -= 0.45 * loco.modeIntensity;
      this._emitDust(loco.position.x, loco.groundHeight, loco.position.z, 3, 0.45 + loco.modeIntensity * 0.35, -fwdX, -fwdZ);
    }
    if (loco.justStopped) {
      loco.stopFootSide = lFwd >= rFwd ? 1 : -1;
      this.impulsePitchSpring.velocity -= 2.9 * loco.modeIntensity;
      this.impulseArmSpring.velocity += 4.2 * loco.modeIntensity;
      const plant = loco.stopFootSide === 1 ? this.leftFoot : this.rightFoot;
      this._emitDust(plant.worldX, plant.surfaceY, plant.worldZ, 5, 0.65 + loco.modeIntensity * 0.55, fwdX * 0.8, fwdZ * 0.8);
    }
    if (loco.justPivoted) {
      loco.stopFootSide = loco.pivotTurnSign === 1 ? -1 : 1;
      this.impulsePitchSpring.velocity -= 2.2 * loco.modeIntensity;
      this.impulseRollSpring.velocity += loco.pivotTurnSign * -3.6 * loco.modeIntensity;
      this.impulseDropSpring.velocity -= 1.15 * loco.modeIntensity;
      this.impulseArmSpring.velocity += 5.0 * loco.modeIntensity;
      this._emitDust(loco.position.x, loco.groundHeight, loco.position.z, 6, 0.75 + loco.modeIntensity * 0.55, loco.velocity.x * 0.25, loco.velocity.z * 0.25);
    }
    if (loco.bumpEvent) {
      const b = loco.bumpEvent;
      this.impulsePitchSpring.velocity += b.localZ * 6.5 * b.strength;
      this.impulseRollSpring.velocity += -b.localX * 6.0 * b.strength;
      this.impulseDropSpring.velocity -= 1.3 * b.strength;
      this.impulseArmSpring.velocity += 6.2 * b.strength;
      this._emitDust(b.worldX, loco.groundHeight, b.worldZ, 4, 0.55 + b.strength * 0.65, b.nx, b.nz);
    }
    if (loco.justJumped) {
      this.jumpLeadSide = this.lastSteppedSide === 1 ? -1 : 1;
      // Snappy athletic push-off extension + subtle backward dust burst off the edge/floor
      this.landDipSpring.velocity += 1.65;
      this.impulsePitchSpring.velocity += 1.9;
      this._emitDust(loco.position.x, loco.groundHeight, loco.position.z, 5, 0.72, -fwdX * 0.45, -fwdZ * 0.45);
    }
    if (loco.justLanded) {
      const impact = clamp(loco.landImpactSpeed / 10.2, 0.22, 1.0);
      const heavyCurve = impact * impact * 0.55 + impact * 0.45;
      // Critically-damped squat depth (~0.13m light hop, ~0.21m full jump, ~0.30m high drop)
      this.landDipSpring.value = Math.min(this.landDipSpring.value, -0.095 * heavyCurve);
      this.landDipSpring.velocity = -5.2 * heavyCurve;
      this.impulsePitchSpring.velocity += 5.4 * heavyCurve;
      this.impulseArmSpring.velocity += 7.4 * heavyCurve;
      this.edgeArmFlareSpring.velocity += 5.2 * heavyCurve;
      this.landWideSpring.value = Math.max(this.landWideSpring.value, 0.06 * heavyCurve);
      this._syncFeetOnLanding(loco, level, params.stanceHalfWidth, heavyCurve);
      this._emitDust(
        loco.position.x,
        loco.groundHeight,
        loco.position.z,
        Math.round(5 + heavyCurve * 9),
        0.65 + heavyCurve * 1.05,
        0,
        0
      );
    }
    if (loco.landingEdgeHit) {
      const e = loco.landingEdgeHit;
      const nlX = Math.cos(yaw);
      const nlZ = -Math.sin(yaw);
      const inLocalX = e.nx * nlX + e.nz * nlZ;
      const inLocalZ = e.nx * fwdX + e.nz * fwdZ;
      // Teeter slightly away from the drop-off edge & flare arms to catch balance!
      this.impulsePitchSpring.velocity += -inLocalZ * 5.8 * e.strength;
      this.impulseRollSpring.velocity += inLocalX * 5.4 * e.strength;
      this.landDipSpring.velocity -= 1.65 * e.strength;
      this.edgeArmFlareSpring.velocity += 7.8 * e.strength;
      this._emitDust(
        loco.position.x - e.nx * 0.22,
        loco.groundHeight,
        loco.position.z - e.nz * 0.22,
        6,
        0.78 + e.strength * 0.65,
        -e.nx * 0.6,
        -e.nz * 0.6
      );
    }

    const airBlend = this.airBlendSpring.step(loco.isGrounded ? 0 : 1, loco.isGrounded ? 0.055 : 0.052, dt);
    const landDip = this.landDipSpring.step(0, 0.205, dt);
    const stopBrace = this.stopBraceSpring.step(loco.locoMode === 'stop' ? loco.modeIntensity : 0, 0.09, dt);
    const pivotDip = this.pivotDipSpring.step(loco.locoMode === 'pivot' ? loco.modeIntensity : 0, 0.08, dt);

    const impPitch = this.impulsePitchSpring.step(0, 0.175, dt);
    const impRoll = this.impulseRollSpring.step(0, 0.185, dt);
    const impDrop = this.impulseDropSpring.step(0, 0.145, dt);
    const impArm = clamp(this.impulseArmSpring.step(0, 0.19, dt), 0, 1.35);
    const edgeTargetFlare = loco.isGrounded && loco.edgeInfo ? loco.edgeInfo.weight * (0.28 + Math.abs(Math.sin(this.idleTime * 2.8)) * 0.06) : 0;
    const edgeFlare = clamp(this.edgeArmFlareSpring.step(edgeTargetFlare, 0.14, dt), 0, 1.25);
    this.landWideSpring.step(0, 0.24, dt);

    const headLead = this.headLeadSpring.step(loco.headLeadYaw, 0.062, dt);
    const chestLead = this.chestLeadSpring.step(loco.chestLeadYaw, 0.095, dt);
    const armBrace = this.armBraceSpring.step(Math.max(stopBrace * 0.9, pivotDip * 0.85, impArm * 0.85, edgeFlare * 0.45), 0.09, dt);

    const root = this.rig.root;
    root.position.set(loco.position.x, loco.position.y, loco.position.z);
    root.quaternion.copy(loco.quaternion);
    root.updateMatrixWorld(true);

    const breathWave = Math.sin(this.idleTime * 1.65);
    const weightShift = Math.sin(this.idleTime * 0.65) * 0.013 * loco.idleWeight;
    const legSeparation = lFwd - rFwd;

    const moving = (1 - loco.idleWeight) * (1 - airBlend);
    const runBlend = smoothstep(LOCOMOTION_CONFIG.walkSpeed, LOCOMOTION_CONFIG.runSpeed, loco.speed);
    const sprintBlend = smoothstep(LOCOMOTION_CONFIG.runSpeed, LOCOMOTION_CONFIG.sprintSpeed, loco.speed);

    const maxReach = (RIG_CONFIG.thighLength + RIG_CONFIG.shinLength) * 0.94;
    const reqDropL = Math.max(0, Math.hypot(lFwd, params.stanceHalfWidth * 0.15) - 0.16);
    const reqDropR = Math.max(0, Math.hypot(rFwd, params.stanceHalfWidth * 0.15) - 0.16);
    const maxReqHorizontal = Math.max(reqDropL, reqDropR);
    const strideDrop =
      Math.min(0.095, Math.max(0, maxReach - Math.sqrt(Math.max(0.25, maxReach * maxReach - maxReqHorizontal * maxReqHorizontal))) * 0.85) *
      (1 - airBlend);

    const bobPhase = this.gaitPhase * TWO_PI * 2;
    const walkBob = -Math.cos(bobPhase) * 0.024 * loco.walkWeight;
    const runBob = Math.sin(bobPhase - 0.35) * (0.048 + sprintBlend * 0.022) * (loco.runWeight + loco.sprintWeight);
    const idleBob = breathWave * 0.005 * loco.idleWeight;
    const crouchRunOffset = (loco.runWeight * 0.042 + loco.sprintWeight * 0.064) * (1 - airBlend);
    const transitionDrop = stopBrace * 0.075 + pivotDip * 0.105;

    const riseFactor = smoothstep(-0.5, 4.5, loco.velocity.y);
    const airHipOffset = lerp(-0.02, 0.055, riseFactor) * airBlend;

    const targetHipY = Math.max(
      0.56,
      RIG_CONFIG.neutralHipHeight -
        strideDrop -
        crouchRunOffset -
        transitionDrop +
        (walkBob + runBob + idleBob) * (1 - airBlend) +
        airHipOffset +
        landDip +
        impDrop
    );

    this.hipYSpring.step(targetHipY, landDip < -0.05 ? 0.042 : 0.055, dt);

    const swingFactor = clamp(legSeparation / 0.68, -1.35, 1.35) * (1 - airBlend);
    const phaseSin = Math.sin(this.gaitPhase * TWO_PI);

    const targetHipSway =
      (weightShift + (phaseSin * 0.026 * loco.walkWeight + phaseSin * 0.012 * loco.runWeight)) * (1 - airBlend);
    const targetHipTwist =
      swingFactor * (0.12 * loco.walkWeight + 0.14 * loco.runWeight + 0.17 * loco.sprintWeight) +
      airBlend * this.jumpLeadSide * -0.14;
    const targetHipTilt =
      ((this.leftFoot.liftRatio - this.rightFoot.liftRatio) * -0.058 * moving + weightShift * 0.8) * (1 - airBlend) +
      airBlend * this.jumpLeadSide * -0.06;

    this.hipSwaySpring.step(targetHipSway, 0.095, dt);
    this.hipTwistSpring.step(targetHipTwist, 0.085, dt);
    this.hipTiltSpring.step(targetHipTilt, 0.095, dt);

    const hips = this.rig.bones.hips;
    hips.position.set(this.hipSwaySpring.value, this.hipYSpring.value, 0);
    hips.rotation.order = 'YXZ';
    hips.rotation.set(
      loco.leanPitchSpring.value * 0.34 + Math.min(0, landDip) * -1.4 + impPitch * 0.25,
      this.hipTwistSpring.value,
      this.hipTiltSpring.value + loco.leanRollSpring.value * 0.44 + impRoll * 0.22
    );

    const targetSpineTwist = -targetHipTwist * 0.82 + chestLead * 0.45;
    const targetChestTwist = -targetHipTwist * 0.90 + chestLead * 0.55;
    const stepLeanPulse = Math.sin(bobPhase) * 0.032 * (loco.runWeight + loco.sprintWeight) * (1 - airBlend);
    const targetSpinePitch =
      loco.leanPitchSpring.value * 0.66 +
      stepLeanPulse +
      breathWave * 0.014 * loco.idleWeight * (1 - airBlend) +
      Math.min(0, landDip) * -2.1 +
      impPitch * 0.72;
    const targetChestRoll = -this.hipTiltSpring.value * 0.68 + loco.leanRollSpring.value * 0.56 + impRoll * 0.78;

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

    const armGain = lerp(0.58, lerp(1.18, 1.48, sprintBlend), runBlend) * moving;
    let targetArmL = swingFactor * armGain;
    let targetArmR = -swingFactor * armGain;

    const baseElbow = lerp(-0.18, lerp(-1.46, -1.62, sprintBlend), runBlend);
    let targetElbowL =
      baseElbow + swingFactor * (0.18 + 0.14 * runBlend) * moving + breathWave * 0.012 * loco.idleWeight * (1 - airBlend);
    let targetElbowR =
      baseElbow - swingFactor * (0.18 + 0.14 * runBlend) * moving + breathWave * 0.012 * loco.idleWeight * (1 - airBlend);

    const turnArmBias = clamp(loco.yawRate * 0.09, -0.18, 0.18) * runBlend;
    let targetAbductL = 0.08 + runBlend * 0.055 + Math.max(0, turnArmBias) + breathWave * 0.01 * loco.idleWeight;
    let targetAbductR = -0.08 - runBlend * 0.055 + Math.min(0, turnArmBias) - breathWave * 0.01 * loco.idleWeight;

    // Wall-proximity arm tuck (fixes arms clipping into solid walls when brushing close!)
    const wp = loco.wallProx.weight;
    if (wp > 0.02) {
      targetArmL *= 1 - wp * 0.65;
      targetArmR *= 1 - wp * 0.65;
      targetElbowL = lerp(targetElbowL, -1.25, wp * 0.55);
      targetElbowR = lerp(targetElbowR, -1.25, wp * 0.55);
      targetAbductL = lerp(targetAbductL, 0.04, wp * 0.65);
      targetAbductR = lerp(targetAbductR, -0.04, wp * 0.65);
    }

    if (armBrace > 0.01) {
      targetArmL = lerp(targetArmL, -0.58, armBrace * 0.72);
      targetArmR = lerp(targetArmR, -0.58, armBrace * 0.72);
      targetElbowL = lerp(targetElbowL, -1.05, armBrace * 0.72);
      targetElbowR = lerp(targetElbowR, -1.05, armBrace * 0.72);
      targetAbductL += armBrace * 0.34;
      targetAbductR -= armBrace * 0.34;
    }

    if (edgeFlare > 0.01 && airBlend < 0.3) {
      const ef = edgeFlare * (1 - airBlend);
      targetAbductL += ef * 0.44;
      targetAbductR -= ef * 0.44;
      targetElbowL = lerp(targetElbowL, -0.62, ef * 0.52);
      targetElbowR = lerp(targetElbowR, -0.62, ef * 0.52);
    }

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

    for (const [suffix, foot, ax, ay, az, ap] of [
      ['L', this.leftFoot, this.airFootLX.value, this.airFootLY.value, this.airFootLZ.value, this.airPitchLSpring.value],
      ['R', this.rightFoot, this.airFootRX.value, this.airFootRY.value, this.airFootRZ.value, this.airPitchRSpring.value],
    ]) {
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

    // Smooth cross-fade when transitioning back out of parkour modes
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
