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
    yaw: 0,
    pitch: 0, // + = toe down (plantarflexion), - = toe up (dorsiflexion)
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
 * Biomechanics-driven procedural animator with:
 * - World-locked stance feet with per-foot obstacle/ramp surface height grounding
 * - Asymmetric teardrop running heel-whip trajectory (~115-125° swing knee flexion!)
 * - Real plantarflexion -> dorsiflexion ankle curve & active paw-back landing
 * - Golden 85-95° elbow pump with subtle forward-narrow / back-open oscillation & wrist lag
 * - Seamless Jump (staggered rise -> poised apex -> falling prep) & cushioned landing squash!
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

    // Airborne & landing compression state
    this.airBlendSpring = new SpringScalar(0);
    this.landDipSpring = new SpringScalar(0);
    this.jumpLeadSide = 1; // Alternates lead leg on each jump!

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

    // Airborne leg local target springs (blended seamlessly with IK world feet!)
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
            lerp(g.walkCadence * 0.72, g.walkCadence, smoothstep(0.25, 2.25, loco.speed)),
            lerp(g.runCadence, g.sprintCadence, smoothstep(5.75, 8.35, loco.speed)),
            smoothstep(2.25, 5.75, loco.speed)
          );

    const duty =
      (wI * 0.85 + wW * g.walkDuty + wR * g.runDuty + wS * g.sprintDuty) / sum;

    const stepHeight =
      (wI * 0.065 + wW * g.walkStepHeight + wR * g.runStepHeight + wS * g.sprintStepHeight) /
      sum;

    return { stanceHalfWidth, cadence, duty, stepHeight };
  }

  _sampleSurfaceY(level, x, z, refY) {
    if (!level) return 0;
    return level.getGroundHeightAt(x, z, refY, 0.42, 0.08);
  }

  _computeIdealFootWorld(loco, level, side, stanceHalfWidth, lookAheadTime) {
    const yaw = loco.yawSpring.value;
    const leftX = Math.cos(yaw);
    const leftZ = -Math.sin(yaw);

    const x = loco.position.x + leftX * (side * stanceHalfWidth) + loco.velocity.x * lookAheadTime;
    const z = loco.position.z + leftZ * (side * stanceHalfWidth) + loco.velocity.z * lookAheadTime;
    const y = this._sampleSurfaceY(level, x, z, loco.position.y);

    return { x, y, z, yaw };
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

    // Keep steering target smoothly for agile direction changes mid-stride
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

    // Horizontal progress: faster whip early + gentle paw-back settle near landing
    const horizT = lerp(
      smootherstep(rawT),
      Math.pow(smootherstep(rawT), 0.90),
      isRun * 0.65
    );
    foot.worldX = lerp(foot.startX, foot.targetX, horizT);
    foot.worldZ = lerp(foot.startZ, foot.targetZ, horizT);
    foot.yaw = foot.startYaw + deltaAngle(foot.startYaw, foot.targetYaw) * horizT;

    const baseFloor = lerp(foot.startY, foot.targetY, horizT);

    // Asymmetric teardrop heel-whip vertical arc:
    // rises FAST behind hip (peaks at ~38% swing during running!), floats cleanly into landing
    const arcPow = lerp(0.86, 0.66, isRun);
    const arc = Math.sin(Math.pow(rawT, arcPow) * Math.PI);
    const extraStepClearance = Math.max(0, foot.targetY - foot.startY) * 0.35;
    foot.liftRatio = arc;
    foot.worldY =
      baseFloor + RIG_CONFIG.ankleHeight + arc * (foot.peakHeight + extraStepClearance);

    // Biomechanical ankle curve:
    // Toe-off plantarflex (+0.52..0.72 rad) -> high heel whip -> late swing dorsiflex (-0.16 rad)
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

    const targetToe = rawT < 0.28 ? lerp(-0.50, 0.0, rawT / 0.28) : 0.0;
    foot.toeBend = expDamp(foot.toeBend, targetToe, 20, dt);

    if (rawT >= 1.0) {
      foot.swinging = false;
      foot.surfaceY = foot.targetY;
      foot.worldY = foot.surfaceY + RIG_CONFIG.ankleHeight;
      foot.liftRatio = 0;
      foot.contactWeight = 1;
    }
  }

  _updateStanceFoot(foot, loco, level, dt) {
    // Keep foot planted flush on the exact surface under its XZ coordinates
    foot.surfaceY = this._sampleSurfaceY(level, foot.worldX, foot.worldZ, loco.position.y);

    const yaw = loco.yawSpring.value;
    const fwdX = Math.sin(yaw);
    const fwdZ = Math.cos(yaw);
    const relFwd = (foot.worldX - loco.position.x) * fwdX + (foot.worldZ - loco.position.z) * fwdZ;

    const moving = smoothstep(0.25, 1.8, loco.speed);
    let targetPitch = 0;
    let targetToe = 0;
    let extraLift = 0;

    if (relFwd > 0.05 && moving > 0.1) {
      // Midfoot / slight heel loading response
      const t = clamp((relFwd - 0.05) / 0.28, 0, 1);
      targetPitch = -t * (0.18 - loco.runWeight * 0.04) * moving;
      targetToe = -targetPitch;
    } else if (relFwd < -0.04 && moving > 0.1) {
      // Crisp athletic toe-off peel (ball stays planted!)
      const t = clamp((-relFwd - 0.04) / 0.34, 0, 1);
      const roll = smoothstep(0, 1, t);
      targetPitch =
        roll * (0.38 + loco.runWeight * 0.26 + loco.sprintWeight * 0.34) * moving;
      targetToe = -targetPitch * 0.95;
      extraLift = Math.sin(targetPitch) * RIG_CONFIG.ballOffset * 0.65;
    }

    foot.pitch = expDamp(foot.pitch, targetPitch, 26, dt);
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

    // Tighter stride placement under hips = zero overstriding & energetic flow!
    const moveThreshold = lerp(
      0.09,
      lerp(0.22, 0.34, smoothstep(1.5, 7.8, loco.speed)),
      smoothstep(0.08, 0.85, loco.speed)
    );
    const maxSafeStanceReach = lerp(0.44, 0.56, isRunning);
    const yawThreshold = 0.48;

    const bothStance = !this.leftFoot.swinging && !this.rightFoot.swinging;
    const minInterval = isRunning > 0.25 ? stepPeriod * 0.46 : stepPeriod * 0.44;

    const lForced = !this.leftFoot.swinging && errL > maxSafeStanceReach;
    const rForced = !this.rightFoot.swinging && errR > maxSafeStanceReach;

    // Flight-phase overlap during run/sprint
    const otherSwingProg = this.leftFoot.swinging
      ? this.leftFoot.swingTime / this.leftFoot.swingDuration
      : this.rightFoot.swinging
        ? this.rightFoot.swingTime / this.rightFoot.swingDuration
        : 1;
    const canOverlap = isRunning > 0.2 && otherSwingProg > lerp(0.48, 0.34, smoothstep(5.0, 8.2, loco.speed));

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
          loco.speed > 0.3
            ? swingDuration
            : clamp(0.20 + stepDist * 0.12, 0.18, 0.28);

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
    // Re-anchor feet cleanly right under the landing position so running resumes seamlessly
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
    leadFoot.surfaceY = this._sampleSurfaceY(level, leadFoot.worldX, leadFoot.worldZ, loco.position.y);
    leadFoot.worldY = leadFoot.surfaceY + RIG_CONFIG.ankleHeight;
    leadFoot.yaw = yaw;
    leadFoot.pitch = -0.10;

    trailFoot.swinging = false;
    trailFoot.worldX = loco.position.x + leftX * (trailFoot.side * stanceHalfWidth) - fwdX * lead * 0.5;
    trailFoot.worldZ = loco.position.z + leftZ * (trailFoot.side * stanceHalfWidth) - fwdZ * lead * 0.5;
    trailFoot.surfaceY = this._sampleSurfaceY(level, trailFoot.worldX, trailFoot.worldZ, loco.position.y);
    trailFoot.worldY = trailFoot.surfaceY + RIG_CONFIG.ankleHeight;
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

    // Handle jump takeoff & landing events
    if (loco.justJumped) {
      this.jumpLeadSide = this.lastSteppedSide === 1 ? -1 : 1;
      // Subtle instant push extension kick
      this.landDipSpring.velocity += 0.9;
    }

    if (loco.justLanded) {
      const impact = clamp(loco.landImpactSpeed / 12.0, 0.2, 1.0);
      // Instant cushioned compression impulse scaled to drop speed!
      this.landDipSpring.value = Math.min(this.landDipSpring.value, -0.04 * impact);
      this.landDipSpring.velocity = -1.65 * impact;
      this._syncFeetOnLanding(loco, level, params.stanceHalfWidth);
    }

    // Smooth airborne blend (0 grounded <-> 1 airborne)
    const airBlend = this.airBlendSpring.step(loco.isGrounded ? 0 : 1, loco.isGrounded ? 0.065 : 0.055, dt);
    const landDip = this.landDipSpring.step(0, 0.14, dt);

    if (loco.isGrounded) {
      this._updateSteppingLogic(dt, loco, level, params);
    }
    this._updateGaitPhase(dt, loco, params);

    // Position and orient character root
    const root = this.rig.root;
    const yaw = loco.yawSpring.value;
    root.position.set(loco.position.x, loco.position.y, loco.position.z);
    root.rotation.set(0, yaw, 0);
    root.updateMatrixWorld(true);

    const breathWave = Math.sin(this.idleTime * 1.65);
    const weightShift = Math.sin(this.idleTime * 0.65) * 0.013 * loco.idleWeight;

    const fwdX = Math.sin(yaw);
    const fwdZ = Math.cos(yaw);
    const lFwd = (this.leftFoot.worldX - loco.position.x) * fwdX + (this.leftFoot.worldZ - loco.position.z) * fwdZ;
    const rFwd = (this.rightFoot.worldX - loco.position.x) * fwdX + (this.rightFoot.worldZ - loco.position.z) * fwdZ;
    const legSeparation = lFwd - rFwd;

    const moving = (1 - loco.idleWeight) * (1 - airBlend);
    const runBlend = smoothstep(2.0, 5.4, loco.speed);
    const sprintBlend = smoothstep(5.4, 8.2, loco.speed);

    // Pelvis height constraint & dynamic biomechanical vertical oscillation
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

    // Lowest at mid-stance absorption, highest during flight phase!
    const bobPhase = this.gaitPhase * TWO_PI * 2;
    const walkBob = -Math.cos(bobPhase) * 0.024 * loco.walkWeight;
    const runBob = Math.sin(bobPhase - 0.35) * (0.048 + sprintBlend * 0.022) * (loco.runWeight + loco.sprintWeight);
    const idleBob = breathWave * 0.005 * loco.idleWeight;
    const crouchRunOffset = (loco.runWeight * 0.042 + loco.sprintWeight * 0.064) * (1 - airBlend);

    // Airborne tuck raise
    const riseFactor = smoothstep(-0.5, 4.5, loco.velocity.y);
    const airHipOffset = lerp(-0.02, 0.055, riseFactor) * airBlend;

    const targetHipY =
      RIG_CONFIG.neutralHipHeight -
      strideDrop -
      crouchRunOffset +
      (walkBob + runBob + idleBob) * (1 - airBlend) +
      airHipOffset +
      landDip;

    this.hipYSpring.step(targetHipY, 0.055, dt);

    // Controlled pelvis sway, twist (under ~10-12° real biomechanics!), and obliquity
    const swingFactor = clamp(legSeparation / 0.68, -1.35, 1.35) * (1 - airBlend);
    const phaseSin = Math.sin(this.gaitPhase * TWO_PI);

    const targetHipSway =
      (weightShift +
        (phaseSin * 0.026 * loco.walkWeight + phaseSin * 0.012 * loco.runWeight)) *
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

    // Apply hips transform
    const hips = this.rig.bones.hips;
    hips.position.set(this.hipSwaySpring.value, this.hipYSpring.value, 0);
    hips.rotation.order = 'YXZ';
    hips.rotation.set(
      loco.leanPitchSpring.value * 0.34 + Math.min(0, landDip) * -1.4,
      this.hipTwistSpring.value,
      this.hipTiltSpring.value + loco.leanRollSpring.value * 0.44
    );

    // Spine & chest counter-rotation ("spinal engine" cancels lower-body torque!)
    const targetSpineTwist = -targetHipTwist * 0.82;
    const targetChestTwist = -targetHipTwist * 0.90;
    const stepLeanPulse = Math.sin(bobPhase) * 0.032 * (loco.runWeight + loco.sprintWeight) * (1 - airBlend);
    const targetSpinePitch =
      loco.leanPitchSpring.value * 0.66 +
      stepLeanPulse +
      breathWave * 0.014 * loco.idleWeight * (1 - airBlend) +
      Math.min(0, landDip) * -2.1;
    const targetChestRoll =
      -this.hipTiltSpring.value * 0.68 + loco.leanRollSpring.value * 0.56;

    this.spineTwistSpring.step(targetSpineTwist, 0.09, dt);
    this.spinePitchSpring.step(targetSpinePitch, 0.11, dt);
    this.chestTwistSpring.step(targetChestTwist, 0.085, dt);
    this.chestRollSpring.step(targetChestRoll, 0.10, dt);

    this.rig.bones.spine.rotation.order = 'YXZ';
    this.rig.bones.spine.rotation.set(
      this.spinePitchSpring.value * 0.52,
      this.spineTwistSpring.value,
      -this.hipTiltSpring.value * 0.32
    );

    this.rig.bones.chest.rotation.order = 'YXZ';
    this.rig.bones.chest.rotation.set(
      this.spinePitchSpring.value * 0.48 + breathWave * 0.018 * loco.idleWeight * (1 - airBlend),
      this.chestTwistSpring.value,
      this.chestRollSpring.value
    );

    // Head stabilization (gaze stays crisp & level!)
    const targetHeadCounterYaw = clamp(-loco.yawRate * 0.14, -0.22, 0.22);
    this.headCounterYawSpring.step(targetHeadCounterYaw, 0.10, dt);

    const torsoYaw = this.hipTwistSpring.value + this.spineTwistSpring.value + this.chestTwistSpring.value;
    this.rig.bones.neck.rotation.order = 'YXZ';
    this.rig.bones.neck.rotation.set(
      -loco.leanPitchSpring.value * 0.36 + Math.min(0, landDip) * 1.1,
      -torsoYaw * 0.45 + this.headCounterYawSpring.value * 0.5,
      -loco.leanRollSpring.value * 0.35
    );
    this.rig.bones.head.rotation.order = 'YXZ';
    this.rig.bones.head.rotation.set(
      -loco.leanPitchSpring.value * 0.34 - breathWave * 0.012 * loco.idleWeight * (1 - airBlend),
      -torsoYaw * 0.45 + this.headCounterYawSpring.value * 0.5,
      -loco.leanRollSpring.value * 0.25
    );

    // Golden 85-95° running arm drive + airborne counterbalance!
    const armGain = lerp(0.58, lerp(1.18, 1.48, sprintBlend), runBlend) * moving;
    let targetArmL = swingFactor * armGain;
    let targetArmR = -swingFactor * armGain;

    // Narrow slightly (~78°) on forward swing, open (~100°) on backward drive
    const baseElbow = lerp(-0.18, lerp(-1.46, -1.62, sprintBlend), runBlend);
    let targetElbowL =
      baseElbow + swingFactor * (0.18 + 0.14 * runBlend) * moving + breathWave * 0.012 * loco.idleWeight * (1 - airBlend);
    let targetElbowR =
      baseElbow - swingFactor * (0.18 + 0.14 * runBlend) * moving + breathWave * 0.012 * loco.idleWeight * (1 - airBlend);

    let targetAbductL = 0.08 + runBlend * 0.055 + breathWave * 0.01 * loco.idleWeight;
    let targetAbductR = -0.08 - runBlend * 0.055 - breathWave * 0.01 * loco.idleWeight;

    // Blend expressive airborne jump arm pose
    if (airBlend > 0.01) {
      const lead = this.jumpLeadSide; // +1 = left leg leads, so RIGHT arm drives high!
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

    // Subtle relaxed hand lag on pump
    const targetWristL = -0.06 + (targetArmL - this.armSwingLSpring.value) * 0.35;
    const targetWristR = -0.06 + (targetArmR - this.armSwingRSpring.value) * 0.35;

    this.armSwingLSpring.step(targetArmL, 0.072, dt);
    this.armSwingRSpring.step(targetArmR, 0.072, dt);
    this.elbowLSpring.step(targetElbowL, 0.078, dt);
    this.elbowRSpring.step(targetElbowR, 0.078, dt);
    this.armAbductLSpring.step(targetAbductL, 0.11, dt);
    this.armAbductRSpring.step(targetAbductR, 0.11, dt);
    this.wristLSpring.step(clamp(targetWristL, -0.42, 0.35), 0.08, dt);
    this.wristRSpring.step(clamp(targetWristR, -0.42, 0.35), 0.08, dt);

    const upperArmL = this.rig.bones.upperArmL;
    const upperArmR = this.rig.bones.upperArmR;
    upperArmL.rotation.order = 'ZYX';
    upperArmR.rotation.order = 'ZYX';
    upperArmL.rotation.set(this.armSwingLSpring.value, -runBlend * 0.10, this.armAbductLSpring.value);
    upperArmR.rotation.set(this.armSwingRSpring.value, runBlend * 0.10, this.armAbductRSpring.value);

    // Elbows stay forward-aligned (thumbs brush hips, never crossing chest!)
    this.rig.bones.forearmL.rotation.set(this.elbowLSpring.value, 0, -runBlend * 0.06);
    this.rig.bones.forearmR.rotation.set(this.elbowRSpring.value, 0, runBlend * 0.06);
    this.rig.bones.handL.rotation.set(this.wristLSpring.value, 0, 0.03);
    this.rig.bones.handR.rotation.set(this.wristRSpring.value, 0, -0.03);

    // Update airborne leg targets (staggered athletic tuck -> apex -> fall prep)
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

    // Solve world-space 2-bone leg IK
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

    // Grounded contact shadow sits right on the surface BELOW the character and scales with height!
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

    // Grounded world-space foot target
    _targetWorld.set(foot.worldX, foot.worldY, foot.worldZ);

    // Blend seamlessly to airborne tucked target when jumping/falling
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
    const blendedYaw = airBlend > 0.01 ? foot.yaw + deltaAngle(foot.yaw, characterYaw) * airBlend : foot.yaw;
    _eulerTmp.set(blendedPitch, blendedYaw, 0, 'YXZ');
    _footQuat.setFromEuler(_eulerTmp);
    footBone.quaternion.copy(_invRootQuat).multiply(_footQuat);

    toeBone.rotation.set(lerp(foot.toeBend, 0, airBlend), 0, 0);
  }
}
