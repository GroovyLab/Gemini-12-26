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
    // World-space sole ball/ankle position
    worldX: initOffsetX,
    worldY: RIG_CONFIG.ankleHeight,
    worldZ: 0,
    yaw: 0,
    pitch: 0, // + = toe down, - = toe up
    toeBend: 0,

    // Swing interpolation
    swinging: false,
    swingTime: 0,
    swingDuration: 0.28,
    startX: initOffsetX,
    startZ: 0,
    startYaw: 0,
    targetX: initOffsetX,
    targetZ: 0,
    targetYaw: 0,
    peakHeight: 0.09,

    // Normalized contact state for debug visuals & toe-off
    contactWeight: 1,
    liftRatio: 0,
  };
}

/**
 * Hybrid world-locked foot placement + analytical 2-bone IK + layered procedural upper body.
 *
 * Key properties guaranteeing seamless, non-jerky flow:
 * 1. Stance feet stay truly LOCKED to the ground in world space (zero moonwalking/sliding).
 * 2. Swings use quintic smootherstep (zero velocity & zero acceleration at takeoff/landing).
 * 3. Phase-locked cadence prevents double-stepping or frozen splits across idle<->walk<->run<->sprint.
 * 4. Critically-damped springs smooth pelvis height, torso twist, arm swing, and head stabilization.
 * 5. Soft IK reach clamping prevents harsh knee-lock popping.
 */
export class GaitAnimator {
  constructor(rig) {
    this.rig = rig;
    this.leftFoot = createFootState(1, RIG_CONFIG.hipHalfWidth);
    this.rightFoot = createFootState(-1, -RIG_CONFIG.hipHalfWidth);

    this.gaitPhase = 0; // Continuous phase [0, 1) for arms, torso & pelvis bob
    this.idleTime = 0;
    this.lastSteppedSide = -1; // Alternate cleanly left/right
    this.stepCooldown = 0;

    // Secondary motion springs
    this.hipYSpring = new SpringScalar(RIG_CONFIG.neutralHipHeight);
    this.hipSwaySpring = new SpringScalar(0);
    this.hipTwistSpring = new SpringScalar(0);
    this.hipTiltSpring = new SpringScalar(0);
    this.spineTwistSpring = new SpringScalar(0);
    this.spinePitchSpring = new SpringScalar(0);
    this.chestTwistSpring = new SpringScalar(0);
    this.chestRollSpring = new SpringScalar(0);
    this.headCounterYawSpring = new SpringScalar(0);

    // Arm springs for smooth transition across speed changes
    this.armSwingLSpring = new SpringScalar(0);
    this.armSwingRSpring = new SpringScalar(0);
    this.elbowLSpring = new SpringScalar(-0.18);
    this.elbowRSpring = new SpringScalar(-0.18);
    this.armAbductLSpring = new SpringScalar(0.09);
    this.armAbductRSpring = new SpringScalar(-0.09);

    this.footDebug = {
      left: { world: new THREE.Vector3(), target: new THREE.Vector3(), swinging: false, contact: 1 },
      right: { world: new THREE.Vector3(), target: new THREE.Vector3(), swinging: false, contact: 1 },
    };
  }

  reset(x = 0, z = 0, yaw = 0) {
    const lx = Math.cos(yaw) * RIG_CONFIG.hipHalfWidth;
    const lz = -Math.sin(yaw) * RIG_CONFIG.hipHalfWidth;

    Object.assign(this.leftFoot, createFootState(1, x + lx));
    this.leftFoot.worldZ = z + lz;
    this.leftFoot.yaw = yaw;
    this.leftFoot.targetX = this.leftFoot.worldX;
    this.leftFoot.targetZ = this.leftFoot.worldZ;

    Object.assign(this.rightFoot, createFootState(-1, x - lx));
    this.rightFoot.worldZ = z - lz;
    this.rightFoot.yaw = yaw;
    this.rightFoot.targetX = this.rightFoot.worldX;
    this.rightFoot.targetZ = this.rightFoot.worldZ;

    this.gaitPhase = 0;
    this.idleTime = 0;
    this.lastSteppedSide = -1;
    this.stepCooldown = 0;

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
    this.armAbductLSpring.reset(0.09);
    this.armAbductRSpring.reset(-0.09);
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
        wS * (g.stanceHalfWidthRun - 0.01)) /
      sum;

    // Continuous cadence scaling tightly coupled to actual velocity
    const speedRatio = clamp(loco.speed / 6.5, 0, 1);
    const cadence =
      loco.speed < 0.08
        ? 0
        : lerp(
            lerp(g.walkCadence * 0.72, g.walkCadence, smoothstep(0.2, 1.65, loco.speed)),
            lerp(g.runCadence, g.sprintCadence, smoothstep(4.45, 6.45, loco.speed)),
            smoothstep(1.65, 4.45, loco.speed)
          );

    const duty =
      (wI * 0.85 + wW * g.walkDuty + wR * g.runDuty + wS * g.sprintDuty) / sum;

    const stepHeight =
      (wI * 0.065 + wW * g.walkStepHeight + wR * g.runStepHeight + wS * g.sprintStepHeight) /
      sum;

    return { stanceHalfWidth, cadence, duty, stepHeight, speedRatio };
  }

  _computeIdealFootWorld(loco, side, stanceHalfWidth, lookAheadTime) {
    const yaw = loco.yawSpring.value;
    const leftX = Math.cos(yaw);
    const leftZ = -Math.sin(yaw);

    // Lead landing slightly along velocity vector so foot meets center-of-mass mid-stance
    const leadX = loco.velocity.x * lookAheadTime;
    const leadZ = loco.velocity.z * lookAheadTime;

    return {
      x: loco.position.x + leftX * (side * stanceHalfWidth) + leadX,
      z: loco.position.z + leftZ * (side * stanceHalfWidth) + leadZ,
      yaw,
    };
  }

  _startStep(foot, targetX, targetZ, targetYaw, duration, peakHeight) {
    foot.swinging = true;
    foot.swingTime = 0;
    foot.swingDuration = clamp(duration, 0.16, 0.42);
    foot.startX = foot.worldX;
    foot.startZ = foot.worldZ;
    foot.startYaw = foot.yaw;
    foot.targetX = targetX;
    foot.targetZ = targetZ;
    foot.targetYaw = targetYaw;
    foot.peakHeight = peakHeight;
    foot.contactWeight = 0;
    this.lastSteppedSide = foot.side;
  }

  _updateFootSwing(foot, dt, loco, stanceHalfWidth, swingDur) {
    foot.swingTime += dt;
    const rawT = clamp(foot.swingTime / foot.swingDuration, 0, 1);

    // Dynamically steer the airborne target slightly toward live velocity
    // (critical for responsive, non-laggy curves and sudden stops!)
    if (rawT < 0.72) {
      const remaining = (1 - rawT) * swingDur * 0.52;
      const ideal = this._computeIdealFootWorld(loco, foot.side, stanceHalfWidth, remaining);
      const steerRate = lerp(11.0, 2.5, rawT / 0.72);
      foot.targetX = expDamp(foot.targetX, ideal.x, steerRate, dt);
      foot.targetZ = expDamp(foot.targetZ, ideal.z, steerRate, dt);
      foot.targetYaw = expDampAngle(foot.targetYaw, ideal.yaw, steerRate, dt);
    }

    const e = smootherstep(rawT);
    foot.worldX = lerp(foot.startX, foot.targetX, e);
    foot.worldZ = lerp(foot.startZ, foot.targetZ, e);
    foot.yaw = foot.startYaw + deltaAngle(foot.startYaw, foot.targetYaw) * e;

    // Asymmetric smooth vertical arc: crisp knee lift, gentle cushioned landing
    const arc = Math.sin(Math.pow(rawT, 0.86) * Math.PI);
    foot.liftRatio = arc;
    foot.worldY = RIG_CONFIG.ankleHeight + arc * foot.peakHeight;

    // Smooth ankle articulation during swing:
    // keep foot relaxed/pointed back during rear kick, then dorsiflex for landing
    const speedFactor = smoothstep(0.4, 3.8, loco.speed);
    const pushAngle = 0.42 + speedFactor * 0.28;
    const midKickAngle = 0.24 + speedFactor * 0.26;
    const strikeAngle = -0.18 + speedFactor * 0.06;
    let targetPitch;
    if (rawT < 0.45) {
      targetPitch = lerp(pushAngle, midKickAngle, smoothstep(0.0, 0.45, rawT));
    } else {
      targetPitch = lerp(midKickAngle, strikeAngle, smoothstep(0.45, 0.88, rawT));
    }
    foot.pitch = expDamp(foot.pitch, targetPitch, 22, dt);

    // Relax toes gently mid-swing
    const targetToe = rawT < 0.28 ? lerp(-0.46, 0.0, rawT / 0.28) : 0.0;
    foot.toeBend = expDamp(foot.toeBend, targetToe, 18, dt);

    if (rawT >= 1.0) {
      foot.swinging = false;
      foot.worldY = RIG_CONFIG.ankleHeight;
      foot.liftRatio = 0;
      foot.contactWeight = 1;
    }
  }

  _updateStanceFoot(foot, loco, dt) {
    // Foot remains anchored in world space (zero sliding!).
    // Compute heel-to-toe roll naturally from foot position relative to hip forward axis.
    const yaw = loco.yawSpring.value;
    const fwdX = Math.sin(yaw);
    const fwdZ = Math.cos(yaw);
    const relFwd = (foot.worldX - loco.position.x) * fwdX + (foot.worldZ - loco.position.z) * fwdZ;

    const moving = smoothstep(0.2, 1.5, loco.speed);
    let targetPitch = 0;
    let targetToe = 0;
    let extraLift = 0;

    if (relFwd > 0.06 && moving > 0.1) {
      // Heel strike transitioning to flat foot
      const t = clamp((relFwd - 0.06) / 0.30, 0, 1);
      targetPitch = -t * 0.20 * moving;
      targetToe = t * 0.20 * moving;
    } else if (relFwd < -0.05 && moving > 0.1) {
      // Heel peel / toe-off roll (ball stays planted!)
      const t = clamp((-relFwd - 0.05) / 0.38, 0, 1);
      const roll = smoothstep(0, 1, t);
      targetPitch = roll * (0.36 + loco.runWeight * 0.22 + loco.sprintWeight * 0.28) * moving;
      targetToe = -targetPitch * 0.94; // Keeps toe flush on the ground!
      extraLift = Math.sin(targetPitch) * RIG_CONFIG.ballOffset * 0.62;
    }

    foot.pitch = expDamp(foot.pitch, targetPitch, 22, dt);
    foot.toeBend = expDamp(foot.toeBend, targetToe, 22, dt);
    foot.worldY = RIG_CONFIG.ankleHeight + extraLift;
    foot.contactWeight = 1;
    foot.liftRatio = 0;
  }

  _updateSteppingLogic(dt, loco, params) {
    const { stanceHalfWidth, cadence, duty, stepHeight } = params;
    const isRunning = smoothstep(1.85, 3.8, loco.speed);
    const stepPeriod = cadence > 0.1 ? 1 / cadence : 0.45;
    const swingDuration = clamp(stepPeriod * (1 - duty * 0.62), 0.16, 0.36);
    const lookAheadTime = swingDuration * lerp(0.56, 0.48, isRunning);

    this.stepCooldown = Math.max(0, this.stepCooldown - dt);

    // Distance error of each stance foot from its current ideal rest position
    const idealL = this._computeIdealFootWorld(loco, 1, stanceHalfWidth, 0);
    const idealR = this._computeIdealFootWorld(loco, -1, stanceHalfWidth, 0);

    const errL = Math.hypot(this.leftFoot.worldX - idealL.x, this.leftFoot.worldZ - idealL.z);
    const errR = Math.hypot(this.rightFoot.worldX - idealR.x, this.rightFoot.worldZ - idealR.z);
    const yawErrL = Math.abs(deltaAngle(this.leftFoot.yaw, idealL.yaw));
    const yawErrR = Math.abs(deltaAngle(this.rightFoot.yaw, idealR.yaw));

    // Adaptive trigger threshold: tight settle when stopping, brisk cycling under hips at run
    const moveThreshold = lerp(
      0.10,
      lerp(0.24, 0.38, smoothstep(1.2, 5.8, loco.speed)),
      smoothstep(0.08, 0.85, loco.speed)
    );
    const maxSafeStanceReach = lerp(0.46, 0.58, isRunning);
    const yawThreshold = 0.52;

    const bothStance = !this.leftFoot.swinging && !this.rightFoot.swinging;
    const minInterval = isRunning > 0.3 ? stepPeriod * 0.52 : stepPeriod * 0.48;

    // Force immediate release if a stance foot approaches max leg stretch (never drag a foot in mid-air!)
    const lForced = !this.leftFoot.swinging && errL > maxSafeStanceReach;
    const rForced = !this.rightFoot.swinging && errR > maxSafeStanceReach;

    // Allow natural aerial flight phase overlap during running/sprinting
    const otherSwingProg = this.leftFoot.swinging
      ? this.leftFoot.swingTime / this.leftFoot.swingDuration
      : this.rightFoot.swinging
        ? this.rightFoot.swingTime / this.rightFoot.swingDuration
        : 1;
    const canOverlap = isRunning > 0.25 && otherSwingProg > 0.46;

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
          chosen.side,
          stanceHalfWidth,
          loco.speed > 0.25 ? lookAheadTime : 0
        );

        const stepDist = Math.hypot(target.x - chosen.worldX, target.z - chosen.worldZ);
        const scaledHeight = stepHeight * clamp(stepDist / 0.28, 0.45, 1.08);
        const scaledDur =
          loco.speed > 0.3
            ? swingDuration
            : clamp(0.24 + stepDist * 0.14, 0.22, 0.34);

        this._startStep(chosen, target.x, target.z, target.yaw, scaledDur, scaledHeight);
        this.stepCooldown = minInterval;
      }
    }

    // Update both feet
    if (this.leftFoot.swinging) {
      this._updateFootSwing(this.leftFoot, dt, loco, stanceHalfWidth, swingDuration);
    } else {
      this._updateStanceFoot(this.leftFoot, loco, dt);
    }

    if (this.rightFoot.swinging) {
      this._updateFootSwing(this.rightFoot, dt, loco, stanceHalfWidth, swingDuration);
    } else {
      this._updateStanceFoot(this.rightFoot, loco, dt);
    }
  }

  _updateGaitPhase(dt, loco, params) {
    // Softly synchronize continuous phase with left/right foot swing state
    // so arms, pelvis sway, and spine twist stay 100% locked to the legs!
    if (params.cadence > 0.05) {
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
        this.gaitPhase = (this.gaitPhase + diff * (1 - Math.exp(-8.5 * dt)) + 1) % 1;
      }
    }
  }

  update(dt, loco) {
    this.idleTime += dt;
    const params = this._getCurrentGaitParams(loco);

    this._updateSteppingLogic(dt, loco, params);
    this._updateGaitPhase(dt, loco, params);

    // Position and orient character root
    const root = this.rig.root;
    const yaw = loco.yawSpring.value;
    root.position.set(loco.position.x, loco.position.y, loco.position.z);
    root.rotation.set(0, yaw, 0);
    root.updateMatrixWorld(true);

    // Subtle organic breathing when idle
    const breathWave = Math.sin(this.idleTime * 1.55);
    const weightShift = Math.sin(this.idleTime * 0.62) * 0.014 * loco.idleWeight;

    // Derive leg swing proxy directly from actual foot positions relative to character!
    // (Guarantees arms and torso NEVER fall out of phase during starts, stops, or turns.)
    const fwdX = Math.sin(yaw);
    const fwdZ = Math.cos(yaw);
    const lFwd = (this.leftFoot.worldX - loco.position.x) * fwdX + (this.leftFoot.worldZ - loco.position.z) * fwdZ;
    const rFwd = (this.rightFoot.worldX - loco.position.x) * fwdX + (this.rightFoot.worldZ - loco.position.z) * fwdZ;
    const legSeparation = lFwd - rFwd; // > 0 when left leg is forward

    const moving = 1 - loco.idleWeight;
    const runBlend = smoothstep(1.85, 4.4, loco.speed);
    const sprintBlend = smoothstep(4.4, 6.4, loco.speed);

    // Compute natural pelvis height constraint so legs don't overextend during stride
    const maxReach = (RIG_CONFIG.thighLength + RIG_CONFIG.shinLength) * 0.94;
    const reqDropL = Math.max(0, Math.hypot(lFwd, params.stanceHalfWidth * 0.15) - 0.18);
    const reqDropR = Math.max(0, Math.hypot(rFwd, params.stanceHalfWidth * 0.15) - 0.18);
    const maxReqHorizontal = Math.max(reqDropL, reqDropR);
    const strideDrop = Math.min(0.095, Math.max(0, maxReach - Math.sqrt(Math.max(0.25, maxReach * maxReach - maxReqHorizontal * maxReqHorizontal))) * 0.85);

    // Vertical gait bounce (2 cycles per full stride!)
    const bobPhase = this.gaitPhase * TWO_PI * 2;
    const walkBob = -Math.cos(bobPhase) * 0.022 * loco.walkWeight;
    const runBob = Math.sin(bobPhase - 0.4) * (0.044 + sprintBlend * 0.02) * (loco.runWeight + loco.sprintWeight);
    const idleBob = breathWave * 0.005 * loco.idleWeight;

    const crouchRunOffset = (loco.runWeight * 0.036 + loco.sprintWeight * 0.056);
    const targetHipY =
      RIG_CONFIG.neutralHipHeight - strideDrop - crouchRunOffset + walkBob + runBob + idleBob;

    this.hipYSpring.step(targetHipY, 0.075, dt);

    // Pelvis lateral sway, yaw twist, and hip obliquity (tilt)
    const swingFactor = clamp(legSeparation / 0.72, -1.35, 1.35);
    const phaseSin = Math.sin(this.gaitPhase * TWO_PI);

    const targetHipSway =
      weightShift +
      (phaseSin * 0.028 * loco.walkWeight + phaseSin * 0.015 * loco.runWeight) * moving;
    const targetHipTwist = swingFactor * (0.14 * loco.walkWeight + 0.16 * loco.runWeight + 0.2 * loco.sprintWeight);
    const targetHipTilt =
      (this.leftFoot.liftRatio - this.rightFoot.liftRatio) * -0.055 * moving +
      weightShift * 0.8;

    this.hipSwaySpring.step(targetHipSway, 0.11, dt);
    this.hipTwistSpring.step(targetHipTwist, 0.1, dt);
    this.hipTiltSpring.step(targetHipTilt, 0.11, dt);

    // Apply hips transform (note: +Z local = forward, +X local = left)
    const hips = this.rig.bones.hips;
    hips.position.set(this.hipSwaySpring.value, this.hipYSpring.value, 0);
    hips.rotation.order = 'YXZ';
    hips.rotation.set(
      loco.leanPitchSpring.value * 0.35,
      this.hipTwistSpring.value,
      this.hipTiltSpring.value + loco.leanRollSpring.value * 0.45
    );

    // Spine & chest counter-rotation (classic contrapposto creates fluid organic flow!)
    const targetSpineTwist = -targetHipTwist * 0.78;
    const targetChestTwist = -targetHipTwist * 0.85;
    const targetSpinePitch =
      loco.leanPitchSpring.value * 0.65 + breathWave * 0.014 * loco.idleWeight;
    const targetChestRoll =
      -this.hipTiltSpring.value * 0.65 + loco.leanRollSpring.value * 0.55;

    this.spineTwistSpring.step(targetSpineTwist, 0.11, dt);
    this.spinePitchSpring.step(targetSpinePitch, 0.14, dt);
    this.chestTwistSpring.step(targetChestTwist, 0.1, dt);
    this.chestRollSpring.step(targetChestRoll, 0.13, dt);

    this.rig.bones.spine.rotation.order = 'YXZ';
    this.rig.bones.spine.rotation.set(
      this.spinePitchSpring.value * 0.55,
      this.spineTwistSpring.value,
      -this.hipTiltSpring.value * 0.35
    );

    this.rig.bones.chest.rotation.order = 'YXZ';
    this.rig.bones.chest.rotation.set(
      this.spinePitchSpring.value * 0.45 + breathWave * 0.018 * loco.idleWeight,
      this.chestTwistSpring.value,
      this.chestRollSpring.value
    );

    // Head stabilization (cancels torso twist & counters forward lean so gaze stays level!)
    const targetHeadCounterYaw = clamp(-loco.yawRate * 0.16, -0.22, 0.22);
    this.headCounterYawSpring.step(targetHeadCounterYaw, 0.12, dt);

    const torsoYaw = this.hipTwistSpring.value + this.spineTwistSpring.value + this.chestTwistSpring.value;
    this.rig.bones.neck.rotation.order = 'YXZ';
    this.rig.bones.neck.rotation.set(
      -loco.leanPitchSpring.value * 0.38,
      -torsoYaw * 0.45 + this.headCounterYawSpring.value * 0.5,
      -loco.leanRollSpring.value * 0.35
    );
    this.rig.bones.head.rotation.order = 'YXZ';
    this.rig.bones.head.rotation.set(
      -loco.leanPitchSpring.value * 0.36 - breathWave * 0.012 * loco.idleWeight,
      -torsoYaw * 0.45 + this.headCounterYawSpring.value * 0.5,
      -loco.leanRollSpring.value * 0.25
    );

    // Arms: opposite leg phase + increasing elbow bend from idle -> walk -> run -> sprint
    const armGain = lerp(0.56, lerp(1.05, 1.38, sprintBlend), runBlend) * moving;
    // Left arm swings forward (-X rot) when RIGHT leg is forward (legSeparation < 0)
    const targetArmL = swingFactor * armGain;
    const targetArmR = -swingFactor * armGain;

    const baseElbow = lerp(-0.18, lerp(-1.42, -1.68, sprintBlend), runBlend);
    const targetElbowL =
      baseElbow - Math.max(0, -swingFactor) * (0.28 * loco.walkWeight + 0.22 * runBlend) + breathWave * 0.012 * loco.idleWeight;
    const targetElbowR =
      baseElbow - Math.max(0, swingFactor) * (0.28 * loco.walkWeight + 0.22 * runBlend) + breathWave * 0.012 * loco.idleWeight;

    const targetAbductL = 0.085 + runBlend * 0.075 + breathWave * 0.01 * loco.idleWeight;
    const targetAbductR = -0.085 - runBlend * 0.075 - breathWave * 0.01 * loco.idleWeight;

    this.armSwingLSpring.step(targetArmL, 0.085, dt);
    this.armSwingRSpring.step(targetArmR, 0.085, dt);
    this.elbowLSpring.step(targetElbowL, 0.095, dt);
    this.elbowRSpring.step(targetElbowR, 0.095, dt);
    this.armAbductLSpring.step(targetAbductL, 0.14, dt);
    this.armAbductRSpring.step(targetAbductR, 0.14, dt);

    const upperArmL = this.rig.bones.upperArmL;
    const upperArmR = this.rig.bones.upperArmR;
    upperArmL.rotation.order = 'ZYX';
    upperArmR.rotation.order = 'ZYX';
    upperArmL.rotation.set(this.armSwingLSpring.value, -runBlend * 0.16, this.armAbductLSpring.value);
    upperArmR.rotation.set(this.armSwingRSpring.value, runBlend * 0.16, this.armAbductRSpring.value);

    this.rig.bones.forearmL.rotation.set(this.elbowLSpring.value, 0, -runBlend * 0.12);
    this.rig.bones.forearmR.rotation.set(this.elbowRSpring.value, 0, runBlend * 0.12);

    this.rig.bones.handL.rotation.set(-0.08, 0, 0.04);
    this.rig.bones.handR.rotation.set(-0.08, 0, -0.04);

    // Solve world-space 2-bone leg IK after updating torso matrices
    root.updateMatrixWorld(true);
    _rootQuat.copy(root.quaternion);
    _invRootQuat.copy(_rootQuat).invert();

    this._solveLegIK('L', this.leftFoot, yaw);
    this._solveLegIK('R', this.rightFoot, yaw);

    // Keep contact shadow softly scaled & grounded directly under torso
    if (this.rig.contactShadow) {
      const airOffset = Math.max(0, this.hipYSpring.value - RIG_CONFIG.neutralHipHeight);
      const scale = clamp(1.0 - airOffset * 1.4, 0.72, 1.05);
      this.rig.contactShadow.scale.set(scale, 1, scale * 1.1);
    }

    // Export lightweight state for debug visualizers
    this.footDebug.left.world.set(this.leftFoot.worldX, this.leftFoot.worldY, this.leftFoot.worldZ);
    this.footDebug.left.target.set(this.leftFoot.targetX, RIG_CONFIG.ankleHeight, this.leftFoot.targetZ);
    this.footDebug.left.swinging = this.leftFoot.swinging;
    this.footDebug.left.contact = this.leftFoot.contactWeight;

    this.footDebug.right.world.set(this.rightFoot.worldX, this.rightFoot.worldY, this.rightFoot.worldZ);
    this.footDebug.right.target.set(this.rightFoot.targetX, RIG_CONFIG.ankleHeight, this.rightFoot.targetZ);
    this.footDebug.right.swinging = this.rightFoot.swinging;
    this.footDebug.right.contact = this.rightFoot.contactWeight;
  }

  _solveLegIK(suffix, foot, characterYaw) {
    const bones = this.rig.bones;
    const root = this.rig.root;
    const hipSocket = bones[`hipSocket${suffix}`];
    const thigh = bones[`thigh${suffix}`];
    const shin = bones[`shin${suffix}`];
    const footBone = bones[`foot${suffix}`];
    const toeBone = bones[`toe${suffix}`];

    hipSocket.getWorldPosition(_hipWorld);
    _targetWorld.set(foot.worldX, foot.worldY, foot.worldZ);

    // Pole vector points forward along foot's facing direction with tiny natural outward splay
    const poleYaw = characterYaw + (foot.side * 0.045);
    _poleWorld.set(Math.sin(poleYaw), 0.12, Math.cos(poleYaw)).normalize();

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

    // Convert world positions/rotations into root local space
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

    _eulerTmp.set(foot.pitch, foot.yaw, 0, 'YXZ');
    _footQuat.setFromEuler(_eulerTmp);
    footBone.quaternion.copy(_invRootQuat).multiply(_footQuat);

    toeBone.rotation.set(foot.toeBend, 0, 0);
  }
}
