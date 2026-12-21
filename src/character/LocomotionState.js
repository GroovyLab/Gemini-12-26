import {
  SpringAngle,
  SpringScalar,
  clamp,
  deltaAngle,
  expDamp,
  smoothstep,
  wrapAngle,
} from '../core/springs.js';
import { LOCOMOTION_CONFIG } from './rigConfig.js';

/**
 * Velocity-driven locomotion controller with critically-damped springs.
 *
 * Completely decoupled from mesh rendering so future abilities
 * (jump, crouch, dodge, strafe, vault, climb) can plug directly into
 * this state object cleanly.
 */
export class LocomotionState {
  constructor() {
    this.position = { x: 0, y: 0, z: 0 };
    this.velocity = { x: 0, z: 0 };
    this.acceleration = { x: 0, z: 0 };
    this.inputDir = { x: 0, z: 0 };
    this.desiredVel = { x: 0, z: 0 };

    // Orientation springs
    this.yawSpring = new SpringAngle(0);
    this.yawRate = 0;

    // Smoothed scalar motion state
    this.speed = 0;
    this.forwardSpeed = 0;
    this.lateralSpeed = 0;
    this.forwardAccel = 0;
    this.lateralAccel = 0;

    // Springs for inertial lean & banking
    this.leanPitchSpring = new SpringScalar(0);
    this.leanRollSpring = new SpringScalar(0);

    // Input ramps (makes keyboard WASD feel analog-smooth!)
    this.inputXSpring = new SpringScalar(0);
    this.inputZSpring = new SpringScalar(0);

    // Continuous gait blend weights (always sum nicely with zero hard snaps)
    this.idleWeight = 1;
    this.walkWeight = 0;
    this.runWeight = 0;
    this.sprintWeight = 0;
    this.activeLabel = 'Idle';

    // Tunable runtime options (exposed in DevOverlay)
    this.defaultGait = 'walk'; // 'walk' | 'run' | 'sprint'
    this.speedMultiplier = 1.0;
    this.autoPattern = 'manual'; // 'manual' | 'walkLoop' | 'runLoop' | 'figure8'
    this.autoTime = 0;

    this._prevVelX = 0;
    this._prevVelZ = 0;
    this._prevYaw = 0;
  }

  reset() {
    this.position.x = 0;
    this.position.y = 0;
    this.position.z = 0;
    this.velocity.x = 0;
    this.velocity.z = 0;
    this.acceleration.x = 0;
    this.acceleration.z = 0;
    this.yawSpring.reset(0);
    this.leanPitchSpring.reset(0);
    this.leanRollSpring.reset(0);
    this.inputXSpring.reset(0);
    this.inputZSpring.reset(0);
    this.speed = 0;
    this.forwardSpeed = 0;
    this.lateralSpeed = 0;
    this.yawRate = 0;
    this.autoTime = 0;
    this._prevVelX = 0;
    this._prevVelZ = 0;
    this._prevYaw = 0;
    this._updateWeights();
  }

  _resolveTargetSpeed(isRunHeld, isWalkHeld, isSprintHeld) {
    const c = LOCOMOTION_CONFIG;
    if (isSprintHeld) return c.sprintSpeed * this.speedMultiplier;
    if (isRunHeld) {
      return (this.defaultGait === 'run' ? c.sprintSpeed : c.runSpeed) * this.speedMultiplier;
    }
    if (isWalkHeld) return c.walkSpeed * this.speedMultiplier;

    if (this.defaultGait === 'sprint') return c.sprintSpeed * this.speedMultiplier;
    if (this.defaultGait === 'run') return c.runSpeed * this.speedMultiplier;
    return c.walkSpeed * this.speedMultiplier;
  }

  _getAutoInput(dt) {
    this.autoTime += dt;
    const t = this.autoTime;
    if (this.autoPattern === 'walkLoop') {
      const ang = t * 0.42;
      return {
        dirX: Math.cos(ang),
        dirZ: -Math.sin(ang),
        mag: 1,
        targetSpeed: LOCOMOTION_CONFIG.walkSpeed * this.speedMultiplier,
      };
    }
    if (this.autoPattern === 'runLoop') {
      const ang = t * 0.85;
      return {
        dirX: Math.cos(ang),
        dirZ: -Math.sin(ang),
        mag: 1,
        targetSpeed: LOCOMOTION_CONFIG.runSpeed * this.speedMultiplier,
      };
    }
    if (this.autoPattern === 'figure8') {
      // Smooth lemniscate tangent direction with natural speed modulation
      const omega = 0.58;
      const a = 5.5;
      const vx = a * omega * Math.cos(omega * t);
      const vz = a * omega * Math.cos(2 * omega * t) * 1.15;
      const len = Math.hypot(vx, vz) || 1;
      const speedWave = 0.55 + 0.45 * Math.sin(t * 0.35);
      return {
        dirX: vx / len,
        dirZ: vz / len,
        mag: 1,
        targetSpeed:
          (LOCOMOTION_CONFIG.walkSpeed +
            (LOCOMOTION_CONFIG.runSpeed - LOCOMOTION_CONFIG.walkSpeed) * speedWave) *
          this.speedMultiplier,
      };
    }
    return null;
  }

  step(dt, rawMove, camForward, camRight, isRunHeld, isWalkHeld, isSprintHeld) {
    const c = LOCOMOTION_CONFIG;
    let worldDirX = 0;
    let worldDirZ = 0;
    let mag = 0;
    let targetSpeed = 0;

    if (this.autoPattern !== 'manual' && rawMove.magnitude < 0.05) {
      const auto = this._getAutoInput(dt);
      worldDirX = auto.dirX;
      worldDirZ = auto.dirZ;
      mag = auto.mag;
      targetSpeed = auto.targetSpeed;
    } else {
      // Switch gracefully back to manual when user presses a movement key
      if (this.autoPattern !== 'manual' && rawMove.magnitude >= 0.05) {
        this.autoPattern = 'manual';
      }
      worldDirX = camRight.x * rawMove.x + camForward.x * rawMove.z;
      worldDirZ = camRight.z * rawMove.x + camForward.z * rawMove.z;
      const len = Math.hypot(worldDirX, worldDirZ);
      if (len > 1e-4) {
        worldDirX /= len;
        worldDirZ /= len;
        mag = Math.min(1, rawMove.magnitude);
      }
      targetSpeed = this._resolveTargetSpeed(isRunHeld, isWalkHeld, isSprintHeld);
    }

    // Smooth input direction (eliminates harsh digital keyboard step corners)
    this.inputXSpring.step(worldDirX * mag, c.inputSmoothTime, dt);
    this.inputZSpring.step(worldDirZ * mag, c.inputSmoothTime, dt);

    const sx = this.inputXSpring.value;
    const sz = this.inputZSpring.value;
    const sMag = Math.min(1, Math.hypot(sx, sz));
    this.inputDir.x = sMag > 1e-4 ? sx / sMag : 0;
    this.inputDir.z = sMag > 1e-4 ? sz / sMag : 0;

    // Gentle speed moderation when performing sharp 180-degree direction reversals
    const curYaw = this.yawSpring.value;
    const fwdX = Math.sin(curYaw);
    const fwdZ = Math.cos(curYaw);
    let alignScale = 1.0;
    if (sMag > 0.15 && this.speed > 0.8) {
      const alignment = this.inputDir.x * fwdX + this.inputDir.z * fwdZ; // -1..1
      alignScale = 0.42 + 0.58 * smoothstep(-0.85, 0.55, alignment);
    }

    this.desiredVel.x = this.inputDir.x * sMag * targetSpeed * alignScale;
    this.desiredVel.z = this.inputDir.z * sMag * targetSpeed * alignScale;

    // Smooth velocity using critically-damped rate
    const desiredSpeed = Math.hypot(this.desiredVel.x, this.desiredVel.z);
    const isAccelerating = desiredSpeed > this.speed;
    const smoothTime = isAccelerating
      ? desiredSpeed > 5.0
        ? c.sprintAccelSmoothTime
        : c.accelSmoothTime
      : c.decelSmoothTime;

    const velRate = 2.0 / smoothTime;
    this.velocity.x = expDamp(this.velocity.x, this.desiredVel.x, velRate, dt);
    this.velocity.z = expDamp(this.velocity.z, this.desiredVel.z, velRate, dt);

    // Eliminate microscopic residual drift when idle
    if (desiredSpeed < 0.01 && Math.hypot(this.velocity.x, this.velocity.z) < 0.012) {
      this.velocity.x = 0;
      this.velocity.z = 0;
    }

    // Acceleration vector
    const rawAx = (this.velocity.x - this._prevVelX) / dt;
    const rawAz = (this.velocity.z - this._prevVelZ) / dt;
    this._prevVelX = this.velocity.x;
    this._prevVelZ = this.velocity.z;
    this.acceleration.x = expDamp(this.acceleration.x, rawAx, 10, dt);
    this.acceleration.z = expDamp(this.acceleration.z, rawAz, 10, dt);

    // Integrate ground position
    this.position.x += this.velocity.x * dt;
    this.position.z += this.velocity.z * dt;

    // Update speed scalars
    this.speed = Math.hypot(this.velocity.x, this.velocity.z);

    // Smooth character yaw toward input/travel direction
    if (sMag > 0.08 || this.speed > 0.25) {
      const steerX = sMag > 0.12 ? this.inputDir.x : this.velocity.x;
      const steerZ = sMag > 0.12 ? this.inputDir.z : this.velocity.z;
      const targetYaw = Math.atan2(steerX, steerZ);

      const turnSmooth =
        this.speed < 0.4
          ? c.turnSmoothTimeIdle
          : this.speed < 2.4
            ? c.turnSmoothTimeWalk
            : this.speed < 5.0
              ? c.turnSmoothTimeRun
              : c.turnSmoothTimeSprint;

      this.yawSpring.step(targetYaw, turnSmooth, dt);
    }

    const yaw = this.yawSpring.value;
    const rawYawRate = deltaAngle(this._prevYaw, yaw) / dt;
    this._prevYaw = yaw;
    this.yawRate = expDamp(this.yawRate, rawYawRate, 12, dt);

    // Local-frame velocity and acceleration (local +Z = forward, +X = left)
    const nfX = Math.sin(yaw);
    const nfZ = Math.cos(yaw);
    const nlX = Math.cos(yaw);
    const nlZ = -Math.sin(yaw);

    this.forwardSpeed = this.velocity.x * nfX + this.velocity.z * nfZ;
    this.lateralSpeed = this.velocity.x * nlX + this.velocity.z * nlZ;
    this.forwardAccel = this.acceleration.x * nfX + this.acceleration.z * nfZ;
    this.lateralAccel = this.acceleration.x * nlX + this.acceleration.z * nlZ;

    // Dynamic posture lean (forward pitch + lateral turn bank)
    this._updateWeights();
    const baseLean =
      this.walkWeight * c.forwardLeanWalk +
      this.runWeight * c.forwardLeanRun +
      this.sprintWeight * c.forwardLeanSprint;
    const targetLeanPitch = clamp(
      baseLean + this.forwardAccel * c.forwardLeanPerAccel,
      c.maxBackLean,
      c.maxForwardLean
    );

    // Turning right (negative yawRate in +Y up) banks body toward right (-X => +Z rot)
    const targetLeanRoll = clamp(
      -this.yawRate * this.speed * c.bankPerYawVelSpeed,
      -c.maxBankAngle,
      c.maxBankAngle
    );

    this.leanPitchSpring.step(targetLeanPitch, 0.16, dt);
    this.leanRollSpring.step(targetLeanRoll, 0.18, dt);
  }

  _updateWeights() {
    const c = LOCOMOTION_CONFIG;
    const s = this.speed;

    const moving = smoothstep(0.06, 0.55, s);
    const sprintW = smoothstep(c.sprintBlendStart, c.sprintBlendEnd, s);
    const runBand = smoothstep(c.runBlendStart, c.walkBlendEnd + 0.55, s);
    const runW = runBand * (1 - sprintW);
    const walkW = moving * (1 - runBand);
    const idleW = 1 - moving;

    this.idleWeight = idleW;
    this.walkWeight = walkW;
    this.runWeight = runW;
    this.sprintWeight = sprintW;

    if (s < 0.15) this.activeLabel = 'Idle';
    else if (s < 2.2) this.activeLabel = 'Walk';
    else if (s < 5.05) this.activeLabel = 'Run';
    else this.activeLabel = 'Sprint';
  }
}
