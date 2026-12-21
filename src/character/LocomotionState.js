import {
  SpringAngle,
  SpringScalar,
  clamp,
  deltaAngle,
  expDamp,
  smoothstep,
} from '../core/springs.js';
import { LOCOMOTION_CONFIG } from './rigConfig.js';

/**
 * Velocity-driven 3D locomotion controller with:
 * - Snappy critically-damped horizontal movement (WASD = Run, Shift/E = Sprint, Alt/Ctrl = Walk)
 * - Instant zero-delay Jump with coyote time, jump buffering & variable jump height
 * - Smooth AABB obstacle collision & sloped ramp support
 */
export class LocomotionState {
  constructor() {
    this.position = { x: 0, y: 0, z: 0 };
    this.velocity = { x: 0, y: 0, z: 0 };
    this.acceleration = { x: 0, z: 0 };
    this.inputDir = { x: 0, z: 0 };
    this.desiredVel = { x: 0, z: 0 };

    // Grounding & jumping state
    this.isGrounded = true;
    this.groundHeight = 0;
    this.distanceToGround = 0;
    this.coyoteTimer = 0;
    this.jumpBufferTimer = 0;
    this.airTime = 0;
    this.justJumped = false;
    this.justLanded = false;
    this.landImpactSpeed = 0;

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

    // Input ramps (fast analog feel for digital keys)
    this.inputXSpring = new SpringScalar(0);
    this.inputZSpring = new SpringScalar(0);

    // Continuous gait blend weights
    this.idleWeight = 1;
    this.walkWeight = 0;
    this.runWeight = 0;
    this.sprintWeight = 0;
    this.activeLabel = 'Idle';

    // Default gait is brisk Run (WASD = Run, Shift/E = Sprint, Alt/Ctrl = Walk)
    this.defaultGait = 'run';
    this.speedMultiplier = 1.0;
    this.autoPattern = 'manual';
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
    this.velocity.y = 0;
    this.velocity.z = 0;
    this.acceleration.x = 0;
    this.acceleration.z = 0;
    this.isGrounded = true;
    this.groundHeight = 0;
    this.distanceToGround = 0;
    this.coyoteTimer = 0;
    this.jumpBufferTimer = 0;
    this.airTime = 0;
    this.justJumped = false;
    this.justLanded = false;
    this.landImpactSpeed = 0;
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

  _resolveTargetSpeed(isSprintHeld, isWalkHeld) {
    const c = LOCOMOTION_CONFIG;
    if (isSprintHeld) return c.sprintSpeed * this.speedMultiplier;
    if (isWalkHeld) return c.walkSpeed * this.speedMultiplier;
    if (this.defaultGait === 'sprint') return c.sprintSpeed * this.speedMultiplier;
    if (this.defaultGait === 'walk') return c.walkSpeed * this.speedMultiplier;
    return c.runSpeed * this.speedMultiplier;
  }

  _getAutoInput(dt) {
    this.autoTime += dt;
    const t = this.autoTime;
    if (this.autoPattern === 'walkLoop') {
      const ang = t * 0.55;
      return {
        dirX: Math.cos(ang),
        dirZ: -Math.sin(ang),
        mag: 1,
        targetSpeed: LOCOMOTION_CONFIG.walkSpeed * this.speedMultiplier,
      };
    }
    if (this.autoPattern === 'runLoop') {
      const ang = t * 0.92;
      return {
        dirX: Math.cos(ang),
        dirZ: -Math.sin(ang),
        mag: 1,
        targetSpeed: LOCOMOTION_CONFIG.runSpeed * this.speedMultiplier,
      };
    }
    if (this.autoPattern === 'sprintLoop') {
      const ang = t * 1.05;
      return {
        dirX: Math.cos(ang),
        dirZ: -Math.sin(ang),
        mag: 1,
        targetSpeed: LOCOMOTION_CONFIG.sprintSpeed * this.speedMultiplier,
      };
    }
    if (this.autoPattern === 'figure8') {
      const omega = 0.65;
      const a = 5.5;
      const vx = a * omega * Math.cos(omega * t);
      const vz = a * omega * Math.cos(2 * omega * t) * 1.15;
      const len = Math.hypot(vx, vz) || 1;
      return {
        dirX: vx / len,
        dirZ: vz / len,
        mag: 1,
        targetSpeed: LOCOMOTION_CONFIG.runSpeed * this.speedMultiplier,
      };
    }
    return null;
  }

  step(
    dt,
    rawMove,
    camForward,
    camRight,
    isSprintHeld,
    isWalkHeld,
    jumpPressed,
    isJumpHeld,
    level
  ) {
    const c = LOCOMOTION_CONFIG;
    this.justJumped = false;
    this.justLanded = false;
    this.landImpactSpeed = 0;

    // Buffer jump press so pressing just before touchdown fires immediately
    if (jumpPressed) {
      this.jumpBufferTimer = c.jumpBufferTime;
    } else {
      this.jumpBufferTimer = Math.max(0, this.jumpBufferTimer - dt);
    }

    if (this.isGrounded) {
      this.coyoteTimer = c.coyoteTime;
    } else {
      this.coyoteTimer = Math.max(0, this.coyoteTimer - dt);
    }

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
      targetSpeed = this._resolveTargetSpeed(isSprintHeld, isWalkHeld);
    }

    // Fast analog-like input smoothing
    this.inputXSpring.step(worldDirX * mag, c.inputSmoothTime, dt);
    this.inputZSpring.step(worldDirZ * mag, c.inputSmoothTime, dt);

    const sx = this.inputXSpring.value;
    const sz = this.inputZSpring.value;
    const sMag = Math.min(1, Math.hypot(sx, sz));
    this.inputDir.x = sMag > 1e-4 ? sx / sMag : 0;
    this.inputDir.z = sMag > 1e-4 ? sz / sMag : 0;

    // Subtle speed moderation on sharp 180-deg pivots (still quick and punchy!)
    const curYaw = this.yawSpring.value;
    const fwdX = Math.sin(curYaw);
    const fwdZ = Math.cos(curYaw);
    let alignScale = 1.0;
    if (this.isGrounded && sMag > 0.15 && this.speed > 1.2) {
      const alignment = this.inputDir.x * fwdX + this.inputDir.z * fwdZ;
      alignScale = 0.56 + 0.44 * smoothstep(-0.88, 0.45, alignment);
    }

    this.desiredVel.x = this.inputDir.x * sMag * targetSpeed * alignScale;
    this.desiredVel.z = this.inputDir.z * sMag * targetSpeed * alignScale;

    const desiredSpeed = Math.hypot(this.desiredVel.x, this.desiredVel.z);
    const isAccelerating = desiredSpeed > this.speed;
    let smoothTime;
    if (!this.isGrounded) {
      smoothTime = c.airAccelSmoothTime;
    } else if (isAccelerating) {
      smoothTime = desiredSpeed > 6.2 ? c.sprintAccelSmoothTime : c.accelSmoothTime;
    } else {
      smoothTime = c.decelSmoothTime;
    }

    const velRate = 2.0 / smoothTime;
    this.velocity.x = expDamp(this.velocity.x, this.desiredVel.x, velRate, dt);
    this.velocity.z = expDamp(this.velocity.z, this.desiredVel.z, velRate, dt);

    if (desiredSpeed < 0.01 && Math.hypot(this.velocity.x, this.velocity.z) < 0.015) {
      this.velocity.x = 0;
      this.velocity.z = 0;
    }

    // Acceleration tracking
    const rawAx = (this.velocity.x - this._prevVelX) / dt;
    const rawAz = (this.velocity.z - this._prevVelZ) / dt;
    this._prevVelX = this.velocity.x;
    this._prevVelZ = this.velocity.z;
    this.acceleration.x = expDamp(this.acceleration.x, rawAx, 12, dt);
    this.acceleration.z = expDamp(this.acceleration.z, rawAz, 12, dt);

    // Instant zero-delay Jump trigger (uses coyote time & jump buffer!)
    if (this.jumpBufferTimer > 0 && this.coyoteTimer > 0) {
      this.velocity.y = c.jumpVelocity;
      this.isGrounded = false;
      this.coyoteTimer = 0;
      this.jumpBufferTimer = 0;
      this.airTime = 0;
      this.justJumped = true;
    }

    // Vertical gravity (crisper fall + variable jump height on Space release)
    if (!this.isGrounded) {
      this.airTime += dt;
      let grav = c.gravity;
      if (this.velocity.y < 0) {
        grav *= c.fallGravityMultiplier;
      } else if (!isJumpHeld && this.velocity.y > 1.2) {
        grav *= c.lowJumpGravityMultiplier;
      }
      this.velocity.y = Math.max(-c.maxFallSpeed, this.velocity.y - grav * dt);
    }

    // Integrate 3D position
    this.position.x += this.velocity.x * dt;
    this.position.z += this.velocity.z * dt;
    this.position.y += this.velocity.y * dt;

    // Resolve horizontal collision with obstacle walls (generous ledge-lip forgiveness while airborne!)
    const activeStepTol = this.isGrounded ? c.stepUpTolerance : c.airLedgeForgiveness;
    if (level) {
      level.resolveHorizontalCollisions(
        this.position,
        c.collisionRadius,
        activeStepTol
      );
    }

    // Query surface height directly below character (generous pad so feet catch platform lips)
    const groundY = level
      ? level.getGroundHeightAt(
          this.position.x,
          this.position.z,
          this.position.y,
          activeStepTol,
          0.18
        )
      : 0;
    this.groundHeight = groundY;

    // Grounded / landing resolution
    if (this.isGrounded) {
      // Check if we walked/ran off a ledge
      if (this.position.y - groundY > 0.34) {
        this.isGrounded = false;
        this.airTime = 0;
      } else {
        // Glue smoothly down ramps and gently step up small ledges
        this.position.y = expDamp(this.position.y, groundY, 26, dt);
        if (Math.abs(this.position.y - groundY) < 0.004) {
          this.position.y = groundY;
        }
        this.velocity.y = 0;
      }
    } else {
      const catchingLedge = this.velocity.y <= 0.4 && this.position.y <= groundY + 0.06 && this.position.y >= groundY - activeStepTol;
      if (this.position.y <= groundY && this.velocity.y <= 0 || catchingLedge && groundY > 0.05) {
        this.landImpactSpeed = Math.abs(this.velocity.y);
        this.position.y = groundY;
        this.velocity.y = 0;
        this.isGrounded = true;
        this.justLanded = true;
      }
    }

    this.distanceToGround = Math.max(0, this.position.y - groundY);

    // Update speed scalars
    this.speed = Math.hypot(this.velocity.x, this.velocity.z);

    // Agile facing toward input/travel direction
    if (sMag > 0.06 || this.speed > 0.25) {
      const steerX = sMag > 0.12 ? this.inputDir.x : this.velocity.x;
      const steerZ = sMag > 0.12 ? this.inputDir.z : this.velocity.z;
      const targetYaw = Math.atan2(steerX, steerZ);

      const turnSmooth = !this.isGrounded
        ? 0.24
        : this.speed < 0.5
          ? c.turnSmoothTimeIdle
          : this.speed < 2.9
            ? c.turnSmoothTimeWalk
            : this.speed < 6.0
              ? c.turnSmoothTimeRun
              : c.turnSmoothTimeSprint;

      this.yawSpring.step(targetYaw, turnSmooth, dt);
    }

    const yaw = this.yawSpring.value;
    const rawYawRate = deltaAngle(this._prevYaw, yaw) / dt;
    this._prevYaw = yaw;
    this.yawRate = expDamp(this.yawRate, rawYawRate, 14, dt);

    const nfX = Math.sin(yaw);
    const nfZ = Math.cos(yaw);
    const nlX = Math.cos(yaw);
    const nlZ = -Math.sin(yaw);

    this.forwardSpeed = this.velocity.x * nfX + this.velocity.z * nfZ;
    this.lateralSpeed = this.velocity.x * nlX + this.velocity.z * nlZ;
    this.forwardAccel = this.acceleration.x * nfX + this.acceleration.z * nfZ;
    this.lateralAccel = this.acceleration.x * nlX + this.acceleration.z * nlZ;

    // Dynamic lean from ankles + lateral turn bank
    this._updateWeights();
    const baseLean =
      this.walkWeight * c.forwardLeanWalk +
      this.runWeight * c.forwardLeanRun +
      this.sprintWeight * c.forwardLeanSprint;
    const targetLeanPitch = this.isGrounded
      ? clamp(
          baseLean + this.forwardAccel * c.forwardLeanPerAccel,
          c.maxBackLean,
          c.maxForwardLean
        )
      : clamp(this.velocity.y * -0.015 + (this.speed / 8.5) * 0.18, -0.1, 0.3);

    const targetLeanRoll = clamp(
      -this.yawRate * this.speed * c.bankPerYawVelSpeed,
      -c.maxBankAngle,
      c.maxBankAngle
    );

    this.leanPitchSpring.step(targetLeanPitch, 0.13, dt);
    this.leanRollSpring.step(targetLeanRoll, 0.14, dt);
  }

  _updateWeights() {
    const c = LOCOMOTION_CONFIG;
    const s = this.speed;

    if (!this.isGrounded) {
      this.activeLabel = this.velocity.y > 0.6 ? 'Jump' : 'Fall';
    } else if (s < 0.18) {
      this.activeLabel = 'Idle';
    } else if (s < 2.8) {
      this.activeLabel = 'Walk';
    } else if (s < 6.4) {
      this.activeLabel = 'Run';
    } else {
      this.activeLabel = 'Sprint';
    }

    const moving = smoothstep(0.06, 0.6, s);
    const sprintW = smoothstep(c.sprintBlendStart, c.sprintBlendEnd, s);
    const runBand = smoothstep(c.runBlendStart, c.walkBlendEnd + 0.55, s);
    const runW = runBand * (1 - sprintW);
    const walkW = moving * (1 - runBand);
    const idleW = 1 - moving;

    this.idleWeight = idleW;
    this.walkWeight = walkW;
    this.runWeight = runW;
    this.sprintWeight = sprintW;
  }
}
