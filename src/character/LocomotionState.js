import {
  SpringAngle,
  SpringScalar,
  clamp,
  deltaAngle,
  expDamp,
  lerp,
  smoothstep,
} from '../core/springs.js';
import { LOCOMOTION_CONFIG } from './rigConfig.js';

/**
 * Velocity-driven locomotion controller inspired by grounded AAA movement:
 * - Dedicated transition states: idle | start | cruise | stop | pivot | air
 * - Snappy initial startup (never sluggish indoors) vs heavy sprint inertia
 * - Real angular anticipation vector (head & chest lead hip rotation)
 * - Systemic collision impact normal reporting for dynamic physics reactions
 */
export class LocomotionState {
  constructor() {
    this.position = { x: 0, y: 0, z: 0 };
    this.velocity = { x: 0, y: 0, z: 0 };
    this.acceleration = { x: 0, z: 0 };
    this.inputDir = { x: 0, z: 0 };
    this.desiredVel = { x: 0, z: 0 };
    this.inputMag = 0;

    // Grounding & jumping state
    this.isGrounded = true;
    this.groundHeight = 0;
    this.groundNormal = { x: 0, y: 1, z: 0 };
    this.distanceToGround = 0;
    this.coyoteTimer = 0;
    this.jumpBufferTimer = 0;
    this.airTime = 0;

    // Transition state machine ('idle' | 'start' | 'cruise' | 'stop' | 'pivot' | 'air')
    this.locoMode = 'idle';
    this.modeTimer = 0;
    this.modeDuration = 0;
    this.modeIntensity = 0; // 0..1 normalized strength of start/stop/pivot
    this.stopFootSide = 1;  // +1 left leading, -1 right leading (set by GaitAnimator)
    this.pivotTargetYaw = 0;
    this.pivotTurnSign = 1;
    this._pivotCooldown = 0;
    this._startupBoostTimer = 0;

    // One-shot events consumed by GaitAnimator, FootDust, and FollowCamera
    this.justJumped = false;
    this.justLanded = false;
    this.landImpactSpeed = 0;
    this.justStarted = false;
    this.justStopped = false;
    this.justPivoted = false;
    this.bumpEvent = null; // { strength, localX, localZ, worldX, worldY, worldZ, nx, nz }
    this._bumpCooldown = 0;
    this._inWallContact = false;

    // Orientation & anticipation lead
    this.yawSpring = new SpringAngle(0);
    this.yawRate = 0;
    this.headLeadYaw = 0; // Target yaw delta relative to hips (head leads!)
    this.chestLeadYaw = 0;

    // Smoothed scalar motion state
    this.speed = 0;
    this.forwardSpeed = 0;
    this.lateralSpeed = 0;
    this.forwardAccel = 0;
    this.lateralAccel = 0;

    // Inertial lean & banking springs
    this.leanPitchSpring = new SpringScalar(0);
    this.leanRollSpring = new SpringScalar(0);

    // Input ramps
    this.inputXSpring = new SpringScalar(0);
    this.inputZSpring = new SpringScalar(0);

    // Continuous gait blend weights
    this.idleWeight = 1;
    this.walkWeight = 0;
    this.runWeight = 0;
    this.sprintWeight = 0;
    this.activeLabel = 'Idle';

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
    this.inputMag = 0;
    this.isGrounded = true;
    this.groundHeight = 0;
    this.groundNormal.x = 0;
    this.groundNormal.y = 1;
    this.groundNormal.z = 0;
    this.distanceToGround = 0;
    this.coyoteTimer = 0;
    this.jumpBufferTimer = 0;
    this.airTime = 0;

    this.locoMode = 'idle';
    this.modeTimer = 0;
    this.modeDuration = 0;
    this.modeIntensity = 0;
    this.pivotTurnSign = 1;
    this._pivotCooldown = 0;
    this._startupBoostTimer = 0;

    this.justJumped = false;
    this.justLanded = false;
    this.landImpactSpeed = 0;
    this.justStarted = false;
    this.justStopped = false;
    this.justPivoted = false;
    this.bumpEvent = null;
    this._bumpCooldown = 0;

    this.yawSpring.reset(0);
    this.headLeadYaw = 0;
    this.chestLeadYaw = 0;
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
    this.justStarted = false;
    this.justStopped = false;
    this.justPivoted = false;
    this.bumpEvent = null;

    this._pivotCooldown = Math.max(0, this._pivotCooldown - dt);
    this._bumpCooldown = Math.max(0, this._bumpCooldown - dt);
    this._startupBoostTimer = Math.max(0, this._startupBoostTimer - dt);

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

    this.inputXSpring.step(worldDirX * mag, c.inputSmoothTime, dt);
    this.inputZSpring.step(worldDirZ * mag, c.inputSmoothTime, dt);

    const sx = this.inputXSpring.value;
    const sz = this.inputZSpring.value;
    const sMag = Math.min(1, Math.hypot(sx, sz));
    this.inputMag = sMag;
    this.inputDir.x = sMag > 1e-4 ? sx / sMag : 0;
    this.inputDir.z = sMag > 1e-4 ? sz / sMag : 0;

    // ------------------------------------------------------------------
    // Transition State Machine (Start-Run, Stop-Run, 180° Plant-and-Cut)
    // ------------------------------------------------------------------
    const curYaw = this.yawSpring.value;
    const desiredYaw = mag > 0.12 ? Math.atan2(worldDirX, worldDirZ) : curYaw;
    const rawHeadingDiff = mag > 0.12 ? deltaAngle(curYaw, desiredYaw) : 0;
    const absHeadingDiff = Math.abs(rawHeadingDiff);

    if (!this.isGrounded) {
      this.locoMode = 'air';
      this.modeTimer += dt;
    } else {
      // Trigger Start-Run burst from Idle (instant snappy impulse!)
      if ((this.locoMode === 'idle' || this.locoMode === 'stop') && mag > 0.2 && this.speed < 2.2) {
        this.locoMode = 'start';
        this.modeTimer = 0;
        this.modeDuration = c.startDuration;
        this.modeIntensity = clamp(targetSpeed / c.sprintSpeed, 0.35, 1.0);
        this._startupBoostTimer = 0.17;
        this.justStarted = true;
      }
      // Trigger 180° Plant-and-Cut Pivot on sharp reversal at speed
      else if (
        this.locoMode !== 'pivot' &&
        this._pivotCooldown <= 0 &&
        mag > 0.25 &&
        this.speed > c.pivotMinSpeed &&
        absHeadingDiff > c.pivotAngleThreshold
      ) {
        this.locoMode = 'pivot';
        this.modeTimer = 0;
        this.modeDuration = c.pivotDuration;
        this.modeIntensity = clamp((this.speed - 2.0) / 6.2, 0.35, 1.0);
        this.pivotTargetYaw = desiredYaw;
        this.pivotTurnSign = rawHeadingDiff >= 0 ? 1 : -1;
        this._pivotCooldown = c.pivotCooldown;
        this.justPivoted = true;
      }
      // Trigger Multi-Step Hard Stop when releasing input from run/sprint
      else if (
        (this.locoMode === 'cruise' || this.locoMode === 'start') &&
        mag < 0.08 &&
        this.speed > c.stopTriggerSpeed
      ) {
        this.locoMode = 'stop';
        this.modeTimer = 0;
        this.modeIntensity = clamp((this.speed - 2.0) / 6.2, 0.3, 1.0);
        this.modeDuration = lerp(c.stopDurationMin, c.stopDurationMax, this.modeIntensity);
        this.justStopped = true;
      }

      this.modeTimer += dt;

      // Natural state exits
      if (this.locoMode === 'start' && this.modeTimer >= this.modeDuration) {
        this.locoMode = mag > 0.08 ? 'cruise' : 'idle';
        this.modeTimer = 0;
      } else if (this.locoMode === 'pivot') {
        if (mag > 0.12) this.pivotTargetYaw = desiredYaw;
        if (this.modeTimer >= this.modeDuration) {
          this.locoMode = mag > 0.08 ? 'start' : 'stop';
          this.modeTimer = 0;
          this.modeDuration = 0.20;
          this._startupBoostTimer = mag > 0.08 ? 0.12 : 0;
        }
      } else if (this.locoMode === 'stop') {
        if (this.modeTimer >= this.modeDuration || this.speed < 0.18) {
          this.locoMode = mag > 0.08 ? 'cruise' : 'idle';
          this.modeTimer = 0;
        }
      } else if (this.locoMode === 'cruise' && mag < 0.05 && this.speed < 0.22) {
        this.locoMode = 'idle';
        this.modeTimer = 0;
      } else if (this.locoMode === 'idle' && mag > 0.08) {
        this.locoMode = 'cruise';
        this.modeTimer = 0;
      }
    }

    // Desired velocity (braked sharply during Pivot plant phase!)
    let alignScale = 1.0;
    if (this.isGrounded && this.locoMode === 'pivot') {
      const p = clamp(this.modeTimer / Math.max(0.01, this.modeDuration), 0, 1);
      // Plant/brake in first 45%, then explode into the new direction!
      alignScale = p < 0.45 ? lerp(0.18, 0.35, p / 0.45) : lerp(0.35, 1.0, (p - 0.45) / 0.55);
    } else if (this.isGrounded && sMag > 0.15 && this.speed > 1.2) {
      const fwdX = Math.sin(curYaw);
      const fwdZ = Math.cos(curYaw);
      const alignment = this.inputDir.x * fwdX + this.inputDir.z * fwdZ;
      alignScale = 0.52 + 0.48 * smoothstep(-0.88, 0.45, alignment);
    }

    this.desiredVel.x = this.inputDir.x * sMag * targetSpeed * alignScale;
    this.desiredVel.z = this.inputDir.z * sMag * targetSpeed * alignScale;

    // Asymmetric inertia: snappy startup indoors, heavy momentum at sprint/stop!
    const desiredSpeed = Math.hypot(this.desiredVel.x, this.desiredVel.z);
    const isAccelerating = desiredSpeed > this.speed;
    let smoothTime;
    if (!this.isGrounded) {
      smoothTime = c.airAccelSmoothTime;
    } else if (this.locoMode === 'pivot') {
      smoothTime = c.pivotDecelSmoothTime;
    } else if (this._startupBoostTimer > 0 && isAccelerating) {
      smoothTime = c.startupAccelSmoothTime;
    } else if (isAccelerating) {
      smoothTime = desiredSpeed > 6.2 ? c.sprintAccelSmoothTime : c.accelSmoothTime;
    } else {
      // Heavy multi-step deceleration from sprint, crisp quick stop from walk
      smoothTime =
        this.speed > 6.0
          ? c.sprintDecelSmoothTime
          : this.speed > 2.6
            ? c.runDecelSmoothTime
            : c.walkDecelSmoothTime;
    }

    const velRate = 2.0 / smoothTime;
    this.velocity.x = expDamp(this.velocity.x, this.desiredVel.x, velRate, dt);
    this.velocity.z = expDamp(this.velocity.z, this.desiredVel.z, velRate, dt);

    if (desiredSpeed < 0.01 && Math.hypot(this.velocity.x, this.velocity.z) < 0.018) {
      this.velocity.x = 0;
      this.velocity.z = 0;
    }

    // Track acceleration for inertial pitch/roll
    const rawAx = (this.velocity.x - this._prevVelX) / dt;
    const rawAz = (this.velocity.z - this._prevVelZ) / dt;
    this._prevVelX = this.velocity.x;
    this._prevVelZ = this.velocity.z;
    this.acceleration.x = expDamp(this.acceleration.x, rawAx, 12, dt);
    this.acceleration.z = expDamp(this.acceleration.z, rawAz, 12, dt);

    // Zero-delay Jump trigger
    if (this.jumpBufferTimer > 0 && this.coyoteTimer > 0) {
      this.velocity.y = c.jumpVelocity;
      this.isGrounded = false;
      this.locoMode = 'air';
      this.modeTimer = 0;
      this.coyoteTimer = 0;
      this.jumpBufferTimer = 0;
      this.airTime = 0;
      this.justJumped = true;
    }

    // Vertical gravity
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

    // Horizontal wall collision + systemic physics bump impact detection
    const activeStepTol = this.isGrounded ? c.stepUpTolerance : c.airLedgeForgiveness;
    if (level) {
      const col = level.resolveHorizontalCollisions(
        this.position,
        c.collisionRadius,
        activeStepTol
      );
      if (col.hit) {
        const intoWallSpeed = -(this.velocity.x * col.nx + this.velocity.z * col.nz);
        if (!this._inWallContact && intoWallSpeed > 2.3 && this._bumpCooldown <= 0) {
          const strength = clamp((intoWallSpeed - 1.8) / 6.2, 0.25, 1.0);
          const yaw = this.yawSpring.value;
          const nlX = Math.cos(yaw);
          const nlZ = -Math.sin(yaw);
          const nfX = Math.sin(yaw);
          const nfZ = Math.cos(yaw);
          this.bumpEvent = {
            strength,
            localX: col.nx * nlX + col.nz * nlZ,
            localZ: col.nx * nfX + col.nz * nfZ,
            worldX: this.position.x - col.nx * c.collisionRadius,
            worldY: this.position.y + 0.9,
            worldZ: this.position.z - col.nz * c.collisionRadius,
            nx: col.nx,
            nz: col.nz,
          };
          this._bumpCooldown = 0.45;
          this.velocity.x += col.nx * intoWallSpeed * 0.42;
          this.velocity.z += col.nz * intoWallSpeed * 0.42;
        }
        this._inWallContact = true;
      } else {
        this._inWallContact = false;
      }
    }

    // Query surface height + exact normal underneath character
    const info = level
      ? level.getGroundInfoAt(
          this.position.x,
          this.position.z,
          this.position.y,
          activeStepTol,
          0.18
        )
      : { height: 0, nx: 0, ny: 1, nz: 0 };
    this.groundHeight = info.height;
    this.groundNormal.x = info.nx;
    this.groundNormal.y = info.ny;
    this.groundNormal.z = info.nz;

    if (this.isGrounded) {
      if (this.position.y - info.height > 0.34) {
        this.isGrounded = false;
        this.locoMode = 'air';
        this.modeTimer = 0;
        this.airTime = 0;
      } else {
        this.position.y = expDamp(this.position.y, info.height, 28, dt);
        if (Math.abs(this.position.y - info.height) < 0.004) {
          this.position.y = info.height;
        }
        this.velocity.y = 0;
      }
    } else {
      const catchingLedge =
        this.velocity.y <= 0.4 &&
        this.position.y <= info.height + 0.06 &&
        this.position.y >= info.height - activeStepTol;
      if ((this.position.y <= info.height && this.velocity.y <= 0) || (catchingLedge && info.height > 0.05)) {
        this.landImpactSpeed = Math.abs(this.velocity.y);
        this.position.y = info.height;
        this.velocity.y = 0;
        this.isGrounded = true;
        this.justLanded = true;
        this.locoMode = mag > 0.08 ? 'cruise' : 'idle';
        this.modeTimer = 0;
      }
    }

    this.distanceToGround = Math.max(0, this.position.y - info.height);
    this.speed = Math.hypot(this.velocity.x, this.velocity.z);

    // Agile facing rotation with ~0.11–0.19s smoothing (never snaps!)
    if (this.locoMode === 'pivot') {
      this.yawSpring.step(this.pivotTargetYaw, c.turnSmoothTimePivot, dt);
    } else if (sMag > 0.06 || this.speed > 0.25) {
      const steerX = sMag > 0.12 ? this.inputDir.x : this.velocity.x;
      const steerZ = sMag > 0.12 ? this.inputDir.z : this.velocity.z;
      const targetYaw = Math.atan2(steerX, steerZ);

      const turnSmooth = !this.isGrounded
        ? 0.24
        : this.speed < 0.5
          ? c.turnSmoothTimeIdle
          : this.speed < 2.9
            ? c.turnSmoothTimeWalk
            : this.speed < 6.2
              ? c.turnSmoothTimeRun
              : c.turnSmoothTimeSprint;

      this.yawSpring.step(targetYaw, turnSmooth, dt);
    }

    const yaw = this.yawSpring.value;
    const rawYawRate = deltaAngle(this._prevYaw, yaw) / dt;
    this._prevYaw = yaw;
    this.yawRate = expDamp(this.yawRate, rawYawRate, 14, dt);

    // Compute anticipatory head & chest look-at lead BEFORE the hips catch up!
    if (mag > 0.1) {
      const leadAngle = deltaAngle(yaw, desiredYaw);
      this.headLeadYaw = clamp(leadAngle, -c.maxHeadLeadYaw, c.maxHeadLeadYaw);
      this.chestLeadYaw = clamp(leadAngle * 0.65, -c.maxChestLeadYaw, c.maxChestLeadYaw);
    } else {
      this.headLeadYaw = 0;
      this.chestLeadYaw = 0;
    }

    const nfX = Math.sin(yaw);
    const nfZ = Math.cos(yaw);
    const nlX = Math.cos(yaw);
    const nlZ = -Math.sin(yaw);

    this.forwardSpeed = this.velocity.x * nfX + this.velocity.z * nfZ;
    this.lateralSpeed = this.velocity.x * nlX + this.velocity.z * nlZ;
    this.forwardAccel = this.acceleration.x * nfX + this.acceleration.z * nfZ;
    this.lateralAccel = this.acceleration.x * nlX + this.acceleration.z * nlZ;

    // Momentum-driven posture lean (lunge forward on start, lean back on hard stop!)
    this._updateWeights();
    const baseLean =
      this.walkWeight * c.forwardLeanWalk +
      this.runWeight * c.forwardLeanRun +
      this.sprintWeight * c.forwardLeanSprint;

    let targetLeanPitch;
    if (!this.isGrounded) {
      targetLeanPitch = clamp(this.velocity.y * -0.015 + (this.speed / 8.5) * 0.18, -0.1, 0.3);
    } else if (this.locoMode === 'start') {
      const p = clamp(this.modeTimer / Math.max(0.01, this.modeDuration), 0, 1);
      const lunge = Math.sin(p * Math.PI) * 0.16 * this.modeIntensity;
      targetLeanPitch = clamp(baseLean + lunge + this.forwardAccel * c.forwardLeanPerAccel * 0.5, c.maxBackLean, c.maxForwardLean);
    } else if (this.locoMode === 'stop') {
      const p = clamp(this.modeTimer / Math.max(0.01, this.modeDuration), 0, 1);
      const braceBack = -Math.sin(p * Math.PI) * 0.24 * this.modeIntensity;
      targetLeanPitch = clamp(braceBack + this.forwardAccel * 0.012, c.maxBackLean, c.maxForwardLean);
    } else if (this.locoMode === 'pivot') {
      const p = clamp(this.modeTimer / Math.max(0.01, this.modeDuration), 0, 1);
      const dipBack = p < 0.5 ? -0.14 * this.modeIntensity : 0.18 * this.modeIntensity;
      targetLeanPitch = clamp(dipBack, c.maxBackLean, c.maxForwardLean);
    } else {
      targetLeanPitch = clamp(
        baseLean + this.forwardAccel * c.forwardLeanPerAccel,
        c.maxBackLean,
        c.maxForwardLean
      );
    }

    const pivotExtraRoll =
      this.locoMode === 'pivot'
        ? this.pivotTurnSign * -0.18 * this.modeIntensity * Math.sin(clamp(this.modeTimer / this.modeDuration, 0, 1) * Math.PI)
        : 0;
    const targetLeanRoll = clamp(
      -this.yawRate * this.speed * c.bankPerYawVelSpeed + pivotExtraRoll,
      -c.maxBankAngle,
      c.maxBankAngle
    );

    this.leanPitchSpring.step(targetLeanPitch, 0.11, dt);
    this.leanRollSpring.step(targetLeanRoll, 0.125, dt);
  }

  _updateWeights() {
    const c = LOCOMOTION_CONFIG;
    const s = this.speed;

    if (!this.isGrounded) {
      this.activeLabel = this.velocity.y > 0.6 ? 'Jump' : 'Fall';
    } else if (this.locoMode === 'pivot') {
      this.activeLabel = 'Pivot';
    } else if (this.locoMode === 'stop') {
      this.activeLabel = 'Stop';
    } else if (this.locoMode === 'start') {
      this.activeLabel = 'Start';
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
