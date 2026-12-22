import * as THREE from 'three';
import {
  SpringAngle,
  SpringScalar,
  clamp,
  deltaAngle,
  expDamp,
  lerp,
  smootherstep,
  smoothstep,
} from '../core/springs.js';
import { LOCOMOTION_CONFIG, TRAVERSAL_CONFIG } from './rigConfig.js';

const _yAxis = new THREE.Vector3(0, 1, 0);
const _targetQuat = new THREE.Quaternion();
const _eulerCheck = new THREE.Euler(0, 0, 0, 'YXZ');

export function isLedgeTraversalMode(mode) {
  return (
    mode === 'lowMantle' ||
    mode === 'forearmSlam' ||
    mode === 'midCatch' ||
    mode === 'overheadHang'
  );
}

export function isAnyParkourMode(mode) {
  return mode === 'vault' || mode === 'climb' || isLedgeTraversalMode(mode);
}

/**
 * Continuous momentum 3D locomotion & 6-tier parkour controller:
 * - Modes: idle | start | cruise | stop | pivot | air | jumpGather
 *          vault | lowMantle | forearmSlam | midCatch | overheadHang | climb
 * - Zero dead-stop upright idle resets when movement input is held
 * - 3-window non-penetrating L-curve trajectory outside wall planes (P0-3)
 * - Early sprint-cancel exit window into crouched drive-phase sprint (P1-1)
 * - Asymmetric gravity (15 up / 24 down) + standing jump gather (P2-3)
 * - 2D momentum-scaled wingspan stumble-recovery landings (P1-4)
 */
export class LocomotionState {
  constructor() {
    this.position = { x: 0, y: 0, z: 0 };
    this.velocity = { x: 0, y: 0, z: 0 };
    this.acceleration = { x: 0, z: 0 };
    this.inputDir = { x: 0, z: 1 };
    this.desiredVel = { x: 0, z: 0 };
    this.inputMag = 0;

    this.isGrounded = true;
    this.groundHeight = 0;
    this.groundNormal = { x: 0, y: 1, z: 0 };
    this.distanceToGround = 0;
    this.coyoteTimer = 0;
    this.jumpBufferTimer = 0;
    this.jumpGatherTimer = 0;
    this._gatherJumpHeld = false;
    this.airTime = 0;

    // Continuous locomotion / parkour state
    this.locoMode = 'idle';
    this.modeTimer = 0;
    this.modeDuration = 0;
    this.modeIntensity = 0;
    this.stopFootSide = 1;
    this.pivotTargetYaw = 0;
    this.pivotTurnSign = 1;
    this._pivotCooldown = 0;
    this._startupBoostTimer = 0;

    // Active parkour traversal data & momentum carry
    this.parkour = null;
    this._parkourCooldown = 0;
    this.climbPhase = 0;
    this.climbVelY = 0;
    this.climbVelSide = 0;
    this.driveSprintTimer = 0;
    this.driveSprintPitch = 0;
    this.stumbleTimer = 0;
    this.stumbleDuration = 0.70;
    this.stumbleStrength = 0;
    this.anticipatoryLedge = null;
    this.autoStepActive = false;
    this.climbOrbitSide = 1;

    // Wall proximity & edge balance state
    this.wallProx = { weight: 0, nx: 0, nz: 1 };
    this.edgeInfo = { weight: 0, nx: 0, nz: 0, depth: 0 };

    // One-shot events consumed by GaitAnimator, FootDust, and FollowCamera
    this.justJumped = false;
    this.justLanded = false;
    this.landImpactSpeed = 0;
    this.landVerticalSpeed = 0;
    this.landHorizontalSpeed = 0;
    this.justStarted = false;
    this.justStopped = false;
    this.justPivoted = false;
    this.justVaulted = false;
    this.justMantled = false;
    this.justGrabbedWall = false;
    this.heavyStumbleEvent = null;
    this.parkourImpact = null;
    this.landingEdgeHit = null;
    this.landingRecoveryTimer = 0;
    this.lastLandStrength = 0;
    this.didCatchLedge = false;
    this._vaultPlantFired = false;
    this._mantleCatchFired = false;
    this._mantleFootFired = false;
    this.bumpEvent = null;
    this._bumpCooldown = 0;
    this._inWallContact = false;
    this._nextVaultHand = 1;

    // Orientation (THREE.Quaternion.slerp root rotation) & anticipation lead
    this.quaternion = new THREE.Quaternion();
    this.yawSpring = new SpringAngle(0);
    this.yawRate = 0;
    this.headLeadYaw = 0;
    this.chestLeadYaw = 0;

    // Smoothed scalar motion state
    this.speed = 0;
    this.forwardSpeed = 0;
    this.lateralSpeed = 0;
    this.forwardAccel = 0;
    this.lateralAccel = 0;

    this.leanPitchSpring = new SpringScalar(0);
    this.leanRollSpring = new SpringScalar(0);
    this.inputXSpring = new SpringScalar(0);
    this.inputZSpring = new SpringScalar(0);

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
    this.jumpGatherTimer = 0;
    this._gatherJumpHeld = false;
    this.airTime = 0;

    this.locoMode = 'idle';
    this.modeTimer = 0;
    this.modeDuration = 0;
    this.modeIntensity = 0;
    this.pivotTurnSign = 1;
    this._pivotCooldown = 0;
    this._startupBoostTimer = 0;
    this._parkourCooldown = 0;
    this.parkour = null;
    this.climbPhase = 0;
    this.climbVelY = 0;
    this.climbVelSide = 0;
    this.driveSprintTimer = 0;
    this.driveSprintPitch = 0;
    this.stumbleTimer = 0;
    this.stumbleStrength = 0;
    this.anticipatoryLedge = null;
    this.autoStepActive = false;
    this.wallProx.weight = 0;
    this.edgeInfo = { weight: 0, nx: 0, nz: 0, depth: 0 };

    this.justJumped = false;
    this.justLanded = false;
    this.landImpactSpeed = 0;
    this.landVerticalSpeed = 0;
    this.landHorizontalSpeed = 0;
    this.justStarted = false;
    this.justStopped = false;
    this.justPivoted = false;
    this.justVaulted = false;
    this.justMantled = false;
    this.justGrabbedWall = false;
    this.heavyStumbleEvent = null;
    this.parkourImpact = null;
    this.landingEdgeHit = null;
    this.landingRecoveryTimer = 0;
    this.lastLandStrength = 0;
    this.didCatchLedge = false;
    this._vaultPlantFired = false;
    this._mantleCatchFired = false;
    this._mantleFootFired = false;
    this.bumpEvent = null;
    this._bumpCooldown = 0;
    this._inWallContact = false;

    this.quaternion.identity();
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

  _slerpYaw(targetYaw, smoothTime, dt) {
    _targetQuat.setFromAxisAngle(_yAxis, targetYaw);
    const slerpAlpha = 1 - Math.exp(-(2.2 / Math.max(0.02, smoothTime)) * dt);
    this.quaternion.slerp(_targetQuat, slerpAlpha);
    _eulerCheck.setFromQuaternion(this.quaternion, 'YXZ');
    this.yawSpring.value = _eulerCheck.y;
  }

  _beginVault(target) {
    const cfg = TRAVERSAL_CONFIG.vault;
    // Choose vault hand based on lateral approach or alternating alternation
    const handSide = this._nextVaultHand;
    this._nextVaultHand = -this._nextVaultHand;
    const entrySpeed = Math.max(4.4, this.speed);
    this.parkour = {
      ...target,
      tier: 'vault',
      startX: this.position.x,
      startY: this.position.y,
      startZ: this.position.z,
      handSide,
      entrySpeed,
      exitSpeed: Math.max(4.2, entrySpeed * cfg.exitSpeedRetention),
      exitRetention: cfg.exitSpeedRetention,
      earlyCancelT: cfg.earlyCancelT,
    };
    this.locoMode = 'vault';
    this.modeTimer = 0;
    this.modeDuration = cfg.duration;
    this.isGrounded = false;
    this.velocity.y = 0;
    this.jumpBufferTimer = 0;
    this.coyoteTimer = 0;
    this.jumpGatherTimer = 0;
    this.justVaulted = true;
    this._vaultPlantFired = false;
    this.climbOrbitSide = handSide;
    this._slerpYaw(Math.atan2(-target.nx, -target.nz), 0.04, 0.016);
  }

  _beginLedgeTraversal(target, tier) {
    const cfg = TRAVERSAL_CONFIG[tier] || TRAVERSAL_CONFIG.midCatch;
    const entrySpeed = Math.max(this.speed, 1.5);
    const entryVy = this.velocity.y;
    this.parkour = {
      ...target,
      tier,
      startX: this.position.x,
      startY: this.position.y,
      startZ: this.position.z,
      handSide: this._nextVaultHand,
      entrySpeed,
      entryVy,
      settleBeat: target.startFromClimb ? 0.05 : (cfg.settleBeat || 0.14),
      maxSettleDrop: cfg.maxSettleDrop || 0.12,
      earlyCancelT: cfg.earlyCancelT || 0.78,
      exitRetention: cfg.exitSpeedRetention || 0.65,
      exitTorsoPitch: cfg.exitTorsoPitch || 0.90,
      settleVel: Math.min(0, entryVy),
    };
    this._nextVaultHand = -this._nextVaultHand;
    this.locoMode = tier;
    this.modeTimer = 0;
    this.modeDuration = cfg.duration;
    this.isGrounded = false;
    // Inherit incoming momentum metadata instead of hard-zeroing
    this.velocity.x = 0;
    this.velocity.y = 0;
    this.velocity.z = 0;
    this.jumpBufferTimer = 0;
    this.coyoteTimer = 0;
    this.jumpGatherTimer = 0;
    this.justMantled = true;
    this._mantleCatchFired = Boolean(target.startFromClimb);
    this._mantleFootFired = false;
    this.climbOrbitSide = this.parkour.handSide;
    this._slerpYaw(Math.atan2(-target.nx, -target.nz), 0.05, 0.016);
  }

  _beginClimb(target) {
    const c = LOCOMOTION_CONFIG;
    this.parkour = {
      ...target,
      tier: 'climb',
      startX: this.position.x,
      startY: this.position.y,
      startZ: this.position.z,
      entrySpeed: Math.max(this.speed, 1.5),
      entryVy: this.velocity.y,
    };
    this.position.x = target.wallX + target.nx * c.wallStandOff;
    this.position.z = target.wallZ + target.nz * c.wallStandOff;
    this.position.y = Math.max(0.18, this.position.y);
    this.locoMode = 'climb';
    this.modeTimer = 0;
    this.climbVelY = 0;
    this.climbVelSide = 0;
    this.isGrounded = false;
    this.velocity.x = 0;
    this.velocity.y = 0;
    this.velocity.z = 0;
    this.jumpBufferTimer = 0;
    this.coyoteTimer = 0;
    this.jumpGatherTimer = 0;
    this.justGrabbedWall = true;
    this.climbOrbitSide = this._nextVaultHand;
    this.parkourImpact = {
      kind: 'catch',
      strength: 0.56,
      x: target.wallX + target.nx * 0.04,
      y: this.position.y + 1.48,
      z: target.wallZ + target.nz * 0.04,
      nx: target.nx,
      nz: target.nz,
    };
  }

  _exitToDriveSprint(p, dirX, dirZ, keepAirborne = false, exitY = null) {
    const exitSpeed = Math.max(LOCOMOTION_CONFIG.runSpeed * 0.72, p.entrySpeed * p.exitRetention);
    this.velocity.x = dirX * exitSpeed;
    this.velocity.z = dirZ * exitSpeed;
    this.velocity.y = keepAirborne ? -1.2 : 0;
    if (exitY !== null) this.position.y = exitY;
    this.groundHeight = p.landY ?? p.topY;
    this.isGrounded = !keepAirborne;
    this.speed = exitSpeed;
    this.driveSprintTimer = 0.36;
    this.driveSprintPitch = p.exitTorsoPitch || 0.88;
    this.locoMode = keepAirborne ? 'air' : 'cruise';
    this.modeTimer = 0;
    this._parkourCooldown = 0.18;
    this.parkour = null;
    this.leanPitchSpring.value = Math.max(this.leanPitchSpring.value, 0.38);
  }

  _stepVault(dt, mag) {
    this.modeTimer += dt;
    const p = this.parkour;
    const rawT = clamp(this.modeTimer / Math.max(0.01, this.modeDuration), 0, 1);

    // Continuous athletic horizontal glide over the barrier
    const horizT = rawT < 0.14
      ? lerp(0.0, 0.12, smootherstep(rawT / 0.14))
      : rawT < 0.82
        ? lerp(0.12, 0.86, (rawT - 0.14) / 0.68)
        : lerp(0.86, 1.0, smootherstep((rawT - 0.82) / 0.18));

    this.position.x = lerp(p.startX, p.landX, horizT);
    this.position.z = lerp(p.startZ, p.landZ, horizT);

    // Low pelvis clearance above hand anchor (spec: +0.35m peak, NOT +0.9m air-hop!)
    // Since hips local Y during vault is ~0.88m, root.y peaks around topY - 0.50m
    const baseY = lerp(p.startY, p.landY, horizT);
    const peakRootY = p.topY - 0.50;
    const targetPeakOff = Math.max(0.08, peakRootY - baseY);
    let yOff = 0;
    if (rawT < 0.16) {
      yOff = lerp(0, targetPeakOff * 0.35, smootherstep(rawT / 0.16));
    } else if (rawT < 0.52) {
      yOff = lerp(targetPeakOff * 0.35, targetPeakOff, Math.sin(((rawT - 0.16) / 0.36) * Math.PI * 0.5));
    } else {
      yOff = lerp(targetPeakOff, 0.0, smootherstep((rawT - 0.52) / 0.48));
    }
    this.position.y = baseY + yOff;

    const dirX = -p.nx;
    const dirZ = -p.nz;
    const carrySpeed = p.exitSpeed * lerp(0.95, 1.0, rawT);
    this.velocity.x = dirX * carrySpeed;
    this.velocity.z = dirZ * carrySpeed;
    this.velocity.y = 0;
    this.speed = carrySpeed;
    this.distanceToGround = Math.max(0, this.position.y - p.landY);

    this._slerpYaw(Math.atan2(dirX, dirZ), 0.08, dt);
    this.leanPitchSpring.step(0.26 * Math.sin(rawT * Math.PI), 0.08, dt);
    this.leanRollSpring.step(p.handSide * 0.14 * Math.sin(rawT * Math.PI), 0.08, dt);

    // Palm locks onto top barrier anchor -> tactile jolt & dust!
    if (!this._vaultPlantFired && rawT >= 0.15) {
      this._vaultPlantFired = true;
      this.parkourImpact = {
        kind: 'plant',
        strength: 0.48,
        x: p.handAnchorX,
        y: p.topY,
        z: p.handAnchorZ,
        nx: p.nx,
        nz: p.nz,
      };
    }

    // Early sprint-cancel exit retains 88% momentum right into an airborne stride or sprint!
    if (rawT >= p.earlyCancelT && mag > 0.2) {
      const airDrop = this.position.y - p.landY > 0.08;
      this._exitToDriveSprint(p, dirX, dirZ, airDrop, airDrop ? this.position.y : p.landY);
      this._updateWeights();
      return;
    }

    if (rawT >= 1.0) {
      this._exitToDriveSprint(p, dirX, dirZ, false, p.landY);
      this.justLanded = true;
      this.landImpactSpeed = 4.6 + Math.min(2.0, Math.max(0, p.exitSpeed - 4.2) * 0.55);
      this.landVerticalSpeed = 4.2;
      this.landHorizontalSpeed = p.exitSpeed;
      this.lastLandStrength = clamp((this.landImpactSpeed - 1.8) / 9.0, 0.22, 0.85);
    }
    this._updateWeights();
  }

  /**
   * 3-Window Non-Penetrating L-Curve Trajectory (P0-3) shared by all ledge tiers:
   * - Window 1 (0.00-0.12): Grab Align — yaw toward wall, lock XZ strictly outside wall plane (hangXZ)
   * - Window 2 (0.12-0.65): Vertical Rise — pure Y climb at hangXZ (settle dip -> surge -> lip decel)
   * - Window 3 (0.65-1.00): Top-Out Arc — advance XZ onto roof ONLY after Y clears lip, pinned to topY!
   */
  _stepLedgeTraversal(dt, mag) {
    this.modeTimer += dt;
    const p = this.parkour;
    const rawT = p.startFromClimb
      ? lerp(0.32, 1.0, clamp(this.modeTimer / Math.max(0.01, this.modeDuration * 0.68), 0, 1))
      : clamp(this.modeTimer / Math.max(0.01, this.modeDuration), 0, 1);

    const dirX = -p.nx;
    const dirZ = -p.nz;

    // Tier-specific vertical hang start offsets relative to ledge lip (topY)
    const hangOffset =
      p.tier === 'lowMantle' ? 0.92 :
      p.tier === 'forearmSlam' ? 1.18 :
      p.tier === 'midCatch' ? 1.38 :
      1.66; // overheadHang
    const hangY = Math.max(0.05, p.topY - hangOffset);
    const settleFrac = clamp(p.settleBeat / Math.max(0.4, this.modeDuration), 0.04, 0.20);
    const win1End = 0.12;
    const win2End = 0.65;

    // Exact catch beat feedback
    if (!this._mantleCatchFired && rawT >= 0.10) {
      this._mantleCatchFired = true;
      this.parkourImpact = {
        kind: 'catch',
        strength: p.tier === 'forearmSlam' ? 0.88 : p.tier === 'overheadHang' ? 0.72 : 0.58,
        x: p.ledgeX,
        y: p.topY,
        z: p.ledgeZ,
        nx: p.nx,
        nz: p.nz,
      };
    }
    if (!this._mantleFootFired && rawT >= 0.68) {
      this._mantleFootFired = true;
      this.parkourImpact = {
        kind: 'footPlant',
        strength: p.tier === 'lowMantle' ? 0.34 : 0.44,
        x: p.ledgeX - p.nx * 0.16,
        y: p.topY,
        z: p.ledgeZ - p.nz * 0.16,
        nx: p.nx,
        nz: p.nz,
      };
    }

    if (rawT < win1End) {
      // Window 1: Grab Align strictly outside wall plane!
      const k = smootherstep(rawT / win1End);
      this.position.x = lerp(p.startX, p.hangX, k);
      this.position.z = lerp(p.startZ, p.hangZ, k);
      this.position.y = lerp(p.startY, hangY, k);
    } else if (rawT < win2End) {
      // Window 2: Pure Vertical Rise strictly outside wall plane (ZERO corner clipping!)
      this.position.x = p.hangX;
      this.position.z = p.hangZ;
      const w2 = (rawT - win1End) / (win2End - win1End);
      if (w2 < settleFrac) {
        // Gravity hang-settle dip (slow cushion into elbows/fingertips)
        const sk = w2 / settleFrac;
        this.position.y = hangY - Math.sin(sk * Math.PI) * p.maxSettleDrop;
      } else {
        // Surge on wall-foot push -> smooth decelerate right above top lip clearance
        const rk = (w2 - settleFrac) / Math.max(0.01, 1 - settleFrac);
        const eased = rk < 0.6 ? smootherstep(rk / 0.6) * 0.78 : lerp(0.78, 1.0, Math.sin(((rk - 0.6) / 0.4) * Math.PI * 0.5));
        this.position.y = lerp(hangY, p.topY, eased);
      }
    } else {
      // Window 3: Horizontal Top-Out Arc pinned strictly to exact surface height topY!
      const k = smootherstep((rawT - win2End) / (1 - win2End));
      this.position.x = lerp(p.hangX, p.landX, k);
      this.position.z = lerp(p.hangZ, p.landZ, k);
      this.position.y = p.topY;
    }

    this.groundHeight = rawT >= win2End ? p.topY : this.groundHeight;
    this.distanceToGround = rawT >= win2End ? 0 : Math.max(0, this.position.y - this.groundHeight);
    const activeCarry = rawT >= win2End ? Math.max(1.2, p.entrySpeed * p.exitRetention * 0.55) : 0;
    this.velocity.x = dirX * activeCarry;
    this.velocity.z = dirZ * activeCarry;
    this.velocity.y = 0;
    this.speed = activeCarry;

    this._slerpYaw(Math.atan2(dirX, dirZ), 0.08, dt);
    this.leanPitchSpring.step(rawT >= win2End ? 0.30 : 0.0, 0.10, dt);
    this.leanRollSpring.step(0, 0.10, dt);

    // Early Sprint-Cancel Window (P1-1): exits crouched directly into sprint!
    if (rawT >= p.earlyCancelT && mag > 0.2) {
      this._exitToDriveSprint(p, dirX, dirZ, false, p.topY);
      this._updateWeights();
      return;
    }

    if (rawT >= 1.0) {
      this.position.y = p.topY;
      this.groundHeight = p.topY;
      this.isGrounded = true;
      this._parkourCooldown = 0.20;
      if (mag > 0.15) {
        this._exitToDriveSprint(p, dirX, dirZ, false, p.topY);
      } else {
        // Gentle settle without dead-instant soldier snap
        this.velocity.x = dirX * 0.35;
        this.velocity.z = dirZ * 0.35;
        this.locoMode = 'idle';
        this.modeTimer = 0;
        this.parkour = null;
        this.justLanded = true;
        this.landImpactSpeed = 2.6;
        this.lastLandStrength = 0.24;
      }
    }
    this._updateWeights();
  }

  _stepClimb(dt, rawMove, jumpPressed, level) {
    const c = LOCOMOTION_CONFIG;
    const p = this.parkour;
    const b = p.box;

    const intoWallYaw = Math.atan2(-p.nx, -p.nz);
    this._slerpYaw(intoWallYaw, 0.08, dt);
    this.leanPitchSpring.step(-0.04, 0.1, dt);
    this.leanRollSpring.step(0, 0.1, dt);

    if (jumpPressed) {
      this.velocity.x = p.nx * c.wallJumpBackSpeed;
      this.velocity.z = p.nz * c.wallJumpBackSpeed;
      this.velocity.y = c.wallJumpUpSpeed;
      this.isGrounded = false;
      this.locoMode = 'air';
      this.modeTimer = 0;
      this._parkourCooldown = 0.36;
      this.parkour = null;
      this.justJumped = true;
      this._updateWeights();
      return;
    }

    const targetVy = rawMove.z > 0.1 ? c.climbUpSpeed : rawMove.z < -0.1 ? -c.climbDownSpeed : 0;
    const wallRightX = p.nz;
    const wallRightZ = -p.nx;
    const targetSide = rawMove.x * c.climbShimmySpeed;

    this.climbVelY = expDamp(this.climbVelY, targetVy, 16, dt);
    this.climbVelSide = expDamp(this.climbVelSide, targetSide, 16, dt);

    this.position.y += this.climbVelY * dt;
    this.position.x = p.hangX + (this.position.x - p.hangX) + wallRightX * this.climbVelSide * dt;
    this.position.z = p.hangZ + (this.position.z - p.hangZ) + wallRightZ * this.climbVelSide * dt;

    if (p.nz !== 0) {
      this.position.x = clamp(this.position.x, b.minX + 0.42, b.maxX - 0.42);
    } else {
      this.position.z = clamp(this.position.z, b.minZ + 0.42, b.maxZ - 0.42);
    }

    const climbSpeed = Math.hypot(this.climbVelY, this.climbVelSide);
    this.climbPhase = (this.climbPhase + climbSpeed * dt * 0.92) % 1;
    this.speed = climbSpeed;
    this.velocity.x = wallRightX * this.climbVelSide;
    this.velocity.z = wallRightZ * this.climbVelSide;
    this.velocity.y = this.climbVelY;
    this.distanceToGround = 0.05;

    // Seamless auto-handoff into Overhead Dead-Hang top-out arc once near lip!
    if (this.position.y >= p.topY - 1.54 && rawMove.z >= 0) {
      this._beginLedgeTraversal({
        ...p,
        startFromClimb: true,
        hangX: p.wallX + p.nx * c.wallStandOff,
        hangZ: p.wallZ + p.nz * c.wallStandOff,
        ledgeX: p.wallX - p.nx * 0.14,
        ledgeZ: p.wallZ - p.nz * 0.14,
        landX: p.wallX - p.nx * 0.48,
        landZ: p.wallZ - p.nz * 0.48,
        landY: p.topY,
      }, 'overheadHang');
      return;
    }

    const floorY = level ? level.getGroundHeightAt(this.position.x, this.position.z, 0.25, 0.3, 0) : 0;
    if (this.position.y <= floorY + 0.05 && rawMove.z < -0.1) {
      this.position.y = floorY;
      this.groundHeight = floorY;
      this.isGrounded = true;
      this.locoMode = 'idle';
      this.modeTimer = 0;
      this._parkourCooldown = 0.2;
      this.parkour = null;
    }

    this._updateWeights();
  }

  _getAutoInput(dt) {
    this.autoTime += dt;
    const t = this.autoTime;
    if (this.autoPattern === 'walkLoop') {
      const ang = t * 0.55;
      return { dirX: Math.cos(ang), dirZ: -Math.sin(ang), mag: 1, targetSpeed: LOCOMOTION_CONFIG.walkSpeed * this.speedMultiplier };
    }
    if (this.autoPattern === 'runLoop') {
      const ang = t * 0.92;
      return { dirX: Math.cos(ang), dirZ: -Math.sin(ang), mag: 1, targetSpeed: LOCOMOTION_CONFIG.runSpeed * this.speedMultiplier };
    }
    if (this.autoPattern === 'sprintLoop') {
      const ang = t * 1.05;
      return { dirX: Math.cos(ang), dirZ: -Math.sin(ang), mag: 1, targetSpeed: LOCOMOTION_CONFIG.sprintSpeed * this.speedMultiplier };
    }
    return null;
  }

  step(dt, rawMove, camForward, camRight, isSprintHeld, isWalkHeld, jumpPressed, isJumpHeld, level) {
    const c = LOCOMOTION_CONFIG;
    this.justJumped = false;
    this.justLanded = false;
    this.landImpactSpeed = 0;
    this.landVerticalSpeed = 0;
    this.landHorizontalSpeed = 0;
    this.justStarted = false;
    this.justStopped = false;
    this.justPivoted = false;
    this.justVaulted = false;
    this.justMantled = false;
    this.justGrabbedWall = false;
    this.heavyStumbleEvent = null;
    this.parkourImpact = null;
    this.landingEdgeHit = null;
    this.didCatchLedge = false;
    this.bumpEvent = null;
    this.anticipatoryLedge = null;
    this.autoStepActive = false;

    this._pivotCooldown = Math.max(0, this._pivotCooldown - dt);
    this._bumpCooldown = Math.max(0, this._bumpCooldown - dt);
    this._startupBoostTimer = Math.max(0, this._startupBoostTimer - dt);
    this._parkourCooldown = Math.max(0, this._parkourCooldown - dt);
    this.landingRecoveryTimer = Math.max(0, this.landingRecoveryTimer - dt);
    this.driveSprintTimer = Math.max(0, this.driveSprintTimer - dt);
    this.stumbleTimer = Math.max(0, this.stumbleTimer - dt);

    const magRaw = rawMove.magnitude;

    // Handle active parkour modes first (with early sprint-cancel support!)
    if (this.locoMode === 'vault') {
      this._stepVault(dt, magRaw);
      return;
    }
    if (isLedgeTraversalMode(this.locoMode)) {
      this._stepLedgeTraversal(dt, magRaw);
      return;
    }
    if (this.locoMode === 'climb') {
      this._stepClimb(dt, rawMove, jumpPressed, level);
      return;
    }

    if (jumpPressed) this.jumpBufferTimer = c.jumpBufferTime;
    else this.jumpBufferTimer = Math.max(0, this.jumpBufferTimer - dt);

    if (this.isGrounded) this.coyoteTimer = c.coyoteTime;
    else this.coyoteTimer = Math.max(0, this.coyoteTimer - dt);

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
      if (this.autoPattern !== 'manual' && rawMove.magnitude >= 0.05) this.autoPattern = 'manual';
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

    const curYaw = this.yawSpring.value;
    const probeX = mag > 0.15 ? worldDirX : Math.sin(curYaw);
    const probeZ = mag > 0.15 ? worldDirZ : Math.cos(curYaw);
    const horizSpeedNow = Math.hypot(this.velocity.x, this.velocity.z);

    // ------------------------------------------------------------------
    // 4-Probe 6-Tier Traversal Classifier & Anticipatory Ledge Reach
    // ------------------------------------------------------------------
    if (level && this._parkourCooldown <= 0) {
      const wantsParkour = this.jumpBufferTimer > 0;
      const airAutoGrab = !this.isGrounded && mag > 0.20 && this.velocity.y < 3.6;

      // Anticipatory ledge reach probe while airborne approaching a surface
      if (!this.isGrounded) {
        const reach = level.findParkourTarget(this.position, probeX, probeZ, 1.55, {
          isAirborne: true,
          horizSpeed: horizSpeedNow,
          capsuleRadius: c.collisionRadius,
        });
        if (reach && reach.type !== 'autoStep' && reach.relHeight >= 0.90 && reach.relHeight <= 2.75) {
          this.anticipatoryLedge = reach;
        }
      }

      if (wantsParkour || airAutoGrab) {
        const target = level.findParkourTarget(this.position, probeX, probeZ, wantsParkour ? 1.25 : 0.85, {
          isAirborne: !this.isGrounded,
          horizSpeed: horizSpeedNow,
          capsuleRadius: c.collisionRadius,
        });
        if (target) {
          if (target.type === 'autoStep' && this.isGrounded && !wantsParkour) {
            this.autoStepActive = true;
          } else if (target.type === 'vault' && wantsParkour) {
            this._beginVault(target);
            return;
          } else if (target.type === 'lowMantle' && wantsParkour) {
            this._beginLedgeTraversal(target, 'lowMantle');
            return;
          } else if (target.type === 'forearmSlam' && (wantsParkour || airAutoGrab)) {
            this._beginLedgeTraversal(target, 'forearmSlam');
            return;
          } else if (target.type === 'midCatch' && (wantsParkour || airAutoGrab) && this.velocity.y < 2.8) {
            this._beginLedgeTraversal(target, 'midCatch');
            return;
          } else if (target.type === 'overheadHang' && (wantsParkour || airAutoGrab) && this.velocity.y < 2.8) {
            this._beginLedgeTraversal(target, 'overheadHang');
            return;
          } else if (target.type === 'climb' && (wantsParkour || (airAutoGrab && target.box.climbable))) {
            this._beginClimb(target);
            return;
          }
        }
      } else if (this.isGrounded && horizSpeedNow >= 2.2) {
        // Tier 1: Auto-Step without requiring Jump! (No state lock, 100% speed retained)
        const autoTarget = level.findParkourTarget(this.position, probeX, probeZ, 0.72, {
          isAirborne: false,
          horizSpeed: horizSpeedNow,
          capsuleRadius: c.collisionRadius,
        });
        if (autoTarget && autoTarget.type === 'autoStep') {
          this.autoStepActive = true;
        }
      }
    }

    // ------------------------------------------------------------------
    // Ground Transition State Machine (Start, Stop, 105°+ Pivot Brake)
    // ------------------------------------------------------------------
    const desiredYaw = mag > 0.12 ? Math.atan2(worldDirX, worldDirZ) : curYaw;
    const rawHeadingDiff = mag > 0.12 ? deltaAngle(curYaw, desiredYaw) : 0;
    const absHeadingDiff = Math.abs(rawHeadingDiff);

    if (!this.isGrounded) {
      this.locoMode = 'air';
      this.modeTimer += dt;
    } else if (this.jumpGatherTimer > 0) {
      // Standing jump ~0.08s knee-dip anticipation gather (P2-3)
      this.locoMode = 'jumpGather';
      this.jumpGatherTimer -= dt;
      if (this.jumpGatherTimer <= 0) {
        this._fireJumpLaunch(c);
      }
    } else {
      if ((this.locoMode === 'idle' || this.locoMode === 'stop') && mag > 0.2 && this.speed < 2.2) {
        this.locoMode = 'start';
        this.modeTimer = 0;
        this.modeDuration = c.startDuration;
        this.modeIntensity = clamp(targetSpeed / c.sprintSpeed, 0.35, 1.0);
        this._startupBoostTimer = 0.17;
        this.justStarted = true;
      } else if (
        this.locoMode !== 'pivot' &&
        this._pivotCooldown <= 0 &&
        mag > 0.25 &&
        this.speed > c.pivotMinSpeed &&
        absHeadingDiff > c.pivotAngleThreshold
      ) {
        this.locoMode = 'pivot';
        this.modeTimer = 0;
        this.modeDuration = c.pivotDuration;
        this.modeIntensity = clamp((this.speed - 2.0) / 5.5, 0.4, 1.0);
        this.pivotTargetYaw = desiredYaw;
        this.pivotTurnSign = rawHeadingDiff >= 0 ? 1 : -1;
        this._pivotCooldown = c.pivotCooldown;
        this.justPivoted = true;
      } else if (
        (this.locoMode === 'cruise' || this.locoMode === 'start') &&
        mag < 0.08 &&
        this.speed > c.stopTriggerSpeed
      ) {
        this.locoMode = 'stop';
        this.modeTimer = 0;
        this.modeIntensity = clamp((this.speed - 2.0) / 5.5, 0.3, 1.0);
        this.modeDuration = lerp(c.stopDurationMin, c.stopDurationMax, this.modeIntensity);
        this.justStopped = true;
      }

      this.modeTimer += dt;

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

    let alignScale = 1.0;
    if (this.isGrounded && this.locoMode === 'pivot') {
      const pr = clamp(this.modeTimer / Math.max(0.01, this.modeDuration), 0, 1);
      alignScale = pr < 0.55 ? lerp(0.10, 0.24, pr / 0.55) : lerp(0.24, 0.90, (pr - 0.55) / 0.45);
    } else if (this.isGrounded && sMag > 0.15 && this.speed > 1.2) {
      const fwdX = Math.sin(curYaw);
      const fwdZ = Math.cos(curYaw);
      const alignment = this.inputDir.x * fwdX + this.inputDir.z * fwdZ;
      alignScale = 0.52 + 0.48 * smoothstep(-0.88, 0.45, alignment);
    }

    if (this.landingRecoveryTimer > 0) {
      const soak = lerp(1.0, 0.72, clamp(this.landingRecoveryTimer / 0.28, 0, 1) * this.lastLandStrength);
      alignScale *= soak;
    }

    this.desiredVel.x = this.inputDir.x * sMag * targetSpeed * alignScale;
    this.desiredVel.z = this.inputDir.z * sMag * targetSpeed * alignScale;

    const desiredSpeed = Math.hypot(this.desiredVel.x, this.desiredVel.z);
    const isAccelerating = desiredSpeed > this.speed;
    let smoothTime;
    if (!this.isGrounded) smoothTime = c.airAccelSmoothTime;
    else if (this.locoMode === 'pivot') smoothTime = c.pivotDecelSmoothTime;
    else if (this._startupBoostTimer > 0 && isAccelerating) smoothTime = c.startupAccelSmoothTime;
    else if (isAccelerating) smoothTime = desiredSpeed > 5.8 ? c.sprintAccelSmoothTime : c.accelSmoothTime;
    else smoothTime = this.speed > 5.6 ? c.sprintDecelSmoothTime : this.speed > 2.5 ? c.runDecelSmoothTime : c.walkDecelSmoothTime;

    const velRate = 2.0 / smoothTime;
    this.velocity.x = expDamp(this.velocity.x, this.desiredVel.x, velRate, dt);
    this.velocity.z = expDamp(this.velocity.z, this.desiredVel.z, velRate, dt);

    if (desiredSpeed < 0.01 && Math.hypot(this.velocity.x, this.velocity.z) < 0.018) {
      this.velocity.x = 0;
      this.velocity.z = 0;
    }

    const rawAx = (this.velocity.x - this._prevVelX) / dt;
    const rawAz = (this.velocity.z - this._prevVelZ) / dt;
    this._prevVelX = this.velocity.x;
    this._prevVelZ = this.velocity.z;
    this.acceleration.x = expDamp(this.acceleration.x, rawAx, 12, dt);
    this.acceleration.z = expDamp(this.acceleration.z, rawAz, 12, dt);

    // Jump: standing jump uses 0.08s gather crouch; running/sprint launches immediately!
    if (this.jumpBufferTimer > 0 && this.coyoteTimer > 0 && this.jumpGatherTimer <= 0) {
      if (this.speed < 1.8 && this.isGrounded && this.locoMode !== 'pivot') {
        this.jumpGatherTimer = c.standJumpGatherDuration;
        this._gatherJumpHeld = isJumpHeld;
        this.jumpBufferTimer = 0;
      } else {
        this._fireJumpLaunch(c);
      }
    }

    // Asymmetric Gravity (P2-3: -15.0 m/s² ascend, -24.0 m/s² descend)
    if (!this.isGrounded) {
      this.airTime += dt;
      let grav = this.velocity.y >= 0 ? c.gravityAscend : c.gravityDescend;
      if (this.velocity.y > 1.2 && !isJumpHeld) {
        grav *= c.lowJumpGravityMultiplier;
      }
      this.velocity.y = Math.max(-c.maxFallSpeed, this.velocity.y - grav * dt);
    }

    this.position.x += this.velocity.x * dt;
    this.position.z += this.velocity.z * dt;
    this.position.y += this.velocity.y * dt;

    // Wall collision + sustained normal velocity projection (no running in place!)
    const activeStepTol = this.autoStepActive
      ? 0.68
      : this.isGrounded
        ? c.stepUpTolerance
        : c.airLedgeForgiveness;
    if (level) {
      const col = level.resolveHorizontalCollisions(this.position, c.collisionRadius, activeStepTol);
      if (col.hit) {
        const intoWallSpeed = -(this.velocity.x * col.nx + this.velocity.z * col.nz);
        if (!this._inWallContact && intoWallSpeed > 2.3 && this._bumpCooldown <= 0) {
          const strength = clamp((intoWallSpeed - 1.8) / 6.0, 0.25, 1.0);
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
          this.velocity.x += col.nx * intoWallSpeed * 1.35;
          this.velocity.z += col.nz * intoWallSpeed * 1.35;
        } else if (intoWallSpeed > 0) {
          this.velocity.x += col.nx * intoWallSpeed;
          this.velocity.z += col.nz * intoWallSpeed;
        }
        this._inWallContact = true;
      } else {
        this._inWallContact = false;
      }

      const prox = level.getWallProximity(this.position, 0.72);
      if (prox) {
        const w = clamp(1 - (prox.dist - c.collisionRadius) / 0.32, 0, 1);
        this.wallProx.weight = expDamp(this.wallProx.weight, w, 14, dt);
        this.wallProx.nx = prox.nx;
        this.wallProx.nz = prox.nz;
      } else {
        this.wallProx.weight = expDamp(this.wallProx.weight, 0, 12, dt);
      }
    }

    const info = level
      ? level.getGroundInfoAt(this.position.x, this.position.z, this.position.y, activeStepTol, 0.18)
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
        const deltaH = Math.abs(this.position.y - info.height);
        if (info.ny > 0.995 && deltaH < 0.08) {
          this.position.y = info.height;
        } else {
          // Smooth auto-step up 0.25-0.65m blocks or ramp tracking without state lock!
          const trackRate = this.autoStepActive ? 18 : deltaH < 0.16 ? 52 : 28;
          this.position.y = expDamp(this.position.y, info.height, trackRate, dt);
          if (Math.abs(this.position.y - info.height) < 0.002) this.position.y = info.height;
        }
        this.velocity.y = 0;
      }
    } else {
      const catchingLedge =
        this.velocity.y <= 0.4 &&
        this.position.y <= info.height + 0.06 &&
        this.position.y >= info.height - activeStepTol;
      if ((this.position.y <= info.height && this.velocity.y <= 0) || (catchingLedge && info.height > 0.05)) {
        const vertImpact = Math.abs(this.velocity.y);
        const horizSpeed = Math.hypot(this.velocity.x, this.velocity.z);
        const caughtEdge = Boolean(catchingLedge && info.height > 0.05);
        this.didCatchLedge = caughtEdge;
        this.landVerticalSpeed = vertImpact;
        this.landHorizontalSpeed = horizSpeed;
        this.landImpactSpeed = vertImpact + (caughtEdge ? 1.1 : 0) + Math.max(0, horizSpeed - 4.0) * 0.18;
        this.lastLandStrength = clamp((vertImpact - 1.5) / 9.5, 0.18, 1.0);

        const st = TRAVERSAL_CONFIG.heavyStumble;
        if (vertImpact >= st.minVy && horizSpeed >= st.minVh) {
          // Heavy drop + moving -> retain 55-70% Vh into 1-2 wingspan stumble recovery strides!
          const sFrac = clamp((vertImpact - st.minVy) / 4.5, 0, 1);
          const retain = lerp(st.retentionMax, st.retentionMin, sFrac);
          this.velocity.x *= retain;
          this.velocity.z *= retain;
          this.stumbleTimer = st.recoveryDuration;
          this.stumbleDuration = st.recoveryDuration;
          this.stumbleStrength = clamp((vertImpact - 3.5) / 6.5, 0.52, 1.0);
          this.heavyStumbleEvent = { strength: this.stumbleStrength, vertImpact, horizSpeed };
          this.landingRecoveryTimer = 0.20;
        } else if (vertImpact >= st.minVy) {
          // Heavy drop + stationary -> deep squat recovering smoothly over 0.45s
          this.landingRecoveryTimer = 0.30;
        } else if (vertImpact > 3.0) {
          // Low drop + moving -> brief stride-through dip, 95%+ speed retained
          this.velocity.x *= 0.96;
          this.velocity.z *= 0.96;
        }

        this.position.y = info.height;
        this.velocity.y = 0;
        this.isGrounded = true;
        this.justLanded = true;
        this.locoMode = mag > 0.08 || horizSpeed > 1.2 ? 'cruise' : 'idle';
        this.modeTimer = 0;
      }
    }

    // Track elevated edge proximity for realistic balance recovery & safe foot placement
    if (this.isGrounded && level && info.height > 0.18) {
      const edge = level.getEdgeDropInfo(this.position.x, this.position.z, info.height, 0.48);
      if (edge.nearEdge) {
        this.edgeInfo.weight = expDamp(this.edgeInfo.weight, clamp(edge.depth / 1.2, 0.35, 1.0), 14, dt);
        this.edgeInfo.nx = edge.nx;
        this.edgeInfo.nz = edge.nz;
        this.edgeInfo.depth = edge.depth;
        if (this.justLanded) {
          this.landingEdgeHit = {
            strength: clamp(this.lastLandStrength * 0.8 + (this.didCatchLedge ? 0.35 : 0.15), 0.3, 1.0),
            nx: edge.nx,
            nz: edge.nz,
            depth: edge.depth,
            caughtLedge: this.didCatchLedge,
          };
        }
      } else {
        this.edgeInfo.weight = expDamp(this.edgeInfo.weight, 0, 10, dt);
      }
    } else {
      this.edgeInfo.weight = expDamp(this.edgeInfo.weight, 0, 12, dt);
    }

    this.distanceToGround = Math.max(0, this.position.y - info.height);
    this.speed = Math.hypot(this.velocity.x, this.velocity.z);

    // Smooth framerate-independent root orientation via THREE.Quaternion.slerp
    let targetYaw = this.yawSpring.value;
    let turnSmooth = 0.16;
    let shouldTurn = false;
    if (this.locoMode === 'pivot') {
      // Wait briefly while braking before snapping into opposite heading (P2-1)
      const pr = clamp(this.modeTimer / Math.max(0.01, this.modeDuration), 0, 1);
      if (pr > 0.38) {
        targetYaw = this.pivotTargetYaw;
        turnSmooth = c.turnSmoothTimePivot;
        shouldTurn = true;
      }
    } else if (sMag > 0.06 || this.speed > 0.25) {
      const steerX = sMag > 0.12 ? this.inputDir.x : this.velocity.x;
      const steerZ = sMag > 0.12 ? this.inputDir.z : this.velocity.z;
      targetYaw = Math.atan2(steerX, steerZ);
      turnSmooth = !this.isGrounded
        ? 0.30
        : this.speed < 0.5
          ? c.turnSmoothTimeIdle
          : this.speed < 2.6
            ? c.turnSmoothTimeWalk
            : this.speed < 5.3
              ? c.turnSmoothTimeRun
              : c.turnSmoothTimeSprint;
      shouldTurn = true;
    }
    if (shouldTurn) {
      this._slerpYaw(targetYaw, turnSmooth, dt);
    }

    const yaw = this.yawSpring.value;
    const rawYawRate = deltaAngle(this._prevYaw, yaw) / dt;
    this._prevYaw = yaw;
    this.yawRate = expDamp(this.yawRate, rawYawRate, 11, dt);

    const lookErr = sMag > 0.10 ? deltaAngle(yaw, Math.atan2(this.inputDir.x, this.inputDir.z)) : 0;
    const leadScale = this.isGrounded ? 1.0 : 0.6;
    this.headLeadYaw = clamp(lookErr * 0.92 * leadScale, -c.maxHeadLeadYaw, c.maxHeadLeadYaw);
    this.chestLeadYaw = clamp(lookErr * 0.52 * leadScale, -c.maxChestLeadYaw, c.maxChestLeadYaw);

    const fwdX = Math.sin(yaw);
    const fwdZ = Math.cos(yaw);
    const leftX = Math.cos(yaw);
    const leftZ = -Math.sin(yaw);

    this.forwardSpeed = this.velocity.x * fwdX + this.velocity.z * fwdZ;
    this.lateralSpeed = this.velocity.x * leftX + this.velocity.z * leftZ;
    this.forwardAccel = this.acceleration.x * fwdX + this.acceleration.z * fwdZ;
    this.lateralAccel = this.acceleration.x * leftX + this.acceleration.z * leftZ;

    // Speed-scaled lean + strictly clamped ±16° banking (P2-1)
    let modePitchBias = 0;
    if (this.locoMode === 'start') modePitchBias = 0.12 * this.modeIntensity;
    else if (this.locoMode === 'stop') modePitchBias = -0.22 * this.modeIntensity;
    else if (this.locoMode === 'pivot') modePitchBias = -0.14 * this.modeIntensity;
    else if (this.driveSprintTimer > 0) {
      modePitchBias = lerp(0, 0.42, clamp(this.driveSprintTimer / 0.36, 0, 1));
    }

    const baseForwardLean =
      smoothstep(0.25, c.walkSpeed, this.speed) * c.forwardLeanWalk +
      smoothstep(c.walkSpeed, c.runSpeed, this.speed) * (c.forwardLeanRun - c.forwardLeanWalk) +
      smoothstep(c.runSpeed, c.sprintSpeed, this.speed) * (c.forwardLeanSprint - c.forwardLeanRun);

    const slopePitchBias = this.isGrounded ? clamp(Math.asin(clamp(this.groundNormal.x * fwdX + this.groundNormal.z * fwdZ, -0.5, 0.5)) * 0.42, -0.16, 0.16) : 0;
    let rawPitch = this.isGrounded
      ? baseForwardLean + this.forwardAccel * c.forwardLeanPerAccel + modePitchBias - slopePitchBias
      : clamp(this.forwardSpeed * 0.032 - this.velocity.y * 0.014, -0.10, 0.28);

    // Prevent head/chest from leaning into solid concrete when standing/pressing face-first into a wall
    if (this.wallProx.weight > 0.05) {
      const intoWall = -(fwdX * this.wallProx.nx + fwdZ * this.wallProx.nz);
      if (intoWall > 0.25 && rawPitch > 0) {
        const block = clamp(this.wallProx.weight * intoWall * 1.4, 0, 1);
        rawPitch *= 1 - block;
      }
    }

    // Strictly clamp banking to ±16 deg (±0.279 rad)
    const rawRoll = this.isGrounded
      ? clamp(-this.yawRate * this.speed * c.bankPerYawVelSpeed, -c.maxBankAngle, c.maxBankAngle)
      : 0;

    this.leanPitchSpring.step(clamp(rawPitch, c.maxBackLean, c.maxForwardLean), 0.13, dt);
    this.leanRollSpring.step(rawRoll, 0.14, dt);

    this._updateWeights();
  }

  _fireJumpLaunch(c) {
    this.velocity.y = c.jumpVelocity;
    this.isGrounded = false;
    this.locoMode = 'air';
    this.modeTimer = 0;
    this.coyoteTimer = 0;
    this.jumpBufferTimer = 0;
    this.jumpGatherTimer = 0;
    this.airTime = 0;
    this.justJumped = true;
  }

  _updateWeights() {
    const c = LOCOMOTION_CONFIG;
    if (this.locoMode === 'vault') {
      this.activeLabel = 'Vault';
      this.idleWeight = 0; this.walkWeight = 0; this.runWeight = 0; this.sprintWeight = 1;
      return;
    }
    if (isLedgeTraversalMode(this.locoMode)) {
      this.activeLabel = this.locoMode === 'lowMantle' ? 'Low Mantle'
        : this.locoMode === 'forearmSlam' ? 'Forearm Catch'
        : this.locoMode === 'midCatch' ? 'Asymmetric Catch' : 'Dead-Hang Climb';
      this.idleWeight = 0; this.walkWeight = 0; this.runWeight = 0; this.sprintWeight = 0;
      return;
    }
    if (this.locoMode === 'climb') {
      this.activeLabel = 'Climb';
      this.idleWeight = 0; this.walkWeight = 0; this.runWeight = 0; this.sprintWeight = 0;
      return;
    }
    if (!this.isGrounded) {
      this.activeLabel = this.velocity.y >= 0 ? 'Jump' : 'Fall';
      this.idleWeight = 0; this.walkWeight = 0; this.runWeight = 0.6; this.sprintWeight = 0.4;
      return;
    }

    const s = this.speed;
    const rawIdle = 1 - smoothstep(0.06, 0.55, s);
    const rawWalk = smoothstep(0.06, 0.55, s) * (1 - smoothstep(c.runBlendStart, c.walkBlendEnd, s));
    const rawRun = smoothstep(c.runBlendStart, c.walkBlendEnd, s) * (1 - smoothstep(c.sprintBlendStart, c.runBlendEnd, s));
    const rawSprint = smoothstep(c.sprintBlendStart, c.runBlendEnd, s);

    const total = rawIdle + rawWalk + rawRun + rawSprint || 1;
    this.idleWeight = rawIdle / total;
    this.walkWeight = rawWalk / total;
    this.runWeight = rawRun / total;
    this.sprintWeight = rawSprint / total;

    if (this.stumbleTimer > 0.1) this.activeLabel = 'Stumble';
    else if (this.locoMode === 'start') this.activeLabel = 'Start';
    else if (this.locoMode === 'stop') this.activeLabel = 'Stop';
    else if (this.locoMode === 'pivot') this.activeLabel = 'Pivot';
    else if (this.idleWeight > 0.65) this.activeLabel = 'Idle';
    else if (this.sprintWeight > 0.45) this.activeLabel = 'Sprint';
    else if (this.runWeight > 0.35) this.activeLabel = 'Run';
    else this.activeLabel = 'Walk';
  }
}
