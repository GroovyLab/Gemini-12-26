import * as THREE from 'three';
import {
  SpringAngle,
  SpringScalar,
  clamp,
  computeSkewWarpedRootDelta,
  deltaAngle,
  expDamp,
  lerp,
  smootherstep,
  smoothstep,
  stepSmoothMovement,
} from '../core/springs.js';
import { LOCOMOTION_CONFIG, TRAVERSAL_CONFIG } from './rigConfig.js';

const _yAxis = new THREE.Vector3(0, 1, 0);
const _targetQuat = new THREE.Quaternion();
const _eulerCheck = new THREE.Euler(0, 0, 0, 'YXZ');
const _warpDelta = { x: 0, y: 0, z: 0 };

// Holden 2026 Smooth Movement Model tuning (SI meters, Y-up, PDF pp. 4–8)
const SMOOTH_MOVE_GROUND = {
  acceleration: 18.0,
  deceleration: 26.0,
  directionalAcceleration: 0.22,
  turnStrength: 2.6,
  accelHalflife: 0.10,
  decelHalflife: 0.055,
  accelCompensation: 1.0,
  decelCompensation: 0.0,
  rotationHalflife: 0.075, // per cascaded stage (~0.15s S-curve settle)
};

const SMOOTH_MOVE_PIVOT = {
  ...SMOOTH_MOVE_GROUND,
  deceleration: 32.0,
  decelHalflife: 0.05,
  turnStrength: 1.4,
  rotationHalflife: 0.07,
};

const SMOOTH_MOVE_AIR = {
  acceleration: 6.5,
  deceleration: 2.5,
  directionalAcceleration: 0.35,
  turnStrength: 0.9,
  accelHalflife: 0.16,
  decelHalflife: 0.22,
  accelCompensation: 0.5,
  decelCompensation: 0.0,
  rotationHalflife: 0.14,
};

function _sampleLedgeCurveWin2(u, out) {
  // Monotonic vertical lift curve: surge -> lip decel (settle beat runs before u = 0)
  const k = clamp(u, 0, 1);
  const eased = k < 0.6
    ? smootherstep(k / 0.6) * 0.78
    : lerp(0.78, 1.0, Math.sin(((k - 0.6) / 0.4) * Math.PI * 0.5));
  out.x = 0;
  out.y = eased;
  out.z = 0;
  return out;
}

function _sampleLedgeCurveWin3(u, out) {
  // Normalized horizontal top-out arc pinned on roof plane
  const k = smootherstep(u);
  out.x = k;
  out.y = 0;
  out.z = k;
  return out;
}

export function isLedgeTraversalMode(mode) {
  return (
    mode === 'lowMantle' ||
    mode === 'forearmSlam' ||
    mode === 'midCatch' ||
    mode === 'overheadHang'
  );
}

export function isAnyParkourMode(mode) {
  return mode === 'vault' || mode === 'climb' || mode === 'ragdoll' || mode === 'wallRun' || isLedgeTraversalMode(mode);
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
    this.prevPosition = { x: 0, y: 0, z: 0 };
    this.velocity = { x: 0, y: 0, z: 0 };
    this.acceleration = { x: 0, z: 0 };
    this.inputDir = { x: 0, z: 1 };
    this.desiredVel = { x: 0, z: 0 };
    this.inputMag = 0;

    // 2026 Smooth Movement Model planar state (actual + intermediate + double-spring yaw)
    this.planarState = {
      vx: 0, vz: 0, ax: 0, az: 0,
      vxImm: 0, vzImm: 0,
      yaw: 0, angVel: 0,
      yawImm: 0, angVelImm: 0,
    };
    this.prevYaw = 0;
    this.wallRun = null;
    this.wallRunPhase = 0;
    this._wallRunCooldown = 0;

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
    this.ragdoll = null;
    this.ragdollEvent = null;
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
    this.ragdoll = null;
    this.ragdollEvent = null;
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
    this.prevPosition.x = 0;
    this.prevPosition.y = 0;
    this.prevPosition.z = 0;
    this.prevYaw = 0;
    this.wallRun = null;
    this.wallRunPhase = 0;
    this._wallRunCooldown = 0;
    this.planarState.vx = 0;
    this.planarState.vz = 0;
    this.planarState.ax = 0;
    this.planarState.az = 0;
    this.planarState.vxImm = 0;
    this.planarState.vzImm = 0;
    this.planarState.yaw = 0;
    this.planarState.angVel = 0;
    this.planarState.yawImm = 0;
    this.planarState.angVelImm = 0;
    this._updateWeights();
  }

  _syncPlanarVel() {
    this.planarState.vx = this.velocity.x;
    this.planarState.vz = this.velocity.z;
    this.planarState.vxImm = this.velocity.x;
    this.planarState.vzImm = this.velocity.z;
    this.planarState.ax = 0;
    this.planarState.az = 0;
  }

  _syncPlanarYaw(y) {
    this.planarState.yaw = y;
    this.planarState.yawImm = y;
    this.planarState.angVel = 0;
    this.planarState.angVelImm = 0;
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
    this._syncPlanarYaw(_eulerCheck.y);
  }

  _beginVault(target, style = 'speed') {
    const cfg = TRAVERSAL_CONFIG.vault;
    const isKong = style === 'kong';
    const handSide = this._nextVaultHand;
    this._nextVaultHand = -this._nextVaultHand;
    const entrySpeed = Math.max(isKong ? 4.8 : 4.2, this.speed);
    const dirX = -target.nx;
    const dirZ = -target.nz;
    let landX = isKong ? target.wallX + dirX * 0.96 : target.landX;
    let landZ = isKong ? target.wallZ + dirZ * 0.96 : target.landZ;
    if (isKong && target.box) {
      const b = target.box;
      const padX = (b.maxX - b.minX) > 0.90 ? 0.42 : (b.maxX - b.minX) * 0.35;
      const padZ = (b.maxZ - b.minZ) > 0.90 ? 0.42 : (b.maxZ - b.minZ) * 0.35;
      landX = clamp(landX, b.minX + padX, b.maxX - padX);
      landZ = clamp(landZ, b.minZ + padZ, b.maxZ - padZ);
    }
    const landY = isKong ? target.topY : target.landY;
    const retention = isKong ? 0.84 : 0.92;
    this.parkour = {
      ...target,
      tier: 'vault',
      vaultStyle: style,
      startX: this.position.x,
      startY: this.position.y,
      startZ: this.position.z,
      landX,
      landZ,
      landY,
      handSide,
      entrySpeed,
      exitSpeed: Math.max(4.4, entrySpeed * retention),
      exitRetention: retention,
      earlyCancelT: isKong ? 0.82 : 0.80,
      exitTorsoPitch: isKong ? 0.42 : 0.30,
    };
    this.locoMode = 'vault';
    this.modeTimer = 0;
    this.modeDuration = isKong ? 0.56 : cfg.duration;
    this.isGrounded = false;
    this.velocity.y = 0;
    this.jumpBufferTimer = 0;
    this.coyoteTimer = 0;
    this.jumpGatherTimer = 0;
    this.justVaulted = true;
    this._vaultPlantFired = false;
    this._vaultPushFired = false;
    this.climbOrbitSide = handSide;
    this._slerpYaw(Math.atan2(dirX, dirZ), 0.04, 0.016);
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
      exitTorsoPitch: 0.36,
      settleVel: Math.min(0, entryVy),
    };
    this._nextVaultHand = -this._nextVaultHand;
    this.locoMode = tier;
    this.modeTimer = 0;
    this.modeDuration = cfg.duration;
    this.isGrounded = false;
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
    const exitSpeed = Math.max(LOCOMOTION_CONFIG.runSpeed * 0.78, p.entrySpeed * p.exitRetention);
    this.velocity.x = dirX * exitSpeed;
    this.velocity.z = dirZ * exitSpeed;
    this.velocity.y = keepAirborne ? -1.4 : 0;
    if (exitY !== null) this.position.y = exitY;
    this.groundHeight = p.landY ?? p.topY;
    this.isGrounded = !keepAirborne;
    this.speed = exitSpeed;
    this.driveSprintTimer = 0.28;
    this.driveSprintPitch = p.exitTorsoPitch || 0.36;
    this.locoMode = keepAirborne ? 'air' : 'cruise';
    this.modeTimer = 0;
    this._parkourCooldown = 0.18;
    this.parkour = null;
    this.leanPitchSpring.value = Math.max(this.leanPitchSpring.value, 0.28);
    this._syncPlanarVel();
  }

  _stepVault(dt, mag) {
    this.modeTimer += dt;
    const p = this.parkour;
    const isKong = p.vaultStyle === 'kong';
    const rawT = clamp(this.modeTimer / Math.max(0.01, this.modeDuration), 0, 1);

    // 4-beat horizontal progression: takeoff burst -> loaded palm glide -> pop acceleration -> touchdown
    const horizT = rawT < 0.15
      ? lerp(0.0, 0.16, smootherstep(rawT / 0.15))
      : rawT < 0.50
        ? lerp(0.16, 0.54, (rawT - 0.15) / 0.35)
        : rawT < 0.80
          ? lerp(0.54, 0.88, (rawT - 0.50) / 0.30)
          : lerp(0.88, 1.0, smootherstep((rawT - 0.80) / 0.20));

    this.position.x = lerp(p.startX, p.landX, horizT);
    this.position.z = lerp(p.startZ, p.landZ, horizT);

    // Exact weight-bearing vault height: shoulder passes within 0.545m arm reach -> ~0.00m palm lock!
    const baseY = lerp(p.startY, p.landY, horizT);
    const peakRootY = isKong ? p.topY - 0.50 : p.topY - 0.52;
    const targetPeakOff = Math.max(0.14, peakRootY - baseY);
    let yOff = 0;
    if (rawT < 0.18) {
      yOff = lerp(0, targetPeakOff * 0.52, Math.sin((rawT / 0.18) * Math.PI * 0.5));
    } else if (rawT < 0.48) {
      yOff = lerp(targetPeakOff * 0.52, targetPeakOff, Math.sin(((rawT - 0.18) / 0.30) * Math.PI * 0.5));
    } else {
      // Gravity-like downward curve (accelerates gently into ball-of-foot sprint stride!)
      const d = (rawT - 0.48) / 0.52;
      yOff = targetPeakOff * (1 - d * d);
    }
    this.position.y = baseY + Math.max(0, yOff);

    const dirX = -p.nx;
    const dirZ = -p.nz;
    const speedPulse = rawT < 0.18 ? 1.04 : rawT < 0.46 ? 0.90 : 1.03;
    const carrySpeed = p.exitSpeed * speedPulse;
    this.velocity.x = dirX * carrySpeed;
    this.velocity.z = dirZ * carrySpeed;
    this.velocity.y = 0;
    this.speed = carrySpeed;
    this.distanceToGround = Math.max(0, this.position.y - (rawT < 0.52 ? p.topY : p.landY));

    this._slerpYaw(Math.atan2(dirX, dirZ), 0.08, dt);
    this.leanPitchSpring.step((isKong ? 0.38 : 0.24) * Math.sin(rawT * Math.PI), 0.08, dt);
    this.leanRollSpring.step(isKong ? 0 : p.handSide * 0.16 * Math.sin(rawT * Math.PI), 0.08, dt);

    // Beat 2: hand(s) plant squarely onto top anchor
    if (!this._vaultPlantFired && rawT >= 0.15) {
      this._vaultPlantFired = true;
      this.parkourImpact = {
        kind: 'plant',
        strength: isKong ? 0.62 : 0.46,
        x: isKong ? p.ledgeX : p.handAnchorX,
        y: p.topY,
        z: isKong ? p.ledgeZ : p.handAnchorZ,
        nx: p.nx,
        nz: p.nz,
      };
    }
    // Beat 3: explosive palm push-off pop dust
    if (!this._vaultPushFired && rawT >= 0.48) {
      this._vaultPushFired = true;
      this.parkourImpact = {
        kind: 'footPlant',
        strength: isKong ? 0.42 : 0.30,
        x: isKong ? p.ledgeX : p.handAnchorX,
        y: p.topY,
        z: isKong ? p.ledgeZ : p.handAnchorZ,
        nx: p.nx,
        nz: p.nz,
      };
    }

    // Seamless sprint-cancel retaining 84-92% speed directly into LocomotionGait!
    if (rawT >= p.earlyCancelT && mag > 0.2) {
      const airDrop = this.position.y - p.landY > 0.08;
      this._exitToDriveSprint(p, dirX, dirZ, airDrop, airDrop ? this.position.y : p.landY);
      this._updateWeights();
      return;
    }

    if (rawT >= 1.0) {
      this._exitToDriveSprint(p, dirX, dirZ, false, p.landY);
      // Light running touchdown (NO stiff heavy squat after a smooth vault!)
      this.justLanded = true;
      this.landImpactSpeed = isKong ? 3.4 : 2.8;
      this.landVerticalSpeed = 3.0;
      this.landHorizontalSpeed = p.exitSpeed;
      this.lastLandStrength = isKong ? 0.28 : 0.20;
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

    const prevRawT = p.startFromClimb
      ? lerp(0.32, 1.0, clamp((this.modeTimer - dt) / Math.max(0.01, this.modeDuration * 0.68), 0, 1))
      : clamp((this.modeTimer - dt) / Math.max(0.01, this.modeDuration), 0, 1);

    if (rawT < win1End) {
      // Window 1: Grab Align strictly outside wall plane!
      const k = smootherstep(rawT / win1End);
      this.position.x = lerp(p.startX, p.hangX, k);
      this.position.z = lerp(p.startZ, p.hangZ, k);
      this.position.y = lerp(p.startY, hangY, k);
    } else if (rawT < win2End) {
      // Window 2: Pure Vertical Rise driven by Proportional Skew Warping (ZERO corner clipping!)
      this.position.x = p.hangX;
      this.position.z = p.hangZ;
      const uPrev = clamp((prevRawT - win1End) / (win2End - win1End), 0, 0.999);
      const uCurr = clamp((rawT - win1End) / (win2End - win1End), 0, 1);
      if (uCurr < settleFrac) {
        const sk = uCurr / settleFrac;
        this.position.y = hangY - Math.sin(sk * Math.PI) * p.maxSettleDrop;
      } else {
        const denom = Math.max(1e-4, 1.0 - settleFrac);
        const uPrevNorm = clamp((Math.max(settleFrac, uPrev) - settleFrac) / denom, 0, 0.999);
        const uCurrNorm = clamp((uCurr - settleFrac) / denom, 0, 1);
        computeSkewWarpedRootDelta(
          _sampleLedgeCurveWin2,
          uPrevNorm,
          uCurrNorm,
          1.0,
          this.position.x,
          this.position.y,
          this.position.z,
          p.hangX,
          p.topY,
          p.hangZ,
          _warpDelta
        );
        this.position.y = Math.min(p.topY, this.position.y + _warpDelta.y);
      }
    } else {
      // Window 3: Horizontal Top-Out Arc driven by Proportional Skew Warping, pinned to topY!
      const uPrev = clamp((prevRawT - win2End) / (1 - win2End), 0, 0.999);
      const uCurr = clamp((rawT - win2End) / (1 - win2End), 0, 1);
      computeSkewWarpedRootDelta(
        _sampleLedgeCurveWin3,
        uPrev,
        uCurr,
        1.0,
        this.position.x,
        p.topY,
        this.position.z,
        p.landX,
        p.topY,
        p.landZ,
        _warpDelta
      );
      this.position.x += _warpDelta.x;
      this.position.z += _warpDelta.z;
      this.position.y = p.topY;
    }

    this.groundHeight = rawT >= win2End ? p.topY : this.groundHeight;
    this.distanceToGround = rawT >= win2End ? 0 : Math.max(0, this.position.y - this.groundHeight);
    const activeCarry = rawT >= win2End ? Math.max(1.2, p.entrySpeed * p.exitRetention * 0.55) : 0;
    this.velocity.x = dirX * activeCarry;
    this.velocity.z = dirZ * activeCarry;
    this.velocity.y = 0;
    this.speed = activeCarry;
    this._syncPlanarVel();

    this._slerpYaw(Math.atan2(dirX, dirZ), 0.08, dt);
    this.leanPitchSpring.step(rawT >= win2End ? 0.30 : 0.0, 0.10, dt);
    this.leanRollSpring.step(0, 0.10, dt);

    // Early Sprint-Cancel Window (P1-1): exits crouched directly into sprint once solidly on roof!
    const horizFromEdge = (this.position.x - p.ledgeX) * dirX + (this.position.z - p.ledgeZ) * dirZ;
    if (rawT >= p.earlyCancelT && mag > 0.2 && horizFromEdge >= 0.08) {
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
        this._syncPlanarVel();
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

  _beginRagdoll(target, kind, strength, impactVelX, impactVelY, impactVelZ) {
    const c = LOCOMOTION_CONFIG;
    const yaw = this.yawSpring.value;
    const nlX = Math.cos(yaw);
    const nlZ = -Math.sin(yaw);
    const nfX = Math.sin(yaw);
    const nfZ = Math.cos(yaw);

    const wallNx = target ? target.nx : 0;
    const wallNz = target ? target.nz : 1;
    const wallX = target ? target.wallX : this.position.x;
    const wallZ = target ? target.wallZ : this.position.z;
    const hangX = target ? target.hangX : wallX + wallNx * c.wallStandOff;
    const hangZ = target ? target.hangZ : wallZ + wallNz * c.wallStandOff;

    const isEdge = kind === 'edge';
    // Keep character outside the wall plane on impact (P0-3!)
    if (target && !isEdge) {
      this.position.x = hangX;
      this.position.z = hangZ;
    }

    const localNx = wallNx * nlX + wallNz * nlZ;
    const localNz = wallNx * nfX + wallNz * nfZ;
    const impactSpeed = Math.hypot(impactVelX, impactVelZ);

    const impactDur = isEdge
      ? lerp(0.24, 0.34, clamp(strength, 0, 1))
      : lerp(0.16, 0.24, clamp(strength, 0, 1));
    const settleDur = isEdge ? (target.tier === 'forearmSlam' ? 0.28 : 0.22) : 0.24;

    this.ragdoll = {
      kind, // 'edge' | 'wall' | 'ground'
      phase: 'impact', // 'impact' | 'fall' | 'settle' | 'getup'
      timer: 0,
      phaseTimer: 0,
      impactDur,
      settleDur,
      target,
      tier: target ? target.type : null,
      wallNx,
      wallNz,
      wallX,
      wallZ,
      hangX,
      hangZ,
      ledgeX: target ? target.ledgeX : wallX,
      ledgeZ: target ? target.ledgeZ : wallZ,
      topY: target ? target.topY : this.position.y + 1.5,
      grip: isEdge ? 0.22 : 0,
      reboundVx: isEdge ? 0 : wallNx * lerp(1.4, 2.5, clamp(strength, 0, 1)),
      reboundVz: isEdge ? 0 : wallNz * lerp(1.4, 2.5, clamp(strength, 0, 1)),
      slideVy: isEdge ? Math.max(-1.6, Math.min(0.4, impactVelY * 0.35)) : Math.max(-3.0, Math.min(0.8, impactVelY * 0.55)),
      fallSpeed: Math.abs(impactVelY),
      forwardSpeed: impactSpeed,
      strength: clamp(strength, 0.30, 1.0),
      edgeStartY: this.position.y,
    };

    // Expose target so FollowCamera starts lifting smoothly on edge catch!
    this.parkour = isEdge ? { ...target, startFromRagdoll: true } : null;
    this.climbOrbitSide = this._nextVaultHand;
    this.locoMode = 'ragdoll';
    this.modeTimer = 0;
    this.isGrounded = false;
    this.velocity.x = this.ragdoll.reboundVx;
    this.velocity.z = this.ragdoll.reboundVz;
    this.velocity.y = this.ragdoll.slideVy;
    this.jumpBufferTimer = 0;
    this.coyoteTimer = 0;
    this.jumpGatherTimer = 0;

    this.ragdollEvent = {
      kind,
      strength: this.ragdoll.strength,
      localNx,
      localNz,
      fallSpeed: Math.abs(impactVelY),
      forwardSpeed: impactSpeed,
      x: target ? target.wallX + wallNx * 0.06 : this.position.x,
      y: isEdge ? target.topY : this.position.y + 1.05,
      z: target ? target.wallZ + wallNz * 0.06 : this.position.z,
      nx: wallNx,
      nz: wallNz,
    };
  }

  _stepRagdoll(dt, rawMove, level) {
    const c = LOCOMOTION_CONFIG;
    const r = this.ragdoll;
    if (!r) {
      this.locoMode = this.isGrounded ? 'idle' : 'air';
      return;
    }

    r.timer += dt;
    r.phaseTimer += dt;
    this.modeTimer += dt;
    const mag = rawMove.magnitude;

    // Face loosely into the wall during impact/edge settle
    if (r.target && r.phase !== 'getup') {
      this._slerpYaw(Math.atan2(-r.wallNx, -r.wallNz), 0.14, dt);
    }

    const floorY = level ? level.getGroundHeightAt(this.position.x, this.position.z, Math.max(0.25, this.position.y), 0.35, 0.0) : 0;

    if (r.kind === 'edge') {
      const hangY = Math.max(
        floorY + 0.05,
        r.topY - (r.tier === 'forearmSlam' ? 1.24 : r.tier === 'overheadHang' ? 1.68 : 1.42)
      );

      // Keep root strictly outside wall plane (P0-3!) with elastic gravity hang-tether!
      if (r.phase === 'impact') {
        const k = clamp(r.phaseTimer / r.impactDur, 0, 1);
        this.position.x = lerp(this.position.x, r.hangX, 1 - Math.exp(-16 * dt));
        this.position.z = lerp(this.position.z, r.hangZ, 1 - Math.exp(-16 * dt));
        r.grip = lerp(0.18, 0.72, smootherstep(k));
        // Elastic damped tether pulls up progressively as hands latch onto the coping lip
        const tetherK = lerp(12.0, 52.0, r.grip);
        const tetherC = lerp(2.2, 8.8, r.grip);
        const tetherAcc = (hangY - this.position.y) * tetherK - r.slideVy * tetherC - 13.5 * (1 - r.grip * 0.72);
        r.slideVy = clamp(r.slideVy + tetherAcc * dt, -6.5, 3.0);
        this.position.y = Math.max(hangY - 0.22, this.position.y + r.slideVy * dt);
        if (k >= 1.0) {
          r.phase = 'settle';
          r.phaseTimer = 0;
        }
      } else {
        // Settle phase: hands lock asymmetrically & damped pendulum calms before pull-up!
        const k = clamp(r.phaseTimer / r.settleDur, 0, 1);
        this.position.x = lerp(this.position.x, r.hangX, 1 - Math.exp(-18 * dt));
        this.position.z = lerp(this.position.z, r.hangZ, 1 - Math.exp(-18 * dt));
        const tetherAcc = (hangY - this.position.y) * 58.0 - r.slideVy * 10.5;
        r.slideVy += tetherAcc * dt;
        this.position.y += r.slideVy * dt;
        r.grip = lerp(0.72, 1.0, smootherstep(k));

        if (k >= 1.0) {
          const t = r.target;
          this.ragdoll = null;
          if (t.type === 'climb') {
            this._beginClimb({ ...t, startFromRagdoll: true });
          } else {
            const mappedTier = isLedgeTraversalMode(t.type) ? t.type : 'midCatch';
            this._beginLedgeTraversal({ ...t, startFromRagdoll: true }, mappedTier);
          }
          this._updateWeights();
          return;
        }
      }

      this.velocity.x = 0;
      this.velocity.z = 0;
      this.velocity.y = r.slideVy;
      this.speed = 0;
      this.groundHeight = floorY;
      this.distanceToGround = Math.max(0, this.position.y - floorY);
      this._updateWeights();
      return;
    }

    // Wall slam -> Ragdoll falling/sliding -> catch & climb naturally OR floor collapse + skid + 3-beat get-up!
    if (r.phase === 'impact' || r.phase === 'fall') {
      // Gravity + subtle concrete wall-drag damping when sliding flush near wall
      const nearWall = r.target && Math.hypot(this.position.x - r.hangX, this.position.z - r.hangZ) < 0.55;
      const slideDrag = nearWall ? 4.2 : 0.35;
      r.slideVy = Math.max(-14.0, r.slideVy - (18.5 - slideDrag) * dt);
      r.reboundVx = expDamp(r.reboundVx, 0, 5.2, dt);
      r.reboundVz = expDamp(r.reboundVz, 0, 5.2, dt);

      this.position.x += r.reboundVx * dt;
      this.position.z += r.reboundVz * dt;
      this.position.y += r.slideVy * dt;

      if (level) {
        level.resolveHorizontalCollisions(this.position, c.collisionRadius, 0.25);
      }

      if (r.phase === 'impact' && r.phaseTimer >= r.impactDur) {
        r.phase = 'fall';
        r.phaseTimer = 0;
      }

      // Check if player wants to grab & climb AFTER the initial wall impact completes!
      if (r.phase === 'fall' && r.timer >= r.impactDur + 0.04 && r.target && mag > 0.18 && r.slideVy > -9.0) {
        const relH = r.target.topY - this.position.y;
        const canCatchClimb = r.target.box && r.target.box.climbable && relH > 0.9;
        const canCatchLedge = relH >= 0.95 && relH <= 2.75 && !r.target.isThinBarrier;
        if (canCatchLedge || canCatchClimb) {
          const nextTarget = {
            ...r.target,
            type: canCatchLedge
              ? (relH <= 1.55 ? 'forearmSlam' : relH <= 2.05 ? 'midCatch' : 'overheadHang')
              : 'climb',
            startFromRagdoll: true,
          };
          this.ragdoll = null;
          if (nextTarget.type === 'climb') {
            this._beginClimb(nextTarget);
          } else {
            this._beginLedgeTraversal(nextTarget, nextTarget.type);
          }
          this._updateWeights();
          return;
        }
      }

      // Floor collision -> real concrete sprawl, friction skid, bounce & 3-beat IK push-up recovery!
      if (this.position.y <= floorY && r.slideVy <= 0) {
        const impactVy = Math.abs(r.slideVy);
        this.position.y = floorY;
        this.groundHeight = floorY;
        this.isGrounded = true;
        r.phase = 'getup';
        r.kind = 'ground';
        r.phaseTimer = 0;
        r.settleDur = clamp(0.68 + impactVy * 0.032, 0.70, 0.96);
        r.skidVx = r.reboundVx * 0.75;
        r.skidVz = r.reboundVz * 0.75;
        r.reboundVx = 0;
        r.reboundVz = 0;
        r.slideVy = 0;
        this.ragdollEvent = {
          kind: 'ground',
          strength: clamp(impactVy / 8.5, 0.42, 1.0),
          localNx: 0,
          localNz: 0,
          fallSpeed: impactVy,
          forwardSpeed: Math.hypot(r.skidVx, r.skidVz),
          x: this.position.x,
          y: floorY,
          z: this.position.z,
          nx: r.wallNx,
          nz: r.wallNz,
        };
      }

      this.velocity.x = r.reboundVx;
      this.velocity.z = r.reboundVz;
      this.velocity.y = r.slideVy;
      this.speed = Math.hypot(r.reboundVx, r.reboundVz);
      this.groundHeight = floorY;
      this.distanceToGround = Math.max(0, this.position.y - floorY);
      this._updateWeights();
      return;
    }

    // Ground collapse + friction skid -> 3-beat IK push-up recovery ('getup')
    if (r.skidVx || r.skidVz) {
      r.skidVx = expDamp(r.skidVx || 0, 0, 9.5, dt);
      r.skidVz = expDamp(r.skidVz || 0, 0, 9.5, dt);
      this.position.x += r.skidVx * dt;
      this.position.z += r.skidVz * dt;
      if (level) {
        level.resolveHorizontalCollisions(this.position, c.collisionRadius, 0.25);
      }
    }
    this.position.y = floorY;
    this.velocity.x = r.skidVx || 0;
    this.velocity.z = r.skidVz || 0;
    this.velocity.y = 0;
    this.speed = Math.hypot(this.velocity.x, this.velocity.z);
    this.groundHeight = floorY;
    this.distanceToGround = 0;

    if (r.phaseTimer >= r.settleDur) {
      this.ragdoll = null;
      this.isGrounded = true;
      this._parkourCooldown = 0.22;
      if (mag > 0.2) {
        this.driveSprintTimer = 0.28;
        this.locoMode = 'cruise';
      } else {
        this.locoMode = 'idle';
      }
      this.modeTimer = 0;
    }
    this._updateWeights();
  }

  _beginWallRun(wallNx, wallNz, wallX, wallZ, box) {
    const c = LOCOMOTION_CONFIG;
    // Project horizontal velocity cleanly onto wall tangent
    const dot = this.velocity.x * wallNx + this.velocity.z * wallNz;
    let tx = this.velocity.x - wallNx * dot;
    let tz = this.velocity.z - wallNz * dot;
    const tLen = Math.hypot(tx, tz) || 1;
    tx /= tLen;
    tz /= tLen;
    const runSpd = Math.max(5.2, Math.min(7.2, Math.hypot(this.velocity.x, this.velocity.z) * 1.05));

    // Side of the wall relative to travel direction (+1 = wall on left, -1 = wall on right)
    const crossY = tx * wallNz - tz * wallNx;
    const wallSide = crossY >= 0 ? -1 : 1;

    this.wallRun = {
      nx: wallNx,
      nz: wallNz,
      tx,
      tz,
      wallX,
      wallZ,
      box,
      wallSide,
      speed: runSpd,
      timer: 0,
      maxDuration: 1.25,
    };
    this.position.x = wallX + wallNx * (c.collisionRadius + 0.06);
    this.position.z = wallZ + wallNz * (c.collisionRadius + 0.06);
    this.velocity.x = tx * runSpd;
    this.velocity.z = tz * runSpd;
    this.velocity.y = Math.max(1.85, this.velocity.y * 0.55 + 1.4);
    this.locoMode = 'wallRun';
    this.modeTimer = 0;
    this.isGrounded = false;
    this.wallRunPhase = 0;
    this._syncPlanarVel();
    this.parkourImpact = {
      kind: 'footPlant',
      strength: 0.42,
      x: wallX + wallNx * 0.05,
      y: this.position.y + 0.5,
      z: wallZ + wallNz * 0.05,
      nx: wallNx,
      nz: wallNz,
    };
  }

  _stepWallRun(dt, rawMove, jumpPressed, level) {
    const c = LOCOMOTION_CONFIG;
    const wr = this.wallRun;
    if (!wr) {
      this.locoMode = 'air';
      return;
    }

    wr.timer += dt;
    this.modeTimer += dt;

    // Chained Wall Jump: kick away along wall normal + forward + upward!
    if (jumpPressed) {
      this.velocity.x = wr.tx * (wr.speed * 0.88) + wr.nx * 4.4;
      this.velocity.z = wr.tz * (wr.speed * 0.88) + wr.nz * 4.4;
      this.velocity.y = 6.2;
      this.wallRun = null;
      this.locoMode = 'air';
      this.modeTimer = 0;
      this._wallRunCooldown = 0.24;
      this.justJumped = true;
      this._syncPlanarVel();
      this._updateWeights();
      return;
    }

    // Reduced wall-run gravity (PDF Priority 3)
    const grav = wr.timer < 0.45 ? 2.6 : 11.5;
    this.velocity.y = Math.max(-5.0, this.velocity.y - grav * dt);
    this.velocity.x = wr.tx * wr.speed;
    this.velocity.z = wr.tz * wr.speed;

    this.position.x += this.velocity.x * dt;
    this.position.z += this.velocity.z * dt;
    this.position.y += this.velocity.y * dt;

    // Stay pinned laterally to the wall plane while within box span
    const b = wr.box;
    const stillAlongWall = b
      ? (wr.nz !== 0
          ? this.position.x >= b.minX - 0.1 && this.position.x <= b.maxX + 0.1
          : this.position.z >= b.minZ - 0.1 && this.position.z <= b.maxZ + 0.1)
      : false;

    const floorY = level ? level.getGroundHeightAt(this.position.x, this.position.z, this.position.y, 0.35, 0.05) : 0;
    this.groundHeight = floorY;
    this.distanceToGround = Math.max(0, this.position.y - floorY);
    this.speed = wr.speed;
    this.wallRunPhase = (this.wallRunPhase + dt * 3.1) % 1;

    this._slerpYaw(Math.atan2(wr.tx, wr.tz), 0.08, dt);
    this.leanPitchSpring.step(0.24, 0.08, dt);
    // Lean torso visibly away from wall normal (~18°)
    this.leanRollSpring.step(wr.wallSide * -0.32, 0.09, dt);

    if (
      !stillAlongWall ||
      wr.timer >= wr.maxDuration ||
      rawMove.magnitude < 0.1 ||
      this.position.y <= floorY + 0.12
    ) {
      this.wallRun = null;
      this.locoMode = this.position.y <= floorY + 0.12 ? 'cruise' : 'air';
      this.isGrounded = this.position.y <= floorY + 0.12;
      if (this.isGrounded) {
        this.position.y = floorY;
        this.velocity.y = 0;
      }
      this.modeTimer = 0;
      this._wallRunCooldown = 0.30;
      this._syncPlanarVel();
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
    this.prevPosition.x = this.position.x;
    this.prevPosition.y = this.position.y;
    this.prevPosition.z = this.position.z;
    this.prevYaw = this.yawSpring.value;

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
    this.ragdollEvent = null;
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
    this._wallRunCooldown = Math.max(0, this._wallRunCooldown - dt);
    this.landingRecoveryTimer = Math.max(0, this.landingRecoveryTimer - dt);
    this.driveSprintTimer = Math.max(0, this.driveSprintTimer - dt);
    this.stumbleTimer = Math.max(0, this.stumbleTimer - dt);

    const magRaw = rawMove.magnitude;

    // Handle active parkour modes first (with early sprint-cancel support!)
    if (this.locoMode === 'wallRun') {
      this._stepWallRun(dt, rawMove, jumpPressed, level);
      return;
    }
    if (this.locoMode === 'ragdoll') {
      this._stepRagdoll(dt, rawMove, level);
      return;
    }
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
        const probeDist = wantsParkour
          ? (this.isGrounded && horizSpeedNow >= 4.0 ? 1.75 : 1.25)
          : 0.85;
        const target = level.findParkourTarget(this.position, probeX, probeZ, probeDist, {
          isAirborne: !this.isGrounded,
          horizSpeed: horizSpeedNow,
          capsuleRadius: c.collisionRadius,
        });
        if (target) {
          if (target.type === 'autoStep' && this.isGrounded && !wantsParkour) {
            this.autoStepActive = true;
          } else if (target.type === 'vault' && wantsParkour) {
            this._beginVault(target, 'speed');
            return;
          } else if (target.type === 'lowMantle' && wantsParkour) {
            if (this.isGrounded && horizSpeedNow >= 4.2 && target.relHeight <= 1.15) {
              this._beginVault(target, 'kong');
            } else {
              this._beginLedgeTraversal(target, 'lowMantle');
            }
            return;
          } else if (target.type === 'forearmSlam' && (wantsParkour || airAutoGrab)) {
            if (!this.isGrounded && horizSpeedNow > 2.2) {
              this._beginRagdoll(target, 'edge', clamp(horizSpeedNow / 6.2, 0.55, 1.0), this.velocity.x, this.velocity.y, this.velocity.z);
            } else {
              this._beginLedgeTraversal(target, 'forearmSlam');
            }
            return;
          } else if (target.type === 'midCatch' && (wantsParkour || airAutoGrab) && this.velocity.y < 2.8) {
            if (!this.isGrounded && (this.airTime > 0.08 || horizSpeedNow > 1.8)) {
              this._beginRagdoll(target, 'edge', clamp(Math.hypot(horizSpeedNow, this.velocity.y) / 6.5, 0.45, 1.0), this.velocity.x, this.velocity.y, this.velocity.z);
            } else {
              this._beginLedgeTraversal(target, 'midCatch');
            }
            return;
          } else if (target.type === 'overheadHang' && (wantsParkour || airAutoGrab) && this.velocity.y < 2.8) {
            if (!this.isGrounded && (this.airTime > 0.08 || horizSpeedNow > 1.6)) {
              this._beginRagdoll(target, 'edge', clamp(Math.hypot(horizSpeedNow, this.velocity.y) / 6.8, 0.45, 1.0), this.velocity.x, this.velocity.y, this.velocity.z);
            } else {
              this._beginLedgeTraversal(target, 'overheadHang');
            }
            return;
          } else if (target.type === 'climb' && (wantsParkour || (airAutoGrab && target.box.climbable))) {
            if (!this.isGrounded && horizSpeedNow > 1.8) {
              this._beginRagdoll(target, 'wall', clamp(horizSpeedNow / 6.0, 0.45, 1.0), this.velocity.x, this.velocity.y, this.velocity.z);
            } else {
              this._beginClimb(target);
            }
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

    // Compute desired S-curve facing yaw for double-spring angular damper
    let desYawArg = null;
    if (this.locoMode === 'pivot') {
      const pr = clamp(this.modeTimer / Math.max(0.01, this.modeDuration), 0, 1);
      if (pr > 0.35) desYawArg = this.pivotTargetYaw;
    } else if (sMag > 0.06 || this.speed > 0.25) {
      const steerX = sMag > 0.12 ? this.inputDir.x : this.velocity.x;
      const steerZ = sMag > 0.12 ? this.inputDir.z : this.velocity.z;
      desYawArg = Math.atan2(steerX, steerZ);
    }

    const moveParams = !this.isGrounded
      ? SMOOTH_MOVE_AIR
      : this.locoMode === 'pivot'
        ? SMOOTH_MOVE_PIVOT
        : SMOOTH_MOVE_GROUND;

    stepSmoothMovement(this.planarState, this.desiredVel.x, this.desiredVel.z, desYawArg, dt, moveParams);

    this.velocity.x = this.planarState.vx;
    this.velocity.z = this.planarState.vz;
    this.acceleration.x = this.planarState.ax;
    this.acceleration.z = this.planarState.az;

    // Sync yaw & quaternion directly from double-spring S-curve rotation
    if (desYawArg !== null) {
      this.yawSpring.value = this.planarState.yaw;
      this.quaternion.setFromAxisAngle(_yAxis, this.planarState.yaw);
    }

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
        const curHSpd = Math.hypot(this.velocity.x, this.velocity.z);
        const sinEntry = curHSpd > 1e-4 ? Math.abs(intoWallSpeed / curHSpd) : 1;

        // Glancing shallow-angle airborne brush -> Wall Run (PDF Priority 3)!
        if (!this.isGrounded && this._wallRunCooldown <= 0 && curHSpd >= 3.2 && sinEntry < 0.56 && mag > 0.25) {
          const wallX = this.position.x - col.nx * c.collisionRadius;
          const wallZ = this.position.z - col.nz * c.collisionRadius;
          const wrBox = level.boxes.find(
            (b) => b.height >= this.position.y + 1.2 &&
                   wallX >= b.minX - 0.12 && wallX <= b.maxX + 0.12 &&
                   wallZ >= b.minZ - 0.12 && wallZ <= b.maxZ + 0.12
          );
          if (wrBox) {
            this._beginWallRun(col.nx, col.nz, wallX, wallZ, wrBox);
            this._inWallContact = true;
            this._updateWeights();
            return;
          }
        }

        // Head-on airborne collision against chest/tall walls -> Active Ragdoll wall slam!
        // Low steps, curbs, and waist rails (< 1.05m above feet) bump/slide cleanly instead of face-planting.
        const wallRelH = col.height - this.position.y;
        if (!this.isGrounded && !this._inWallContact && intoWallSpeed >= 1.55 && wallRelH >= 1.05 && this._parkourCooldown <= 0) {
          const hitTarget = level.findParkourTarget(this.position, -col.nx, -col.nz, 1.35, {
            isAirborne: true,
            horizSpeed: intoWallSpeed,
            capsuleRadius: c.collisionRadius,
          });
          const str = clamp((intoWallSpeed - 1.0) / 5.5, 0.35, 1.0);
          const fallbackTarget = hitTarget || {
            type: 'wall',
            box: null,
            nx: col.nx,
            nz: col.nz,
            wallX: this.position.x - col.nx * c.collisionRadius,
            wallZ: this.position.z - col.nz * c.collisionRadius,
            hangX: this.position.x + col.nx * 0.08,
            hangZ: this.position.z + col.nz * 0.08,
            ledgeX: this.position.x - col.nx * c.collisionRadius,
            ledgeZ: this.position.z - col.nz * c.collisionRadius,
            topY: this.position.y + 3.0,
            isThinBarrier: false,
          };
          this._beginRagdoll(fallbackTarget, 'wall', str, this.velocity.x, this.velocity.y, this.velocity.z);
          this._inWallContact = true;
          this._updateWeights();
          return;
        }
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
          this._syncPlanarVel();
        } else if (intoWallSpeed > 0) {
          this.velocity.x += col.nx * intoWallSpeed;
          this.velocity.z += col.nz * intoWallSpeed;
          this._syncPlanarVel();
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
          this._syncPlanarVel();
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
          this._syncPlanarVel();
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

    // Yaw & quaternion are driven by stepSmoothMovement's double-spring S-curve rotation above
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
    let flushWallBlock = 0;
    if (this.wallProx.weight > 0.05) {
      const intoWall = -(fwdX * this.wallProx.nx + fwdZ * this.wallProx.nz);
      if (intoWall > 0.25 && rawPitch > 0) {
        flushWallBlock = clamp(this.wallProx.weight * intoWall * 1.4, 0, 1);
        rawPitch *= 1 - flushWallBlock;
      }
    }

    // Strictly clamp banking to ±16 deg (±0.279 rad)
    const rawRoll = this.isGrounded
      ? clamp(-this.yawRate * this.speed * c.bankPerYawVelSpeed, -c.maxBankAngle, c.maxBankAngle)
      : 0;

    this.leanPitchSpring.step(clamp(rawPitch, c.maxBackLean, c.maxForwardLean), flushWallBlock > 0.25 ? 0.045 : 0.13, dt);
    if (flushWallBlock > 0.35 && this.leanPitchSpring.value > 0.04) {
      this.leanPitchSpring.value = expDamp(this.leanPitchSpring.value, 0, 26, dt);
    }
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
    if (this.locoMode === 'ragdoll') {
      this.activeLabel = 'Ragdoll';
      this.idleWeight = 0; this.walkWeight = 0; this.runWeight = 0; this.sprintWeight = 0;
      return;
    }
    if (this.locoMode === 'wallRun') {
      this.activeLabel = 'Wall Run';
      this.idleWeight = 0; this.walkWeight = 0; this.runWeight = 0; this.sprintWeight = 1;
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
