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
import { LOCOMOTION_CONFIG } from './rigConfig.js';

const _yAxis = new THREE.Vector3(0, 1, 0);
const _targetQuat = new THREE.Quaternion();
const _eulerCheck = new THREE.Euler(0, 0, 0, 'YXZ');

/**
 * Grounded 3D locomotion & parkour controller:
 * - Modes: idle | start | cruise | stop | pivot | air | vault | mantle | climb
 * - Asymmetric inertia (snappy indoor start, heavy sprint momentum/stops)
 * - Automatic context-sensitive Vault / Mantle / Wall-Climb on Space
 * - Wall proximity tracking (tucks arms cleanly when brushing walls)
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

    // Transition & Parkour state machine
    this.locoMode = 'idle';
    this.modeTimer = 0;
    this.modeDuration = 0;
    this.modeIntensity = 0;
    this.stopFootSide = 1;
    this.pivotTargetYaw = 0;
    this.pivotTurnSign = 1;
    this._pivotCooldown = 0;
    this._startupBoostTimer = 0;
    this._parkourCooldown = 0;

    // Active parkour state data (used by GaitAnimator for exact hand/foot IK!)
    this.parkour = null; // { type, box, nx, nz, topY, ledgeX, ledgeZ, startX, startY, startZ, landX, landY, landZ, handSide, exitSpeed }
    this.climbPhase = 0;
    this.climbVelY = 0;
    this.climbVelSide = 0;

    // Wall proximity for arm brush / anti-clipping
    this.wallProx = { weight: 0, nx: 0, nz: 0 };

    // One-shot events consumed by GaitAnimator, FootDust, and FollowCamera
    this.justJumped = false;
    this.justLanded = false;
    this.landImpactSpeed = 0;
    this.justStarted = false;
    this.justStopped = false;
    this.justPivoted = false;
    this.justVaulted = false;
    this.justMantled = false;
    this.justGrabbedWall = false;
    this.parkourImpact = null;
    this.landingEdgeHit = null;
    this.edgeInfo = { weight: 0, nx: 0, nz: 0, depth: 0 };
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
    this.wallProx.weight = 0;

    this.justJumped = false;
    this.justLanded = false;
    this.landImpactSpeed = 0;
    this.justStarted = false;
    this.justStopped = false;
    this.justPivoted = false;
    this.justVaulted = false;
    this.justMantled = false;
    this.justGrabbedWall = false;
    this.parkourImpact = null;
    this.landingEdgeHit = null;
    this.edgeInfo = { weight: 0, nx: 0, nz: 0, depth: 0 };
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

  _beginVault(target) {
    const handSide = this._nextVaultHand;
    this._nextVaultHand = -this._nextVaultHand;
    const exitSpeed = Math.max(4.6, this.speed);
    this.parkour = {
      ...target,
      startX: this.position.x,
      startY: this.position.y,
      startZ: this.position.z,
      handSide,
      exitSpeed,
    };
    this.locoMode = 'vault';
    this.modeTimer = 0;
    this.modeDuration = LOCOMOTION_CONFIG.vaultDuration;
    this.isGrounded = false;
    this.velocity.y = 0;
    this.jumpBufferTimer = 0;
    this.coyoteTimer = 0;
    this.justVaulted = true;
    this._vaultPlantFired = false;
    // Align facing smoothly straight over the obstacle
    this._slerpYaw(Math.atan2(-target.nx, -target.nz), 0.04, 0.016);
  }

  _beginMantle(target) {
    this.parkour = {
      ...target,
      startX: this.position.x,
      startY: this.position.y,
      startZ: this.position.z,
      handSide: 1,
    };
    this.locoMode = 'mantle';
    this.modeTimer = 0;
    this.modeDuration = LOCOMOTION_CONFIG.mantleDuration;
    this.isGrounded = false;
    this.velocity.x = 0;
    this.velocity.y = 0;
    this.velocity.z = 0;
    this.jumpBufferTimer = 0;
    this.coyoteTimer = 0;
    this.justMantled = true;
    this._mantleCatchFired = Boolean(target.startFromClimb);
    this._mantleFootFired = false;
  }

  _beginClimb(target) {
    const c = LOCOMOTION_CONFIG;
    this.parkour = {
      ...target,
      startX: this.position.x,
      startY: this.position.y,
      startZ: this.position.z,
    };
    // Snap smoothly onto wall stand-off distance facing INTO the wall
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
    this.justGrabbedWall = true;
    this.parkourImpact = {
      kind: 'catch',
      strength: 0.48,
      x: target.wallX + target.nx * 0.04,
      y: this.position.y + 1.48,
      z: target.wallZ + target.nz * 0.04,
      nx: target.nx,
      nz: target.nz,
    };
  }

  _slerpYaw(targetYaw, smoothTime, dt) {
    _targetQuat.setFromAxisAngle(_yAxis, targetYaw);
    const slerpAlpha = 1 - Math.exp(-(2.2 / Math.max(0.02, smoothTime)) * dt);
    this.quaternion.slerp(_targetQuat, slerpAlpha);
    _eulerCheck.setFromQuaternion(this.quaternion, 'YXZ');
    this.yawSpring.value = _eulerCheck.y;
  }

  _stepVault(dt) {
    this.modeTimer += dt;
    const p = this.parkour;
    const rawT = clamp(this.modeTimer / Math.max(0.01, this.modeDuration), 0, 1);

    // Multi-phase horizontal speed:
    //  0.00-0.18 gather/plant | 0.18-0.72 steady athletic glide over bench | 0.72-1.00 land & carry momentum
    let horizT;
    if (rawT < 0.18) {
      horizT = lerp(0.0, 0.14, smootherstep(rawT / 0.18));
    } else if (rawT < 0.76) {
      horizT = lerp(0.14, 0.84, (rawT - 0.18) / 0.58);
    } else {
      horizT = lerp(0.84, 1.0, smootherstep((rawT - 0.76) / 0.24));
    }

    this.position.x = lerp(p.startX, p.landX, horizT);
    this.position.z = lerp(p.startZ, p.landZ, horizT);

    // Vertical center-of-mass arc: subtle gather dip -> climb over bench -> peak clear -> soft drop to landing
    const peakY = p.topY + 0.16;
    const baseY = lerp(p.startY, p.landY, horizT);
    let yOff = 0;
    if (rawT < 0.16) {
      yOff = -Math.sin((rawT / 0.16) * Math.PI) * 0.04;
    } else if (rawT < 0.44) {
      yOff = lerp(0, peakY - baseY, smootherstep((rawT - 0.16) / 0.28));
    } else if (rawT < 0.62) {
      yOff = peakY - baseY + Math.sin(((rawT - 0.44) / 0.18) * Math.PI) * 0.06;
    } else if (rawT < 0.88) {
      yOff = lerp(peakY - baseY, 0, smootherstep((rawT - 0.62) / 0.26));
    }
    this.position.y = baseY + yOff;

    const dirX = -p.nx;
    const dirZ = -p.nz;
    const carrySpeed = p.exitSpeed * lerp(0.75, 0.92, rawT);
    this.velocity.x = dirX * carrySpeed;
    this.velocity.z = dirZ * carrySpeed;
    this.velocity.y = 0;
    this.speed = carrySpeed;
    this.distanceToGround = Math.max(0, this.position.y - p.landY);

    this._slerpYaw(Math.atan2(dirX, dirZ), 0.10, dt);
    this.leanPitchSpring.step(0.18 * Math.sin(rawT * Math.PI), 0.10, dt);
    this.leanRollSpring.step(0, 0.10, dt);

    // Palm hits the barrier top edge cleanly -> tactile weight impulse & dust!
    if (!this._vaultPlantFired && rawT >= 0.22) {
      this._vaultPlantFired = true;
      this.parkourImpact = {
        kind: 'plant',
        strength: 0.44,
        x: p.ledgeX,
        y: p.topY,
        z: p.ledgeZ,
        nx: p.nx,
        nz: p.nz,
      };
    }

    if (rawT >= 1.0) {
      this.position.y = p.landY;
      this.isGrounded = true;
      this.groundHeight = p.landY;
      this.locoMode = 'cruise';
      this.modeTimer = 0;
      this._parkourCooldown = 0.24;
      this.parkour = null;
      this.justLanded = true;
      this.landImpactSpeed = 5.8 + Math.min(2.2, Math.max(0, p.exitSpeed - 4.6) * 0.65);
      this.landingRecoveryTimer = 0.16;
      this.lastLandStrength = clamp((this.landImpactSpeed - 2.0) / 8.5, 0.2, 1.0);
    }
    this._updateWeights();
  }

  _stepMantle(dt) {
    this.modeTimer += dt;
    const p = this.parkour;
    // Start straight at Beat 3 (pull-up heave) if flowing directly out of a wall climb
    const rawT = p.startFromClimb
      ? lerp(0.28, 1.0, clamp(this.modeTimer / Math.max(0.01, this.modeDuration * 0.72), 0, 1))
      : clamp(this.modeTimer / Math.max(0.01, this.modeDuration), 0, 1);

    const hangY = Math.max(0.05, p.topY - 1.56);
    const chestOverY = Math.max(hangY + 0.35, p.topY - 0.62);
    const standStartY = p.topY;

    const hangX = p.wallX + p.nx * 0.42;
    const hangZ = p.wallZ + p.nz * 0.42;
    const pressX = p.wallX + p.nx * 0.12;
    const pressZ = p.wallZ + p.nz * 0.12;

    // Hands catch the concrete ledge hard -> camera dip, shoulder drop, and lip dust!
    if (!this._mantleCatchFired && rawT >= 0.14) {
      this._mantleCatchFired = true;
      this.parkourImpact = {
        kind: 'catch',
        strength: 0.72,
        x: p.ledgeX,
        y: p.topY,
        z: p.ledgeZ,
        nx: p.nx,
        nz: p.nz,
      };
    }

    // Lead foot slaps down onto the top edge during Beat 4
    if (!this._mantleFootFired && rawT >= 0.71) {
      this._mantleFootFired = true;
      this.parkourImpact = {
        kind: 'footPlant',
        strength: 0.38,
        x: p.ledgeX - p.nx * 0.14,
        y: p.topY,
        z: p.ledgeZ - p.nz * 0.14,
        nx: p.nx,
        nz: p.nz,
      };
    }

    if (rawT < 0.16) {
      const k = smootherstep(rawT / 0.16);
      this.position.x = lerp(p.startX, hangX, k);
      this.position.z = lerp(p.startZ, hangZ, k);
      this.position.y = lerp(p.startY, hangY, k);
    } else if (rawT < 0.32) {
      const k = (rawT - 0.16) / 0.16;
      const swing = Math.sin(k * Math.PI) * 0.09;
      this.position.x = hangX - p.nx * swing;
      this.position.z = hangZ - p.nz * swing;
      this.position.y = hangY - Math.sin(k * Math.PI) * 0.04;
    } else if (rawT < 0.62) {
      const k = smootherstep((rawT - 0.32) / 0.30);
      this.position.x = lerp(hangX, pressX, k * 0.55);
      this.position.z = lerp(hangZ, pressZ, k * 0.55);
      this.position.y = lerp(hangY, chestOverY, k);
    } else if (rawT < 0.80) {
      const k = smootherstep((rawT - 0.62) / 0.18);
      this.position.x = lerp(lerp(hangX, pressX, 0.55), p.landX, k * 0.72);
      this.position.z = lerp(lerp(hangZ, pressZ, 0.55), p.landZ, k * 0.72);
      this.position.y = lerp(chestOverY, standStartY, k);
    } else {
      const k = smootherstep((rawT - 0.80) / 0.20);
      this.position.x = lerp(lerp(lerp(hangX, pressX, 0.55), p.landX, 0.72), p.landX, k);
      this.position.z = lerp(lerp(lerp(hangZ, pressZ, 0.55), p.landZ, 0.72), p.landZ, k);
      this.position.y = standStartY;
    }

    const dirX = -p.nx;
    const dirZ = -p.nz;
    this.velocity.x = 0;
    this.velocity.z = 0;
    this.velocity.y = 0;
    this.speed = 0;
    this.distanceToGround = 0;

    this._slerpYaw(Math.atan2(dirX, dirZ), 0.10, dt);
    this.leanPitchSpring.step(0, 0.12, dt);
    this.leanRollSpring.step(0, 0.12, dt);

    if (rawT >= 1.0) {
      this.position.y = p.topY;
      this.groundHeight = p.topY;
      this.isGrounded = true;
      this.locoMode = 'idle';
      this.modeTimer = 0;
      this._parkourCooldown = 0.26;
      this.parkour = null;
      this.justLanded = true;
      this.landImpactSpeed = 3.2;
      this.lastLandStrength = 0.28;
    }
    this._updateWeights();
  }

  _stepClimb(dt, rawMove, jumpPressed, level) {
    const c = LOCOMOTION_CONFIG;
    const p = this.parkour;
    const b = p.box;

    // Facing straight INTO the wall
    const intoWallYaw = Math.atan2(-p.nx, -p.nz);
    this._slerpYaw(intoWallYaw, 0.08, dt);
    this.leanPitchSpring.step(-0.06, 0.1, dt);
    this.leanRollSpring.step(0, 0.1, dt);

    // Wall-jump back off on Space!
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

    // Climb UP/DOWN (`W`/`S`) and shimmy LEFT/RIGHT (`A`/`D`) along wall face!
    const targetVy = rawMove.z > 0.1 ? c.climbUpSpeed : rawMove.z < -0.1 ? -c.climbDownSpeed : 0;
    // Wall right vector when facing (-nx, -nz) is cross(forward, up) = (nz, -nx)
    const wallRightX = p.nz;
    const wallRightZ = -p.nx;
    const targetSide = rawMove.x * c.climbShimmySpeed;

    this.climbVelY = expDamp(this.climbVelY, targetVy, 16, dt);
    this.climbVelSide = expDamp(this.climbVelSide, targetSide, 16, dt);

    this.position.y += this.climbVelY * dt;
    this.position.x = p.wallX + p.nx * c.wallStandOff + (this.position.x - (p.wallX + p.nx * c.wallStandOff)) + wallRightX * this.climbVelSide * dt;
    this.position.z = p.wallZ + p.nz * c.wallStandOff + (this.position.z - (p.wallZ + p.nz * c.wallStandOff)) + wallRightZ * this.climbVelSide * dt;

    // Keep character within wall horizontal span (0.45m margin from corners)
    if (p.nz !== 0) {
      this.position.x = clamp(this.position.x, b.minX + 0.42, b.maxX - 0.42);
    } else {
      this.position.z = clamp(this.position.z, b.minZ + 0.42, b.maxZ - 0.42);
    }

    // Advance climb cycle proportional to actual movement (zero sliding when holding still!)
    const climbSpeed = Math.hypot(this.climbVelY, this.climbVelSide);
    this.climbPhase = (this.climbPhase + climbSpeed * dt * 0.92) % 1;
    this.speed = climbSpeed;
    this.velocity.x = wallRightX * this.climbVelSide;
    this.velocity.z = wallRightZ * this.climbVelSide;
    this.velocity.y = this.climbVelY;
    this.distanceToGround = 0.05;

    // Auto-mantle seamlessly right as hands grip the top ledge!
    if (this.position.y >= p.topY - 1.54 && rawMove.z >= 0) {
      this._beginMantle({
        ...p,
        type: 'mantle',
        startFromClimb: true,
        ledgeX: p.wallX - p.nx * 0.09,
        ledgeZ: p.wallZ - p.nz * 0.09,
        landX: p.wallX - p.nx * 0.56,
        landZ: p.wallZ - p.nz * 0.56,
        landY: p.topY,
      });
      return;
    }

    // Drop off cleanly when climbing all the way back down to the floor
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
    this.justStarted = false;
    this.justStopped = false;
    this.justPivoted = false;
    this.justVaulted = false;
    this.justMantled = false;
    this.justGrabbedWall = false;
    this.parkourImpact = null;
    this.landingEdgeHit = null;
    this.didCatchLedge = false;
    this.bumpEvent = null;

    this._pivotCooldown = Math.max(0, this._pivotCooldown - dt);
    this._bumpCooldown = Math.max(0, this._bumpCooldown - dt);
    this._startupBoostTimer = Math.max(0, this._startupBoostTimer - dt);
    this._parkourCooldown = Math.max(0, this._parkourCooldown - dt);
    this.landingRecoveryTimer = Math.max(0, this.landingRecoveryTimer - dt);

    // Handle active scripted parkour modes first!
    if (this.locoMode === 'vault') {
      this._stepVault(dt);
      return;
    }
    if (this.locoMode === 'mantle') {
      this._stepMantle(dt);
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

    // ------------------------------------------------------------------
    // Context-sensitive Parkour Check:
    //  - Space near a vault barrier / mantle block / climb wall
    //  - OR airborne jump pressing forward into a mantle ledge / climbable wall!
    // ------------------------------------------------------------------
    if (level && this._parkourCooldown <= 0) {
      const wantsParkour = this.jumpBufferTimer > 0;
      const airAutoGrab = !this.isGrounded && mag > 0.25 && this.velocity.y < 3.5;
      if (wantsParkour || airAutoGrab) {
        const target = level.findParkourTarget(this.position, probeX, probeZ, wantsParkour ? 1.32 : 0.78);
        if (target) {
          if (target.type === 'vault' && wantsParkour) {
            this._beginVault(target);
            return;
          }
          if (target.type === 'mantle' && (wantsParkour || airAutoGrab) && this.velocity.y < 2.6) {
            this._beginMantle(target);
            return;
          }
          if (target.type === 'climb' && (wantsParkour || (airAutoGrab && target.box.climbable))) {
            this._beginClimb(target);
            return;
          }
        }
      }
    }

    // ------------------------------------------------------------------
    // Ground Transition State Machine (Start, Stop L/R, 180° Pivot)
    // ------------------------------------------------------------------
    const desiredYaw = mag > 0.12 ? Math.atan2(worldDirX, worldDirZ) : curYaw;
    const rawHeadingDiff = mag > 0.12 ? deltaAngle(curYaw, desiredYaw) : 0;
    const absHeadingDiff = Math.abs(rawHeadingDiff);

    if (!this.isGrounded) {
      this.locoMode = 'air';
      this.modeTimer += dt;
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
        this.modeIntensity = clamp((this.speed - 2.0) / 6.2, 0.35, 1.0);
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
        this.modeIntensity = clamp((this.speed - 2.0) / 6.2, 0.3, 1.0);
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
      const p = clamp(this.modeTimer / Math.max(0.01, this.modeDuration), 0, 1);
      alignScale = p < 0.45 ? lerp(0.18, 0.35, p / 0.45) : lerp(0.35, 1.0, (p - 0.45) / 0.55);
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
    else if (isAccelerating) smoothTime = desiredSpeed > 6.2 ? c.sprintAccelSmoothTime : c.accelSmoothTime;
    else smoothTime = this.speed > 6.0 ? c.sprintDecelSmoothTime : this.speed > 2.6 ? c.runDecelSmoothTime : c.walkDecelSmoothTime;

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

    // Zero-delay Jump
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

    if (!this.isGrounded) {
      this.airTime += dt;
      let grav = c.gravity;
      if (this.velocity.y < 0) grav *= c.fallGravityMultiplier;
      else if (!isJumpHeld && this.velocity.y > 1.2) grav *= c.lowJumpGravityMultiplier;
      this.velocity.y = Math.max(-c.maxFallSpeed, this.velocity.y - grav * dt);
    }

    this.position.x += this.velocity.x * dt;
    this.position.z += this.velocity.z * dt;
    this.position.y += this.velocity.y * dt;

    // Wall collision + systemic bump + wall proximity tracking
    const activeStepTol = this.isGrounded ? c.stepUpTolerance : c.airLedgeForgiveness;
    if (level) {
      const col = level.resolveHorizontalCollisions(this.position, c.collisionRadius, activeStepTol);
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
          this.velocity.x += col.nx * intoWallSpeed * 1.35;
          this.velocity.z += col.nz * intoWallSpeed * 1.35;
        } else if (intoWallSpeed > 0) {
          // Project out velocity pushing into the wall while preserving smooth tangential sliding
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
          // Exact ground snap on flat decks/floor (zero micro-floating or sinking)
          this.position.y = info.height;
        } else {
          // Tight exponential tracking on sloped ramps and step-ups
          this.position.y = deltaH < 0.16 ? expDamp(this.position.y, info.height, 52, dt) : expDamp(this.position.y, info.height, 28, dt);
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
        const horizSpeed = Math.hypot(this.velocity.x, this.velocity.z);
        const caughtEdge = Boolean(catchingLedge && info.height > 0.05);
        this.didCatchLedge = caughtEdge;
        // Blend vertical fall speed with horizontal drop energy so running drops feel weightier
        this.landImpactSpeed = Math.abs(this.velocity.y) + (caughtEdge ? 1.4 : 0) + Math.max(0, horizSpeed - 4.2) * 0.22;
        this.lastLandStrength = clamp((this.landImpactSpeed - 1.5) / 10.5, 0.18, 1.0);
        if (this.landImpactSpeed > 5.0) {
          this.landingRecoveryTimer = lerp(0.10, 0.28, this.lastLandStrength);
          // Slight horizontal momentum soak on heavy drop compression (keeps tight control!)
          const soak = 1 - this.lastLandStrength * (caughtEdge ? 0.28 : 0.16);
          this.velocity.x *= soak;
          this.velocity.z *= soak;
        }
        this.position.y = info.height;
        this.velocity.y = 0;
        this.isGrounded = true;
        this.justLanded = true;
        this.locoMode = mag > 0.08 ? 'cruise' : 'idle';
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

    // Smooth framerate-independent root orientation using THREE.Quaternion.slerp
    let targetYaw = this.yawSpring.value;
    let turnSmooth = 0.16;
    let shouldTurn = false;
    if (this.locoMode === 'pivot') {
      targetYaw = this.pivotTargetYaw;
      turnSmooth = c.turnSmoothTimePivot;
      shouldTurn = true;
    } else if (sMag > 0.06 || this.speed > 0.25) {
      const steerX = sMag > 0.12 ? this.inputDir.x : this.velocity.x;
      const steerZ = sMag > 0.12 ? this.inputDir.z : this.velocity.z;
      targetYaw = Math.atan2(steerX, steerZ);
      turnSmooth = !this.isGrounded
        ? 0.30
        : this.speed < 0.5
          ? c.turnSmoothTimeIdle
          : this.speed < 2.65
            ? c.turnSmoothTimeWalk
            : this.speed < 5.65
              ? c.turnSmoothTimeRun
              : c.turnSmoothTimeSprint;
      shouldTurn = true;
    }
    if (shouldTurn) {
      _targetQuat.setFromAxisAngle(_yAxis, targetYaw);
      const slerpAlpha = 1 - Math.exp(-(2.2 / Math.max(0.02, turnSmooth)) * dt);
      this.quaternion.slerp(_targetQuat, slerpAlpha);
      _eulerCheck.setFromQuaternion(this.quaternion, 'YXZ');
      this.yawSpring.value = _eulerCheck.y;
    }

    const yaw = this.yawSpring.value;
    const rawYawRate = deltaAngle(this._prevYaw, yaw) / dt;
    this._prevYaw = yaw;
    this.yawRate = expDamp(this.yawRate, rawYawRate, 14, dt);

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
      targetLeanPitch = clamp(baseLean + this.forwardAccel * c.forwardLeanPerAccel, c.maxBackLean, c.maxForwardLean);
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

    if (this.locoMode === 'vault') this.activeLabel = 'Vault';
    else if (this.locoMode === 'mantle') this.activeLabel = 'Mantle';
    else if (this.locoMode === 'climb') this.activeLabel = 'Climb';
    else if (!this.isGrounded) this.activeLabel = this.velocity.y > 0.6 ? 'Jump' : 'Fall';
    else if (this.locoMode === 'pivot') this.activeLabel = 'Pivot';
    else if (this.locoMode === 'stop') this.activeLabel = 'Stop';
    else if (this.locoMode === 'start') this.activeLabel = 'Start';
    else if (s < 0.18) this.activeLabel = 'Idle';
    else if (s < 2.8) this.activeLabel = 'Walk';
    else if (s < 6.4) this.activeLabel = 'Run';
    else this.activeLabel = 'Sprint';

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
