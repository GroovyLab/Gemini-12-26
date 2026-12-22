import { SpringAngle, SpringScalar, SpringVec3, clamp, expDamp, lerp, smoothstep, wrapAngle } from '../core/springs.js';
import { CAMERA_CONFIG } from '../character/rigConfig.js';
import { isLedgeTraversalMode } from '../character/LocomotionState.js';

/**
 * Momentum-driven third-person parkour camera rig (Section 5B):
 * - Spring-Arm SphereCast anti-occlusion (r = 0.22m, pull-in 28, pull-out 7 — P0-4)
 * - Turn Yaw Lag (~10-18° lag behind sudden character heading turns)
 * - Climb Look-Ahead Orbit (+0.45m vertical offset + ±18° off-shoulder view over roof!)
 * - Landing Boom Compression spring (maxDip = -0.22m) + dynamic speed FOV
 */
export class FollowCamera {
  constructor(camera) {
    this.camera = camera;
    this.preset = 'follow'; // 'follow' | 'side' | 'front'

    this.targetYaw = Math.PI * 0.99;
    this.targetPitch = 0.22;
    this.targetDistance = CAMERA_CONFIG.baseDistance;

    this.yawSpring = new SpringAngle(this.targetYaw);
    this.pitchSpring = new SpringScalar(this.targetPitch);
    this.distSpring = new SpringScalar(this.targetDistance);
    this.pivotSpring = new SpringVec3(0, 1.15, 0);

    // Parkour camera feel springs
    this.fovSpring = new SpringScalar(45);
    this.impactDipSpring = new SpringScalar(0);
    this.impactPitchSpring = new SpringScalar(0);
    this.impactSideSpring = new SpringScalar(0);
    this.climbHeightSpring = new SpringScalar(0);
    this.climbOrbitSpring = new SpringScalar(0);
    this.yawLagOffsetSpring = new SpringScalar(0);
    this.wallRollSpring = new SpringScalar(0);

    // Instant inward wall snap on collision, smooth exponential ease-out when clear
    this.currentArmDist = this.targetDistance;

    this.minPitch = -0.02;
    this.maxPitch = 1.32;
    this.minDistance = 1.8;
    this.maxDistance = 16.0;
    this.pivotHeight = 1.15;

    this.applyImmediate(0, 0, 0);
  }

  addImpactImpulse(strength = 0.5, kind = 'land') {
    const s = clamp(strength, 0.08, 1.0);
    if (kind === 'takeoff') {
      this.impactDipSpring.velocity += s * 0.60;
      this.impactPitchSpring.velocity -= s * 0.12;
      return;
    }
    const dipGain = kind === 'edge' ? 2.4 : kind === 'catch' ? 2.2 : 2.15;
    this.impactDipSpring.velocity -= s * dipGain;
    this.impactPitchSpring.velocity += s * (kind === 'catch' ? 0.30 : 0.24);
    if (s > 0.36 || kind === 'edge' || kind === 'catch') {
      const sign = Math.random() < 0.5 ? -1 : 1;
      this.impactSideSpring.velocity += sign * s * 0.42;
    }
  }

  setPreset(preset, characterYaw = 0) {
    this.preset = preset;
    if (preset === 'side') {
      this.targetYaw = wrapAngle(characterYaw + Math.PI * 0.5);
      this.targetPitch = 0.08;
      this.targetDistance = 4.6;
    } else if (preset === 'front') {
      this.targetYaw = wrapAngle(characterYaw);
      this.targetPitch = 0.14;
      this.targetDistance = 4.2;
    } else {
      this.targetPitch = 0.22;
      this.targetDistance = CAMERA_CONFIG.baseDistance;
    }
  }

  reset(characterYaw = 0) {
    this.preset = 'follow';
    this.targetYaw = wrapAngle(characterYaw + Math.PI * 0.99);
    this.targetPitch = 0.22;
    this.targetDistance = CAMERA_CONFIG.baseDistance;
    this.currentArmDist = this.targetDistance;
    this.fovSpring.reset(45);
    this.impactDipSpring.reset(0);
    this.impactPitchSpring.reset(0);
    this.impactSideSpring.reset(0);
    this.climbHeightSpring.reset(0);
    this.climbOrbitSpring.reset(0);
    this.yawLagOffsetSpring.reset(0);
    this.wallRollSpring.reset(0);
  }

  getForwardXZ() {
    const yaw = this.yawSpring.value;
    return {
      x: -Math.sin(yaw),
      z: -Math.cos(yaw),
    };
  }

  getRightXZ() {
    const yaw = this.yawSpring.value;
    return {
      x: Math.cos(yaw),
      z: -Math.sin(yaw),
    };
  }

  applyImmediate(charX, charY, charZ) {
    this.pivotSpring.reset(charX, charY + this.pivotHeight, charZ);
    this.yawSpring.reset(this.targetYaw);
    this.pitchSpring.reset(this.targetPitch);
    this.distSpring.reset(this.targetDistance);
    this.currentArmDist = this.targetDistance;
    this._writeCameraTransform(null);
  }

  update(dt, charPos, charVel, charYaw, deltas, isDragging, level = null, loco = null) {
    const c = CAMERA_CONFIG;

    if (Math.abs(deltas.orbitX) > 0 || Math.abs(deltas.orbitY) > 0) {
      if (this.preset !== 'follow') this.preset = 'follow';
      this.targetYaw = wrapAngle(this.targetYaw - deltas.orbitX * 0.0062);
      this.targetPitch = clamp(this.targetPitch + deltas.orbitY * 0.0052, this.minPitch, this.maxPitch);
    }

    if (Math.abs(deltas.zoom) > 0) {
      this.targetDistance = clamp(
        this.targetDistance * (1 + deltas.zoom),
        this.minDistance,
        this.maxDistance
      );
    }

    if (!isDragging && this.preset === 'side') {
      this.targetYaw = wrapAngle(charYaw + Math.PI * 0.5);
    } else if (!isDragging && this.preset === 'front') {
      this.targetYaw = wrapAngle(charYaw);
    }

    const safeDt = Math.min(0.05, Math.max(0.0001, dt));
    const speed = Math.hypot(charVel.x, charVel.z);

    // Turn Yaw Lag (~10-18° behind sudden heading changes)
    const yawRate = loco ? loco.yawRate : 0;
    const rawLag = !isDragging && this.preset === 'follow'
      ? clamp(-yawRate * 0.095, -0.31, 0.31)
      : 0;
    this.yawLagOffsetSpring.step(rawLag, 1 / c.turnYawLagSpeed, safeDt);

    // Wall-run camera roll tilt (~7 deg away from wall normal)
    const wallRollTarget = loco && loco.locoMode === 'wallRun' && loco.wallRun
      ? loco.wallRun.wallSide * -0.122
      : 0;
    this.wallRollSpring.step(wallRollTarget, 0.16, safeDt);

    // Climb Look-Ahead Orbit: +0.45m vertical offset + ±18° off-shoulder view over roof!
    const isClimbing = loco && (
      loco.locoMode === 'climb' ||
      isLedgeTraversalMode(loco.locoMode) ||
      (loco.locoMode === 'ragdoll' && loco.ragdoll && loco.ragdoll.kind === 'edge')
    );
    const climbTargetH = isClimbing ? c.climbVerticalLookahead : 0;
    const climbTargetYaw = isClimbing && !isDragging
      ? (loco.climbOrbitSide || 1) * c.climbOrbitYawRad
      : 0;
    const climbH = this.climbHeightSpring.step(climbTargetH, 0.24, safeDt);
    this.climbOrbitSpring.step(climbTargetYaw, 0.28, safeDt);

    const lookAheadFactor = this.preset === 'side' ? 0.12 : 0.08;
    const targetPivotX = charPos.x + charVel.x * lookAheadFactor;
    const targetPivotZ = charPos.z + charVel.z * lookAheadFactor;
    const targetPivotY = charPos.y + this.pivotHeight + climbH;

    this.pivotSpring.x.step(targetPivotX, 0.12, safeDt);
    this.pivotSpring.z.step(targetPivotZ, 0.12, safeDt);
    this.pivotSpring.y.step(targetPivotY, 0.175, safeDt);

    this.yawSpring.step(this.targetYaw, isDragging ? 0.05 : 0.12, safeDt);
    this.pitchSpring.step(this.targetPitch, isDragging ? 0.05 : 0.12, safeDt);
    this.distSpring.step(this.targetDistance, 0.13, safeDt);

    // Dynamic speed FOV (45° idle -> 53° sprint)
    const targetFov = lerp(45, 53.0, smoothstep(2.0, 7.2, speed));
    const fov = this.fovSpring.step(targetFov, 0.28, safeDt);
    if (Math.abs(this.camera.fov - fov) > 0.02) {
      this.camera.fov = fov;
      this.camera.updateProjectionMatrix();
    }

    this.impactDipSpring.step(0, 0.15, safeDt);
    // Clamp landing boom compression strictly to maxDip (-0.22m)
    this.impactDipSpring.value = Math.max(c.landingBoomDipMax, this.impactDipSpring.value);
    this.impactPitchSpring.step(0, 0.155, safeDt);
    this.impactSideSpring.step(0, 0.13, safeDt);

    this._writeCameraTransform(level, safeDt);
  }

  _writeCameraTransform(level, dt = 0.016) {
    const c = CAMERA_CONFIG;
    const dip = this.impactDipSpring.value;
    const pitchKick = this.impactPitchSpring.value;
    const sideKick = this.impactSideSpring.value;
    const yaw = this.yawSpring.value + this.yawLagOffsetSpring.value + this.climbOrbitSpring.value;
    const pitch = this.pitchSpring.value + pitchKick;
    const desiredDist = this.distSpring.value;

    const rightX = Math.cos(yaw);
    const rightZ = -Math.sin(yaw);
    const px = this.pivotSpring.x.value + rightX * sideKick;
    const py = this.pivotSpring.y.value + dip;
    const pz = this.pivotSpring.z.value + rightZ * sideKick;

    const cosPitch = Math.cos(pitch);
    const dirX = Math.sin(yaw) * cosPitch;
    const dirY = Math.sin(pitch);
    const dirZ = Math.cos(yaw) * cosPitch;

    // Anti-occlusion SphereCast: 1-frame instant inward wall snap, smooth exponential ease-out (lambda = 3.2)
    let hitDist = desiredDist;
    if (level && level.sphereCastCamera) {
      const originY = Math.max(0.45, py + 0.25);
      const targetX = px + dirX * desiredDist;
      const targetY = Math.max(0.28, py + dirY * desiredDist);
      const targetZ = pz + dirZ * desiredDist;
      const hit = level.sphereCastCamera(px, originY, pz, targetX, targetY, targetZ, c.collisionSphereRadius);
      if (hit) {
        hitDist = clamp(hit.dist - 0.15, 0.65, desiredDist);
      }
    }

    if (hitDist < this.currentArmDist) {
      this.currentArmDist = hitDist;
    } else {
      this.currentArmDist = expDamp(this.currentArmDist, hitDist, 3.2, dt);
    }

    const camX = px + dirX * this.currentArmDist;
    const camY = Math.max(0.24, py + dirY * this.currentArmDist);
    const camZ = pz + dirZ * this.currentArmDist;

    this.camera.position.set(camX, camY, camZ);
    this.camera.lookAt(px, py - 0.05 + pitchKick * 0.25, pz);
    if (Math.abs(this.wallRollSpring.value) > 0.0005) {
      this.camera.rotateZ(this.wallRollSpring.value);
    }
  }
}
