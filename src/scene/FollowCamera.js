import { SpringAngle, SpringScalar, SpringVec3, clamp, lerp, smoothstep, wrapAngle } from '../core/springs.js';

/**
 * Smooth critically-damped third-person orbit camera with:
 * - Velocity look-ahead & smooth elevation tracking
 * - Dynamic speed-scaled FOV (45° idle -> 49° run -> 53° sprint)
 * - Subtle landing & bump impact dip impulse
 */
export class FollowCamera {
  constructor(camera) {
    this.camera = camera;
    this.preset = 'follow'; // 'follow' | 'side' | 'front'

    this.targetYaw = Math.PI * 0.99;
    this.targetPitch = 0.22;
    this.targetDistance = 5.2;

    this.yawSpring = new SpringAngle(this.targetYaw);
    this.pitchSpring = new SpringScalar(this.targetPitch);
    this.distSpring = new SpringScalar(this.targetDistance);
    this.pivotSpring = new SpringVec3(0, 1.08, 0);

    // Subtle cinematic camera feel springs
    this.fovSpring = new SpringScalar(45);
    this.impactDipSpring = new SpringScalar(0);
    this.impactPitchSpring = new SpringScalar(0);
    this.impactSideSpring = new SpringScalar(0);

    this.minPitch = -0.02;
    this.maxPitch = 1.32;
    this.minDistance = 1.8;
    this.maxDistance = 16.0;
    this.pivotHeight = 1.08;

    this.applyImmediate(0, 0, 0);
  }

  addImpactImpulse(strength = 0.5, kind = 'land') {
    const s = clamp(strength, 0.08, 1.0);
    if (kind === 'takeoff') {
      this.impactDipSpring.velocity += s * 0.65;
      this.impactPitchSpring.velocity -= s * 0.14;
      return;
    }
    const dipGain = kind === 'edge' ? 2.4 : kind === 'catch' ? 2.2 : 2.15;
    this.impactDipSpring.velocity -= s * dipGain;
    this.impactPitchSpring.velocity += s * (kind === 'catch' ? 0.34 : 0.28);
    if (s > 0.32 || kind === 'edge' || kind === 'catch') {
      const sign = Math.random() < 0.5 ? -1 : 1;
      this.impactSideSpring.velocity += sign * s * 0.52;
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
      this.targetDistance = 5.2;
    }
  }

  reset(characterYaw = 0) {
    this.preset = 'follow';
    this.targetYaw = wrapAngle(characterYaw + Math.PI * 0.99);
    this.targetPitch = 0.22;
    this.targetDistance = 5.2;
    this.fovSpring.reset(45);
    this.impactDipSpring.reset(0);
    this.impactPitchSpring.reset(0);
    this.impactSideSpring.reset(0);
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
    this._writeCameraTransform();
  }

  update(dt, charPos, charVel, charYaw, deltas, isDragging) {
    if (Math.abs(deltas.orbitX) > 0 || Math.abs(deltas.orbitY) > 0) {
      if (this.preset !== 'follow') {
        this.preset = 'follow';
      }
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

    const speed = Math.hypot(charVel.x, charVel.z);
    const lookAheadFactor = this.preset === 'side' ? 0.12 : 0.08;
    const targetPivotX = charPos.x + charVel.x * lookAheadFactor;
    const targetPivotZ = charPos.z + charVel.z * lookAheadFactor;
    const targetPivotY = charPos.y + this.pivotHeight;

    const safeDt = Math.min(0.05, Math.max(0.0001, dt));
    this.pivotSpring.x.step(targetPivotX, 0.12, safeDt);
    this.pivotSpring.z.step(targetPivotZ, 0.12, safeDt);
    this.pivotSpring.y.step(targetPivotY, 0.175, safeDt);

    this.yawSpring.step(this.targetYaw, isDragging ? 0.05 : 0.12, safeDt);
    this.pitchSpring.step(this.targetPitch, isDragging ? 0.05 : 0.12, safeDt);
    this.distSpring.step(this.targetDistance, 0.13, safeDt);

    // Subtle dynamic FOV widens smoothly at run/sprint speed for genuine momentum feel
    const targetFov = lerp(45, 53.5, smoothstep(2.0, 8.5, speed));
    const fov = this.fovSpring.step(targetFov, 0.28, safeDt);
    if (Math.abs(this.camera.fov - fov) > 0.02) {
      this.camera.fov = fov;
      this.camera.updateProjectionMatrix();
    }

    this.impactDipSpring.step(0, 0.145, safeDt);
    this.impactPitchSpring.step(0, 0.155, safeDt);
    this.impactSideSpring.step(0, 0.13, safeDt);
    this._writeCameraTransform();
  }

  _writeCameraTransform() {
    const dip = this.impactDipSpring.value;
    const pitchKick = this.impactPitchSpring.value;
    const sideKick = this.impactSideSpring.value;
    const yaw = this.yawSpring.value;
    const pitch = this.pitchSpring.value + pitchKick;
    const dist = this.distSpring.value;

    const rightX = Math.cos(yaw);
    const rightZ = -Math.sin(yaw);
    const px = this.pivotSpring.x.value + rightX * sideKick;
    const py = this.pivotSpring.y.value + dip;
    const pz = this.pivotSpring.z.value + rightZ * sideKick;

    const cosPitch = Math.cos(pitch);
    const camX = px + Math.sin(yaw) * cosPitch * dist;
    const camY = Math.max(0.22, py + Math.sin(pitch) * dist);
    const camZ = pz + Math.cos(yaw) * cosPitch * dist;

    this.camera.position.set(camX, camY, camZ);
    this.camera.lookAt(px, py - 0.05 + pitchKick * 0.25, pz);
  }
}
