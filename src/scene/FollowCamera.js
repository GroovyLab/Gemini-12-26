import { SpringAngle, SpringScalar, SpringVec3, clamp, wrapAngle } from '../core/springs.js';

/**
 * Smooth critically-damped third-person orbit camera.
 * Supports free orbit, zoom, subtle follow-lookahead, and preset angles
 * (side profile for stride inspection, front 3/4, follow orbit).
 */
export class FollowCamera {
  constructor(camera) {
    this.camera = camera;
    this.preset = 'follow'; // 'follow' | 'side' | 'front'

    // Desired orbit parameters (spherical around pivot)
    // Start behind the character with a subtle 3/4 angle so W moves forward naturally
    this.targetYaw = Math.PI * 0.94;
    this.targetPitch = 0.21;
    this.targetDistance = 4.9;

    // Critically damped camera state
    this.yawSpring = new SpringAngle(this.targetYaw);
    this.pitchSpring = new SpringScalar(this.targetPitch);
    this.distSpring = new SpringScalar(this.targetDistance);
    this.pivotSpring = new SpringVec3(0, 1.05, 0);

    this.minPitch = -0.02;
    this.maxPitch = 1.32;
    this.minDistance = 1.8;
    this.maxDistance = 16.0;
    this.pivotHeight = 1.04;

    this.applyImmediate(0, 0, 0);
  }

  setPreset(preset, characterYaw = 0) {
    this.preset = preset;
    if (preset === 'side') {
      this.targetYaw = wrapAngle(characterYaw + Math.PI * 0.5);
      this.targetPitch = 0.08;
      this.targetDistance = 4.5;
    } else if (preset === 'front') {
      this.targetYaw = wrapAngle(characterYaw);
      this.targetPitch = 0.14;
      this.targetDistance = 4.2;
    } else {
      this.targetPitch = 0.21;
      this.targetDistance = 4.9;
    }
  }

  reset(characterYaw = 0) {
    this.preset = 'follow';
    this.targetYaw = wrapAngle(characterYaw + Math.PI * 0.94);
    this.targetPitch = 0.21;
    this.targetDistance = 4.9;
  }

  /**
   * Horizontal forward direction vector (normalized XZ) projected from camera view.
   * Used for camera-relative WASD locomotion.
   */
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

  applyImmediate(charX, charZ, charYaw = 0) {
    this.pivotSpring.reset(charX, this.pivotHeight, charZ);
    this.yawSpring.reset(this.targetYaw);
    this.pitchSpring.reset(this.targetPitch);
    this.distSpring.reset(this.targetDistance);
    this._writeCameraTransform();
  }

  update(dt, charPos, charVel, charYaw, deltas, isDragging) {
    // Consume user drag/zoom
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

    // Track character profile smoothly in Side/Front inspection presets
    if (!isDragging && this.preset === 'side') {
      this.targetYaw = wrapAngle(charYaw + Math.PI * 0.5);
    } else if (!isDragging && this.preset === 'front') {
      this.targetYaw = wrapAngle(charYaw);
    }

    // Subtle velocity look-ahead keeps the mannequin comfortably framed
    const lookAheadFactor = this.preset === 'side' ? 0.14 : 0.08;
    const targetPivotX = charPos.x + charVel.x * lookAheadFactor;
    const targetPivotZ = charPos.z + charVel.z * lookAheadFactor;

    const safeDt = Math.min(0.05, Math.max(0.0001, dt));
    this.pivotSpring.step(targetPivotX, this.pivotHeight, targetPivotZ, 0.16, safeDt);
    this.yawSpring.step(this.targetYaw, isDragging ? 0.055 : 0.14, safeDt);
    this.pitchSpring.step(this.targetPitch, isDragging ? 0.055 : 0.14, safeDt);
    this.distSpring.step(this.targetDistance, 0.14, safeDt);

    this._writeCameraTransform();
  }

  _writeCameraTransform() {
    const px = this.pivotSpring.x.value;
    const py = this.pivotSpring.y.value;
    const pz = this.pivotSpring.z.value;

    const yaw = this.yawSpring.value;
    const pitch = this.pitchSpring.value;
    const dist = this.distSpring.value;

    const cosPitch = Math.cos(pitch);
    const camX = px + Math.sin(yaw) * cosPitch * dist;
    const camY = Math.max(0.18, py + Math.sin(pitch) * dist);
    const camZ = pz + Math.cos(yaw) * cosPitch * dist;

    this.camera.position.set(camX, camY, camZ);
    this.camera.lookAt(px, py - 0.04, pz);
  }
}
