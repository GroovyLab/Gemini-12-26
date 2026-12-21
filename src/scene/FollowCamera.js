import { SpringAngle, SpringScalar, SpringVec3, clamp, wrapAngle } from '../core/springs.js';

/**
 * Smooth critically-damped third-person orbit camera.
 * Tracks horizontal position with subtle look-ahead AND vertical elevation
 * smoothly so jumping and climbing platforms never jitter.
 */
export class FollowCamera {
  constructor(camera) {
    this.camera = camera;
    this.preset = 'follow'; // 'follow' | 'side' | 'front'

    // Almost straight behind character so W runs dead-center onto the stepped course ahead
    this.targetYaw = Math.PI * 0.99;
    this.targetPitch = 0.22;
    this.targetDistance = 5.2;

    this.yawSpring = new SpringAngle(this.targetYaw);
    this.pitchSpring = new SpringScalar(this.targetPitch);
    this.distSpring = new SpringScalar(this.targetDistance);
    this.pivotSpring = new SpringVec3(0, 1.08, 0);

    this.minPitch = -0.02;
    this.maxPitch = 1.32;
    this.minDistance = 1.8;
    this.maxDistance = 16.0;
    this.pivotHeight = 1.08;

    this.applyImmediate(0, 0, 0);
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

    const lookAheadFactor = this.preset === 'side' ? 0.12 : 0.075;
    const targetPivotX = charPos.x + charVel.x * lookAheadFactor;
    const targetPivotZ = charPos.z + charVel.z * lookAheadFactor;
    const targetPivotY = charPos.y + this.pivotHeight;

    const safeDt = Math.min(0.05, Math.max(0.0001, dt));
    this.pivotSpring.x.step(targetPivotX, 0.12, safeDt);
    this.pivotSpring.z.step(targetPivotZ, 0.12, safeDt);
    // Slightly softer vertical tracking so short hops stay calm and grounded
    this.pivotSpring.y.step(targetPivotY, 0.18, safeDt);

    this.yawSpring.step(this.targetYaw, isDragging ? 0.05 : 0.12, safeDt);
    this.pitchSpring.step(this.targetPitch, isDragging ? 0.05 : 0.12, safeDt);
    this.distSpring.step(this.targetDistance, 0.13, safeDt);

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
    const camY = Math.max(0.22, py + Math.sin(pitch) * dist);
    const camZ = pz + Math.cos(yaw) * cosPitch * dist;

    this.camera.position.set(camX, camY, camZ);
    this.camera.lookAt(px, py - 0.05, pz);
  }
}
