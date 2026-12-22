import * as THREE from 'three';
import { clamp, fastNegExp, LN2, smootherstep } from '../core/springs.js';

const _qDiff = new THREE.Quaternion();
const _qStep = new THREE.Quaternion();
const _vAxis = new THREE.Vector3();

function quatAbsInPlace(q) {
  if (q.w < 0) q.set(-q.x, -q.y, -q.z, -q.w);
  return q;
}

// Preserves quaternion hemisphere (w < 0 yields long-way angle in (pi, 2pi])
function quatToScaledAngleAxisRaw(q, out) {
  const sinHalf = Math.hypot(q.x, q.y, q.z);
  if (sinHalf < 1e-6) {
    return out.set(q.x * 2, q.y * 2, q.z * 2);
  }
  const angle = 2.0 * Math.atan2(sinHalf, clamp(q.w, -1, 1));
  return out.set(q.x, q.y, q.z).multiplyScalar(angle / sinHalf);
}

function quatFromScaledAngleAxis(v, out) {
  const angle = v.length();
  if (angle < 1e-6) {
    return out.set(v.x * 0.5, v.y * 0.5, v.z * 0.5, 1.0).normalize();
  }
  const half = angle * 0.5;
  const s = Math.sin(half) / angle;
  return out.set(v.x * s, v.y * s, v.z * s, Math.cos(half));
}

// Hemisphere-tracked spherical interpolation preventing +-180 deg flip pops
function quatSlerpVia(q, p, dTrack, alpha, out) {
  _qDiff.copy(q).invert().premultiply(p);
  quatAbsInPlace(_qDiff);
  if (dTrack.dot(_qDiff) < 0) {
    _qDiff.set(-_qDiff.x, -_qDiff.y, -_qDiff.z, -_qDiff.w);
  }
  dTrack.copy(_qDiff);

  quatToScaledAngleAxisRaw(_qDiff, _vAxis).multiplyScalar(alpha);
  quatFromScaledAngleAxis(_vAxis, _qStep);
  return out.copy(_qStep).multiply(q).normalize();
}

function maxMag(v, eps = 1e-4) {
  return v >= 0 ? Math.max(v, eps) : Math.min(v, -eps);
}

/**
 * Allocation-free Dead Blending post-pass (Holden 2023 / UE 5.3+):
 * - Continuously tracks displayed pose angular & linear velocities so rapid
 *   re-interruptions (sprint -> vault -> ragdoll -> climb) never pop or lose momentum
 * - Uses automatic per-DOF decay half-life heuristic:
 *     h_k = clamp(0.3 * delta_k / maxMag(v_k, eps), 0.1, 1.0)
 * - Uses hemisphere-tracked quaternion slerp (quatSlerpVia)
 * - Strictly blends quaternions on limb bones (hips position only -> P0-1 safe!)
 */
export class SkeletonDeadBlender {
  constructor(bonesDict) {
    this.bones = [];
    this.hipIndex = -1;
    for (const [name, bone] of Object.entries(bonesDict)) {
      if (name === 'hips' || name === 'pelvis') this.hipIndex = this.bones.length;
      this.bones.push(bone);
    }

    const n = this.bones.length;
    this.count = n;
    this.prevRot = new Array(n);
    this.dispAng = new Array(n);
    this.extRot = new Array(n);
    this.extAng = new Array(n);
    this.dTrack = new Array(n);

    for (let i = 0; i < n; i++) {
      this.prevRot[i] = this.bones[i].quaternion.clone();
      this.dispAng[i] = new THREE.Vector3();
      this.extRot[i] = this.bones[i].quaternion.clone();
      this.extAng[i] = new THREE.Vector3();
      this.dTrack[i] = new THREE.Quaternion();
    }

    this.prevHipPos = this.hipIndex >= 0 ? this.bones[this.hipIndex].position.clone() : new THREE.Vector3();
    this.dispHipVel = new THREE.Vector3();
    this.extHipPos = new THREE.Vector3();
    this.extHipVel = new THREE.Vector3();

    this.elapsed = 999;
    this.blendTime = 0.22;
    this.initialized = false;
  }

  reset() {
    for (let i = 0; i < this.count; i++) {
      this.prevRot[i].copy(this.bones[i].quaternion);
      this.dispAng[i].set(0, 0, 0);
      this.extRot[i].copy(this.bones[i].quaternion);
      this.extAng[i].set(0, 0, 0);
      this.dTrack[i].identity();
    }
    if (this.hipIndex >= 0) {
      this.prevHipPos.copy(this.bones[this.hipIndex].position);
      this.extHipPos.copy(this.prevHipPos);
    }
    this.dispHipVel.set(0, 0, 0);
    this.extHipVel.set(0, 0, 0);
    this.elapsed = 999;
    this.initialized = false;
  }

  /**
   * Call immediately when switching states so outgoing displayed pose & momentum
   * extrapolate smoothly into the new state without snaps or pops.
   */
  triggerTransition(blendTime = 0.22) {
    this.blendTime = Math.max(blendTime, 1e-4);
    this.elapsed = 0;
    for (let i = 0; i < this.count; i++) {
      this.extRot[i].copy(this.bones[i].quaternion);
      this.extAng[i].copy(this.dispAng[i]);
      this.dTrack[i].identity();
    }
    if (this.hipIndex >= 0) {
      this.extHipPos.copy(this.bones[this.hipIndex].position);
      this.extHipVel.copy(this.dispHipVel);
    }
  }

  /**
   * Call strictly AFTER pose/IK evaluation for the frame.
   */
  update(dt) {
    const safeDt = Math.max(dt, 1e-5);
    const bones = this.bones;

    if (!this.initialized) {
      for (let i = 0; i < this.count; i++) {
        this.prevRot[i].copy(bones[i].quaternion);
      }
      if (this.hipIndex >= 0) {
        this.prevHipPos.copy(bones[this.hipIndex].position);
      }
      this.initialized = true;
      return;
    }

    if (this.elapsed < this.blendTime) {
      this.elapsed += safeDt;
      const alpha = smootherstep(clamp(this.elapsed / this.blendTime, 0, 1));

      // Extrapolate hips position using UE 5.3 per-axis decay half-life heuristic
      if (this.hipIndex >= 0) {
        const hp = bones[this.hipIndex].position;
        const hdx = hp.x - this.extHipPos.x;
        const hdy = hp.y - this.extHipPos.y;
        const hdz = hp.z - this.extHipPos.z;
        const hx = clamp(0.3 * (hdx / maxMag(this.extHipVel.x)), 0.1, 1.0);
        const hy = clamp(0.3 * (hdy / maxMag(this.extHipVel.y)), 0.1, 1.0);
        const hz = clamp(0.3 * (hdz / maxMag(this.extHipVel.z)), 0.1, 1.0);
        this.extHipVel.x *= fastNegExp((LN2 * safeDt) / hx);
        this.extHipVel.y *= fastNegExp((LN2 * safeDt) / hy);
        this.extHipVel.z *= fastNegExp((LN2 * safeDt) / hz);
        this.extHipPos.addScaledVector(this.extHipVel, safeDt);
        hp.lerpVectors(this.extHipPos, hp, alpha);
      }

      // Extrapolate all bone rotations with per-axis decay half-life + hemisphere-tracked slerp
      for (let i = 0; i < this.count; i++) {
        const destQ = bones[i].quaternion;
        _qDiff.copy(this.extRot[i]).invert().premultiply(destQ);
        quatAbsInPlace(_qDiff);
        quatToScaledAngleAxisRaw(_qDiff, _vAxis);

        const ea = this.extAng[i];
        const hwx = clamp(0.3 * (_vAxis.x / maxMag(ea.x)), 0.1, 1.0);
        const hwy = clamp(0.3 * (_vAxis.y / maxMag(ea.y)), 0.1, 1.0);
        const hwz = clamp(0.3 * (_vAxis.z / maxMag(ea.z)), 0.1, 1.0);
        ea.x *= fastNegExp((LN2 * safeDt) / hwx);
        ea.y *= fastNegExp((LN2 * safeDt) / hwy);
        ea.z *= fastNegExp((LN2 * safeDt) / hwz);

        _vAxis.copy(ea).multiplyScalar(safeDt);
        quatFromScaledAngleAxis(_vAxis, _qStep);
        this.extRot[i].premultiply(_qStep).normalize();

        quatSlerpVia(this.extRot[i], destQ, this.dTrack[i], alpha, destQ);
      }
    }

    // Track displayed pose velocities (shortest path) for seamless re-interruption on any future frame
    const invDt = 1.0 / safeDt;
    for (let i = 0; i < this.count; i++) {
      const curQ = bones[i].quaternion;
      _qDiff.copy(this.prevRot[i]).invert().premultiply(curQ);
      quatAbsInPlace(_qDiff);
      quatToScaledAngleAxisRaw(_qDiff, this.dispAng[i]).multiplyScalar(invDt);
      this.prevRot[i].copy(curQ);
    }
    if (this.hipIndex >= 0) {
      const hp = bones[this.hipIndex].position;
      this.dispHipVel.subVectors(hp, this.prevHipPos).multiplyScalar(invDt);
      this.prevHipPos.copy(hp);
    }
  }
}
