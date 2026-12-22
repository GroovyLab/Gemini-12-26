import * as THREE from 'three';
import { clamp } from '../core/springs.js';

const _toTarget = new THREE.Vector3();
const _dir = new THREE.Vector3();
const _poleOrtho = new THREE.Vector3();
const _side = new THREE.Vector3();
const _boneY = new THREE.Vector3();
const _boneX = new THREE.Vector3();
const _boneZ = new THREE.Vector3();
const _basis = new THREE.Matrix4();

/**
 * Smoothly compresses reach beyond `softRatio` of max limb length
 * so IK knees never pop violently into full straight lock.
 */
function softClampReach(rawDist, maxLen, softRatio = 0.968) {
  const softStart = maxLen * softRatio;
  if (rawDist <= softStart) return rawDist;
  const maxReach = maxLen * 0.995;
  const span = maxReach - softStart;
  const excess = rawDist - softStart;
  return softStart + span * (1 - Math.exp(-excess / (span * 0.72)));
}

/**
 * Analytical law-of-cosines 2-bone IK solver for limbs hanging along local -Y,
 * with forward bend pole aligned to local +Z.
 *
 * Writes world-space kneePos, clampedAnklePos, upperQuat, and lowerQuat.
 */
export function solveTwoBoneIK(
  hipPos,
  targetAnklePos,
  upperLen,
  lowerLen,
  poleForward,
  outKneePos,
  outUpperQuat,
  outLowerQuat,
  outClampedTarget
) {
  _toTarget.subVectors(targetAnklePos, hipPos);
  const rawDist = _toTarget.length();
  const minDist = Math.abs(upperLen - lowerLen) + 0.04;
  const maxLen = upperLen + lowerLen;

  const dist = clamp(softClampReach(rawDist, maxLen), minDist, maxLen * 0.995);
  if (rawDist > 1e-5) {
    _dir.copy(_toTarget).divideScalar(rawDist);
  } else {
    _dir.set(0, -1, 0);
  }

  outClampedTarget.copy(hipPos).addScaledVector(_dir, dist);

  // Project pole direction onto plane perpendicular to hip->ankle line
  const poleDot = poleForward.dot(_dir);
  _poleOrtho.copy(poleForward).addScaledVector(_dir, -poleDot);
  if (_poleOrtho.lengthSq() < 1e-6) {
    _poleOrtho.set(0, 0, 1).addScaledVector(_dir, -_dir.z);
    if (_poleOrtho.lengthSq() < 1e-6) {
      _poleOrtho.set(1, 0, 0).addScaledVector(_dir, -_dir.x);
    }
  }
  _poleOrtho.normalize();

  // Law of cosines for distance along _dir and bend offset along _poleOrtho
  const cosAngle = clamp(
    (upperLen * upperLen + dist * dist - lowerLen * lowerLen) / (2 * upperLen * dist),
    -1,
    1
  );
  const along = upperLen * cosAngle;
  const bend = upperLen * Math.sqrt(Math.max(0, 1 - cosAngle * cosAngle));

  outKneePos
    .copy(hipPos)
    .addScaledVector(_dir, along)
    .addScaledVector(_poleOrtho, bend);

  // Side axis (+X = left when facing +Z and up is +Y): up × forward = left
  _side.crossVectors(_dir, _poleOrtho).normalize(); // (_dir is down, so down × fwd = right, negate)
  _side.negate();

  // Upper bone orientation (local -Y points hip -> knee, local +Z points knee-forward)
  _boneY.subVectors(hipPos, outKneePos).normalize();
  _boneX.copy(_side).normalize();
  _boneZ.crossVectors(_boneX, _boneY).normalize();
  _boneX.crossVectors(_boneY, _boneZ).normalize();
  _basis.makeBasis(_boneX, _boneY, _boneZ);
  outUpperQuat.setFromRotationMatrix(_basis);

  // Lower bone orientation (local -Y points knee -> clampedAnkle)
  _boneY.subVectors(outKneePos, outClampedTarget).normalize();
  _boneX.copy(_side).normalize();
  _boneZ.crossVectors(_boneX, _boneY).normalize();
  _boneX.crossVectors(_boneY, _boneZ).normalize();
  _basis.makeBasis(_boneX, _boneY, _boneZ);
  outLowerQuat.setFromRotationMatrix(_basis);
}
