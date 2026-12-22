import * as THREE from 'three';

// Zero-allocation scratch objects (Daniel Holden analytical two-bone IK, PDF p.16–18)
const _a = new THREE.Vector3();
const _b = new THREE.Vector3();
const _c = new THREE.Vector3();
const _ab = new THREE.Vector3();
const _cb = new THREE.Vector3();
const _ac = new THREE.Vector3();
const _at = new THREE.Vector3();
const _axisDwn = new THREE.Vector3();
const _axisFwd = new THREE.Vector3();
const _axisRot = new THREE.Vector3();
const _axisSwing = new THREE.Vector3();
const _sideWorld = new THREE.Vector3();
const _localAxis = new THREE.Vector3();
const _qHipWorld = new THREE.Quaternion();
const _qKneeWorld = new THREE.Quaternion();
const _qInv = new THREE.Quaternion();
const _r0 = new THREE.Quaternion();
const _r1 = new THREE.Quaternion();
const _r2 = new THREE.Quaternion();

function safeAcos(v) {
  return Math.acos(Math.max(-1.0, Math.min(1.0, v)));
}

/**
 * Closed-form Analytical Two-Bone IK with Exponential Soft-Extension Clamp
 * & Stable Anatomical Hinge Axis (Daniel Holden / PDF p.16–18).
 * Operates strictly via local quaternion rotations — ZERO bone translation edits.
 */
export function solveAnalyticalTwoBoneIK(
  hipBone,
  kneeBone,
  ankleBone,
  targetWorldPos,
  kneeLocalSideAxis,
  weight = 1.0,
  softening = 0.008
) {
  if (!hipBone || !kneeBone || !ankleBone || weight <= 1e-4) return;

  hipBone.updateWorldMatrix(true, false);
  kneeBone.updateWorldMatrix(true, false);
  ankleBone.updateWorldMatrix(true, false);

  _a.setFromMatrixPosition(hipBone.matrixWorld);
  _b.setFromMatrixPosition(kneeBone.matrixWorld);
  _c.setFromMatrixPosition(ankleBone.matrixWorld);

  hipBone.getWorldQuaternion(_qHipWorld);
  kneeBone.getWorldQuaternion(_qKneeWorld);

  const lab = _ab.subVectors(_b, _a).length();
  const lcb = _cb.subVectors(_b, _c).length();
  const maxExt = lab + lcb - 1e-4;
  if (maxExt < 1e-3) return;

  // Exponential soft-extension clamp eliminates knee/elbow pop snaps
  _at.subVectors(targetWorldPos, _a);
  let targetDist = _at.length();
  if (targetDist < 1e-4) return;

  if (targetDist > maxExt - softening) {
    const excess = Math.max(targetDist - maxExt + softening, 0.0);
    const sat = 1.0 - Math.exp(-excess / Math.max(softening, 1e-5));
    targetDist = maxExt - softening + softening * sat;
  }
  const lat = Math.max(0.08 * maxExt, Math.min(targetDist, maxExt));

  _ac.subVectors(_c, _a).normalize();
  _ab.subVectors(_b, _a).normalize();
  _cb.subVectors(_c, _b).normalize();
  _at.normalize();

  // Current interior angles
  const acAb0 = safeAcos(_ac.dot(_ab));
  const baBc0 = safeAcos(-_ab.dot(_cb));
  const acAt0 = safeAcos(_ac.dot(_at));

  // Desired interior angles via Law of Cosines
  const acAb1 = safeAcos((lcb * lcb - lab * lab - lat * lat) / (-2.0 * lab * lat));
  const baBc1 = safeAcos((lat * lat - lab * lab - lcb * lcb) / (-2.0 * lab * lcb));

  // Stable hinge bending axis from knee's transformed anatomical side vector
  _sideWorld.copy(kneeLocalSideAxis).applyQuaternion(_qKneeWorld).normalize();
  _axisDwn.copy(_ac);
  _axisFwd.crossVectors(_axisDwn, _sideWorld);
  if (_axisFwd.lengthSq() < 1e-8) return;
  _axisFwd.normalize();
  _axisRot.crossVectors(_axisDwn, _axisFwd).normalize();

  // Step 1: Bend upper & lower bones to match target chain length
  _qInv.copy(_qHipWorld).invert();
  _localAxis.copy(_axisRot).applyQuaternion(_qInv).normalize();
  _r0.setFromAxisAngle(_localAxis, (acAb1 - acAb0) * weight);

  _qInv.copy(_qKneeWorld).invert();
  _localAxis.copy(_axisRot).applyQuaternion(_qInv).normalize();
  _r1.setFromAxisAngle(_localAxis, (baBc1 - baBc0) * weight);

  // Step 2: Swing upper bone to align ankle toward target
  _axisSwing.crossVectors(_ac, _at);
  if (_axisSwing.lengthSq() > 1e-8) {
    _axisSwing.normalize();
    _qInv.copy(_qHipWorld).invert();
    _localAxis.copy(_axisSwing).applyQuaternion(_qInv).normalize();
    _r2.setFromAxisAngle(_localAxis, acAt0 * weight);
  } else {
    _r2.identity();
  }

  // Apply premultiplied-equivalent local delta (note r0 then r2 in local hip frame)
  hipBone.quaternion.multiply(_r0).multiply(_r2).normalize();
  kneeBone.quaternion.multiply(_r1).normalize();
  hipBone.updateWorldMatrix(false, true);
}

/**
 * Aligns a bone's local forward/up vector toward a world direction by a blend weight.
 */
const _boneWPos = new THREE.Vector3();
const _boneWQuat = new THREE.Quaternion();
const _parentWQuat = new THREE.Quaternion();
const _curDir = new THREE.Vector3();
const _alignQ = new THREE.Quaternion();
const _newWQuat = new THREE.Quaternion();

export function orientBoneTowardNormal(bone, localUpDir, targetNormal, weight = 1.0) {
  if (!bone || weight <= 1e-4) return;
  bone.updateWorldMatrix(true, false);
  bone.getWorldQuaternion(_boneWQuat);
  _curDir.copy(localUpDir).applyQuaternion(_boneWQuat).normalize();
  _alignQ.setFromUnitVectors(_curDir, targetNormal);
  _newWQuat.copy(_boneWQuat).premultiply(_alignQ);
  _boneWQuat.slerp(_newWQuat, weight);
  if (bone.parent) {
    bone.parent.getWorldQuaternion(_parentWQuat).invert();
    bone.quaternion.copy(_parentWQuat).multiply(_boneWQuat).normalize();
  } else {
    bone.quaternion.copy(_boneWQuat).normalize();
  }
  bone.updateWorldMatrix(false, true);
}

/**
 * Helper to fetch a bone's world position with zero allocation.
 */
export function getBoneWorldPos(bone, out = _boneWPos) {
  bone.updateWorldMatrix(true, false);
  return out.setFromMatrixPosition(bone.matrixWorld);
}
