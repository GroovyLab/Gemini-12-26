import * as THREE from 'three';
import { GLTFLoader } from 'three/examples/jsm/loaders/GLTFLoader.js';
import { SkeletonDeadBlender } from './DeadBlender.js';
import { PhysicsRagdoll } from './PhysicsRagdoll.js';
import { solveAnalyticalTwoBoneIK, orientBoneTowardNormal } from './HumanIK.js';
import { SpringScalar, clamp, expDamp, lerp, smoothstep } from '../core/springs.js';
import { LOCOMOTION_CONFIG } from './rigConfig.js';
import { isLedgeTraversalMode } from './LocomotionState.js';

// Verified GLB left-foot-forward peak phase offsets relative to Walk_Loop (0.00)
const GAIT_CLIPS = {
  idle:   { name: 'Idle_Loop',    offset: 0.00, dur: 2.50, speed: 0.00 },
  walk:   { name: 'Walk_Loop',    offset: 0.00, dur: 1.33, speed: 1.65 },
  jog:    { name: 'Jog_Fwd_Loop', offset: 0.05, dur: 0.93, speed: 4.85 },
  sprint: { name: 'Sprint_Loop',  offset: 0.15, dur: 0.67, speed: 6.80 },
};

const SIDE_AXIS_X = new THREE.Vector3(1, 0, 0);
const LOCAL_FOOT_UP = new THREE.Vector3(0, 1, 0);
const _targetW = new THREE.Vector3();
const _footLPos = new THREE.Vector3();
const _footRPos = new THREE.Vector3();
const _ballLPos = new THREE.Vector3();
const _ballRPos = new THREE.Vector3();
const _surfNorm = new THREE.Vector3();
const _eulerAdd = new THREE.Euler(0, 0, 0, 'YXZ');
const _qAdd = new THREE.Quaternion();
const _qTmp = new THREE.Quaternion();
const _vTmp = new THREE.Vector3();
const _vWallN = new THREE.Vector3();
const _vWorldVel = new THREE.Vector3();
const _yAxis = new THREE.Vector3(0, 1, 0);

function createContactShadow() {
  const canvas = document.createElement('canvas');
  canvas.width = 128;
  canvas.height = 128;
  const ctx = canvas.getContext('2d');
  const g = ctx.createRadialGradient(64, 64, 6, 64, 64, 60);
  g.addColorStop(0, 'rgba(15, 20, 28, 0.52)');
  g.addColorStop(0.55, 'rgba(15, 20, 28, 0.18)');
  g.addColorStop(1, 'rgba(15, 20, 28, 0.0)');
  ctx.fillStyle = g;
  ctx.fillRect(0, 0, 128, 128);
  const tex = new THREE.CanvasTexture(canvas);
  const mat = new THREE.MeshBasicMaterial({
    map: tex,
    transparent: true,
    depthWrite: false,
    opacity: 0.9,
  });
  const mesh = new THREE.Mesh(new THREE.PlaneGeometry(1.05, 1.05), mat);
  mesh.rotation.x = -Math.PI * 0.5;
  mesh.position.y = 0.008;
  mesh.renderOrder = 1;
  return mesh;
}

/**
 * Production hybrid character animator (PDF architecture):
 * - Sculpted CC0 65-bone humanoid SkinnedMesh (Quaternius UAL1 + UAL2, neutral matte grey clay)
 * - Tier 1: Phase-locked continuous Idle/Walk/Jog/Sprint blend space
 * - Tier 2: SkeletonDeadBlender (Holden 2023) for pop-free parkour interrupts
 * - Real articulated Rapier3D WASM ragdoll (colliding with every box/ramp/wall/floor)
 *   blending smoothly into artist-authored LayToIdle get-up or ClimbUp_1m!
 * - Post-pose analytical two-bone IK for ground-slope feet and vault/ledge hand locks.
 */
export class HumanAnimator {
  constructor() {
    this.root = new THREE.Group();
    this.root.name = 'CharacterRoot';
    this.modelRoot = null;
    this.contactShadow = createContactShadow();
    this.root.add(this.contactShadow);

    this.bones = {};
    this.boneList = [];
    this.mixer = null;
    this.actions = {};
    this.clips = {};
    this.deadBlender = null;
    this.ragdoll = new PhysicsRagdoll();
    this.ready = false;

    this.onDustEvent = null;
    this.gaitPhase = 0;
    this.lastStepSign = 0;
    this._lastMode = 'idle';
    this._activeClipName = 'Idle_Loop';
    this._ragdollActiveLast = false;
    this._landClipTimer = 0;
    this._rollPlaying = false;
    this._useNinjaAir = false;
    this._ragdollSnapQuat = {};
    this._ragdollSnapPos = new THREE.Vector3();

    this.pelvisDropSpring = new SpringScalar(0);
    this.leanPitchSpring = new SpringScalar(0);
    this.leanRollSpring = new SpringScalar(0);
    this.headYawSpring = new SpringScalar(0);
    this.landDipSpring = new SpringScalar(0);
    this.footDebug = {
      left: { world: new THREE.Vector3(), target: new THREE.Vector3(), swinging: false, contact: 1 },
      right: { world: new THREE.Vector3(), target: new THREE.Vector3(), swinging: false, contact: 1 },
    };

    // Compatible material slots if inspector or lighting helpers inspect them
    this.bodyMaterial = new THREE.MeshStandardMaterial({
      color: 0x9fa5ae,
      roughness: 0.56,
      metalness: 0.06,
    });
    this.jointMaterial = new THREE.MeshStandardMaterial({
      color: 0x626973,
      roughness: 0.62,
      metalness: 0.12,
    });
  }

  async load(level) {
    const loader = new GLTFLoader();
    const url = `${import.meta.env.BASE_URL}models/parkour_mannequin.glb`;
    const [gltf] = await Promise.all([
      loader.loadAsync(url),
      this.ragdoll.init(level),
    ]);

    this.modelRoot = gltf.scene;
    this.root.add(this.modelRoot);

    this.modelRoot.traverse((obj) => {
      if (obj.isBone) {
        this.bones[obj.name] = obj;
        this.boneList.push(obj);
      }
      if (obj.isSkinnedMesh) {
        obj.castShadow = true;
        obj.receiveShadow = true;
        // PDF p.2: never cull player SkinnedMesh during dives, vaults, rolls, or ragdolls
        obj.frustumCulled = false;
        const matName = obj.material && obj.material.name ? obj.material.name : '';
        obj.material = matName.includes('Joint') ? this.jointMaterial : this.bodyMaterial;
      }
    });

    this.mixer = new THREE.AnimationMixer(this.modelRoot);
    for (let i = 0; i < gltf.animations.length; i++) {
      const clip = gltf.animations[i];
      this.clips[clip.name] = clip;
      const act = this.mixer.clipAction(clip);
      act.enabled = true;
      act.setEffectiveWeight(0);
      if (
        clip.name.endsWith('_Loop') ||
        clip.name === 'Push_Loop' ||
        clip.name === 'Slide_Loop'
      ) {
        act.setLoop(THREE.LoopRepeat, Infinity);
      } else {
        act.setLoop(THREE.LoopOnce, 1);
        act.clampWhenFinished = true;
      }
      act.play();
      this.actions[clip.name] = act;
    }

    // Seed idle pose cleanly before creating DeadBlender
    this.actions.Idle_Loop.setEffectiveWeight(1);
    this.mixer.update(0.016);
    this.root.updateMatrixWorld(true);

    // DeadBlender operates directly on our bone dictionary
    this.deadBlender = new SkeletonDeadBlender(this.bones);
    this.ready = true;
  }

  reset(x = 0, z = 0, yaw = 0, y = 0) {
    this.ragdoll.deactivate();
    this._ragdollActiveLast = false;
    this.root.position.set(x, y, z);
    this.root.quaternion.setFromAxisAngle(_yAxis, yaw);
    this.gaitPhase = 0;
    this.lastStepSign = 0;
    this._lastMode = 'idle';
    this._activeClipName = 'Idle_Loop';
    this._landClipTimer = 0;
    this._rollPlaying = false;
    this._useNinjaAir = false;
    this.pelvisDropSpring.reset(0);
    this.leanPitchSpring.reset(0);
    this.leanRollSpring.reset(0);
    this.headYawSpring.reset(0);
    this.landDipSpring.reset(0);
    if (this.deadBlender) this.deadBlender.reset();
    if (this.mixer) {
      this._setExclusiveClip('Idle_Loop', 0);
      this.mixer.update(0.001);
    }
  }

  _emitDust(x, y, z, count, intensity, dirX = 0, dirZ = 0) {
    if (this.onDustEvent) {
      this.onDustEvent(x, y, z, count, intensity, dirX, dirZ);
    }
  }

  _zeroAllWeights() {
    for (const k in this.actions) {
      this.actions[k].setEffectiveWeight(0);
    }
  }

  _setExclusiveClip(name, timeSec = null, speed = 1.0) {
    const act = this.actions[name];
    if (!act) return null;
    this._zeroAllWeights();
    act.setEffectiveWeight(1);
    act.setEffectiveTimeScale(speed);
    if (timeSec !== null) {
      act.time = timeSec;
    }
    this._activeClipName = name;
    return act;
  }

  _triggerBlend(durationSec = 0.18) {
    if (this.deadBlender) {
      this.deadBlender.triggerTransition(durationSec);
    }
  }

  /**
   * Captures current bone orientations in world space right before leaving ragdoll,
   * moves CharacterRoot to pelvis floor projection, and re-projects bones into the new
   * local frame so DeadBlender starts with ZERO pop or 180° flip!
   */
  _exitRagdollSeamless(loco, level) {
    const pWorld = this.ragdoll.pelvisWorldPos;
    const fy = level ? level.getGroundHeightAt(pWorld.x, pWorld.z, Math.max(0.5, pWorld.y + 0.5), 0.5, 0.05) : 0;
    const newYaw = this.ragdoll.getFacingYaw();

    // 1. Snapshot exact world-space bone quaternions & pelvis position
    this.root.updateMatrixWorld(true);
    for (let i = 0; i < this.boneList.length; i++) {
      const b = this.boneList[i];
      if (!this._ragdollSnapQuat[b.name]) this._ragdollSnapQuat[b.name] = new THREE.Quaternion();
      b.getWorldQuaternion(this._ragdollSnapQuat[b.name]);
    }
    this.bones.pelvis.getWorldPosition(this._ragdollSnapPos);

    // 2. Relocate simulation capsule & visual root (preserve ledge hang offset if transitioning into climb!)
    const intoClimb = loco.locoMode !== 'getup';
    if (!intoClimb) {
      loco.position.x = pWorld.x;
      loco.position.z = pWorld.z;
      loco.position.y = fy;
      loco.groundHeight = fy;
      loco.yawSpring.reset(newYaw);
      loco._syncPlanarYaw(newYaw);
      loco.quaternion.setFromAxisAngle(_yAxis, newYaw);
    }

    this.root.position.set(loco.position.x, loco.position.y, loco.position.z);
    this.root.quaternion.copy(loco.quaternion);
    this.root.updateMatrixWorld(true);

    // 3. Re-express captured world pose in new root frame & seed DeadBlender
    if (this.bones.pelvis.parent) {
      this.bones.pelvis.parent.worldToLocal(_vTmp.copy(this._ragdollSnapPos));
      this.bones.pelvis.position.copy(_vTmp);
    }
    for (let i = 0; i < this.boneList.length; i++) {
      const b = this.boneList[i];
      if (b.parent) {
        b.parent.updateWorldMatrix(true, false);
        b.parent.getWorldQuaternion(_qTmp).invert();
        b.quaternion.copy(_qTmp).multiply(this._ragdollSnapQuat[b.name]).normalize();
      }
      b.updateWorldMatrix(false, true);
    }

    this.ragdoll.deactivate();
    this._ragdollActiveLast = false;
    this._triggerBlend(0.28);
  }

  _updateLocomotionBlendSpace(dt, loco) {
    const spd = loco.speed;
    const wWalk = clamp(smoothstep(0.08, 0.9, spd) * (1 - smoothstep(1.9, 3.6, spd)), 0, 1);
    const wJog = clamp(smoothstep(1.8, 3.8, spd) * (1 - smoothstep(4.9, 6.3, spd)), 0, 1);
    const wSprint = clamp(smoothstep(4.8, 6.5, spd), 0, 1);
    const moveRaw = wWalk + wJog + wSprint;
    const wIdle = clamp(1 - smoothstep(0.05, 0.85, spd), 0, 1);
    const total = wIdle + moveRaw || 1;

    const nwI = wIdle / total;
    const nwW = wWalk / total;
    const nwJ = wJog / total;
    const nwS = wSprint / total;

    // Shared normalized phase across all moving loops (PDF Tier 1: zero gait scissor!)
    const moveSum = nwW + nwJ + nwS;
    if (moveSum > 1e-4) {
      const compDur = (nwW * GAIT_CLIPS.walk.dur + nwJ * GAIT_CLIPS.jog.dur + nwS * GAIT_CLIPS.sprint.dur) / moveSum;
      const refSpd = (nwW * GAIT_CLIPS.walk.speed + nwJ * GAIT_CLIPS.jog.speed + nwS * GAIT_CLIPS.sprint.speed) / moveSum;
      const speedScale = clamp(spd / Math.max(0.45, refSpd), 0.72, 1.28);
      this.gaitPhase = (this.gaitPhase + (dt / compDur) * speedScale) % 1;

      // Subtle sprint footfall dust right at left/right contact peaks
      const curSign = this.gaitPhase < 0.5 ? 1 : -1;
      if (curSign !== this.lastStepSign && spd > 4.4 && loco.isGrounded) {
        this.lastStepSign = curSign;
        const footBone = curSign === 1 ? this.bones.ball_l : this.bones.ball_r;
        if (footBone) {
          footBone.getWorldPosition(_vTmp);
          const fwdX = Math.sin(loco.yawSpring.value);
          const fwdZ = Math.cos(loco.yawSpring.value);
          this._emitDust(_vTmp.x, loco.groundHeight, _vTmp.z, 2, clamp((spd - 4.0) / 3.0, 0.2, 0.7), -fwdX * 0.4, -fwdZ * 0.4);
        }
      }
    }

    this._zeroAllWeights();
    this.actions.Idle_Loop.setEffectiveWeight(nwI);
    this.actions.Idle_Loop.setEffectiveTimeScale(1);

    const applyPhaseClip = (cfg, w) => {
      const act = this.actions[cfg.name];
      if (!act) return;
      act.setEffectiveWeight(w);
      act.setEffectiveTimeScale(0); // Driven directly by shared phase phi
      act.time = ((this.gaitPhase - cfg.offset + 1) % 1) * cfg.dur;
    };
    applyPhaseClip(GAIT_CLIPS.walk, nwW);
    applyPhaseClip(GAIT_CLIPS.jog, nwJ);
    applyPhaseClip(GAIT_CLIPS.sprint, nwS);
    this._activeClipName = nwS > 0.5 ? 'Sprint_Loop' : nwJ > 0.4 ? 'Jog_Fwd_Loop' : nwW > 0.2 ? 'Walk_Loop' : 'Idle_Loop';
  }

  _applyAdditiveTorsoPolish(dt, loco) {
    const yawRate = loco.yawRate || 0;
    const fwdX = Math.sin(loco.yawSpring.value);
    const fwdZ = Math.cos(loco.yawSpring.value);
    const fwdAccel = loco.acceleration.x * fwdX + loco.acceleration.z * fwdZ;

    const targetRoll = loco.locoMode === 'wallRun' && loco.wallRun
      ? loco.wallRun.wallSide * -0.26
      : clamp(-yawRate * loco.speed * 0.016, -0.21, 0.21);
    const targetPitch = loco.locoMode === 'slide'
      ? 0
      : clamp(fwdAccel * 0.010 + (loco.driveSprintTimer > 0 ? 0.16 : 0) + this.landDipSpring.value * -0.8, -0.18, 0.26);
    const targetHeadYaw = clamp(loco.headLeadYaw || 0, -0.55, 0.55);

    const bank = this.leanRollSpring.step(targetRoll, 0.11, dt);
    const pitch = this.leanPitchSpring.step(targetPitch, 0.12, dt);
    const hYaw = this.headYawSpring.step(targetHeadYaw, 0.08, dt);

    const sp1 = this.bones.spine_01;
    const sp2 = this.bones.spine_02;
    const hd = this.bones.Head;
    if (sp1 && (Math.abs(bank) > 0.002 || Math.abs(pitch) > 0.002)) {
      _eulerAdd.set(pitch * 0.55, 0, bank * 0.55, 'YXZ');
      _qAdd.setFromEuler(_eulerAdd);
      sp1.quaternion.multiply(_qAdd).normalize();
    }
    if (sp2 && (Math.abs(bank) > 0.002 || Math.abs(pitch) > 0.002)) {
      _eulerAdd.set(pitch * 0.45, 0, bank * 0.45, 'YXZ');
      _qAdd.setFromEuler(_eulerAdd);
      sp2.quaternion.multiply(_qAdd).normalize();
    }
    if (hd && Math.abs(hYaw) > 0.002) {
      _eulerAdd.set(0, hYaw * 0.65, -bank * 0.35, 'YXZ');
      _qAdd.setFromEuler(_eulerAdd);
      hd.quaternion.multiply(_qAdd).normalize();
    }
  }

  /**
   * Post-pose terrain foot grounding using Holden's analytical two-bone IK (PDF p.16–18).
   * Keeps planted feet aligned seamlessly onto slopes/ramps/curbs with smooth pelvis drop.
   */
  _applyGroundFootIK(dt, loco, level) {
    if (!level || !loco.isGrounded || loco.locoMode === 'slide' || this._rollPlaying) {
      this.pelvisDropSpring.step(0, 0.10, dt);
      return;
    }

    this.root.updateMatrixWorld(true);
    const fL = this.bones.foot_l;
    const fR = this.bones.foot_r;
    const bL = this.bones.ball_l;
    const bR = this.bones.ball_r;
    if (!fL || !fR || !bL || !bR) return;

    fL.getWorldPosition(_footLPos);
    fR.getWorldPosition(_footRPos);
    bL.getWorldPosition(_ballLPos);
    bR.getWorldPosition(_ballRPos);

    const refY = loco.position.y + (loco.autoStepActive ? 0.55 : 0.28);
    const infoL = level.getGroundInfoAt(_ballLPos.x, _ballLPos.z, refY, 0.45, 0.02);
    const infoR = level.getGroundInfoAt(_ballRPos.x, _ballRPos.z, refY, 0.45, 0.02);

    const offL = infoL.height - loco.groundHeight;
    const offR = infoR.height - loco.groundHeight;

    // Only engage strong grounding adjustment when standing/walking on uneven geometry/ramps
    const onSlope = Math.abs(infoL.ny) < 0.99 || Math.abs(infoR.ny) < 0.99 || Math.abs(offL) > 0.02 || Math.abs(offR) > 0.02;
    if (!onSlope) {
      this.pelvisDropSpring.step(0, 0.10, dt);
      return;
    }

    const lowestOff = clamp(Math.min(offL, offR), -0.22, 0.02);
    const drop = this.pelvisDropSpring.step(lowestOff, 0.06, dt);
    this.bones.pelvis.position.z += drop; // NOTE: pelvis local Z is world Y inside rotated root!
    this.root.updateMatrixWorld(true);

    const ikW = clamp(1 - smoothstep(4.2, 6.8, loco.speed) * 0.45, 0.45, 1.0);
    if (Math.abs(offL) > 0.015 && _ballLPos.y < infoL.height + 0.09) {
      _targetW.set(_footLPos.x, Math.max(_footLPos.y, infoL.height + 0.09), _footLPos.z);
      solveAnalyticalTwoBoneIK(this.bones.thigh_l, this.bones.calf_l, fL, _targetW, SIDE_AXIS_X, ikW, 0.012);
      _surfNorm.set(infoL.nx, infoL.ny, infoL.nz).normalize();
      orientBoneTowardNormal(fL, LOCAL_FOOT_UP, _surfNorm, ikW * 0.45);
    }
    if (Math.abs(offR) > 0.015 && _ballRPos.y < infoR.height + 0.09) {
      _targetW.set(_footRPos.x, Math.max(_footRPos.y, infoR.height + 0.09), _footRPos.z);
      solveAnalyticalTwoBoneIK(this.bones.thigh_r, this.bones.calf_r, fR, _targetW, SIDE_AXIS_X, ikW, 0.012);
      _surfNorm.set(infoR.nx, infoR.ny, infoR.nz).normalize();
      orientBoneTowardNormal(fR, LOCAL_FOOT_UP, _surfNorm, ikW * 0.45);
    }
  }

  /**
   * Locks one or both hands squarely onto probed vault rails or ledge lips via analytical 2-bone IK.
   */
  _applyParkourHandIK(loco, level) {
    const p = loco.parkour;
    if (!p) return;
    const leftX = -p.nz;
    const leftZ = p.nx;
    this.root.updateMatrixWorld(true);

    if (loco.locoMode === 'vault') {
      const t = clamp(loco.modeTimer / Math.max(0.01, loco.modeDuration), 0, 1);
      const isKong = p.vaultStyle === 'kong';
      const w = t < 0.12 ? smoothstep(0.0, 0.12, t) : t > 0.48 ? 1 - smoothstep(0.48, 0.64, t) : 1;
      if (w <= 0.04) return;
      if (isKong) {
        for (const [sfx, side] of [['l', 1], ['r', -1]]) {
          const hx = p.wallX - p.nx * 0.22 + leftX * (side * 0.24);
          const hz = p.wallZ - p.nz * 0.22 + leftZ * (side * 0.24);
          const surf = level ? level.sampleLedgeSurface(hx, hz, p.topY) : { y: p.topY };
          _targetW.set(hx, surf.y + 0.03, hz);
          solveAnalyticalTwoBoneIK(this.bones[`upperarm_${sfx}`], this.bones[`lowerarm_${sfx}`], this.bones[`hand_${sfx}`], _targetW, SIDE_AXIS_X, w, 0.015);
        }
      } else {
        const sfx = p.handSide === 1 ? 'l' : 'r';
        const surf = level ? level.sampleLedgeSurface(p.handAnchorX, p.handAnchorZ, p.topY) : { y: p.topY };
        _targetW.set(p.handAnchorX, surf.y + 0.03, p.handAnchorZ);
        solveAnalyticalTwoBoneIK(this.bones[`upperarm_${sfx}`], this.bones[`lowerarm_${sfx}`], this.bones[`hand_${sfx}`], _targetW, SIDE_AXIS_X, w, 0.015);
      }
    } else if (isLedgeTraversalMode(loco.locoMode)) {
      const t = clamp(loco.modeTimer / Math.max(0.01, loco.modeDuration), 0, 1);
      const w = t > 0.72 ? 1 - smoothstep(0.72, 0.90, t) : 1;
      if (w <= 0.04) return;
      for (const [sfx, side] of [['l', 1], ['r', -1]]) {
        const hx = p.wallX - p.nx * 0.10 + leftX * (side * 0.24);
        const hz = p.wallZ - p.nz * 0.10 + leftZ * (side * 0.24);
        const surf = level ? level.sampleLedgeSurface(hx, hz, p.topY) : { y: p.topY };
        _targetW.set(hx, surf.y + 0.035, hz);
        solveAnalyticalTwoBoneIK(this.bones[`upperarm_${sfx}`], this.bones[`lowerarm_${sfx}`], this.bones[`hand_${sfx}`], _targetW, SIDE_AXIS_X, w, 0.015);
      }
    }
  }

  update(dt, loco, level) {
    if (!this.ready) return;

    const mode = loco.locoMode;
    const modeChanged = mode !== this._lastMode;

    // ------------------------------------------------------------------
    // 1. REAL RAPIER3D ARTICULATED RAGDOLL MODE
    // ------------------------------------------------------------------
    if (mode === 'ragdoll' && loco.ragdoll) {
      if (!this._ragdollActiveLast) {
        const re = loco.ragdollEvent;
        _vWallN.set(loco.ragdoll.wallNx || 0, 0, loco.ragdoll.wallNz || 1);
        const hasWall = re && re.kind === 'wall';
        const velSrc = re
          ? _vWorldVel.set(
              loco.velocity.x !== 0 ? loco.velocity.x : -_vWallN.x * (re.forwardSpeed || 4.0),
              re.fallSpeed ? -Math.min(5.0, re.fallSpeed) : loco.velocity.y,
              loco.velocity.z !== 0 ? loco.velocity.z : -_vWallN.z * (re.forwardSpeed || 4.0)
            )
          : _vWorldVel.set(loco.velocity.x, loco.velocity.y, loco.velocity.z);
        const isEdge = loco.ragdoll.kind === 'edge';
        const edgePin = isEdge
          ? {
              x: loco.ragdoll.ledgeX,
              y: loco.ragdoll.topY,
              z: loco.ragdoll.ledgeZ,
              nx: loco.ragdoll.wallNx || 0,
              nz: loco.ragdoll.wallNz || 1,
            }
          : null;
        this.ragdoll.activate(this.root, this.bones, velSrc, hasWall || isEdge ? _vWallN : null, loco.ragdoll.strength || 0.7, edgePin);
        this._ragdollActiveLast = true;
        if (re) {
          this._emitDust(re.x, re.y, re.z, 8, 0.8 + re.strength * 0.7, _vWallN.x * 0.5, _vWallN.z * 0.5);
        }
      }

      // While Rapier ragdoll drives bones, root stays at world origin so pelvis maps 1:1
      this.root.position.set(0, 0, 0);
      this.root.quaternion.identity();
      this.ragdoll.step(dt, (x, z, y) => (level ? level.getGroundHeightAt(x, z, y + 0.5, 0.5, 0) : 0));
      this.ragdoll.syncToBones(this.root, this.bones);

      // Sync gameplay position softly to ragdoll pelvis so FollowCamera tracks the real body!
      const p = this.ragdoll.pelvisWorldPos;
      const fy = level ? level.getGroundHeightAt(p.x, p.z, Math.max(0.5, p.y + 0.4), 0.5, 0.05) : 0;
      loco.position.x = p.x;
      loco.position.z = p.z;
      loco.position.y = Math.max(fy, p.y - 0.12);
      loco.groundHeight = fy;
      loco.distanceToGround = Math.max(0, loco.position.y - fy);
      loco.speed = this.ragdoll.speed;
      if (loco.ragdoll) {
        loco.ragdoll.physicsSettled = this.ragdoll.settledTime >= 0.35 || this.ragdoll.elapsed >= 2.2;
      }

      this.contactShadow.position.set(p.x, fy + 0.008, p.z);
      this.contactShadow.scale.setScalar(clamp(1.25 - loco.distanceToGround * 0.18, 0.5, 1.3));
      this.contactShadow.material.opacity = clamp(0.95 - loco.distanceToGround * 0.25, 0.2, 0.92);

      this._lastMode = mode;
      return;
    }

    // Exiting Rapier ragdoll -> seamless DeadBlend straight into LayToIdle or Climb!
    if (this._ragdollActiveLast && mode !== 'ragdoll') {
      this._exitRagdollSeamless(loco, level);
    }

    // ------------------------------------------------------------------
    // 2. DETECT STATE CHANGES -> TRIGGER HOLDEN DEAD BLENDER
    // ------------------------------------------------------------------
    if (modeChanged) {
      const dur =
        mode === 'vault' || mode === 'slide' || mode === 'wallRun' ? 0.13 :
        mode === 'getup' ? 0.26 :
        mode === 'roll' ? 0.14 :
        isLedgeTraversalMode(mode) ? 0.16 :
        0.16;
      this._triggerBlend(dur);
      if (mode === 'vault') {
        const isKong = loco.parkour && loco.parkour.vaultStyle === 'kong';
        this._setExclusiveClip(isKong ? 'NinjaJump_Idle_Loop' : 'ClimbUp_1m', 0, 1.0);
        this._rollPlaying = false;
      } else if (mode === 'lowMantle' || mode === 'forearmSlam' || mode === 'midCatch' || mode === 'overheadHang') {
        this._setExclusiveClip('ClimbUp_1m', 0, 1.0);
        this._rollPlaying = false;
      } else if (mode === 'climb') {
        this._setExclusiveClip('Push_Loop', 0, 1.0);
        this._rollPlaying = false;
      } else if (mode === 'slide') {
        this._setExclusiveClip('Slide_Start', 0, 1.15);
        this._rollPlaying = false;
      } else if (mode === 'roll') {
        this._setExclusiveClip('Roll', 0, 1.35);
        this._rollPlaying = true;
      } else if (mode === 'getup') {
        this._setExclusiveClip('LayToIdle', 0, 1.25);
        this._rollPlaying = false;
      } else if (mode === 'wallRun') {
        this._setExclusiveClip('Sprint_Loop', 0, 1.15);
        this._rollPlaying = false;
      } else if (mode === 'jumpGather') {
        this._setExclusiveClip('Jump_Start', 0, 1.2);
        this._rollPlaying = false;
      } else if (mode === 'air') {
        this._useNinjaAir = this._lastMode === 'wallRun' || this._lastMode === 'vault';
        if (loco.velocity.y < 1.0) {
          this._setExclusiveClip(this._useNinjaAir ? 'NinjaJump_Idle_Loop' : 'Jump_Loop', 0, 1.0);
        } else {
          this._setExclusiveClip(this._useNinjaAir ? 'NinjaJump_Start' : 'Jump_Start', 0.16, 1.25);
        }
        this._rollPlaying = false;
      } else if (this._lastMode === 'air' && loco.isGrounded) {
        this._rollPlaying = false;
      }
      this._lastMode = mode;
    }

    // Impact / jump / land dust + land clip triggers
    if (loco.justJumped) {
      this._useNinjaAir = mode === 'wallRun';
      this._emitDust(loco.position.x, loco.groundHeight, loco.position.z, 5, 0.72, 0, 0);
    }
    if (loco.justLanded && mode !== 'roll') {
      const impact = clamp(loco.landImpactSpeed / 10.0, 0.2, 1.0);
      this.landDipSpring.velocity -= 2.8 * impact;
      this._emitDust(loco.position.x, loco.groundHeight, loco.position.z, Math.round(5 + impact * 8), 0.6 + impact * 0.9, 0, 0);
      if (loco.landVerticalSpeed >= 4.8 && loco.speed < 2.2) {
        this._triggerBlend(0.10);
        this._setExclusiveClip('Jump_Land', 0, 1.15);
        this._landClipTimer = 0.55;
      }
    }
    if (loco.parkourImpact) {
      const pi = loco.parkourImpact;
      this._emitDust(pi.x, pi.y, pi.z, 5, 0.6 + pi.strength * 0.6, pi.nx * 0.4, pi.nz * 0.4);
    }

    this.landDipSpring.step(0, 0.18, dt);
    this._landClipTimer = Math.max(0, this._landClipTimer - dt);

    // ------------------------------------------------------------------
    // 3. EVALUATE ACTIVE ARTIST-AUTHORED ANIMATION POSE
    // ------------------------------------------------------------------
    if (mode === 'vault') {
      const t = clamp(loco.modeTimer / Math.max(0.01, loco.modeDuration), 0, 1);
      const isKong = loco.parkour && loco.parkour.vaultStyle === 'kong';
      if (isKong) {
        this._setExclusiveClip('NinjaJump_Idle_Loop', t * 0.5, 0);
      } else {
        const dur = this.clips.ClimbUp_1m ? this.clips.ClimbUp_1m.duration : 0.67;
        this._setExclusiveClip('ClimbUp_1m', lerp(0.04, 0.96, t) * dur, 0);
      }
    } else if (isLedgeTraversalMode(mode)) {
      const t = clamp(loco.modeTimer / Math.max(0.01, loco.modeDuration), 0, 1);
      if (t < 0.38 && mode !== 'lowMantle') {
        this._setExclusiveClip('Jump_Loop', (t / 0.38) * 0.6, 0);
      } else {
        const u = mode === 'lowMantle' ? t : clamp((t - 0.32) / 0.68, 0, 1);
        const dur = this.clips.ClimbUp_1m ? this.clips.ClimbUp_1m.duration : 0.67;
        this._setExclusiveClip('ClimbUp_1m', u * dur * 0.98, 0);
      }
    } else if (mode === 'climb') {
      const moveSpd = Math.hypot(loco.climbVelY || 0, loco.climbVelSide || 0);
      this.actions.Push_Loop.setEffectiveTimeScale(clamp(moveSpd * 0.55, 0.15, 1.4));
    } else if (mode === 'slide') {
      if (loco.modeTimer < 0.25) {
        this._setExclusiveClip('Slide_Start', clamp(loco.modeTimer / 0.25, 0, 1) * 0.80, 0);
      } else if (loco.modeTimer < loco.modeDuration - 0.22) {
        const act = this.actions.Slide_Loop;
        if (this._activeClipName !== 'Slide_Loop') {
          this._triggerBlend(0.12);
          this._setExclusiveClip('Slide_Loop', 0, 1.0);
        }
        act.setEffectiveTimeScale(1.0);
      } else if (this._activeClipName !== 'Slide_Exit') {
        this._triggerBlend(0.12);
        this._setExclusiveClip('Slide_Exit', 0, 1.35);
      }
    } else if (mode === 'roll') {
      // Plays Roll clip natively via mixer
    } else if (mode === 'getup') {
      // Plays LayToIdle natively via mixer
    } else if (mode === 'wallRun') {
      this._setExclusiveClip('Sprint_Loop', null, 1.15);
    } else if (mode === 'air') {
      if ((loco.modeTimer > 0.22 || loco.velocity.y < 0.0) && (this._activeClipName === 'Jump_Start' || this._activeClipName === 'NinjaJump_Start')) {
        this._triggerBlend(0.16);
        this._setExclusiveClip(this._useNinjaAir ? 'NinjaJump_Idle_Loop' : 'Jump_Loop', 0, 1.0);
      }
    } else if (this._landClipTimer > 0 && loco.speed < 2.2) {
      // Keep Jump_Land playing cleanly on heavy stationary touchdown
    } else {
      this._landClipTimer = 0;
      this._rollPlaying = false;
      this._updateLocomotionBlendSpace(dt, loco);
    }

    // Advance AnimationMixer strictly before DeadBlender & procedural IK!
    this.mixer.update(dt);

    // Place character visual root at simulation transform
    this.root.position.set(loco.position.x, loco.position.y, loco.position.z);
    this.root.quaternion.copy(loco.quaternion);

    // Subtle athletic forward/lateral inclination on vaults (never pitching head-down!)
    if (mode === 'vault' && loco.parkour) {
      const t = clamp(loco.modeTimer / Math.max(0.01, loco.modeDuration), 0, 1);
      const isKong = loco.parkour.vaultStyle === 'kong';
      const arc = Math.sin(t * Math.PI);
      _eulerAdd.set(isKong ? 0.36 * arc : 0.06 * arc, 0, isKong ? 0 : -0.10 * arc, 'YXZ');
      _qAdd.setFromEuler(_eulerAdd);
      this.root.quaternion.multiply(_qAdd).normalize();
    }

    // ------------------------------------------------------------------
    // 4. TIER 2 DEAD BLENDING (Holden 2023)
    // ------------------------------------------------------------------
    if (this.deadBlender) {
      this.deadBlender.update(dt);
    }

    // ------------------------------------------------------------------
    // 5. POST-POSE PROCEDURAL GROUNDING, LEAN & ANALYTICAL 2-BONE IK
    // ------------------------------------------------------------------
    if (mode !== 'roll' && mode !== 'getup') {
      this._applyAdditiveTorsoPolish(dt, loco);
    }
    this._applyGroundFootIK(dt, loco, level);
    this._applyParkourHandIK(loco, level);

    // Update contact shadow flush to ground
    const dist = Math.max(0, loco.distanceToGround);
    this.contactShadow.position.set(0, -dist + 0.008, 0);
    this.contactShadow.scale.setScalar(clamp(1.0 - dist * 0.22, 0.45, 1.05));
    this.contactShadow.material.opacity = clamp(0.95 - dist * 0.32, 0.16, 0.95);

    this.root.updateMatrixWorld(true);
    if (this.bones.foot_l && this.bones.foot_r) {
      this.bones.foot_l.getWorldPosition(this.footDebug.left.world);
      this.bones.foot_r.getWorldPosition(this.footDebug.right.world);
    }
  }
}
