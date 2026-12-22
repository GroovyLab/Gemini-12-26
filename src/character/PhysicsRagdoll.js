import * as THREE from 'three';
import RAPIER from '@dimforge/rapier3d-compat';

// Collision groups:
//   World geometry: membership = bit 0 (0x0001), filter = all (0xFFFF)
//   Ragdoll limbs:  membership = bit 1 (0x0002), filter = world only (0x0001) -> ZERO self-explosion!
const GROUP_WORLD = (0x0001 << 16) | 0xFFFF;
const GROUP_RAGDOLL = (0x0002 << 16) | 0x0001;

const _vA = new THREE.Vector3();
const _vB = new THREE.Vector3();
const _vCenter = new THREE.Vector3();
const _vDir = new THREE.Vector3();
const _up = new THREE.Vector3(0, 1, 0);
const _qBone = new THREE.Quaternion();
const _qBody = new THREE.Quaternion();
const _qParent = new THREE.Quaternion();
const _qTmp = new THREE.Quaternion();
const _vLocalPos = new THREE.Vector3();

// 11-body articulated UE5/Quaternius humanoid ragdoll topology
const SEGMENT_DEFS = [
  { key: 'pelvis',     bone: 'pelvis',     child: 'spine_01',   radius: 0.135, mass: 16.0, linDamp: 0.35, angDamp: 2.2, restitution: 0.08, friction: 0.85 },
  { key: 'torso',      bone: 'spine_02',   child: 'neck_01',    radius: 0.135, mass: 22.0, linDamp: 0.35, angDamp: 2.6, restitution: 0.06, friction: 0.82 },
  { key: 'head',       bone: 'Head',       child: null,         radius: 0.108, mass: 5.0,  linDamp: 0.35, angDamp: 2.8, restitution: 0.14, friction: 0.72, fixedLen: 0.22 },
  { key: 'upperarm_l', bone: 'upperarm_l', child: 'lowerarm_l', radius: 0.056, mass: 3.0,  linDamp: 0.45, angDamp: 2.5, restitution: 0.05, friction: 0.75 },
  { key: 'lowerarm_l', bone: 'lowerarm_l', child: 'hand_l',     radius: 0.048, mass: 2.0,  linDamp: 0.45, angDamp: 2.2, restitution: 0.05, friction: 0.75 },
  { key: 'upperarm_r', bone: 'upperarm_r', child: 'lowerarm_r', radius: 0.056, mass: 3.0,  linDamp: 0.45, angDamp: 2.5, restitution: 0.05, friction: 0.75 },
  { key: 'lowerarm_r', bone: 'lowerarm_r', child: 'hand_r',     radius: 0.048, mass: 2.0,  linDamp: 0.45, angDamp: 2.2, restitution: 0.05, friction: 0.75 },
  { key: 'thigh_l',    bone: 'thigh_l',    child: 'calf_l',     radius: 0.078, mass: 8.5,  linDamp: 0.38, angDamp: 2.4, restitution: 0.05, friction: 0.82 },
  { key: 'calf_l',     bone: 'calf_l',     child: 'foot_l',     radius: 0.062, mass: 4.5,  linDamp: 0.38, angDamp: 2.2, restitution: 0.05, friction: 0.88 },
  { key: 'thigh_r',    bone: 'thigh_r',    child: 'calf_r',     radius: 0.078, mass: 8.5,  linDamp: 0.38, angDamp: 2.4, restitution: 0.05, friction: 0.82 },
  { key: 'calf_r',     bone: 'calf_r',     child: 'foot_r',     radius: 0.062, mass: 4.5,  linDamp: 0.38, angDamp: 2.2, restitution: 0.05, friction: 0.88 },
];

// Spherical impulse joints linking parent body -> child body at exact bone pivot positions
const JOINT_LINKS = [
  ['pelvis',     'torso',      'spine_01'],
  ['torso',      'head',       'neck_01'],
  ['torso',      'upperarm_l', 'upperarm_l'],
  ['upperarm_l', 'lowerarm_l', 'lowerarm_l'],
  ['torso',      'upperarm_r', 'upperarm_r'],
  ['upperarm_r', 'lowerarm_r', 'lowerarm_r'],
  ['pelvis',     'thigh_l',    'thigh_l'],
  ['thigh_l',    'calf_l',     'calf_l'],
  ['pelvis',     'thigh_r',    'thigh_r'],
  ['thigh_r',    'calf_r',     'calf_r'],
];

/**
 * True WASM articulated rigid-body ragdoll powered by @dimforge/rapier3d-compat.
 * Mirrors every box, wall, rail, and ramp from LevelGeometry so limbs genuinely
 * collide, bounce, drape over ledges, and collapse flat on concrete.
 */
export class PhysicsRagdoll {
  constructor() {
    this.ready = false;
    this.active = false;
    this.world = null;
    this.bodies = {};
    this.bodyToBoneQuat = {};
    this.pelvisJointOffset = new THREE.Vector3();
    this.joints = [];
    this.settledTime = 0;
    this.elapsed = 0;
    this.pelvisWorldPos = new THREE.Vector3();
    this.pelvisWorldVel = new THREE.Vector3();
    this.speed = 0;
    this.onGround = false;
    this.initPromise = null;
    this._syncOrder = SEGMENT_DEFS.map((d) => d.key);
  }

  async init(level) {
    if (this.ready) return;
    if (this.initPromise) return this.initPromise;
    this.initPromise = (async () => {
      await RAPIER.init();
      this.world = new RAPIER.World({ x: 0, y: -17.5, z: 0 });
      this.world.numSolverIterations = 8;
      this.world.numInternalPgsIterations = 2;
      this._buildLevelColliders(level);
      this.ready = true;
    })();
    return this.initPromise;
  }

  _buildLevelColliders(level) {
    if (!this.world) return;
    // Infinite-ish ground floor plane slab (top flush at y = 0)
    const floorBody = this.world.createRigidBody(RAPIER.RigidBodyDesc.fixed().setTranslation(0, -0.5, 0));
    const floorCol = RAPIER.ColliderDesc.cuboid(120, 0.5, 120)
      .setFriction(0.88)
      .setRestitution(0.06)
      .setCollisionGroups(GROUP_WORLD);
    this.world.createCollider(floorCol, floorBody);

    if (!level) return;

    // Exact static cuboid colliders matching every parkour box, wall, and rail
    for (let i = 0; i < level.boxes.length; i++) {
      const b = level.boxes[i];
      const hx = (b.maxX - b.minX) * 0.5;
      const hy = b.height * 0.5;
      const hz = (b.maxZ - b.minZ) * 0.5;
      const cx = (b.minX + b.maxX) * 0.5;
      const cy = hy;
      const cz = (b.minZ + b.maxZ) * 0.5;
      const body = this.world.createRigidBody(RAPIER.RigidBodyDesc.fixed().setTranslation(cx, cy, cz));
      const col = RAPIER.ColliderDesc.cuboid(hx, hy, hz)
        .setFriction(0.82)
        .setRestitution(0.08)
        .setCollisionGroups(GROUP_WORLD);
      this.world.createCollider(col, body);
    }

    // Exact sloped convex hulls matching every ramp
    for (let i = 0; i < level.ramps.length; i++) {
      const r = level.ramps[i];
      const pts = new Float32Array([
        r.minX, 0, r.minZ,
        r.maxX, 0, r.minZ,
        r.minX, 0, r.maxZ,
        r.maxX, 0, r.maxZ,
        r.minX, r.axis === '+z' ? r.startH : r.axis === '-z' ? r.endH : r.axis === '+x' ? r.startH : r.endH, r.minZ,
        r.maxX, r.axis === '+z' ? r.startH : r.axis === '-z' ? r.endH : r.axis === '+x' ? r.endH : r.startH, r.minZ,
        r.minX, r.axis === '+z' ? r.endH : r.axis === '-z' ? r.startH : r.axis === '+x' ? r.startH : r.endH, r.maxZ,
        r.maxX, r.axis === '+z' ? r.endH : r.axis === '-z' ? r.startH : r.axis === '+x' ? r.endH : r.startH, r.maxZ,
      ]);
      const desc = RAPIER.ColliderDesc.convexHull(pts);
      if (desc) {
        desc.setFriction(0.82).setRestitution(0.06).setCollisionGroups(GROUP_WORLD);
        const body = this.world.createRigidBody(RAPIER.RigidBodyDesc.fixed());
        this.world.createCollider(desc, body);
      }
    }
  }

  _clearBodies() {
    if (!this.world) return;
    for (let i = 0; i < this.joints.length; i++) {
      this.world.removeImpulseJoint(this.joints[i], false);
    }
    this.joints.length = 0;
    if (this.anchorBodies) {
      for (let i = 0; i < this.anchorBodies.length; i++) {
        this.world.removeRigidBody(this.anchorBodies[i]);
      }
      this.anchorBodies.length = 0;
    } else {
      this.anchorBodies = [];
    }
    for (const k of Object.keys(this.bodies)) {
      this.world.removeRigidBody(this.bodies[k]);
    }
    this.bodies = {};
    this.bodyToBoneQuat = {};
  }

  /**
   * Spawns real articulated rigid bodies exactly at the live SkinnedMesh bone pose,
   * injects the incoming velocity + wall-normal rebound impulse, and activates physics!
   */
  activate(rigRoot, bones, worldVel, wallNormal = null, strength = 0.7, edgePin = null) {
    if (!this.ready || !this.world) return false;
    this._clearBodies();
    rigRoot.updateMatrixWorld(true);

    const pushOut = wallNormal ? 0.14 : 0.0;
    const pnx = wallNormal ? wallNormal.x : 0;
    const pnz = wallNormal ? wallNormal.z : 0;
    const centers = {};
    const bodyQuats = {};

    for (let i = 0; i < SEGMENT_DEFS.length; i++) {
      const def = SEGMENT_DEFS[i];
      const bone = bones[def.bone];
      if (!bone) continue;

      bone.getWorldPosition(_vA);
      bone.getWorldQuaternion(_qBone);

      if (def.child && bones[def.child]) {
        bones[def.child].getWorldPosition(_vB);
      } else {
        _vB.set(0, def.fixedLen || 0.22, 0).applyQuaternion(_qBone).add(_vA);
      }

      _vDir.subVectors(_vB, _vA);
      const segLen = Math.max(0.08, _vDir.length());
      _vDir.multiplyScalar(1 / segLen);
      _vCenter.copy(_vA).addScaledVector(_vDir, segLen * 0.5);
      _vCenter.x += pnx * pushOut;
      _vCenter.z += pnz * pushOut;
      // Keep capsules slightly above concrete plane at spawn
      _vCenter.y = Math.max(def.radius + 0.02, _vCenter.y);

      _qBody.setFromUnitVectors(_up, _vDir);

      // Store local transform from rigid body center/orientation -> bone pivot/orientation
      const invBody = _qTmp.copy(_qBody).invert();
      this.bodyToBoneQuat[def.key] = invBody.clone().multiply(_qBone);
      if (def.key === 'pelvis') {
        this.pelvisJointOffset.set(_vA.x + pnx * pushOut - _vCenter.x, _vA.y - _vCenter.y, _vA.z + pnz * pushOut - _vCenter.z);
        this.pelvisJointOffset.applyQuaternion(invBody);
      }

      const halfH = Math.max(0.025, segLen * 0.5 - def.radius * 0.45);
      const rbDesc = RAPIER.RigidBodyDesc.dynamic()
        .setTranslation(_vCenter.x, _vCenter.y, _vCenter.z)
        .setRotation({ x: _qBody.x, y: _qBody.y, z: _qBody.z, w: _qBody.w })
        .setLinearDamping(def.linDamp)
        .setAngularDamping(def.angDamp)
        .setCcdEnabled(def.key === 'pelvis' || def.key === 'torso' || def.key === 'head');

      const rb = this.world.createRigidBody(rbDesc);
      const colDesc = RAPIER.ColliderDesc.capsule(halfH, def.radius)
        .setMass(def.mass)
        .setFriction(def.friction)
        .setRestitution(def.restitution)
        .setCollisionGroups(GROUP_RAGDOLL);
      this.world.createCollider(colDesc, rb);

      // Realistic velocity transfer + deterministic wall-normal rebound & upper-body whip
      const bounce = edgePin ? 0.0 : wallNormal ? (1.2 + strength * 1.4) : 0.0;
      const vx = worldVel.x * (edgePin ? 0.25 : wallNormal ? 0.12 : 0.85) + pnx * bounce;
      const vz = worldVel.z * (edgePin ? 0.25 : wallNormal ? 0.12 : 0.85) + pnz * bounce;
      const vy = Math.max(-6.5, Math.min(2.2, worldVel.y * 0.65));
      rb.setLinvel({ x: vx, y: vy, z: vz }, true);

      // Natural angular whip around wall tangent on head/torso impact
      if (wallNormal && !edgePin) {
        const tx = pnz;
        const tz = -pnx;
        const whip = (def.key === 'head' ? 4.2 : def.key === 'torso' ? 2.6 : def.key.includes('arm') ? 3.5 : 1.4) * strength;
        rb.setAngvel({ x: tx * whip, y: (def.key.includes('_l') ? 1 : -1) * 1.1 * strength, z: tz * whip }, true);
      }

      this.bodies[def.key] = rb;
      centers[def.key] = _vCenter.clone();
      bodyQuats[def.key] = _qBody.clone();
    }

    // Create anatomical spherical impulse joints at exact world pivot coordinates
    for (let i = 0; i < JOINT_LINKS.length; i++) {
      const [parentKey, childKey, pivotBone] = JOINT_LINKS[i];
      const rbA = this.bodies[parentKey];
      const rbB = this.bodies[childKey];
      const pBone = bones[pivotBone];
      if (!rbA || !rbB || !pBone) continue;

      pBone.getWorldPosition(_vA);
      _vA.x += pnx * pushOut;
      _vA.z += pnz * pushOut;

      const invA = _qTmp.copy(bodyQuats[parentKey]).invert();
      const anchorA = _vA.clone().sub(centers[parentKey]).applyQuaternion(invA);

      const invB = _qTmp.copy(bodyQuats[childKey]).invert();
      const anchorB = _vA.clone().sub(centers[childKey]).applyQuaternion(invB);

      const jd = RAPIER.JointData.spherical(
        { x: anchorA.x, y: anchorA.y, z: anchorA.z },
        { x: anchorB.x, y: anchorB.y, z: anchorB.z }
      );
      const joint = this.world.createImpulseJoint(jd, rbA, rbB, true);
      this.joints.push(joint);
    }

    // Optional real Rapier pendulum pins latching hands onto the ledge coping lip!
    if (edgePin) {
      const leftX = -edgePin.nz;
      const leftZ = edgePin.nx;
      for (const [key, handBone, side] of [['lowerarm_l', bones.hand_l, 1], ['lowerarm_r', bones.hand_r, -1]]) {
        const rb = this.bodies[key];
        if (!rb || !handBone) continue;
        const ax = edgePin.x + leftX * (side * 0.24);
        const az = edgePin.z + leftZ * (side * 0.24);
        const ay = edgePin.y + 0.02;
        const anchorRb = this.world.createRigidBody(RAPIER.RigidBodyDesc.fixed().setTranslation(ax, ay, az));
        this.anchorBodies.push(anchorRb);
        handBone.getWorldPosition(_vA);
        const invB = _qTmp.copy(bodyQuats[key]).invert();
        const localHand = _vA.clone().sub(centers[key]).applyQuaternion(invB);
        const jd = RAPIER.JointData.spherical({ x: 0, y: 0, z: 0 }, { x: localHand.x, y: localHand.y, z: localHand.z });
        this.joints.push(this.world.createImpulseJoint(jd, anchorRb, rb, true));
      }
    }

    this.active = true;
    this.settledTime = 0;
    this.elapsed = 0;
    this.onGround = false;
    this.speed = Math.hypot(worldVel.x, worldVel.y, worldVel.z);
    return true;
  }

  /**
   * Advances real WASM physics 1 fixed tick and tracks kinetic energy / settle state.
   */
  step(dt, groundHeightAtFn = null) {
    if (!this.active || !this.world) return;
    this.elapsed += dt;
    this.world.timestep = dt;
    this.world.step();

    const pelvis = this.bodies.pelvis;
    if (pelvis) {
      const t = pelvis.translation();
      const v = pelvis.linvel();
      this.pelvisWorldPos.set(t.x, t.y, t.z);
      this.pelvisWorldVel.set(v.x, v.y, v.z);
      this.speed = Math.hypot(v.x, v.y, v.z);
      const fy = groundHeightAtFn ? groundHeightAtFn(t.x, t.z, t.y) : 0;
      this.onGround = t.y <= fy + 0.36 && Math.abs(v.y) < 0.75;
    }

    if (this.elapsed > 0.35 && this.onGround && this.speed < 0.55) {
      this.settledTime += dt;
    } else {
      this.settledTime = 0;
    }
  }

  /**
   * Writes every Rapier rigid-body orientation directly onto its matching SkinnedMesh bone
   * using exact rest-axis offset quaternions (zero detached limbs, 100% real draping).
   */
  syncToBones(rigRoot, bones) {
    if (!this.active) return;

    const pelvisRb = this.bodies.pelvis;
    if (!pelvisRb) return;

    // Position pelvis in world coordinates inside rigRoot (rigRoot sits at floorY = 0, neutral yaw)
    const pt = pelvisRb.translation();
    const pr = pelvisRb.rotation();
    _qBody.set(pr.x, pr.y, pr.z, pr.w);
    _vA.copy(this.pelvisJointOffset).applyQuaternion(_qBody);
    _vA.x += pt.x;
    _vA.y += pt.y;
    _vA.z += pt.z;

    const pelvisBone = bones.pelvis;
    if (pelvisBone && pelvisBone.parent) {
      pelvisBone.parent.updateWorldMatrix(true, false);
      _vLocalPos.copy(_vA);
      pelvisBone.parent.worldToLocal(_vLocalPos);
      pelvisBone.position.copy(_vLocalPos);
    }

    // Apply world rotation parent-first so every child inherits updated parent world quaternion
    for (let i = 0; i < SEGMENT_DEFS.length; i++) {
      const def = SEGMENT_DEFS[i];
      const rb = this.bodies[def.key];
      const bone = bones[def.bone];
      const offset = this.bodyToBoneQuat[def.key];
      if (!rb || !bone || !offset) continue;

      const r = rb.rotation();
      _qBody.set(r.x, r.y, r.z, r.w);
      _qBone.copy(_qBody).multiply(offset);

      if (bone.parent) {
        bone.parent.updateWorldMatrix(true, false);
        bone.parent.getWorldQuaternion(_qParent).invert();
        bone.quaternion.copy(_qParent).multiply(_qBone).normalize();
      } else {
        bone.quaternion.copy(_qBone).normalize();
      }
      bone.updateWorldMatrix(false, true);
    }

    // Keep visual rig root matrix updated cleanly
    rigRoot.updateMatrixWorld(true);
  }

  /**
   * Computes facing yaw from current ragdoll chest/pelvis orientation so LayToIdle
   * rises smoothly in the natural heading instead of snapping 180°!
   */
  getFacingYaw() {
    const pelvisRb = this.bodies.pelvis;
    const torsoRb = this.bodies.torso;
    if (!pelvisRb || !torsoRb) return 0;
    const pt = pelvisRb.translation();
    const tt = torsoRb.translation();
    const dx = pt.x - tt.x;
    const dz = pt.z - tt.z;
    if (dx * dx + dz * dz < 1e-4) return 0;
    return Math.atan2(dx, dz);
  }

  deactivate() {
    this.active = false;
    this.settledTime = 0;
    this._clearBodies();
  }

  dispose() {
    this._clearBodies();
    if (this.world) {
      this.world.free();
      this.world = null;
    }
    this.ready = false;
  }
}
