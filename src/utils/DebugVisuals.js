import * as THREE from 'three';

const _a = new THREE.Vector3();
const _b = new THREE.Vector3();

/**
 * Optional animation-gym debug overlays (all hidden by default so the
 * clean greybox studio stays unobstructed until toggled in Inspector):
 * - Skeleton bone stick-figure & joint nodes
 * - Foot stance contact rings & landing targets
 * - Velocity & facing direction arrows
 * - Center-of-mass motion trail ribbon
 */
export class DebugVisuals {
  constructor(scene, rig) {
    this.scene = scene;
    this.rig = rig;

    this.showSkeleton = false;
    this.showFootTargets = false;
    this.showVectors = false;
    this.showTrail = false;

    this._initSkeleton();
    this._initFootMarkers();
    this._initVectors();
    this._initTrail();
  }

  _initSkeleton() {
    this.bonePairs = [
      ['hips', 'spine'],
      ['spine', 'chest'],
      ['chest', 'neck'],
      ['neck', 'head'],
      ['chest', 'shoulderL'],
      ['shoulderL', 'upperArmL'],
      ['upperArmL', 'forearmL'],
      ['forearmL', 'handL'],
      ['chest', 'shoulderR'],
      ['shoulderR', 'upperArmR'],
      ['upperArmR', 'forearmR'],
      ['forearmR', 'handR'],
      ['hips', 'hipSocketL'],
      ['hipSocketL', 'thighL'],
      ['thighL', 'shinL'],
      ['shinL', 'footL'],
      ['footL', 'toeL'],
      ['hips', 'hipSocketR'],
      ['hipSocketR', 'thighR'],
      ['thighR', 'shinR'],
      ['shinR', 'footR'],
      ['footR', 'toeR'],
    ];

    const positions = new Float32Array(this.bonePairs.length * 2 * 3);
    const geo = new THREE.BufferGeometry();
    geo.setAttribute('position', new THREE.BufferAttribute(positions, 3));

    const mat = new THREE.LineBasicMaterial({
      color: 0x2563eb,
      depthTest: false,
      transparent: true,
      opacity: 0.92,
    });
    this.skeletonLines = new THREE.LineSegments(geo, mat);
    this.skeletonLines.renderOrder = 20;
    this.skeletonLines.visible = false;
    this.scene.add(this.skeletonLines);

    // Joint nodes
    this.jointNames = Object.keys(this.rig.bones);
    const jointGeo = new THREE.SphereGeometry(0.021, 8, 8);
    const jointMat = new THREE.MeshBasicMaterial({
      color: 0x1d4ed8,
      depthTest: false,
      transparent: true,
      opacity: 0.95,
    });
    this.jointMeshes = this.jointNames.map(() => {
      const m = new THREE.Mesh(jointGeo, jointMat);
      m.renderOrder = 21;
      m.visible = false;
      this.scene.add(m);
      return m;
    });
  }

  _initFootMarkers() {
    const ringGeo = new THREE.RingGeometry(0.095, 0.12, 32);
    ringGeo.rotateX(-Math.PI / 2);

    this.leftRing = new THREE.Mesh(
      ringGeo,
      new THREE.MeshBasicMaterial({ color: 0x16a34a, transparent: true, opacity: 0.8, depthWrite: false })
    );
    this.rightRing = new THREE.Mesh(
      ringGeo,
      new THREE.MeshBasicMaterial({ color: 0x16a34a, transparent: true, opacity: 0.8, depthWrite: false })
    );
    this.leftRing.position.y = 0.012;
    this.rightRing.position.y = 0.012;
    this.leftRing.visible = false;
    this.rightRing.visible = false;
    this.scene.add(this.leftRing, this.rightRing);

    const targetGeo = new THREE.CircleGeometry(0.045, 20);
    targetGeo.rotateX(-Math.PI / 2);
    const targetMat = new THREE.MeshBasicMaterial({
      color: 0xea580c,
      transparent: true,
      opacity: 0.85,
      depthWrite: false,
    });
    this.leftTarget = new THREE.Mesh(targetGeo, targetMat);
    this.rightTarget = new THREE.Mesh(targetGeo, targetMat);
    this.leftTarget.position.y = 0.014;
    this.rightTarget.position.y = 0.014;
    this.leftTarget.visible = false;
    this.rightTarget.visible = false;
    this.scene.add(this.leftTarget, this.rightTarget);
  }

  _initVectors() {
    this.velArrow = new THREE.ArrowHelper(
      new THREE.Vector3(0, 0, 1),
      new THREE.Vector3(0, 0.03, 0),
      0.01,
      0x0284c7,
      0.22,
      0.13
    );
    this.facingArrow = new THREE.ArrowHelper(
      new THREE.Vector3(0, 0, 1),
      new THREE.Vector3(0, 0.035, 0),
      0.95,
      0x1f2937,
      0.18,
      0.1
    );
    this.velArrow.visible = false;
    this.facingArrow.visible = false;
    this.scene.add(this.velArrow, this.facingArrow);
  }

  _initTrail() {
    this.maxTrailPoints = 220;
    this.trailPoints = new Float32Array(this.maxTrailPoints * 3);
    this.trailCount = 0;
    this._lastTrailX = 0;
    this._lastTrailZ = 0;

    const geo = new THREE.BufferGeometry();
    geo.setAttribute('position', new THREE.BufferAttribute(this.trailPoints, 3));
    geo.setDrawRange(0, 0);
    const mat = new THREE.LineBasicMaterial({
      color: 0x334155,
      transparent: true,
      opacity: 0.52,
    });
    this.trailLine = new THREE.Line(geo, mat);
    this.trailLine.visible = false;
    this.scene.add(this.trailLine);
  }

  clearTrail() {
    this.trailCount = 0;
    this.trailLine.geometry.setDrawRange(0, 0);
  }

  setSkeletonVisible(v) {
    this.showSkeleton = v;
    this.skeletonLines.visible = v;
    for (const m of this.jointMeshes) m.visible = v;
  }

  setFootTargetsVisible(v) {
    this.showFootTargets = v;
    this.leftRing.visible = v;
    this.rightRing.visible = v;
    this.leftTarget.visible = v;
    this.rightTarget.visible = v;
  }

  setVectorsVisible(v) {
    this.showVectors = v;
    this.velArrow.visible = v;
    this.facingArrow.visible = v;
  }

  setTrailVisible(v) {
    this.showTrail = v;
    this.trailLine.visible = v;
    if (!v) this.clearTrail();
  }

  update(character) {
    const loco = character.locomotion;
    const anim = character.animator;

    if (this.showSkeleton) {
      this.rig.root.updateMatrixWorld(true);
      const attr = this.skeletonLines.geometry.attributes.position;
      let idx = 0;
      for (const [parentName, childName] of this.bonePairs) {
        const p = this.rig.bones[parentName];
        const c = this.rig.bones[childName];
        if (p && c) {
          p.getWorldPosition(_a);
          c.getWorldPosition(_b);
          attr.setXYZ(idx++, _a.x, _a.y, _a.z);
          attr.setXYZ(idx++, _b.x, _b.y, _b.z);
        }
      }
      attr.needsUpdate = true;

      for (let i = 0; i < this.jointNames.length; i++) {
        const bone = this.rig.bones[this.jointNames[i]];
        bone.getWorldPosition(_a);
        this.jointMeshes[i].position.copy(_a);
      }
    }

    if (this.showFootTargets) {
      const ld = anim.footDebug.left;
      const rd = anim.footDebug.right;

      this.leftRing.position.set(ld.world.x, 0.012, ld.world.z);
      this.leftRing.material.color.setHex(ld.swinging ? 0xd97706 : 0x16a34a);
      this.leftTarget.position.set(ld.target.x, 0.015, ld.target.z);
      this.leftTarget.visible = ld.swinging;

      this.rightRing.position.set(rd.world.x, 0.012, rd.world.z);
      this.rightRing.material.color.setHex(rd.swinging ? 0xd97706 : 0x16a34a);
      this.rightTarget.position.set(rd.target.x, 0.015, rd.target.z);
      this.rightTarget.visible = rd.swinging;
    }

    if (this.showVectors) {
      const originY = 0.04;
      this.facingArrow.position.set(loco.position.x, originY, loco.position.z);
      const yaw = loco.yawSpring.value;
      this.facingArrow.setDirection(new THREE.Vector3(Math.sin(yaw), 0, Math.cos(yaw)));

      this.velArrow.position.set(loco.position.x, originY + 0.02, loco.position.z);
      if (loco.speed > 0.05) {
        this.velArrow.visible = true;
        this.velArrow.setDirection(
          new THREE.Vector3(loco.velocity.x / loco.speed, 0, loco.velocity.z / loco.speed)
        );
        this.velArrow.setLength(Math.min(3.5, 0.35 + loco.speed * 0.38), 0.22, 0.12);
      } else {
        this.velArrow.visible = false;
      }
    }

    if (this.showTrail) {
      const dx = loco.position.x - this._lastTrailX;
      const dz = loco.position.z - this._lastTrailZ;
      if (dx * dx + dz * dz > 0.008) {
        this._lastTrailX = loco.position.x;
        this._lastTrailZ = loco.position.z;

        if (this.trailCount < this.maxTrailPoints) {
          const i = this.trailCount * 3;
          this.trailPoints[i] = loco.position.x;
          this.trailPoints[i + 1] = 0.02;
          this.trailPoints[i + 2] = loco.position.z;
          this.trailCount++;
        } else {
          this.trailPoints.copyWithin(0, 3);
          const i = (this.maxTrailPoints - 1) * 3;
          this.trailPoints[i] = loco.position.x;
          this.trailPoints[i + 1] = 0.02;
          this.trailPoints[i + 2] = loco.position.z;
        }
        this.trailLine.geometry.setDrawRange(0, this.trailCount);
        this.trailLine.geometry.attributes.position.needsUpdate = true;
      }
    }
  }
}
