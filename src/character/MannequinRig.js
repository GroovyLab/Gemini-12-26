import * as THREE from 'three';
import { RIG_CONFIG } from './rigConfig.js';

/**
 * Helper to create a tapered anatomical limb segment oriented along -Y
 * from pivot (0, 0, 0) down to (0, -length, 0) using LatheGeometry.
 * Zero textures — pure smooth clay shading that reads volume clearly.
 */
function createLimbGeometry(length, topR, midR, bottomR, midT = 0.36, radialSegs = 22) {
  const pts = [
    new THREE.Vector2(0.002, 0),
    new THREE.Vector2(topR * 0.88, -length * 0.04),
    new THREE.Vector2(topR, -length * 0.14),
    new THREE.Vector2(midR, -length * midT),
    new THREE.Vector2(bottomR * 1.08, -length * 0.78),
    new THREE.Vector2(bottomR, -length * 0.92),
    new THREE.Vector2(bottomR * 0.72, -length * 0.98),
    new THREE.Vector2(0.002, -length),
  ];
  const geo = new THREE.LatheGeometry(pts, radialSegs);
  geo.computeVertexNormals();
  return geo;
}

/**
 * Creates a smooth contoured torso/pelvis shell with rounded dome caps
 * (eliminates flat cylinder tops on the shoulders/chest and hips!).
 */
function createRoundedTorso(height, profile, radialSegs = 28) {
  // profile is array of [t (0..1), rx, rz] from bottom to top
  const rows = profile.length;
  const positions = [];
  const uvs = [];
  const indices = [];

  for (let r = 0; r < rows; r++) {
    const [t, rx, rz] = profile[r];
    const y = t * height;
    for (let s = 0; s <= radialSegs; s++) {
      const a = (s / radialSegs) * Math.PI * 2;
      positions.push(Math.cos(a) * rx, y, Math.sin(a) * rz);
      uvs.push(s / radialSegs, t);
    }
  }

  const stride = radialSegs + 1;
  for (let r = 0; r < rows - 1; r++) {
    for (let s = 0; s < radialSegs; s++) {
      const i0 = r * stride + s;
      const i1 = i0 + 1;
      const i2 = i0 + stride;
      const i3 = i2 + 1;
      indices.push(i0, i2, i1);
      indices.push(i1, i2, i3);
    }
  }

  const geo = new THREE.BufferGeometry();
  geo.setAttribute('position', new THREE.Float32BufferAttribute(positions, 3));
  geo.setAttribute('uv', new THREE.Float32BufferAttribute(uvs, 2));
  geo.setIndex(indices);
  geo.computeVertexNormals();
  return geo;
}

/**
 * Creates a sleek sculpted foot segment (rounded heel, arch, flat sole at bottom).
 */
function createSculptedFootPart(width, height, length, backRadius, frontRadius) {
  const shape = new THREE.Shape();
  const halfW = width * 0.5;
  const backZ = -length * 0.5;
  const frontZ = length * 0.5;
  const br = Math.min(backRadius, halfW * 0.9, length * 0.45);
  const fr = Math.min(frontRadius, halfW * 0.9, length * 0.45);

  shape.moveTo(-halfW + br, backZ);
  shape.lineTo(halfW - br, backZ);
  shape.quadraticCurveTo(halfW, backZ, halfW, backZ + br);
  shape.lineTo(halfW, frontZ - fr);
  shape.quadraticCurveTo(halfW, frontZ, halfW - fr, frontZ);
  shape.lineTo(-halfW + fr, frontZ);
  shape.quadraticCurveTo(-halfW, frontZ, -halfW, frontZ - fr);
  shape.lineTo(-halfW, backZ + br);
  shape.quadraticCurveTo(-halfW, backZ, -halfW + br, backZ);

  const geo = new THREE.ExtrudeGeometry(shape, {
    depth: height - 0.014,
    bevelEnabled: true,
    bevelThickness: 0.007,
    bevelSize: 0.006,
    bevelSegments: 3,
    curveSegments: 10,
  });
  // Rotate so shape lies in XZ plane and extrudes upward along +Y, bottom at y = 0
  geo.rotateX(Math.PI / 2);
  geo.translate(0, height - 0.007, 0);
  geo.computeVertexNormals();
  return geo;
}

/**
 * Builds the classic untextured grey articulated humanoid mannequin rig.
 * Standard humanoid bone hierarchy:
 *   root -> hips -> spine -> chest -> neck -> head
 *                                  -> shoulderL/R -> upperArmL/R -> forearmL/R -> handL/R
 *                -> thighL/R -> shinL/R -> footL/R -> toeL/R
 *
 * Facing direction in local space: +Z. Left = +X, Right = -X, Up = +Y.
 */
export class MannequinRig {
  constructor() {
    this.root = new THREE.Group();
    this.root.name = 'CharacterRoot';

    // Pure untextured matte studio grey materials
    this.bodyMaterial = new THREE.MeshStandardMaterial({
      color: 0x90969f,
      roughness: 0.56,
      metalness: 0.06,
    });
    this.jointMaterial = new THREE.MeshStandardMaterial({
      color: 0x5c626b,
      roughness: 0.66,
      metalness: 0.1,
    });
    this.accentMaterial = new THREE.MeshStandardMaterial({
      color: 0x707680,
      roughness: 0.54,
      metalness: 0.08,
    });

    this.twoTone = true;
    this.bones = {};
    this._buildHierarchy();
    this._createContactShadow();
  }

  _mesh(geo, mat = this.bodyMaterial, name = '') {
    const m = new THREE.Mesh(geo, mat);
    if (name) m.name = name;
    m.castShadow = true;
    m.receiveShadow = true;
    return m;
  }

  _buildHierarchy() {
    const c = RIG_CONFIG;

    // Hips / Pelvis (sculpted rounded athletic hip block)
    const hips = new THREE.Group();
    hips.name = 'hips';
    hips.position.set(0, c.neutralHipHeight, 0);
    this.root.add(hips);
    this.bones.hips = hips;

    const pelvisGeo = createRoundedTorso(0.165, [
      [0.0, 0.002, 0.002],
      [0.08, 0.092, 0.072],
      [0.28, 0.142, 0.096],
      [0.58, 0.148, 0.102],
      [0.88, 0.136, 0.095],
      [1.0, 0.002, 0.002],
    ]);
    const pelvisMesh = this._mesh(pelvisGeo, this.accentMaterial, 'PelvisMesh');
    pelvisMesh.position.y = -0.042;
    hips.add(pelvisMesh);

    // Subtle belt / center seam band to read twist clearly without textures
    const beltGeo = new THREE.CylinderGeometry(0.131, 0.136, 0.028, 28);
    beltGeo.scale(1, 1, 0.72);
    const belt = this._mesh(beltGeo, this.jointMaterial, 'WaistBand');
    belt.position.y = 0.092;
    hips.add(belt);

    // Spine (lumbar)
    const spine = new THREE.Group();
    spine.name = 'spine';
    spine.position.set(0, c.spineHeight, 0);
    hips.add(spine);
    this.bones.spine = spine;

    const abdomenGeo = createRoundedTorso(0.195, [
      [0.0, 0.002, 0.002],
      [0.08, 0.114, 0.082],
      [0.35, 0.124, 0.088],
      [0.72, 0.138, 0.096],
      [0.94, 0.136, 0.095],
      [1.0, 0.002, 0.002],
    ]);
    const abdomenMesh = this._mesh(abdomenGeo, this.bodyMaterial, 'AbdomenMesh');
    abdomenMesh.position.y = -0.022;
    spine.add(abdomenMesh);

    // Chest (thoracic with sculpted sloped trapezius shoulders — no flat box top!)
    const chest = new THREE.Group();
    chest.name = 'chest';
    chest.position.set(0, c.chestHeight, 0);
    spine.add(chest);
    this.bones.chest = chest;

    const chestGeo = createRoundedTorso(0.268, [
      [0.0, 0.002, 0.002],
      [0.08, 0.128, 0.088],
      [0.28, 0.152, 0.105],
      [0.55, 0.172, 0.114],
      [0.74, 0.180, 0.108],
      [0.86, 0.148, 0.092],
      [0.95, 0.082, 0.068],
      [1.0, 0.002, 0.002],
    ]);
    const chestMesh = this._mesh(chestGeo, this.bodyMaterial, 'ChestMesh');
    chestMesh.position.y = -0.032;
    chest.add(chestMesh);

    // Subtle sternum center ridge so torso facing reads crisply from every angle
    const sternumGeo = new THREE.BoxGeometry(0.028, 0.145, 0.024);
    const sternum = this._mesh(sternumGeo, this.accentMaterial, 'SternumMark');
    sternum.position.set(0, 0.095, 0.104);
    chest.add(sternum);

    // Neck & Head
    const neck = new THREE.Group();
    neck.name = 'neck';
    neck.position.set(0, c.neckBaseHeight, -0.005);
    chest.add(neck);
    this.bones.neck = neck;

    const neckGeo = new THREE.CylinderGeometry(0.047, 0.058, c.neckHeight + 0.032, 18);
    const neckMesh = this._mesh(neckGeo, this.jointMaterial, 'NeckMesh');
    neckMesh.position.y = c.neckHeight * 0.42;
    neck.add(neckMesh);

    const head = new THREE.Group();
    head.name = 'head';
    head.position.set(0, c.neckHeight, 0.008);
    neck.add(head);
    this.bones.head = head;

    // Classic sculpted mannequin egg head
    const headGeo = new THREE.SphereGeometry(0.102, 26, 22);
    headGeo.scale(0.86, 1.16, 1.0);
    const headMesh = this._mesh(headGeo, this.bodyMaterial, 'HeadMesh');
    headMesh.position.set(0, 0.095, 0.004);
    head.add(headMesh);

    // Subtle jawline wedge
    const jawGeo = new THREE.CylinderGeometry(0.070, 0.044, 0.082, 18);
    jawGeo.scale(0.92, 1, 1.04);
    const jaw = this._mesh(jawGeo, this.bodyMaterial, 'JawMesh');
    jaw.position.set(0, 0.032, 0.026);
    head.add(jaw);

    // Clean recessed visor band (zero texture, reads head yaw/pitch instantaneously!)
    const visorGeo = new THREE.BoxGeometry(0.122, 0.028, 0.042);
    const visor = this._mesh(visorGeo, this.jointMaterial, 'VisorLine');
    visor.position.set(0, 0.106, 0.082);
    head.add(visor);

    // Build Left (+1) and Right (-1) arms
    this._buildArm('L', 1, chest);
    this._buildArm('R', -1, chest);

    // Build Left (+1) and Right (-1) legs
    this._buildLeg('L', 1, hips);
    this._buildLeg('R', -1, hips);
  }

  _buildArm(suffix, side, chest) {
    const c = RIG_CONFIG;

    const shoulder = new THREE.Group();
    shoulder.name = `shoulder${suffix}`;
    shoulder.position.set(side * c.shoulderOffsetX, c.shoulderOffsetY, c.shoulderOffsetZ);
    chest.add(shoulder);
    this.bones[`shoulder${suffix}`] = shoulder;

    const deltoid = this._mesh(new THREE.SphereGeometry(0.056, 18, 14), this.jointMaterial, `Deltoid${suffix}`);
    shoulder.add(deltoid);

    const upperArm = new THREE.Group();
    upperArm.name = `upperArm${suffix}`;
    shoulder.add(upperArm);
    this.bones[`upperArm${suffix}`] = upperArm;

    const upperArmGeo = createLimbGeometry(c.upperArmLength, 0.049, 0.046, 0.039, 0.42);
    upperArm.add(this._mesh(upperArmGeo, this.bodyMaterial, `UpperArmMesh${suffix}`));

    const forearm = new THREE.Group();
    forearm.name = `forearm${suffix}`;
    forearm.position.set(0, -c.upperArmLength, 0);
    upperArm.add(forearm);
    this.bones[`forearm${suffix}`] = forearm;

    const elbowJoint = this._mesh(new THREE.SphereGeometry(0.038, 16, 12), this.jointMaterial, `Elbow${suffix}`);
    forearm.add(elbowJoint);

    const forearmGeo = createLimbGeometry(c.forearmLength, 0.039, 0.041, 0.029, 0.28);
    forearm.add(this._mesh(forearmGeo, this.bodyMaterial, `ForearmMesh${suffix}`));

    const hand = new THREE.Group();
    hand.name = `hand${suffix}`;
    hand.position.set(0, -c.forearmLength, 0);
    forearm.add(hand);
    this.bones[`hand${suffix}`] = hand;

    const wristJoint = this._mesh(new THREE.SphereGeometry(0.027, 12, 10), this.jointMaterial, `Wrist${suffix}`);
    hand.add(wristJoint);

    // Sculpted rounded mitt-style mannequin hand
    const palmGeo = new THREE.CapsuleGeometry(0.026, 0.062, 6, 12);
    palmGeo.scale(0.62, 1.0, 1.32);
    const palm = this._mesh(palmGeo, this.accentMaterial, `HandMesh${suffix}`);
    palm.position.set(0, -0.056, 0.008);
    hand.add(palm);

    const thumbGeo = new THREE.CapsuleGeometry(0.011, 0.030, 6, 8);
    const thumb = this._mesh(thumbGeo, this.accentMaterial, `Thumb${suffix}`);
    thumb.position.set(0, -0.040, 0.044);
    thumb.rotation.x = -0.45;
    hand.add(thumb);
  }

  _buildLeg(suffix, side, hips) {
    const c = RIG_CONFIG;

    const hipSocket = new THREE.Group();
    hipSocket.name = `hipSocket${suffix}`;
    hipSocket.position.set(side * c.hipHalfWidth, -0.012, 0);
    hips.add(hipSocket);
    this.bones[`hipSocket${suffix}`] = hipSocket;

    const hipJoint = this._mesh(new THREE.SphereGeometry(0.068, 18, 14), this.jointMaterial, `HipJoint${suffix}`);
    hipSocket.add(hipJoint);

    const thigh = new THREE.Group();
    thigh.name = `thigh${suffix}`;
    this.root.add(thigh);
    this.bones[`thigh${suffix}`] = thigh;

    const thighGeo = createLimbGeometry(c.thighLength, 0.078, 0.071, 0.054, 0.36);
    thigh.add(this._mesh(thighGeo, this.bodyMaterial, `ThighMesh${suffix}`));

    const shin = new THREE.Group();
    shin.name = `shin${suffix}`;
    this.root.add(shin);
    this.bones[`shin${suffix}`] = shin;

    const kneeJoint = this._mesh(new THREE.SphereGeometry(0.053, 18, 14), this.jointMaterial, `KneeJoint${suffix}`);
    shin.add(kneeJoint);

    const shinGeo = createLimbGeometry(c.shinLength, 0.053, 0.059, 0.039, 0.3);
    shin.add(this._mesh(shinGeo, this.bodyMaterial, `ShinMesh${suffix}`));

    const foot = new THREE.Group();
    foot.name = `foot${suffix}`;
    this.root.add(foot);
    this.bones[`foot${suffix}`] = foot;

    const ankleJoint = this._mesh(new THREE.SphereGeometry(0.037, 14, 12), this.jointMaterial, `AnkleJoint${suffix}`);
    foot.add(ankleJoint);

    // Sleek sculpted rounded heel/midfoot (bottom flush at y = -ankleHeight = -0.085)
    const soleH = 0.062;
    const midFootLen = c.heelOffset + c.ballOffset + 0.008;
    const midFootGeo = createSculptedFootPart(c.footWidth, soleH, midFootLen, 0.036, 0.02);
    const midFoot = this._mesh(midFootGeo, this.accentMaterial, `FootMesh${suffix}`);
    midFoot.position.set(0, -c.ankleHeight, (c.ballOffset - c.heelOffset) * 0.5);
    foot.add(midFoot);

    // Toe pivot at ball of foot (bends cleanly during toe-off!)
    const toe = new THREE.Group();
    toe.name = `toe${suffix}`;
    toe.position.set(0, -c.ankleHeight + soleH * 0.34, c.ballOffset);
    foot.add(toe);
    this.bones[`toe${suffix}`] = toe;

    const toeGeo = createSculptedFootPart(c.footWidth * 0.92, soleH * 0.72, c.toeLength + 0.016, 0.012, 0.032);
    const toeMesh = this._mesh(toeGeo, this.jointMaterial, `ToeMesh${suffix}`);
    toeMesh.position.set(0, -soleH * 0.34, c.toeLength * 0.5 - 0.006);
    toe.add(toeMesh);
  }

  _createContactShadow() {
    const size = 128;
    const canvas = document.createElement('canvas');
    canvas.width = size;
    canvas.height = size;
    const ctx = canvas.getContext('2d');
    const g = ctx.createRadialGradient(size / 2, size / 2, 4, size / 2, size / 2, size / 2);
    g.addColorStop(0, 'rgba(30, 34, 40, 0.34)');
    g.addColorStop(0.55, 'rgba(30, 34, 40, 0.13)');
    g.addColorStop(1, 'rgba(30, 34, 40, 0)');
    ctx.fillStyle = g;
    ctx.fillRect(0, 0, size, size);

    const tex = new THREE.CanvasTexture(canvas);
    const geo = new THREE.PlaneGeometry(1.15, 1.15);
    geo.rotateX(-Math.PI / 2);
    const mat = new THREE.MeshBasicMaterial({
      map: tex,
      transparent: true,
      depthWrite: false,
    });
    const blob = new THREE.Mesh(geo, mat);
    blob.position.y = 0.008;
    blob.name = 'ContactShadow';
    this.root.add(blob);
    this.contactShadow = blob;
  }

  /**
   * Toggle between classic Two-Tone Matte Mannequin and Uniform Grey Clay.
   */
  setMaterialMode(mode) {
    this.twoTone = mode === 'twotone';
    if (this.twoTone) {
      this.bodyMaterial.color.setHex(0x90969f);
      this.jointMaterial.color.setHex(0x5c626b);
      this.accentMaterial.color.setHex(0x707680);
      this.bodyMaterial.roughness = 0.56;
      this.jointMaterial.roughness = 0.66;
    } else {
      this.bodyMaterial.color.setHex(0x8b9097);
      this.jointMaterial.color.setHex(0x83888f);
      this.accentMaterial.color.setHex(0x878c93);
      this.bodyMaterial.roughness = 0.66;
      this.jointMaterial.roughness = 0.66;
    }
  }
}
