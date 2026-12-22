import * as THREE from 'three';
import { RIG_CONFIG } from './rigConfig.js';

/**
 * Creates a smooth contoured muscle/limb segment along -Y from (0,0,0) to (0,-length,0).
 * Fuller athletic proportions with overlapping rounded ends so joints flow seamlessly
 * like a game-engine mannequin rather than thin separated sticks.
 */
function createAthleticLimb(length, profile, radialSegs = 24) {
  const pts = profile.map(([t, r]) => new THREE.Vector2(Math.max(0.002, r), -length * t));
  const geo = new THREE.LatheGeometry(pts, radialSegs);
  geo.computeVertexNormals();
  return geo;
}

/**
 * Smooth lofted torso/pelvis shell with custom front/back depth asymmetry
 * (real ribcage depth, slight chest fullness, lumbar taper, rounded glute/hip fullness).
 */
function createSculptedTorso(height, profile, radialSegs = 32) {
  const rows = profile.length;
  const positions = [];
  const uvs = [];
  const indices = [];

  for (let r = 0; r < rows; r++) {
    const [t, rx, rzFront, rzBack, zShift = 0] = profile[r];
    const y = t * height;
    for (let s = 0; s <= radialSegs; s++) {
      const a = (s / radialSegs) * Math.PI * 2;
      const sx = Math.cos(a);
      const sz = Math.sin(a);
      const rz = sz >= 0 ? rzFront : rzBack;
      positions.push(sx * rx, y, sz * rz + zShift);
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
      // Outward-facing winding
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
 * Sleek beveled mannequin shoe/foot segment (sole sits flush at local y = 0).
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
    depth: height - 0.016,
    bevelEnabled: true,
    bevelThickness: 0.008,
    bevelSize: 0.007,
    bevelSegments: 3,
    curveSegments: 12,
  });
  geo.rotateX(Math.PI / 2);
  geo.translate(0, height - 0.008, 0);
  geo.computeVertexNormals();
  return geo;
}

/**
 * Athletic untextured grey humanoid mannequin (~1.78m tall) with cohesive
 * game-engine proportions (broad V-taper chest, rounded deltoids, muscular
 * quads/calves, connected waist/core, sculpted forearms, rounded shoes).
 *
 * Facing: +Z. Left: +X. Right: -X. Up: +Y.
 */
export class MannequinRig {
  constructor() {
    this.root = new THREE.Group();
    this.root.name = 'CharacterRoot';

    // Subtle satin-matte two-tone grey clay (zero textures)
    this.bodyMaterial = new THREE.MeshStandardMaterial({
      color: 0x949aa3,
      roughness: 0.50,
      metalness: 0.08,
    });
    this.jointMaterial = new THREE.MeshStandardMaterial({
      color: 0x626872,
      roughness: 0.62,
      metalness: 0.12,
    });
    this.accentMaterial = new THREE.MeshStandardMaterial({
      color: 0x767c86,
      roughness: 0.52,
      metalness: 0.09,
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

    // ------------------------------------------------------------------
    // Hips / Pelvis (fuller athletic hip & glute contour)
    // ------------------------------------------------------------------
    const hips = new THREE.Group();
    hips.name = 'hips';
    hips.position.set(0, c.neutralHipHeight, 0);
    this.root.add(hips);
    this.bones.hips = hips;

    const pelvisGeo = createSculptedTorso(0.205, [
      [0.0, 0.003, 0.003, 0.003, 0],
      [0.10, 0.122, 0.082, 0.102, -0.008],
      [0.32, 0.165, 0.104, 0.128, -0.010],
      [0.58, 0.168, 0.112, 0.126, -0.006],
      [0.84, 0.156, 0.106, 0.112, -0.002],
      [0.96, 0.132, 0.092, 0.096, 0],
      [1.0, 0.003, 0.003, 0.003, 0],
    ]);
    const pelvisMesh = this._mesh(pelvisGeo, this.accentMaterial, 'PelvisMesh');
    pelvisMesh.position.y = -0.068;
    hips.add(pelvisMesh);

    const beltGeo = createSculptedTorso(0.042, [
      [0.0, 0.148, 0.102, 0.108, -0.002],
      [0.5, 0.152, 0.106, 0.110, -0.002],
      [1.0, 0.146, 0.102, 0.106, -0.002],
    ]);
    const belt = this._mesh(beltGeo, this.jointMaterial, 'WaistBand');
    belt.position.y = 0.085;
    hips.add(belt);

    // ------------------------------------------------------------------
    // Spine / Core (solidly connects hips -> chest, zero skinny gap!)
    // ------------------------------------------------------------------
    const spine = new THREE.Group();
    spine.name = 'spine';
    spine.position.set(0, c.spineHeight, 0);
    hips.add(spine);
    this.bones.spine = spine;

    const abdomenGeo = createSculptedTorso(0.240, [
      [0.0, 0.003, 0.003, 0.003, 0],
      [0.10, 0.138, 0.096, 0.102, 0],
      [0.36, 0.144, 0.100, 0.106, 0.002],
      [0.68, 0.158, 0.110, 0.114, 0.004],
      [0.92, 0.162, 0.114, 0.116, 0.004],
      [1.0, 0.003, 0.003, 0.003, 0],
    ]);
    const abdomenMesh = this._mesh(abdomenGeo, this.bodyMaterial, 'AbdomenMesh');
    abdomenMesh.position.y = -0.048;
    spine.add(abdomenMesh);

    // ------------------------------------------------------------------
    // Chest / Ribcage / Traps (broad athletic V-taper with pec fullness!)
    // ------------------------------------------------------------------
    const chest = new THREE.Group();
    chest.name = 'chest';
    chest.position.set(0, c.chestHeight, 0);
    spine.add(chest);
    this.bones.chest = chest;

    const chestGeo = createSculptedTorso(0.295, [
      [0.0, 0.003, 0.003, 0.003, 0],
      [0.08, 0.148, 0.104, 0.108, 0],
      [0.28, 0.174, 0.122, 0.124, 0.004],
      [0.54, 0.204, 0.138, 0.132, 0.006],
      [0.72, 0.214, 0.132, 0.128, 0.002],
      [0.84, 0.180, 0.106, 0.110, -0.004],
      [0.93, 0.108, 0.082, 0.086, -0.006],
      [1.0, 0.003, 0.003, 0.003, -0.006],
    ]);
    const chestMesh = this._mesh(chestGeo, this.bodyMaterial, 'ChestMesh');
    chestMesh.position.y = -0.045;
    chest.add(chestMesh);

    // Subtle contoured collarbone/sternum panel
    const sternumGeo = new THREE.CapsuleGeometry(0.017, 0.135, 6, 12);
    sternumGeo.scale(1.1, 1.0, 0.55);
    const sternum = this._mesh(sternumGeo, this.accentMaterial, 'SternumMark');
    sternum.position.set(0, 0.108, 0.128);
    chest.add(sternum);

    // Subtle shoulder blade fullness on back (reads beautifully from behind!)
    for (const side of [1, -1]) {
      const trap = this._mesh(new THREE.SphereGeometry(0.072, 16, 12), this.accentMaterial, `Trap${side}`);
      trap.scale.set(1.25, 0.72, 0.78);
      trap.position.set(side * 0.095, 0.205, -0.055);
      chest.add(trap);
    }

    // ------------------------------------------------------------------
    // Neck & Head
    // ------------------------------------------------------------------
    const neck = new THREE.Group();
    neck.name = 'neck';
    neck.position.set(0, c.neckBaseHeight, -0.005);
    chest.add(neck);
    this.bones.neck = neck;

    const neckGeo = createAthleticLimb(c.neckHeight + 0.06, [
      [0.0, 0.058],
      [0.35, 0.056],
      [0.75, 0.068],
      [1.0, 0.082],
    ]);
    const neckMesh = this._mesh(neckGeo, this.jointMaterial, 'NeckMesh');
    neckMesh.position.y = c.neckHeight + 0.01;
    neck.add(neckMesh);

    const head = new THREE.Group();
    head.name = 'head';
    head.position.set(0, c.neckHeight, 0.010);
    neck.add(head);
    this.bones.head = head;

    const headGeo = new THREE.SphereGeometry(0.108, 28, 24);
    headGeo.scale(0.86, 1.15, 1.02);
    const headMesh = this._mesh(headGeo, this.bodyMaterial, 'HeadMesh');
    headMesh.position.set(0, 0.098, 0.004);
    head.add(headMesh);

    const jawGeo = new THREE.CylinderGeometry(0.074, 0.048, 0.088, 20);
    jawGeo.scale(0.92, 1.0, 1.06);
    const jaw = this._mesh(jawGeo, this.bodyMaterial, 'JawMesh');
    jaw.position.set(0, 0.036, 0.028);
    head.add(jaw);

    const visorGeo = new THREE.BoxGeometry(0.128, 0.028, 0.044);
    const visor = this._mesh(visorGeo, this.jointMaterial, 'VisorLine');
    visor.position.set(0, 0.108, 0.088);
    head.add(visor);

    this._buildArm('L', 1, chest);
    this._buildArm('R', -1, chest);
    this._buildLeg('L', 1, hips);
    this._buildLeg('R', -1, hips);
  }

  _buildArm(suffix, side, chest) {
    const c = RIG_CONFIG;

    const shoulder = new THREE.Group();
    shoulder.name = `shoulder${suffix}`;
    shoulder.position.set(side * (c.shoulderOffsetX + 0.016), c.shoulderOffsetY, c.shoulderOffsetZ);
    chest.add(shoulder);
    this.bones[`shoulder${suffix}`] = shoulder;

    // Fuller sculpted deltoid cap overlapping shoulder & upper arm
    const deltoid = this._mesh(new THREE.SphereGeometry(0.072, 20, 16), this.accentMaterial, `Deltoid${suffix}`);
    deltoid.scale.set(0.95, 1.12, 1.0);
    deltoid.position.set(0, -0.010, 0);
    shoulder.add(deltoid);

    const upperArm = new THREE.Group();
    upperArm.name = `upperArm${suffix}`;
    shoulder.add(upperArm);
    this.bones[`upperArm${suffix}`] = upperArm;

    const upperArmGeo = createAthleticLimb(c.upperArmLength + 0.02, [
      [0.0, 0.004],
      [0.08, 0.056],
      [0.24, 0.062],
      [0.48, 0.058],
      [0.78, 0.049],
      [0.95, 0.044],
      [1.0, 0.004],
    ]);
    const upperArmMesh = this._mesh(upperArmGeo, this.bodyMaterial, `UpperArmMesh${suffix}`);
    upperArmMesh.position.y = 0.01;
    upperArm.add(upperArmMesh);

    const forearm = new THREE.Group();
    forearm.name = `forearm${suffix}`;
    forearm.position.set(0, -c.upperArmLength, 0);
    upperArm.add(forearm);
    this.bones[`forearm${suffix}`] = forearm;

    const elbowJoint = this._mesh(new THREE.SphereGeometry(0.046, 18, 14), this.jointMaterial, `Elbow${suffix}`);
    forearm.add(elbowJoint);

    const forearmGeo = createAthleticLimb(c.forearmLength + 0.015, [
      [0.0, 0.004],
      [0.08, 0.045],
      [0.26, 0.051],
      [0.54, 0.045],
      [0.85, 0.035],
      [0.96, 0.032],
      [1.0, 0.004],
    ]);
    const forearmMesh = this._mesh(forearmGeo, this.bodyMaterial, `ForearmMesh${suffix}`);
    forearmMesh.position.y = 0.008;
    forearm.add(forearmMesh);

    const hand = new THREE.Group();
    hand.name = `hand${suffix}`;
    hand.position.set(0, -c.forearmLength, 0);
    forearm.add(hand);
    this.bones[`hand${suffix}`] = hand;

    const wristJoint = this._mesh(new THREE.SphereGeometry(0.031, 14, 12), this.jointMaterial, `Wrist${suffix}`);
    hand.add(wristJoint);

    const palmGeo = new THREE.CapsuleGeometry(0.030, 0.068, 8, 14);
    palmGeo.scale(0.62, 1.0, 1.32);
    const palm = this._mesh(palmGeo, this.accentMaterial, `HandMesh${suffix}`);
    palm.position.set(0, -0.058, 0.008);
    hand.add(palm);

    const thumbGeo = new THREE.CapsuleGeometry(0.013, 0.034, 6, 10);
    const thumb = this._mesh(thumbGeo, this.accentMaterial, `Thumb${suffix}`);
    thumb.position.set(0, -0.044, 0.048);
    thumb.rotation.x = -0.45;
    hand.add(thumb);
  }

  _buildLeg(suffix, side, hips) {
    const c = RIG_CONFIG;

    const hipSocket = new THREE.Group();
    hipSocket.name = `hipSocket${suffix}`;
    hipSocket.position.set(side * c.hipHalfWidth, -0.015, 0);
    hips.add(hipSocket);
    this.bones[`hipSocket${suffix}`] = hipSocket;

    const hipJoint = this._mesh(new THREE.SphereGeometry(0.084, 20, 16), this.jointMaterial, `HipJoint${suffix}`);
    hipSocket.add(hipJoint);

    const thigh = new THREE.Group();
    thigh.name = `thigh${suffix}`;
    hipSocket.add(thigh);
    this.bones[`thigh${suffix}`] = thigh;

    // Muscular contoured quad/hamstring silhouette
    const thighGeo = createAthleticLimb(c.thighLength + 0.03, [
      [0.0, 0.005],
      [0.08, 0.088],
      [0.24, 0.095],
      [0.44, 0.089],
      [0.72, 0.072],
      [0.92, 0.062],
      [1.0, 0.005],
    ]);
    const thighMesh = this._mesh(thighGeo, this.bodyMaterial, `ThighMesh${suffix}`);
    thighMesh.position.y = 0.018;
    thigh.add(thighMesh);

    const shin = new THREE.Group();
    shin.name = `shin${suffix}`;
    shin.position.set(0, -c.thighLength, 0);
    thigh.add(shin);
    this.bones[`shin${suffix}`] = shin;

    const kneeJoint = this._mesh(new THREE.SphereGeometry(0.062, 20, 16), this.jointMaterial, `KneeJoint${suffix}`);
    shin.add(kneeJoint);

    // Sculpted calf contour
    const shinGeo = createAthleticLimb(c.shinLength + 0.02, [
      [0.0, 0.005],
      [0.08, 0.060],
      [0.28, 0.071],
      [0.46, 0.068],
      [0.72, 0.052],
      [0.92, 0.044],
      [1.0, 0.004],
    ]);
    const shinMesh = this._mesh(shinGeo, this.bodyMaterial, `ShinMesh${suffix}`);
    shinMesh.position.y = 0.01;
    shin.add(shinMesh);

    const foot = new THREE.Group();
    foot.name = `foot${suffix}`;
    foot.position.set(0, -c.shinLength, 0);
    shin.add(foot);
    this.bones[`foot${suffix}`] = foot;

    const ankleJoint = this._mesh(new THREE.SphereGeometry(0.043, 16, 12), this.jointMaterial, `AnkleJoint${suffix}`);
    foot.add(ankleJoint);

    const soleH = 0.066;
    const midFootLen = c.heelOffset + c.ballOffset + 0.012;
    const midFootGeo = createSculptedFootPart(c.footWidth + 0.008, soleH, midFootLen, 0.040, 0.024);
    const midFoot = this._mesh(midFootGeo, this.accentMaterial, `FootMesh${suffix}`);
    midFoot.position.set(0, -c.ankleHeight, (c.ballOffset - c.heelOffset) * 0.5);
    foot.add(midFoot);

    const toe = new THREE.Group();
    toe.name = `toe${suffix}`;
    toe.position.set(0, -c.ankleHeight + soleH * 0.34, c.ballOffset);
    foot.add(toe);
    this.bones[`toe${suffix}`] = toe;

    const toeGeo = createSculptedFootPart(c.footWidth, soleH * 0.72, c.toeLength + 0.018, 0.014, 0.036);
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
    g.addColorStop(0, 'rgba(30, 34, 40, 0.38)');
    g.addColorStop(0.55, 'rgba(30, 34, 40, 0.14)');
    g.addColorStop(1, 'rgba(30, 34, 40, 0)');
    ctx.fillStyle = g;
    ctx.fillRect(0, 0, size, size);

    const tex = new THREE.CanvasTexture(canvas);
    const geo = new THREE.PlaneGeometry(1.22, 1.22);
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

  setMaterialMode(mode) {
    this.twoTone = mode === 'twotone';
    if (this.twoTone) {
      this.bodyMaterial.color.setHex(0x949aa3);
      this.jointMaterial.color.setHex(0x626872);
      this.accentMaterial.color.setHex(0x767c86);
      this.bodyMaterial.roughness = 0.50;
      this.jointMaterial.roughness = 0.62;
    } else {
      this.bodyMaterial.color.setHex(0x8d939b);
      this.jointMaterial.color.setHex(0x848a92);
      this.accentMaterial.color.setHex(0x888e96);
      this.bodyMaterial.roughness = 0.64;
      this.jointMaterial.roughness = 0.64;
    }
  }
}
