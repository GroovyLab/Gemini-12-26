import * as THREE from 'three';

/**
 * Clean untextured greybox obstacle course with solid collision & surface queries:
 * - Stepped plinth staircase directly ahead of spawn (instant jump playground)
 * - Side jump-gap decks & low vaulting boxes
 * - Smooth sloped ramp rising to a raised deck
 * - Per-foot ground height sampling so feet plant flush on blocks and ramps
 */
export class LevelGeometry {
  constructor() {
    this.group = new THREE.Group();
    this.group.name = 'LevelGeometry';

    this.boxes = []; // { minX, maxX, minZ, maxZ, height }
    this.ramps = []; // { minX, maxX, minZ, maxZ, startH, endH, axis: '+z'|'-z'|'+x'|'-x' }

    // Matte greybox materials matching studio aesthetic (zero textures)
    this.matSide = new THREE.MeshStandardMaterial({
      color: 0x828891,
      roughness: 0.84,
      metalness: 0.02,
    });
    this.matTop = new THREE.MeshStandardMaterial({
      color: 0x9aa0a8,
      roughness: 0.78,
      metalness: 0.02,
    });
    this.matAccent = new THREE.MeshStandardMaterial({
      color: 0x6f757e,
      roughness: 0.88,
      metalness: 0.02,
    });
    this.matEdge = new THREE.LineBasicMaterial({
      color: 0x4b515a,
      transparent: true,
      opacity: 0.42,
    });

    this._buildCourse();
  }

  _addBox(cx, cz, width, depth, height, mat = this.matSide) {
    const geo = new THREE.BoxGeometry(width, height, depth);
    const mats = [mat, mat, this.matTop, mat, mat, mat];
    const mesh = new THREE.Mesh(geo, mats);
    mesh.position.set(cx, height * 0.5, cz);
    mesh.castShadow = true;
    mesh.receiveShadow = true;
    this.group.add(mesh);

    // Subtle greybox edge wireframe so ledges & depth read crisply in motion
    const edges = new THREE.LineSegments(new THREE.EdgesGeometry(geo), this.matEdge);
    edges.position.copy(mesh.position);
    this.group.add(edges);

    this.boxes.push({
      minX: cx - width * 0.5,
      maxX: cx + width * 0.5,
      minZ: cz - depth * 0.5,
      maxZ: cz + depth * 0.5,
      height,
    });
  }

  /**
   * Builds a sloped wedge ramp rising from startH to endH along `axis` ('+z', '-z', '+x', '-x').
   */
  _addRamp(cx, cz, width, depth, startH, endH, axis = '+z') {
    const hw = width * 0.5;
    const hd = depth * 0.5;

    // Height at each corner (x, z)
    const getH = (x, z) => {
      if (axis === '+z') return startH + (endH - startH) * ((z + hd) / depth);
      if (axis === '-z') return startH + (endH - startH) * ((hd - z) / depth);
      if (axis === '+x') return startH + (endH - startH) * ((x + hw) / width);
      return startH + (endH - startH) * ((hw - x) / width);
    };

    const h00 = getH(-hw, -hd);
    const h10 = getH(hw, -hd);
    const h11 = getH(hw, hd);
    const h01 = getH(-hw, hd);

    // Construct prism vertices manually with exact outward normals
    const verts = new Float32Array([
      // Top slope face (CCW viewed from above)
      -hw, h00, -hd,  -hw, h01, hd,   hw, h11, hd,
      -hw, h00, -hd,   hw, h11, hd,   hw, h10, -hd,
      // Front (+Z)
      -hw, 0, hd,      hw, 0, hd,     hw, h11, hd,
      -hw, 0, hd,      hw, h11, hd,   -hw, h01, hd,
      // Back (-Z)
      hw, 0, -hd,     -hw, 0, -hd,   -hw, h00, -hd,
      hw, 0, -hd,     -hw, h00, -hd,  hw, h10, -hd,
      // Left (-X)
      -hw, 0, -hd,    -hw, 0, hd,    -hw, h01, hd,
      -hw, 0, -hd,    -hw, h01, hd,  -hw, h00, -hd,
      // Right (+X)
      hw, 0, hd,       hw, 0, -hd,    hw, h10, -hd,
      hw, 0, hd,       hw, h10, -hd,  hw, h11, hd,
    ]);

    const geo = new THREE.BufferGeometry();
    geo.setAttribute('position', new THREE.BufferAttribute(verts, 3));
    geo.computeVertexNormals();

    const mesh = new THREE.Mesh(geo, this.matSide);
    mesh.position.set(cx, 0, cz);
    mesh.castShadow = true;
    mesh.receiveShadow = true;
    this.group.add(mesh);

    const edges = new THREE.LineSegments(new THREE.EdgesGeometry(geo), this.matEdge);
    edges.position.set(cx, 0, cz);
    this.group.add(edges);

    this.ramps.push({
      minX: cx - hw,
      maxX: cx + hw,
      minZ: cz - hd,
      maxZ: cz + hd,
      startH,
      endH,
      axis,
    });
  }

  _buildCourse() {
    // 1. Welcoming stepped jump pyramid directly ahead of spawn (+Z)
    this._addBox(0, 5.4, 3.6, 2.2, 0.50);
    this._addBox(0, 8.0, 3.6, 2.4, 1.00, this.matAccent);
    this._addBox(0, 10.9, 3.8, 2.8, 1.55);
    this._addBox(0, 14.3, 3.8, 3.2, 1.00, this.matAccent);

    // 2. Left-side quick low blocks & gap jump challenge (+X in character frame is left)
    this._addBox(4.8, 5.2, 2.2, 2.2, 0.65);
    this._addBox(5.2, 9.2, 2.8, 2.8, 1.15, this.matAccent);
    // 2.6m sprint jump gap between Z=10.6 and Z=13.2
    this._addBox(5.2, 14.6, 2.8, 2.8, 1.15);
    this._addBox(5.2, 18.2, 2.6, 2.6, 1.95, this.matAccent);

    // 3. Right-side ramp leading up to a high overlook deck (-X is right)
    this._addRamp(-5.2, 6.8, 2.8, 5.4, 0.0, 1.45, '+z');
    this._addBox(-5.2, 11.2, 3.0, 3.4, 1.45, this.matAccent);
    // Stepping stone off the side of the overlook
    this._addBox(-8.6, 11.2, 2.2, 2.2, 0.78);

    // 4. Low quick-hop hurdles close to origin for testing rapid run+jump flow
    this._addBox(3.4, 2.2, 1.6, 0.9, 0.42, this.matAccent);
    this._addBox(-3.2, 2.2, 1.6, 1.0, 0.55);
  }

  _rampHeightAt(ramp, x, z) {
    const w = ramp.maxX - ramp.minX;
    const d = ramp.maxZ - ramp.minZ;
    let t = 0;
    if (ramp.axis === '+z') t = (z - ramp.minZ) / d;
    else if (ramp.axis === '-z') t = (ramp.maxZ - z) / d;
    else if (ramp.axis === '+x') t = (x - ramp.minX) / w;
    else t = (ramp.maxX - x) / w;
    t = Math.max(0, Math.min(1, t));
    return ramp.startH + (ramp.endH - ramp.startH) * t;
  }

  /**
   * Returns highest walkable surface beneath (x, z) that is at or below `refY + stepTolerance`.
   * Used both for character grounding and per-foot IK height alignment.
   */
  getGroundHeightAt(x, z, refY = 0, stepTolerance = 0.34, pad = 0.0) {
    let best = 0;
    const maxY = refY + stepTolerance;

    for (let i = 0; i < this.boxes.length; i++) {
      const b = this.boxes[i];
      if (x >= b.minX - pad && x <= b.maxX + pad && z >= b.minZ - pad && z <= b.maxZ + pad) {
        if (b.height <= maxY && b.height > best) {
          best = b.height;
        }
      }
    }

    for (let i = 0; i < this.ramps.length; i++) {
      const r = this.ramps[i];
      if (x >= r.minX - pad && x <= r.maxX + pad && z >= r.minZ - pad && z <= r.maxZ + pad) {
        const h = this._rampHeightAt(r, x, z);
        if (h <= maxY && h > best) {
          best = h;
        }
      }
    }

    return best;
  }

  /**
   * Smoothly pushes the character cylinder horizontally out of any box/ramp sides
   * that are taller than `posY + stepTolerance`. Allows effortless sliding along walls!
   */
  resolveHorizontalCollisions(pos, radius = 0.28, stepTolerance = 0.32) {
    const maxStepY = pos.y + stepTolerance;

    for (let i = 0; i < this.boxes.length; i++) {
      const b = this.boxes[i];
      if (b.height <= maxStepY) continue;

      const closestX = Math.max(b.minX, Math.min(pos.x, b.maxX));
      const closestZ = Math.max(b.minZ, Math.min(pos.z, b.maxZ));
      const dx = pos.x - closestX;
      const dz = pos.z - closestZ;
      const distSq = dx * dx + dz * dz;

      if (distSq < radius * radius) {
        if (distSq > 1e-8) {
          const dist = Math.sqrt(distSq);
          const push = radius - dist;
          pos.x += (dx / dist) * push;
          pos.z += (dz / dist) * push;
        } else {
          // Center inside box: eject out nearest edge
          const penLeft = Math.abs(pos.x - b.minX);
          const penRight = Math.abs(b.maxX - pos.x);
          const penBack = Math.abs(pos.z - b.minZ);
          const penFront = Math.abs(b.maxZ - pos.z);
          const m = Math.min(penLeft, penRight, penBack, penFront);
          if (m === penLeft) pos.x = b.minX - radius;
          else if (m === penRight) pos.x = b.maxX + radius;
          else if (m === penBack) pos.z = b.minZ - radius;
          else pos.z = b.maxZ + radius;
        }
      }
    }

    // Solid side walls of ramps (never block the walkable low entry edge!)
    for (let i = 0; i < this.ramps.length; i++) {
      const r = this.ramps[i];
      const clampedX = Math.max(r.minX, Math.min(pos.x, r.maxX));
      const clampedZ = Math.max(r.minZ, Math.min(pos.z, r.maxZ));
      const surfH = this._rampHeightAt(r, clampedX, clampedZ);
      if (surfH <= maxStepY) continue;

      const dx = pos.x - clampedX;
      const dz = pos.z - clampedZ;
      const distSq = dx * dx + dz * dz;
      if (distSq < radius * radius && distSq > 1e-8) {
        const dist = Math.sqrt(distSq);
        const push = radius - dist;
        pos.x += (dx / dist) * push;
        pos.z += (dz / dist) * push;
      }
    }
  }
}
