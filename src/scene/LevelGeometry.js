import * as THREE from 'three';

/**
 * Greybox parkour & animation test course with:
 * - Waist-high thin Vault Barriers (speed-vault right over with Space!)
 * - Mid/high Mantle Blocks (grab ledge & pull up onto the deck!)
 * - Tall Climbable Wall with subtle grip strips (hand-over-hand climb + auto-mantle at top!)
 * - Stepped platforms & smooth sloped ramp
 * - Exact surface height/normal, wall proximity, and parkour edge queries
 */
export class LevelGeometry {
  constructor() {
    this.group = new THREE.Group();
    this.group.name = 'LevelGeometry';

    this.boxes = []; // { minX, maxX, minZ, maxZ, height, climbable }
    this.ramps = []; // { minX, maxX, minZ, maxZ, startH, endH, axis, nx, ny, nz }

    this.matSide = new THREE.MeshStandardMaterial({
      color: 0x828891,
      roughness: 0.84,
      metalness: 0.02,
    });
    this.matTop = new THREE.MeshStandardMaterial({
      color: 0x9ca2aa,
      roughness: 0.78,
      metalness: 0.02,
    });
    this.matAccent = new THREE.MeshStandardMaterial({
      color: 0x6f757e,
      roughness: 0.88,
      metalness: 0.02,
    });
    this.matVaultTop = new THREE.MeshStandardMaterial({
      color: 0xb0b5bd,
      roughness: 0.72,
      metalness: 0.04,
    });
    this.matGrip = new THREE.MeshStandardMaterial({
      color: 0x5c626b,
      roughness: 0.9,
      metalness: 0.05,
    });
    this.matEdge = new THREE.LineBasicMaterial({
      color: 0x4b515a,
      transparent: true,
      opacity: 0.44,
    });

    this._buildCourse();
  }

  _addBox(cx, cz, width, depth, height, opts = {}) {
    const mat = opts.mat || this.matSide;
    const topMat = opts.topMat || this.matTop;
    const climbable = Boolean(opts.climbable);

    const geo = new THREE.BoxGeometry(width, height, depth);
    const mats = [mat, mat, topMat, mat, mat, mat];
    const mesh = new THREE.Mesh(geo, mats);
    mesh.position.set(cx, height * 0.5, cz);
    mesh.castShadow = true;
    mesh.receiveShadow = true;
    this.group.add(mesh);

    const edges = new THREE.LineSegments(new THREE.EdgesGeometry(geo), this.matEdge);
    edges.position.copy(mesh.position);
    this.group.add(edges);

    // Subtle horizontal recessed-look grip strips on climbable walls (no textures!)
    if (climbable) {
      const stripGeo = new THREE.BoxGeometry(width * 0.92, 0.055, depth + 0.035);
      for (let y = 0.75; y < height - 0.35; y += 0.58) {
        const strip = new THREE.Mesh(stripGeo, this.matGrip);
        strip.position.set(cx, y, cz);
        strip.receiveShadow = true;
        this.group.add(strip);
      }
      // Crisp top coping trim reading as a grabbable ledge
      const copingGeo = new THREE.BoxGeometry(width + 0.04, 0.08, depth + 0.04);
      const coping = new THREE.Mesh(copingGeo, this.matVaultTop);
      coping.position.set(cx, height - 0.04, cz);
      coping.castShadow = true;
      coping.receiveShadow = true;
      this.group.add(coping);
    }

    this.boxes.push({
      minX: cx - width * 0.5,
      maxX: cx + width * 0.5,
      minZ: cz - depth * 0.5,
      maxZ: cz + depth * 0.5,
      height,
      width,
      depth,
      cx,
      cz,
      climbable,
    });
  }

  _addRamp(cx, cz, width, depth, startH, endH, axis = '+z') {
    const hw = width * 0.5;
    const hd = depth * 0.5;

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

    const verts = new Float32Array([
      -hw, h00, -hd,  -hw, h01, hd,   hw, h11, hd,
      -hw, h00, -hd,   hw, h11, hd,   hw, h10, -hd,
      -hw, 0, hd,      hw, 0, hd,     hw, h11, hd,
      -hw, 0, hd,      hw, h11, hd,   -hw, h01, hd,
      hw, 0, -hd,     -hw, 0, -hd,   -hw, h00, -hd,
      hw, 0, -hd,     -hw, h00, -hd,  hw, h10, -hd,
      -hw, 0, -hd,    -hw, 0, hd,    -hw, h01, hd,
      -hw, 0, -hd,    -hw, h01, hd,  -hw, h00, -hd,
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

    const slope = endH - startH;
    let nx = 0;
    let ny = 1;
    let nz = 0;
    if (axis === '+z') nz = -slope / depth;
    else if (axis === '-z') nz = slope / depth;
    else if (axis === '+x') nx = -slope / width;
    else nx = slope / width;
    const nLen = Math.hypot(nx, ny, nz) || 1;

    this.ramps.push({
      minX: cx - hw,
      maxX: cx + hw,
      minZ: cz - hd,
      maxZ: cz + hd,
      startH,
      endH,
      axis,
      nx: nx / nLen,
      ny: ny / nLen,
      nz: nz / nLen,
    });
  }

  _buildCourse() {
    // 1. Center Parkour Flow Lane (straight ahead from spawn!):
    //    Thin Vault Barrier (0.98m, 0.42m deep) -> Mantle Block (1.82m) -> Tall Climbable Wall (3.85m)
    this._addBox(0, 4.6, 3.6, 0.42, 0.98, { mat: this.matAccent, topMat: this.matVaultTop });
    this._addBox(0, 9.2, 3.8, 2.5, 1.82, { mat: this.matSide, topMat: this.matVaultTop, climbable: false });
    this._addBox(0, 15.2, 5.0, 2.8, 3.85, { mat: this.matAccent, topMat: this.matVaultTop, climbable: true });

    // 2. Left-side auto-step / low-mantle / mid-catch / rapid speed-vault combo lane (+X is left facing +Z)
    this._addBox(4.8, 4.6, 2.8, 2.0, 0.50);
    this._addBox(4.8, 7.2, 2.8, 2.2, 1.02, { mat: this.matAccent });
    this._addBox(4.8, 10.1, 3.0, 2.4, 1.58);
    // Thin low hurdle for rapid run-vault combos
    this._addBox(4.8, 14.0, 3.2, 0.40, 0.88, { mat: this.matAccent, topMat: this.matVaultTop });

    // 3. Right-side smooth sloped ramp -> overlook deck -> gap leap to chest-height catch block (-X is right facing +Z)
    this._addRamp(-5.4, 6.8, 2.9, 5.6, 0.0, 1.48, '+z');
    this._addBox(-5.4, 11.4, 3.1, 3.6, 1.48, { mat: this.matAccent });
    this._addBox(-5.4, 16.4, 3.1, 2.6, 1.48, { mat: this.matSide, topMat: this.matVaultTop });
    // Connect overlook toward a side climbable pillar
    this._addBox(-9.0, 11.4, 2.4, 2.4, 2.75, { mat: this.matSide, topMat: this.matVaultTop, climbable: true });

    // 4. Close quick-vault & climb/bump walls near origin
    this._addBox(3.8, 2.0, 2.2, 0.40, 0.90, { mat: this.matAccent, topMat: this.matVaultTop });
    this._addBox(-8.6, 3.8, 1.4, 3.8, 2.38, { mat: this.matSide, topMat: this.matVaultTop, climbable: true });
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

  getGroundInfoAt(x, z, refY = 0, stepTolerance = 0.34, pad = 0.0) {
    let bestH = 0;
    let nx = 0;
    let ny = 1;
    let nz = 0;
    const maxY = refY + stepTolerance;

    for (let i = 0; i < this.boxes.length; i++) {
      const b = this.boxes[i];
      if (x >= b.minX - pad && x <= b.maxX + pad && z >= b.minZ - pad && z <= b.maxZ + pad) {
        if (b.height <= maxY && b.height > bestH) {
          bestH = b.height;
          nx = 0;
          ny = 1;
          nz = 0;
        }
      }
    }

    for (let i = 0; i < this.ramps.length; i++) {
      const r = this.ramps[i];
      if (x >= r.minX - pad && x <= r.maxX + pad && z >= r.minZ - pad && z <= r.maxZ + pad) {
        const h = this._rampHeightAt(r, x, z);
        if (h <= maxY && h > bestH) {
          bestH = h;
          nx = r.nx;
          ny = r.ny;
          nz = r.nz;
        }
      }
    }

    return { height: bestH, nx, ny, nz };
  }

  getGroundHeightAt(x, z, refY = 0, stepTolerance = 0.34, pad = 0.0) {
    return this.getGroundInfoAt(x, z, refY, stepTolerance, pad).height;
  }

  /**
   * Checks whether (x, z) is perched near the edge of an elevated surface (refY).
   * Returns { nearEdge, nx, nz, depth } where (nx, nz) points INWARD toward solid ground.
   */
  getEdgeDropInfo(x, z, refY = 0, probeDist = 0.46) {
    if (refY < 0.18) {
      return { nearEdge: false, nx: 0, nz: 0, depth: 0 };
    }

    let sumInX = 0;
    let sumInZ = 0;
    let maxDrop = 0;
    let drops = 0;
    const dirs = 8;

    for (let i = 0; i < dirs; i++) {
      const a = (i / dirs) * Math.PI * 2;
      const dx = Math.cos(a);
      const dz = Math.sin(a);
      const h = this.getGroundHeightAt(x + dx * probeDist, z + dz * probeDist, refY, 0.24, 0.0);
      const drop = refY - h;
      if (drop > 0.22) {
        sumInX -= dx * drop;
        sumInZ -= dz * drop;
        if (drop > maxDrop) maxDrop = drop;
        drops++;
      }
    }

    if (drops === 0) {
      return { nearEdge: false, nx: 0, nz: 0, depth: 0 };
    }

    const len = Math.hypot(sumInX, sumInZ);
    const nx = len > 1e-4 ? sumInX / len : 0;
    const nz = len > 1e-4 ? sumInZ / len : 0;
    return {
      nearEdge: true,
      nx,
      nz,
      depth: maxDrop,
    };
  }

  /**
   * Pulls a foot target gently inward if it would overhang past an elevated drop-off edge.
   */
  clampFootToLedge(footX, footZ, hipX, hipZ, refY) {
    if (refY < 0.18) return { x: footX, z: footZ, clamped: false };
    const footH = this.getGroundHeightAt(footX, footZ, refY, 0.24, -0.02);
    if (refY - footH <= 0.22) {
      return { x: footX, z: footZ, clamped: false };
    }
    // Binary search along segment back toward hip center to keep sole on solid surface
    let lo = 0;
    let hi = 1;
    for (let i = 0; i < 6; i++) {
      const mid = (lo + hi) * 0.5;
      const tx = hipX + (footX - hipX) * mid;
      const tz = hipZ + (footZ - hipZ) * mid;
      const th = this.getGroundHeightAt(tx, tz, refY, 0.24, -0.04);
      if (refY - th <= 0.22) lo = mid;
      else hi = mid;
    }
    return {
      x: hipX + (footX - hipX) * Math.max(0.18, lo),
      z: hipZ + (footZ - hipZ) * Math.max(0.18, lo),
      clamped: true,
    };
  }

  /**
   * 4-Probe Traversal Geometry Scanner & 6-Tier State Classifier (Section 4):
   * 1) Forward obstacle sweep (ankle -> +2.75m) -> wall normal & distance
   * 2) Top-down ledge scan behind wall face -> exact P_ledge & relative height H_rel
   * 3) Obstacle depth probe (0.55m inward) -> thin rail/barrier vs solid deck
   * 4) Top clearance check -> ensures headroom to stand/crouch on top
   *
   * Tiers: 'autoStep' | 'vault' | 'lowMantle' | 'forearmSlam' | 'midCatch' | 'overheadHang' | 'climb'
   */
  findParkourTarget(pos, dirX, dirZ, maxDist = 1.15, opts = {}) {
    const isAirborne = Boolean(opts.isAirborne);
    const horizSpeed = opts.horizSpeed ?? 0;
    const capsuleRadius = opts.capsuleRadius ?? 0.34;
    let best = null;
    let bestDist = maxDist;

    for (let i = 0; i < this.boxes.length; i++) {
      const b = this.boxes[i];
      const relH = b.height - pos.y;
      if (relH < 0.25) continue;

      // Probe 1: Forward obstacle sweep toward nearest footprint face
      const cx = Math.max(b.minX, Math.min(pos.x, b.maxX));
      const cz = Math.max(b.minZ, Math.min(pos.z, b.maxZ));
      const dx = pos.x - cx;
      const dz = pos.z - cz;
      const dist = Math.hypot(dx, dz);

      if (dist > bestDist || dist < 1e-4) continue;

      let nx = 0;
      let nz = 0;
      if (Math.abs(dx) >= Math.abs(dz)) nx = dx > 0 ? 1 : -1;
      else nz = dz > 0 ? 1 : -1;

      const facingDot = -(dirX * nx + dirZ * nz);
      if (facingDot < 0.40) continue;

      // Probe 2: Top-down ledge scan just behind the wall face
      const wallX = nx !== 0 ? (nx > 0 ? b.maxX : b.minX) : cx;
      const wallZ = nz !== 0 ? (nz > 0 ? b.maxZ : b.minZ) : cz;
      const ledgeX = wallX - nx * 0.14;
      const ledgeZ = wallZ - nz * 0.14;
      const topY = this.getGroundHeightAt(ledgeX, ledgeZ, b.height + 0.2, 0.35, 0.02);

      // Probe 3: Obstacle depth probe (0.55m past edge) -> thin barrier vs solid surface
      const depthProbeX = wallX - nx * 0.55;
      const depthProbeZ = wallZ - nz * 0.55;
      const behindH = this.getGroundHeightAt(depthProbeX, depthProbeZ, topY + 0.15, 0.25, 0.0);
      const depthAlongNormal = nx !== 0 ? b.width : b.depth;
      const isThinBarrier = depthAlongNormal <= 0.48 || (topY - behindH > 0.35);

      // Probe 4: Top clearance check (make sure no taller box sits immediately on the landing spot)
      const landCheckX = isThinBarrier ? wallX - nx * (depthAlongNormal + 0.72) : wallX - nx * 0.45;
      const landCheckZ = isThinBarrier ? wallZ - nz * (depthAlongNormal + 0.72) : wallZ - nz * 0.45;
      const headroomObstacle = this.getGroundHeightAt(landCheckX, landCheckZ, topY + 1.35, 0.1, -0.05);
      if (headroomObstacle > topY + 0.45 && !isThinBarrier) continue;

      // Exact top-down surface Y for landing foot placement
      const landY = isThinBarrier
        ? this.getGroundHeightAt(landCheckX, landCheckZ, topY, 0.35, 0.05)
        : topY;

      let type = null;
      if (!isAirborne && relH >= 0.25 && relH <= 0.65 && horizSpeed >= 2.2) {
        type = 'autoStep';
      } else if (!isAirborne && relH >= 0.70 && relH <= 1.25 && isThinBarrier && horizSpeed >= 2.0) {
        type = 'vault';
      } else if (!isAirborne && relH >= 0.70 && relH <= 1.35 && !isThinBarrier) {
        type = 'lowMantle';
      } else if (isAirborne && relH >= 1.05 && relH <= 1.55 && !isThinBarrier && horizSpeed > 3.5) {
        type = 'forearmSlam';
      } else if (relH >= 1.25 && relH <= 2.05 && !isThinBarrier) {
        type = 'midCatch';
      } else if (relH >= 2.05 && relH <= 2.75 && !isThinBarrier) {
        type = 'overheadHang';
      } else if (relH > 2.75 && b.climbable) {
        type = 'climb';
      } else if (isAirborne && relH >= 0.70 && relH <= 1.25 && isThinBarrier) {
        type = 'vault';
      } else if (relH >= 0.65 && relH <= 1.35 && !isThinBarrier) {
        type = 'lowMantle';
      }

      if (!type) continue;

      // Guarantee hang root stays strictly OUTSIDE wall plane (P0-3)
      const hangDist = capsuleRadius + 0.08;
      bestDist = dist;
      best = {
        type,
        box: b,
        nx,
        nz,
        wallX,
        wallZ,
        hangX: wallX + nx * hangDist,
        hangZ: wallZ + nz * hangDist,
        ledgeX,
        ledgeZ,
        handAnchorX: wallX - nx * Math.min(depthAlongNormal * 0.5, 0.21),
        handAnchorZ: wallZ - nz * Math.min(depthAlongNormal * 0.5, 0.21),
        topY,
        landX: landCheckX,
        landY,
        landZ: landCheckZ,
        dist,
        relHeight: relH,
        depth: depthAlongNormal,
        isThinBarrier,
      };
    }

    return best;
  }

  /**
   * Probes exact top ledge surface height for left/right hand IK snapping (Section 5A).
   */
  sampleLedgeSurface(ledgeX, ledgeZ, refY) {
    const info = this.getGroundInfoAt(ledgeX, ledgeZ, refY + 0.25, 0.35, 0.06);
    return { y: info.height > 0.01 ? info.height : refY, nx: info.nx, ny: info.ny, nz: info.nz };
  }

  /**
   * Horizontal wall-contact raycast for climbing Foot IK (Section 5A).
   * Returns { hit, x, y, z, nx, nz, dist } so soles press flush against actual wall face.
   */
  raycastHorizontalWall(ox, oy, oz, dirX, dirZ, maxDist = 0.45) {
    const len = Math.hypot(dirX, dirZ) || 1;
    const dx = dirX / len;
    const dz = dirZ / len;
    let bestT = maxDist;
    let hit = null;

    for (let i = 0; i < this.boxes.length; i++) {
      const b = this.boxes[i];
      if (oy < 0 || oy > b.height) continue;

      let tMin = 0;
      let tMax = bestT;
      let hitNx = 0;
      let hitNz = 0;

      // X slab
      if (Math.abs(dx) < 1e-6) {
        if (ox < b.minX || ox > b.maxX) continue;
      } else {
        const inv = 1 / dx;
        let t1 = (b.minX - ox) * inv;
        let t2 = (b.maxX - ox) * inv;
        let n1 = -1;
        if (t1 > t2) { const tmp = t1; t1 = t2; t2 = tmp; n1 = 1; }
        if (t1 > tMin) { tMin = t1; hitNx = n1; hitNz = 0; }
        if (t2 < tMax) tMax = t2;
        if (tMin > tMax) continue;
      }

      // Z slab
      if (Math.abs(dz) < 1e-6) {
        if (oz < b.minZ || oz > b.maxZ) continue;
      } else {
        const inv = 1 / dz;
        let t1 = (b.minZ - oz) * inv;
        let t2 = (b.maxZ - oz) * inv;
        let n1 = -1;
        if (t1 > t2) { const tmp = t1; t1 = t2; t2 = tmp; n1 = 1; }
        if (t1 > tMin) { tMin = t1; hitNx = 0; hitNz = n1; }
        if (t2 < tMax) tMax = t2;
        if (tMin > tMax) continue;
      }

      if (tMin >= 0 && tMin < bestT) {
        bestT = tMin;
        hit = {
          hit: true,
          x: ox + dx * tMin,
          y: oy,
          z: oz + dz * tMin,
          nx: hitNx,
          nz: hitNz,
          dist: tMin,
        };
      }
    }
    return hit;
  }

  /**
   * Analytic swept-sphere (Minkowski-inflated AABB) camera anti-occlusion test (P0-4).
   * Prevents camera clipping behind blocks or walls during drops and climbs.
   */
  sphereCastCamera(originX, originY, originZ, targetX, targetY, targetZ, radius = 0.22) {
    const dx = targetX - originX;
    const dy = targetY - originY;
    const dz = targetZ - originZ;
    const maxLen = Math.hypot(dx, dy, dz);
    if (maxLen < 1e-4) return null;

    let bestT = 1.0;
    let bestNx = 0;
    let bestNy = 0;
    let bestNz = 0;
    let hit = false;

    for (let i = 0; i < this.boxes.length; i++) {
      const b = this.boxes[i];
      const minX = b.minX - radius;
      const maxX = b.maxX + radius;
      const minY = -radius;
      const maxY = b.height + radius;
      const minZ = b.minZ - radius;
      const maxZ = b.maxZ + radius;

      // Skip if camera origin is already slightly inside inflated margin to avoid self-lock
      if (
        originX > minX && originX < maxX &&
        originY > minY && originY < maxY &&
        originZ > minZ && originZ < maxZ
      ) {
        continue;
      }

      let tMin = 0;
      let tMax = bestT;
      let nx = 0;
      let ny = 0;
      let nz = 0;

      const slabs = [
        [originX, dx, minX, maxX, 1, 0, 0],
        [originY, dy, minY, maxY, 0, 1, 0],
        [originZ, dz, minZ, maxZ, 0, 0, 1],
      ];
      let missed = false;
      for (let s = 0; s < 3; s++) {
        const [o, d, lo, hi, ax, ay, az] = slabs[s];
        if (Math.abs(d) < 1e-6) {
          if (o < lo || o > hi) { missed = true; break; }
        } else {
          const inv = 1 / d;
          let t1 = (lo - o) * inv;
          let t2 = (hi - o) * inv;
          let sign = -1;
          if (t1 > t2) { const tmp = t1; t1 = t2; t2 = tmp; sign = 1; }
          if (t1 > tMin) { tMin = t1; nx = ax * sign; ny = ay * sign; nz = az * sign; }
          if (t2 < tMax) tMax = t2;
          if (tMin > tMax) { missed = true; break; }
        }
      }
      if (!missed && tMin > 0.02 && tMin < bestT) {
        bestT = tMin;
        bestNx = nx;
        bestNy = ny;
        bestNz = nz;
        hit = true;
      }
    }

    if (!hit) return null;
    return {
      hit: true,
      t: bestT,
      dist: bestT * maxLen,
      x: originX + dx * bestT,
      y: originY + dy * bestT,
      z: originZ + dz * bestT,
      nx: bestNx,
      ny: bestNy,
      nz: bestNz,
    };
  }

  /**
   * Returns nearest vertical wall surface within `radius` (for wall-brush arm tuck
   * preventing hands/arms from clipping into solid walls when sliding close).
   */
  getWallProximity(pos, radius = 0.72) {
    let bestDist = radius;
    let found = null;
    const minWallY = pos.y + 0.55;

    for (let i = 0; i < this.boxes.length; i++) {
      const b = this.boxes[i];
      if (b.height <= minWallY) continue;
      const cx = Math.max(b.minX, Math.min(pos.x, b.maxX));
      const cz = Math.max(b.minZ, Math.min(pos.z, b.maxZ));
      const dx = pos.x - cx;
      const dz = pos.z - cz;
      const dist = Math.hypot(dx, dz);
      if (dist > 1e-4 && dist < bestDist) {
        bestDist = dist;
        found = { dist, nx: dx / dist, nz: dz / dist };
      }
    }
    return found;
  }

  resolveHorizontalCollisions(pos, radius = 0.38, stepTolerance = 0.30) {
    const maxStepY = pos.y + stepTolerance;
    let hit = false;
    let hitNx = 0;
    let hitNz = 0;
    let maxPen = 0;
    let maxHitHeight = 0;

    for (let i = 0; i < this.boxes.length; i++) {
      const b = this.boxes[i];
      if (b.height <= maxStepY) continue;

      const closestX = Math.max(b.minX, Math.min(pos.x, b.maxX));
      const closestZ = Math.max(b.minZ, Math.min(pos.z, b.maxZ));
      const dx = pos.x - closestX;
      const dz = pos.z - closestZ;
      const distSq = dx * dx + dz * dz;

      if (distSq < radius * radius) {
        let nx = 0;
        let nz = 0;
        let push = 0;
        if (distSq > 1e-8) {
          const dist = Math.sqrt(distSq);
          nx = dx / dist;
          nz = dz / dist;
          push = radius - dist;
        } else {
          const penLeft = Math.abs(pos.x - b.minX);
          const penRight = Math.abs(b.maxX - pos.x);
          const penBack = Math.abs(pos.z - b.minZ);
          const penFront = Math.abs(b.maxZ - pos.z);
          const m = Math.min(penLeft, penRight, penBack, penFront);
          if (m === penLeft) { nx = -1; push = penLeft + radius; pos.x = b.minX - radius; }
          else if (m === penRight) { nx = 1; push = penRight + radius; pos.x = b.maxX + radius; }
          else if (m === penBack) { nz = -1; push = penBack + radius; pos.z = b.minZ - radius; }
          else { nz = 1; push = penFront + radius; pos.z = b.maxZ + radius; }
        }
        if (distSq > 1e-8) {
          pos.x += nx * push;
          pos.z += nz * push;
        }
        hit = true;
        if (b.height > maxHitHeight) maxHitHeight = b.height;
        if (push > maxPen) {
          maxPen = push;
          hitNx = nx;
          hitNz = nz;
        }
      }
    }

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
        const nx = dx / dist;
        const nz = dz / dist;
        const push = radius - dist;
        pos.x += nx * push;
        pos.z += nz * push;
        hit = true;
        if (surfH > maxHitHeight) maxHitHeight = surfH;
        if (push > maxPen) {
          maxPen = push;
          hitNx = nx;
          hitNz = nz;
        }
      }
    }

    return { hit, nx: hitNx, nz: hitNz, depth: maxPen, height: maxHitHeight };
  }
}
