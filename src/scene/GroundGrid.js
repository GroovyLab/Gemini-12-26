import * as THREE from 'three';

/**
 * Generates a crisp procedural greybox floor grid texture (1m minor, 5m major).
 * Tiled cleanly with high anisotropy so lines stay razor-sharp at grazing angles.
 */
function createGridTexture(maxAnisotropy = 8) {
  const size = 1024;
  const cells = 5; // 5 meters per tile (1m minor cells, 5m major border)
  const canvas = document.createElement('canvas');
  canvas.width = size;
  canvas.height = size;
  const ctx = canvas.getContext('2d');

  // Subtle checkerboard of matte light-mid studio greys (reads depth & speed immediately)
  const cellPx = size / cells;
  for (let y = 0; y < cells; y++) {
    for (let x = 0; x < cells; x++) {
      ctx.fillStyle = (x + y) % 2 === 0 ? '#a9aeb5' : '#a1a6ad';
      ctx.fillRect(x * cellPx, y * cellPx, cellPx, cellPx);
    }
  }

  // Minor 0.5m hairline guides (very subtle)
  ctx.strokeStyle = 'rgba(72, 77, 84, 0.14)';
  ctx.lineWidth = 1;
  ctx.beginPath();
  for (let i = 1; i < cells * 2; i += 2) {
    const p = Math.round((i * cellPx) / 2) + 0.5;
    ctx.moveTo(p, 0);
    ctx.lineTo(p, size);
    ctx.moveTo(0, p);
    ctx.lineTo(size, p);
  }
  ctx.stroke();

  // Minor 1m grid lines
  ctx.strokeStyle = 'rgba(60, 65, 72, 0.28)';
  ctx.lineWidth = 2;
  ctx.beginPath();
  for (let i = 1; i < cells; i++) {
    const p = Math.round(i * cellPx);
    ctx.moveTo(p, 0);
    ctx.lineTo(p, size);
    ctx.moveTo(0, p);
    ctx.lineTo(size, p);
  }
  ctx.stroke();

  // Major 5m tile borders
  ctx.strokeStyle = 'rgba(42, 46, 52, 0.52)';
  ctx.lineWidth = 4;
  ctx.strokeRect(0, 0, size, size);

  // Subtle corner cross ticks at 5m intersections
  ctx.strokeStyle = 'rgba(32, 36, 42, 0.65)';
  ctx.lineWidth = 5;
  const tick = 18;
  ctx.beginPath();
  ctx.moveTo(0, 0);
  ctx.lineTo(tick, 0);
  ctx.moveTo(0, 0);
  ctx.lineTo(0, tick);
  ctx.stroke();

  const texture = new THREE.CanvasTexture(canvas);
  texture.wrapS = THREE.RepeatWrapping;
  texture.wrapT = THREE.RepeatWrapping;
  texture.colorSpace = THREE.SRGBColorSpace;
  texture.anisotropy = maxAnisotropy;

  const worldSize = 240;
  texture.repeat.set(worldSize / cells, worldSize / cells);
  return { texture, worldSize };
}

/**
 * Creates the greybox ground plane with subtle origin calibration markings.
 */
export function createGroundGrid(renderer) {
  const group = new THREE.Group();
  group.name = 'GroundGrid';

  const maxAniso = Math.min(16, renderer.capabilities.getMaxAnisotropy?.() || 8);
  const { texture, worldSize } = createGridTexture(maxAniso);

  const planeGeo = new THREE.PlaneGeometry(worldSize, worldSize);
  planeGeo.rotateX(-Math.PI / 2);

  const planeMat = new THREE.MeshStandardMaterial({
    map: texture,
    roughness: 0.9,
    metalness: 0.0,
  });

  const ground = new THREE.Mesh(planeGeo, planeMat);
  ground.name = 'GroundPlane';
  ground.receiveShadow = true;
  group.add(ground);

  // Subtle origin calibration rings (pure geometry, slightly lifted to prevent z-fighting)
  const ringMat = new THREE.MeshBasicMaterial({
    color: 0x454b54,
    transparent: true,
    opacity: 0.32,
    depthWrite: false,
  });

  for (const radius of [1.0, 2.5, 5.0]) {
    const geo = new THREE.RingGeometry(radius - 0.018, radius + 0.018, 96);
    geo.rotateX(-Math.PI / 2);
    const ring = new THREE.Mesh(geo, ringMat);
    ring.position.y = 0.004;
    group.add(ring);
  }

  // Origin axis hairline markers (X and Z subtly tinted grey-warm / grey-cool for orientation)
  const axisMatX = new THREE.MeshBasicMaterial({
    color: 0x6f5555,
    transparent: true,
    opacity: 0.38,
    depthWrite: false,
  });
  const axisMatZ = new THREE.MeshBasicMaterial({
    color: 0x4f5f72,
    transparent: true,
    opacity: 0.38,
    depthWrite: false,
  });

  const xLine = new THREE.Mesh(new THREE.PlaneGeometry(20, 0.025).rotateX(-Math.PI / 2), axisMatX);
  xLine.position.y = 0.005;
  group.add(xLine);

  const zLine = new THREE.Mesh(new THREE.PlaneGeometry(0.025, 20).rotateX(-Math.PI / 2), axisMatZ);
  zLine.position.y = 0.005;
  group.add(zLine);

  return { group, ground, worldSize };
}
