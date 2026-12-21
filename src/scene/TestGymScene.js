import * as THREE from 'three';
import { createGroundGrid } from './GroundGrid.js';

/**
 * Classic neutral greybox studio environment:
 * - Seamless vertical studio sky dome gradient
 * - Distance fog blending the grid edge cleanly into the horizon
 * - Texel-snapped directional shadow light that tracks the character
 *   (prevents shadow shimmering/crawling during motion)
 * - Optional scale-reference greybox blocks placed around the perimeter
 */
export class TestGymScene {
  constructor(renderer) {
    this.scene = new THREE.Scene();
    this.scene.background = new THREE.Color('#cfd3d8');
    this.scene.fog = new THREE.Fog('#cfd3d8', 24, 92);

    this._createSkyDome();
    this._createLighting();

    const { group: gridGroup, ground } = createGroundGrid(renderer);
    this.gridGroup = gridGroup;
    this.ground = ground;
    this.scene.add(gridGroup);

    this.referenceProps = this._createReferenceProps();
    this.referenceProps.visible = false;
    this.scene.add(this.referenceProps);

    this._shadowSnapTarget = new THREE.Vector3();
    this._sunOffset = new THREE.Vector3(9, 16, 11);
  }

  _createSkyDome() {
    const geo = new THREE.SphereGeometry(120, 32, 20);
    const mat = new THREE.ShaderMaterial({
      side: THREE.BackSide,
      depthWrite: false,
      uniforms: {
        topColor: { value: new THREE.Color('#b4bac3') },
        horizonColor: { value: new THREE.Color('#d6dae0') },
        bottomColor: { value: new THREE.Color('#9ea4ad') },
      },
      vertexShader: `
        varying vec3 vWorldPos;
        void main() {
          vec4 worldPos = modelMatrix * vec4(position, 1.0);
          vWorldPos = worldPos.xyz;
          gl_Position = projectionMatrix * viewMatrix * worldPos;
        }
      `,
      fragmentShader: `
        uniform vec3 topColor;
        uniform vec3 horizonColor;
        uniform vec3 bottomColor;
        varying vec3 vWorldPos;
        void main() {
          float h = normalize(vWorldPos).y;
          vec3 col = h >= 0.0
            ? mix(horizonColor, topColor, pow(clamp(h, 0.0, 1.0), 0.65))
            : mix(horizonColor, bottomColor, pow(clamp(-h, 0.0, 1.0), 0.5));
          gl_FragColor = vec4(col, 1.0);
        }
      `,
    });
    const dome = new THREE.Mesh(geo, mat);
    dome.name = 'SkyDome';
    this.scene.add(dome);
    this.skyDome = dome;
  }

  _createLighting() {
    // Soft ambient studio bounce
    const hemi = new THREE.HemisphereLight('#f2f4f7', '#6d727a', 0.92);
    hemi.position.set(0, 20, 0);
    this.scene.add(hemi);

    // Subtle global fill so shadow side keeps sculptural readability
    const amb = new THREE.AmbientLight('#dcdfe4', 0.22);
    this.scene.add(amb);

    // Key sun light with tight texel-snapped shadow frustum
    const keyLight = new THREE.DirectionalLight('#ffffff', 1.45);
    keyLight.position.set(9, 16, 11);
    keyLight.castShadow = true;
    keyLight.shadow.mapSize.set(2048, 2048);

    const d = 12;
    keyLight.shadow.camera.left = -d;
    keyLight.shadow.camera.right = d;
    keyLight.shadow.camera.top = d;
    keyLight.shadow.camera.bottom = -d;
    keyLight.shadow.camera.near = 1;
    keyLight.shadow.camera.far = 48;
    keyLight.shadow.bias = -0.00035;
    keyLight.shadow.normalBias = 0.018;
    keyLight.shadow.radius = 2.6;

    this.scene.add(keyLight);
    this.scene.add(keyLight.target);
    this.keyLight = keyLight;

    // Cool rim light from behind-left to carve the grey mannequin silhouette cleanly
    const rimLight = new THREE.DirectionalLight('#dbe3ee', 0.52);
    rimLight.position.set(-10, 8, -12);
    this.scene.add(rimLight);
  }

  _createReferenceProps() {
    const group = new THREE.Group();
    group.name = 'ReferenceProps';

    const matMain = new THREE.MeshStandardMaterial({
      color: 0x8e939b,
      roughness: 0.85,
      metalness: 0.0,
    });
    const matDark = new THREE.MeshStandardMaterial({
      color: 0x767b83,
      roughness: 0.88,
      metalness: 0.0,
    });

    const addBox = (w, h, d, x, z, mat = matMain) => {
      const mesh = new THREE.Mesh(new THREE.BoxGeometry(w, h, d), mat);
      mesh.position.set(x, h * 0.5, z);
      mesh.castShadow = true;
      mesh.receiveShadow = true;
      group.add(mesh);
    };

    // Height scale pillars (0.5m, 1.0m, 1.5m, 2.0m, 3.0m) arranged around outer perimeter
    addBox(1.2, 0.5, 1.2, -12.5, -5.0, matDark);
    addBox(1.2, 1.0, 1.2, -12.5, -3.2, matMain);
    addBox(1.2, 1.5, 1.2, -12.5, -1.4, matDark);
    addBox(1.2, 2.0, 1.2, -12.5, 0.4, matMain);
    addBox(1.2, 3.0, 1.2, -12.5, 2.2, matDark);

    // Low cover & vault reference walls in the background
    addBox(4.0, 1.1, 0.6, 0, -14.5, matMain);
    addBox(2.4, 2.2, 0.8, 11.5, -11.0, matDark);
    addBox(3.5, 0.45, 2.0, 12.5, 4.0, matMain);
    addBox(2.0, 0.9, 2.0, 12.5, 6.2, matDark);

    // Reference distance markers along +Z
    for (let i = 1; i <= 3; i++) {
      addBox(0.35, 0.35, 0.35, -7.5, i * 6.0, matDark);
      addBox(0.35, 0.35, 0.35, 7.5, i * 6.0, matDark);
    }

    return group;
  }

  setShowProps(visible) {
    this.referenceProps.visible = visible;
  }

  /**
   * Moves the shadow frustum and sky dome smoothly with the character,
   * snapping the light position to shadow-map texel increments so shadows
   * stay rock-solid without pixel crawling.
   */
  followTarget(worldPos) {
    const frustumSize = this.keyLight.shadow.camera.right - this.keyLight.shadow.camera.left;
    const texelSize = frustumSize / this.keyLight.shadow.mapSize.x;

    const sx = Math.round(worldPos.x / texelSize) * texelSize;
    const sz = Math.round(worldPos.z / texelSize) * texelSize;

    this._shadowSnapTarget.set(sx, 0, sz);
    this.keyLight.target.position.copy(this._shadowSnapTarget);
    this.keyLight.position.copy(this._shadowSnapTarget).add(this._sunOffset);
    this.keyLight.target.updateMatrixWorld();

    this.skyDome.position.set(worldPos.x, 0, worldPos.z);
  }
}
