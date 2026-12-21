import * as THREE from 'three';
import { createGroundGrid } from './GroundGrid.js';
import { LevelGeometry } from './LevelGeometry.js';
import { FootDust } from './FootDust.js';

/**
 * Classic neutral greybox studio environment:
 * - Seamless vertical studio sky dome gradient
 * - Distance fog blending the grid edge cleanly into the horizon
 * - Texel-snapped directional shadow light that tracks the character
 * - Jumpable greybox obstacle course with stepped plinths, gap decks, and ramp
 */
export class TestGymScene {
  constructor(renderer) {
    this.scene = new THREE.Scene();
    this.scene.background = new THREE.Color('#cfd3d8');
    this.scene.fog = new THREE.Fog('#cfd3d8', 28, 96);

    this._createSkyDome();
    this._createLighting();

    const { group: gridGroup, ground } = createGroundGrid(renderer);
    this.gridGroup = gridGroup;
    this.ground = ground;
    this.scene.add(gridGroup);

    // Jumpable parkour obstacle course (always active)
    this.level = new LevelGeometry();
    this.scene.add(this.level.group);

    // Subtle pooled dust puffs for high-energy ground contact feedback
    this.dust = new FootDust(this.scene);

    this._shadowSnapTarget = new THREE.Vector3();
    this._sunOffset = new THREE.Vector3(10, 18, 12);
  }

  _createSkyDome() {
    const geo = new THREE.SphereGeometry(125, 32, 20);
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
    const hemi = new THREE.HemisphereLight('#f2f4f7', '#6d727a', 0.94);
    hemi.position.set(0, 20, 0);
    this.scene.add(hemi);

    const amb = new THREE.AmbientLight('#dcdfe4', 0.2);
    this.scene.add(amb);

    // Tight texel-snapped directional shadow light
    const keyLight = new THREE.DirectionalLight('#ffffff', 1.48);
    keyLight.position.set(10, 18, 12);
    keyLight.castShadow = true;
    keyLight.shadow.mapSize.set(2048, 2048);

    const d = 16;
    keyLight.shadow.camera.left = -d;
    keyLight.shadow.camera.right = d;
    keyLight.shadow.camera.top = d;
    keyLight.shadow.camera.bottom = -d;
    keyLight.shadow.camera.near = 1;
    keyLight.shadow.camera.far = 56;
    keyLight.shadow.bias = -0.00035;
    keyLight.shadow.normalBias = 0.02;
    keyLight.shadow.radius = 2.5;

    this.scene.add(keyLight);
    this.scene.add(keyLight.target);
    this.keyLight = keyLight;

    const rimLight = new THREE.DirectionalLight('#dbe3ee', 0.55);
    rimLight.position.set(-10, 9, -12);
    this.scene.add(rimLight);
  }

  /**
   * Moves the shadow frustum and sky dome smoothly with the character,
   * snapping to shadow-map texel increments so shadows stay rock-solid.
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
