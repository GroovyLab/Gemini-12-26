import * as THREE from 'three';
import { InputManager } from './core/InputManager.js';
import { SimulationLoop } from './core/SimulationLoop.js';
import { TestGymScene } from './scene/TestGymScene.js';
import { FollowCamera } from './scene/FollowCamera.js';
import { CharacterSystem } from './character/CharacterSystem.js';
import { DebugVisuals } from './utils/DebugVisuals.js';
import { DevOverlay } from './ui/DevOverlay.js';

function bootstrap() {
  const canvas = document.getElementById('viewport');
  const hudRoot = document.getElementById('hud-root');

  const renderer = new THREE.WebGLRenderer({
    canvas,
    antialias: true,
    powerPreference: 'high-performance',
  });
  renderer.setPixelRatio(Math.min(window.devicePixelRatio || 1, 2));
  renderer.setSize(window.innerWidth, window.innerHeight);
  renderer.shadowMap.enabled = true;
  renderer.shadowMap.type = THREE.PCFSoftShadowMap;
  renderer.toneMapping = THREE.ACESFilmicToneMapping;
  renderer.toneMappingExposure = 1.04;
  renderer.outputColorSpace = THREE.SRGBColorSpace;

  const camera = new THREE.PerspectiveCamera(
    45,
    window.innerWidth / window.innerHeight,
    0.1,
    220
  );

  const gymScene = new TestGymScene(renderer);
  const character = new CharacterSystem(gymScene.scene, gymScene.level);
  const followCam = new FollowCamera(camera);
  const input = new InputManager(canvas);
  const debugVisuals = new DebugVisuals(gymScene.scene, character.rig);
  const overlay = new DevOverlay(hudRoot);

  // Connect procedural ground-contact puffs to the pooled FootDust VFX
  character.animator.onDustEvent = (x, y, z, count, intensity, dirX, dirZ) => {
    gymScene.dust.emit(x, y, z, count, intensity, dirX, dirZ);
  };

  followCam.applyImmediate(0, 0, 0);
  gymScene.followTarget(character.getWorldPosition());

  const resetAll = () => {
    character.reset();
    gymScene.dust.clear();
    debugVisuals.clearTrail();
    followCam.reset(0);
    gymScene.followTarget(character.getWorldPosition());
  };

  const loop = new SimulationLoop({
    fixedDt: 1 / 120,
    maxFrameDt: 0.05,
    onStep: (dt) => {
      const move = input.getMoveInput();
      const camFwd = followCam.getForwardXZ();
      const camRight = followCam.getRightXZ();

      character.step(
        dt,
        move,
        camFwd,
        camRight,
        input.isSprintHeld(),
        input.isWalkHeld(),
        input.consumeJumpPressed(),
        input.isJumpHeld()
      );

      // Subtle camera impact feedback on heavy landings and wall bumps
      if (character.locomotion.justLanded && character.locomotion.landImpactSpeed > 5.0) {
        followCam.addImpactImpulse(Math.min(1.0, (character.locomotion.landImpactSpeed - 4.5) / 10.0));
      }
      if (character.locomotion.bumpEvent) {
        followCam.addImpactImpulse(character.locomotion.bumpEvent.strength * 0.65);
      }

      gymScene.dust.update(dt);
    },
    onRender: (rawDt) => {
      const deltas = input.consumeCameraDeltas();
      const pos = character.getWorldPosition();
      const vel = character.getVelocity();
      const yaw = character.getYaw();

      followCam.update(rawDt, pos, vel, yaw, deltas, input.isDragging);
      gymScene.followTarget(pos);
      debugVisuals.update(character);

      if (character.locomotion.speed > 0.25 || !character.locomotion.isGrounded) {
        overlay.setActiveMoving(true);
      }

      renderer.render(gymScene.scene, camera);
    },
  });

  window.__lab = {
    gymScene,
    character,
    followCam,
    debugVisuals,
    loop,
    reset: resetAll,
  };

  input.on('reset', resetAll);

  const onResize = () => {
    const w = window.innerWidth;
    const h = window.innerHeight;
    camera.aspect = w / h;
    camera.updateProjectionMatrix();
    renderer.setSize(w, h);
  };
  window.addEventListener('resize', onResize);

  loop.start();
}

bootstrap();
