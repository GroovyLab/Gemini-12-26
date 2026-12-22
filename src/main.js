import * as THREE from 'three';
import { InputManager } from './core/InputManager.js';
import { SimulationLoop } from './core/SimulationLoop.js';
import { TestGymScene } from './scene/TestGymScene.js';
import { FollowCamera } from './scene/FollowCamera.js';
import { CharacterSystem } from './character/CharacterSystem.js';
import { DebugVisuals } from './utils/DebugVisuals.js';
import { DevOverlay } from './ui/DevOverlay.js';

async function bootstrap() {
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
  const overlay = new DevOverlay(hudRoot);

  // Load sculpted CC0 humanoid GLB + initialize Rapier3D physics world before first frame
  await character.init();
  const debugVisuals = new DebugVisuals(gymScene.scene, character.rig);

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

  const interpPos = { x: 0, y: 0, z: 0 };

  const loop = new SimulationLoop({
    renderer,
    fixedDt: 1 / 60,
    maxFrameDt: 1 / 30,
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
        input.isJumpHeld(),
        input.consumeSlidePressed()
      );

      // Tactile camera weight on jump push-off, heavy/edge landings, parkour catches, and wall bumps
      const loco = character.locomotion;
      if (loco.justJumped) {
        followCam.addImpactImpulse(0.24, 'takeoff');
      }
      if (loco.justLanded && loco.landImpactSpeed > 2.6) {
        const s = Math.min(1.0, (loco.landImpactSpeed - 2.2) / 9.2);
        followCam.addImpactImpulse(s * s * 0.4 + s * 0.6, loco.landingEdgeHit ? 'edge' : 'land');
      } else if (loco.landingEdgeHit) {
        followCam.addImpactImpulse(loco.landingEdgeHit.strength * 0.72, 'edge');
      }
      if (loco.ragdollEvent) {
        followCam.addImpactImpulse(
          Math.min(1.0, loco.ragdollEvent.strength * 0.92),
          loco.ragdollEvent.kind === 'edge' ? 'catch' : 'edge'
        );
      }
      if (loco.heavyStumbleEvent) {
        followCam.addImpactImpulse(Math.min(1.0, loco.heavyStumbleEvent.strength * 0.95), 'edge');
      }
      if (loco.parkourImpact) {
        followCam.addImpactImpulse(loco.parkourImpact.strength * 0.85, loco.parkourImpact.kind === 'catch' ? 'catch' : 'land');
      }
      if (loco.bumpEvent) {
        followCam.addImpactImpulse(loco.bumpEvent.strength * 0.65, 'land');
      }

      gymScene.dust.update(dt);
    },
    onRender: (rawDt, alpha) => {
      const deltas = input.consumeCameraDeltas();
      const loco = character.locomotion;
      const pos = loco.position;
      const prev = loco.prevPosition;
      const vel = character.getVelocity();
      const yaw = character.getYaw();

      // Zero-allocation fixed-timestep render interpolation (eliminates 120/144Hz micro-judder)
      interpPos.x = prev.x + (pos.x - prev.x) * alpha;
      interpPos.y = prev.y + (pos.y - prev.y) * alpha;
      interpPos.z = prev.z + (pos.z - prev.z) * alpha;

      // During Rapier ragdoll, root stays at world origin and pelvis is driven directly by physics
      const isRagdoll = loco.locoMode === 'ragdoll';
      const rootPos = character.rig.root.position;
      const origX = rootPos.x;
      const origY = rootPos.y;
      const origZ = rootPos.z;
      if (!isRagdoll) {
        rootPos.set(origX + (interpPos.x - pos.x), origY + (interpPos.y - pos.y), origZ + (interpPos.z - pos.z));
      }

      followCam.update(rawDt, isRagdoll ? pos : interpPos, vel, yaw, deltas, input.isDragging, gymScene.level, loco);
      gymScene.followTarget(isRagdoll ? pos : interpPos);
      debugVisuals.update(character);

      if (loco.speed > 0.25 || !loco.isGrounded) {
        overlay.setActiveMoving(true);
      }

      renderer.render(gymScene.scene, camera);
      if (!isRagdoll) {
        rootPos.set(origX, origY, origZ);
      }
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
