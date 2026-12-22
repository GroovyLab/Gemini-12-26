import { HumanAnimator } from './HumanAnimator.js';
import { LocomotionState } from './LocomotionState.js';

/**
 * Unified facade tying together the CC0 Quaternius skinned humanoid mannequin,
 * Holden Smooth Movement locomotion controller, Dead Blending, Rapier3D ragdoll,
 * and analytical two-bone IK grounding.
 */
export class CharacterSystem {
  constructor(scene, level = null) {
    this.animator = new HumanAnimator();
    this.rig = this.animator;
    this.locomotion = new LocomotionState();
    this.level = level;

    scene.add(this.animator.root);
  }

  async init() {
    await this.animator.load(this.level);
    this.reset();
  }

  reset() {
    this.locomotion.reset();
    this.animator.reset(0, 0, 0, 0);
    if (this.animator.ready) {
      this.animator.update(1 / 120, this.locomotion, this.level);
    }
  }

  step(dt, moveInput, camForward, camRight, isSprintHeld, isWalkHeld, jumpPressed, isJumpHeld, slidePressed = false) {
    this.locomotion.step(
      dt,
      moveInput,
      camForward,
      camRight,
      isSprintHeld,
      isWalkHeld,
      jumpPressed,
      isJumpHeld,
      this.level,
      slidePressed
    );
    this.animator.update(dt, this.locomotion, this.level);
  }

  getWorldPosition() {
    return this.locomotion.position;
  }

  getVelocity() {
    return this.locomotion.velocity;
  }

  getYaw() {
    return this.locomotion.yawSpring.value;
  }
}
