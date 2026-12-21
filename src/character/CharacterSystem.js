import { MannequinRig } from './MannequinRig.js';
import { LocomotionState } from './LocomotionState.js';
import { GaitAnimator } from './GaitAnimator.js';

/**
 * Unified facade tying together the rigged mannequin mesh,
 * velocity/jump locomotion controller, and biomechanics IK animator.
 */
export class CharacterSystem {
  constructor(scene, level = null) {
    this.rig = new MannequinRig();
    this.locomotion = new LocomotionState();
    this.animator = new GaitAnimator(this.rig);
    this.level = level;

    scene.add(this.rig.root);
    this.reset();
  }

  reset() {
    this.locomotion.reset();
    this.animator.reset(0, 0, 0, 0);
    this.animator.update(1 / 120, this.locomotion, this.level);
  }

  step(dt, moveInput, camForward, camRight, isSprintHeld, isWalkHeld, jumpPressed, isJumpHeld) {
    this.locomotion.step(
      dt,
      moveInput,
      camForward,
      camRight,
      isSprintHeld,
      isWalkHeld,
      jumpPressed,
      isJumpHeld,
      this.level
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
