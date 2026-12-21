import { MannequinRig } from './MannequinRig.js';
import { LocomotionState } from './LocomotionState.js';
import { GaitAnimator } from './GaitAnimator.js';

/**
 * Unified facade tying together the rigged mannequin mesh,
 * velocity/locomotion controller, and procedural IK animator.
 *
 * Future character abilities (jump, crouch, dodge, vault, look-at IK)
 * attach cleanly here as modular layers/states.
 */
export class CharacterSystem {
  constructor(scene) {
    this.rig = new MannequinRig();
    this.locomotion = new LocomotionState();
    this.animator = new GaitAnimator(this.rig);

    scene.add(this.rig.root);
    this.reset();
  }

  reset() {
    this.locomotion.reset();
    this.animator.reset(0, 0, 0);
    this.animator.update(1 / 120, this.locomotion);
  }

  step(dt, moveInput, camForward, camRight, isRunHeld, isWalkHeld, isSprintHeld) {
    this.locomotion.step(dt, moveInput, camForward, camRight, isRunHeld, isWalkHeld, isSprintHeld);
    this.animator.update(dt, this.locomotion);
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
