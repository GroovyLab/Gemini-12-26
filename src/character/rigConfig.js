/**
 * Single source of truth for mannequin proportions (meters),
 * locomotion physics, jump feel, and biomechanics-tuned gait parameters.
 *
 * Total height: ~1.78m (standard realistic game-dev mannequin).
 */
export const RIG_CONFIG = {
  // Lower body
  ankleHeight: 0.085,
  footLength: 0.255,
  footWidth: 0.098,
  heelOffset: 0.055,
  ballOffset: 0.135,
  toeLength: 0.065,

  shinLength: 0.425,
  thighLength: 0.440,
  hipHalfWidth: 0.102,
  neutralHipHeight: 0.928,

  // Upper body
  spineHeight: 0.138,
  chestHeight: 0.195,
  neckBaseHeight: 0.220,
  neckHeight: 0.088,

  // Arms
  shoulderOffsetX: 0.198,
  shoulderOffsetY: 0.168,
  shoulderOffsetZ: -0.008,
  upperArmLength: 0.285,
  forearmLength: 0.260,
  handLength: 0.105,
};

export const LOCOMOTION_CONFIG = {
  // Quicker, more athletic ground speeds (m/s)
  walkSpeed: 2.25,
  runSpeed: 5.75,
  sprintSpeed: 8.35,

  // Snappier critically-damped responsiveness (still C1/C2 continuous!)
  accelSmoothTime: 0.115,
  decelSmoothTime: 0.105,
  sprintAccelSmoothTime: 0.17,
  airAccelSmoothTime: 0.22,
  inputSmoothTime: 0.052,

  // Agile turning arcs
  turnSmoothTimeIdle: 0.11,
  turnSmoothTimeWalk: 0.11,
  turnSmoothTimeRun: 0.13,
  turnSmoothTimeSprint: 0.16,

  // Continuous smoothstep speed blend bands
  walkBlendEnd: 2.85,
  runBlendStart: 2.05,
  runBlendEnd: 6.25,
  sprintBlendStart: 5.65,
  sprintBlendEnd: 8.35,

  // Jump physics (snappy parkour arc: tap ~1.12m, hold ~1.48m — clears blocks effortlessly!)
  jumpVelocity: 7.85,
  gravity: 20.5,
  fallGravityMultiplier: 1.32, // Crisp athletic descent
  lowJumpGravityMultiplier: 1.28, // Still generous on a quick Space tap!
  maxFallSpeed: 26.0,
  coyoteTime: 0.12,
  jumpBufferTime: 0.13,
  stepUpTolerance: 0.30,
  airLedgeForgiveness: 0.24,
  collisionRadius: 0.34,

  // Inertial leaning / banking (lean from ankles into speed!)
  forwardLeanPerAccel: 0.020,
  forwardLeanWalk: 0.05,
  forwardLeanRun: 0.22,
  forwardLeanSprint: 0.33,
  bankPerYawVelSpeed: 0.013,
  maxBankAngle: 0.29,
  maxForwardLean: 0.42,
  maxBackLean: -0.14,
};

export const GAIT_CONFIG = {
  // Stance width narrows cleanly from walk -> run -> sprint (real biomechanics!)
  stanceHalfWidthIdle: 0.108,
  stanceHalfWidthWalk: 0.098,
  stanceHalfWidthRun: 0.058,
  stanceHalfWidthSprint: 0.045,

  // Cadence (steps per second) — athletic 180-210+ SPM range!
  walkCadence: 2.15,
  runCadence: 3.45,
  sprintCadence: 4.15,

  // Foot swing height (peak heel lift during rear whip)
  walkStepHeight: 0.10,
  runStepHeight: 0.29,
  sprintStepHeight: 0.38,

  // Duty factor (% of full stride cycle each foot stays on ground)
  walkDuty: 0.58,
  runDuty: 0.36,
  sprintDuty: 0.27,
};
