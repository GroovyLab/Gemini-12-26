/**
 * Single source of truth for mannequin proportions (meters),
 * asymmetric startup vs sprint inertia, transitions (start/stop/pivot),
 * upper-body look-at anticipation, jump physics, and biomechanics gait.
 */
export const RIG_CONFIG = {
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

  spineHeight: 0.138,
  chestHeight: 0.195,
  neckBaseHeight: 0.220,
  neckHeight: 0.088,

  shoulderOffsetX: 0.198,
  shoulderOffsetY: 0.168,
  shoulderOffsetZ: -0.008,
  upperArmLength: 0.285,
  forearmLength: 0.260,
  handLength: 0.105,
};

export const LOCOMOTION_CONFIG = {
  walkSpeed: 2.35,
  runSpeed: 5.85,
  sprintSpeed: 8.55,

  // Snappy startup (never sticky in tight spaces!) vs weighty sprint inertia
  startupAccelSmoothTime: 0.085,
  accelSmoothTime: 0.125,
  sprintAccelSmoothTime: 0.20,
  walkDecelSmoothTime: 0.095,
  runDecelSmoothTime: 0.175,
  sprintDecelSmoothTime: 0.255,
  pivotDecelSmoothTime: 0.13,
  airAccelSmoothTime: 0.22,
  inputSmoothTime: 0.048,

  // Light rotation smoothing (0.10–0.19s so direction changes ease in, never snap)
  turnSmoothTimeIdle: 0.105,
  turnSmoothTimeWalk: 0.115,
  turnSmoothTimeRun: 0.145,
  turnSmoothTimeSprint: 0.185,
  turnSmoothTimePivot: 0.115,

  // Transition triggers
  startTriggerSpeed: 0.65,
  startDuration: 0.26,
  stopTriggerSpeed: 2.35,
  stopDurationMin: 0.26,
  stopDurationMax: 0.42,
  pivotAngleThreshold: 1.85, // ~106° sharp cut triggers Plant-and-Cut pivot!
  pivotMinSpeed: 2.4,
  pivotDuration: 0.28,
  pivotCooldown: 0.34,

  // Continuous smoothstep speed blend bands
  walkBlendEnd: 2.95,
  runBlendStart: 2.1,
  runBlendEnd: 6.45,
  sprintBlendStart: 5.75,
  sprintBlendEnd: 8.55,

  // Jump physics
  jumpVelocity: 7.85,
  gravity: 20.5,
  fallGravityMultiplier: 1.32,
  lowJumpGravityMultiplier: 1.28,
  maxFallSpeed: 26.0,
  coyoteTime: 0.12,
  jumpBufferTime: 0.13,
  stepUpTolerance: 0.30,
  airLedgeForgiveness: 0.24,
  collisionRadius: 0.40,

  // Parkour Vault, Mantle & Wall Climb timings/speeds
  vaultDuration: 0.42,
  mantleDuration: 0.56,
  climbUpSpeed: 2.35,
  climbDownSpeed: 2.0,
  climbShimmySpeed: 1.85,
  wallStandOff: 0.42,
  wallJumpBackSpeed: 4.8,
  wallJumpUpSpeed: 6.8,

  // Momentum lean & banking
  forwardLeanPerAccel: 0.024,
  forwardLeanWalk: 0.045,
  forwardLeanRun: 0.22,
  forwardLeanSprint: 0.33,
  bankPerYawVelSpeed: 0.0145,
  maxBankAngle: 0.31,
  maxForwardLean: 0.44,
  maxBackLean: -0.26,

  // Upper-body look-at anticipation (head & chest lead the hips!)
  maxHeadLeadYaw: 0.56,
  maxChestLeadYaw: 0.32,
};

export const GAIT_CONFIG = {
  stanceHalfWidthIdle: 0.108,
  stanceHalfWidthWalk: 0.098,
  stanceHalfWidthRun: 0.058,
  stanceHalfWidthSprint: 0.045,

  walkCadence: 2.15,
  runCadence: 3.45,
  sprintCadence: 4.18,

  walkStepHeight: 0.10,
  runStepHeight: 0.29,
  sprintStepHeight: 0.39,

  walkDuty: 0.58,
  runDuty: 0.36,
  sprintDuty: 0.27,
};
