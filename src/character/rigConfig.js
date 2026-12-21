/**
 * Single source of truth for mannequin proportions (meters),
 * grounded human locomotion speeds, realistic parkour timings,
 * and biomechanics-driven gait parameters.
 */
export const RIG_CONFIG = {
  ankleHeight: 0.085,
  footLength: 0.255,
  footWidth: 0.100,
  heelOffset: 0.055,
  ballOffset: 0.135,
  toeLength: 0.066,

  shinLength: 0.425,
  thighLength: 0.440,
  hipHalfWidth: 0.104,
  neutralHipHeight: 0.928,

  spineHeight: 0.138,
  chestHeight: 0.195,
  neckBaseHeight: 0.220,
  neckHeight: 0.088,

  shoulderOffsetX: 0.202,
  shoulderOffsetY: 0.168,
  shoulderOffsetZ: -0.008,
  upperArmLength: 0.285,
  forearmLength: 0.260,
  handLength: 0.105,
};

export const LOCOMOTION_CONFIG = {
  // Grounded athletic human speeds (m/s)
  walkSpeed: 1.85,
  runSpeed: 5.05,
  sprintSpeed: 7.45,

  // Snappy initial startup vs weighty human sprint momentum
  startupAccelSmoothTime: 0.095,
  accelSmoothTime: 0.14,
  sprintAccelSmoothTime: 0.24,
  walkDecelSmoothTime: 0.11,
  runDecelSmoothTime: 0.20,
  sprintDecelSmoothTime: 0.29,
  pivotDecelSmoothTime: 0.16,
  airAccelSmoothTime: 0.24,
  inputSmoothTime: 0.055,

  // Smooth human turning arcs
  turnSmoothTimeIdle: 0.12,
  turnSmoothTimeWalk: 0.13,
  turnSmoothTimeRun: 0.16,
  turnSmoothTimeSprint: 0.21,
  turnSmoothTimePivot: 0.14,

  // Transition triggers
  startTriggerSpeed: 0.65,
  startDuration: 0.34,
  stopTriggerSpeed: 2.15,
  stopDurationMin: 0.34,
  stopDurationMax: 0.52,
  pivotAngleThreshold: 1.85,
  pivotMinSpeed: 2.2,
  pivotDuration: 0.36,
  pivotCooldown: 0.40,

  // Continuous smoothstep speed blend bands
  walkBlendEnd: 2.65,
  runBlendStart: 1.85,
  runBlendEnd: 5.65,
  sprintBlendStart: 5.05,
  sprintBlendEnd: 7.45,

  // Jump physics
  jumpVelocity: 7.65,
  gravity: 20.0,
  fallGravityMultiplier: 1.28,
  lowJumpGravityMultiplier: 1.24,
  maxFallSpeed: 26.0,
  coyoteTime: 0.12,
  jumpBufferTime: 0.13,
  stepUpTolerance: 0.30,
  airLedgeForgiveness: 0.24,
  collisionRadius: 0.42,

  // Realistic, detailed human parkour timings & climb speeds!
  vaultDuration: 1.08,   // Full gather -> plant -> staggered sweep -> push -> absorb
  mantleDuration: 1.72,  // Full catch -> hang swing -> look up -> pull -> knee hook -> press -> stand
  climbUpSpeed: 1.18,    // Weighty athletic rock-climber pace (m/s)
  climbDownSpeed: 1.02,
  climbShimmySpeed: 0.90,
  wallStandOff: 0.44,
  wallJumpBackSpeed: 4.5,
  wallJumpUpSpeed: 6.4,

  // Momentum lean & banking
  forwardLeanPerAccel: 0.024,
  forwardLeanWalk: 0.045,
  forwardLeanRun: 0.21,
  forwardLeanSprint: 0.31,
  bankPerYawVelSpeed: 0.0155,
  maxBankAngle: 0.29,
  maxForwardLean: 0.42,
  maxBackLean: -0.26,

  // Upper-body look-at anticipation
  maxHeadLeadYaw: 0.56,
  maxChestLeadYaw: 0.32,
};

export const GAIT_CONFIG = {
  stanceHalfWidthIdle: 0.112,
  stanceHalfWidthWalk: 0.100,
  stanceHalfWidthRun: 0.062,
  stanceHalfWidthSprint: 0.048,

  walkCadence: 1.92,
  runCadence: 3.05,
  sprintCadence: 3.68,

  walkStepHeight: 0.10,
  runStepHeight: 0.27,
  sprintStepHeight: 0.36,

  walkDuty: 0.58,
  runDuty: 0.37,
  sprintDuty: 0.28,
};
