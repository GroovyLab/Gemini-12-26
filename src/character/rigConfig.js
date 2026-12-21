/**
 * Single source of truth for mannequin proportions (meters)
 * and locomotion / gait tuning parameters.
 *
 * Total height: ~1.78m (standard realistic game-dev mannequin).
 */
export const RIG_CONFIG = {
  // Lower body
  ankleHeight: 0.085,
  footLength: 0.255,
  footWidth: 0.098,
  heelOffset: 0.055,
  ballOffset: 0.135, // Distance from ankle forward to ball of foot (toe pivot)
  toeLength: 0.065,

  shinLength: 0.425,
  thighLength: 0.440,
  hipHalfWidth: 0.102,
  neutralHipHeight: 0.928, // Slight athletic micro-bend (straight leg = 0.950)

  // Upper body
  spineHeight: 0.138,
  chestHeight: 0.195,
  neckBaseHeight: 0.220, // From chest pivot to neck pivot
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
  // Target ground speeds (m/s)
  walkSpeed: 1.65,
  runSpeed: 4.45,
  sprintSpeed: 6.45,

  // Acceleration / deceleration critically-damped smooth times (seconds)
  accelSmoothTime: 0.19,
  decelSmoothTime: 0.16,
  sprintAccelSmoothTime: 0.28,
  inputSmoothTime: 0.09,

  // Turning responsiveness (higher smoothTime = wider athletic arc)
  turnSmoothTimeIdle: 0.18,
  turnSmoothTimeWalk: 0.16,
  turnSmoothTimeRun: 0.20,
  turnSmoothTimeSprint: 0.24,

  // Speed blend thresholds (continuous smoothstep bands)
  walkBlendEnd: 2.25,
  runBlendStart: 1.55,
  runBlendEnd: 4.85,
  sprintBlendStart: 4.15,
  sprintBlendEnd: 6.5,

  // Inertial leaning / banking
  forwardLeanPerAccel: 0.026,
  forwardLeanWalk: 0.045,
  forwardLeanRun: 0.21,
  forwardLeanSprint: 0.30,
  bankPerYawVelSpeed: 0.016,
  maxBankAngle: 0.27,
  maxForwardLean: 0.38,
  maxBackLean: -0.14,
};

export const GAIT_CONFIG = {
  // Foot placement & stride feel
  stanceHalfWidthWalk: 0.106,
  stanceHalfWidthRun: 0.068,
  stanceHalfWidthIdle: 0.108,

  // Cadence & step height (smoothly interpolated by speed)
  walkCadence: 1.92,   // Steps per second at walkSpeed
  runCadence: 3.15,    // Steps per second at runSpeed
  sprintCadence: 3.75,

  walkStepLength: 0.70,
  runStepLength: 1.08,
  sprintStepLength: 1.36,

  walkStepHeight: 0.095,
  runStepHeight: 0.24,
  sprintStepHeight: 0.33,

  // Duty factor (fraction of full 2-step cycle each foot spends on ground)
  walkDuty: 0.58,
  runDuty: 0.36,
  sprintDuty: 0.29,
};
