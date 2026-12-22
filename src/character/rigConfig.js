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
  neutralHipHeight: 0.944,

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
  // Grounded athletic human speeds (m/s) matched 1:1 with LocomotionGait profiles
  walkSpeed: 1.65,
  runSpeed: 4.85,
  sprintSpeed: 6.80,

  // Snappy initial startup vs weighty human sprint momentum
  startupAccelSmoothTime: 0.095,
  accelSmoothTime: 0.14,
  sprintAccelSmoothTime: 0.24,
  walkDecelSmoothTime: 0.11,
  runDecelSmoothTime: 0.20,
  sprintDecelSmoothTime: 0.29,
  pivotDecelSmoothTime: 0.14,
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
  stopDurationMax: 0.50,
  pivotAngleThreshold: 1.833, // 105 deg (P2-1)
  pivotMinSpeed: 2.2,
  pivotDuration: 0.22,        // 0.22s braking pivot
  pivotCooldown: 0.36,

  // Continuous smoothstep speed blend bands
  walkBlendEnd: 2.75,
  runBlendStart: 1.85,
  runBlendEnd: 5.45,
  sprintBlendStart: 4.95,
  sprintBlendEnd: 6.80,

  // Jump physics with Asymmetric Gravity (P2-3) & standing gather anticipation
  jumpVelocity: 6.85,
  gravityAscend: 15.0,
  gravityDescend: 24.0,
  lowJumpGravityMultiplier: 1.28,
  maxFallSpeed: 26.0,
  standJumpGatherDuration: 0.08,
  coyoteTime: 0.12,
  jumpBufferTime: 0.14,
  stepUpTolerance: 0.32,
  autoStepMin: 0.25,
  autoStepMax: 0.65,
  airLedgeForgiveness: 0.22,
  collisionRadius: 0.34, // spec capsule_radius_m

  // Wall climb parameters
  climbUpSpeed: 1.22,
  climbDownSpeed: 1.02,
  climbShimmySpeed: 0.90,
  wallStandOff: 0.42, // capsuleRadius (0.34) + 0.08 safety margin outside wall plane
  wallJumpBackSpeed: 4.5,
  wallJumpUpSpeed: 6.2,

  // Momentum lean & strictly clamped banking (clean athletic posture!)
  forwardLeanPerAccel: 0.018,
  forwardLeanWalk: 0.044,   // ~2.5 deg
  forwardLeanRun: 0.192,    // ~11.0 deg
  forwardLeanSprint: 0.280, // ~16.0 deg
  bankPerYawVelSpeed: 0.0125,
  maxBankAngle: 0.244,      // +/-14 deg hard clamp
  maxForwardLean: 0.36,
  maxBackLean: -0.22,

  // Anatomical neck/head clamps (P0-2)
  neckPitchDownMax: 0.611, // +35 deg rotation.x (looking down)
  neckPitchUpMax: -0.785,  // -45 deg rotation.x (looking up)
  neckYawMax: 1.222,       // +/-70 deg

  // Sprint stride joint clamps (P2-1)
  hipFlexionMax: 1.134,    // +65 deg
  hipExtensionMax: -0.489, // -28 deg
  rearKneeHeelKick: 2.094, // 120 deg

  // Upper-body look-at anticipation
  maxHeadLeadYaw: 0.52,
  maxChestLeadYaw: 0.28,
};

export const TRAVERSAL_CONFIG = {
  autoStep: {
    minH: 0.25,
    maxH: 0.65,
  },
  vault: {
    minH: 0.70,
    maxH: 1.25,
    maxDepth: 0.48,
    duration: 0.52,
    handIkWindow: [0.15, 0.65],
    pelvisClearAboveHand: 0.35,
    torsoTilt: 0.96,         // ~55 deg
    freeArmAbduction: 1.48,  // ~85 deg
    exitSpeedRetention: 0.88,
    earlyCancelT: 0.82,
    blendSec: 0.18,
  },
  lowMantle: {
    minH: 0.70,
    maxH: 1.35,
    minDepth: 0.48,
    duration: 0.65,
    exitTorsoPitch: 0.96,    // ~55 deg crouched drive
    exitSpeedRetention: 0.72,
    earlyCancelT: 0.74,
    blendSec: 0.20,
  },
  forearmSlam: {
    minH: 1.15,
    maxH: 1.55,
    minHorizSpeed: 3.5,
    settleBeat: 0.32,
    duration: 2.25,
    maxSettleDrop: 0.18,
    earlyCancelT: 0.78,
    exitSpeedRetention: 0.68,
    blendSec: 0.24,
  },
  midCatch: {
    minH: 1.35,
    maxH: 2.05,
    settleBeat: 0.14,
    duration: 1.72,
    maxSettleDrop: 0.12,
    earlyCancelT: 0.76,
    exitSpeedRetention: 0.65,
    blendSec: 0.22,
  },
  overheadHang: {
    minH: 2.05,
    maxH: 2.75,
    settleBeat: 0.25,
    duration: 2.40,
    maxSettleDrop: 0.18,
    earlyCancelT: 0.78,
    exitSpeedRetention: 0.62,
    blendSec: 0.22,
  },
  heavyStumble: {
    minVy: 5.5,
    minVh: 2.0,
    blendIn: 0.14,
    peakTorsoPitch: 1.27,    // ~73 deg
    armAbduction: 1.44,      // ~82.5 deg wingspan
    pelvisDipMin: 0.18,
    pelvisDipMax: 0.35,
    recoveryDuration: 0.70,
    retentionMin: 0.55,
    retentionMax: 0.70,
  },
};

export const CAMERA_CONFIG = {
  baseDistance: 3.7,
  baseHeightOffset: 1.48,
  collisionSphereRadius: 0.22,
  collisionPullInSpeed: 28.0,
  collisionPullOutSpeed: 7.0,
  turnYawLagSpeed: 6.5,
  climbVerticalLookahead: 0.45,
  climbOrbitYawRad: 0.314, // ~18 deg off-shoulder
  landingBoomDipMax: -0.22,
};

export const GAIT_CONFIG = {
  stanceHalfWidthIdle: 0.112,
  stanceHalfWidthWalk: 0.100,
  stanceHalfWidthRun: 0.064,
  stanceHalfWidthSprint: 0.050,

  walkCadence: 1.92,
  runCadence: 2.95,
  sprintCadence: 3.30, // spec sprint_cadence_hz

  walkStepHeight: 0.10,
  runStepHeight: 0.26,
  sprintStepHeight: 0.33,

  walkDuty: 0.58,
  runDuty: 0.38,
  sprintDuty: 0.30,
};
