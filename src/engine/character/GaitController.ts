import * as THREE from 'three';
import { CrawlLocomotion, classifyCeilingStance } from './CrawlLocomotion';
import { NarrowPassage } from './NarrowPassage';
import { ObstacleLocomotion } from './ObstacleLocomotion';
import { LADDER_RUNG_LEG_PROFILE, LEDGE_LEG_PROFILE, RAISED_STEP_LEG_PROFILE, LegPoseSolver, type LegContactIntent, type LegMotorPose } from './LegPoseSolver';
import { solveTwoBoneIK, KNEE_LIMITS, ELBOW_LIMITS } from '../math/ikSolver';
import { dampValue, dampAngle } from '../math/spring';
import type { CollisionWorld } from '../world/CollisionWorld';
import type { CarryLoadState, CharacterLocomotionState, RaycastHit, SimulationParams } from '../types';
import { DEFAULT_ANTHROPOMETRY, type TerrainProbeResult } from './BiomechanicsConfig';
import { LadderLocomotion, type LadderFramePose } from './LadderLocomotion';
import type { RopeFramePose } from './RopeLocomotion';
import { MomentumPivotController } from './MomentumPivot';
import { predictSupportError } from './BalancePrediction';
import { StumbleRecoveryController, type StumbleFootTarget } from './StumbleRecovery';
import { LimbReflexController } from './LimbReflexes';
import { SurfaceTractionController } from './SurfaceTraction';
import {
  createEmptyAdaptiveProbe,
  probeAdaptiveObstacle,
  maxUnassistedStepHeight,
  minAutomaticMantleHeight,
  type AdaptiveProbeResult,
} from './AdaptiveTraversal';
import {
  createEmptyLedgeProbe,
  createEmptyWallClimbProbe,
  createEmptyWallProbe,
  probeBeamBalance,
  probeClimbableLedge,
  probeClimbableWall,
  probeDuckUnder,
  probeLedgeCatch,
  probeSeatableSurface,
  probeWallContacts,
  probeWallLean,
  type BeamProbeResult,
  type DuckUnderProbeResult,
  type LedgeProbeResult,
  type SeatProbeResult,
  type WallClimbProbeResult,
  type WallLeanProbeResult,
  type WallProbeResult,
} from './EnvironmentSensor';
import {
  beginLedgeCatch,
  beginRoll,
  beginSit,
  beginStandUp,
  beginVault,
  createHeavyLiftState,
  createLedgeHangState,
  createRollState,
  createSitState,
  createVaultState,
  stepLedgeHang,
  stepRollPose,
  stepSitPose,
  stepVaultPose,
  type HeavyLiftState,
  type LedgeHangState,
  type RollState,
  type SitState,
  type VaultState,
} from './TraversalMechanics';

export interface FootGaitState {
  side: -1 | 1; // -1 = left, +1 = right
  plantedPos: THREE.Vector3;
  plantedNormal: THREE.Vector3;
  swingStartPos: THREE.Vector3;
  targetPos: THREE.Vector3;
  prevTargetPos: THREE.Vector3;
  prevKneePos: THREE.Vector3;
  kneeTarget: THREE.Vector3;
  footVel: THREE.Vector3;
  kneeVel: THREE.Vector3;
  pitch: number;
  roll: number;
  yaw: number;
  yawInitialized: boolean;
  pivotPitch: number;
  isSwing: boolean;
  wasSwing: boolean;
  locked: boolean;
  supportGroundY: number;
  safePlant: THREE.Vector3;
  safePlantValid: boolean;
  isSupported: boolean;
}

export interface MantleState {
  active: boolean;
  progress: number;
  duration: number;
  cooldown: number;
  leadSide: -1 | 1;
  startPelvis: THREE.Vector3;
  ledgeLip: THREE.Vector3;
  wallNormal: THREE.Vector3;
  topY: number;
  topStandPos: THREE.Vector3;
  lHandSpot: THREE.Vector3;
  rHandSpot: THREE.Vector3;
  lHandStart: THREE.Vector3;
  rHandStart: THREE.Vector3;
  hasCustomHandStart: boolean;
  targetPelvisPos: THREE.Vector3;
  targetYaw: number;
}

export interface WallClimbState {
  active: boolean;
  cooldown: number;
  engageTimer: number;
  wallPoint: THREE.Vector3;
  wallNormal: THREE.Vector3;
  ledgeLip: THREE.Vector3;
  topY: number;
  floorY: number;
  targetPelvisPos: THREE.Vector3;
  targetPelvisVel: THREE.Vector3;
  targetYaw: number;
  activeLimb: -1 | 0 | 1 | 2 | 3; // 0=LHand, 1=RFoot, 2=RHand, 3=LFoot
  lastLimb: 0 | 1 | 2 | 3;
  swingT: number;
  lHandPos: THREE.Vector3;
  rHandPos: THREE.Vector3;
  lFootPos: THREE.Vector3;
  rFootPos: THREE.Vector3;
  lHandPlanted: THREE.Vector3;
  rHandPlanted: THREE.Vector3;
  lFootPlanted: THREE.Vector3;
  rFootPlanted: THREE.Vector3;
  lHandFrom: THREE.Vector3;
  rHandFrom: THREE.Vector3;
  lFootFrom: THREE.Vector3;
  rFootFrom: THREE.Vector3;
  lHandNext: THREE.Vector3;
  rHandNext: THREE.Vector3;
  lFootNext: THREE.Vector3;
  rFootNext: THREE.Vector3;
}

export interface GaitFrameOutput {
  locomotionState: CharacterLocomotionState;
  terrain: TerrainProbeResult;
  targetPelvisY: number;
  targetPelvisVelY: number;
  pelvisTwist: number;
  shoulderTwist: number;
  pelvicList: number;
  weightShift: number;
  chestOffset: THREE.Vector3;
  headOffset: THREE.Vector3;
  lElbowTarget: THREE.Vector3;
  lHandTarget: THREE.Vector3;
  rElbowTarget: THREE.Vector3;
  rHandTarget: THREE.Vector3;
  lElbowVel?: THREE.Vector3;
  lHandVel?: THREE.Vector3;
  rElbowVel?: THREE.Vector3;
  rHandVel?: THREE.Vector3;
  lHandPalmNormal: THREE.Vector3;
  rHandPalmNormal: THREE.Vector3;
  lHandContactActive: boolean;
  rHandContactActive: boolean;
  mantleActive: boolean;
  legContactIntent?: Readonly<LegContactIntent>;
  mantleTargetPelvis: THREE.Vector3;
  mantleYaw: number;
  climbActive: boolean;
  climbTargetPelvis: THREE.Vector3;
  climbTargetVel: THREE.Vector3;
  climbYaw: number;
  traversalOverrideActive?: boolean;
  traversalZeroGravity?: boolean;
  traversalFreeFeet?: boolean;
  traversalTargetPelvis?: THREE.Vector3;
  traversalTargetVel?: THREE.Vector3;
  ropeActive?: boolean;
  ropeClimbActive?: boolean;
  ladderActive?: boolean;
  crawlBlend?: number;
  kneelBlend?: number;
  proneBlend?: number;
  headPitch?: number;
  lKneeContactActive?: boolean;
  rKneeContactActive?: boolean;
  wallPushDir: THREE.Vector3;
  wallPushStrength: number;
  leftFootSupported: boolean;
  rightFootSupported: boolean;
  edgeInstability: number;
  unsupportedFallDir: THREE.Vector3;
  stumbleShouldCollapse?: boolean;
  stepUpSpeedCap?: number;
  stepApproachBlocked?: boolean;
  stepUpPushAccel?: number;
  braceArrestNormal?: THREE.Vector3;
  braceArrestStrength?: number;
  tractionFactor?: number;
  slideGravityX?: number;
  slideGravityZ?: number;
  slopeSlideActive?: boolean;
  stepEvents: Array<{ side: -1 | 1; strength: number; surfaceType: string }>;
}

const _rayOrigin = new THREE.Vector3();
const _rayDown = new THREE.Vector3(0, -1, 0);
const _centerHit: RaycastHit = {
  dist: 0,
  point: new THREE.Vector3(),
  normal: new THREE.Vector3(0, 1, 0),
  collider: null as never,
};
const _aheadHit: RaycastHit = {
  dist: 0,
  point: new THREE.Vector3(),
  normal: new THREE.Vector3(0, 1, 0),
  collider: null as never,
};
const _farAheadHit: RaycastHit = {
  dist: 0,
  point: new THREE.Vector3(),
  normal: new THREE.Vector3(0, 1, 0),
  collider: null as never,
};
const _rearHit: RaycastHit = {
  dist: 0,
  point: new THREE.Vector3(),
  normal: new THREE.Vector3(0, 1, 0),
  collider: null as never,
};
const _footHit: RaycastHit = {
  dist: 0,
  point: new THREE.Vector3(),
  normal: new THREE.Vector3(0, 1, 0),
  collider: null as never,
};
const _altFootHit: RaycastHit = {
  dist: 0,
  point: new THREE.Vector3(),
  normal: new THREE.Vector3(0, 1, 0),
  collider: null as never,
};
const _edgeHit: RaycastHit = {
  dist: 0,
  point: new THREE.Vector3(),
  normal: new THREE.Vector3(0, 1, 0),
  collider: null as never,
};

const _moveNorm = new THREE.Vector3();
const _sampleXZ = new THREE.Vector3();
const _altSampleXZ = new THREE.Vector3();
const _poleHint = new THREE.Vector3();
const _relToPelvis = new THREE.Vector3();
const _chestEst = new THREE.Vector3();
const _wallHandGoal = new THREE.Vector3();
const _wallElbowGoal = new THREE.Vector3();
const _armPole = new THREE.Vector3();
const _mantleFwd = new THREE.Vector3();
const _mantleRight = new THREE.Vector3();
const _clampedHand = new THREE.Vector3();
const _upVec = new THREE.Vector3(0, 1, 0);
const _landingHandGoal = new THREE.Vector3();
const _landingElbowGoal = new THREE.Vector3();
const _flailElbow = new THREE.Vector3();
const _flailHand = new THREE.Vector3();
const _braceElbow = new THREE.Vector3();
const _braceHand = new THREE.Vector3();
const _climbFwd = new THREE.Vector3();
const _climbRight = new THREE.Vector3();
const _climbRayOrigin = new THREE.Vector3();
const _climbRayDir = new THREE.Vector3();
const _climbLedgeProbe: LedgeProbeResult = createEmptyLedgeProbe();
const _climbHit: RaycastHit = {
  dist: 0,
  point: new THREE.Vector3(),
  normal: new THREE.Vector3(),
  collider: null as never,
};
const _prevCrawlLFoot = new THREE.Vector3();
const _prevCrawlRFoot = new THREE.Vector3();
const _prevCrawlLKnee = new THREE.Vector3();
const _prevCrawlRKnee = new THREE.Vector3();
const _carryHandGoal = new THREE.Vector3();
const _carryElbowGoal = new THREE.Vector3();
const _carryCubePos = new THREE.Vector3();
const _trvHandGoal = new THREE.Vector3();
const _trvElbowGoal = new THREE.Vector3();
const _trvPole = new THREE.Vector3();
const _trvOrigin = new THREE.Vector3();
const _trvDir = new THREE.Vector3();
const _trvRight = new THREE.Vector3();
const _trvHit: RaycastHit = { dist: 0, point: new THREE.Vector3(), normal: new THREE.Vector3(), collider: null as never };

export interface PushPullInput {
  mode: 'none' | 'push' | 'pull';
  cratePos: THREE.Vector3;
  crateHalf: number;
  crateMassKg: number;
  normal: THREE.Vector3; // points from crate toward character
}

export interface LandingImpactProfile {
  tier: 0 | 1 | 2 | 3;
  duration: number;
  squash: number;
  speedScale: number;
}

/**
 * Classifies vertical landing impact speed into 3 distinct biomechanical shock-absorption tiers.
 */
export function classifyLandingImpact(impactSpeed: number): LandingImpactProfile {
  if (impactSpeed < 1.8) {
    return { tier: 0, duration: 0, squash: 0, speedScale: 1.0 };
  }
  if (impactSpeed < 4.4) {
    return {
      tier: 1,
      duration: 0.26,
      squash: THREE.MathUtils.clamp(0.08 + (impactSpeed - 1.8) * 0.032, 0.09, 0.17),
      speedScale: 0.86,
    };
  }
  if (impactSpeed < 6.4) {
    return {
      tier: 2,
      duration: 0.52,
      squash: THREE.MathUtils.clamp(0.24 + (impactSpeed - 4.4) * 0.04, 0.24, 0.33),
      speedScale: 0.44,
    };
  }
  return {
    tier: 3,
    duration: 0.82,
    squash: THREE.MathUtils.clamp(0.45 + (impactSpeed - 6.4) * 0.014, 0.45, 0.50),
    speedScale: 0.16,
  };
}

/**
 * Evaluates normalized [0..1] shock-absorption curve across a landing tier's duration.
 */
export function evaluateLandingCurve(tier: 0 | 1 | 2 | 3, progress: number): number {
  if (tier === 0) return 0;
  const p = THREE.MathUtils.clamp(progress, 0, 1);
  if (tier === 1) {
    if (p < 0.30) return Math.sin((p / 0.30) * Math.PI * 0.5);
    return 1 - THREE.MathUtils.smoothstep((p - 0.30) / 0.70, 0, 1);
  }
  if (tier === 2) {
    if (p < 0.24) return Math.sin((p / 0.24) * Math.PI * 0.5);
    return 1 - THREE.MathUtils.smoothstep((p - 0.24) / 0.76, 0, 1);
  }
  // Tier 3: rapid deep absorb -> hold brace for hands on floor -> press upright
  if (p < 0.20) return Math.sin((p / 0.20) * Math.PI * 0.5);
  if (p < 0.48) return 1.0 - 0.08 * ((p - 0.20) / 0.28);
  return 0.92 * (1 - THREE.MathUtils.smoothstep((p - 0.48) / 0.52, 0, 1));
}

/**
 * Pure helper for terrain classification (also unit tested directly).
 */
export function classifyTerrainProbe(
  centerY: number,
  aheadY: number,
  rearY: number,
  centerNormalY: number,
  aheadNormalY: number,
  probeDist = 0.36
): TerrainProbeResult {
  const aheadDelta = aheadY - centerY;
  const rearDelta = centerY - rearY;
  const rawGrade = aheadDelta / Math.max(0.1, probeDist);
  const slopeGrade = THREE.MathUtils.clamp(rawGrade, -0.75, 0.75);

  const isFlatCenter = centerNormalY > 0.985;
  const isFlatAhead = aheadNormalY > 0.985;

  const isStairAscent = isFlatAhead && aheadDelta > 0.065 && aheadDelta < 0.42;
  const isStairDescent =
    (isFlatCenter || isFlatAhead) &&
    ((aheadDelta < -0.065 && aheadDelta > -0.45) || (rearDelta < -0.065 && rearDelta > -0.45));

  const isSlope = !isStairAscent && !isStairDescent && (centerNormalY < 0.985 || aheadNormalY < 0.985 || Math.abs(slopeGrade) > 0.10);

  let supportY = centerY;
  if (isStairAscent) {
    supportY = THREE.MathUtils.lerp(centerY, aheadY, 0.28);
  } else if (isStairDescent && aheadDelta < -0.065) {
    supportY = THREE.MathUtils.lerp(centerY, aheadY, 0.18);
  }

  const slopeAngleRad = isSlope
    ? Math.atan(slopeGrade)
    : isStairAscent || isStairDescent
      ? Math.atan(slopeGrade)
      : 0;

  return {
    centerY,
    aheadY,
    rearY,
    centerNormalY,
    aheadNormalY,
    slopeGrade,
    slopeDegrees: THREE.MathUtils.radToDeg(slopeAngleRad),
    isStairAscent,
    isStairDescent,
    isSlope,
    supportY,
  };
}

function makeFootState(side: -1 | 1): FootGaitState {
  return {
    side,
    plantedPos: new THREE.Vector3(side * DEFAULT_ANTHROPOMETRY.hipHalfWidth, DEFAULT_ANTHROPOMETRY.footSoleOffset, 0),
    plantedNormal: new THREE.Vector3(0, 1, 0),
    swingStartPos: new THREE.Vector3(side * DEFAULT_ANTHROPOMETRY.hipHalfWidth, DEFAULT_ANTHROPOMETRY.footSoleOffset, 0),
    targetPos: new THREE.Vector3(side * DEFAULT_ANTHROPOMETRY.hipHalfWidth, DEFAULT_ANTHROPOMETRY.footSoleOffset, 0),
    prevTargetPos: new THREE.Vector3(side * DEFAULT_ANTHROPOMETRY.hipHalfWidth, DEFAULT_ANTHROPOMETRY.footSoleOffset, 0),
    prevKneePos: new THREE.Vector3(side * DEFAULT_ANTHROPOMETRY.hipHalfWidth, 0.50, 0.04),
    kneeTarget: new THREE.Vector3(side * DEFAULT_ANTHROPOMETRY.hipHalfWidth, 0.50, 0.04),
    footVel: new THREE.Vector3(),
    kneeVel: new THREE.Vector3(),
    pitch: 0,
    roll: 0,
    yaw: 0,
    yawInitialized: false,
    pivotPitch: 0,
    isSwing: false,
    wasSwing: false,
    locked: true,
    supportGroundY: 0,
    safePlant: new THREE.Vector3(),
    safePlantValid: false,
    isSupported: true,
  };
}

export class GaitController {
  public readonly crawl = new CrawlLocomotion();
  public readonly narrowPassage = new NarrowPassage();
  public readonly obstacles = new ObstacleLocomotion();
  public readonly ladder = new LadderLocomotion();
  private narrowBlend = 0;
  private readonly wallHands = [-1,1].map(() => ({ valid:false, moving:false, phase:0, from:new THREE.Vector3(), target:new THREE.Vector3(), planted:new THREE.Vector3() }));
  private wallHandTravel = 0;
  private readonly wallHandPelvis = new THREE.Vector3();
  private wallHandInitialized = false;
  private readonly handSurfaceHit: RaycastHit = {dist:0,point:new THREE.Vector3(),normal:new THREE.Vector3(),collider:null as never};
  public ceilingClearance = Infinity;
  public aheadClearance = Infinity;
  public anthropometry = { ...DEFAULT_ANTHROPOMETRY };
  public left: FootGaitState = makeFootState(-1);
  public right: FootGaitState = makeFootState(1);
  private readonly legPoseSolver = new LegPoseSolver();
  private readonly leftLegMotor = this.legMotorPose(this.left);
  private readonly rightLegMotor = this.legMotorPose(this.right);
  private readonly ledgeLegContactIntent: LegContactIntent = { profile: LEDGE_LEG_PROFILE, supportFloor: 0 };
  private readonly ladderRungLegIntent: LegContactIntent = { profile: LADDER_RUNG_LEG_PROFILE, supportFloor: 0, leftPlanted: false, rightPlanted: false };
  private readonly raisedStepLegIntent: LegContactIntent = { profile: RAISED_STEP_LEG_PROFILE, supportFloor: 0, leftPlanted: false, rightPlanted: false };

  private legMotorPose(foot: FootGaitState): LegMotorPose {
    return {
      knee: foot.kneeTarget, ankle: foot.targetPos,
      previousKnee: foot.prevKneePos, previousAnkle: foot.prevTargetPos,
      kneeVelocity: foot.kneeVel, ankleVelocity: foot.footVel,
    };
  }

  public cycle = 0;
  public strideWeight = 0;
  public runBlend = 0;
  public pelvisTwist = 0;
  public shoulderTwist = 0;
  public pelvicList = 0;
  public weightShift = 0;

  public ledgeProbe: LedgeProbeResult = createEmptyLedgeProbe();
  public wallClimbProbe: WallClimbProbeResult = createEmptyWallClimbProbe();
  public wallProbe: WallProbeResult = createEmptyWallProbe();
  public mantle: MantleState = {
    active: false,
    progress: 0,
    duration: 0.86,
    cooldown: 0,
    leadSide: 1,
    startPelvis: new THREE.Vector3(),
    ledgeLip: new THREE.Vector3(),
    wallNormal: new THREE.Vector3(0, 0, 1),
    topY: 0,
    topStandPos: new THREE.Vector3(),
    lHandSpot: new THREE.Vector3(),
    rHandSpot: new THREE.Vector3(),
    lHandStart: new THREE.Vector3(),
    rHandStart: new THREE.Vector3(),
    hasCustomHandStart: false,
    targetPelvisPos: new THREE.Vector3(),
    targetYaw: 0,
  };

  public wallClimb: WallClimbState = {
    active: false,
    cooldown: 0,
    engageTimer: 0,
    wallPoint: new THREE.Vector3(),
    wallNormal: new THREE.Vector3(0, 0, 1),
    ledgeLip: new THREE.Vector3(),
    topY: 0,
    floorY: 0,
    targetPelvisPos: new THREE.Vector3(),
    targetPelvisVel: new THREE.Vector3(),
    targetYaw: 0,
    activeLimb: -1,
    lastLimb: 3,
    swingT: 0,
    lHandPos: new THREE.Vector3(),
    rHandPos: new THREE.Vector3(),
    lFootPos: new THREE.Vector3(),
    rFootPos: new THREE.Vector3(),
    lHandPlanted: new THREE.Vector3(),
    rHandPlanted: new THREE.Vector3(),
    lFootPlanted: new THREE.Vector3(),
    rFootPlanted: new THREE.Vector3(),
    lHandFrom: new THREE.Vector3(),
    rHandFrom: new THREE.Vector3(),
    lFootFrom: new THREE.Vector3(),
    rFootFrom: new THREE.Vector3(),
    lHandNext: new THREE.Vector3(),
    rHandNext: new THREE.Vector3(),
    lFootNext: new THREE.Vector3(),
    rFootNext: new THREE.Vector3(),
  };

  public crouchDepth = 0;
  public crouchPhase = 0;
  public ceilingBlocked = false;
  private dynRunBlend = 0;
  private supportLean = 0;
  private recoveryHold = 0;
  private smoothSlopeGrade = 0;
  private smoothFloorY = 0;
  private prevTargetPelvisY = this.anthropometry.standingPelvisHeight;
  private floorYInitialized = false;
  private lWallBlend = 0;
  private rWallBlend = 0;
  private edgeFallTimer = 0;
  private edgeTeeterLevel = 0;
  private prevLElbowTarget = new THREE.Vector3();
  private prevLHandTarget = new THREE.Vector3();
  private prevRElbowTarget = new THREE.Vector3();
  private prevRHandTarget = new THREE.Vector3();
  private armVelInitialized = false;
  public carryBlend = 0;
  public readonly carryHoldPos = new THREE.Vector3();
  private carryLoadRatio = 0;

  // Adaptive obstacle traversal & 15 specialized mechanics states
  public adaptiveProbe: AdaptiveProbeResult = createEmptyAdaptiveProbe(DEFAULT_ANTHROPOMETRY);
  public vault: VaultState = createVaultState();
  public roll: RollState = createRollState();
  public ledgeHang: LedgeHangState = createLedgeHangState();
  public sit: SitState = createSitState();
  public heavyLift: HeavyLiftState = createHeavyLiftState();
  public heavyLiftCompleted = false;
  public wallSlideActive = false;
  public readonly wallSlideNormal = new THREE.Vector3(0, 0, 1);
  public wallSlidePoint = new THREE.Vector3();
  public beamProbe: BeamProbeResult = { onBeam: false, centerOffset: 0, beamWidth: 0, floorY: 0 };
  public duckProbe: DuckUnderProbeResult = { shouldDuck: false, clearance: Infinity };
  public wallLeanProbe: WallLeanProbeResult = {
    found: false,
    wallPoint: new THREE.Vector3(),
    wallNormal: new THREE.Vector3(0, 0, 1),
    dist: 99,
    side: 0,
  };
  public seatProbe: SeatProbeResult = {
    found: false,
    seatPoint: new THREE.Vector3(),
    seatNormal: new THREE.Vector3(0, 0, 1),
    seatY: 0,
    floorY: 0,
    dist: 99,
  };
  public beamBlend = 0;
  public duckBlend = 0;
  public adaptiveDuckBlend = 0;
  public wallLeanBlend = 0;
  public jumpLedgeLaunchRequested = false;
  private stepOverHold = {
    active: false,
    timer: 0,
    topY: 0,
    frontPoint: new THREE.Vector3(),
    landingPoint: new THREE.Vector3(),
    dir: new THREE.Vector3(0, 0, 1),
  };
  private landingFeetCaptured = false;
  private readonly landingLeftAnchor = new THREE.Vector3();
  private readonly landingRightAnchor = new THREE.Vector3();
  private readonly landingFootCandidate = new THREE.Vector3();
  private readonly raisedStep = {
    phase: 0,
    elapsed: 0,
    running: false,
    lead: -1 as -1 | 1,
    ground: 0,
    top: 0,
    lift: 0,
    dir: new THREE.Vector3(),
    left: new THREE.Vector3(),
    right: new THREE.Vector3(),
    leftGoal: new THREE.Vector3(),
    rightGoal: new THREE.Vector3(),
  };
  private pushPull: PushPullInput = {
    mode: 'none',
    cratePos: new THREE.Vector3(),
    crateHalf: 0.25,
    crateMassKg: 14,
    normal: new THREE.Vector3(0, 0, 1),
  };
  public readonly momentumPivot = new MomentumPivotController();
  public readonly stumbleRecovery = new StumbleRecoveryController();
  public readonly limbReflexes = new LimbReflexController();
  public readonly surfaceTraction = new SurfaceTractionController();
  private readonly lContactRef = { active: false };
  private readonly rContactRef = { active: false };
  private readonly slidePitchRef = { pitch: 0, roll: 0, yaw: 0, supportGroundY: 0 };
  private prevHorizSpeed = 0;
  private smoothFwdAccel = 0;
  private startMoveTimer = 0;
  private brakeGrace = 0;
  private readonly brakeHeading = new THREE.Vector3();

  private output: GaitFrameOutput = {
    locomotionState: 'idle',
    terrain: classifyTerrainProbe(0, 0, 0, 1, 1),
    targetPelvisY: this.anthropometry.standingPelvisHeight,
    targetPelvisVelY: 0,
    pelvisTwist: 0,
    shoulderTwist: 0,
    pelvicList: 0,
    weightShift: 0,
    chestOffset: new THREE.Vector3(0, 0.40, 0),
    headOffset: new THREE.Vector3(0, 0.30, 0),
    lElbowTarget: new THREE.Vector3(),
    lHandTarget: new THREE.Vector3(),
    rElbowTarget: new THREE.Vector3(),
    rHandTarget: new THREE.Vector3(),
    lElbowVel: new THREE.Vector3(),
    lHandVel: new THREE.Vector3(),
    rElbowVel: new THREE.Vector3(),
    rHandVel: new THREE.Vector3(),
    lHandPalmNormal: new THREE.Vector3(0, -1, 0),
    rHandPalmNormal: new THREE.Vector3(0, -1, 0),
    lHandContactActive: false,
    rHandContactActive: false,
    mantleActive: false,
    mantleTargetPelvis: new THREE.Vector3(),
    mantleYaw: 0,
    climbActive: false,
    climbTargetPelvis: new THREE.Vector3(),
    climbTargetVel: new THREE.Vector3(),
    climbYaw: 0,
    traversalOverrideActive: false,
    traversalZeroGravity: false,
    traversalFreeFeet: false,
    traversalTargetPelvis: new THREE.Vector3(),
    traversalTargetVel: new THREE.Vector3(),
    wallPushDir: new THREE.Vector3(),
    wallPushStrength: 0,
    leftFootSupported: true,
    rightFootSupported: true,
    edgeInstability: 0,
    unsupportedFallDir: new THREE.Vector3(),
    stepEvents: [],
  };

  public get frameOutput(): Readonly<GaitFrameOutput> {
    return this.output;
  }

  public applyRopePose(pose: RopeFramePose, terrain: TerrainProbeResult, dt: number): GaitFrameOutput {
    const invDt = 1 / Math.max(1e-4, dt);
    this.pelvisTwist = pose.pelvisTwist;
    this.shoulderTwist = pose.shoulderTwist;
    this.pelvicList = pose.pelvicList;
    this.weightShift = 0;

    this.output.locomotionState = pose.isClimbing ? 'rope_climb' : pose.isDescending ? 'rope_descend' : 'rope_swing';
    this.output.terrain = terrain;
    this.output.targetPelvisY = pose.targetPelvisPos.y;
    this.output.targetPelvisVelY = pose.targetPelvisVel.y;
    this.prevTargetPelvisY = pose.targetPelvisPos.y;
    this.output.pelvisTwist = pose.pelvisTwist;
    this.output.shoulderTwist = pose.shoulderTwist;
    this.output.pelvicList = pose.pelvicList;
    this.output.weightShift = 0;
    this.output.chestOffset.copy(pose.chestOffset);
    this.output.headOffset.copy(pose.headOffset);
    this.output.lElbowTarget.copy(pose.lElbowTarget);
    this.output.lHandTarget.copy(pose.lHandTarget);
    this.output.rElbowTarget.copy(pose.rElbowTarget);
    this.output.rHandTarget.copy(pose.rHandTarget);
    this.output.lHandPalmNormal.copy(pose.lHandPalmNormal);
    this.output.rHandPalmNormal.copy(pose.rHandPalmNormal);
    this.output.lHandContactActive = pose.lHandContactActive;
    this.output.rHandContactActive = pose.rHandContactActive;
    this.output.mantleActive = false;
    this.output.legContactIntent = undefined;
    this.output.climbActive = false;
    this.output.ropeActive = true;
    this.output.ropeClimbActive = pose.isClimbing;
    this.output.ladderActive = false;
    this.output.climbTargetPelvis.copy(pose.targetPelvisPos);
    this.output.climbTargetVel.copy(pose.targetPelvisVel);
    this.output.climbYaw = pose.targetYaw;
    this.output.wallPushStrength = 0;
    this.output.wallPushDir.set(0, 0, 0);
    this.output.stepEvents.length = 0;

    const updateRopeFoot = (foot: FootGaitState, target: THREE.Vector3, knee: THREE.Vector3) => {
      foot.isSwing = false;
      foot.wasSwing = false;
      foot.locked = false;
      foot.yaw = pose.targetYaw;
      foot.yawInitialized = true;
      foot.pitch = dampValue(foot.pitch, pose.footPitch, 14, dt);
      foot.roll = dampValue(foot.roll, 0, 14, dt);
      foot.pivotPitch = 0;
      foot.targetPos.copy(target);
      foot.kneeTarget.copy(knee);
      foot.plantedPos.copy(target);
      foot.footVel.copy(foot.targetPos).sub(foot.prevTargetPos).multiplyScalar(invDt);
      foot.kneeVel.copy(foot.kneeTarget).sub(foot.prevKneePos).multiplyScalar(invDt);
      if (foot.footVel.lengthSq() > 144) foot.footVel.setLength(12);
      if (foot.kneeVel.lengthSq() > 144) foot.kneeVel.setLength(12);
      foot.prevTargetPos.copy(foot.targetPos);
      foot.prevKneePos.copy(foot.kneeTarget);
    };

    updateRopeFoot(this.left, pose.lFootTarget, pose.lKneeTarget);
    updateRopeFoot(this.right, pose.rFootTarget, pose.rKneeTarget);
    return this.output;
  }

  public applyLadderPose(pose: LadderFramePose, terrain: TerrainProbeResult, dt: number): GaitFrameOutput {
    const rungContactMode = this.ladder.phase === 'climbing' &&
      (pose.locomotionState === 'ladder_climb' || pose.locomotionState === 'ladder_descend');
    this.pelvisTwist = pose.pelvisTwist;
    this.shoulderTwist = pose.shoulderTwist;
    this.pelvicList = pose.pelvicList;
    this.weightShift = pose.weightShift;

    this.output.locomotionState = pose.locomotionState;
    this.output.terrain = terrain;
    this.output.targetPelvisY = pose.targetPelvisPos.y;
    this.output.targetPelvisVelY = pose.targetPelvisVel.y;
    this.prevTargetPelvisY = pose.targetPelvisPos.y;
    this.output.pelvisTwist = pose.pelvisTwist;
    this.output.shoulderTwist = pose.shoulderTwist;
    this.output.pelvicList = pose.pelvicList;
    this.output.weightShift = pose.weightShift;
    this.output.chestOffset.copy(pose.chestOffset);
    this.output.headOffset.copy(pose.headOffset);
    this.output.lElbowTarget.copy(pose.lElbowTarget);
    this.output.lHandTarget.copy(pose.lHandTarget);
    this.output.rElbowTarget.copy(pose.rElbowTarget);
    this.output.rHandTarget.copy(pose.rHandTarget);
    this.output.lHandPalmNormal.copy(pose.lHandPalmNormal);
    this.output.rHandPalmNormal.copy(pose.rHandPalmNormal);
    this.output.lHandContactActive = pose.lHandContactActive;
    this.output.rHandContactActive = pose.rHandContactActive;
    this.output.mantleActive = false;
    this.ladderRungLegIntent.supportFloor = this.ladder.ladder?.bottomFloorY ?? terrain.centerY;
    this.ladderRungLegIntent.leftPlanted = this.ladder.activeLimb !== 3;
    this.ladderRungLegIntent.rightPlanted = this.ladder.activeLimb !== 1;
    this.output.legContactIntent = rungContactMode ? this.ladderRungLegIntent : undefined;
    this.output.climbActive = false;
    this.output.ropeActive = false;
    this.output.ropeClimbActive = false;
    this.output.ladderActive = true;
    this.output.climbTargetPelvis.copy(pose.targetPelvisPos);
    this.output.climbTargetVel.copy(pose.targetPelvisVel);
    this.output.climbYaw = pose.targetYaw;
    this.output.wallPushStrength = 0;
    this.output.wallPushDir.set(0, 0, 0);
    this.output.crawlBlend = 0;
    this.output.kneelBlend = 0;
    this.output.proneBlend = 0;
    this.output.stepEvents.length = 0;

    const updateLadderFoot = (foot: FootGaitState, target: THREE.Vector3, knee: THREE.Vector3) => {
      foot.isSwing = false;
      foot.wasSwing = false;
      foot.locked = false;
      foot.yaw = pose.targetYaw;
      foot.yawInitialized = true;
      const ankleFlex = foot.side < 0 ? pose.lFootPitchOffset : pose.rFootPitchOffset;
      foot.pitch = dampValue(foot.pitch, pose.footPitch + ankleFlex, 14, dt);
      const targetRoll = (foot.side < 0 ? pose.lFootRoll : pose.rFootRoll) || pose.footRoll;
      foot.roll = dampValue(foot.roll, targetRoll, 14, dt);
      foot.pivotPitch = 0;
      this.legPoseSolver.acceptContactTargets(knee, target,
        foot.side < 0 ? this.leftLegMotor : this.rightLegMotor, dt, 12);
      foot.plantedPos.copy(target);
    };

    updateLadderFoot(this.left, pose.lFootTarget, pose.lKneeTarget);
    updateLadderFoot(this.right, pose.rFootTarget, pose.rKneeTarget);
    return this.output;
  }

  public resetAt(lFootPos: THREE.Vector3, rFootPos: THREE.Vector3, lKneePos: THREE.Vector3, rKneePos: THREE.Vector3): void {
    this.cycle = 0;
    this.strideWeight = 0;
    this.supportLean = 0;
    this.crouchDepth = 0;
    this.crouchPhase = 0;
    this.crawl.reset();
    this.ceilingClearance = Infinity;
    this.aheadClearance = Infinity;
    this.output.crawlBlend = 0;
    this.output.kneelBlend = 0;
    this.output.proneBlend = 0;
    this.output.headPitch = 0;
    this.output.lKneeContactActive = false;
    this.output.rKneeContactActive = false;
    this.narrowPassage.reset();
    this.narrowBlend = 0;
    this.wallHandInitialized = false;
    this.wallHandTravel = 0;
    for (const hand of this.wallHands) hand.valid=false;
    this.ceilingBlocked = false;
    this.recoveryHold = 0;
    this.runBlend = 0;
    this.dynRunBlend = 0;
    this.carryBlend = 0;
    this.carryLoadRatio = 0;
    this.armVelInitialized = false;
    this.output.lElbowVel?.set(0, 0, 0);
    this.output.lHandVel?.set(0, 0, 0);
    this.output.rElbowVel?.set(0, 0, 0);
    this.output.rHandVel?.set(0, 0, 0);
    this.pelvisTwist = 0;
    this.shoulderTwist = 0;
    this.pelvicList = 0;
    this.weightShift = 0;
    this.smoothSlopeGrade = 0;
    this.floorYInitialized = false;
    this.prevTargetPelvisY =
      (lFootPos.y + rFootPos.y) * 0.5 -
      this.anthropometry.footSoleOffset +
      this.anthropometry.standingPelvisHeight;
    this.output.targetPelvisY = this.prevTargetPelvisY;
    this.output.targetPelvisVelY = 0;
    this.lWallBlend = 0;
    this.rWallBlend = 0;
    this.edgeFallTimer = 0;
    this.edgeTeeterLevel = 0;
    this.output.leftFootSupported = true;
    this.output.rightFootSupported = true;
    this.output.edgeInstability = 0;
    this.output.unsupportedFallDir.set(0, 0, 0);
    this.mantle.active = false;
    this.mantle.progress = 0;
    this.mantle.cooldown = 0;
    this.mantle.hasCustomHandStart = false;
    this.wallClimb.active = false;
    this.wallClimb.cooldown = 0;
    this.wallClimb.engageTimer = 0;
    this.wallClimb.activeLimb = -1;
    this.wallClimb.lastLimb = 3;
    this.wallClimb.swingT = 0;
    this.ladder.reset();
    this.output.climbActive = false;
    this.output.ropeActive = false;
    this.output.ropeClimbActive = false;
    this.output.ladderActive = false;
    this.output.traversalOverrideActive = false;
    this.output.traversalZeroGravity = false;
    this.output.traversalFreeFeet = false;
    this.output.climbTargetVel.set(0, 0, 0);
    this.vault.active = false;
    this.vault.cooldown = 0;
    this.roll.active = false;
    this.roll.cooldown = 0;
    this.ledgeHang.active = false;
    this.ledgeHang.phase = 'none';
    this.ledgeHang.cooldown = 0;
    this.sit.phase = 'none';
    this.heavyLift.active = false;
    this.heavyLiftCompleted = false;
    this.wallSlideActive = false;
    this.beamBlend = 0;
    this.duckBlend = 0;
    this.adaptiveDuckBlend = 0;
    this.wallLeanBlend = 0;
    this.jumpLedgeLaunchRequested = false;
    this.stepOverHold.active = false;
    this.stepOverHold.timer = 0;
    this.raisedStep.phase = 0;
    this.landingFeetCaptured = false;
    this.pushPull.mode = 'none';
    this.adaptiveProbe.found = false;
    this.momentumPivot.reset();
    this.stumbleRecovery.reset();
    this.limbReflexes.reset();
    this.surfaceTraction.reset();
    this.output.braceArrestStrength = 0;
    this.output.tractionFactor = 1;
    this.output.slideGravityX = 0;
    this.output.slideGravityZ = 0;
    this.output.slopeSlideActive = false;
    this.prevHorizSpeed = 0;
    this.smoothFwdAccel = 0;
    this.startMoveTimer = 0;
    this.brakeGrace = 0;
    this.brakeHeading.set(0, 0, 0);

    const footFloorY = (lFootPos.y + rFootPos.y) * 0.5 - this.anthropometry.footSoleOffset;
    this.left.plantedPos.copy(lFootPos);
    this.left.safePlant.copy(lFootPos);
    this.left.safePlantValid=true;
    this.left.plantedNormal.set(0, 1, 0);
    this.left.swingStartPos.copy(lFootPos);
    this.left.targetPos.copy(lFootPos);
    this.left.prevTargetPos.copy(lFootPos);
    this.left.prevKneePos.copy(lKneePos);
    this.left.kneeTarget.copy(lKneePos);
    this.left.isSwing = false;
    this.left.wasSwing = false;
    this.left.locked = true;
    this.left.pitch = 0;
    this.left.yawInitialized = false;
    this.left.pivotPitch = 0;
    this.left.roll = 0;
    this.left.supportGroundY = footFloorY;
    this.left.isSupported = true;

    this.right.plantedPos.copy(rFootPos);
    this.right.safePlant.copy(rFootPos);
    this.right.safePlantValid=true;
    this.right.plantedNormal.set(0, 1, 0);
    this.right.swingStartPos.copy(rFootPos);
    this.right.targetPos.copy(rFootPos);
    this.right.prevTargetPos.copy(rFootPos);
    this.right.prevKneePos.copy(rKneePos);
    this.right.kneeTarget.copy(rKneePos);
    this.right.isSwing = false;
    this.right.wasSwing = false;
    this.right.locked = true;
    this.right.pitch = 0;
    this.right.yawInitialized = false;
    this.right.pivotPitch = 0;
    this.right.roll = 0;
    this.right.supportGroundY = footFloorY;
    this.right.isSupported = true;
  }

  public probeTerrain(
    world: CollisionWorld,
    pelvisPos: THREE.Vector3,
    moveDir: THREE.Vector3,
    moveActive: boolean
  ): TerrainProbeResult {
    const probeDist = 0.38;
    _rayOrigin.set(pelvisPos.x, pelvisPos.y + 0.55, pelvisPos.z);
    const hasCenter = world.raycast(_rayOrigin, _rayDown, 4.5, _centerHit);
    const centerY = hasCenter ? _centerHit.point.y : -10;
    const centerNormalY = hasCenter ? _centerHit.normal.y : 1;

    let aheadY = centerY;
    let aheadNormalY = centerNormalY;
    let rearY = centerY;

    if (moveActive) {
      _rayOrigin.set(
        pelvisPos.x + moveDir.x * probeDist,
        pelvisPos.y + 0.65,
        pelvisPos.z + moveDir.z * probeDist
      );
      const hasAhead = world.raycast(_rayOrigin, _rayDown, 4.6, _aheadHit);
      if (hasAhead) {
        aheadY = _aheadHit.point.y;
        aheadNormalY = _aheadHit.normal.y;
      }

      // Check slightly farther ahead so flat stair treads never miss the next riser
      if (Math.abs(aheadY - centerY) < 0.05 && aheadNormalY > 0.98) {
        _rayOrigin.set(
          pelvisPos.x + moveDir.x * 0.60,
          pelvisPos.y + 0.75,
          pelvisPos.z + moveDir.z * 0.60
        );
        if (world.raycast(_rayOrigin, _rayDown, 4.6, _farAheadHit)) {
          const farDelta = _farAheadHit.point.y - centerY;
          if (_farAheadHit.normal.y > 0.98 && Math.abs(farDelta) > 0.08 && Math.abs(farDelta) < 0.36) {
            aheadY = _farAheadHit.point.y;
            aheadNormalY = _farAheadHit.normal.y;
          }
        }
      }

      _rayOrigin.set(
        pelvisPos.x - moveDir.x * 0.30,
        pelvisPos.y + 0.65,
        pelvisPos.z - moveDir.z * 0.30
      );
      const hasRear = world.raycast(_rayOrigin, _rayDown, 4.6, _rearHit);
      if (hasRear) {
        rearY = _rearHit.point.y;
      }
    }

    return classifyTerrainProbe(centerY, aheadY, rearY, centerNormalY, aheadNormalY, probeDist);
  }

  public setCrouchActive(active: boolean): void {
    this.crawl.crouchRequested = active;
  }

  public toggleCrouch(): boolean {
    this.crawl.crouchRequested = !this.crawl.crouchRequested;
    return this.crawl.crouchRequested;
  }

  public setPushPullState(
    mode: 'none' | 'push' | 'pull',
    cratePos?: THREE.Vector3,
    crateHalf = 0.25,
    crateMassKg = 14,
    normal?: THREE.Vector3
  ): void {
    this.pushPull.mode = mode;
    if (cratePos) this.pushPull.cratePos.copy(cratePos);
    this.pushPull.crateHalf = crateHalf;
    this.pushPull.crateMassKg = crateMassKg;
    if (normal) this.pushPull.normal.copy(normal);
  }

  public toggleSit(
    world: CollisionWorld,
    pelvisPos: THREE.Vector3,
    fwd: THREE.Vector3,
    right: THREE.Vector3,
    floorY: number
  ): boolean {
    if (this.sit.phase === 'seated' || this.sit.phase === 'sitting_down') {
      beginStandUp(this.sit, pelvisPos);
      return false;
    }
    if (this.sit.phase === 'standing_up') return false;
    const scale = this.anthropometry.footSoleOffset / 0.08;
    const probe = probeSeatableSurface(world, pelvisPos, fwd, right, floorY, scale, this.seatProbe);
    if (!probe.found) return false;
    beginSit(this.sit, pelvisPos, probe.seatPoint, probe.seatNormal, probe.seatY, probe.floorY, this.anthropometry);
    this.crawl.crouchRequested = false;
    this.wallSlideActive = false;
    return true;
  }

  public startHeavyLift(
    cratePos: THREE.Vector3,
    crateMassKg: number,
    crateHalf: number,
    pelvisPos: THREE.Vector3
  ): void {
    const hl = this.heavyLift;
    hl.active = true;
    hl.progress = 0;
    hl.duration = THREE.MathUtils.clamp(0.42 + (crateMassKg / 30) * 0.20, 0.42, 0.62);
    hl.crateMassKg = crateMassKg;
    hl.crateHalf = crateHalf;
    hl.cratePos.copy(cratePos);
    hl.targetPelvisPos.copy(pelvisPos);
    const dx = cratePos.x - pelvisPos.x;
    const dz = cratePos.z - pelvisPos.z;
    hl.targetYaw = Math.hypot(dx, dz) > 0.05 ? Math.atan2(dx, dz) : 0;
    this.heavyLiftCompleted = false;
  }

  public startRoll(
    pelvisPos: THREE.Vector3,
    rollDir: THREE.Vector3,
    floorY: number,
    impactSpeed: number,
    horizSpeed: number
  ): void {
    beginRoll(this.roll, pelvisPos, rollDir, floorY, impactSpeed, horizSpeed, this.anthropometry);
    this.mantle.active = false;
    this.wallClimb.active = false;
    this.vault.active = false;
    this.ledgeHang.active = false;
    this.sit.phase = 'none';
    this.heavyLift.active = false;
    this.stepOverHold.active = false;
    this.crawl.crouchRequested = false;
    this.duckBlend = 0;
    this.adaptiveDuckBlend = 0;
    this.wallSlideActive = false;
    this.prevTargetPelvisY = this.roll.targetPelvisPos.y;
    this.smoothFloorY = floorY;
  }

  public releaseLedgeHang(cooldown = 0.45): void {
    this.ledgeHang.active = false;
    this.ledgeHang.phase = 'none';
    this.ledgeHang.cooldown = Math.max(this.ledgeHang.cooldown, cooldown);
    this.output.traversalOverrideActive = false;
    this.output.traversalZeroGravity = false;
    this.output.traversalFreeFeet = false;
  }

  public updateCeiling(
    world: CollisionWorld,
    pelvis: THREE.Vector3,
    floor: number,
    direction: THREE.Vector3,
    speed: number,
    dt: number,
    grounded = true,
    airTime = 0,
    ragdollMode = false,
    bodyFwd?: THREE.Vector3,
    carrying = false
  ): void {
    const height = this.anthropometry.standingPelvisHeight + this.anthropometry.spineLen + this.anthropometry.neckLen + 0.218;
    const scale = height / 1.85;
    let clearance = Infinity;
    let aheadClearance = Infinity;

    if (floor > -9) {
      const fwdDir = bodyFwd ?? direction;
      const dx = fwdDir.x;
      const dz = fwdDir.z;
      const rayStartY = floor + 0.14 * scale;
      const isCrawling = this.crawl.isCrawling;

      // Probe strictly overhead of the character's actual body footprint (pelvis -> chest -> head).
      // Only when already crawling under an obstacle do we also cover trailing legs and immediate head lip.
      const torsoHorizReach = Math.hypot(this.output.chestOffset.x, this.output.chestOffset.z)
        + Math.hypot(this.output.headOffset.x, this.output.headOffset.z);
      const bodyFrontDist = isCrawling
        ? Math.max(0.72 * scale, torsoHorizReach + 0.16 * scale)
        : Math.max(0.20 * scale, torsoHorizReach + 0.20 * scale);
      const bodyBackDist = isCrawling ? -0.58 * scale : -0.14 * scale;
      const bodySteps = isCrawling ? 4 : 3;

      for (let i = 0; i <= bodySteps; i++) {
        const distance = THREE.MathUtils.lerp(bodyBackDist, bodyFrontDist, i / bodySteps);
        for (let side = -1; side <= 1; side++) {
          _rayOrigin.set(
            pelvis.x + dx * distance + dz * side * 0.16 * scale,
            rayStartY,
            pelvis.z + dz * distance - dx * side * 0.16 * scale
          );
          const hit = world.raycast(_rayOrigin, _upVec, 2.5 * scale, _edgeHit);
          if (hit && hit.normal.y < -0.45) {
            clearance = Math.min(clearance, hit.point.y - floor);
          }
        }
      }

      // Separate immediate-ahead probe for smooth speed pacing only when already crouched/crawling
      const ahead = Math.min(0.95 * scale, 0.34 * scale + speed * 0.18);
      for (let i = 0; i <= 2; i++) {
        const distance = THREE.MathUtils.lerp(bodyFrontDist, Math.max(bodyFrontDist + 0.15 * scale, ahead), i / 2);
        for (let side = -1; side <= 1; side += 2) {
          _rayOrigin.set(
            pelvis.x + direction.x * distance + direction.z * side * 0.16 * scale,
            rayStartY,
            pelvis.z + direction.z * distance - direction.x * side * 0.16 * scale
          );
          const hit = world.raycast(_rayOrigin, _upVec, 2.5 * scale, _edgeHit);
          if (hit && hit.normal.y < -0.45) {
            aheadClearance = Math.min(aheadClearance, hit.point.y - floor);
          }
        }
      }
    }

    this.ceilingClearance = clearance;
    this.aheadClearance = aheadClearance;

    // Never auto-crouch or auto-crawl unless C is active (or already trapped under a low ceiling from crouch/crawl).
    const underCeiling = clearance < height - 0.04 * scale;
    const effectiveCrouch = this.crawl.crouchRequested || (this.crawl.wasUnderCeiling && underCeiling);
    if (effectiveCrouch && underCeiling) {
      this.crawl.wasUnderCeiling = true;
    } else if (!underCeiling) {
      this.crawl.wasUnderCeiling = false;
    }

    const classification = classifyCeilingStance(clearance, this.anthropometry, effectiveCrouch, carrying);
    this.ceilingBlocked = classification.blocked;

    const effectiveStance =
      ragdollMode || (!grounded && airTime > 0.12) ? 'stand' : classification.stance;

    const targetCrouchPhase = effectiveStance === 'stand' ? 0 : 1;
    this.crouchPhase = dampValue(
      this.crouchPhase,
      targetCrouchPhase,
      targetCrouchPhase > this.crouchPhase ? 7.0 : 6.2,
      dt
    );
    if (this.crouchPhase < 0.002 && targetCrouchPhase === 0) {
      this.crouchPhase = 0;
    }
    const adaptiveDepthT = Math.max(this.adaptiveDuckBlend, classification.crouchDepth > 0 ? (classification.crouchDepth / Math.max(1e-4, scale) - 0.22) / 0.28 : 0);
    this.crouchDepth = this.crouchPhase * (carrying ? 0.22 : THREE.MathUtils.lerp(0.22, 0.50, THREE.MathUtils.clamp(adaptiveDepthT, 0, 1))) * scale;
    this.crawl.updateBlends(effectiveStance, dt);
  }

  public cancelWallClimb(cooldown = 0.45): void {
    this.wallClimb.active = false;
    this.wallClimb.engageTimer = 0;
    this.wallClimb.cooldown = Math.max(this.wallClimb.cooldown, cooldown);
    this.wallClimb.activeLimb = -1;
    this.output.climbActive = false;
    this.output.climbTargetVel.set(0, 0, 0);
  }

  private findWallClimbHold(
    world: CollisionWorld,
    wallPoint: THREE.Vector3,
    wallNormal: THREE.Vector3,
    climbRight: THREE.Vector3,
    lateralOffset: number,
    targetY: number,
    topY: number,
    surfaceOffset: number,
    out: THREE.Vector3
  ): void {
    const sampleX = wallPoint.x + climbRight.x * lateralOffset;
    const sampleZ = wallPoint.z + climbRight.z * lateralOffset;
    if (targetY >= topY - 0.04) {
      _climbRayOrigin.set(
        sampleX - wallNormal.x * 0.13,
        topY + 0.25,
        sampleZ - wallNormal.z * 0.13
      );
      if (world.raycast(_climbRayOrigin, _rayDown, 0.50, _climbHit) && _climbHit.normal.y > 0.85) {
        out.copy(_climbHit.point).addScaledVector(_climbHit.normal, surfaceOffset);
        return;
      }
    }
    const clampedY = Math.min(targetY, topY - 0.08);
    _climbRayOrigin.set(
      sampleX + wallNormal.x * 0.55,
      clampedY,
      sampleZ + wallNormal.z * 0.55
    );
    _climbRayDir.set(-wallNormal.x, 0, -wallNormal.z);
    if (world.raycast(_climbRayOrigin, _climbRayDir, 0.90, _climbHit) && Math.abs(_climbHit.normal.y) < 0.4) {
      out.copy(_climbHit.point).addScaledVector(_climbHit.normal, surfaceOffset);
    } else {
      out.set(
        sampleX + wallNormal.x * surfaceOffset,
        clampedY,
        sampleZ + wallNormal.z * surfaceOffset
      );
    }
  }

  private startWallClimb(
    world: CollisionWorld,
    pelvisPos: THREE.Vector3,
    floorY: number,
    probe: WallClimbProbeResult
  ): void {
    const wc = this.wallClimb;
    const p = this.anthropometry;
    const h = p.footSoleOffset / 0.08;

    wc.active = true;
    wc.engageTimer = 0;
    wc.wallPoint.copy(probe.wallPoint);
    wc.wallNormal.copy(probe.wallNormal);
    wc.ledgeLip.copy(probe.ledgeLip);
    wc.topY = probe.topY;
    wc.floorY = floorY;

    _climbFwd.set(-wc.wallNormal.x, 0, -wc.wallNormal.z).normalize();
    _climbRight.set(_climbFwd.z, 0, -_climbFwd.x).normalize();
    wc.targetYaw = Math.atan2(_climbFwd.x, _climbFwd.z);

    const wallStandOff = 0.41 * h;
    const startY = Math.min(wc.topY - 0.42 * h, Math.max(pelvisPos.y, floorY + p.standingPelvisHeight));
    wc.targetPelvisPos.set(
      wc.wallPoint.x + wc.wallNormal.x * wallStandOff,
      startY,
      wc.wallPoint.z + wc.wallNormal.z * wallStandOff
    );
    wc.targetPelvisVel.set(0, 0, 0);
    this.prevTargetPelvisY = startY;

    const handLat = p.shoulderHalfWidth + 0.04 * h;
    const footLat = p.hipHalfWidth + 0.03 * h;
    const shoulderBaseY = startY + p.spineLen;

    // Asymmetric diagonal human starting pose: high RHand + high LFoot, supporting LHand + extended RFoot
    this.findWallClimbHold(world, wc.wallPoint, wc.wallNormal, _climbRight, -handLat, Math.min(wc.topY + 0.03 * h, shoulderBaseY + 0.20 * h), wc.topY, 0.055 * h, wc.lHandPlanted);
    this.findWallClimbHold(world, wc.wallPoint, wc.wallNormal, _climbRight, handLat, Math.min(wc.topY + 0.03 * h, shoulderBaseY + 0.42 * h), wc.topY, 0.055 * h, wc.rHandPlanted);
    this.findWallClimbHold(world, wc.wallPoint, wc.wallNormal, _climbRight, -footLat, Math.max(floorY + p.footSoleOffset, startY - 0.42 * h), wc.topY, 0.065 * h, wc.lFootPlanted);
    this.findWallClimbHold(world, wc.wallPoint, wc.wallNormal, _climbRight, footLat, Math.max(floorY + p.footSoleOffset, startY - 0.68 * h), wc.topY, 0.065 * h, wc.rFootPlanted);

    wc.lHandPos.copy(wc.lHandPlanted);
    wc.rHandPos.copy(wc.rHandPlanted);
    wc.lFootPos.copy(wc.lFootPlanted);
    wc.rFootPos.copy(wc.rFootPlanted);
    wc.lHandFrom.copy(wc.lHandPlanted);
    wc.rHandFrom.copy(wc.rHandPlanted);
    wc.lFootFrom.copy(wc.lFootPlanted);
    wc.rFootFrom.copy(wc.rFootPlanted);
    wc.lHandNext.copy(wc.lHandPlanted);
    wc.rHandNext.copy(wc.rHandPlanted);
    wc.lFootNext.copy(wc.lFootPlanted);
    wc.rFootNext.copy(wc.rFootPlanted);

    wc.activeLimb = -1;
    wc.lastLimb = 3;
    wc.swingT = 0;

    this.left.wasSwing = false;
    this.right.wasSwing = false;
    this.left.isSwing = false;
    this.right.isSwing = false;
    this.left.prevTargetPos.copy(wc.lFootPos);
    this.right.prevTargetPos.copy(wc.rFootPos);
  }

  private startMantle(
    world: CollisionWorld,
    pelvisPos: THREE.Vector3,
    lFootPos: THREE.Vector3,
    rFootPos: THREE.Vector3,
    probe: LedgeProbeResult,
    lHandInit?: THREE.Vector3,
    rHandInit?: THREE.Vector3
  ): void {
    const m = this.mantle;
    m.active = true;
    m.progress = 0;
    m.duration = THREE.MathUtils.clamp(0.88 + probe.heightDelta * 0.25, 1.05, 1.35);
    m.startPelvis.copy(pelvisPos);
    m.ledgeLip.copy(probe.ledgeLip);
    m.wallNormal.copy(probe.wallNormal);
    m.topY = probe.topY;

    // Facing straight into the ledge (-wallNormal), matching RagdollPhysics right = (fwd.z, 0, -fwd.x)
    _mantleFwd.set(-probe.wallNormal.x, 0, -probe.wallNormal.z).normalize();
    _mantleRight.set(_mantleFwd.z, 0, -_mantleFwd.x).normalize();

    m.targetYaw = Math.atan2(_mantleFwd.x, _mantleFwd.z);

    // Stand target on top of platform 0.44m past the lip
    m.topStandPos
      .set(probe.ledgeLip.x, probe.topY + this.anthropometry.standingPelvisHeight - 0.035, probe.ledgeLip.z)
      .addScaledVector(_mantleFwd, 0.44);

    // Plant both hands cleanly at shoulder width just inside the ledge lip
    m.lHandSpot
      .set(probe.ledgeLip.x, probe.topY + 0.06 * this.anthropometry.footSoleOffset / 0.08, probe.ledgeLip.z)
      .addScaledVector(_mantleFwd, 0.13)
      .addScaledVector(_mantleRight, -this.anthropometry.shoulderHalfWidth);
    m.rHandSpot
      .set(probe.ledgeLip.x, probe.topY + 0.04, probe.ledgeLip.z)
      .addScaledVector(_mantleFwd, 0.13)
      .addScaledVector(_mantleRight, this.anthropometry.shoulderHalfWidth);

    // Verify each palm independently on the actual ledge, not an assumed plane.
    for (const spot of [m.lHandSpot,m.rHandSpot]) {
      _rayOrigin.copy(spot); _rayOrigin.y=probe.topY+0.30;
      const hit=world.raycast(_rayOrigin,_rayDown,0.50,this.handSurfaceHit);
      if(!hit || hit.normal.y<0.86 || Math.abs(hit.point.y-probe.topY)>0.08) {
        m.active=false; m.cooldown=0.25; return;
      }
      spot.copy(hit.point).addScaledVector(hit.normal,0.06*this.anthropometry.footSoleOffset/0.08);
    }
    if (lHandInit && rHandInit) {
      m.lHandStart.copy(lHandInit);
      m.rHandStart.copy(rHandInit);
      m.hasCustomHandStart = true;
    } else {
      m.hasCustomHandStart = false;
    }
    // Pick higher/forward foot as lead leg
    m.leadSide = lFootPos.y >= rFootPos.y ? -1 : 1;
    m.targetPelvisPos.copy(pelvisPos);
    this.prevTargetPelvisY = pelvisPos.y;

    this.left.swingStartPos.copy(lFootPos);
    this.right.swingStartPos.copy(rFootPos);
    this.left.wasSwing = false;
    this.right.wasSwing = false;
    this.left.isSwing = false;
    this.right.isSwing = false;
  }

  public update(
    dt: number,
    world: CollisionWorld,
    params: SimulationParams,
    pelvisPos: THREE.Vector3,
    pelvisVel: THREE.Vector3,
    lHip: THREE.Vector3,
    rHip: THREE.Vector3,
    lShoulder: THREE.Vector3,
    rShoulder: THREE.Vector3,
    fwd: THREE.Vector3,
    right: THREE.Vector3,
    moveDir: THREE.Vector3,
    moveMag: number,
    turnRate: number,
    grounded: boolean,
    hitStun: number,
    landingSquash: number,
    landingSide: -1 | 0 | 1,
    landingBalanceTimer: number,
    ragdollMode: boolean,
    getUpBlend: number,
    timeSec: number,
    landingTier: 0 | 1 | 2 | 3 = 0,
    landingProgress = 0,
    airTime = 0,
    airFlailIntensity = 0,
    slipDir?: THREE.Vector3,
    stumbleTimer = 0,
    climbVertInput?: number,
    climbLatInput?: number,
    carry?: CarryLoadState,
    actualLeftFoot?: THREE.Vector3,
    actualRightFoot?: THREE.Vector3
  ): GaitFrameOutput {
    this.output.stepEvents.length = 0;
    this.output.legContactIntent = undefined;
    this.output.climbActive = false;
    this.output.ropeActive = false;
    this.output.ropeClimbActive = false;
    this.output.ladderActive = false;
    this.output.traversalOverrideActive = false;
    this.output.traversalZeroGravity = false;
    this.output.traversalFreeFeet = false;
    this.output.crawlBlend = 0;
    this.output.kneelBlend = 0;
    this.output.proneBlend = 0;
    this.output.headPitch = 0;
    this.output.lKneeContactActive = false;
    this.output.rKneeContactActive = false;
    this.output.climbTargetVel.set(0, 0, 0);
    this.output.wallPushStrength = 0;
    this.output.wallPushDir.set(0, 0, 0);
    this.output.lHandContactActive = false;
    this.output.rHandContactActive = false;
    this.output.leftFootSupported = true;
    this.output.rightFootSupported = true;
    this.output.edgeInstability = 0;
    this.output.unsupportedFallDir.set(0, 0, 0);
    this.output.stumbleShouldCollapse = false;
    this.output.stepUpSpeedCap = undefined;
    this.output.stepApproachBlocked = false;
    this.output.stepUpPushAccel = undefined;
    const stumbleEnabled = params.stumbleEnabled !== false;
    if (!stumbleEnabled && this.stumbleRecovery.active) this.stumbleRecovery.reset();
    this.wallSlideActive = false;
    this.jumpLedgeLaunchRequested = false;

    const isCarrying = !!(carry?.active && !ragdollMode);
    const loadRatio = isCarrying ? THREE.MathUtils.clamp(carry!.loadRatio, 0.1, 1.3) : 0;
    this.carryBlend = dampValue(this.carryBlend, isCarrying ? 1 : 0, 12, dt);
    this.carryLoadRatio = isCarrying ? loadRatio : dampValue(this.carryLoadRatio, 0, 10, dt);

    if (this.mantle.cooldown > 0) this.mantle.cooldown = Math.max(0, this.mantle.cooldown - dt);
    if (this.wallClimb.cooldown > 0) this.wallClimb.cooldown = Math.max(0, this.wallClimb.cooldown - dt);
    if (this.vault.cooldown > 0) this.vault.cooldown = Math.max(0, this.vault.cooldown - dt);
    if (this.roll.cooldown > 0) this.roll.cooldown = Math.max(0, this.roll.cooldown - dt);
    if (this.ledgeHang.cooldown > 0) this.ledgeHang.cooldown = Math.max(0, this.ledgeHang.cooldown - dt);

    const narrow = this.narrowPassage.active && grounded && !ragdollMode && !isCarrying;
    this.narrowBlend = dampValue(this.narrowBlend, narrow ? 1 : 0, 12, dt);
    const horizSpeed = Math.hypot(pelvisVel.x, pelvisVel.z);
    const rawFwdAccel = THREE.MathUtils.clamp((horizSpeed - this.prevHorizSpeed) / Math.max(1e-4, dt), -18, 18);
    this.smoothFwdAccel = dampValue(this.smoothFwdAccel, rawFwdAccel, 10, dt);
    this.prevHorizSpeed = horizSpeed;
    if (
      grounded &&
      !ragdollMode &&
      !isCarrying &&
      !this.crawl.crouchRequested &&
      !this.crawl.isCrawling &&
      this.crouchPhase <= 0.05 &&
      moveMag > 0.25 &&
      horizSpeed < 1.15 &&
      this.smoothFwdAccel > 2.0
    ) {
      this.startMoveTimer = 0.22;
    } else if (this.startMoveTimer > 0) {
      this.startMoveTimer = Math.max(0, this.startMoveTimer - dt);
    }

    if (horizSpeed > 0.14) {
      _moveNorm.set(pelvisVel.x / horizSpeed, 0, pelvisVel.z / horizSpeed);
    } else if (moveMag > 0.08) {
      _moveNorm.copy(moveDir);
    } else {
      _moveNorm.copy(fwd);
    }

    const terrain = this.probeTerrain(world, pelvisPos, _moveNorm, moveMag > 0.08 || horizSpeed > 0.22);
    this.output.terrain = terrain;
    if (!grounded || ragdollMode || landingTier > 0 || terrain.isSlope || terrain.isStairAscent || terrain.isStairDescent) {
      this.brakeGrace = 0;
    } else if (moveMag > 0.08) {
      this.brakeHeading.copy(moveDir).setY(0).normalize();
      this.brakeGrace = horizSpeed > 0.65 ? 0.42 : 0;
    } else {
      this.brakeGrace = Math.max(0, this.brakeGrace - dt);
    }
    const alongBrake = pelvisVel.x * this.brakeHeading.x + pelvisVel.z * this.brakeHeading.z;
    const acrossBrake = Math.abs(pelvisVel.x * this.brakeHeading.z - pelvisVel.z * this.brakeHeading.x);
    const controlledBrake = moveMag <= 0.08 && this.brakeGrace > 0 &&
      alongBrake > -0.12 && acrossBrake < 0.52 && hitStun <= 0.05 && stumbleTimer <= 0.05;
    this.updateCeiling(world, pelvisPos, terrain.centerY, _moveNorm, horizSpeed, dt, grounded, airTime, ragdollMode, fwd, isCarrying);

    const charHScale = this.anthropometry.footSoleOffset / 0.08;
    const standingHeight = this.anthropometry.standingPelvisHeight + this.anthropometry.spineLen + this.anthropometry.neckLen + 0.218;
    const armReach = this.anthropometry.upperArmLen + this.anthropometry.forearmLen;

    // Cancel special states cleanly on ragdoll or heavy hitstun
    if (ragdollMode || hitStun > 0.35) {
      this.vault.active = false;
      this.roll.active = false;
      this.ledgeHang.active = false;
      this.ledgeHang.phase = 'none';
      this.sit.phase = 'none';
      this.heavyLift.active = false;
      this.stepOverHold.active = false;
    }

    // Active sit / stand_up sequence
    if (this.sit.phase !== 'none') {
      const sitOut = this.updateSitFrame(dt, lHip, rHip, lShoulder, rShoulder, terrain);
      if (sitOut) return sitOut;
    }

    // Active heavy_lift squat-to-cradle sequence
    if (this.heavyLift.active) {
      return this.updateHeavyLiftFrame(dt, pelvisPos, lHip, rHip, lShoulder, rShoulder, fwd, right, terrain);
    }

    // Active parkour vault sequence
    if (this.vault.active) {
      return this.updateVaultFrame(dt, lHip, rHip, lShoulder, rShoulder, terrain);
    }

    // Active landing shoulder-roll sequence (exponential force dissipation from high drops)
    if (this.roll.active) {
      return this.updateRollFrame(dt, world, lHip, rHip, lShoulder, rShoulder, terrain);
    }

    // Active ledge hang / catch / shimmy / drop sequence
    if (this.ledgeHang.active) {
      const lhVert = climbVertInput !== undefined ? climbVertInput : moveDir.dot(fwd) * moveMag;
      const lhLat = climbLatInput !== undefined ? climbLatInput : moveDir.dot(right) * moveMag;
      const lhOut = this.updateLedgeHangFrame(dt, world, pelvisPos, lHip, rHip, lShoulder, rShoulder, fwd, right, lhVert, lhLat, terrain);
      if (lhOut) return lhOut;
    }

    this.smoothSlopeGrade = dampValue(this.smoothSlopeGrade, terrain.slopeGrade, 10, dt);

    if (!this.floorYInitialized) {
      this.smoothFloorY = Math.max(-5, terrain.centerY);
      this.floorYInitialized = true;
    }

    // Cancel mantle or wall climb if ragdoll/heavy hit/carrying triggers
    if ((ragdollMode || isCarrying) && this.mantle.active) {
      this.mantle.active = false;
      this.mantle.cooldown = 0.6;
    }
    if ((ragdollMode || isCarrying || hitStun > 0.22) && this.wallClimb.active) {
      this.cancelWallClimb(0.6);
    }

    // Probe seatable bench availability nearby when idle/walking upright
    if (grounded && !ragdollMode && !isCarrying && !this.crawl.isCrawling && !this.mantle.active && !this.wallClimb.active) {
      probeSeatableSurface(world, pelvisPos, fwd, right, Math.max(-2, terrain.centerY), charHScale, this.seatProbe);
    } else {
      this.seatProbe.found = false;
    }

    // Probe Adaptive Obstacle Solver FIRST so step_over/vault/high_step resolve conflicts before ObstacleLocomotion
    if (
      grounded &&
      !ragdollMode &&
      !isCarrying &&
      !narrow &&
      !this.mantle.active &&
      !this.wallClimb.active &&
      !this.crawl.isCrawling &&
      this.crouchDepth < 0.08 &&
      hitStun <= 0.05 &&
      moveMag > 0.12 &&
      getUpBlend > 0.9
    ) {
      probeAdaptiveObstacle(world, pelvisPos, moveDir, Math.max(-2, terrain.centerY), horizSpeed, this.anthropometry, this.adaptiveProbe);
    } else {
      this.adaptiveProbe.found = false;
    }

    if (grounded && !ragdollMode && !narrow && !this.mantle.active && !this.wallClimb.active && !this.crawl.isCrawling && moveMag > 0.08) {
      this.obstacles.classify(world, pelvisPos, moveDir, terrain.centerY, this.anthropometry);
    } else {
      this.obstacles.action = 'none';
    }

    // Reconcile conflict: if AdaptiveTraversal handles the obstacle, never let ObstacleLocomotion hard-block speed
    if (this.adaptiveProbe.found && this.adaptiveProbe.decision.reachable && this.adaptiveProbe.decision.action !== 'blocked' && this.obstacles.action === 'blocked') {
      this.obstacles.action = 'none';
    }

    const raisedStep = this.raisedStep;
    const raisedStepAllowed = grounded && !ragdollMode && !isCarrying && !narrow && !this.crawl.isCrawling &&
      !this.crawl.crouchRequested && !this.mantle.active && !this.wallClimb.active &&
      hitStun <= 0.05 && getUpBlend > 0.9;
    if (!raisedStepAllowed || (raisedStep.phase > 0 && moveMag > 0.08 && raisedStep.dir.dot(moveDir) < 0.30) ||
        (raisedStep.phase === 1 && moveMag <= 0.05)) {
      raisedStep.phase = 0;
    }
    if (raisedStepAllowed && raisedStep.phase === 0 && moveMag > 0.12) {
      this.planRaisedStep(world, terrain.centerY, moveDir, lHip, rHip, charHScale);
    }

    const ledge = this.adaptiveProbe;
    const ledgeHeight = ledge.decision.obstacleHeight;
    if (raisedStep.phase === 0 && ledge.found && ledge.dist < 0.63 * charHScale &&
        ledge.decision.action === 'blocked' && ledgeHeight > maxUnassistedStepHeight(this.anthropometry) &&
        ledgeHeight < minAutomaticMantleHeight(this.anthropometry)) {
      // Stop both the drive and the walking pose. Otherwise active foot
      // motors can pull a stationary capsule up the face over several steps.
      this.output.stepApproachBlocked = true;
      moveMag = 0;
    }

    // Latch step_over until BOTH leading and trailing feet have stepped clear past the obstacle front lip
    if (!grounded || ragdollMode || isCarrying || narrow || this.crawl.isCrawling || this.mantle.active || this.wallClimb.active) {
      this.stepOverHold.active = false;
    } else if (
      !this.stepOverHold.active &&
      this.adaptiveProbe.found &&
      this.adaptiveProbe.decision.action === 'step_over' &&
      this.adaptiveProbe.decision.hasLandingSpace &&
      this.adaptiveProbe.dist < 0.88 * charHScale
    ) {
      this.stepOverHold.active = true;
      this.stepOverHold.timer = 0;
      this.stepOverHold.topY = this.adaptiveProbe.topY;
      this.stepOverHold.frontPoint.copy(this.adaptiveProbe.lipPoint);
      this.stepOverHold.landingPoint.copy(this.adaptiveProbe.landingPoint);
      this.stepOverHold.dir.set(moveDir.x, 0, moveDir.z);
      if (this.stepOverHold.dir.lengthSq() > 1e-4) this.stepOverHold.dir.normalize();
      else this.stepOverHold.dir.copy(fwd);
    } else if (this.obstacles.action === 'step-over' && !this.stepOverHold.active) {
      this.stepOverHold.active = true;
      this.stepOverHold.timer = 0;
      this.stepOverHold.topY = terrain.centerY + this.obstacles.height;
      this.stepOverHold.frontPoint.copy(pelvisPos).addScaledVector(_moveNorm, 0.25 * charHScale);
      this.stepOverHold.landingPoint.copy(this.obstacles.obstacleEnd);
      this.stepOverHold.dir.copy(_moveNorm);
    }

    if (this.stepOverHold.active) {
      this.stepOverHold.timer += dt;
      const frontProj = this.stepOverHold.frontPoint.dot(this.stepOverHold.dir);
      const lPassed = this.left.plantedPos.dot(this.stepOverHold.dir) > frontProj + 0.05 * charHScale;
      const rPassed = this.right.plantedPos.dot(this.stepOverHold.dir) > frontProj + 0.05 * charHScale;
      const bothFeetClear = lPassed && rPassed && !this.left.isSwing && !this.right.isSwing;
      const stoppedBefore = moveMag < 0.05 && !this.left.isSwing && !this.right.isSwing;
      if (bothFeetClear || stoppedBefore || this.stepOverHold.timer >= 0.78) {
        this.stepOverHold.active = false;
      } else {
        this.obstacles.action = 'step-over';
        this.obstacles.height = Math.max(0.20, this.stepOverHold.topY - terrain.centerY);
        this.obstacles.obstacleEnd.copy(this.stepOverHold.landingPoint);
      }
    }

    // Trigger adaptive Vault or Jump-Ledge-Catch when appropriate
    if (
      this.adaptiveProbe.found &&
      this.adaptiveProbe.dist < 0.72 * charHScale &&
      this.vault.cooldown <= 0 &&
      !this.mantle.active &&
      !this.wallClimb.active
    ) {
      const dec = this.adaptiveProbe.decision;
      if (dec.action === 'vault' && dec.hasLandingSpace) {
        beginVault(
          this.vault,
          pelvisPos,
          this.adaptiveProbe.lipPoint,
          this.adaptiveProbe.wallNormal,
          this.adaptiveProbe.topY,
          this.adaptiveProbe.landingPoint,
          horizSpeed,
          this.anthropometry
        );
        return this.updateVaultFrame(dt, lHip, rHip, lShoulder, rShoulder, terrain);
      } else if (dec.action === 'jump_ledge_catch' && dec.reachable && this.ledgeHang.cooldown <= 0 && horizSpeed > 1.35 * charHScale) {
        this.jumpLedgeLaunchRequested = true;
      }
    }

    // Controlled Ledge Drop when crouched and walking off an elevated drop-off
    if (
      grounded &&
      !ragdollMode &&
      !isCarrying &&
      this.crawl.crouchRequested &&
      !this.crawl.isCrawling &&
      this.ledgeHang.cooldown <= 0 &&
      moveMag > 0.16 &&
      terrain.centerY > 0.85 * charHScale
    ) {
      _trvOrigin.set(pelvisPos.x + moveDir.x * 0.45 * charHScale, terrain.centerY + 0.35, pelvisPos.z + moveDir.z * 0.45 * charHScale);
      const aheadFloor = world.raycast(_trvOrigin, _rayDown, 2.4 * charHScale, _trvHit);
      const dropDepth = aheadFloor ? terrain.centerY - aheadFloor.point.y : 2.4 * charHScale;
      if (dropDepth >= 0.92 * charHScale) {
        _trvOrigin.set(pelvisPos.x + moveDir.x * 0.55 * charHScale, terrain.centerY - 0.14 * charHScale, pelvisPos.z + moveDir.z * 0.55 * charHScale);
        _trvDir.set(-moveDir.x, 0, -moveDir.z).normalize();
        const lipFace = world.raycast(_trvOrigin, _trvDir, 0.72 * charHScale, _trvHit);
        if (lipFace && Math.abs(lipFace.normal.y) < 0.35) {
          beginLedgeCatch(this.ledgeHang, lipFace.point, lipFace.normal, terrain.centerY, pelvisPos, this.anthropometry, 'drop');
          const lhOut = this.updateLedgeHangFrame(dt, world, pelvisPos, lHip, rHip, lShoulder, rShoulder, fwd, right, 0, 0, terrain);
          if (lhOut) return lhOut;
        }
      }
    }

    // Airborne Ledge Catch (`ledge_catch` -> `ledge_hang`)
    if (
      !grounded &&
      !ragdollMode &&
      !isCarrying &&
      !this.mantle.active &&
      !this.wallClimb.active &&
      !this.vault.active &&
      !this.ledgeHang.active &&
      this.ledgeHang.cooldown <= 0 &&
      hitStun <= 0.15 &&
      pelvisVel.y < 3.4
    ) {
      _chestEst.copy(pelvisPos).add(this.output.chestOffset);
      const catchProbe = probeLedgeCatch(world, pelvisPos, _chestEst, fwd, moveDir, standingHeight, armReach, _climbLedgeProbe);
      if (catchProbe.found && catchProbe.dist < 0.72 * charHScale && (pelvisVel.y < 1.1 || moveMag > 0.15)) {
        beginLedgeCatch(this.ledgeHang, catchProbe.ledgeLip, catchProbe.wallNormal, catchProbe.topY, pelvisPos, this.anthropometry, 'catch');
        const lhOut = this.updateLedgeHangFrame(dt, world, pelvisPos, lHip, rHip, lShoulder, rShoulder, fwd, right, 0, 0, terrain);
        if (lhOut) return lhOut;
      }
    }

    this.ledgeProbe.found = false;
    this.wallClimbProbe.found = false;
    // Check for climbable knee-to-chest ledge or tall vertical wall ahead when approaching (blocked while carrying a cube)
    if (
      !ragdollMode &&
      !isCarrying &&
      !this.mantle.active &&
      !this.wallClimb.active &&
      !narrow &&
      !this.crawl.isCrawling &&
      this.crouchDepth < 0.08 &&
      hitStun <= 0.05 &&
      moveMag > 0.18 &&
      getUpBlend > 0.9 &&
      !terrain.isStairAscent &&
      !terrain.isStairDescent &&
      !this.stepOverHold.active &&
      raisedStep.phase === 0 &&
      !(this.adaptiveProbe.found &&
        (this.adaptiveProbe.decision.action === 'jump_ledge_catch' ||
          this.adaptiveProbe.decision.action === 'step_over' ||
          this.adaptiveProbe.decision.action === 'high_step' ||
          this.adaptiveProbe.decision.action === 'running_step_up'))
    ) {
      const refFloorY = grounded
        ? Math.max(-2, terrain.centerY)
        : Math.max(terrain.centerY, pelvisPos.y - 0.90);
      const p=this.anthropometry;
      const maxLedgeH = p.standingPelvisHeight + p.spineLen * 0.88;
      const standingH = p.standingPelvisHeight + p.spineLen + p.neckLen + 0.16;

      if (this.mantle.cooldown <= 0 && (grounded || pelvisVel.y >= -1.15)) {
        // A measured step beyond unaided knee height can use the existing hands-first mantle.
        // Preserve the previous entry threshold when there is no usable adaptive probe.
        const needsHands = grounded && this.adaptiveProbe.found && this.adaptiveProbe.decision.reachable &&
          (this.adaptiveProbe.decision.action === 'two_hand_mantle' ||
            this.adaptiveProbe.decision.action === 'one_hand_climb');
        const minLedgeH = needsHands ? minAutomaticMantleHeight(p) : p.standingPelvisHeight;
        probeClimbableLedge(world, pelvisPos, moveDir, refFloorY, this.ledgeProbe, minLedgeH, maxLedgeH, standingH);
        if (this.ledgeProbe.found && this.ledgeProbe.dist < 0.58) {
          this.wallClimb.engageTimer = 0;
          this.startMantle(world, pelvisPos, this.left.plantedPos, this.right.plantedPos, this.ledgeProbe);
        }
      }

      if (!this.mantle.active && this.wallClimb.cooldown <= 0) {
        probeClimbableWall(world, pelvisPos, moveDir, refFloorY, this.wallClimbProbe, maxLedgeH, 5.5, standingH);
        if (this.wallClimbProbe.found && this.wallClimbProbe.dist < 0.64) {
          if (!grounded && pelvisVel.y >= -1.15) {
            this.startWallClimb(world, pelvisPos, refFloorY, this.wallClimbProbe);
          } else if (grounded) {
            this.wallClimb.engageTimer += dt;
            if (this.wallClimb.engageTimer >= 0.12) {
              this.startWallClimb(world, pelvisPos, refFloorY, this.wallClimbProbe);
            }
          }
        } else {
          this.wallClimb.engageTimer = Math.max(0, this.wallClimb.engageTimer - dt * 3);
        }
      }
    } else {
      this.wallClimb.engageTimer = 0;
    }

    // Handle Active Vertical Wall Climbing
    if (this.wallClimb.active) {
      const climbResult = this.updateWallClimbFrame(
        dt,
        world,
        pelvisPos,
        lHip,
        rHip,
        lShoulder,
        rShoulder,
        fwd,
        right,
        moveDir,
        moveMag,
        terrain,
        climbVertInput,
        climbLatInput
      );
      if (climbResult) return climbResult;
    }

    // Handle Active Hand-Assisted Mantle / Platform Climb
    if (this.mantle.active) {
      return this.updateMantleFrame(dt, pelvisPos, lHip, rHip, lShoulder, rShoulder, fwd, right, terrain);
    }

    // Airborne Wall Slide detection (`wall_slide`) when descending along a tall vertical wall
    if (
      !grounded &&
      !ragdollMode &&
      !isCarrying &&
      airTime > 0.10 &&
      pelvisVel.y < -1.15 &&
      pelvisPos.y - terrain.centerY > 1.05 * charHScale
    ) {
      _trvOrigin.set(pelvisPos.x, pelvisPos.y + 0.35 * charHScale, pelvisPos.z);
      _trvDir.copy(moveMag > 0.12 ? moveDir : fwd);
      if (world.raycast(_trvOrigin, _trvDir, 0.64 * charHScale, _trvHit)) {
        if (Math.abs(_trvHit.normal.y) < 0.25 && _trvHit.collider.surfaceType !== 'ramp' && _trvHit.collider.aabbMax.y - terrain.centerY >= 1.45 * charHScale) {
          this.wallSlideActive = true;
          this.wallSlideNormal.set(_trvHit.normal.x, 0, _trvHit.normal.z).normalize();
          this.wallSlidePoint.copy(_trvHit.point);
        }
      }
    }

    // Probe narrow beam balance, automatic duck-under, and idle wall-lean
    if (grounded && !ragdollMode && !isCarrying && !narrow && !this.crawl.isCrawling && this.crouchDepth < 0.08 && !terrain.isStairAscent && !terrain.isStairDescent) {
      probeBeamBalance(world, pelvisPos, right, Math.max(-2, terrain.centerY), charHScale, this.beamProbe);
    } else {
      this.beamProbe.onBeam = false;
    }
    this.beamBlend = dampValue(this.beamBlend, this.beamProbe.onBeam ? 1 : 0, 10, dt);

    const underDuckCeiling = Number.isFinite(this.ceilingClearance) && this.ceilingClearance < standingHeight - 0.04 * charHScale;
    const effectiveCrouch = this.crawl.crouchRequested || (this.crawl.wasUnderCeiling && underDuckCeiling);
    if (grounded && !ragdollMode && !isCarrying && !narrow && !this.crawl.isCrawling && effectiveCrouch && moveMag > 0.08) {
      probeDuckUnder(world, pelvisPos, _moveNorm, Math.max(-2, terrain.centerY), standingHeight, this.anthropometry.standingPelvisHeight, this.duckProbe);
    } else {
      this.duckProbe.shouldDuck = false;
      this.duckProbe.clearance = Infinity;
    }
    const duckWanted =
      effectiveCrouch &&
      this.duckProbe.shouldDuck &&
      this.duckProbe.clearance < standingHeight - 0.14 * charHScale;
    this.duckBlend = dampValue(this.duckBlend, duckWanted ? 1 : 0, 12, dt);

    const minCrouchClear = Math.min(
      this.ceilingClearance,
      duckWanted ? this.duckProbe.clearance : Infinity
    );
    const adaptiveClearTarget =
      effectiveCrouch && this.crouchPhase > 0.05 && Number.isFinite(minCrouchClear)
        ? THREE.MathUtils.clamp((1.68 * charHScale - minCrouchClear) / (0.44 * charHScale), 0, 1)
        : 0;
    const adaptiveTarget = effectiveCrouch
      ? Math.max(this.duckBlend * 0.62, adaptiveClearTarget) * Math.min(1, this.crouchPhase * 1.4)
      : 0;
    this.adaptiveDuckBlend = dampValue(this.adaptiveDuckBlend, adaptiveTarget, 12, dt);

    if (grounded && !ragdollMode && !isCarrying && !narrow && !this.crawl.isCrawling && this.crouchDepth < 0.08 && moveMag <= 0.06 && horizSpeed < 0.18 && this.pushPull.mode === 'none') {
      _chestEst.copy(pelvisPos).add(this.output.chestOffset);
      probeWallLean(world, _chestEst, fwd, right, Math.max(-2, terrain.centerY), charHScale, this.wallLeanProbe);
    } else {
      this.wallLeanProbe.found = false;
    }
    this.wallLeanBlend = dampValue(this.wallLeanBlend, this.wallLeanProbe.found ? 1 : 0, 7, dt);

    // Probe nearby vertical walls for hand bracing & push-off (suppressed when crawling or carrying)
    _chestEst.copy(pelvisPos).add(this.output.chestOffset);
    if (!this.crawl.isCrawling && !isCarrying) {
      probeWallContacts(
        world,
        _chestEst,
        fwd,
        right,
        moveDir,
        moveMag,
        Math.max(0, terrain.centerY),
        this.wallProbe
      );
    } else {
      this.wallProbe.left.active = false;
      this.wallProbe.left.pushStrength = 0;
      this.wallProbe.right.active = false;
      this.wallProbe.right.pushStrength = 0;
      this.wallProbe.frontBlocked = false;
    }

    // Balance recovery check (COM vs support polygon midpoint)
    const footMidX = (this.left.plantedPos.x + this.right.plantedPos.x) * 0.5;
    const footMidZ = (this.left.plantedPos.z + this.right.plantedPos.z) * 0.5;
    const comErrX = pelvisPos.x + pelvisVel.x * 0.16 - footMidX;
    const comErrZ = pelvisPos.z + pelvisVel.z * 0.16 - footMidZ;
    const comErrDist = Math.hypot(comErrX, comErrZ);
    // Capture-point recovery uses the existing proven step cycle.
    const captureTime = Math.sqrt(Math.max(0.15, pelvisPos.y - terrain.centerY) / Math.max(1, params.gravity));
    const captureX = pelvisPos.x + pelvisVel.x * captureTime - footMidX;
    const captureZ = pelvisPos.z + pelvisVel.z * captureTime - footMidZ;
    if (!stumbleEnabled || !grounded || ragdollMode || moveMag > 0.08 || landingTier > 0 || controlledBrake) {
      this.recoveryHold = 0;
    } else if (Math.hypot(captureX, captureZ) > 0.23) {
      this.recoveryHold = 0.24;
    } else {
      this.recoveryHold = Math.max(0, this.recoveryHold - dt);
    }
    const isStumbling =
      stumbleEnabled && grounded && (hitStun > 0.05 || stumbleTimer > 0.05 || this.recoveryHold > 0 || (!controlledBrake && moveMag <= 0.08 && comErrDist > 0.14));

    if (isStumbling && moveMag <= 0.08) {
      const stepX = this.recoveryHold > 0 ? captureX : pelvisVel.x * 0.65 + comErrX * 1.6;
      const stepZ = this.recoveryHold > 0 ? captureZ : pelvisVel.z * 0.65 + comErrZ * 1.6;
      const stepLen = Math.hypot(stepX, stepZ);
      if (stepLen > 0.05) {
        _moveNorm.set(stepX / stepLen, 0, stepZ / stepLen);
      }
    }

    const landingCurve = evaluateLandingCurve(landingTier, landingProgress);
    const activeLandBrace = landingTier >= 2 && landingProgress < 0.56 && !isStumbling && horizSpeed < 1.1;
    // Step in place when yaw has displaced the hips relative to planted feet.
    const turnInPlace = grounded && !ragdollMode && moveMag <= 0.08 && horizSpeed < 0.35 &&
      (Math.abs(turnRate) > 0.45 ||
       Math.max(Math.hypot(lHip.x - this.left.plantedPos.x, lHip.z - this.left.plantedPos.z),
                Math.hypot(rHip.x - this.right.plantedPos.x, rHip.z - this.right.plantedPos.z)) > 0.16);
    const targetStrideW = (moveMag > 0.08 || isStumbling || turnInPlace) && !activeLandBrace ? 1.0 : 0.0;
    this.strideWeight = dampValue(this.strideWeight, targetStrideW, isStumbling ? 14 : 8.5, dt);

    // Smooth biomechanical Walk -> Run transition (blocked while carrying a cube; subdued on stairs & slopes)
    const paceScale = Math.sqrt((this.anthropometry.thighLen + this.anthropometry.shinLen) / 0.86);
    const rawRunT = THREE.MathUtils.clamp((horizSpeed / paceScale - 2.65) / 1.65, 0, 1);
    const targetRunBlend = rawRunT * rawRunT * (3 - 2 * rawRunT);
    const climbDamp = terrain.isStairAscent || terrain.isStairDescent ? 0.18 : terrain.isSlope ? 0.45 : 1.0;
    this.runBlend = dampValue(this.runBlend, (isCarrying ? 0 : targetRunBlend) * (1 - this.narrowBlend) * climbDamp * (1 - Math.min(1, this.crouchPhase)), 8, dt);
    this.dynRunBlend = dampValue(this.dynRunBlend, params.runStyle === 'dynamic' ? 1 : 0, 10, dt);
    const dynRun = THREE.MathUtils.smoothstep(this.runBlend, 0.22, 0.96) * this.dynRunBlend;

    const runStanceRatio = THREE.MathUtils.lerp(0.40, 0.30, this.dynRunBlend);
    const baseStanceRatio = narrow ? 0.72 : turnInPlace ? 0.65 : THREE.MathUtils.lerp(0.58, runStanceRatio, this.runBlend);
    const carryStanceTarget = Math.min(0.74, 0.62 + 0.10 * this.carryLoadRatio);
    const stanceRatio = Math.max(baseStanceRatio, THREE.MathUtils.lerp(baseStanceRatio, carryStanceTarget, this.carryBlend));

    // Stride sizing
    const gradeMag = Math.abs(this.smoothSlopeGrade);
    const slopeStrideScale =
      terrain.isStairAscent || terrain.isStairDescent
        ? 0.86
        : gradeMag > 0.12
          ? Math.max(0.76, 1 - gradeMag * 0.28)
          : 1.0;

    const legScale = (this.anthropometry.thighLen + this.anthropometry.shinLen) / 0.86;
    const maxRunStride = THREE.MathUtils.lerp(0.40, 0.55, dynRun) * legScale;
    const strideSpeedGain = THREE.MathUtils.lerp(0.10, 0.112, dynRun);
    let strideHalf = Math.min(maxRunStride, 0.12 * legScale + horizSpeed * strideSpeedGain) * this.strideWeight * slopeStrideScale;
    strideHalf *= 1 - Math.min(0.42, this.crouchPhase * 0.42);
    strideHalf *= 1 - 0.30 * this.carryLoadRatio * this.carryBlend;
    if (narrow) strideHalf = Math.min(strideHalf, 0.18 * legScale);
    if (turnInPlace && !isStumbling) strideHalf = 0;
    if (terrain.isStairAscent) {
      strideHalf = Math.max(strideHalf, 0.25 * this.strideWeight);
    }
    const exactFreq = (horizSpeed * stanceRatio) / Math.max(0.32, 2.0 * strideHalf);
    const cycleFreq = turnInPlace && !isStumbling ? 1.65 : isStumbling
      ? Math.max(2.0, exactFreq)
      : terrain.isStairAscent
        ? THREE.MathUtils.clamp(exactFreq * 1.15, 1.35, 2.35)
        : Math.max(1.10, exactFreq);

    if (this.strideWeight > 0.05 && grounded) {
      this.cycle = (this.cycle + cycleFreq * dt) % 1.0;
    }

    // Pelvic twist, thoracic counter-rotation, pelvic list & lateral weight shift
    const cycleSin = Math.sin(this.cycle * Math.PI * 2);
    const cycleCos = Math.cos(this.cycle * Math.PI * 2);
    const sharpCos = Math.tanh(2.5 * cycleCos) / Math.tanh(2.5);
    const sharpSin = Math.tanh(2.3 * cycleSin) / Math.tanh(2.3);
    const twistWave = THREE.MathUtils.lerp(cycleCos, sharpCos, dynRun);
    const shiftWave = THREE.MathUtils.lerp(cycleSin, sharpSin, dynRun);

    const carryTwistDamp = 1 - 0.45 * this.carryBlend;
    const pelvisTwistAmp = THREE.MathUtils.lerp(0.115, 0.26, dynRun) * carryTwistDamp;
    const shoulderCounterMult = THREE.MathUtils.lerp(1.18, 1.52, dynRun) * (1 - 0.35 * this.carryBlend);
    const targetPelvisTwist = twistWave * pelvisTwistAmp * this.strideWeight * (1-this.narrowBlend*0.9);
    const targetShoulderTwist = -targetPelvisTwist * shoulderCounterMult;
    const landBalW = Math.min(1, landingBalanceTimer * 2.2);
    const pelvicListAmp = THREE.MathUtils.lerp(0.020, 0.032, dynRun);
    const weightShiftAmp = THREE.MathUtils.lerp(0.032, 0.046, dynRun) * (1 + 0.32 * this.carryLoadRatio * this.carryBlend);
    const targetPelvicList = shiftWave * pelvicListAmp * this.strideWeight * (1-this.narrowBlend*0.5) + landingSide * 0.025 * landBalW;
    const targetWeightShift = -shiftWave * weightShiftAmp * this.strideWeight + landingSide * 0.065 * landBalW;

    const piv = this.momentumPivot.frame;
    const pivotActive = this.momentumPivot.state.active && piv.active && grounded && !ragdollMode;
    if (pivotActive) {
      if (piv.emitSkidStep) {
        this.output.stepEvents.push({
          side: this.momentumPivot.state.plantSide,
          strength: 0.88,
          surfaceType: terrain.centerNormalY < 0.99 ? 'wood' : 'floor',
        });
      }
      if (piv.emitDriveStep) {
        this.output.stepEvents.push({
          side: this.momentumPivot.state.plantSide === -1 ? 1 : -1,
          strength: 0.94,
          surfaceType: terrain.centerNormalY < 0.99 ? 'wood' : 'floor',
        });
      }
    }

    const speedBankFactor = THREE.MathUtils.clamp(horizSpeed / 3.2, 0.25, 1.85);
    const turnPelvicTilt = grounded && !isCarrying ? THREE.MathUtils.clamp(turnRate * 0.008 * speedBankFactor, -0.045, 0.045) : 0;

    const tractionEligible =
      grounded &&
      !ragdollMode &&
      !narrow &&
      !this.crawl.isCrawling &&
      this.crouchPhase <= 0.12 &&
      this.duckBlend <= 0.12 &&
      this.pushPull.mode === 'none' &&
      !this.mantle.active &&
      !this.wallClimb.active &&
      !this.vault.active &&
      !this.roll.active &&
      !this.ledgeHang.active &&
      this.sit.phase === 'none' &&
      !this.heavyLift.active &&
      getUpBlend > 0.9;
    const tractionFrame = this.surfaceTraction.step(
      dt,
      world,
      pelvisPos,
      pelvisVel,
      fwd,
      right,
      _moveNorm,
      moveMag,
      params.gravity,
      tractionEligible,
      charHScale
    );
    const slopeSlideActive = tractionEligible && tractionFrame.sliding && tractionFrame.slideBlend > 0.15 && !pivotActive;
    this.output.tractionFactor = tractionFrame.tractionFactor;
    this.output.slideGravityX = tractionFrame.slideGravityX;
    this.output.slideGravityZ = tractionFrame.slideGravityZ;
    this.output.slopeSlideActive = slopeSlideActive;
    if (slopeSlideActive && tractionFrame.emitSkidCue) {
      this.output.stepEvents.push({
        side: tractionFrame.stanceSide,
        strength: 0.42,
        surfaceType: 'wood',
      });
    }

    const stumbleEligible =
      stumbleEnabled && grounded &&
      !ragdollMode &&
      !narrow &&
      !this.crawl.isCrawling &&
      this.crouchPhase <= 0.12 &&
      this.duckBlend <= 0.12 &&
      this.pushPull.mode === 'none' &&
      !this.mantle.active &&
      !this.wallClimb.active &&
      !this.vault.active &&
      !this.roll.active &&
      !this.ledgeHang.active &&
      this.sit.phase === 'none' &&
      !this.heavyLift.active &&
      !pivotActive &&
      !slopeSlideActive &&
      getUpBlend > 0.9;

    // Predict instability before an actual impact. During intentional motion,
    // only unexpected sideways drift should interrupt the normal gait.
    const lateralDrift = moveMag > 0.08
      ? Math.abs(pelvisVel.x * moveDir.z - pelvisVel.z * moveDir.x)
      : 0;
    const supportError = stumbleEligible ? predictSupportError(
      pelvisPos, pelvisVel, this.left.plantedPos, this.right.plantedPos,
      this.left.isSupported && !this.left.isSwing, this.right.isSupported && !this.right.isSwing,
      terrain.centerY, params.gravity, charHScale, isCarrying ? carry!.massKg : 0,
      isCarrying ? carry!.worldPos : undefined
    ) : 0;
    const predictedStumble = !controlledBrake && Number.isFinite(supportError) &&
      supportError > (moveMag > 0.08 ? 0.48 : 0.32) * charHScale &&
      (moveMag <= 0.08 ? horizSpeed > 0.7 : lateralDrift > 1.9);
    if (
      stumbleEligible &&
      !this.stumbleRecovery.active &&
      this.stumbleRecovery.cooldown <= 0 &&
      (tractionFrame.exitedFast ||
        tractionFrame.triggerSlipStumble ||
        predictedStumble ||
        hitStun > 0.06 ||
        stumbleTimer > 0.06 ||
        (!controlledBrake && moveMag <= 0.08 && Math.hypot(captureX, captureZ) > 0.27 && horizSpeed > 0.55))
    ) {
      const hasSlipPush = tractionFrame.exitedFast || tractionFrame.triggerSlipStumble;
      const pushDirX = predictedStumble && moveMag > 0.08 && !hasSlipPush
        ? pelvisVel.x - moveDir.x * (pelvisVel.x * moveDir.x + pelvisVel.z * moveDir.z)
        : hasSlipPush
        ? tractionFrame.slipPushX
        : Math.abs(pelvisVel.x) + Math.abs(pelvisVel.z) > 0.25
          ? pelvisVel.x
          : comErrX;
      const pushDirZ = predictedStumble && moveMag > 0.08 && !hasSlipPush
        ? pelvisVel.z - moveDir.z * (pelvisVel.x * moveDir.x + pelvisVel.z * moveDir.z)
        : hasSlipPush
        ? tractionFrame.slipPushZ
        : Math.abs(pelvisVel.x) + Math.abs(pelvisVel.z) > 0.25
          ? pelvisVel.z
          : comErrZ;
      const sev = hasSlipPush
        ? (tractionFrame.exitedFast ? 0.65 : 0.48)
        : THREE.MathUtils.clamp(
            Math.max(horizSpeed / 3.6, comErrDist / 0.34, hitStun * 1.35, stumbleTimer * 0.9),
            0.35,
            0.95
          );
      this.stumbleRecovery.trigger(
        pushDirX,
        pushDirZ,
        sev,
        pelvisPos,
        this.left.targetPos,
        this.right.targetPos,
        world,
        params.gravity,
        pelvisVel,
        right,
        charHScale
      );
    }

    const stumbleFrame = this.stumbleRecovery.step(
      dt,
      world,
      pelvisPos,
      pelvisVel,
      this.left.targetPos,
      this.right.targetPos,
      fwd,
      right,
      params.gravity,
      stumbleEligible,
      charHScale
    );
    const stumbleActive = stumbleEligible && this.stumbleRecovery.active && stumbleFrame.active;
    this.output.stumbleShouldCollapse = stumbleFrame.shouldCollapse;
    if (stumbleActive && stumbleFrame.emitStepSide !== 0) {
      this.output.stepEvents.push({
        side: stumbleFrame.emitStepSide,
        strength: stumbleFrame.emitStepStrength,
        surfaceType: terrain.centerNormalY < 0.99 ? 'wood' : 'floor',
      });
    }

    const desiredPelvisTwist = pivotActive
      ? piv.pelvisTwist
      : stumbleActive
        ? stumbleFrame.pelvisTwist
        : slopeSlideActive
          ? tractionFrame.torsoTwist * 0.65
          : targetPelvisTwist;
    const desiredShoulderTwist = pivotActive
      ? piv.torsoTwist
      : stumbleActive
        ? stumbleFrame.torsoTwist
        : slopeSlideActive
          ? tractionFrame.torsoTwist
          : targetShoulderTwist;
    const desiredPelvicList = pivotActive
      ? piv.pelvicList
      : stumbleActive
        ? stumbleFrame.pelvicList
        : targetPelvicList + turnPelvicTilt;

    this.pelvisTwist = dampValue(this.pelvisTwist, desiredPelvisTwist, pivotActive || stumbleActive ? 18 : 12 + 4 * dynRun, dt);
    this.shoulderTwist = dampValue(this.shoulderTwist, desiredShoulderTwist, pivotActive || stumbleActive ? 18 : 12 + 4 * dynRun, dt);
    this.pelvicList = dampValue(this.pelvicList, desiredPelvicList, pivotActive || stumbleActive ? 16 : 12 + 4 * dynRun, dt);
    this.weightShift = dampValue(this.weightShift, pivotActive || stumbleActive ? 0 : targetWeightShift, 12 + 4 * dynRun, dt);

    // Spring-mass flight hop on run (peaks mid-flight around c=0.30/0.80, descends before 0.0/0.5 touchdown)
    const flightWave = Math.sin((this.cycle - 0.18) * Math.PI * 4);
    const flightLift =
      terrain.isStairAscent || terrain.isStairDescent
        ? 0
        : Math.max(0, flightWave) * (0.065 + 0.015 * dynRun) * this.runBlend * this.strideWeight;

    // Euphoria airborne anticipation: predictive time-to-impact braceBlend & active flailWeight
    const floorRefY = terrain.centerY > -9 ? terrain.centerY : 0;
    const distToFloor = Math.max(0, pelvisPos.y - floorRefY);
    const fallSpeed = Math.max(0, -pelvisVel.y);
    const timeToImpact = fallSpeed > 0.6 ? distToFloor / fallSpeed : 99;
    const rawTimeBrace =
      !grounded && fallSpeed > 1.2 ? THREE.MathUtils.clamp((0.28 - timeToImpact) / 0.18, 0, 1) : 0;
    const rawDistBrace =
      !grounded && fallSpeed > 1.4 ? THREE.MathUtils.clamp((1.38 - distToFloor) / 0.42, 0, 1) : 0;
    const braceBlend = !grounded ? Math.max(rawTimeBrace, rawDistBrace) : 0;
    const flailWeight = !grounded ? airFlailIntensity * (1 - braceBlend * 0.72) : 0;

    // Preserve previous final targets so crawl blending computes clean foot/knee velocities
    _prevCrawlLFoot.copy(this.left.prevTargetPos);
    _prevCrawlRFoot.copy(this.right.prevTargetPos);
    _prevCrawlLKnee.copy(this.left.prevKneePos);
    _prevCrawlRKnee.copy(this.right.prevKneePos);

    if (raisedStep.phase > 0) {
      this.applyRaisedStep(dt, world, pelvisPos, lHip, rHip, fwd, right, actualLeftFoot, actualRightFoot);
    } else {
      // Update each foot (Left = 0.0 phase, Right = 0.5 phase)
      this.updateFoot(
        this.left,
        lHip,
        0.0,
        stanceRatio,
        strideHalf,
        flightLift,
        horizSpeed,
        turnRate,
        grounded,
        pelvisPos,
        fwd,
        right,
        terrain,
        world,
        params,
        dt,
        landingTier,
        landingCurve,
        airTime,
        airFlailIntensity,
        braceBlend,
        dynRun,
        controlledBrake
      );
      this.updateFoot(
        this.right,
        rHip,
        0.5,
        stanceRatio,
        strideHalf,
        flightLift,
        horizSpeed,
        turnRate,
        grounded,
        pelvisPos,
        fwd,
        right,
        terrain,
        world,
        params,
        dt,
        landingTier,
        landingCurve,
        airTime,
        airFlailIntensity,
        braceBlend,
        dynRun,
        controlledBrake
      );

    }

    if (grounded && landingTier === 3 && landingProgress <= 0.72 && raisedStep.phase === 0 &&
        !this.crawl.isCrawling && !narrow) {
      this.applyLandingLegBrace(dt, world, terrain, landingProgress, lHip, rHip, fwd, right,
        actualLeftFoot, actualRightFoot, _prevCrawlLFoot, _prevCrawlRFoot, _prevCrawlLKnee, _prevCrawlRKnee);
    } else {
      this.landingFeetCaptured = false;
    }

    // Check single/double-leg edge overhang support (narrow beams, high ledges)
    const lSupY = this.left.supportGroundY;
    const rSupY = this.right.supportGroundY;
    const maxFootSupY = Math.max(lSupY, rSupY);
    const minFootSupY = Math.min(lSupY, rSupY);
    const refPlatformY = Math.max(terrain.centerY, maxFootSupY);
    const dropFromRef = refPlatformY - minFootSupY;
    const normalStairSpan =
      (terrain.isStairAscent || terrain.isStairDescent) && Math.abs(lSupY - rSupY) < 0.62;

    const isElevatedEdgeCheck =
      !ragdollMode &&
      !this.mantle.active &&
      !this.crawl.isCrawling &&
      landingTier === 0 &&
      !normalStairSpan &&
      raisedStep.phase === 0 &&
      refPlatformY > 0.38 &&
      dropFromRef > 0.38 &&
      pelvisPos.y - refPlatformY <= 1.08 &&
      pelvisVel.y > -2.5 &&
      pelvisPos.y - minFootSupY > 1.22;

    let teeterSide: -1 | 0 | 1 = 0;
    let teeterMag = 0;

    if (isElevatedEdgeCheck) {
      const lSupported = lSupY >= refPlatformY - 0.38;
      const rSupported = rSupY >= refPlatformY - 0.38;
      this.left.isSupported = lSupported;
      this.right.isSupported = rSupported;
      this.output.leftFootSupported = lSupported;
      this.output.rightFootSupported = rSupported;

      if (!lSupported && !rSupported) {
        this.edgeFallTimer += dt * 4.0;
        const dirX = Math.abs(pelvisVel.x) + Math.abs(pelvisVel.z) > 0.15 ? pelvisVel.x : _moveNorm.x;
        const dirZ = Math.abs(pelvisVel.x) + Math.abs(pelvisVel.z) > 0.15 ? pelvisVel.z : _moveNorm.z;
        const len = Math.hypot(dirX, dirZ) || 1;
        this.output.unsupportedFallDir.set(dirX / len, 0, dirZ / len);
        this.output.edgeInstability = 1.0;
        teeterMag = 1.0;
      } else if (lSupported !== rSupported) {
        const supFoot = lSupported ? this.left : this.right;
        const danglingFoot = lSupported ? this.right : this.left;
        const danglingHip = lSupported ? rHip : lHip;
        teeterSide = lSupported ? -1 : 1;

        // Visually suspend dangling foot in empty air instead of stretching 0.7m down to the lower ground
        const hangY = Math.max(
          danglingFoot.supportGroundY + this.anthropometry.footSoleOffset,
          danglingHip.y - 0.74
        );
        danglingFoot.targetPos.y = hangY;
        danglingFoot.plantedPos.y = hangY;
        danglingFoot.pitch = dampValue(danglingFoot.pitch, -0.34, 14, dt);
        _poleHint
          .copy(fwd)
          .addScaledVector(right, danglingFoot.side * 0.18)
          .addScaledVector(_upVec, 0.15)
          .normalize();
        solveTwoBoneIK(
          danglingHip,
          danglingFoot.targetPos,
          _poleHint,
          this.anthropometry.thighLen,
          this.anthropometry.shinLen,
          danglingFoot.kneeTarget,
          danglingFoot.targetPos,
          0.992, KNEE_LIMITS, danglingFoot.prevKneePos
        );

        let voidX = danglingFoot.targetPos.x - supFoot.plantedPos.x;
        let voidZ = danglingFoot.targetPos.z - supFoot.plantedPos.z;
        let voidLen = Math.hypot(voidX, voidZ);
        if (voidLen < 0.05) {
          voidX = right.x * danglingFoot.side;
          voidZ = right.z * danglingFoot.side;
          voidLen = 1;
        }
        voidX /= voidLen;
        voidZ /= voidLen;

        const comX = pelvisPos.x + pelvisVel.x * 0.08 - supFoot.plantedPos.x;
        const comZ = pelvisPos.z + pelvisVel.z * 0.08 - supFoot.plantedPos.z;
        const towardVoid = comX * voidX + comZ * voidZ;
        const distFromSup = Math.hypot(comX, comZ);
        const drivingOutward = moveMag > 0.12 && moveDir.x * voidX + moveDir.z * voidZ > 0.35;

        teeterMag = THREE.MathUtils.clamp((towardVoid - 0.02) / 0.11, 0.15, 1.0);

        if (towardVoid > 0.11 || distFromSup > 0.165 || (drivingOutward && towardVoid > 0.065)) {
          this.edgeFallTimer += dt * (towardVoid > 0.14 || drivingOutward ? 2.8 : 1.5);
          this.output.unsupportedFallDir.set(voidX, 0, voidZ);
          this.output.edgeInstability =
            towardVoid > 0.16 || this.edgeFallTimer >= 0.22
              ? 1.0
              : THREE.MathUtils.clamp(this.edgeFallTimer / 0.22, 0.25, 0.99);
        } else {
          this.edgeFallTimer = Math.max(0, this.edgeFallTimer - dt * 1.6);
          this.output.unsupportedFallDir.set(voidX, 0, voidZ);
          this.output.edgeInstability = THREE.MathUtils.clamp(teeterMag * 0.55, 0, 0.65);
        }
      } else {
        this.edgeFallTimer = Math.max(0, this.edgeFallTimer - dt * 2.5);
      }
    } else {
      this.left.isSupported = true;
      this.right.isSupported = true;
      this.edgeFallTimer = Math.max(0, this.edgeFallTimer - dt * 3.0);
    }

    this.edgeTeeterLevel = dampValue(this.edgeTeeterLevel, teeterMag, 12, dt);

    // Smooth continuous pelvis reference height (supported feet only so dangling foot never drags pelvis)
    const lFloor = this.left.isSupported
      ? this.left.plantedPos.y - this.anthropometry.footSoleOffset
      : terrain.centerY;
    const rFloor = this.right.isSupported
      ? this.right.plantedPos.y - this.anthropometry.footSoleOffset
      : terrain.centerY;
    const stanceAvgY = (lFloor + rFloor) * 0.5;
    const stanceHighY = Math.max(lFloor, rFloor);
    const stanceLowY = Math.min(lFloor, rFloor);

    let desiredFloorY = terrain.centerY;
    if (raisedStep.phase > 0) {
      const transferTime = raisedStep.phase === 2 ? raisedStep.elapsed : (raisedStep.running ? 0.20 : 0.32) + raisedStep.elapsed;
      const transfer = raisedStep.running
        ? raisedStep.phase === 1
          ? 0.28 * THREE.MathUtils.smoothstep(raisedStep.elapsed, 0.055, 0.22)
          : 0.28 + 0.72 * THREE.MathUtils.smoothstep(transferTime, 0, 0.28)
        : raisedStep.phase === 1 ? 0 : THREE.MathUtils.smoothstep(transferTime, 0, 0.37);
      desiredFloorY = THREE.MathUtils.lerp(raisedStep.ground, raisedStep.top, transfer);
    } else if (terrain.isStairAscent) {
      // Lookahead predicts the next tread for the foot, not the weight-bearing floor.
      const leftLoaded = this.left.locked && !this.left.isSwing && this.left.isSupported;
      const rightLoaded = this.right.locked && !this.right.isSwing && this.right.isSupported;
      const plantedTop = Math.max(leftLoaded ? lFloor : -Infinity, rightLoaded ? rFloor : -Infinity);
      desiredFloorY = Math.max(terrain.centerY, Number.isFinite(plantedTop) ? THREE.MathUtils.lerp(terrain.centerY, plantedTop, 0.65) : terrain.centerY);
    } else if (terrain.isSlope && this.smoothSlopeGrade > 0.06) {
      // On uphill ramps, keep floor reference aligned with center/leading contact — never dragged down by rear foot!
      desiredFloorY = Math.max(terrain.centerY, terrain.supportY, THREE.MathUtils.lerp(terrain.centerY, stanceHighY, 0.35));
    } else if (terrain.isStairDescent || this.smoothSlopeGrade < -0.08) {
      const lowerAnchor = Math.min(terrain.centerY, stanceLowY + 0.05);
      desiredFloorY = THREE.MathUtils.lerp(terrain.centerY, Math.min(stanceAvgY, lowerAnchor), 0.55);
    } else if (this.left.isSupported && this.right.isSupported) {
      desiredFloorY = THREE.MathUtils.lerp(terrain.centerY, stanceAvgY, 0.32);
    } else {
      desiredFloorY = this.left.isSupported ? lFloor : this.right.isSupported ? rFloor : terrain.centerY;
    }

    const floorDampRate = desiredFloorY > this.smoothFloorY ? 24 : 12;
    this.smoothFloorY = dampValue(this.smoothFloorY, desiredFloorY, floorDampRate, dt);

    const walkBob = Math.cos(this.cycle * Math.PI * 4 - Math.PI) * 0.020 * (1 - this.runBlend);
    const runHop = (0.010 + flightWave * (0.062 + 0.008 * dynRun)) * this.runBlend;
    const strideBob = raisedStep.phase > 0 ? 0 : (walkBob + runHop) * this.strideWeight;

    // Tall natural standing & compass-gait walk so legs straighten cleanly at idle and mid-stance
    const walkBaseDrop = 0.004 * this.strideWeight * (1 - this.runBlend);
    const runBaseDrop = (0.032 + 0.078 * dynRun) * this.runBlend * this.strideWeight;
    const climbSoft = this.smoothSlopeGrade > 0.08 ? Math.min(0.018, this.smoothSlopeGrade * 0.035) : 0;
    const descendSoft = this.smoothSlopeGrade < -0.08 ? Math.min(0.055, Math.abs(this.smoothSlopeGrade) * 0.075) : 0;
    const standingPelvisY =
      this.anthropometry.standingPelvisHeight - walkBaseDrop - runBaseDrop - climbSoft - descendSoft;

    // Two-stage biomechanical crouch/lean:
    // Crouch hinges at the hips first, then lowers the pelvis as the knees flex.
    // Adaptive duck_under (when C active under low overhead beams): bends deeper proportionally to clearance.
    const charScale = (this.anthropometry.standingPelvisHeight + this.anthropometry.spineLen + this.anthropometry.neckLen + 0.218) / 1.85;
    const spineCrouch = THREE.MathUtils.smoothstep(this.crouchPhase, 0.0, 0.50);
    const kneeCrouch = THREE.MathUtils.smoothstep(this.crouchPhase, 0.42, 1.0);
    const adaptiveDuck = this.adaptiveDuckBlend;
    const crouchPelvisDrop = (0.015 * spineCrouch + (0.335 * kneeCrouch + 0.045 * adaptiveDuck) * (1 - 0.4 * this.carryBlend)) * charScale;

    const effectiveLandingSquash = landingTier > 0 ? landingSquash * landingCurve : landingSquash;
    const carryPelvisDrop = (0.015 + 0.055 * this.carryLoadRatio) * charScale * this.carryBlend;
    const pushCrouchDrop =
      this.pushPull.mode === 'push' && this.pushPull.crateHalf >= 0.40 ? 0.055 * charScale : 0;
    let nextTargetPelvisY =
      this.smoothFloorY +
      standingPelvisY +
      strideBob -
      effectiveLandingSquash -
      crouchPelvisDrop -
      carryPelvisDrop -
      pushCrouchDrop +
      0.035 * this.narrowBlend;
    if (raisedStep.phase === 1 && (!raisedStep.running || raisedStep.elapsed < 0.055)) {
      // Keep weight on the old-floor foot. Braking can leave that foot behind
      // the body; staying at standing height would pull the entire foot up
      // when IK clamps an overextended leg.
      const holdLeft = raisedStep.lead > 0;
      const support = holdLeft ? raisedStep.left : raisedStep.right;
      const hip = holdLeft ? lHip : rHip;
      const reach = (this.anthropometry.thighLen + this.anthropometry.shinLen) * 0.98;
      const dx = hip.x - support.x, dz = hip.z - support.z;
      const allowedLift = Math.sqrt(Math.max(0, reach * reach - dx * dx - dz * dz));
      const reachHeight = support.y + allowedLift - (hip.y - pelvisPos.y);
      nextTargetPelvisY = Math.min(nextTargetPelvisY, Math.max(
        raisedStep.ground + standingPelvisY - 0.12 * charHScale, reachHeight));
    }
    // Limit pelvis height using the actual reach of planted, supported legs.
    // Leave flight, mantling and unsupported feet out of the constraint.
    if (raisedStep.phase === 0 && grounded && params.ikFootLock && this.runBlend < 0.5 && landingTier === 0 && !terrain.isStairAscent && !(terrain.isSlope && this.smoothSlopeGrade > 0.06)) {
      const maxReach = (this.anthropometry.thighLen + this.anthropometry.shinLen) * 0.988;
      for (let side = 0; side < 2; side++) {
        const foot = side === 0 ? this.left : this.right;
        const hip = side === 0 ? lHip : rHip;
        if (foot.isSwing || !foot.locked || !foot.isSupported || foot.supportGroundY <= -9) continue;
        const dx = hip.x - foot.plantedPos.x;
        const dz = hip.z - foot.plantedPos.z;
        const verticalReach = Math.sqrt(Math.max(0, maxReach * maxReach - dx * dx - dz * dz));
        const limit = foot.plantedPos.y + verticalReach - (hip.y - pelvisPos.y);
        // Bound the correction so an unreachable contact cannot collapse the torso.
        nextTargetPelvisY = Math.min(nextTargetPelvisY, Math.max(limit, this.smoothFloorY + standingPelvisY - 0.08));
      }
    }
    const pivotDrop = pivotActive ? piv.pelvisDrop * charScale : 0;
    const stumbleDrop = stumbleActive ? stumbleFrame.pelvisDrop : 0;
    const slideDrop = slopeSlideActive ? tractionFrame.pelvisDrop : 0;
    const nextTargetPelvisYBeforePivot = nextTargetPelvisY - pivotDrop - stumbleDrop - slideDrop;
    nextTargetPelvisY = nextTargetPelvisYBeforePivot;
    const prevPelvisYBeforeUpdate = this.prevTargetPelvisY;
    this.output.targetPelvisY = nextTargetPelvisY;
    this.output.targetPelvisVelY = THREE.MathUtils.clamp((nextTargetPelvisY - this.prevTargetPelvisY) / Math.max(1e-4, dt), -4.5, 4.5);
    this.prevTargetPelvisY = nextTargetPelvisY;
    this.output.pelvisTwist = this.pelvisTwist;
    this.output.shoulderTwist = this.shoulderTwist;
    this.output.pelvicList = this.pelvicList;
    this.output.weightShift = this.weightShift;

    // Spine & Head posture offsets (including multi-tier landing hinge, dynamic sprint lean & spine-first crouch)
    const breathe = Math.sin(timeSec * 2.2) * 0.006 * (1 - this.strideWeight);
    const slopeLean =
      this.smoothSlopeGrade > 0.05
        ? Math.min(0.22, this.smoothSlopeGrade * 0.28)
        : this.smoothSlopeGrade * 0.08;
    const turnBank = pivotActive
      ? piv.chestBankLat * charScale
      : THREE.MathUtils.clamp(turnRate * 0.024 * speedBankFactor, -0.21, 0.21);
    const rawAccelExcess =
      this.smoothFwdAccel > 1.8 && moveMag > 0.15
        ? this.smoothFwdAccel - 1.8
        : this.smoothFwdAccel < -1.8
          ? this.smoothFwdAccel + 1.8
          : 0;
    const accelBrakeLean = grounded && !isCarrying && !pivotActive
      ? THREE.MathUtils.clamp(rawAccelExcess * 0.012, -0.11, 0.11) * (1 - this.crawl.crawlBlend) * (1 - dynRun * 0.85)
      : 0;
    const landingChestFwd =
      landingTier === 3
        ? 0.34 * landingCurve
        : landingTier === 2
          ? 0.17 * landingCurve
          : landingTier === 1
            ? 0.055 * landingCurve
            : effectiveLandingSquash * 0.42;
    const landingChestDrop =
      landingTier === 3
        ? 0.21 * landingCurve
        : landingTier === 2
          ? 0.07 * landingCurve
          : landingTier === 1
            ? 0.025 * landingCurve
            : effectiveLandingSquash * 0.15;

    const dynLeanMaxRad = THREE.MathUtils.degToRad(
      THREE.MathUtils.clamp(params.dynamicRunLean ?? 35, 0, 65)
    );
    const dynAirScale = grounded ? 1.0 : 0.55;
    const baseRunLeanFwd = moveMag * (0.012 + this.runBlend * 0.105);
    const dynLeanAngle = moveMag * dynRun * dynLeanMaxRad * dynAirScale;
    const crouchSpineAngle = (spineCrouch * 1.02 + kneeCrouch * 0.06 + adaptiveDuck * 0.07) * (1 - 0.5 * this.carryBlend);
    const useDynOnly = dynRun > 0.001 && crouchSpineAngle <= dynLeanAngle;
    const activeSpineAngle = Math.max(dynLeanAngle, crouchSpineAngle);
    const spineYBase =
      activeSpineAngle > 0.01 || useDynOnly
        ? Math.cos(activeSpineAngle) * this.anthropometry.spineLen
        : this.anthropometry.spineLen;
    const spineFwdBase =
      activeSpineAngle > 0.01 || useDynOnly
        ? THREE.MathUtils.lerp(baseRunLeanFwd, Math.sin(activeSpineAngle) * this.anthropometry.spineLen, Math.max(dynRun, spineCrouch))
        : baseRunLeanFwd;
    const carryCounterLean = (0.032 + 0.095 * this.carryLoadRatio) * this.carryBlend * (1 - spineCrouch * 0.7);
    const pivotBrakeLean = pivotActive ? piv.chestBrakeFwd * charScale : 0;
    const leanFwd = spineFwdBase + slopeLean + landingChestFwd - carryCounterLean + accelBrakeLean + pivotBrakeLean;

    const counterLeanX = stumbleActive
      ? stumbleFrame.chestLeanX
      : slopeSlideActive
        ? tractionFrame.chestLeanX
        : isStumbling
          ? THREE.MathUtils.clamp(-pelvisVel.x * 0.045, -0.18, 0.18)
          : 0;
    const counterLeanZ = stumbleActive
      ? stumbleFrame.chestLeanZ
      : slopeSlideActive
        ? tractionFrame.chestLeanZ
        : isStumbling
          ? THREE.MathUtils.clamp(-pelvisVel.z * 0.045, -0.18, 0.18)
          : 0;

    // Subtle chest lean away from a wall we are pushing off
    const wallPushMax = Math.max(this.wallProbe.left.pushStrength, this.wallProbe.right.pushStrength);
    const wallBraceBackX = this.wallProbe.frontBlocked
      ? this.wallProbe.frontNormal.x * 0.08 * wallPushMax
      : 0;
    const wallBraceBackZ = this.wallProbe.frontBlocked
      ? this.wallProbe.frontNormal.z * 0.08 * wallPushMax
      : 0;
    const teeterShift = teeterSide * 0.095 * this.edgeTeeterLevel;

    const airLeanAmt = !grounded ? 0.09 * airFlailIntensity * (1 - braceBlend * 0.6) : 0;
    const airSlipX = slipDir ? slipDir.x * airLeanAmt : 0;
    const airSlipZ = slipDir ? slipDir.z * airLeanAmt : 0;
    const airBraceHunch = !grounded ? 0.12 * braceBlend * (0.35 + 0.65 * airFlailIntensity) : 0;

    const pushMassFactor = THREE.MathUtils.clamp(this.pushPull.crateMassKg / 35, 0.7, 1.35);
    const pushLeanFwd =
      this.pushPull.mode === 'push'
        ? 0.18 * pushMassFactor * charScale
        : this.pushPull.mode === 'pull'
          ? -0.14 * pushMassFactor * charScale
          : 0;
    const beamSwayLat =
      (-this.beamProbe.centerOffset * 0.42 + Math.sin(timeSec * 4.2) * 0.018) * this.beamBlend;
    const wallLeanShiftX =
      this.wallLeanBlend > 0.02 && this.wallLeanProbe.found
        ? -this.wallLeanProbe.wallNormal.x * 0.14 * charScale * this.wallLeanBlend
        : 0;
    const wallLeanShiftZ =
      this.wallLeanBlend > 0.02 && this.wallLeanProbe.found
        ? -this.wallLeanProbe.wallNormal.z * 0.14 * charScale * this.wallLeanBlend
        : 0;

    this.output.chestOffset
      .set(
        counterLeanX + wallBraceBackX + airSlipX + wallLeanShiftX,
        spineYBase + breathe - landingChestDrop - (!grounded ? 0.04 * braceBlend : 0) - (pivotActive ? piv.pelvisDrop * 0.28 : 0),
        counterLeanZ + wallBraceBackZ + airSlipZ + wallLeanShiftZ
      )
      .addScaledVector(fwd, leanFwd * (this.wallProbe.frontBlocked ? 0.25 : 1.0) + airBraceHunch + pushLeanFwd)
      .addScaledVector(right, this.weightShift + turnBank + teeterShift + beamSwayLat);

    // Shift torso toward the current supporting leg, without moving foot targets.
    let supportLean = 0;
    if (grounded && !ragdollMode && landingTier === 0 && !isStumbling && !pivotActive) {
      const l = this.left.isSupported && !this.left.isSwing;
      const r = this.right.isSupported && !this.right.isSwing;
      if (l !== r) supportLean = (l ? -1 : 1) * 0.035 * this.strideWeight;
    }
    this.supportLean = dampValue(this.supportLean, supportLean, 10, dt);
    if (!pivotActive) this.output.chestOffset.addScaledVector(right, this.supportLean);

    const dynNeckAngle = moveMag * dynRun * (dynLeanMaxRad * (0.42 / 0.82)) * dynAirScale;
    const neckY = THREE.MathUtils.lerp(this.anthropometry.neckLen, Math.cos(dynNeckAngle) * this.anthropometry.neckLen, dynRun);
    const neckFwd = THREE.MathUtils.lerp(0.015, Math.sin(dynNeckAngle) * this.anthropometry.neckLen, dynRun);
    const headLookLat = pivotActive ? Math.sin(piv.headLookYaw) * 0.075 : 0;
    this.output.headOffset
      .set(stumbleActive ? stumbleFrame.headLookX : 0, neckY - (landingTier === 3 ? 0.03 * landingCurve : 0) - (!grounded ? 0.025 * braceBlend : 0), stumbleActive ? stumbleFrame.headLookZ : 0)
      .addScaledVector(
        fwd,
        neckFwd - this.smoothSlopeGrade * 0.04 + (landingTier >= 2 ? 0.05 * landingCurve : 0) + (!grounded ? 0.05 * braceBlend : 0)
      )
      .addScaledVector(right, turnBank * 0.42 + headLookLat);
    if (this.duckBlend > 0.05) {
      this.output.headPitch = Math.max(this.output.headPitch, 0.28 * this.duckBlend);
    }

    // Bend the physical neck lightly forward on C, and deeper during adaptive duck_under while preserving neck length.
    if (this.crouchPhase > 0.005) {
      const neckAngle = spineCrouch * 0.20 + kneeCrouch * 0.04 + adaptiveDuck * 0.46;
      this.output.headOffset.set(0, Math.cos(neckAngle) * this.anthropometry.neckLen, 0)
        .addScaledVector(fwd, Math.sin(neckAngle) * this.anthropometry.neckLen);
    }

    const reflexEligible =
      grounded &&
      !ragdollMode &&
      !isCarrying &&
      !narrow &&
      this.crawl.crawlBlend < 0.15 &&
      this.sit.phase === 'none' &&
      !this.heavyLift.active &&
      this.pushPull.mode === 'none' &&
      getUpBlend > 0.9 &&
      !pivotActive &&
      landingTier === 0;
    _chestEst.copy(pelvisPos).add(this.output.chestOffset);
    const reflexFrame = this.limbReflexes.step(
      dt,
      reflexEligible,
      isStumbling || stumbleActive,
      world,
      _chestEst,
      pelvisVel,
      fwd,
      right,
      stumbleActive ? this.stumbleRecovery.stumbleDir.x : 0,
      stumbleActive ? this.stumbleRecovery.stumbleDir.z : 0,
      charHScale
    );
    if (reflexEligible && reflexFrame.clutchActive) {
      this.output.chestOffset.addScaledVector(fwd, 0.038 * reflexFrame.clutchWeight * charHScale);
      this.output.chestOffset.y -= 0.025 * reflexFrame.clutchWeight * charHScale;
      this.output.headOffset.y -= 0.020 * reflexFrame.clutchWeight * charHScale;
      _chestEst.copy(pelvisPos).add(this.output.chestOffset);
    }
    this.output.braceArrestNormal = reflexFrame.arrestNormal;
    this.output.braceArrestStrength = reflexEligible ? reflexFrame.arrestStrength : 0;

    // Arm counter-swing synced contralaterally to leg & shoulder twist (-cos peaks back on L when L leg lands forward)
    const armPhaseSin = -Math.cos(this.cycle * Math.PI * 2);
    const armPhase = THREE.MathUtils.lerp(
      armPhaseSin,
      Math.tanh(1.55 * armPhaseSin) / Math.tanh(1.55),
      dynRun
    );
    const climbArmBoost = terrain.isStairAscent || this.smoothSlopeGrade > 0.10 ? 1.28 : 1.0;
    const armScale = (this.anthropometry.upperArmLen + this.anthropometry.forearmLen) / 0.54;
    const swingAmp = armScale * Math.min(0.40, (0.12 + horizSpeed * 0.065) * climbArmBoost) * this.strideWeight;
    const lArmFwd = armPhase * swingAmp;
    const rArmFwd = -armPhase * swingAmp;
    const runArmBend = (this.runBlend * 0.22 + (climbArmBoost > 1 ? 0.08 : 0)) * this.strideWeight;

    const stumbleFlare = isStumbling
      ? Math.max(stumbleTimer > 0.05 ? 0.26 : 0, Math.min(0.30, 0.14 + comErrDist * 0.45))
      : 0;
    const teeterFlare = this.edgeTeeterLevel * 0.28;
    const descentFlare = this.smoothSlopeGrade < -0.15 ? 0.08 : 0;
    const landArmFlare =
      landingTier === 2 ? 0.24 * landingCurve : landingTier === 1 ? 0.07 * landingCurve : 0;
    const landArmFwd =
      landingTier === 2 ? 0.14 * landingCurve : landingTier === 1 ? 0.05 * landingCurve : 0;
    const airFlare = grounded
      ? Math.max(landArmFlare, stumbleFlare, teeterFlare, descentFlare)
      : 0.19;
    const airLift = grounded
      ? stumbleFlare * 0.75 + teeterFlare * 0.85 - (landingTier === 1 ? 0.06 * landingCurve : 0) + descentFlare * 0.4
      : 0.16;

    const lLandBal = (landingSide === 1 ? 0.14 : 0.03) * landBalW;
    const rLandBal = (landingSide === -1 ? 0.14 : 0.03) * landBalW;

    this.output.lElbowTarget
      .copy(lShoulder)
      .addScaledVector(right, -0.075 - airFlare * 0.55 - lLandBal * 0.5)
      .addScaledVector(fwd, lArmFwd * 0.55 - 0.025 - runArmBend * 0.35 + landArmFwd * 0.4);
    this.output.lElbowTarget.y += -0.26 * armScale + airLift * 0.5 + runArmBend * 0.25 + lLandBal * 0.4;

    this.output.lHandTarget
      .copy(this.output.lElbowTarget)
      .addScaledVector(right, -0.02 - airFlare * 0.5 - lLandBal * 0.7)
      .addScaledVector(fwd, lArmFwd + 0.055 + runArmBend * 0.92 + landArmFwd);
    this.output.lHandTarget.y += -0.24 * armScale + airLift + runArmBend + lLandBal;

    this.output.rElbowTarget
      .copy(rShoulder)
      .addScaledVector(right, 0.075 + airFlare * 0.55 + rLandBal * 0.5)
      .addScaledVector(fwd, rArmFwd * 0.55 - 0.025 - runArmBend * 0.35 + landArmFwd * 0.4);
    this.output.rElbowTarget.y += -0.26 * armScale + airLift * 0.5 + runArmBend * 0.25 + rLandBal * 0.4;

    this.output.rHandTarget
      .copy(this.output.rElbowTarget)
      .addScaledVector(right, 0.02 + airFlare * 0.5 + rLandBal * 0.7)
      .addScaledVector(fwd, rArmFwd + 0.055 + runArmBend * 0.92 + landArmFwd);
    this.output.rHandTarget.y += -0.24 * armScale + airLift + runArmBend + rLandBal;

    // Anatomically exact 2-bone IK arm pump for dynamic sprint: bent ~90 deg throughout,
    // forward hand drives up near upper chest/chin; back elbow punches back-up while forearm stays bent forward.
    if (dynRun > 0.01 && grounded) {
      const solveDynSprintArm = (
        shoulder: THREE.Vector3,
        side: -1 | 1,
        phase: number,
        outElbow: THREE.Vector3,
        outHand: THREE.Vector3
      ) => {
        const fwdT = (phase + 1) * 0.5; // 0 = max backswing, 1 = max forward drive
        const handFwd = THREE.MathUtils.lerp(-0.05, 0.23, fwdT) * armScale + landArmFwd;
        const handY = (THREE.MathUtils.lerp(-0.25, -0.03, fwdT) - 0.14 * Math.sin(fwdT * Math.PI)) * armScale + airLift * 0.5;
        const handLat = side * THREE.MathUtils.lerp(0.125, -0.015, fwdT) * armScale + side * (airFlare * 0.45);

        _wallHandGoal
          .copy(shoulder)
          .addScaledVector(fwd, handFwd)
          .addScaledVector(right, handLat);
        _wallHandGoal.y += handY;

        _armPole
          .copy(fwd)
          .multiplyScalar(THREE.MathUtils.lerp(-0.88, -0.35, fwdT))
          .addScaledVector(right, side * THREE.MathUtils.lerp(0.36, 0.35, fwdT))
          .addScaledVector(_upVec, THREE.MathUtils.lerp(-0.14, -0.87, fwdT))
          .normalize();

        solveTwoBoneIK(
          shoulder,
          _wallHandGoal,
          _armPole,
          this.anthropometry.upperArmLen,
          this.anthropometry.forearmLen,
          _wallElbowGoal,
          _clampedHand,
          0.992,
          ELBOW_LIMITS
        );
        outElbow.lerp(_wallElbowGoal, dynRun);
        outHand.lerp(_clampedHand, dynRun);
      };

      solveDynSprintArm(lShoulder, -1, armPhase, this.output.lElbowTarget, this.output.lHandTarget);
      solveDynSprintArm(rShoulder, 1, -armPhase, this.output.rElbowTarget, this.output.rHandTarget);
    }

    // GTA 4 Momentum Pivot: wide rotational counterbalance arm flare on skid, then pump into new direction
    if (pivotActive) {
      const flare = piv.skidAmount * 0.24;
      const driveW = piv.driveAmount;
      const turnSign = this.momentumPivot.state.turnSign;
      const applyPivotArm = (
        shoulder: THREE.Vector3,
        side: -1 | 1,
        outElbow: THREE.Vector3,
        outHand: THREE.Vector3
      ) => {
        const armDirFwd = side === turnSign ? -0.10 + 0.24 * driveW : 0.16 - 0.14 * driveW;
        const armDirLat = side * (0.18 + flare);
        _wallElbowGoal
          .copy(shoulder)
          .addScaledVector(right, armDirLat * 0.65)
          .addScaledVector(fwd, armDirFwd * 0.45);
        _wallElbowGoal.y += -0.18 * armScale + flare * 0.35;

        _wallHandGoal
          .copy(_wallElbowGoal)
          .addScaledVector(right, armDirLat * 0.55)
          .addScaledVector(fwd, armDirFwd * 0.85 + 0.12 * driveW);
        _wallHandGoal.y += -0.12 * armScale + flare * 0.45;

        const w = THREE.MathUtils.clamp(piv.skidAmount * 0.9 + piv.driveAmount * 0.5, 0, 1);
        outElbow.lerp(_wallElbowGoal, w);
        outHand.lerp(_wallHandGoal, w);
      };
      applyPivotArm(lShoulder, -1, this.output.lElbowTarget, this.output.lHandTarget);
      applyPivotArm(rShoulder, 1, this.output.rElbowTarget, this.output.rHandTarget);

      // Skid-plant & drive-out leg IK override
      this.applyPivotFootPose(
        this.left,
        lHip,
        pelvisPos,
        fwd,
        right,
        world,
        dt,
        _prevCrawlLFoot,
        _prevCrawlLKnee
      );
      this.applyPivotFootPose(
        this.right,
        rHip,
        pelvisPos,
        fwd,
        right,
        world,
        dt,
        _prevCrawlRFoot,
        _prevCrawlRKnee
      );
    }

    // GTA 4 Euphoria Stumble: asymmetric arm windmill + capture-point catch stepping
    if (stumbleActive) {
      const sevW = THREE.MathUtils.clamp(0.45 + stumbleFrame.severity * 0.55, 0.35, 1.0);
      const applyStumbleArm = (
        shoulder: THREE.Vector3,
        side: -1 | 1,
        outElbow: THREE.Vector3,
        outHand: THREE.Vector3
      ) => {
        const phase = stumbleFrame.windmillPhase + (side < 0 ? 0 : Math.PI * 0.92);
        const sSin = Math.sin(phase);
        const sCos = Math.cos(phase);
        const spread = (0.24 + 0.16 * stumbleFrame.severity) * armScale;
        _wallHandGoal
          .copy(shoulder)
          .addScaledVector(right, side * (spread + 0.08 * sCos * armScale))
          .addScaledVector(fwd, (0.14 + 0.19 * sSin) * armScale);
        _wallHandGoal.y += (-0.06 + 0.22 * sCos + 0.08 * stumbleFrame.severity) * armScale;

        _armPole
          .copy(right)
          .multiplyScalar(side * 0.65)
          .addScaledVector(fwd, -0.55)
          .addScaledVector(_upVec, -0.35)
          .normalize();
        solveTwoBoneIK(
          shoulder,
          _wallHandGoal,
          _armPole,
          this.anthropometry.upperArmLen,
          this.anthropometry.forearmLen,
          _wallElbowGoal,
          _clampedHand,
          0.955,
          ELBOW_LIMITS
        );
        outElbow.lerp(_wallElbowGoal, sevW);
        outHand.lerp(_clampedHand, sevW);
      };
      if (!isCarrying) {
        applyStumbleArm(lShoulder, -1, this.output.lElbowTarget, this.output.lHandTarget);
        applyStumbleArm(rShoulder, 1, this.output.rElbowTarget, this.output.rHandTarget);
      }

      this.applyStumbleFootPose(this.left, stumbleFrame.left, lHip, fwd, right, dt, _prevCrawlLFoot, _prevCrawlLKnee);
      this.applyStumbleFootPose(this.right, stumbleFrame.right, rHip, fwd, right, dt, _prevCrawlRFoot, _prevCrawlRKnee);
    }

    // GTA 4 Steep Slope Slide: surfer-brace foot stance + counterbalance arms
    if (slopeSlideActive && !stumbleActive && !pivotActive) {
      this.surfaceTraction.applySlideArmPose(
        lShoulder,
        rShoulder,
        fwd,
        right,
        this.anthropometry.upperArmLen,
        this.anthropometry.forearmLen,
        armScale,
        timeSec,
        this.output.lElbowTarget,
        this.output.lHandTarget,
        this.output.rElbowTarget,
        this.output.rHandTarget
      );

      for (const side of [-1, 1] as const) {
        const foot = side < 0 ? this.left : this.right;
        const hip = side < 0 ? lHip : rHip;
        this.slidePitchRef.pitch = foot.pitch;
        this.slidePitchRef.roll = foot.roll;
        this.slidePitchRef.yaw = foot.yaw;
        this.slidePitchRef.supportGroundY = foot.supportGroundY;
        this.surfaceTraction.applySlideFootPose(
          side,
          hip,
          pelvisPos,
          fwd,
          right,
          world,
          legScale,
          this.anthropometry.footSoleOffset,
          this.anthropometry.thighLen,
          this.anthropometry.shinLen,
          this.smoothFloorY,
          dt,
          foot.targetPos,
          foot.kneeTarget,
          foot.plantedNormal,
          foot.prevKneePos,
          foot.footVel,
          foot.kneeVel,
          foot.prevTargetPos,
          this.slidePitchRef
        );
        foot.pitch = this.slidePitchRef.pitch;
        foot.roll = this.slidePitchRef.roll;
        foot.yaw = this.slidePitchRef.yaw;
        foot.yawInitialized = true;
        foot.supportGroundY = this.slidePitchRef.supportGroundY;
        foot.isSupported = true;
        foot.isSwing = false;
        foot.wasSwing = false;
        foot.locked = false;
        foot.plantedPos.copy(foot.targetPos);
        foot.swingStartPos.copy(foot.targetPos);
      }
    }

    // Keep arms natural on light C lean and tucked comfortably above ground when adaptively ducking
    const crouchArmW = this.crouchPhase * (0.22 + 0.78 * adaptiveDuck) * (1 - this.crawl.crawlBlend);
    if (crouchArmW > 0.01 && grounded) {
      const tuckArm = (shoulder: THREE.Vector3, side: -1 | 1, armFwd: number, outElbow: THREE.Vector3, outHand: THREE.Vector3) => {
        _wallElbowGoal
          .copy(shoulder)
          .addScaledVector(right, side * 0.085 * armScale)
          .addScaledVector(fwd, -0.07 * armScale + armFwd * 0.42);
        _wallElbowGoal.y += -0.18 * armScale;

        _wallHandGoal
          .copy(_wallElbowGoal)
          .addScaledVector(right, side * 0.015 * armScale)
          .addScaledVector(fwd, 0.16 * armScale + armFwd * 0.48);
        _wallHandGoal.y += -0.08 * armScale;

        outElbow.lerp(_wallElbowGoal, crouchArmW);
        outHand.lerp(_wallHandGoal, crouchArmW);
      };
      tuckArm(lShoulder, -1, lArmFwd, this.output.lElbowTarget, this.output.lHandTarget);
      tuckArm(rShoulder, 1, rArmFwd, this.output.rElbowTarget, this.output.rHandTarget);
    }

    // Euphoria Airborne Arms: active windmill flailing smoothly transitioning into predictive catchFall brace before impact
    if (!grounded && (flailWeight > 0.02 || braceBlend > 0.02)) {
      const applyEuphoriaAirArm = (
        shoulder: THREE.Vector3,
        side: -1 | 1,
        outElbow: THREE.Vector3,
        outHand: THREE.Vector3
      ) => {
        if (flailWeight > 0.02) {
          const p = timeSec * 11.5 + (side === -1 ? 0 : Math.PI);
          const cosP = Math.cos(p);
          const sinP = Math.sin(p);
          _flailElbow
            .copy(shoulder)
            .addScaledVector(right, side * (0.20 + 0.07 * cosP))
            .addScaledVector(fwd, -0.02 + 0.12 * sinP);
          _flailElbow.y += 0.08 + 0.15 * cosP;

          _flailHand
            .copy(_flailElbow)
            .addScaledVector(right, side * (0.14 + 0.06 * Math.cos(p + 0.4)))
            .addScaledVector(fwd, 0.12 + 0.21 * Math.sin(p + 0.4));
          _flailHand.y += 0.06 + 0.21 * Math.cos(p + 0.4);

          const fw = Math.min(1, flailWeight);
          outElbow.lerp(_flailElbow, fw);
          outHand.lerp(_flailHand, fw);
        }

        if (braceBlend > 0.02) {
          _braceElbow
            .copy(shoulder)
            .addScaledVector(right, side * 0.19)
            .addScaledVector(fwd, 0.04);
          _braceElbow.y -= 0.13;

          _braceHand
            .copy(shoulder)
            .addScaledVector(right, side * 0.23)
            .addScaledVector(fwd, 0.34);
          _braceHand.y -= 0.35;

          const bw = braceBlend * (0.45 + 0.55 * airFlailIntensity);
          outElbow.lerp(_braceElbow, bw);
          outHand.lerp(_braceHand, bw);
        }
      };
      applyEuphoriaAirArm(lShoulder, -1, this.output.lElbowTarget, this.output.lHandTarget);
      applyEuphoriaAirArm(rShoulder, 1, this.output.rElbowTarget, this.output.rHandTarget);
    }

    // Tier 3 Heavy Landing: hands reach down and brace squarely on the ground during peak crouch
    if (grounded && landingTier === 3 && landingProgress >= 0.04 && landingProgress <= 0.70) {
      const braceIn = THREE.MathUtils.smoothstep(landingProgress, 0.04, 0.16);
      const braceOut = 1 - THREE.MathUtils.smoothstep(landingProgress, 0.46, 0.70);
      const braceWeight = braceIn * braceOut;
      if (braceWeight > 0.02) {
        const placeLandingBraceHand = (
          shoulder: THREE.Vector3,
          side: -1 | 1,
          outElbow: THREE.Vector3,
          outHand: THREE.Vector3
        ) => {
          _landingHandGoal
            .set(pelvisPos.x, pelvisPos.y, pelvisPos.z)
            .addScaledVector(fwd, 0.42)
            .addScaledVector(right, side * 0.26);
          _rayOrigin.set(_landingHandGoal.x, pelvisPos.y + 0.55, _landingHandGoal.z);
          const handHit = world.raycast(_rayOrigin, _rayDown, 2.5, _edgeHit);
          const handSurfY = handHit && handHit.point.y <= pelvisPos.y + 0.25 ? handHit.point.y : terrain.centerY;
          _landingHandGoal.y = Math.max(handSurfY + 0.055, shoulder.y - 0.48);

          _armPole
            .copy(right)
            .multiplyScalar(side * 0.65)
            .addScaledVector(fwd, -0.70)
            .addScaledVector(_upVec, -0.15)
            .normalize();
          solveTwoBoneIK(
            shoulder,
            _landingHandGoal,
            _armPole,
            this.anthropometry.upperArmLen,
            this.anthropometry.forearmLen,
            _landingElbowGoal,
            _clampedHand,
            0.999, ELBOW_LIMITS
          );
          outElbow.lerp(_landingElbowGoal, braceWeight);
          outHand.lerp(_clampedHand, braceWeight);
        };
        placeLandingBraceHand(lShoulder, -1, this.output.lElbowTarget, this.output.lHandTarget);
        placeLandingBraceHand(rShoulder, 1, this.output.rElbowTarget, this.output.rHandTarget);
        this.output.lHandPalmNormal.set(0, 1, 0);
        this.output.rHandPalmNormal.set(0, 1, 0);
        this.output.lHandContactActive = braceWeight > 0.35;
        this.output.rHandContactActive = braceWeight > 0.35;
      }
    }

    // Blend in Wall Hand-Bracing & Push-Off IK when near a wall
    this.lWallBlend = dampValue(this.lWallBlend, this.wallProbe.left.active ? 1 : 0, 14, dt);
    this.rWallBlend = dampValue(this.rWallBlend, this.wallProbe.right.active ? 1 : 0, 14, dt);

    if (this.lWallBlend > 0.03 && this.wallProbe.left.active) {
      this.applyWallBraceArmIK(
        lShoulder,
        this.wallProbe.left.point,
        this.wallProbe.left.normal,
        this.wallProbe.left.pushStrength,
        -1,
        fwd,
        right,
        this.lWallBlend,
        this.output.lElbowTarget,
        this.output.lHandTarget
      );
      this.output.lHandPalmNormal.copy(this.wallProbe.left.normal);
      this.output.lHandContactActive = true;
    }

    if (this.rWallBlend > 0.03 && this.wallProbe.right.active) {
      this.applyWallBraceArmIK(
        rShoulder,
        this.wallProbe.right.point,
        this.wallProbe.right.normal,
        this.wallProbe.right.pushStrength,
        1,
        fwd,
        right,
        this.rWallBlend,
        this.output.rElbowTarget,
        this.output.rHandTarget
      );
      this.output.rHandPalmNormal.copy(this.wallProbe.right.normal);
      this.output.rHandContactActive = true;
    }

    if (!this.ledgeProbe.found) {
      if (this.wallProbe.frontBlocked && this.wallProbe.frontDist < 0.60) {
        const nDotMove = -(moveDir.x * this.wallProbe.frontNormal.x + moveDir.z * this.wallProbe.frontNormal.z);
        if (nDotMove > 0.1 || this.wallProbe.frontDist < 0.48) {
          this.output.wallPushDir.copy(this.wallProbe.frontNormal);
          this.output.wallPushStrength = THREE.MathUtils.clamp((0.60 - this.wallProbe.frontDist) / 0.24, 0, 1);
        }
      } else if (wallPushMax > 0.30) {
        const dom = this.wallProbe.left.pushStrength >= this.wallProbe.right.pushStrength
          ? this.wallProbe.left
          : this.wallProbe.right;
        if (dom.dist < 0.54) {
          this.output.wallPushDir.copy(dom.normal);
          this.output.wallPushStrength = THREE.MathUtils.clamp((0.54 - dom.dist) / 0.22, 0, 0.85);
        }
      }
    }

    // Two-handed carry cradle IK gripping the cube in front of the torso
    if (this.carryBlend > 0.01 && isCarrying && carry) {
      const hScale = this.anthropometry.footSoleOffset / 0.08;
      const holdHeightOffset = (0.19 - 0.12 * loadRatio) * hScale;
      const holdFwdDist = 0.23 * hScale + carry.half * 0.94;
      const carryWalkBob = -Math.abs(Math.sin(this.cycle * Math.PI * 2)) * (0.010 + 0.015 * loadRatio) * this.strideWeight;
      _carryCubePos
        .copy(pelvisPos)
        .addScaledVector(fwd, holdFwdDist)
        .addScaledVector(right, this.weightShift * 0.35);
      _carryCubePos.y = pelvisPos.y + holdHeightOffset + carryWalkBob - this.crouchDepth * 0.18;
      this.carryHoldPos.copy(_carryCubePos);

      const gripSpread = carry.half + 0.03 * hScale;
      const gripDrop = (0.02 + 0.04 * loadRatio) * hScale;
      for (const side of [-1, 1] as const) {
        const shoulder = side < 0 ? lShoulder : rShoulder;
        const outElbow = side < 0 ? this.output.lElbowTarget : this.output.rElbowTarget;
        const outHand = side < 0 ? this.output.lHandTarget : this.output.rHandTarget;
        _carryHandGoal
          .copy(_carryCubePos)
          .addScaledVector(right, side * gripSpread)
          .addScaledVector(fwd, -carry.half * 0.14);
        _carryHandGoal.y -= gripDrop;
        _armPole
          .copy(fwd).multiplyScalar(-0.34)
          .addScaledVector(right, side * 0.70)
          .addScaledVector(_upVec, -0.62)
          .normalize();
        solveTwoBoneIK(
          shoulder,
          _carryHandGoal,
          _armPole,
          this.anthropometry.upperArmLen,
          this.anthropometry.forearmLen,
          _carryElbowGoal,
          _clampedHand,
          0.985,
          ELBOW_LIMITS
        );
        outElbow.lerp(_carryElbowGoal, this.carryBlend);
        outHand.lerp(_clampedHand, this.carryBlend);
      }
      this.output.lHandPalmNormal.copy(right);
      this.output.rHandPalmNormal.copy(right).negate();
      this.output.lHandContactActive = false;
      this.output.rHandContactActive = false;
    }

    // Beam balance lateral arm spread
    if (this.beamBlend > 0.03 && !stumbleActive && grounded && !isCarrying && !narrow && !this.crawl.isCrawling) {
      for (const side of [-1, 1] as const) {
        const shoulder = side < 0 ? lShoulder : rShoulder;
        const outElbow = side < 0 ? this.output.lElbowTarget : this.output.rElbowTarget;
        const outHand = side < 0 ? this.output.lHandTarget : this.output.rHandTarget;
        const wave = Math.sin(timeSec * 4.1 + (side < 0 ? 0 : Math.PI * 0.85)) * 0.065 * armScale;
        _trvHandGoal
          .copy(shoulder)
          .addScaledVector(right, side * 0.42 * armScale)
          .addScaledVector(fwd, 0.05 * armScale);
        _trvHandGoal.y = shoulder.y - 0.08 * armScale + wave;
        _trvPole
          .copy(fwd).multiplyScalar(-0.45)
          .addScaledVector(right, side * 0.35)
          .addScaledVector(_upVec, -0.75)
          .normalize();
        solveTwoBoneIK(shoulder, _trvHandGoal, _trvPole, this.anthropometry.upperArmLen, this.anthropometry.forearmLen, _trvElbowGoal, _clampedHand, 0.985, ELBOW_LIMITS);
        outElbow.lerp(_trvElbowGoal, this.beamBlend);
        outHand.lerp(_clampedHand, this.beamBlend);
      }
    }

    // Idle wall lean arm bracing
    if (this.wallLeanBlend > 0.03 && !stumbleActive && grounded && !isCarrying && !narrow && !this.crawl.isCrawling && this.wallLeanProbe.found) {
      const leanSide: -1 | 1 = this.wallLeanProbe.side === 1 ? 1 : -1;
      const shoulder = leanSide < 0 ? lShoulder : rShoulder;
      const outElbow = leanSide < 0 ? this.output.lElbowTarget : this.output.rElbowTarget;
      const outHand = leanSide < 0 ? this.output.lHandTarget : this.output.rHandTarget;
      _trvHandGoal
        .copy(this.wallLeanProbe.wallPoint)
        .addScaledVector(this.wallLeanProbe.wallNormal, 0.05 * charHScale);
      _trvHandGoal.y = shoulder.y - 0.14 * armScale;
      _trvPole.copy(this.wallLeanProbe.wallNormal).addScaledVector(fwd, -0.55).addScaledVector(_upVec, -0.35).normalize();
      solveTwoBoneIK(shoulder, _trvHandGoal, _trvPole, this.anthropometry.upperArmLen, this.anthropometry.forearmLen, _trvElbowGoal, _clampedHand, 0.99, ELBOW_LIMITS);
      outElbow.lerp(_trvElbowGoal, this.wallLeanBlend);
      outHand.lerp(_clampedHand, this.wallLeanBlend);
      if (leanSide < 0) {
        this.output.lHandPalmNormal.copy(this.wallLeanProbe.wallNormal);
        this.output.lHandContactActive = this.wallLeanBlend > 0.45;
      } else {
        this.output.rHandPalmNormal.copy(this.wallLeanProbe.wallNormal);
        this.output.rHandContactActive = this.wallLeanBlend > 0.45;
      }
    }

    // GTA 4 Hybrid Active Ragdoll: defensive hit-site clutch & predictive stagger wall/crate reach-to-brace
    if (reflexEligible && (reflexFrame.clutchActive || reflexFrame.lBraceActive || reflexFrame.rBraceActive)) {
      this.lContactRef.active = this.output.lHandContactActive;
      this.rContactRef.active = this.output.rHandContactActive;
      this.limbReflexes.applyArmReflexIK(
        lShoulder,
        rShoulder,
        _chestEst,
        fwd,
        right,
        this.anthropometry.upperArmLen,
        this.anthropometry.forearmLen,
        armScale,
        this.output.lElbowTarget,
        this.output.lHandTarget,
        this.output.rElbowTarget,
        this.output.rHandTarget,
        this.output.lHandPalmNormal,
        this.output.rHandPalmNormal,
        this.lContactRef,
        this.rContactRef
      );
      this.output.lHandContactActive = this.lContactRef.active;
      this.output.rHandContactActive = this.rContactRef.active;
      if (reflexFrame.arrestStrength > 0.12 && this.output.wallPushStrength < reflexFrame.arrestStrength * 0.65) {
        this.output.wallPushDir.copy(reflexFrame.arrestNormal);
        this.output.wallPushStrength = reflexFrame.arrestStrength * 0.65;
      }
    }

    // Wall slide palm bracing against vertical wall during descent
    if (this.wallSlideActive && !grounded && !isCarrying) {
      _trvRight.set(-this.wallSlideNormal.z, 0, this.wallSlideNormal.x).normalize();
      for (const side of [-1, 1] as const) {
        const shoulder = side < 0 ? lShoulder : rShoulder;
        const outElbow = side < 0 ? this.output.lElbowTarget : this.output.rElbowTarget;
        const outHand = side < 0 ? this.output.lHandTarget : this.output.rHandTarget;
        _trvHandGoal
          .set(this.wallSlidePoint.x, shoulder.y + 0.12 * armScale, this.wallSlidePoint.z)
          .addScaledVector(this.wallSlideNormal, 0.05 * charHScale)
          .addScaledVector(_trvRight, side * this.anthropometry.shoulderHalfWidth * 0.9);
        _trvPole.copy(this.wallSlideNormal).addScaledVector(_trvRight, side * 0.45).addScaledVector(_upVec, -0.55).normalize();
        solveTwoBoneIK(shoulder, _trvHandGoal, _trvPole, this.anthropometry.upperArmLen, this.anthropometry.forearmLen, _trvElbowGoal, _clampedHand, 0.99, ELBOW_LIMITS);
        outElbow.copy(_trvElbowGoal);
        outHand.copy(_clampedHand);
      }
      this.output.lHandPalmNormal.copy(this.wallSlideNormal);
      this.output.rHandPalmNormal.copy(this.wallSlideNormal);
      this.output.lHandContactActive = true;
      this.output.rHandContactActive = true;
    }

    // Physical crate push / pull two-handed contact IK (clamped to anatomical shoulder span for tall shoulder cubes)
    if (this.pushPull.mode !== 'none' && grounded && !isCarrying && !narrow && !this.crawl.isCrawling) {
      const isPull = this.pushPull.mode === 'pull';
      const isTallCube = this.pushPull.crateHalf >= 0.40;
      const maxShoulderSpread = this.anthropometry.shoulderHalfWidth + 0.09 * charHScale;
      const spread = isPull
        ? (isTallCube ? Math.min(this.pushPull.crateHalf * 0.78, maxShoulderSpread) : Math.min(this.pushPull.crateHalf + 0.025 * charHScale, maxShoulderSpread))
        : Math.min(this.pushPull.crateHalf * 0.72, maxShoulderSpread);
      const crateBottom = this.pushPull.cratePos.y - this.pushPull.crateHalf;
      const crateTop = this.pushPull.cratePos.y + this.pushPull.crateHalf;
      const gripY = isPull && isTallCube
        ? THREE.MathUtils.clamp(lShoulder.y + 0.04 * armScale, crateBottom + 0.20, crateTop - 0.06 * armScale)
        : THREE.MathUtils.clamp(lShoulder.y - 0.10 * armScale, crateBottom + 0.16, crateTop - 0.12 * armScale);
      const faceOutOffset = isPull && isTallCube
        ? this.pushPull.crateHalf + 0.018 * charHScale
        : this.pushPull.crateHalf + 0.025 * charHScale;
      for (const side of [-1, 1] as const) {
        const shoulder = side < 0 ? lShoulder : rShoulder;
        const outElbow = side < 0 ? this.output.lElbowTarget : this.output.rElbowTarget;
        const outHand = side < 0 ? this.output.lHandTarget : this.output.rHandTarget;
        _trvHandGoal
          .set(this.pushPull.cratePos.x, gripY, this.pushPull.cratePos.z)
          .addScaledVector(this.pushPull.normal, faceOutOffset)
          .addScaledVector(right, side * spread);
        _trvPole.copy(fwd).multiplyScalar(-0.42).addScaledVector(right, side * 0.55).addScaledVector(_upVec, -0.55).normalize();
        solveTwoBoneIK(shoulder, _trvHandGoal, _trvPole, this.anthropometry.upperArmLen, this.anthropometry.forearmLen, _trvElbowGoal, _clampedHand, 0.985, ELBOW_LIMITS);
        outElbow.copy(_trvElbowGoal);
        outHand.copy(_clampedHand);
      }
      if (isPull && isTallCube) {
        this.output.lHandPalmNormal.set(this.pushPull.normal.x * 0.45, -0.88, this.pushPull.normal.z * 0.45).normalize();
        this.output.rHandPalmNormal.copy(this.output.lHandPalmNormal);
      } else if (isPull) {
        this.output.lHandPalmNormal.copy(right);
        this.output.rHandPalmNormal.copy(right).negate();
      } else {
        this.output.lHandPalmNormal.copy(this.pushPull.normal);
        this.output.rHandPalmNormal.copy(this.pushPull.normal);
      }
      this.output.lHandContactActive = true;
      this.output.rHandContactActive = true;
    }

    if (narrow) {
      // Face one wall, slide hands over its surface; never apply the regular push-off.
      this.output.wallPushStrength = 0;
      this.output.wallPushDir.set(0,0,0);
      this.output.lHandContactActive = false;
      this.output.rHandContactActive = false;
      const normal = this.narrowPassage.normal;
      const h = this.anthropometry.footSoleOffset / 0.08;
      if(!this.wallHandInitialized) {
        this.wallHandPelvis.copy(pelvisPos);
        this.wallHandInitialized=true;
        this.wallHandTravel=0;
      }
      const travel=(pelvisPos.x-this.wallHandPelvis.x)*right.x+(pelvisPos.z-this.wallHandPelvis.z)*right.z;
      this.wallHandPelvis.copy(pelvisPos);
      this.wallHandTravel += Math.min(Math.abs(travel),0.04);
      const direction = Math.abs(travel)>0.0002 ? Math.sign(travel) : Math.sign(moveDir.dot(right));
      for (const side of [-1,1] as const) {
        const state=this.wallHands[side<0?0:1];
        const shoulder = side < 0 ? lShoulder : rShoulder;
        const hand = side<0?this.output.lHandTarget:this.output.rHandTarget;
        const elbow = side<0?this.output.lElbowTarget:this.output.rElbowTarget;
        const phase=(this.wallHandTravel/(0.34*h)+(side<0?0:0.5))%1;
        const swing=phase>0.65;
        const replant = !state.valid || (swing && !state.moving);
        if(replant) {
          _rayOrigin.copy(shoulder).addScaledVector(right,(side*0.055+direction*0.12)*h);
          _rayOrigin.y-=0.10*h;
          _armPole.copy(normal).negate();
          const hit=world.raycast(_rayOrigin,_armPole,0.72*h,this.handSurfaceHit);
          if(!hit || hit.normal.dot(normal)<0.8) {state.valid=false;continue;}
          state.target.copy(hit.point).addScaledVector(normal,0.06*h);
          if(!state.valid) state.planted.copy(state.target);
          state.from.copy(state.planted);
          state.valid=true;
        }
        if(!state.valid) continue;
        if(swing) {
          const u=THREE.MathUtils.smoothstep(phase,0.65,1);
          state.planted.copy(state.from).lerp(state.target,u);
          _wallHandGoal.copy(state.planted).addScaledVector(normal,0.055*h*Math.sin(u*Math.PI));
          _wallHandGoal.y+=0.045*h*Math.sin(u*Math.PI);
        } else {
          if(state.moving) state.planted.copy(state.target);
          _wallHandGoal.copy(state.planted);
        }
        state.moving=swing;
        _armPole.copy(normal).addScaledVector(right,side*0.30).addScaledVector(_upVec,-0.9).normalize();
        solveTwoBoneIK(shoulder,_wallHandGoal,_armPole,this.anthropometry.upperArmLen,this.anthropometry.forearmLen,
          _wallElbowGoal,_clampedHand,0.999,ELBOW_LIMITS);
        elbow.lerp(_wallElbowGoal,this.narrowBlend);
        hand.lerp(_clampedHand,this.narrowBlend);
        const planted=!swing && _clampedHand.distanceToSquared(_wallHandGoal)<0.0025;
        if (side<0) {this.output.lHandPalmNormal.copy(normal);this.output.lHandContactActive=planted;}
        else {this.output.rHandPalmNormal.copy(normal);this.output.rHandContactActive=planted;}
      }
      this.output.chestOffset.set(0,this.anthropometry.spineLen,0);
      this.output.headOffset.set(0,this.anthropometry.neckLen,0);
    }
    if (!narrow) { this.wallHandInitialized=false; for(const hand of this.wallHands){hand.valid=false;hand.moving=false;} }
    this.output.mantleActive = false;

    const cb = this.crawl.crawlBlend;
    if (cb > 0.01 && grounded && !ragdollMode && !narrow) {
      const floorRef = terrain.centerY > -9 ? terrain.centerY : 0;
      const crawlPose = this.crawl.computePose(
        dt,
        world,
        this.anthropometry,
        pelvisPos,
        fwd,
        right,
        floorRef,
        this.ceilingClearance,
        horizSpeed,
        moveMag,
        timeSec
      );

      if (cb > 0.25) {
        this.output.wallPushStrength = 0;
        this.output.wallPushDir.set(0, 0, 0);
      }

      const blendedPelvisY = THREE.MathUtils.lerp(this.output.targetPelvisY, crawlPose.pelvisY, cb);
      this.output.targetPelvisY = blendedPelvisY;
      this.output.targetPelvisVelY = THREE.MathUtils.clamp(
        (blendedPelvisY - prevPelvisYBeforeUpdate) / Math.max(1e-4, dt),
        -4.5,
        4.5
      );
      this.prevTargetPelvisY = blendedPelvisY;

      this.pelvisTwist = THREE.MathUtils.lerp(this.pelvisTwist, crawlPose.pelvisTwist, cb);
      this.shoulderTwist = THREE.MathUtils.lerp(this.shoulderTwist, crawlPose.shoulderTwist, cb);
      this.pelvicList = THREE.MathUtils.lerp(this.pelvicList, crawlPose.pelvicList, cb);
      this.weightShift = THREE.MathUtils.lerp(this.weightShift, crawlPose.weightShift, cb);
      this.output.pelvisTwist = this.pelvisTwist;
      this.output.shoulderTwist = this.shoulderTwist;
      this.output.pelvicList = this.pelvicList;
      this.output.weightShift = this.weightShift;

      this.output.chestOffset.lerp(crawlPose.chestOffset, cb);
      this.output.headOffset.lerp(crawlPose.headOffset, cb);
      this.output.headPitch = crawlPose.headPitch * cb;

      this.output.lElbowTarget.lerp(crawlPose.lElbowTarget, cb);
      this.output.lHandTarget.lerp(crawlPose.lHandTarget, cb);
      this.output.rElbowTarget.lerp(crawlPose.rElbowTarget, cb);
      this.output.rHandTarget.lerp(crawlPose.rHandTarget, cb);

      if (cb > 0.45) {
        this.output.lHandPalmNormal.set(0, 1, 0);
        this.output.rHandPalmNormal.set(0, 1, 0);
        this.output.lHandContactActive = crawlPose.lHandContactActive;
        this.output.rHandContactActive = crawlPose.rHandContactActive;
        this.output.lKneeContactActive = crawlPose.lKneeContactActive;
        this.output.rKneeContactActive = crawlPose.rKneeContactActive;
      }

      const bodyYaw = Math.atan2(fwd.x, fwd.z);
      const invDt = 1 / Math.max(1e-4, dt);
      const blendCrawlFoot = (
        foot: FootGaitState,
        target: THREE.Vector3,
        knee: THREE.Vector3,
        pitch: number,
        prevFoot: THREE.Vector3,
        prevKnee: THREE.Vector3
      ) => {
        foot.targetPos.lerp(target, cb);
        foot.kneeTarget.lerp(knee, cb);
        foot.pitch = THREE.MathUtils.lerp(foot.pitch, pitch, cb);
        foot.roll = THREE.MathUtils.lerp(foot.roll, 0, cb);
        foot.pivotPitch *= 1 - cb;
        if (cb > 0.35) {
          foot.yaw = dampAngle(foot.yaw, bodyYaw, 18, dt);
          foot.plantedPos.copy(foot.targetPos);
          foot.swingStartPos.copy(foot.targetPos);
          foot.isSwing = false;
          foot.wasSwing = false;
          foot.locked = true;
          foot.isSupported = true;
          foot.supportGroundY = floorRef;
        }
        foot.footVel.copy(foot.targetPos).sub(prevFoot).multiplyScalar(invDt);
        foot.kneeVel.copy(foot.kneeTarget).sub(prevKnee).multiplyScalar(invDt);
        if (foot.footVel.lengthSq() > 196) foot.footVel.setLength(14);
        if (foot.kneeVel.lengthSq() > 196) foot.kneeVel.setLength(14);
        foot.prevTargetPos.copy(foot.targetPos);
        foot.prevKneePos.copy(foot.kneeTarget);
      };

      blendCrawlFoot(this.left, crawlPose.lFootTarget, crawlPose.lKneeTarget, crawlPose.lFootPitch, _prevCrawlLFoot, _prevCrawlLKnee);
      blendCrawlFoot(this.right, crawlPose.rFootTarget, crawlPose.rKneeTarget, crawlPose.rFootPitch, _prevCrawlRFoot, _prevCrawlRKnee);

      if (cb > 0.50) {
        this.output.stepEvents.length = 0;
        for (const ev of crawlPose.stepEvents) {
          this.output.stepEvents.push(ev);
        }
      }
    }

    this.output.crawlBlend = this.crawl.crawlBlend;
    this.output.kneelBlend = this.crawl.kneelBlend;
    this.output.proneBlend = this.crawl.proneBlend;

    // Determine human-readable locomotion state
    let state: CharacterLocomotionState = 'idle';
    if (ragdollMode) {
      state = 'ragdoll';
    } else if (getUpBlend < 0.95) {
      state = 'getup';
    } else if (!grounded) {
      state = this.wallSlideActive ? 'wall_slide' : 'airborne';
    } else if (narrow) {
      state = 'squeeze';
    } else if (
      this.crawl.proneBlend >= 0.45 ||
      (this.crawl.targetStance === 'prone_crawl' && this.crawl.crawlBlend > 0.35)
    ) {
      state = 'crawl_prone';
    } else if (
      this.crawl.kneelBlend >= 0.35 ||
      (this.crawl.targetStance === 'kneel_crawl' && this.crawl.crawlBlend > 0.30)
    ) {
      state = 'crawl_knees';
    } else if (this.pushPull.mode === 'push') {
      state = 'push';
    } else if (this.pushPull.mode === 'pull') {
      state = 'pull';
    } else if (this.duckBlend > 0.35 && this.crawl.crawlBlend < 0.30 && (horizSpeed > 0.16 || moveMag > 0.08)) {
      state = 'duck_under';
    } else if (this.crouchPhase > 0.18 && this.crawl.crawlBlend < 0.30) {
      state = 'crouch';
    } else if (stumbleActive) {
      state = 'stumble';
    } else if (this.beamBlend > 0.40) {
      state = 'beam_balance';
    } else if (this.wallLeanBlend > 0.45 && horizSpeed < 0.25 && moveMag <= 0.08) {
      state = 'wall_lean';
    } else if (pivotActive) {
      state = 'pivot_turn';
    } else if (slopeSlideActive) {
      state = 'slope_slide';
    } else if (
      this.obstacles.action === 'step-over' ||
      this.stepOverHold.active ||
      (this.adaptiveProbe.found &&
        this.adaptiveProbe.decision.action === 'step_over' &&
        (this.left.isSwing || this.right.isSwing))
    ) {
      state = 'step_over';
    } else if (
      moveMag <= 0.08 &&
      horizSpeed > 1.35 &&
      !isCarrying &&
      !terrain.isStairAscent &&
      !terrain.isStairDescent &&
      !terrain.isSlope &&
      this.crouchPhase <= 0.05 &&
      this.duckBlend <= 0.05
    ) {
      state = 'hard_stop';
    } else if (
      moveMag <= 0.08 &&
      horizSpeed > 0.35 &&
      !isCarrying &&
      !terrain.isStairAscent &&
      !terrain.isStairDescent &&
      !terrain.isSlope &&
      this.crouchPhase <= 0.05 &&
      this.duckBlend <= 0.05
    ) {
      state = 'stop';
    } else if (turnInPlace && !isStumbling) {
      state = 'turn_in_place';
    } else if (horizSpeed > 0.32 || moveMag > 0.12) {
      if (terrain.isStairAscent) state = 'ascend';
      else if (terrain.isStairDescent) state = 'descend';
      else if (terrain.isSlope) state = 'slope';
      else if (this.runBlend > 0.45) state = 'run';
      else if (this.startMoveTimer > 0 && !isCarrying) state = 'start_move';
      else state = 'walk';
    }

    const invDtArm = 1 / Math.max(1e-4, dt);
    const updateArmVel = (target: THREE.Vector3, prev: THREE.Vector3, out: THREE.Vector3 | undefined) => {
      if (!out) return;
      if (!this.armVelInitialized) {
        out.copy(pelvisVel);
      } else {
        out.copy(target).sub(prev).multiplyScalar(invDtArm);
        if (out.lengthSq() > 324) out.setLength(18);
      }
      prev.copy(target);
    };
    updateArmVel(this.output.lElbowTarget, this.prevLElbowTarget, this.output.lElbowVel);
    updateArmVel(this.output.lHandTarget, this.prevLHandTarget, this.output.lHandVel);
    updateArmVel(this.output.rElbowTarget, this.prevRElbowTarget, this.output.rElbowVel);
    updateArmVel(this.output.rHandTarget, this.prevRHandTarget, this.output.rHandVel);
    this.armVelInitialized = true;

    this.output.locomotionState = state;
    return this.output;
  }

  private applyPivotFootPose(
    foot: FootGaitState,
    hipPos: THREE.Vector3,
    pelvisPos: THREE.Vector3,
    fwd: THREE.Vector3,
    right: THREE.Vector3,
    world: CollisionWorld,
    dt: number,
    previousFoot: THREE.Vector3,
    previousKnee: THREE.Vector3,
  ): void {
    const pivState = this.momentumPivot.state;
    const piv = this.momentumPivot.frame;
    const t = piv.t;
    const legScale = (this.anthropometry.thighLen + this.anthropometry.shinLen) / 0.86;
    const isPlantFoot = foot.side === pivState.plantSide;
    const entry = pivState.entryDir;
    const exit = pivState.exitDir;

    let stepLift = 0;
    if (isPlantFoot) {
      // Put the braking foot on a world-space plant, not a target that keeps
      // moving with the rotating hips. Only release it for the follow-up step.
      if (!pivState.plantReady) {
        pivState.plantStart.copy(previousFoot);
        pivState.plantSpot.copy(hipPos).addScaledVector(entry, 0.22 * legScale)
          .addScaledVector(right, foot.side * 0.065 * legScale);
        pivState.plantReady = true;
      }
      const plantT = THREE.MathUtils.smoothstep(t, 0, 0.23);
      _sampleXZ.lerpVectors(pivState.plantStart, pivState.plantSpot, plantT);
      stepLift = Math.sin(plantT * Math.PI) * 0.065 * legScale;
      if (t > 0.68) {
        const releaseT = THREE.MathUtils.smoothstep(t, 0.68, 1);
        _relToPelvis.copy(hipPos).addScaledVector(exit, -0.19 * legScale)
          .addScaledVector(right, foot.side * 0.04 * legScale);
        _sampleXZ.lerpVectors(pivState.plantSpot, _relToPelvis, releaseT);
        stepLift = Math.sin(releaseT * Math.PI) * 0.10 * legScale;
      }
      foot.pitch = 0.24 * piv.skidAmount - 0.28 * THREE.MathUtils.smoothstep(t, 0.58, 0.95);
      foot.roll = -foot.side * 0.14 * piv.skidAmount;
      foot.isSwing = t < 0.23 || t > 0.68;
      foot.locked = !foot.isSwing;
    } else {
      // Inside drive foot tucks softly under pelvis on skid, then steps cleanly out along exitDir
      const tuckOffset = (1 - THREE.MathUtils.smoothstep(t, 0.22, 0.55)) * 0.06 * legScale;
      const driveStep = THREE.MathUtils.smoothstep(t, 0.26, 0.88) * 0.34 * legScale;
      _sampleXZ
        .copy(hipPos)
        .addScaledVector(entry, -tuckOffset)
        .addScaledVector(exit, driveStep)
        .addScaledVector(right, foot.side * 0.04);
      if (t >= 0.24 && t <= 0.88) {
        const u = (t - 0.24) / 0.64;
        stepLift = Math.sin(u * Math.PI) * 0.16 * legScale;
      }
      foot.pitch = -0.18 * Math.sin(THREE.MathUtils.clamp((t - 0.24) / 0.64, 0, 1) * Math.PI);
      foot.roll = foot.side * 0.08 * piv.skidAmount;
      foot.isSwing = t >= 0.24 && t <= 0.86;
      foot.locked = !foot.isSwing;
    }

    _rayOrigin.set(_sampleXZ.x, Math.max(hipPos.y + 0.65, pelvisPos.y + 0.60), _sampleXZ.z);
    const hit = world.raycast(_rayOrigin, _rayDown, 3.0, _footHit);
    const groundY = hit ? hit.point.y : this.smoothFloorY;
    foot.supportGroundY = hit ? hit.point.y : -10;
    foot.isSupported = true;
    if (hit) foot.plantedNormal.copy(_footHit.normal);

    foot.targetPos.set(_sampleXZ.x, groundY + this.anthropometry.footSoleOffset + stepLift, _sampleXZ.z);
    foot.plantedPos.set(_sampleXZ.x, groundY + this.anthropometry.footSoleOffset, _sampleXZ.z);
    foot.swingStartPos.copy(foot.plantedPos);
    foot.wasSwing = foot.isSwing;
    if (foot.isSwing || !isPlantFoot) foot.yaw = dampAngle(foot.yaw, Math.atan2(fwd.x, fwd.z), 14, dt);
    foot.pivotPitch = 0;

    _poleHint
      .copy(fwd)
      .addScaledVector(right, foot.side * 0.14)
      .addScaledVector(_upVec, stepLift > 0.04 ? 0.22 : 0.05)
      .normalize();
    solveTwoBoneIK(
      hipPos,
      foot.targetPos,
      _poleHint,
      this.anthropometry.thighLen,
      this.anthropometry.shinLen,
      foot.kneeTarget,
      foot.targetPos,
      0.992,
      KNEE_LIMITS,
      previousKnee
    );

    const invDt = 1 / Math.max(1e-4, dt);
    foot.footVel.copy(foot.targetPos).sub(previousFoot).multiplyScalar(invDt);
    foot.kneeVel.copy(foot.kneeTarget).sub(previousKnee).multiplyScalar(invDt);
    if (foot.footVel.lengthSq() > 576) foot.footVel.setLength(24);
    if (foot.kneeVel.lengthSq() > 576) foot.kneeVel.setLength(24);
    foot.prevTargetPos.copy(foot.targetPos);
    foot.prevKneePos.copy(foot.kneeTarget);
  }

  private applyStumbleFootPose(
    foot: FootGaitState,
    target: StumbleFootTarget,
    hipPos: THREE.Vector3,
    fwd: THREE.Vector3,
    right: THREE.Vector3,
    dt: number,
    previousFinalFoot: THREE.Vector3,
    previousFinalKnee: THREE.Vector3,
  ): void {
    foot.supportGroundY = target.supported ? target.groundY : -10;
    foot.isSupported = target.supported;
    foot.targetPos.copy(target.pos);
    foot.plantedPos.set(target.pos.x, target.groundY + this.anthropometry.footSoleOffset, target.pos.z);
    foot.swingStartPos.copy(foot.plantedPos);
    foot.isSwing = target.isSwing;
    foot.wasSwing = target.isSwing;
    foot.locked = !target.isSwing;
    foot.pitch = dampValue(foot.pitch, target.pitch, 18, dt);
    foot.roll = dampValue(foot.roll, target.roll, 18, dt);
    foot.yaw = dampAngle(foot.yaw, Math.atan2(fwd.x, fwd.z), 14, dt);
    foot.pivotPitch = 0;

    _poleHint
      .copy(fwd)
      .addScaledVector(right, foot.side * 0.16)
      .addScaledVector(_upVec, target.lift > 0.04 ? 0.24 : 0.06)
      .normalize();
    solveTwoBoneIK(
      hipPos,
      foot.targetPos,
      _poleHint,
      this.anthropometry.thighLen,
      this.anthropometry.shinLen,
      foot.kneeTarget,
      foot.targetPos,
      0.992,
      KNEE_LIMITS,
      previousFinalKnee
    );

    // The ordinary gait has already evaluated this frame. Derive spring
    // feedforward from the pose that was actually used on the previous frame.
    const invDt = 1 / Math.max(1e-4, dt);
    foot.footVel.copy(foot.targetPos).sub(previousFinalFoot).multiplyScalar(invDt);
    foot.kneeVel.copy(foot.kneeTarget).sub(previousFinalKnee).multiplyScalar(invDt);
    if (foot.footVel.lengthSq() > 576) foot.footVel.setLength(24);
    if (foot.kneeVel.lengthSq() > 576) foot.kneeVel.setLength(24);
    foot.prevTargetPos.copy(foot.targetPos);
    foot.prevKneePos.copy(foot.kneeTarget);
  }

  private applyWallBraceArmIK(
    shoulder: THREE.Vector3,
    wallPoint: THREE.Vector3,
    wallNormal: THREE.Vector3,
    pushStrength: number,
    side: -1 | 1,
    fwd: THREE.Vector3,
    right: THREE.Vector3,
    blend: number,
    outElbow: THREE.Vector3,
    outHand: THREE.Vector3
  ): void {
    // Project shoulder directly onto the wall plane along -wallNormal so both hands brace cleanly at shoulder width
    const distFromPlane =
      (shoulder.x - wallPoint.x) * wallNormal.x +
      (shoulder.z - wallPoint.z) * wallNormal.z;
    const planeDist = Math.max(0.06, distFromPlane);
    _wallHandGoal
      .copy(shoulder)
      .addScaledVector(wallNormal, -(planeDist - 0.045));
    _wallHandGoal.y = THREE.MathUtils.lerp(shoulder.y - 0.12, shoulder.y - 0.02, pushStrength);

    // Subtle natural inward/lateral brace offset
    _wallHandGoal.addScaledVector(right, side * 0.03);

    // Elbow bends outward, backward, and slightly downward
    _armPole
      .copy(wallNormal)
      .multiplyScalar(0.55)
      .addScaledVector(right, side * 0.75)
      .addScaledVector(_upVec, -0.45)
      .normalize();

    solveTwoBoneIK(
      shoulder,
      _wallHandGoal,
      _armPole,
      this.anthropometry.upperArmLen,
      this.anthropometry.forearmLen,
      _wallElbowGoal,
      _clampedHand,
      0.95, ELBOW_LIMITS
    );

    outElbow.lerp(_wallElbowGoal, blend);
    outHand.lerp(_clampedHand, blend);
  }

  private updateMantleFrame(
    dt: number,
    pelvisPos: THREE.Vector3,
    lHip: THREE.Vector3,
    rHip: THREE.Vector3,
    lShoulder: THREE.Vector3,
    rShoulder: THREE.Vector3,
    fwd: THREE.Vector3,
    right: THREE.Vector3,
    terrain: TerrainProbeResult
  ): GaitFrameOutput {
    const m = this.mantle;
    m.progress = Math.min(1, m.progress + dt / m.duration);
    const t = m.progress;

    _mantleFwd.set(-m.wallNormal.x, 0, -m.wallNormal.z).normalize();
    _mantleRight.set(_mantleFwd.z, 0, -_mantleFwd.x).normalize();

    // 1. Pelvis trajectory:
    //    t 0.00..0.16: close right up to -0.24m before lip while crouching slightly (-0.03m)
    //    t 0.16..0.52: arms press torso up to topY + 0.56 while edging hips over lip (-0.24m -> +0.08m)
    //    t 0.52..0.92: drive hips forward (+0.08m -> +0.44m) and stand athletically onto topY + 0.87
    const closePosX = m.ledgeLip.x - _mantleFwd.x * 0.24;
    const closePosZ = m.ledgeLip.z - _mantleFwd.z * 0.24;
    const lipPosX = m.ledgeLip.x + _mantleFwd.x * 0.08;
    const lipPosZ = m.ledgeLip.z + _mantleFwd.z * 0.08;

    let targetX: number;
    let targetZ: number;
    if (t < 0.20) {
      const u = THREE.MathUtils.smoothstep(t / 0.20, 0, 1);
      targetX = THREE.MathUtils.lerp(m.startPelvis.x, closePosX, u);
      targetZ = THREE.MathUtils.lerp(m.startPelvis.z, closePosZ, u);
    } else if (t < 0.54) {
      const u = THREE.MathUtils.smoothstep((t - 0.20) / 0.34, 0, 1);
      targetX = THREE.MathUtils.lerp(closePosX, lipPosX, u);
      targetZ = THREE.MathUtils.lerp(closePosZ, lipPosZ, u);
    } else {
      const u = THREE.MathUtils.smoothstep((t - 0.54) / 0.36, 0, 1);
      targetX = THREE.MathUtils.lerp(lipPosX, m.topStandPos.x, u);
      targetZ = THREE.MathUtils.lerp(lipPosZ, m.topStandPos.z, u);
    }

    // Establish the palms before lifting; keep shoulders within arm reach until release.
    const p=this.anthropometry;
    const armReach=p.upperArmLen+p.forearmLen;
    const supportHeight=m.topY+Math.max(0.06,armReach*0.78-p.spineLen*Math.cos(0.95));
    const pullY=t<0.22
      ? THREE.MathUtils.lerp(m.startPelvis.y,m.startPelvis.y-0.035,THREE.MathUtils.smoothstep(t,0,0.22))
      : t<0.65
        ? THREE.MathUtils.lerp(m.startPelvis.y-0.035,supportHeight,THREE.MathUtils.smoothstep(t,0.22,0.60))
        : THREE.MathUtils.lerp(supportHeight,m.topStandPos.y,THREE.MathUtils.smoothstep(t,0.65,0.96));

    m.targetPelvisPos.set(targetX, pullY, targetZ);

    this.smoothFloorY = m.targetPelvisPos.y - this.anthropometry.standingPelvisHeight;
    this.pelvisTwist = dampValue(this.pelvisTwist, 0, 14, dt);
    this.shoulderTwist = dampValue(this.shoulderTwist, 0, 14, dt);
    this.pelvicList = dampValue(this.pelvicList, 0, 14, dt);
    this.weightShift = dampValue(this.weightShift, 0, 14, dt);

    // 2. Torso leans athletically over the hands during pull-up, then straightens upright on top
    const leanAngle=THREE.MathUtils.lerp(0.95,0.04,THREE.MathUtils.smoothstep(t,0.65,0.96));
    this.output.chestOffset.set(0,p.spineLen*Math.cos(leanAngle),0)
      .addScaledVector(_mantleFwd,p.spineLen*Math.sin(leanAngle));
    this.output.headOffset
      .set(0, this.anthropometry.neckLen, 0)
      .addScaledVector(_mantleFwd, 0.03);

    const h=p.footSoleOffset/0.08;
    const legReach=p.thighLen+p.shinLen;

    // 3. Hands IK: reach cleanly onto ledge lip -> press body upward with elbows pointing smoothly back-out (zero flip!) -> release softly
    const handReachT = THREE.MathUtils.smoothstep(t,0,0.22);
    const handReleaseT = THREE.MathUtils.smoothstep(t,0.65,0.88);

    const placeClimbHand = (
      shoulder: THREE.Vector3,
      handSpot: THREE.Vector3,
      side: -1 | 1,
      outElbow: THREE.Vector3,
      outHand: THREE.Vector3
    ) => {
      const releaseHandX = shoulder.x + right.x * side * 0.07 + fwd.x * 0.08;
      const releaseHandY = shoulder.y - 0.44;
      const releaseHandZ = shoulder.z + right.z * side * 0.07 + fwd.z * 0.08;

      if (t < 0.22) {
        const startX = m.hasCustomHandStart ? (side < 0 ? m.lHandStart.x : m.rHandStart.x) : shoulder.x + right.x * side * 0.08;
        const startY = m.hasCustomHandStart ? (side < 0 ? m.lHandStart.y : m.rHandStart.y) : shoulder.y - 0.34;
        const startZ = m.hasCustomHandStart ? (side < 0 ? m.lHandStart.z : m.rHandStart.z) : shoulder.z + right.z * side * 0.08;
        _wallHandGoal.set(
          THREE.MathUtils.lerp(startX, handSpot.x, handReachT),
          THREE.MathUtils.lerp(startY, handSpot.y + 0.05 * Math.sin(handReachT * Math.PI), handReachT),
          THREE.MathUtils.lerp(startZ, handSpot.z, handReachT)
        );
      } else if (t <= 0.65) {
        _wallHandGoal.copy(handSpot);
      } else {
        _wallHandGoal.set(
          THREE.MathUtils.lerp(handSpot.x, releaseHandX, handReleaseT),
          THREE.MathUtils.lerp(handSpot.y, releaseHandY, handReleaseT),
          THREE.MathUtils.lerp(handSpot.z, releaseHandZ, handReleaseT)
        );
      }

      // Consistent natural human pole: elbows always stay backward and outward (never flipping above shoulders!)
      _armPole
        .copy(_mantleRight)
        .multiplyScalar(side * 0.62)
        .addScaledVector(_mantleFwd, -0.75)
        .addScaledVector(_upVec, -0.22)
        .normalize();

      solveTwoBoneIK(
        shoulder,
        _wallHandGoal,
        _armPole,
        this.anthropometry.upperArmLen,
        this.anthropometry.forearmLen,
        outElbow,
        outHand,
        0.96, ELBOW_LIMITS
      );
    };

    placeClimbHand(lShoulder, m.lHandSpot, -1, this.output.lElbowTarget, this.output.lHandTarget);
    placeClimbHand(rShoulder, m.rHandSpot, 1, this.output.rElbowTarget, this.output.rHandTarget);

    this.output.lHandPalmNormal.set(0, 1, 0);
    this.output.rHandPalmNormal.set(0, 1, 0);
    this.output.lHandContactActive = t >= 0.22 && t <= 0.65 && this.output.lHandTarget.distanceToSquared(m.lHandSpot)<0.0025;
    this.output.rHandContactActive = t >= 0.22 && t <= 0.65 && this.output.rHandTarget.distanceToSquared(m.rHandSpot)<0.0025;
    if(this.output.lHandContactActive) this.output.lHandTarget.copy(m.lHandSpot);
    if(this.output.rHandContactActive) this.output.rHandTarget.copy(m.rHandSpot);

    // Separate lead/trailing leg paths. Never ask the foot to move into the
    // torso when the physical pelvis is still catching up with its target.
    const updateMantleFoot = (foot: FootGaitState, hip: THREE.Vector3, isLead: boolean) => {
      const startT=isLead?0.25:0.43;
      const endT=isLead?0.64:0.85;
      const u=THREE.MathUtils.clamp((t-startT)/(endT-startT),0,1);
      const topFootY=m.topY+p.footSoleOffset;
      const lateral=foot.side*p.hipHalfWidth;
      const landDist=(isLead?0.38:0.46)*h;
      const topTargetX=m.ledgeLip.x+_mantleFwd.x*landDist+_mantleRight.x*lateral;
      const topTargetZ=m.ledgeLip.z+_mantleFwd.z*landDist+_mantleRight.z*lateral;
      const clearX=m.ledgeLip.x-_mantleFwd.x*0.14*h+_mantleRight.x*lateral;
      const clearZ=m.ledgeLip.z-_mantleFwd.z*0.14*h+_mantleRight.z*lateral;
      const apexY=topFootY+0.065*h;
      if(t<startT) foot.targetPos.copy(foot.swingStartPos);
      else if(u<0.48){
        const q=THREE.MathUtils.smoothstep(u,0,0.48);
        foot.targetPos.set(
          THREE.MathUtils.lerp(foot.swingStartPos.x,clearX,q),
          THREE.MathUtils.lerp(foot.swingStartPos.y,apexY,q),
          THREE.MathUtils.lerp(foot.swingStartPos.z,clearZ,q));
      } else {
        // Sweep above the lip before lowering onto the platform. Starting the
        // inward sweep while the current hip is still low drives the shin
        // diagonally through the lip as the pelvis moves over it.
        const liftReady=THREE.MathUtils.smoothstep(hip.y,apexY+0.08*legReach,apexY+0.24*legReach);
        const across=THREE.MathUtils.smoothstep(u,0.48,0.88)*liftReady;
        const plant=THREE.MathUtils.smoothstep(u,0.82,1)*liftReady;
        foot.targetPos.set(THREE.MathUtils.lerp(clearX,topTargetX,across),
          THREE.MathUtils.lerp(apexY,topFootY,plant),THREE.MathUtils.lerp(clearZ,topTargetZ,across));
      }
      // Keep each foot in its own sagittal plane, below its actual hip.
      const sideOffset=_relToPelvis.copy(foot.targetPos).sub(hip).dot(_mantleRight);
      foot.targetPos.addScaledVector(_mantleRight,-sideOffset);
      foot.pitch=dampValue(foot.pitch,0,18,dt);
      foot.roll=dampValue(foot.roll,0,18,dt);
      foot.pivotPitch=0;
      foot.yaw=m.targetYaw;
      foot.yawInitialized=true;
      // No upward pole component: it makes deeply tucked knees flip into the torso.
      const bendClear = THREE.MathUtils.smoothstep(hip.y - m.topY, 0.18*h, 0.45*h);
      _poleHint.copy(_mantleFwd).multiplyScalar(0.42 + 0.58*bendClear)
        .addScaledVector(_mantleRight, foot.side * (0.85 - 0.55*bendClear));
      const motor = foot.side < 0 ? this.leftLegMotor : this.rightLegMotor;
      this.legPoseSolver.solveMotorTarget(hip, foot.targetPos, _poleHint, motor, p, LEDGE_LEG_PROFILE, dt);
      // The planned landing is not a plant until the solved foot can reach
      // the top, rather than still being limited by the current hip height.
      const signedDepth=(foot.targetPos.x-m.ledgeLip.x)*_mantleFwd.x+(foot.targetPos.z-m.ledgeLip.z)*_mantleFwd.z;
      const planted=t>=endT && signedDepth>0.10*h && Math.abs(foot.targetPos.y-topFootY)<0.045*h;
      foot.isSwing=t>=startT && !planted;
      foot.locked=!foot.isSwing;
      foot.wasSwing=foot.isSwing;
      if(planted) {
        foot.plantedPos.copy(foot.targetPos);
        foot.plantedNormal.set(0,1,0);
      }
    };

    updateMantleFoot(this.left, lHip, m.leadSide === -1);
    updateMantleFoot(this.right, rHip, m.leadSide === 1);

    if (t >= 1.0) {
      m.active = false;
      m.cooldown = 0.40;
      this.cycle = m.leadSide === -1 ? 0.52 : 0.02;
      this.left.locked = true;
      this.right.locked = true;
      this.left.plantedNormal.set(0, 1, 0);
      this.right.plantedNormal.set(0, 1, 0);
      this.left.yawInitialized = false;
      this.right.yawInitialized = false;
    }

    this.output.locomotionState = 'climb';
    this.output.terrain = terrain;
    this.output.targetPelvisY = m.targetPelvisPos.y;
    this.output.targetPelvisVelY = THREE.MathUtils.clamp((m.targetPelvisPos.y - this.prevTargetPelvisY) / Math.max(1e-4, dt), -4.0, 4.0);
    this.prevTargetPelvisY = m.targetPelvisPos.y;
    this.output.pelvisTwist = this.pelvisTwist;
    this.output.shoulderTwist = this.shoulderTwist;
    this.output.pelvicList = this.pelvicList;
    this.output.weightShift = this.weightShift;
    this.output.mantleActive = true;
    this.ledgeLegContactIntent.supportFloor = Math.min(terrain.centerY, terrain.aheadY) - 0.20 * h;
    this.output.legContactIntent = t >= 0.35 ? this.ledgeLegContactIntent : undefined;
    this.output.mantleTargetPelvis.copy(m.targetPelvisPos);
    this.output.mantleYaw = m.targetYaw;
    return this.output;
  }

  private updateWallClimbFrame(
    dt: number,
    world: CollisionWorld,
    pelvisPos: THREE.Vector3,
    lHip: THREE.Vector3,
    rHip: THREE.Vector3,
    lShoulder: THREE.Vector3,
    rShoulder: THREE.Vector3,
    fwd: THREE.Vector3,
    right: THREE.Vector3,
    moveDir: THREE.Vector3,
    moveMag: number,
    terrain: TerrainProbeResult,
    climbVertInput?: number,
    climbLatInput?: number
  ): GaitFrameOutput | null {
    const wc = this.wallClimb;
    const p = this.anthropometry;
    const h = p.footSoleOffset / 0.08;

    _climbFwd.set(-wc.wallNormal.x, 0, -wc.wallNormal.z).normalize();
    _climbRight.set(_climbFwd.z, 0, -_climbFwd.x).normalize();

    let vertIn = climbVertInput !== undefined
      ? THREE.MathUtils.clamp(climbVertInput, -1, 1)
      : THREE.MathUtils.clamp(moveDir.dot(_climbFwd) * moveMag, -1, 1);

    let latIn = climbLatInput !== undefined
      ? THREE.MathUtils.clamp(climbLatInput, -1, 1)
      : THREE.MathUtils.clamp(moveDir.dot(_climbRight) * moveMag, -1, 1);

    // Probe ground directly beneath climber
    _rayOrigin.set(pelvisPos.x, pelvisPos.y + 0.20, pelvisPos.z);
    const floorHit = world.raycast(_rayOrigin, _rayDown, 4.5, _climbHit);
    const groundUnderY = floorHit ? floorHit.point.y : wc.floorY;

    // Dismount cleanly when climbing down to the floor
    if (vertIn < -0.15 && wc.targetPelvisPos.y <= groundUnderY + p.standingPelvisHeight + 0.06 * h) {
      this.cancelWallClimb(0.45);
      this.left.plantedPos.set(wc.lFootPos.x, groundUnderY + p.footSoleOffset, wc.lFootPos.z);
      this.right.plantedPos.set(wc.rFootPos.x, groundUnderY + p.footSoleOffset, wc.rFootPos.z);
      this.left.targetPos.copy(this.left.plantedPos);
      this.right.targetPos.copy(this.right.plantedPos);
      this.left.supportGroundY = groundUnderY;
      this.right.supportGroundY = groundUnderY;
      this.left.locked = true;
      this.right.locked = true;
      this.smoothFloorY = groundUnderY;
      return null;
    }

    // Track wall face & lateral edge boundaries
    const climbSpeedY = vertIn > 0.05 ? vertIn * 0.96 * h : vertIn < -0.05 ? vertIn * 0.90 * h : 0;
    let shimmySpeed = Math.abs(latIn) > 0.15 && Math.abs(vertIn) < 0.92 ? latIn * 0.78 * h : 0;
    if (Math.abs(shimmySpeed) > 0.02) {
      const latSign = Math.sign(shimmySpeed);
      _climbRayOrigin.set(
        wc.targetPelvisPos.x + _climbRight.x * latSign * 0.40 * h + wc.wallNormal.x * 0.25,
        Math.min(wc.topY - 0.12, wc.targetPelvisPos.y + 0.25 * h),
        wc.targetPelvisPos.z + _climbRight.z * latSign * 0.40 * h + wc.wallNormal.z * 0.25
      );
      const latWall = world.raycast(_climbRayOrigin, _climbFwd, 0.95, _climbHit);
      if (!latWall || Math.abs(latWall.normal.y) >= 0.38 || latWall.dist > 0.84) {
        shimmySpeed = 0;
      }
    }

    // Refresh wall anchor point & normal at current height
    _climbRayOrigin.set(
      wc.targetPelvisPos.x + wc.wallNormal.x * 0.25,
      Math.min(wc.topY - 0.14, wc.targetPelvisPos.y + 0.25 * h),
      wc.targetPelvisPos.z + wc.wallNormal.z * 0.25
    );
    const faceHit = world.raycast(_climbRayOrigin, _climbFwd, 0.95, _climbHit);
    if (faceHit && Math.abs(faceHit.normal.y) < 0.38) {
      wc.wallPoint.x = faceHit.point.x;
      wc.wallPoint.z = faceHit.point.z;
      wc.wallNormal.set(faceHit.normal.x, 0, faceHit.normal.z).normalize();
      wc.ledgeLip.x = faceHit.point.x;
      wc.ledgeLip.z = faceHit.point.z;
      _climbFwd.set(-wc.wallNormal.x, 0, -wc.wallNormal.z).normalize();
      _climbRight.set(_climbFwd.z, 0, -_climbFwd.x).normalize();
      wc.targetYaw = Math.atan2(_climbFwd.x, _climbFwd.z);
    }

    const wallStandOff = 0.41 * h;
    wc.targetPelvisPos.x = dampValue(wc.targetPelvisPos.x, wc.wallPoint.x + wc.wallNormal.x * wallStandOff, 18, dt) + _climbRight.x * shimmySpeed * dt;
    wc.targetPelvisPos.z = dampValue(wc.targetPelvisPos.z, wc.wallPoint.z + wc.wallNormal.z * wallStandOff, 18, dt) + _climbRight.z * shimmySpeed * dt;
    wc.targetPelvisPos.y = Math.max(
      groundUnderY + p.standingPelvisHeight * 0.72,
      wc.targetPelvisPos.y + climbSpeedY * dt
    );
    wc.targetPelvisVel.set(_climbRight.x * shimmySpeed, climbSpeedY, _climbRight.z * shimmySpeed);

    // Transition seamlessly into top-ledge mantle once pelvis reaches lip pull-up height
    if (wc.targetPelvisPos.y >= wc.topY - 0.34 * h && vertIn >= -0.05) {
      _climbLedgeProbe.found = true;
      _climbLedgeProbe.ledgeLip.set(wc.ledgeLip.x, wc.topY, wc.ledgeLip.z);
      _climbLedgeProbe.wallNormal.copy(wc.wallNormal);
      _climbLedgeProbe.topY = wc.topY;
      _climbLedgeProbe.heightDelta = 0.34 * h;
      _climbLedgeProbe.dist = wallStandOff;

      this.startMantle(
        world,
        pelvisPos,
        wc.lFootPos,
        wc.rFootPos,
        _climbLedgeProbe,
        wc.lHandPos,
        wc.rHandPos
      );
      if (this.mantle.active) {
        wc.active = false;
        wc.cooldown = 0.45;
        return this.updateMantleFrame(dt, pelvisPos, lHip, rHip, lShoulder, rShoulder, fwd, right, terrain);
      }
      wc.targetPelvisPos.y = Math.min(wc.targetPelvisPos.y, wc.topY - 0.36 * h);
    }

    // 4-beat contralateral limb climbing gait: LHand (0) -> RFoot (1) -> RHand (2) -> LFoot (3)
    const handLat = p.shoulderHalfWidth + 0.04 * h;
    const footLat = p.hipHalfWidth + 0.03 * h;
    const nomHandY = Math.min(wc.topY + 0.03 * h, wc.targetPelvisPos.y + p.spineLen + 0.30 * h);
    const nomFootY = Math.max(groundUnderY + p.footSoleOffset, wc.targetPelvisPos.y - 0.55 * h);

    const plantedArr = [wc.lHandPlanted, wc.rFootPlanted, wc.rHandPlanted, wc.lFootPlanted];
    const posArr = [wc.lHandPos, wc.rFootPos, wc.rHandPos, wc.lFootPos];
    const fromArr = [wc.lHandFrom, wc.rFootFrom, wc.rHandFrom, wc.lFootFrom];
    const nextArr = [wc.lHandNext, wc.rFootNext, wc.rHandNext, wc.lFootNext];
    const isHandArr = [true, false, true, false];
    const sideArr: Array<-1 | 1> = [-1, 1, 1, -1];

    const isMoving = Math.abs(climbSpeedY) > 0.08 || Math.abs(shimmySpeed) > 0.08;
    if (wc.activeLimb === -1) {
      let maxLag = -Infinity;
      let chosen: 0 | 1 | 2 | 3 = ((wc.lastLimb + 1) % 4) as 0 | 1 | 2 | 3;
      const moveSign = climbSpeedY >= -0.05 ? 1 : -1;

      const verticalMoving = Math.abs(climbSpeedY) > 0.05;
      for (let k = 1; k <= 4; k++) {
        const idx = ((wc.lastLimb + k) % 4) as 0 | 1 | 2 | 3;
        const idealY = isHandArr[idx] ? nomHandY : nomFootY;
        const lagY = verticalMoving ? (idealY - plantedArr[idx].y) * moveSign : 0;
        const idealX = wc.wallPoint.x + _climbRight.x * sideArr[idx] * (isHandArr[idx] ? handLat : footLat);
        const idealZ = wc.wallPoint.z + _climbRight.z * sideArr[idx] * (isHandArr[idx] ? handLat : footLat);
        const latLag = Math.hypot(idealX - plantedArr[idx].x, idealZ - plantedArr[idx].z);
        const score = lagY + latLag * 0.72 + (k === 1 ? 0.08 * h : 0);
        if (score > maxLag) {
          maxLag = score;
          chosen = idx;
        }
      }

      if (isMoving || maxLag > 0.17 * h) {
        wc.activeLimb = chosen;
        wc.lastLimb = chosen;
        wc.swingT = 0;
        fromArr[chosen].copy(plantedArr[chosen]);

        const reachDir = climbSpeedY > 0.05 ? 1 : climbSpeedY < -0.05 ? -1 : 0;
        const shimmySign = Math.abs(shimmySpeed) > 0.05 ? Math.sign(shimmySpeed) : 0;
        const leadBonus = shimmySign !== 0 && shimmySign === sideArr[chosen] ? 0.05 * h : 0;
        const latOff = sideArr[chosen] * (isHandArr[chosen] ? handLat : footLat) + shimmySign * (0.16 * h + leadBonus);

        // Keep natural contralateral height asymmetry whether ascending, descending, or shimmying
        let targetY: number;
        if (isHandArr[chosen]) {
          const handOffset =
            reachDir > 0
              ? 0.42 * h
              : reachDir < 0
                ? 0.14 * h
                : chosen === 0
                  ? 0.36 * h
                  : 0.22 * h;
          targetY = Math.min(wc.topY + 0.03 * h, wc.targetPelvisPos.y + p.spineLen + handOffset);
        } else {
          const footOffset =
            reachDir > 0
              ? -0.40 * h
              : reachDir < 0
                ? -0.70 * h
                : chosen === 1
                  ? -0.44 * h
                  : -0.60 * h;
          targetY = Math.min(
            wc.targetPelvisPos.y - 0.30 * h,
            Math.max(groundUnderY + p.footSoleOffset, wc.targetPelvisPos.y + footOffset)
          );
        }
        const surfOff = isHandArr[chosen] ? 0.055 * h : 0.065 * h;
        this.findWallClimbHold(world, wc.wallPoint, wc.wallNormal, _climbRight, latOff, targetY, wc.topY, surfOff, nextArr[chosen]);
      }
    }

    if (wc.activeLimb !== -1) {
      const idx = wc.activeLimb;
      const moveMagSpeed = Math.hypot(climbSpeedY, shimmySpeed);
      const speedFactor = THREE.MathUtils.clamp(moveMagSpeed / (0.94 * h), 0.85, 1.45);
      wc.swingT = Math.min(1, wc.swingT + (dt / 0.175) * speedFactor);
      const u = THREE.MathUtils.smoothstep(wc.swingT, 0, 1);
      const arc = 0.095 * h * Math.sin(u * Math.PI);

      posArr[idx].copy(fromArr[idx]).lerp(nextArr[idx], u).addScaledVector(wc.wallNormal, arc);
      if (wc.swingT >= 1.0) {
        plantedArr[idx].copy(nextArr[idx]);
        posArr[idx].copy(nextArr[idx]);
        if (!isHandArr[idx]) {
          this.output.stepEvents.push({
            side: sideArr[idx],
            strength: 0.42,
            surfaceType: 'stone',
          });
        }
        wc.activeLimb = -1;
      }
    }

    // Keep planted limbs cleanly on holds when paused
    for (let i = 0; i < 4; i++) {
      if (wc.activeLimb !== i) {
        posArr[i].copy(plantedArr[i]);
      }
    }

    // Human torso counter-twist, hip turn-in, and weight shift over supporting limbs
    const handDiff = THREE.MathUtils.clamp((wc.lHandPos.y - wc.rHandPos.y) / (0.30 * h), -1, 1);
    let targetShoulderTwist = handDiff * 0.12;
    let targetPelvisTwist = handDiff * 0.07;
    let targetShift = -handDiff * 0.03 * h;
    let targetList = 0;

    if (wc.activeLimb === 0) {
      // Reaching LHand: left shoulder turns into wall, body shifts toward supporting right side
      targetShoulderTwist = 0.17;
      targetPelvisTwist = 0.08;
      targetShift = -0.045 * h;
    } else if (wc.activeLimb === 2) {
      // Reaching RHand: right shoulder turns into wall, body shifts toward supporting left side
      targetShoulderTwist = -0.17;
      targetPelvisTwist = -0.08;
      targetShift = 0.045 * h;
    } else if (wc.activeLimb === 1) {
      // Stepping RFoot up: right hip lifts, weight shifts left over planted LFoot
      targetPelvisTwist = -0.10;
      targetList = -0.036;
      targetShift = -0.05 * h;
    } else if (wc.activeLimb === 3) {
      // Stepping LFoot up: left hip lifts, weight shifts right over planted RFoot
      targetPelvisTwist = 0.10;
      targetList = 0.036;
      targetShift = 0.05 * h;
    }

    this.pelvisTwist = dampValue(this.pelvisTwist, targetPelvisTwist, 9, dt);
    this.shoulderTwist = dampValue(this.shoulderTwist, targetShoulderTwist, 10, dt);
    this.pelvicList = dampValue(this.pelvicList, targetList, 10, dt);
    this.weightShift = dampValue(this.weightShift, targetShift, 9, dt);

    this.output.chestOffset
      .set(0, p.spineLen * 0.96, 0)
      .addScaledVector(_climbFwd, 0.14 * h)
      .addScaledVector(_climbRight, this.weightShift);
    this.output.headOffset
      .set(0, p.neckLen * 0.98, 0)
      .addScaledVector(_climbFwd, 0.04 * h);

    // Solve Arms IK with natural downward elbows (no flared chicken-wings)
    const solveClimbArm = (
      shoulder: THREE.Vector3,
      handGoal: THREE.Vector3,
      side: -1 | 1,
      isSwinging: boolean,
      outElbow: THREE.Vector3,
      outHand: THREE.Vector3,
      outNormal: THREE.Vector3
    ): boolean => {
      _armPole
        .copy(wc.wallNormal)
        .multiplyScalar(0.46)
        .addScaledVector(_climbRight, side * 0.34)
        .addScaledVector(_upVec, -0.82)
        .normalize();
      solveTwoBoneIK(
        shoulder,
        handGoal,
        _armPole,
        p.upperArmLen,
        p.forearmLen,
        outElbow,
        outHand,
        0.995,
        ELBOW_LIMITS
      );
      if (handGoal.y >= wc.topY - 0.02) {
        outNormal.set(0, 1, 0);
      } else {
        outNormal.copy(wc.wallNormal);
      }
      return !isSwinging && outHand.distanceToSquared(handGoal) < 0.0036;
    };

    this.output.lHandContactActive = solveClimbArm(
      lShoulder,
      wc.lHandPos,
      -1,
      wc.activeLimb === 0,
      this.output.lElbowTarget,
      this.output.lHandTarget,
      this.output.lHandPalmNormal
    );
    this.output.rHandContactActive = solveClimbArm(
      rShoulder,
      wc.rHandPos,
      1,
      wc.activeLimb === 2,
      this.output.rElbowTarget,
      this.output.rHandTarget,
      this.output.rHandPalmNormal
    );

    // Solve Legs IK with forward human knee bend & mild athletic hip turnout (no spider splay)
    const solveClimbLeg = (foot: FootGaitState, hip: THREE.Vector3, footGoal: THREE.Vector3, isSwinging: boolean) => {
      foot.isSwing = isSwinging;
      foot.locked = !isSwinging;
      foot.wasSwing = isSwinging;
      foot.yaw = wc.targetYaw;
      foot.yawInitialized = true;
      foot.pitch = dampValue(foot.pitch, isSwinging ? 0.36 : 0.62, 14, dt);
      foot.roll = dampValue(foot.roll, foot.side * 0.08, 14, dt);
      foot.pivotPitch = 0;

      _poleHint
        .copy(_climbFwd)
        .multiplyScalar(0.80)
        .addScaledVector(_climbRight, foot.side * 0.48)
        .addScaledVector(_upVec, 0.24)
        .normalize();

      solveTwoBoneIK(
        hip,
        footGoal,
        _poleHint,
        p.thighLen,
        p.shinLen,
        foot.kneeTarget,
        foot.targetPos,
        0.992,
        KNEE_LIMITS
      );
      foot.plantedPos.copy(foot.targetPos);
      foot.plantedNormal.copy(wc.wallNormal);
      foot.supportGroundY = foot.targetPos.y - p.footSoleOffset;

      const invDt = 1 / Math.max(1e-4, dt);
      foot.footVel.copy(foot.targetPos).sub(foot.prevTargetPos).multiplyScalar(invDt);
      foot.kneeVel.copy(foot.kneeTarget).sub(foot.prevKneePos).multiplyScalar(invDt);
      if (foot.footVel.lengthSq() > 100) foot.footVel.setLength(10);
      if (foot.kneeVel.lengthSq() > 100) foot.kneeVel.setLength(10);
      foot.prevTargetPos.copy(foot.targetPos);
      foot.prevKneePos.copy(foot.kneeTarget);
    };

    solveClimbLeg(this.left, lHip, wc.lFootPos, wc.activeLimb === 3);
    solveClimbLeg(this.right, rHip, wc.rFootPos, wc.activeLimb === 1);

    this.smoothFloorY = wc.targetPelvisPos.y - p.standingPelvisHeight;
    this.output.locomotionState = 'climb';
    this.output.terrain = terrain;
    this.output.targetPelvisY = wc.targetPelvisPos.y;
    this.output.targetPelvisVelY = climbSpeedY;
    this.prevTargetPelvisY = wc.targetPelvisPos.y;
    this.output.pelvisTwist = this.pelvisTwist;
    this.output.shoulderTwist = this.shoulderTwist;
    this.output.pelvicList = this.pelvicList;
    this.output.weightShift = this.weightShift;
    this.output.mantleActive = false;
    this.output.legContactIntent = undefined;
    this.output.climbActive = true;
    this.output.climbTargetPelvis.copy(wc.targetPelvisPos);
    this.output.climbTargetVel.copy(wc.targetPelvisVel);
    this.output.climbYaw = wc.targetYaw;
    return this.output;
  }

  public hasRaisedStepSupport(world: CollisionWorld, actualLeft: THREE.Vector3, actualRight: THREE.Vector3): boolean {
    // During the weight transfer the pelvis is still behind the face, but its
    // leading foot already supports the body on the raised surface.
    const step = this.raisedStep;
    if (step.phase < 2) return false;
    const scale = this.anthropometry.footSoleOffset / 0.08;
    const foot = step.lead < 0 ? actualLeft : actualRight;
    if (Math.abs(foot.y - step.top - this.anthropometry.footSoleOffset) > 0.11 * scale) return false;
    _rayOrigin.copy(foot).addScaledVector(_upVec, 0.12 * scale);
    return !!world.raycast(_rayOrigin, _rayDown, 0.38 * scale, _footHit) &&
      _footHit.normal.y >= 0.84 && Math.abs(_footHit.point.y - step.top) <= 0.055 * scale;
  }

  private planRaisedStep(
    world: CollisionWorld, ground: number, direction: THREE.Vector3,
    lHip: THREE.Vector3, rHip: THREE.Vector3, scale: number,
  ): void {
    const probe = this.adaptiveProbe;
    const action = probe.decision.action;
    const running = action === 'running_step_up';
    if (!probe.found || !probe.decision.reachable ||
        (action !== 'high_step' && action !== 'weight_transfer_step_up' && !running) ||
        probe.dist > (running ? 0.87 : 0.57) * scale || probe.decision.obstacleDepth < 0.33 * scale ||
        probe.topY - ground > (running ? minAutomaticMantleHeight(this.anthropometry) : maxUnassistedStepHeight(this.anthropometry))) return;
    const step = this.raisedStep;
    step.dir.copy(direction).setY(0).normalize();
    const p = this.anthropometry;
    const reach = (p.thighLen + p.shinLen) * 0.97;
    const project = (hip: THREE.Vector3, goal: THREE.Vector3) => {
      // Preserve this hip's world-space lane, stepping far enough past the edge for the sole.
      goal.copy(hip).addScaledVector(step.dir, _relToPelvis.copy(probe.lipPoint).sub(hip).dot(step.dir) + 0.13 * scale);
      _rayOrigin.set(goal.x, probe.topY + 0.23 * scale, goal.z);
      if (!world.raycast(_rayOrigin, _rayDown, 0.36 * scale, _footHit) ||
          _footHit.normal.y < 0.84 || Math.abs(_footHit.point.y - probe.topY) > 0.045 * scale) return false;
      goal.y = _footHit.point.y + p.footSoleOffset;
      return (running ? _relToPelvis.copy(hip).addScaledVector(step.dir, 0.27 * scale).distanceToSquared(goal)
        : hip.distanceToSquared(goal)) <= reach * reach;
    };
    const canLeft = project(lHip, step.leftGoal);
    const canRight = project(rHip, step.rightGoal);
    if (!canLeft || !canRight) return;
    step.phase = 1;
    step.elapsed = 0;
    step.running = running;
    step.lead = this.left.isSwing && !this.right.isSwing ? -1
      : this.right.isSwing && !this.left.isSwing ? 1
      : this.left.targetPos.dot(step.dir) >= this.right.targetPos.dot(step.dir) ? -1 : 1;
    step.ground = ground;
    step.top = probe.topY;
    step.lift = probe.topY + p.footSoleOffset + 0.095 * scale;
    step.left.copy(this.left.targetPos);
    step.right.copy(this.right.targetPos);
    // Keep the non-swing support on a real old-floor contact.
    const anchor = step.lead < 0 ? step.right : step.left;
    anchor.copy(step.lead < 0 ? this.right.plantedPos : this.left.plantedPos);
    anchor.y = ground + p.footSoleOffset;
  }

  private applyRaisedStep(
    dt: number, world: CollisionWorld, pelvis: THREE.Vector3, lHip: THREE.Vector3, rHip: THREE.Vector3,
    fwd: THREE.Vector3, right: THREE.Vector3,
    actualLeft?: THREE.Vector3, actualRight?: THREE.Vector3,
  ): void {
    const step = this.raisedStep;
    const p = this.anthropometry;
    const scale = p.footSoleOffset / 0.08;
    const phase = step.phase;
    step.elapsed += dt;
    const contactLine = Math.max(step.leftGoal.dot(step.dir), step.rightGoal.dot(step.dir));
    const distanceToPlant = contactLine + 0.13 * scale - pelvis.dot(step.dir);
    this.output.stepUpSpeedCap = phase === 1 ? 0
      : phase === 2 ? 1.25 * scale * THREE.MathUtils.smoothstep(step.elapsed, 0, 0.14)
        : THREE.MathUtils.clamp(distanceToPlant * 8, 0, 1.25 * scale);
    if (step.running) {
      this.output.stepUpSpeedCap = phase === 1
        ? THREE.MathUtils.clamp((distanceToPlant - 0.33 * scale) * 3.4, 0.62 * scale, 2.5 * scale)
        : phase === 2 ? 1.40 * scale : 1.55 * scale;
    }
    const duration = step.running ? (phase === 3 ? 0.23 : 0.22) : phase === 3 ? 0.31 : 0.37;
    const progress = Math.min(1, step.elapsed / duration);
    const rear = step.lead < 0 ? actualRight : actualLeft;
    const rearAnchor = step.lead < 0 ? step.right : step.left;
    const effort = THREE.MathUtils.smoothstep(step.top - step.ground, 0.14 * scale,
      maxUnassistedStepHeight(p));
    // Push through the trailing toe only while the lead is supported and the
    // trailing foot is still close to its old-floor contact. No extra lift in flight.
    let push = 0;
    if (phase === 2 && !step.running && rear && rear.y <= rearAnchor.y + 0.078 * scale && rear.distanceToSquared(rearAnchor) < (0.14 * scale) ** 2 &&
        this.hasRaisedStepSupport(world, actualLeft ?? step.leftGoal, actualRight ?? step.rightGoal)) {
      _rayOrigin.copy(rear).addScaledVector(_upVec, 0.07 * scale);
      if (world.raycast(_rayOrigin, _rayDown, 0.26 * scale, _footHit) &&
          _footHit.normal.y >= 0.84 && Math.abs(_footHit.point.y - step.ground) <= 0.04 * scale) {
        push = THREE.MathUtils.smoothstep(step.elapsed, 0.012, 0.075) *
          (1 - THREE.MathUtils.smoothstep(step.elapsed, 0.15, 0.27));
      }
    }
    if (step.running && phase === 1 && step.elapsed <= 0.085 && rear && rear.y <= rearAnchor.y + 0.075 * scale &&
        rear.distanceToSquared(rearAnchor) < (0.14 * scale) ** 2) {
      _rayOrigin.copy(rear).addScaledVector(_upVec, 0.07 * scale);
      if (world.raycast(_rayOrigin, _rayDown, 0.26 * scale, _footHit) &&
          _footHit.normal.y >= 0.84 && Math.abs(_footHit.point.y - step.ground) <= 0.04 * scale) {
        push = THREE.MathUtils.smoothstep(step.elapsed, 0, 0.045) *
          (1 - THREE.MathUtils.smoothstep(step.elapsed, 0.06, 0.13));
      }
    }
    this.output.stepUpPushAccel = push * THREE.MathUtils.lerp(1.5, 6.5, effort) * scale;
    const footPose = (foot: FootGaitState, hip: THREE.Vector3, start: THREE.Vector3, goal: THREE.Vector3) => {
      const isLead = foot.side === step.lead;
      const rearRelease = step.running && !isLead && (phase === 2 || (phase === 1 && step.elapsed > 0.085));
      const swings = rearRelease || (phase === 1 && isLead) || (phase === 3 && !isLead);
      const onTop = isLead ? phase >= 2 : phase === 3 && progress >= 1;
      if (rearRelease) {
        // Once the rear toes finish driving the hop, follow the pelvis instead
        // of stretching the leg back to the old approach point.
        const release = phase === 2 ? 1 : THREE.MathUtils.smoothstep(step.elapsed, 0.085, 0.20);
        foot.targetPos.copy(hip).addScaledVector(step.dir, -0.22 * scale);
        foot.targetPos.y = Math.max(start.y + 0.06 * scale, hip.y - (p.thighLen + p.shinLen) * 0.87);
        foot.targetPos.lerp(start, 1 - release);
      } else if (swings) {
        foot.targetPos.lerpVectors(start, goal, THREE.MathUtils.smoothstep(progress, 0.28, 0.98));
        foot.targetPos.y = progress <= 0.55
          ? THREE.MathUtils.lerp(start.y, step.lift, THREE.MathUtils.smoothstep(progress, 0, 0.55))
          : THREE.MathUtils.lerp(step.lift, goal.y, THREE.MathUtils.smoothstep(progress, 0.55, 1));
      } else {
        foot.targetPos.copy(onTop ? goal : start);
        if (!isLead && push > 0) {
          const heelAngle = push * THREE.MathUtils.lerp(0.14, 0.44, effort);
          const toeRadius = 0.12 * scale;
          foot.targetPos.y += Math.sin(heelAngle) * toeRadius;
          foot.targetPos.addScaledVector(step.dir, (1 - Math.cos(heelAngle)) * toeRadius);
        }
      }
      foot.isSwing = foot.wasSwing = swings;
      foot.locked = !swings;
      foot.isSupported = true;
      foot.supportGroundY = onTop && !swings ? step.top : step.ground;
      if (!swings) foot.plantedPos.copy(foot.targetPos);
      foot.yaw = dampAngle(foot.yaw, Math.atan2(fwd.x, fwd.z), 14, dt);
      const pitch = !isLead && (phase === 2 || step.running && phase === 1) ? -push * THREE.MathUtils.lerp(0.14, 0.44, effort)
        : swings && progress < 0.4 ? 0.20 : 0;
      foot.pitch = dampValue(foot.pitch, pitch, 20, dt);
      foot.roll = dampValue(foot.roll, 0, 14, dt);
      foot.pivotPitch = 0;
      _poleHint.copy(fwd).addScaledVector(right, foot.side * 0.12).addScaledVector(_upVec, swings ? 0.20 : 0.06).normalize();
      this.legPoseSolver.solveMotorTarget(hip, foot.targetPos, _poleHint,
        foot.side < 0 ? this.leftLegMotor : this.rightLegMotor, p, RAISED_STEP_LEG_PROFILE, dt);
    };
    footPose(this.left, lHip, step.left, step.leftGoal);
    footPose(this.right, rHip, step.right, step.rightGoal);
    if (phase === 2) {
      const rearHip = step.lead < 0 ? rHip : lHip;
      const rearStretch = rearHip.distanceToSquared(rearAnchor) >
        ((p.thighLen + p.shinLen) * 0.94) ** 2;
      if (step.running ? step.elapsed >= 0.13 && (rearStretch || step.elapsed >= 0.20)
        : step.elapsed >= 0.32 && pelvis.y >= step.top + p.standingPelvisHeight - 0.14 * scale) {
        step.phase = 3;
        // Lift the trailing foot from where it really ended up under load.
        const trailing = step.lead < 0 ? actualRight : actualLeft;
        if (trailing) (step.lead < 0 ? step.right : step.left).copy(trailing);
        if (step.running) {
          // Land the next stride ahead of the first support, not beside it.
          const trailingGoal = step.lead < 0 ? step.rightGoal : step.leftGoal;
          _rayOrigin.copy(trailingGoal).addScaledVector(step.dir, 0.29 * scale);
          _rayOrigin.y += 0.18 * scale;
          if (world.raycast(_rayOrigin, _rayDown, 0.33 * scale, _footHit) &&
              _footHit.normal.y >= 0.84 && Math.abs(_footHit.point.y - step.top) <= 0.045 * scale) {
            trailingGoal.set(_footHit.point.x, _footHit.point.y + p.footSoleOffset, _footHit.point.z);
          }
        }
        step.elapsed = 0;
      } else if (step.elapsed > 0.72) {
        step.phase = 0;
      }
    } else if (progress >= 1) {
      const swingSide = phase === 1 ? step.lead : -step.lead;
      const foot = swingSide < 0 ? this.left : this.right;
      const goal = swingSide < 0 ? step.leftGoal : step.rightGoal;
      const actual = swingSide < 0 ? actualLeft : actualRight;
      const contact = actual ?? foot.targetPos;
      const close = contact.distanceToSquared(goal) <= (0.105 * scale) ** 2 && Math.abs(contact.y - goal.y) < 0.048 * scale;
      _rayOrigin.set(goal.x, goal.y + 0.16 * scale, goal.z);
      const support = world.raycast(_rayOrigin, _rayDown, 0.38 * scale, _footHit);
      if (close && support && _footHit.normal.y > 0.84 && Math.abs(_footHit.point.y - step.top) <= 0.045 * scale) {
        foot.isSwing = foot.wasSwing = false;
        foot.locked = true;
        foot.plantedPos.copy(goal);
        foot.supportGroundY = step.top;
        foot.plantedNormal.copy(_footHit.normal);
        this.output.stepEvents.push({ side: foot.side, strength: 0.6, surfaceType: _footHit.collider.surfaceType });
        step.phase = phase === 1 ? 2 : 0;
        step.elapsed = 0;
      } else if (step.elapsed > duration + 0.32) {
        step.phase = 0;
      }
    }
    this.raisedStepLegIntent.supportFloor = step.ground;
    this.raisedStepLegIntent.leftPlanted = this.left.locked;
    this.raisedStepLegIntent.rightPlanted = this.right.locked;
    this.output.legContactIntent = this.raisedStepLegIntent;

  }

  private updateFoot(
    foot: FootGaitState,
    hipPos: THREE.Vector3,
    phaseOffset: number,
    stanceRatio: number,
    strideHalf: number,
    flightLift: number,
    horizSpeed: number,
    turnRate: number,
    grounded: boolean,
    pelvisPos: THREE.Vector3,
    fwd: THREE.Vector3,
    right: THREE.Vector3,
    terrain: TerrainProbeResult,
    world: CollisionWorld,
    params: SimulationParams,
    dt: number,
    landingTier: 0 | 1 | 2 | 3 = 0,
    landingCurve = 0,
    airTime = 0,
    airFlailIntensity = 0,
    braceBlend = 0,
    dynRun = 0,
    controlledBrake = false
  ): void {
    const p = (this.cycle + phaseOffset) % 1.0;
    const isSwing = grounded && this.strideWeight > 0.18 && p >= stanceRatio;
    foot.isSwing = isSwing;
    const bodyYaw = Math.atan2(fwd.x, fwd.z);
    if (!foot.yawInitialized) { foot.yaw = bodyYaw; foot.yawInitialized = true; }
    if (!grounded || isSwing || !params.ikFootLock || !foot.locked) {
      foot.yaw = dampAngle(foot.yaw, bodyYaw, 18, dt);
    }
    let pivotPitch = 0;

    // 1. Foot pitch & roll adaptation (Heel-strike -> Flat-foot / Slope-normal -> Toe-off)
    let targetPitch = 0;
    let targetRoll = 0;

    if (!grounded) {
      const pedalPitch =
        Math.sin(airTime * 9.0 + (foot.side === -1 ? 0 : Math.PI)) * 0.14 * airFlailIntensity * (1 - braceBlend);
      targetPitch = THREE.MathUtils.lerp(-0.18, -0.24, braceBlend) + pedalPitch;
    } else if (isSwing) {
      const swT = (p - stanceRatio) / (1.0 - stanceRatio);
      if (terrain.isStairDescent || this.smoothSlopeGrade < -0.15) {
        // Descending stairs: slight toe-down reach before touching lower tread
        targetPitch = swT < 0.45 ? -0.18 : THREE.MathUtils.lerp(-0.18, -0.08, (swT - 0.45) / 0.55);
      } else if (terrain.isStairAscent) {
        // Ascending stairs: level foot cleanly over riser so toe never dips into step edge
        targetPitch = THREE.MathUtils.lerp(0.08, 0.02, swT);
      } else {
        const toeFlick = -0.26 - 0.22 * dynRun;
        const strikePitch = 0.24 + 0.10 * dynRun;
        targetPitch = swT < 0.35 ? toeFlick * (1 - swT / 0.35) : strikePitch * ((swT - 0.35) / 0.65);
      }
    } else {
      const sy = Math.sin(foot.yaw), cy = Math.cos(foot.yaw);
      const normalPitch = Math.atan2(foot.plantedNormal.x * sy + foot.plantedNormal.z * cy, foot.plantedNormal.y);
      const normalRoll = Math.atan2(-foot.plantedNormal.x * cy + foot.plantedNormal.z * sy, foot.plantedNormal.y);
      targetRoll = THREE.MathUtils.clamp(normalRoll, -0.35, 0.35);

      if (this.strideWeight > 0.18 && !terrain.isStairAscent) {
        const stT = p / stanceRatio;
        let phasePitch = 0;
        if (stT < 0.18) phasePitch = 0.20 * (1 - stT / 0.18);
        else if (stT > 0.72) phasePitch = -0.30 * ((stT - 0.72) / 0.28);
        pivotPitch = phasePitch;
        targetPitch = THREE.MathUtils.clamp(normalPitch + phasePitch, -0.55, 0.55);
      } else {
        targetPitch = THREE.MathUtils.clamp(normalPitch, -0.52, 0.52);
      }
    }

    if (this.narrowPassage.active) { targetPitch=0; targetRoll=0; pivotPitch=0; foot.yaw=dampAngle(foot.yaw,bodyYaw,18,dt); }
    foot.pivotPitch = dampValue(foot.pivotPitch, pivotPitch, 16, dt);
    foot.pitch = dampValue(foot.pitch, targetPitch, 16, dt);
    foot.roll = dampValue(foot.roll, targetRoll, 16, dt);

    // 2. Foot target position
    if (!grounded) {
      foot.wasSwing = false;
      foot.locked = false;
      if (this.wallSlideActive) {
        const legScale = (this.anthropometry.thighLen + this.anthropometry.shinLen) / 0.86;
        foot.targetPos
          .set(this.wallSlidePoint.x, hipPos.y - 0.64 * legScale + (foot.side === -1 ? 0.06 : -0.05), this.wallSlidePoint.z)
          .addScaledVector(this.wallSlideNormal, 0.17 * legScale)
          .addScaledVector(right, foot.side * this.anthropometry.hipHalfWidth);
        foot.supportGroundY = terrain.centerY;
      } else {
        const tuck = pelvisPos.y > terrain.centerY + 1.0 ? Math.min(0.24, Math.max(0, pelvisPos.y - terrain.centerY - 1.0) * 0.28) : 0;
        const pedalWeight = airFlailIntensity * (1 - braceBlend * 0.85);
        const pedalPhase = airTime * 9.0 + (foot.side === -1 ? 0 : Math.PI);
        const fwdOffset = 0.06 + Math.sin(pedalPhase) * 0.22 * pedalWeight + 0.05 * braceBlend;
        const latOffset = foot.side * (0.04 * pedalWeight + 0.03 * braceBlend);
        const vertExtend = ((this.anthropometry.thighLen + this.anthropometry.shinLen) / 0.86) * THREE.MathUtils.lerp(
          -0.80 + tuck + Math.cos(pedalPhase) * 0.16 * pedalWeight,
          -0.82,
          braceBlend
        );
        foot.targetPos
          .copy(hipPos)
          .addScaledVector(fwd, fwdOffset)
          .addScaledVector(right, latOffset);
        foot.targetPos.y = hipPos.y + vertExtend;
        _rayOrigin.set(foot.targetPos.x, pelvisPos.y + 0.45, foot.targetPos.z);
        const airUnderHit = world.raycast(_rayOrigin, _rayDown, 3.2, _edgeHit);
        foot.supportGroundY = airUnderHit ? _edgeHit.point.y : terrain.centerY;
      }
    } else if (isSwing) {
      if (!foot.wasSwing) {
        foot.swingStartPos.copy(foot.plantedPos);
        foot.wasSwing = true;
        foot.locked = false;
      }

      const swT = THREE.MathUtils.clamp((p - stanceRatio) / Math.max(0.05, 1.0 - stanceRatio), 0, 1);

      const landDist = strideHalf * this.strideWeight;
      const latFlare = foot.side * Math.min(0.14, Math.abs(turnRate) * 0.025) * Math.sin(swT * Math.PI);

      _sampleXZ
        .copy(hipPos)
        .addScaledVector(_moveNorm, landDist)
        .addScaledVector(right, latFlare);

      const adaptiveAction = this.adaptiveProbe.found ? this.adaptiveProbe.decision.action : 'none';
      const adaptiveStepOver = adaptiveAction === 'step_over' && this.adaptiveProbe.dist < 0.88 * (this.anthropometry.footSoleOffset / 0.08);
      const adaptiveHighStep = (adaptiveAction === 'high_step' || adaptiveAction === 'weight_transfer_step_up') && this.adaptiveProbe.dist < 0.88 * (this.anthropometry.footSoleOffset / 0.08);
      const steppingOver = this.obstacles.action === 'step-over' || this.stepOverHold.active || adaptiveStepOver;

      // For a low narrow obstacle, project landing target clear past its far side so neither leading nor trailing foot lands on it.
      if (steppingOver) {
        const stepEnd = this.stepOverHold.active
          ? this.stepOverHold.landingPoint
          : adaptiveStepOver
            ? this.adaptiveProbe.landingPoint
            : this.obstacles.obstacleEnd;
        const stepFront = this.stepOverHold.active ? this.stepOverHold.frontPoint : stepEnd;
        const startRelFront = _relToPelvis.copy(foot.swingStartPos).sub(stepFront).dot(_moveNorm);
        const alongEnd = _relToPelvis.copy(stepEnd).sub(hipPos).dot(_moveNorm);
        if ((startRelFront < 0.04 || alongEnd > 0) && alongEnd > -0.20 && alongEnd < 0.72 * (this.anthropometry.footSoleOffset / 0.08)) {
          const lateral = _relToPelvis.copy(stepEnd).sub(_sampleXZ).dot(_moveNorm);
          if (lateral > 0) _sampleXZ.addScaledVector(_moveNorm, lateral);
        }
      }
      // Re-evaluate touchdown as the pelvis advances; a frozen goal can fall behind at running speed.
      _rayOrigin.set(_sampleXZ.x, Math.max(hipPos.y + 0.75, pelvisPos.y + 0.70), _sampleXZ.z);
      const landHit = world.raycast(_rayOrigin, _rayDown, 3.2, _footHit);
      let hasLandHit = landHit !== null;
      let landY = hasLandHit ? _footHit.point.y : terrain.centerY;
      let landNormalY = hasLandHit ? _footHit.normal.y : 1;

      // On stair ascent, if primary land point is still on the old tread, check 0.14m further onto the next tread
      if (terrain.isStairAscent && landY <= foot.swingStartPos.y - this.anthropometry.footSoleOffset + 0.04) {
        _altSampleXZ.copy(_sampleXZ).addScaledVector(_moveNorm, 0.14);
        _rayOrigin.set(_altSampleXZ.x, Math.max(hipPos.y + 0.80, pelvisPos.y + 0.75), _altSampleXZ.z);
        if (world.raycast(_rayOrigin, _rayDown, 3.2, _altFootHit)) {
          const altDelta = _altFootHit.point.y - landY;
          if (altDelta > 0.06 && altDelta < 0.36) {
            _sampleXZ.copy(_altSampleXZ);
            _footHit.point.copy(_altFootHit.point);
            _footHit.normal.copy(_altFootHit.normal);
            hasLandHit = true;
            landY = _altFootHit.point.y;
            landNormalY = _altFootHit.normal.y;
          }
        }
      }

      const deltaY = landY + this.anthropometry.footSoleOffset - foot.swingStartPos.y;
      const isClimbingStep = deltaY > 0.055;
      const isDescendingStep = deltaY < -0.055;

      // Probe midpoint along swing path to guarantee clearance over stair risers & ramp surface
      const midX = THREE.MathUtils.lerp(foot.swingStartPos.x, _sampleXZ.x, 0.55);
      const midZ = THREE.MathUtils.lerp(foot.swingStartPos.z, _sampleXZ.z, 0.55);
      _rayOrigin.set(midX, Math.max(hipPos.y + 0.75, pelvisPos.y + 0.70), midZ);
      const hasEdgeHit = world.raycast(_rayOrigin, _rayDown, 3.2, _edgeHit);
      const midEdgeY = hasEdgeHit ? _edgeHit.point.y + this.anthropometry.footSoleOffset : Math.max(foot.swingStartPos.y, landY + this.anthropometry.footSoleOffset);

      let horizT: number;
      if (steppingOver) {
        // Finish the clearance lift before moving the foot over the front face.
        horizT = THREE.MathUtils.smoothstep(swT, 0.30, 0.72);
      } else if (isClimbingStep && landNormalY > 0.96) {
        horizT = Math.pow(swT, 1.82); // Lift vertically BEFORE advancing over stair nosing
      } else if (isDescendingStep && landNormalY > 0.96) {
        horizT = Math.pow(swT, 0.74);
      } else {
        horizT = swT * swT * (3 - 2 * swT);
      }

      let tx = THREE.MathUtils.lerp(foot.swingStartPos.x, _sampleXZ.x, horizT);
      let tz = THREE.MathUtils.lerp(foot.swingStartPos.z, _sampleXZ.z, horizT);

      // Hip-relative teardrop swing matching the Arc & Spacing reference:
      // extends cleanly behind into rear flight split, curls heel up sharply under hip,
      // drives knee high forward, then snaps down into active pawback contact.
      if (dynRun > 0.01 && !isClimbingStep && !isDescendingStep && !steppingOver) {
        const relFwd = swT < 0.18
          ? THREE.MathUtils.lerp(-1.0, -1.28, THREE.MathUtils.smoothstep(swT, 0.0, 0.18))
          : swT < 0.50
            ? THREE.MathUtils.lerp(-1.28, -0.10, THREE.MathUtils.smoothstep(swT, 0.18, 0.50))
            : swT < 0.88
              ? THREE.MathUtils.lerp(-0.10, 0.98, THREE.MathUtils.smoothstep(swT, 0.50, 0.88))
              : THREE.MathUtils.lerp(0.98, 0.92, THREE.MathUtils.smoothstep(swT, 0.88, 1.0));
        const startBlend = THREE.MathUtils.smoothstep(swT, 0.0, 0.10);
        const hipGoalX = hipPos.x + _moveNorm.x * (landDist * relFwd) + right.x * latFlare;
        const hipGoalZ = hipPos.z + _moveNorm.z * (landDist * relFwd) + right.z * latFlare;
        const dynTx = THREE.MathUtils.lerp(foot.swingStartPos.x, hipGoalX, startBlend);
        const dynTz = THREE.MathUtils.lerp(foot.swingStartPos.z, hipGoalZ, startBlend);
        tx = THREE.MathUtils.lerp(tx, dynTx, dynRun);
        tz = THREE.MathUtils.lerp(tz, dynTz, dynRun);
      }

      const legScaleFoot = (this.anthropometry.thighLen + this.anthropometry.shinLen) / 0.86;
      const speedStepScale = Math.min(1.42, 0.54 + horizSpeed * 0.22);
      const baseLift = (this.narrowPassage.active ? Math.min(params.stepHeight,0.10) : params.stepHeight) * speedStepScale * this.strideWeight * (1 + this.runBlend * 0.18) * (1 - Math.min(0.40, this.crouchPhase * 0.40)) * (1 - 0.24 * this.carryLoadRatio * this.carryBlend);
      const endY = landY + this.anthropometry.footSoleOffset;

      // One shared under-foot probe for clearance and support.
      _rayOrigin.set(tx, Math.max(hipPos.y + 0.75, pelvisPos.y + 0.70), tz);
      const curUnderHit = world.raycast(_rayOrigin, _rayDown, 3.2, _edgeHit);
      let ty: number;
      if (steppingOver) {
        const obsTop = this.stepOverHold.active
          ? this.stepOverHold.topY
          : adaptiveStepOver
            ? this.adaptiveProbe.topY
            : terrain.centerY + this.obstacles.height;
        const apex = Math.max(foot.swingStartPos.y, endY, obsTop + this.anthropometry.footSoleOffset + 0.12);
        ty = swT < 0.34
          ? THREE.MathUtils.lerp(foot.swingStartPos.y, apex, THREE.MathUtils.smoothstep(swT, 0, 0.34))
          : swT < 0.68
            ? apex
            : THREE.MathUtils.lerp(apex, endY, THREE.MathUtils.smoothstep(swT, 0.68, 1.0));
      } else if (isClimbingStep || terrain.isStairAscent || adaptiveHighStep) {
        const stairTargetY = (adaptiveHighStep ? this.adaptiveProbe.topY : terrain.aheadY) + this.anthropometry.footSoleOffset;
        const apexY = Math.max(foot.swingStartPos.y, endY, midEdgeY, stairTargetY) + Math.max(0.14, baseLift * 0.72);
        if (swT < 0.38) {
          const riseT = swT / 0.38;
          const easeUp = 1 - Math.pow(1 - riseT, 2.5);
          ty = THREE.MathUtils.lerp(foot.swingStartPos.y, apexY, easeUp);
        } else {
          const settleT = (swT - 0.38) / 0.62;
          const easeDown = settleT * settleT * (3 - 2 * settleT);
          ty = THREE.MathUtils.lerp(apexY, endY, easeDown);
        }
      } else if (isDescendingStep) {
        const apexY = Math.max(foot.swingStartPos.y, midEdgeY) + Math.max(0.06, baseLift * 0.35);
        if (swT < 0.38) {
          const u = swT / 0.38;
          ty = THREE.MathUtils.lerp(foot.swingStartPos.y, apexY, Math.sin(u * Math.PI * 0.5));
        } else {
          const u = (swT - 0.38) / 0.62;
          const easeDown = u * u * (3 - 2 * u);
          ty = THREE.MathUtils.lerp(apexY, endY, easeDown);
        }
      } else {
        // Level or smooth slope: raycast directly beneath current (tx, tz) so swing foot NEVER clips into ramps!
        const surfaceUnderY = curUnderHit ? _edgeHit.point.y + this.anthropometry.footSoleOffset : terrain.centerY + this.anthropometry.footSoleOffset;
        const baseH = Math.max(THREE.MathUtils.lerp(foot.swingStartPos.y, endY, horizT), surfaceUnderY);
        const athleticArc = Math.sin(swT * Math.PI) * baseLift;
        const dynPeakLift = Math.max(baseLift * 1.32, 0.48 * legScaleFoot) * this.strideWeight;
        const arcPhase = THREE.MathUtils.clamp(swT / 0.96, 0, 1);
        const dynArc = Math.pow(Math.sin(Math.pow(arcPhase, 0.88) * Math.PI), 1.35) * dynPeakLift;
        ty = Math.min(hipPos.y - 0.16 * legScaleFoot, baseH + THREE.MathUtils.lerp(athleticArc, dynArc, dynRun) + flightLift);
      }

      foot.targetPos.set(tx, ty, tz);

      // Reuse clearance probe for edge-support awareness.
      foot.supportGroundY = curUnderHit ? _edgeHit.point.y : -10;

      if (swT > 0.92) {
        foot.plantedPos.set(_sampleXZ.x, endY, _sampleXZ.z);
        if (hasLandHit) foot.plantedNormal.copy(_footHit.normal);
      }
    } else {
      // STANCE PHASE
      if (foot.wasSwing) {
        foot.wasSwing = false;
        _rayOrigin.set(foot.targetPos.x, Math.max(hipPos.y + 0.70, pelvisPos.y + 0.65), foot.targetPos.z);
        const hasPlantHit = world.raycast(_rayOrigin, _rayDown, 3.0, _footHit);
        if (hasPlantHit) {
          foot.plantedPos.set(foot.targetPos.x, _footHit.point.y + this.anthropometry.footSoleOffset, foot.targetPos.z);
          foot.plantedNormal.copy(_footHit.normal);
          foot.supportGroundY = _footHit.point.y;
          this.output.stepEvents.push({
            side: foot.side,
            strength: Math.min(1, (0.35 + horizSpeed * 0.16) * (1 + 0.65 * this.carryLoadRatio * this.carryBlend)),
            surfaceType: _footHit.collider.surfaceType,
          });
        } else {
          foot.plantedPos.copy(foot.targetPos);
          foot.supportGroundY = -10;
        }
        foot.locked = true;
      }

      // Shift idle foot stance slightly forward under the leaning torso during light crouch & adaptive duck
      const spineCrouchStance = THREE.MathUtils.smoothstep(this.crouchPhase, 0.0, 0.50);
      const crouchFootFwd = (0.025 * spineCrouchStance + 0.055 * this.adaptiveDuckBlend) * (1 - this.crawl.crawlBlend);

      if (params.ikFootLock && this.strideWeight > 0.12) {
        const dx = foot.plantedPos.x - hipPos.x;
        const dz = foot.plantedPos.z - hipPos.z;
        const legScale = (this.anthropometry.thighLen + this.anthropometry.shinLen) / 0.86;
        const maxLockReach = Math.min((0.44 + 0.18 * dynRun) * legScale, Math.max(0.28 * legScale, strideHalf * 1.32));
        if (dx * dx + dz * dz > maxLockReach * maxLockReach) {
          const dist = Math.hypot(dx, dz);
          // Run stride and its nominal lock range shrink much faster than the
          // body settles under braking. Do not teleport an already loaded foot.
          const reach = controlledBrake ? Math.max(maxLockReach, dist - 1.6 * legScale * dt) : maxLockReach;
          const scale = reach / dist;
          foot.plantedPos.x = hipPos.x + dx * scale;
          foot.plantedPos.z = hipPos.z + dz * scale;
        }
        _rayOrigin.set(foot.plantedPos.x, hipPos.y + 0.70, foot.plantedPos.z);
        if (world.raycast(_rayOrigin, _rayDown, 3.0, _footHit)) {
          foot.plantedPos.y = _footHit.point.y + this.anthropometry.footSoleOffset;
          foot.plantedNormal.copy(_footHit.normal);
          foot.supportGroundY = _footHit.point.y;
        } else {
          foot.supportGroundY = -10;
        }
        foot.targetPos.copy(foot.plantedPos);
      } else {
        const stT = this.strideWeight > 0.18 ? p / stanceRatio : 0.5;
        const localFwd = THREE.MathUtils.lerp(strideHalf, -strideHalf, stT) * this.strideWeight + crouchFootFwd;
        _sampleXZ.copy(hipPos).addScaledVector(_moveNorm, localFwd);

        if (this.strideWeight <= 0.12) {
          const targetIdleX = hipPos.x + fwd.x * crouchFootFwd;
          const targetIdleZ = hipPos.z + fwd.z * crouchFootFwd;
          const idleDist = Math.hypot(foot.plantedPos.x - targetIdleX, foot.plantedPos.z - targetIdleZ);
          if (idleDist > 0.14 || crouchFootFwd > 0.01) {
            foot.plantedPos.x = dampValue(foot.plantedPos.x, targetIdleX, 8, dt);
            foot.plantedPos.z = dampValue(foot.plantedPos.z, targetIdleZ, 8, dt);
          }
          _rayOrigin.set(foot.plantedPos.x, hipPos.y + 0.65, foot.plantedPos.z);
          if (world.raycast(_rayOrigin, _rayDown, 3.0, _footHit)) {
            foot.plantedPos.y = _footHit.point.y + this.anthropometry.footSoleOffset;
            foot.plantedNormal.copy(_footHit.normal);
            foot.supportGroundY = _footHit.point.y;
          } else {
            foot.supportGroundY = -10;
          }
          foot.targetPos.copy(foot.plantedPos);
        } else {
          _rayOrigin.set(_sampleXZ.x, hipPos.y + 0.65, _sampleXZ.z);
          if (world.raycast(_rayOrigin, _rayDown, 3.0, _footHit)) {
            foot.plantedPos.set(_sampleXZ.x, _footHit.point.y + this.anthropometry.footSoleOffset, _sampleXZ.z);
            foot.plantedNormal.copy(_footHit.normal);
            foot.supportGroundY = _footHit.point.y;
          } else {
            foot.supportGroundY = -10;
          }
          foot.targetPos.copy(foot.plantedPos);
        }
      }

      // Widen & stagger brace stance during Tier 2/3 landing impacts
      if (landingTier >= 2 && landingCurve > 0.05) {
        const widen = landingTier === 3 ? 0.055 * landingCurve : 0.035 * landingCurve;
        const staggerFwd = landingTier === 3 ? foot.side * 0.095 * landingCurve : 0;
        foot.targetPos.addScaledVector(right, foot.side * widen).addScaledVector(fwd, staggerFwd);
      }

      if (flightLift > 0) {
        foot.targetPos.y += flightLift * 0.25;
      }
    }

    // 3. Medial sagittal clamp (narrowed seamlessly on beams so feet track the centerline)
    if (this.beamBlend > 0.15) {
      foot.targetPos.addScaledVector(right, -this.beamProbe.centerOffset * 0.45 * this.beamBlend);
    }
    _relToPelvis.copy(foot.targetPos).sub(pelvisPos);
    const lat = _relToPelvis.dot(right);
    const baseMedial = THREE.MathUtils.lerp(0.065, 0.042, dynRun) + 0.045 * this.carryLoadRatio * this.carryBlend;
    const minMedial = THREE.MathUtils.lerp(baseMedial, 0.022, this.beamBlend);
    if (lat * foot.side < minMedial) {
      const push = minMedial * foot.side - lat;
      foot.targetPos.addScaledVector(right, push);
      if (!isSwing) {
        foot.plantedPos.addScaledVector(right, push * 0.5);
      }
    }

    // Obstacle-aware correction before IK: preserve accepted ground contacts;
    // don't convert side obstacles into steps just because a vertical ray hit them.
    if(grounded && !this.narrowPassage.active && this.obstacles.action!=='step-over' && !this.stepOverHold.active){
      const badSupport=foot.supportGroundY>-9&&!this.obstacles.acceptsSupport(foot.supportGroundY,foot.plantedNormal.y,terrain,this.anthropometry);
      const safe=foot.safePlantValid?foot.safePlant:foot.plantedPos;
      const corrected=this.obstacles.correctFoot(world,hipPos,foot.prevTargetPos,foot.targetPos,safe,fwd,right,foot.side,terrain,this.anthropometry,isSwing,foot.plantedNormal,badSupport);
      if(corrected!==null){
        foot.supportGroundY=corrected;
        if(!isSwing){
          foot.plantedPos.copy(foot.targetPos);
          foot.locked=corrected>-9;
        }
      }
      if(!isSwing&&foot.supportGroundY>-9&&this.obstacles.acceptsSupport(foot.supportGroundY,foot.plantedNormal.y,terrain,this.anthropometry)){
        foot.safePlant.copy(foot.plantedPos);
        foot.safePlantValid=true;
      }
      if(!isSwing&&corrected!==null&&corrected>-9){
        // Short controlled corrective transfer, rather than an instantaneous lift.
        const maxMove=2.5*dt;
        _relToPelvis.copy(foot.targetPos).sub(foot.prevTargetPos);
        if(_relToPelvis.length()>maxMove)foot.targetPos.copy(foot.prevTargetPos).add(_relToPelvis.setLength(maxMove));
      }
    }

    // 4. Compute 2-Bone Analytical Knee IK (elevate pole on stairs/uphill climbs, step_over & sprint knee drive)
    const swTForKnee = isSwing ? THREE.MathUtils.clamp((p - stanceRatio) / Math.max(0.05, 1.0 - stanceRatio), 0, 1) : 0;
    const dynKneeDriveLift = isSwing
      ? dynRun * Math.sin(THREE.MathUtils.clamp((swTForKnee - 0.30) / 0.68, 0, 1) * Math.PI) * 0.36
      : 0;
    const stepOverKneeLift =
      isSwing && (this.obstacles.action === 'step-over' || this.stepOverHold.active)
        ? 0.28 * Math.sin(swTForKnee * Math.PI)
        : 0;
    const uphillPoleLift = (terrain.isStairAscent ? 0.18 : this.smoothSlopeGrade > 0.10 ? 0.08 : 0.0) + dynKneeDriveLift + stepOverKneeLift;
    _poleHint
      .copy(fwd)
      .addScaledVector(right, foot.side * 0.025)
      .addScaledVector(_upVec, uphillPoleLift)
      .normalize();
    solveTwoBoneIK(
      hipPos,
      foot.targetPos,
      _poleHint,
      this.anthropometry.thighLen,
      this.anthropometry.shinLen,
      foot.kneeTarget,
      foot.targetPos,
      0.992, KNEE_LIMITS, foot.prevKneePos
    );

    // 5. Finite-difference velocity matching (Zero-GC)
    const invDt = 1 / Math.max(1e-4, dt);
    foot.footVel.copy(foot.targetPos).sub(foot.prevTargetPos).multiplyScalar(invDt);
    foot.kneeVel.copy(foot.kneeTarget).sub(foot.prevKneePos).multiplyScalar(invDt);

    if (foot.footVel.lengthSq() > 576) foot.footVel.setLength(24);
    if (foot.kneeVel.lengthSq() > 576) foot.kneeVel.setLength(24);

    foot.prevTargetPos.copy(foot.targetPos);
    foot.prevKneePos.copy(foot.kneeTarget);
  }

  private applyLandingLegBrace(
    dt: number, world: CollisionWorld, terrain: TerrainProbeResult, progress: number,
    lHip: THREE.Vector3, rHip: THREE.Vector3, fwd: THREE.Vector3, right: THREE.Vector3,
    actualLeft: THREE.Vector3 | undefined, actualRight: THREE.Vector3 | undefined,
    prevLeft: THREE.Vector3, prevRight: THREE.Vector3, prevLKnee: THREE.Vector3, prevRKnee: THREE.Vector3,
  ): void {
    const p = this.anthropometry;
    const h = p.footSoleOffset / 0.08;
    const blend = 1 - THREE.MathUtils.smoothstep(progress, 0.43, 0.72);
    const apply = (
      foot: FootGaitState, hip: THREE.Vector3, anchor: THREE.Vector3, actual: THREE.Vector3 | undefined,
      prev: THREE.Vector3, prevKnee: THREE.Vector3,
    ) => {
      if (!this.landingFeetCaptured) anchor.copy(actual ?? prev);
      const rel = this.landingFootCandidate.copy(anchor).sub(hip);
      const longitudinal = THREE.MathUtils.clamp(rel.dot(fwd), -0.14 * h, 0.20 * h);
      const lateral = THREE.MathUtils.clamp(rel.dot(right) * foot.side, 0.008 * h, 0.16 * h) * foot.side;
      const candidate = rel.copy(hip).addScaledVector(fwd, longitudinal).addScaledVector(right, lateral);
      _rayOrigin.set(candidate.x, hip.y + 0.35 * h, candidate.z);
      if (!world.raycast(_rayOrigin, _rayDown, 1.55 * h, _footHit) ||
          _footHit.normal.y < 0.76 || Math.abs(_footHit.point.y - terrain.centerY) > 0.19 * h) return;
      candidate.y = _footHit.point.y + p.footSoleOffset;
      anchor.copy(candidate);
      foot.targetPos.lerp(candidate, blend);
      _poleHint.copy(fwd).addScaledVector(right, foot.side * 0.09).normalize();
      solveTwoBoneIK(hip, foot.targetPos, _poleHint, p.thighLen, p.shinLen,
        foot.kneeTarget, foot.targetPos, 0.97, KNEE_LIMITS, prevKnee);
      if (blend > 0.50) {
        foot.plantedPos.copy(candidate);
        foot.plantedNormal.copy(_footHit.normal);
        foot.supportGroundY = _footHit.point.y;
        foot.isSupported = true;
        foot.isSwing = foot.wasSwing = false;
        foot.locked = true;
        foot.pivotPitch = 0;
        foot.pitch = dampValue(foot.pitch, 0, 22, dt);
      }
      const hz = 1 / Math.max(1e-4, dt);
      foot.footVel.subVectors(foot.targetPos, prev).multiplyScalar(hz).clampLength(0, 16);
      foot.kneeVel.subVectors(foot.kneeTarget, prevKnee).multiplyScalar(hz).clampLength(0, 16);
      foot.prevTargetPos.copy(foot.targetPos);
      foot.prevKneePos.copy(foot.kneeTarget);
    };
    apply(this.left, lHip, this.landingLeftAnchor, actualLeft, prevLeft, prevLKnee);
    apply(this.right, rHip, this.landingRightAnchor, actualRight, prevRight, prevRKnee);
    this.landingFeetCaptured = true;
  }

  private syncTraversalArmVels(dt: number, fallbackVel: THREE.Vector3): void {
    const invDt = 1 / Math.max(1e-4, dt);
    const stepVel = (target: THREE.Vector3, prev: THREE.Vector3, out: THREE.Vector3 | undefined) => {
      if (!out) return;
      if (!this.armVelInitialized) {
        out.copy(fallbackVel);
      } else {
        out.copy(target).sub(prev).multiplyScalar(invDt);
        if (out.lengthSq() > 324) out.setLength(18);
      }
      prev.copy(target);
    };
    stepVel(this.output.lElbowTarget, this.prevLElbowTarget, this.output.lElbowVel);
    stepVel(this.output.lHandTarget, this.prevLHandTarget, this.output.lHandVel);
    stepVel(this.output.rElbowTarget, this.prevRElbowTarget, this.output.rElbowVel);
    stepVel(this.output.rHandTarget, this.prevRHandTarget, this.output.rHandVel);
    this.armVelInitialized = true;
  }

  private syncTraversalLegVels(dt: number): void {
    const invDt = 1 / Math.max(1e-4, dt);
    for (const foot of [this.left, this.right]) {
      foot.isSwing = false;
      foot.wasSwing = false;
      foot.locked = true;
      foot.plantedPos.copy(foot.targetPos);
      foot.footVel.copy(foot.targetPos).sub(foot.prevTargetPos).multiplyScalar(invDt);
      foot.kneeVel.copy(foot.kneeTarget).sub(foot.prevKneePos).multiplyScalar(invDt);
      if (foot.footVel.lengthSq() > 324) foot.footVel.setLength(18);
      if (foot.kneeVel.lengthSq() > 324) foot.kneeVel.setLength(18);
      foot.prevTargetPos.copy(foot.targetPos);
      foot.prevKneePos.copy(foot.kneeTarget);
    }
  }

  private updateVaultFrame(
    dt: number,
    lHip: THREE.Vector3,
    rHip: THREE.Vector3,
    lShoulder: THREE.Vector3,
    rShoulder: THREE.Vector3,
    terrain: TerrainProbeResult
  ): GaitFrameOutput {
    const p = this.anthropometry;
    const res = stepVaultPose(
      this.vault,
      dt,
      p,
      lShoulder,
      rShoulder,
      lHip,
      rHip,
      this.output.chestOffset,
      this.output.headOffset,
      this.output.lElbowTarget,
      this.output.lHandTarget,
      this.output.rElbowTarget,
      this.output.rHandTarget,
      this.left.targetPos,
      this.left.kneeTarget,
      this.right.targetPos,
      this.right.kneeTarget
    );

    this.left.yaw = this.vault.targetYaw;
    this.right.yaw = this.vault.targetYaw;
    this.left.pitch = 0;
    this.right.pitch = 0;
    this.left.roll = 0;
    this.right.roll = 0;
    this.syncTraversalLegVels(dt);
    this.syncTraversalArmVels(dt, this.vault.targetPelvisVel);

    this.output.lHandPalmNormal.set(0, 1, 0);
    this.output.rHandPalmNormal.set(0, 1, 0);
    this.output.lHandContactActive = res.lHandContact;
    this.output.rHandContactActive = res.rHandContact;

    this.smoothFloorY = this.vault.targetPelvisPos.y - p.standingPelvisHeight;
    this.output.locomotionState = 'vault';
    this.output.terrain = terrain;
    this.output.targetPelvisY = this.vault.targetPelvisPos.y;
    this.output.targetPelvisVelY = this.vault.targetPelvisVel.y;
    this.prevTargetPelvisY = this.vault.targetPelvisPos.y;
    this.output.traversalOverrideActive = true;
    this.output.traversalZeroGravity = true;
    this.output.traversalFreeFeet = true;
    this.output.traversalTargetPelvis!.copy(this.vault.targetPelvisPos);
    this.output.traversalTargetVel!.copy(this.vault.targetPelvisVel);
    this.output.climbYaw = this.vault.targetYaw;

    if (res.completed) {
      this.left.safePlantValid = false;
      this.right.safePlantValid = false;
    }
    return this.output;
  }

  private updateRollFrame(
    dt: number,
    world: CollisionWorld,
    lHip: THREE.Vector3,
    rHip: THREE.Vector3,
    lShoulder: THREE.Vector3,
    rShoulder: THREE.Vector3,
    terrain: TerrainProbeResult
  ): GaitFrameOutput {
    const p = this.anthropometry;
    // Do not carry pre-impact sprint/pivot counter-twist into the tuck.
    this.pelvisTwist = dampValue(this.pelvisTwist, 0, 24, dt);
    this.shoulderTwist = dampValue(this.shoulderTwist, 0, 24, dt);
    this.pelvicList = dampValue(this.pelvicList, 0, 24, dt);
    this.output.pelvisTwist = this.pelvisTwist;
    this.output.shoulderTwist = this.shoulderTwist;
    this.output.pelvicList = this.pelvicList;
    const res = stepRollPose(
      this.roll,
      dt,
      world,
      p,
      lShoulder,
      rShoulder,
      lHip,
      rHip,
      this.output.chestOffset,
      this.output.headOffset,
      this.output.lElbowTarget,
      this.output.lHandTarget,
      this.output.rElbowTarget,
      this.output.rHandTarget,
      this.left.targetPos,
      this.left.kneeTarget,
      this.right.targetPos,
      this.right.kneeTarget
    );

    this.left.yaw = this.roll.targetYaw;
    this.right.yaw = this.roll.targetYaw;
    this.left.pitch = 0;
    this.right.pitch = 0;
    this.left.roll = 0;
    this.right.roll = 0;
    this.syncTraversalLegVels(dt);
    this.syncTraversalArmVels(dt, this.roll.targetPelvisVel);

    this.output.lHandPalmNormal.set(0, 1, 0);
    this.output.rHandPalmNormal.set(0, 1, 0);
    this.output.lHandContactActive = res.lHandContact;
    this.output.rHandContactActive = res.rHandContact;

    this.smoothFloorY = this.roll.floorY;
    this.output.locomotionState = 'roll';
    this.output.terrain = terrain;
    this.output.targetPelvisY = this.roll.targetPelvisPos.y;
    this.output.targetPelvisVelY = this.roll.targetPelvisVel.y;
    this.prevTargetPelvisY = this.roll.targetPelvisPos.y;
    this.output.traversalOverrideActive = true;
    this.output.traversalZeroGravity = true;
    this.output.traversalFreeFeet = true;
    this.output.traversalTargetPelvis!.copy(this.roll.targetPelvisPos);
    this.output.traversalTargetVel!.copy(this.roll.targetPelvisVel);
    this.output.climbYaw = this.roll.targetYaw;

    if (res.completed) {
      this.left.plantedPos.copy(this.roll.lFootSpot);
      this.right.plantedPos.copy(this.roll.rFootSpot);
      this.left.safePlantValid = false;
      this.right.safePlantValid = false;
    }
    return this.output;
  }

  private updateLedgeHangFrame(
    dt: number,
    world: CollisionWorld,
    pelvisPos: THREE.Vector3,
    lHip: THREE.Vector3,
    rHip: THREE.Vector3,
    lShoulder: THREE.Vector3,
    rShoulder: THREE.Vector3,
    fwd: THREE.Vector3,
    _right: THREE.Vector3,
    vertIn: number,
    latIn: number,
    terrain: TerrainProbeResult
  ): GaitFrameOutput | null {
    const p = this.anthropometry;
    const lh = this.ledgeHang;
    const res = stepLedgeHang(
      lh,
      dt,
      world,
      p,
      vertIn,
      latIn,
      lShoulder,
      rShoulder,
      lHip,
      rHip,
      this.output.chestOffset,
      this.output.headOffset,
      this.output.lElbowTarget,
      this.output.lHandTarget,
      this.output.rElbowTarget,
      this.output.rHandTarget,
      this.left.targetPos,
      this.left.kneeTarget,
      this.right.targetPos,
      this.right.kneeTarget
    );

    if (res.requestMantle) {
      this.ledgeProbe.found = true;
      this.ledgeProbe.ledgeLip.copy(lh.lipPoint);
      this.ledgeProbe.wallNormal.copy(lh.wallNormal);
      this.ledgeProbe.topY = lh.topY;
      this.ledgeProbe.heightDelta = Math.max(0.6, lh.topY - terrain.centerY);
      this.ledgeProbe.dist = 0.25;
      lh.active = false;
      lh.phase = 'none';
      lh.cooldown = 0.45;
      this.startMantle(world, pelvisPos, this.left.targetPos, this.right.targetPos, this.ledgeProbe, lh.lHandPos, lh.rHandPos);
      if (this.mantle.active) {
        return this.updateMantleFrame(dt, pelvisPos, lHip, rHip, lShoulder, rShoulder, fwd, _right, terrain);
      }
      return null;
    }

    if (res.released) {
      this.output.traversalOverrideActive = false;
      this.output.traversalZeroGravity = false;
      this.output.traversalFreeFeet = false;
      return null;
    }

    this.left.yaw = lh.targetYaw;
    this.right.yaw = lh.targetYaw;
    this.left.pitch = -0.25;
    this.right.pitch = -0.25;
    this.syncTraversalLegVels(dt);
    this.syncTraversalArmVels(dt, lh.targetPelvisVel);

    this.output.lHandPalmNormal.set(0, 1, 0);
    this.output.rHandPalmNormal.set(0, 1, 0);
    this.output.lHandContactActive = lh.phase !== 'drop';
    this.output.rHandContactActive = lh.phase !== 'drop';

    this.smoothFloorY = lh.targetPelvisPos.y - p.standingPelvisHeight;
    this.output.terrain = terrain;
    this.output.targetPelvisY = lh.targetPelvisPos.y;
    this.output.targetPelvisVelY = lh.targetPelvisVel.y;
    this.prevTargetPelvisY = lh.targetPelvisPos.y;
    this.output.traversalOverrideActive = true;
    this.output.traversalZeroGravity = true;
    this.output.traversalFreeFeet = true;
    this.output.traversalTargetPelvis!.copy(lh.targetPelvisPos);
    this.output.traversalTargetVel!.copy(lh.targetPelvisVel);
    this.output.climbYaw = lh.targetYaw;

    this.output.locomotionState =
      lh.phase === 'catch'
        ? 'ledge_catch'
        : lh.phase === 'shimmy'
          ? 'ledge_shimmy'
          : lh.phase === 'drop'
            ? 'ledge_drop'
            : 'ledge_hang';
    return this.output;
  }

  private updateSitFrame(
    dt: number,
    lHip: THREE.Vector3,
    rHip: THREE.Vector3,
    lShoulder: THREE.Vector3,
    rShoulder: THREE.Vector3,
    terrain: TerrainProbeResult
  ): GaitFrameOutput | null {
    const p = this.anthropometry;
    const s = this.sit;
    const prevPhase = s.phase;
    const res = stepSitPose(
      s,
      dt,
      p,
      lShoulder,
      rShoulder,
      lHip,
      rHip,
      this.output.chestOffset,
      this.output.headOffset,
      this.output.lElbowTarget,
      this.output.lHandTarget,
      this.output.rElbowTarget,
      this.output.rHandTarget,
      this.left.targetPos,
      this.left.kneeTarget,
      this.right.targetPos,
      this.right.kneeTarget
    );

    if (res.finishedStand) {
      this.left.plantedPos.copy(s.lFootSpot);
      this.right.plantedPos.copy(s.rFootSpot);
      this.left.safePlantValid = false;
      this.right.safePlantValid = false;
      this.output.traversalOverrideActive = false;
      this.output.traversalZeroGravity = false;
      return null;
    }

    this.left.yaw = s.targetYaw;
    this.right.yaw = s.targetYaw;
    this.left.pitch = 0;
    this.right.pitch = 0;
    this.syncTraversalLegVels(dt);
    this.syncTraversalArmVels(dt, s.targetPelvisVel);

    this.smoothFloorY = s.floorY;
    this.output.terrain = terrain;
    this.output.targetPelvisY = s.targetPelvisPos.y;
    this.output.targetPelvisVelY = s.targetPelvisVel.y;
    this.prevTargetPelvisY = s.targetPelvisPos.y;
    this.output.traversalOverrideActive = true;
    this.output.traversalZeroGravity = true;
    this.output.traversalFreeFeet = false;
    this.output.traversalTargetPelvis!.copy(s.targetPelvisPos);
    this.output.traversalTargetVel!.copy(s.targetPelvisVel);
    this.output.climbYaw = s.targetYaw;
    this.output.locomotionState = prevPhase === 'standing_up' ? 'stand_up' : 'sit';
    return this.output;
  }

  private updateHeavyLiftFrame(
    dt: number,
    pelvisPos: THREE.Vector3,
    lHip: THREE.Vector3,
    rHip: THREE.Vector3,
    lShoulder: THREE.Vector3,
    rShoulder: THREE.Vector3,
    fwd: THREE.Vector3,
    right: THREE.Vector3,
    terrain: TerrainProbeResult
  ): GaitFrameOutput {
    const p = this.anthropometry;
    const hl = this.heavyLift;
    const scale = p.footSoleOffset / 0.08;
    const prevY = hl.targetPelvisPos.y;

    hl.progress = Math.min(1, hl.progress + dt / hl.duration);
    const t = hl.progress;
    const squatDepth = Math.sin(Math.min(1, t * 1.15) * Math.PI) * 0.44 * scale;
    const standPelvisY = terrain.centerY + p.standingPelvisHeight;
    const targetPelvisY = standPelvisY - squatDepth;
    const liftT = THREE.MathUtils.smoothstep(t, 0.36, 0.96);

    hl.targetPelvisPos.set(pelvisPos.x, targetPelvisY, pelvisPos.z);
    const velY = (targetPelvisY - prevY) / Math.max(1e-4, dt);

    const lean = Math.sin(Math.min(1, t * 1.15) * Math.PI) * 0.72;
    this.output.chestOffset
      .set(0, Math.cos(lean) * p.spineLen, 0)
      .addScaledVector(fwd, Math.sin(lean) * p.spineLen);
    this.output.headOffset
      .set(0, p.neckLen * 0.94, 0)
      .addScaledVector(fwd, 0.06 * scale);

    // Move dynamic crate grip point from ground squat up into carry cradle
    const groundCrateY = hl.cratePos.y;
    const cradleY = standPelvisY + 0.12 * scale;
    const curCrateY = THREE.MathUtils.lerp(groundCrateY, cradleY, liftT);
    const curCrateX = THREE.MathUtils.lerp(hl.cratePos.x, pelvisPos.x + fwd.x * (0.24 * scale + hl.crateHalf * 0.92), liftT);
    const curCrateZ = THREE.MathUtils.lerp(hl.cratePos.z, pelvisPos.z + fwd.z * (0.24 * scale + hl.crateHalf * 0.92), liftT);
    this.carryHoldPos.set(curCrateX, curCrateY, curCrateZ);

    for (const side of [-1, 1] as const) {
      const shoulder = side < 0 ? lShoulder : rShoulder;
      const outElbow = side < 0 ? this.output.lElbowTarget : this.output.rElbowTarget;
      const outHand = side < 0 ? this.output.lHandTarget : this.output.rHandTarget;
      _trvHandGoal
        .set(curCrateX, curCrateY - 0.03 * scale, curCrateZ)
        .addScaledVector(right, side * (hl.crateHalf + 0.03 * scale));
      _trvPole.copy(fwd).multiplyScalar(-0.35).addScaledVector(right, side * 0.65).addScaledVector(_upVec, -0.58).normalize();
      solveTwoBoneIK(shoulder, _trvHandGoal, _trvPole, p.upperArmLen, p.forearmLen, _trvElbowGoal, _clampedHand, 0.988, ELBOW_LIMITS);
      outElbow.copy(_trvElbowGoal);
      outHand.copy(_clampedHand);
    }

    // Planted wide squat stance feet
    for (const side of [-1, 1] as const) {
      const foot = side < 0 ? this.left : this.right;
      const hip = side < 0 ? lHip : rHip;
      _trvHandGoal
        .set(pelvisPos.x, terrain.centerY + p.footSoleOffset, pelvisPos.z)
        .addScaledVector(right, side * (p.hipHalfWidth + 0.08 * scale))
        .addScaledVector(fwd, side * 0.04 * scale);
      _trvPole.copy(fwd).multiplyScalar(0.88).addScaledVector(right, side * 0.25).normalize();
      solveTwoBoneIK(hip, _trvHandGoal, _trvPole, p.thighLen, p.shinLen, foot.kneeTarget, foot.targetPos, 0.992, KNEE_LIMITS);
      foot.yaw = hl.targetYaw;
      foot.pitch = 0;
    }
    this.syncTraversalLegVels(dt);
    _trvOrigin.set(0, velY, 0);
    this.syncTraversalArmVels(dt, _trvOrigin);

    this.output.lHandPalmNormal.copy(right);
    this.output.rHandPalmNormal.copy(right).negate();
    this.output.lHandContactActive = true;
    this.output.rHandContactActive = true;

    this.smoothFloorY = terrain.centerY;
    this.output.locomotionState = 'heavy_lift';
    this.output.terrain = terrain;
    this.output.targetPelvisY = targetPelvisY;
    this.output.targetPelvisVelY = velY;
    this.prevTargetPelvisY = targetPelvisY;
    this.output.traversalOverrideActive = true;
    this.output.traversalZeroGravity = false;
    this.output.traversalFreeFeet = false;
    this.output.traversalTargetPelvis!.copy(hl.targetPelvisPos);
    this.output.traversalTargetVel!.set(0, velY, 0);
    this.output.climbYaw = hl.targetYaw;

    if (t >= 1) {
      hl.active = false;
      this.heavyLiftCompleted = true;
    }
    return this.output;
  }
}
