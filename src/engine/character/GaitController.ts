import * as THREE from 'three';
import { GroundTransitions } from './GroundTransitions';
import { CrawlLocomotion, classifyCeilingStance } from './CrawlLocomotion';
import { NarrowPassage } from './NarrowPassage';
import { ObstacleLocomotion } from './ObstacleLocomotion';
import { solveTwoBoneIK, KNEE_LIMITS, ELBOW_LIMITS } from '../math/ikSolver';
import { dampValue, dampAngle } from '../math/spring';
import type { CollisionWorld } from '../world/CollisionWorld';
import type { CarryLoadState, CharacterLocomotionState, RaycastHit, SimulationParams } from '../types';
import { DEFAULT_ANTHROPOMETRY, type TerrainProbeResult } from './BiomechanicsConfig';
import { LadderLocomotion, type LadderFramePose } from './LadderLocomotion';
import type { RopeFramePose } from './RopeLocomotion';
import {
  createEmptyLedgeProbe,
  createEmptyWallClimbProbe,
  createEmptyWallProbe,
  probeClimbableLedge,
  probeClimbableWall,
  probeWallContacts,
  type LedgeProbeResult,
  type WallClimbProbeResult,
  type WallProbeResult,
} from './EnvironmentSensor';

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
  mantleLegTransfer?: boolean;
  mantleTargetPelvis: THREE.Vector3;
  mantleYaw: number;
  climbActive: boolean;
  climbTargetPelvis: THREE.Vector3;
  climbTargetVel: THREE.Vector3;
  climbYaw: number;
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
  public readonly transition = new GroundTransitions();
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
    const invDt = 1 / Math.max(1e-4, dt);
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
      foot.pitch = dampValue(foot.pitch, pose.footPitch, 14, dt);
      foot.roll = dampValue(foot.roll, pose.footRoll, 14, dt);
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

    updateLadderFoot(this.left, pose.lFootTarget, pose.lKneeTarget);
    updateLadderFoot(this.right, pose.rFootTarget, pose.rKneeTarget);
    return this.output;
  }

  public resetAt(lFootPos: THREE.Vector3, rFootPos: THREE.Vector3, lKneePos: THREE.Vector3, rKneePos: THREE.Vector3): void {
    this.cycle = 0;
    this.strideWeight = 0;
    this.supportLean = 0;
    this.crouchDepth = 0;
    this.transition.reset();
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
    this.output.climbTargetVel.set(0, 0, 0);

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
        : Math.max(0.20 * scale, torsoHorizReach + 0.08 * scale);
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
    this.crouchDepth = this.crouchPhase * (carrying ? 0.42 : 0.60) * scale;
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
    carry?: CarryLoadState
  ): GaitFrameOutput {
    this.output.stepEvents.length = 0;
    this.output.mantleLegTransfer = false;
    this.output.climbActive = false;
    this.output.ropeActive = false;
    this.output.ropeClimbActive = false;
    this.output.ladderActive = false;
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

    const isCarrying = !!(carry?.active && !ragdollMode);
    const loadRatio = isCarrying ? THREE.MathUtils.clamp(carry!.loadRatio, 0.1, 1.3) : 0;
    this.carryBlend = dampValue(this.carryBlend, isCarrying ? 1 : 0, 12, dt);
    this.carryLoadRatio = isCarrying ? loadRatio : dampValue(this.carryLoadRatio, 0, 10, dt);

    if (this.mantle.cooldown > 0) {
      this.mantle.cooldown = Math.max(0, this.mantle.cooldown - dt);
    }
    if (this.wallClimb.cooldown > 0) {
      this.wallClimb.cooldown = Math.max(0, this.wallClimb.cooldown - dt);
    }

    const narrow = this.narrowPassage.active && grounded && !ragdollMode && !isCarrying;
    this.narrowBlend = dampValue(this.narrowBlend, narrow ? 1 : 0, 12, dt);
    const horizSpeed = Math.hypot(pelvisVel.x, pelvisVel.z);
    if (horizSpeed > 0.14) {
      _moveNorm.set(pelvisVel.x / horizSpeed, 0, pelvisVel.z / horizSpeed);
    } else if (moveMag > 0.08) {
      _moveNorm.copy(moveDir);
    } else {
      _moveNorm.copy(fwd);
    }

    const terrain = this.probeTerrain(world, pelvisPos, _moveNorm, moveMag > 0.08 || horizSpeed > 0.22);
    this.output.terrain = terrain;
    this.updateCeiling(world, pelvisPos, terrain.centerY, _moveNorm, horizSpeed, dt, grounded, airTime, ragdollMode, fwd, isCarrying);
    if (grounded && !ragdollMode && !narrow && !this.mantle.active && !this.wallClimb.active && !this.crawl.isCrawling && moveMag > 0.08) {
      this.obstacles.classify(world, pelvisPos, moveDir, terrain.centerY, this.anthropometry);
    } else {
      this.obstacles.action = 'none';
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
      !terrain.isStairDescent
    ) {
      const refFloorY = grounded
        ? Math.max(-2, terrain.centerY)
        : Math.max(terrain.centerY, pelvisPos.y - 0.90);
      const p=this.anthropometry;
      const maxLedgeH = p.standingPelvisHeight + p.spineLen * 0.88;
      const standingH = p.standingPelvisHeight + p.spineLen + p.neckLen + 0.16;

      if (this.mantle.cooldown <= 0) {
        probeClimbableLedge(world, pelvisPos, moveDir, refFloorY, this.ledgeProbe, p.standingPelvisHeight, maxLedgeH, standingH);
        if (this.ledgeProbe.found && this.ledgeProbe.dist < 0.58) {
          this.wallClimb.engageTimer = 0;
          this.startMantle(world, pelvisPos, this.left.plantedPos, this.right.plantedPos, this.ledgeProbe);
        }
      }

      if (!this.mantle.active && this.wallClimb.cooldown <= 0) {
        probeClimbableWall(world, pelvisPos, moveDir, refFloorY, this.wallClimbProbe, maxLedgeH, 5.5, standingH);
        if (this.wallClimbProbe.found && this.wallClimbProbe.dist < 0.64) {
          if (!grounded && pelvisVel.y > -4.5) {
            this.startWallClimb(world, pelvisPos, refFloorY, this.wallClimbProbe);
          } else {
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
    // Optional capture-point recovery uses the existing proven step cycle.
    const captureTime = Math.sqrt(Math.max(0.15, pelvisPos.y - terrain.centerY) / Math.max(1, params.gravity));
    const captureX = pelvisPos.x + pelvisVel.x * captureTime - footMidX;
    const captureZ = pelvisPos.z + pelvisVel.z * captureTime - footMidZ;
    if (!params.recoverySteps || !grounded || ragdollMode || moveMag > 0.08 || landingTier > 0) {
      this.recoveryHold = 0;
    } else if (Math.hypot(captureX, captureZ) > 0.23) {
      this.recoveryHold = 0.24;
    } else {
      this.recoveryHold = Math.max(0, this.recoveryHold - dt);
    }
    const isStumbling =
      grounded && (hitStun > 0.05 || stumbleTimer > 0.05 || this.recoveryHold > 0 || (moveMag <= 0.08 && comErrDist > 0.14));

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
    const tr = this.transition;
    if (!grounded || ragdollMode || narrow || this.crawl.isCrawling || this.crouchPhase > 0.18 ||
        activeLandBrace || this.obstacles.action !== 'none') tr.reset(moveMag > 0.08);
    const stepping = tr.state === 'turn_in_place' || tr.state === 'stop' || tr.state === 'hard_stop';
    const hardStop = tr.state === 'hard_stop';
    // Step in place when yaw has displaced the hips relative to planted feet.
    const turnInPlace = tr.state === 'turn_in_place' || !stepping && grounded && !ragdollMode && moveMag <= 0.08 && horizSpeed < 0.35 &&
      (Math.abs(turnRate) > 0.45 ||
       Math.max(Math.hypot(lHip.x - this.left.plantedPos.x, lHip.z - this.left.plantedPos.z),
                Math.hypot(rHip.x - this.right.plantedPos.x, rHip.z - this.right.plantedPos.z)) > 0.16);
    const targetStrideW = !stepping && (moveMag > 0.08 || isStumbling || turnInPlace) && !activeLandBrace ? 1.0 : 0.0;
    this.strideWeight = dampValue(this.strideWeight, targetStrideW, stepping ? 13 : isStumbling ? 14 : 8.5, dt);

    // Smooth biomechanical Walk -> Run transition (blocked while carrying a cube; subdued on stairs & slopes)
    const paceScale = Math.sqrt((this.anthropometry.thighLen + this.anthropometry.shinLen) / 0.86);
    const rawRunT = THREE.MathUtils.clamp((horizSpeed / paceScale - 2.65) / 1.65, 0, 1);
    const targetRunBlend = rawRunT * rawRunT * (3 - 2 * rawRunT);
    const climbDamp = terrain.isStairAscent || terrain.isStairDescent ? 0.18 : terrain.isSlope ? 0.45 : 1.0;
    this.runBlend = dampValue(this.runBlend, (isCarrying ? 0 : targetRunBlend) * (1 - this.narrowBlend) * climbDamp * (1 - Math.min(1, this.crouchDepth * 4)), 8, dt);
    this.dynRunBlend = dampValue(this.dynRunBlend, params.runStyle === 'dynamic' ? 1 : 0, 10, dt);
    const dynRun = stepping ? 0 : this.runBlend * this.dynRunBlend;

    const runStanceRatio = THREE.MathUtils.lerp(0.40, 0.29, this.dynRunBlend);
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
    const maxRunStride = THREE.MathUtils.lerp(0.40, 0.47, dynRun) * legScale;
    const strideSpeedGain = THREE.MathUtils.lerp(0.10, 0.11, dynRun);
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

    if (stepping) {
      strideHalf = 0;
      this.cycle = (tr.firstSide < 0 ? 0.5 : 0) + (tr.step + tr.swingT) * 0.5;
      this.cycle %= 1;
    } else if (tr.state === 'start_move') {
      this.cycle = (tr.firstSide < 0 ? 0.5 : 0) + 0.08 * tr.speedScale;
    } else if (this.strideWeight > 0.05 && grounded) {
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
    const targetWeightShift = tr.state ? tr.shift * 0.055 * legScale
      : -shiftWave * weightShiftAmp * this.strideWeight + landingSide * 0.065 * landBalW;

    this.pelvisTwist = dampValue(this.pelvisTwist, targetPelvisTwist, 12 + 4 * dynRun, dt);
    this.shoulderTwist = dampValue(this.shoulderTwist, targetShoulderTwist, 12 + 4 * dynRun, dt);
    this.pelvicList = dampValue(this.pelvicList, targetPelvicList, 12 + 4 * dynRun, dt);
    this.weightShift = dampValue(this.weightShift, targetWeightShift, 12 + 4 * dynRun, dt);

    // Spring-mass flight hop on run (peaks mid-flight around c=0.30/0.80, descends before 0.0/0.5 touchdown)
    const flightWave = Math.sin((this.cycle - 0.18) * Math.PI * 4);
    const flightLift =
      stepping || terrain.isStairAscent || terrain.isStairDescent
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
      dynRun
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
      dynRun
    );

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
    if (terrain.isStairAscent) {
      desiredFloorY = THREE.MathUtils.lerp(terrain.supportY, Math.max(terrain.centerY, stanceHighY), 0.65);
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
    const strideBob = (walkBob + runHop) * this.strideWeight;

    // Tall natural standing & compass-gait walk so legs straighten cleanly at idle and mid-stance
    const walkBaseDrop = 0.004 * this.strideWeight * (1 - this.runBlend);
    const runBaseDrop = (0.032 + 0.078 * dynRun) * this.runBlend * this.strideWeight;
    const climbSoft = this.smoothSlopeGrade > 0.08 ? Math.min(0.018, this.smoothSlopeGrade * 0.035) : 0;
    const descendSoft = this.smoothSlopeGrade < -0.08 ? Math.min(0.055, Math.abs(this.smoothSlopeGrade) * 0.075) : 0;
    const standingPelvisY =
      this.anthropometry.standingPelvisHeight - walkBaseDrop - runBaseDrop - climbSoft - descendSoft;

    // Two-stage biomechanical crouch:
    // Stage 1 (0.0 -> 0.50): Bend the spine forward as much as possible while keeping knees unlocked/tall.
    // Stage 2 (0.42 -> 1.00): Bend knees + spine together to lower the pelvis.
    const charScale = (this.anthropometry.standingPelvisHeight + this.anthropometry.spineLen + this.anthropometry.neckLen + 0.218) / 1.85;
    const spineCrouch = THREE.MathUtils.smoothstep(this.crouchPhase, 0.0, 0.50);
    const kneeCrouch = THREE.MathUtils.smoothstep(this.crouchPhase, 0.42, 1.0);
    const crouchPelvisDrop = (0.025 * spineCrouch + 0.405 * kneeCrouch) * charScale;

    const effectiveLandingSquash = landingTier > 0 ? landingSquash * landingCurve : landingSquash;
    const carryPelvisDrop = (0.015 + 0.055 * this.carryLoadRatio) * charScale * this.carryBlend;
    let nextTargetPelvisY = this.smoothFloorY + standingPelvisY + strideBob - effectiveLandingSquash - crouchPelvisDrop - carryPelvisDrop - 0.035*this.narrowBlend;
    // Limit pelvis height using the actual reach of planted, supported legs.
    // Leave flight, mantling and unsupported feet out of the constraint.
    if (grounded && params.ikFootLock && this.runBlend < 0.5 && landingTier === 0 && !terrain.isStairAscent && !(terrain.isSlope && this.smoothSlopeGrade > 0.06)) {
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
    nextTargetPelvisY -= tr.brake * (hardStop ? 0.105 : 0.028) * legScale;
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
    const turnBank = THREE.MathUtils.clamp(turnRate * 0.012, -0.08, 0.08);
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

    const baseRunLeanFwd = moveMag * (0.012 + this.runBlend * 0.105);
    const dynLeanAngle = moveMag * dynRun * 0.82;
    const crouchSpineAngle = spineCrouch * 1.28 + kneeCrouch * 0.12;
    const activeSpineAngle = Math.max(dynLeanAngle, crouchSpineAngle);
    const spineYBase = activeSpineAngle > 0.01
      ? Math.cos(activeSpineAngle) * this.anthropometry.spineLen
      : this.anthropometry.spineLen;
    const spineFwdBase = activeSpineAngle > 0.01
      ? THREE.MathUtils.lerp(baseRunLeanFwd, Math.sin(activeSpineAngle) * this.anthropometry.spineLen, Math.max(dynRun, spineCrouch))
      : baseRunLeanFwd;
    const carryCounterLean = (0.032 + 0.095 * this.carryLoadRatio) * this.carryBlend * (1 - spineCrouch * 0.7);
    const leanFwd = spineFwdBase + slopeLean + landingChestFwd - carryCounterLean;

    const counterLeanX = isStumbling ? THREE.MathUtils.clamp(-pelvisVel.x * 0.045, -0.18, 0.18) : 0;
    const counterLeanZ = isStumbling ? THREE.MathUtils.clamp(-pelvisVel.z * 0.045, -0.18, 0.18) : 0;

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

    this.output.chestOffset
      .set(
        counterLeanX + wallBraceBackX + airSlipX,
        spineYBase + breathe - landingChestDrop - (!grounded ? 0.04 * braceBlend : 0),
        counterLeanZ + wallBraceBackZ + airSlipZ
      )
      .addScaledVector(fwd, leanFwd * (this.wallProbe.frontBlocked ? 0.25 : 1.0) + airBraceHunch - tr.brake * (hardStop ? 0.135 : 0.035) * legScale)
      .addScaledVector(right, this.weightShift + turnBank + teeterShift);

    // Shift torso toward the current supporting leg, without moving foot targets.
    let supportLean = 0;
    if (params.dynamicWeightTransfer && grounded && !ragdollMode && landingTier === 0 && !isStumbling) {
      const l = this.left.isSupported && !this.left.isSwing;
      const r = this.right.isSupported && !this.right.isSwing;
      if (l !== r) supportLean = (l ? -1 : 1) * 0.035 * this.strideWeight;
    }
    this.supportLean = dampValue(this.supportLean, supportLean, 10, dt);
    if (params.dynamicWeightTransfer) this.output.chestOffset.addScaledVector(right, this.supportLean);

    const dynNeckAngle = moveMag * dynRun * 0.42;
    const neckY = THREE.MathUtils.lerp(this.anthropometry.neckLen, Math.cos(dynNeckAngle) * this.anthropometry.neckLen, dynRun);
    const neckFwd = THREE.MathUtils.lerp(0.015, Math.sin(dynNeckAngle) * this.anthropometry.neckLen, dynRun);
    this.output.headOffset
      .set(0, neckY - (landingTier === 3 ? 0.03 * landingCurve : 0) - (!grounded ? 0.025 * braceBlend : 0), 0)
      .addScaledVector(
        fwd,
        neckFwd - this.smoothSlopeGrade * 0.04 + (landingTier >= 2 ? 0.05 * landingCurve : 0) + (!grounded ? 0.05 * braceBlend : 0)
      )
      .addScaledVector(right, turnBank * 0.55);

    // Bend the physical neck forward with the spine-first crouch while preserving neck length.
    if (this.crouchPhase > 0.005) {
      const neckAngle = spineCrouch * 1.05 + kneeCrouch * 0.23;
      this.output.headOffset.set(0, Math.cos(neckAngle) * this.anthropometry.neckLen, 0)
        .addScaledVector(fwd, Math.sin(neckAngle) * this.anthropometry.neckLen);
    }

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

    // Keep arms tucked comfortably above ground when bending forward / crouching
    const crouchArmW = this.crouchPhase * (1 - this.crawl.crawlBlend);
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
      state = 'airborne';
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
    } else if (this.crouchPhase > 0.18 && this.crawl.crawlBlend < 0.30) {
      state = 'crouch';
    } else if (tr.state) {
      state = tr.state;
    } else if (horizSpeed > 0.32 || moveMag > 0.12) {
      if (terrain.isStairAscent) state = 'ascend';
      else if (terrain.isStairDescent) state = 'descend';
      else if (terrain.isSlope) state = 'slope';
      else if (this.runBlend > 0.45) state = 'run';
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
      foot.isSwing=t>=startT&&t<endT;
      foot.locked=!foot.isSwing;
      foot.wasSwing=foot.isSwing;
      if(t<startT) foot.targetPos.copy(foot.swingStartPos);
      else if(u<0.48){
        const q=THREE.MathUtils.smoothstep(u,0,0.48);
        foot.targetPos.set(
          THREE.MathUtils.lerp(foot.swingStartPos.x,clearX,q),
          THREE.MathUtils.lerp(foot.swingStartPos.y,apexY,q),
          THREE.MathUtils.lerp(foot.swingStartPos.z,clearZ,q));
      } else {
        const q=THREE.MathUtils.smoothstep(u,0.48,1);
        foot.targetPos.set(THREE.MathUtils.lerp(clearX,topTargetX,q),
          THREE.MathUtils.lerp(apexY,topFootY,q),THREE.MathUtils.lerp(clearZ,topTargetZ,q));
      }
      // Keep each foot in its own sagittal plane, below its actual hip.
      const sideOffset=_relToPelvis.copy(foot.targetPos).sub(hip).dot(_mantleRight);
      foot.targetPos.addScaledVector(_mantleRight,-sideOffset);
      const maxFootY=hip.y-legReach*0.08;
      if(foot.targetPos.y>maxFootY){
        foot.targetPos.y=maxFootY;
        // World collision solver handles the ledge face.
      }
      foot.pitch=dampValue(foot.pitch,0,18,dt);
      foot.roll=dampValue(foot.roll,0,18,dt);
      foot.pivotPitch=0;
      foot.yaw=m.targetYaw;
      foot.yawInitialized=true;
      // No upward pole component: it makes deeply tucked knees flip into the torso.
      _poleHint.copy(_mantleFwd).addScaledVector(_mantleRight,foot.side*0.18);
      solveTwoBoneIK(hip,foot.targetPos,_poleHint,p.thighLen,p.shinLen,
        foot.kneeTarget,foot.targetPos,0.999,KNEE_LIMITS);
      if(t>=endT) {
        foot.plantedPos.copy(foot.targetPos);
        foot.plantedNormal.set(0,1,0);
      }
      const invDt=1/Math.max(1e-4,dt);
      foot.footVel.copy(foot.targetPos).sub(foot.prevTargetPos).multiplyScalar(invDt);
      foot.kneeVel.copy(foot.kneeTarget).sub(foot.prevKneePos).multiplyScalar(invDt);
      if(foot.footVel.lengthSq()>100)foot.footVel.setLength(10);
      if(foot.kneeVel.lengthSq()>100)foot.kneeVel.setLength(10);
      foot.prevTargetPos.copy(foot.targetPos);
      foot.prevKneePos.copy(foot.kneeTarget);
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
    this.output.mantleLegTransfer = t >= 0.35;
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
    this.output.climbActive = true;
    this.output.climbTargetPelvis.copy(wc.targetPelvisPos);
    this.output.climbTargetVel.copy(wc.targetPelvisVel);
    this.output.climbYaw = wc.targetYaw;
    return this.output;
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
    dynRun = 0
  ): void {
    const tr = this.transition;
    const scripted = tr.state !== null && tr.state !== 'start_move';
    const p = scripted ? stanceRatio + tr.swingT * (1 - stanceRatio) : (this.cycle + phaseOffset) % 1.0;
    const isSwing = grounded && (scripted ? tr.swingSide === foot.side
      : tr.state !== 'start_move' && this.strideWeight > 0.18 && p >= stanceRatio);
    foot.isSwing = isSwing;
    const bodyYaw = Math.atan2(fwd.x, fwd.z);
    if (!foot.yawInitialized) { foot.yaw = bodyYaw; foot.yawInitialized = true; }
    if (!grounded || isSwing || !params.ikFootLock || !foot.locked) {
      const turningFoot = isSwing && tr.state === 'turn_in_place';
      foot.yaw = turningFoot ? dampAngle(foot.yaw, bodyYaw + tr.footYawLead, 32, dt)
        : dampAngle(foot.yaw, bodyYaw, 18, dt);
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

      if (!tr.state && this.strideWeight > 0.18 && !terrain.isStairAscent) {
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
    } else if (isSwing) {
      if (scripted && tr.step === 0 && tr.entered && foot.wasSwing) {
        foot.swingStartPos.copy(foot.targetPos);
      }
      if (!foot.wasSwing) {
        foot.swingStartPos.copy(foot.plantedPos);
        foot.wasSwing = true;
        foot.locked = false;
      }

      const swT = THREE.MathUtils.clamp((p - stanceRatio) / Math.max(0.05, 1.0 - stanceRatio), 0, 1);

      const landDist = scripted
        ? (tr.step === 0 ? (tr.state === 'hard_stop' ? 0.13 : tr.state === 'stop' ? 0.085 : 0) : 0)
          * this.anthropometry.footSoleOffset / 0.08
        : strideHalf * this.strideWeight;
      const latFlare = foot.side * Math.min(scripted ? 0.055 : 0.14, Math.abs(turnRate) * 0.025) * Math.sin(swT * Math.PI);

      _sampleXZ
        .copy(hipPos)
        .addScaledVector(_moveNorm, landDist)
        .addScaledVector(right, latFlare);

      // For a low narrow obstacle, land past it instead of planting on its top.
      if(this.obstacles.action==='step-over'){
        const along=_relToPelvis.copy(this.obstacles.obstacleEnd).sub(hipPos).dot(_moveNorm);
        if(along>0 && along<0.55*(this.anthropometry.footSoleOffset/0.08)){
          const lateral=_relToPelvis.copy(this.obstacles.obstacleEnd).sub(_sampleXZ).dot(_moveNorm);
          if(lateral>0)_sampleXZ.addScaledVector(_moveNorm,lateral);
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
      const steppingOver=this.obstacles.action==='step-over';
      const isClimbingStep = deltaY > 0.055;
      const isDescendingStep = deltaY < -0.055;

      // Probe midpoint along swing path to guarantee clearance over stair risers & ramp surface
      const midX = THREE.MathUtils.lerp(foot.swingStartPos.x, _sampleXZ.x, 0.55);
      const midZ = THREE.MathUtils.lerp(foot.swingStartPos.z, _sampleXZ.z, 0.55);
      _rayOrigin.set(midX, Math.max(hipPos.y + 0.75, pelvisPos.y + 0.70), midZ);
      const hasEdgeHit = world.raycast(_rayOrigin, _rayDown, 3.2, _edgeHit);
      const midEdgeY = hasEdgeHit ? _edgeHit.point.y + this.anthropometry.footSoleOffset : Math.max(foot.swingStartPos.y, landY + this.anthropometry.footSoleOffset);

      let horizT: number;
      if (isClimbingStep && landNormalY > 0.96) {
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
      const baseLift = scripted ? 0.085 * legScaleFoot : (this.narrowPassage.active ? Math.min(params.stepHeight,0.10) : params.stepHeight) * speedStepScale * this.strideWeight * (1 + this.runBlend * 0.18) * (1 - Math.min(0.40, this.crouchPhase * 0.40)) * (1 - 0.24 * this.carryLoadRatio * this.carryBlend);
      const endY = landY + this.anthropometry.footSoleOffset;

      // One shared under-foot probe for clearance and support.
      _rayOrigin.set(tx, Math.max(hipPos.y + 0.75, pelvisPos.y + 0.70), tz);
      const curUnderHit = world.raycast(_rayOrigin, _rayDown, 3.2, _edgeHit);
      let ty: number;
      if (steppingOver) {
        const apex=Math.max(foot.swingStartPos.y,endY,terrain.centerY+this.obstacles.height+this.anthropometry.footSoleOffset+0.09);
        ty=swT<0.4?THREE.MathUtils.lerp(foot.swingStartPos.y,apex,THREE.MathUtils.smoothstep(swT,0,0.4)):THREE.MathUtils.lerp(apex,endY,THREE.MathUtils.smoothstep(swT,0.4,1));
      } else if (isClimbingStep || terrain.isStairAscent) {
        const stairTargetY = terrain.aheadY + this.anthropometry.footSoleOffset;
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

      // Shift idle foot stance slightly forward under the leaning torso during spine-first crouch
      const spineCrouchStance = THREE.MathUtils.smoothstep(this.crouchPhase, 0.0, 0.50);
      const kneeCrouchStance = THREE.MathUtils.smoothstep(this.crouchPhase, 0.42, 1.0);
      const crouchFootFwd = (0.07 * spineCrouchStance + 0.04 * kneeCrouchStance) * (1 - this.crawl.crawlBlend);

      if (tr.state || (params.ikFootLock && this.strideWeight > 0.12)) {
        const dx = foot.plantedPos.x - hipPos.x;
        const dz = foot.plantedPos.z - hipPos.z;
        const legScale = (this.anthropometry.thighLen + this.anthropometry.shinLen) / 0.86;
        const maxLockReach = Math.min((0.44 + 0.18 * dynRun) * legScale, Math.max(0.28 * legScale, strideHalf * 1.32));
        if (dx * dx + dz * dz > maxLockReach * maxLockReach) {
          const dist = Math.hypot(dx, dz);
          const scale = maxLockReach / dist;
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

    // 3. Medial sagittal clamp so left & right legs never cross
    _relToPelvis.copy(foot.targetPos).sub(pelvisPos);
    const lat = _relToPelvis.dot(right);
    const minMedial = THREE.MathUtils.lerp(0.065, 0.042, dynRun) + 0.045 * this.carryLoadRatio * this.carryBlend;
    if (lat * foot.side < minMedial) {
      const push = minMedial * foot.side - lat;
      foot.targetPos.addScaledVector(right, push);
      if (!isSwing) {
        foot.plantedPos.addScaledVector(right, push * 0.5);
      }
    }

    // Obstacle-aware correction before IK: preserve accepted ground contacts;
    // don't convert side obstacles into steps just because a vertical ray hit them.
    if(grounded && !this.narrowPassage.active && this.obstacles.action!=='step-over'){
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

    // 4. Compute 2-Bone Analytical Knee IK (elevate pole on stairs/uphill climbs & high sprint knee drive)
    const swTForKnee = isSwing ? THREE.MathUtils.clamp((p - stanceRatio) / Math.max(0.05, 1.0 - stanceRatio), 0, 1) : 0;
    const dynKneeDriveLift = isSwing
      ? dynRun * Math.sin(THREE.MathUtils.clamp((swTForKnee - 0.30) / 0.68, 0, 1) * Math.PI) * 0.36
      : 0;
    const uphillPoleLift = (terrain.isStairAscent ? 0.18 : this.smoothSlopeGrade > 0.10 ? 0.08 : 0.0) + dynKneeDriveLift;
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
}
