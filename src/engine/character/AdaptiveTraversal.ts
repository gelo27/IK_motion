import * as THREE from 'three';
import type { RaycastHit } from '../types';
import type { CollisionWorld } from '../world/CollisionWorld';
import { getBodyLandmarks, type AnthropometryConfig } from './BiomechanicsConfig';

export type LandmarkTier =
  | 'ankle'
  | 'mid_shin'
  | 'knee'
  | 'mid_thigh'
  | 'pelvis'
  | 'chest'
  | 'head'
  | 'above_head';

export type AdaptiveActionKind =
  | 'none'
  | 'regular_step'
  | 'high_step'
  | 'step_over'
  | 'weight_transfer_step_up'
  | 'running_step_up'
  | 'vault'
  | 'one_hand_climb'
  | 'two_hand_mantle'
  | 'jump_ledge_catch'
  | 'wall_climb'
  | 'blocked';

export interface AdaptiveObstacleInput {
  obstacleHeight: number;
  obstacleDepth: number;
  obstacleWidth: number;
  approachSpeed: number;
  hasLandingSpace: boolean;
  hasTopSpace: boolean;
  headroomClear: boolean;
  anthropometry: AnthropometryConfig;
}

export interface AdaptiveObstacleDecision {
  tier: LandmarkTier;
  action: AdaptiveActionKind;
  landmarkLabel: string;
  actionLabel: string;
  obstacleHeight: number;
  obstacleDepth: number;
  obstacleWidth: number;
  reachable: boolean;
  hasLandingSpace: boolean;
  limbReachScore: number;
}

export interface AdaptiveProbeResult {
  found: boolean;
  dist: number;
  topY: number;
  landingY: number;
  lipPoint: THREE.Vector3;
  wallNormal: THREE.Vector3;
  landingPoint: THREE.Vector3;
  decision: AdaptiveObstacleDecision;
}

const LANDMARK_LABELS: Record<LandmarkTier, string> = {
  ankle: 'До щиколотки',
  mid_shin: 'До середини гомілки',
  knee: 'До коліна',
  mid_thigh: 'До середини стегна',
  pelvis: 'До таза',
  chest: 'До грудей',
  head: 'До голови',
  above_head: 'Вище голови',
};

const ACTION_LABELS: Record<AdaptiveActionKind, string> = {
  none: 'Вільний шлях',
  regular_step: 'Звичайний крок',
  high_step: 'Високий крок',
  step_over: 'Переступання',
  weight_transfer_step_up: 'Підйом із перенесенням ваги',
  running_step_up: 'Підскок із розбігу',
  vault: 'Перестрибування з опорою руками',
  one_hand_climb: 'Перелізання з опорою рукою',
  two_hand_mantle: 'Підтягування двома руками',
  jump_ledge_catch: 'Стрибок із захопленням краю',
  wall_climb: 'Підйом по стіні',
  blocked: 'Поза досяжністю / перешкода',
};

/** Gameplay limit for a controlled, foot-first step without hand support.
 * Use the standing knee landmark and allow a small amount of thigh lift;
 * the clearance reserve keeps the swing foot from using that entire margin.
 */
export function maxUnassistedStepHeight(p: AnthropometryConfig): number {
  const scale = p.footSoleOffset / 0.08;
  return p.footSoleOffset + p.shinLen + p.thighLen * 0.09 - 0.02 * scale;
}

export function minAutomaticMantleHeight(p: AnthropometryConfig): number {
  const kneeTop = maxUnassistedStepHeight(p);
  return kneeTop + p.thighLen * 0.30;
}

/**
 * Pure proportional traversal classifier: evaluates obstacle height against
 * character body landmarks, approach speed, obstacle depth/width, limb lengths,
 * and landing clearance behind/on top of the obstacle.
 */
export function evaluateAdaptiveObstacle(input: AdaptiveObstacleInput): AdaptiveObstacleDecision {
  const {
    obstacleHeight,
    obstacleDepth,
    obstacleWidth,
    approachSpeed,
    hasLandingSpace,
    hasTopSpace,
    headroomClear,
    anthropometry: p,
  } = input;

  const lm = getBodyLandmarks(p);
  const scale = p.footSoleOffset / 0.08;
  const legBonus = (lm.legReach - 0.86 * scale) * 0.65;
  const armBonus = (lm.armReach - 0.54 * scale) * 0.85;
  const thinObstacle = obstacleDepth > 0 && obstacleDepth <= 0.64 * scale;
  const narrowStepOver = obstacleDepth > 0 && obstacleDepth <= 0.44 * scale;
  const speedReadyForVault = approachSpeed >= 1.55 * scale;

  let tier: LandmarkTier = 'ankle';
  let action: AdaptiveActionKind = 'regular_step';
  let reachable = true;

  if (obstacleHeight <= lm.ankleHeight) {
    tier = 'ankle';
    action = 'regular_step';
  } else if (obstacleHeight <= lm.midShinHeight) {
    tier = 'mid_shin';
    action = narrowStepOver && hasLandingSpace ? 'step_over' : 'high_step';
  } else if (obstacleHeight <= Math.min(lm.kneeHeight + legBonus * 0.35, maxUnassistedStepHeight(p))) {
    tier = 'knee';
    if (!headroomClear) {
      action = 'blocked';
      reachable = false;
    } else if (narrowStepOver && hasLandingSpace) {
      action = 'step_over';
    } else if (hasTopSpace) {
      action = 'high_step';
    } else {
      action = 'blocked';
      reachable = false;
    }
  } else if (obstacleHeight <= lm.midThighHeight + legBonus * 0.45) {
    tier = 'mid_thigh';
    if (!headroomClear) {
      action = 'blocked';
      reachable = false;
    } else if (thinObstacle && hasLandingSpace && speedReadyForVault) {
      action = 'vault';
    } else if (hasTopSpace) {
      if (obstacleHeight <= maxUnassistedStepHeight(p)) {
        action = 'weight_transfer_step_up';
      } else if (obstacleHeight >= minAutomaticMantleHeight(p)) {
        action = 'two_hand_mantle';
      } else {
        action = 'blocked';
        reachable = false;
      }
    } else if (thinObstacle && hasLandingSpace) {
      action = 'vault';
    } else {
      action = 'blocked';
      reachable = false;
    }
  } else if (obstacleHeight <= lm.pelvisHeight + legBonus * 0.25) {
    tier = 'pelvis';
    if (!headroomClear) {
      action = 'blocked';
      reachable = false;
    } else if (thinObstacle && hasLandingSpace && (speedReadyForVault || !hasTopSpace)) {
      action = 'vault';
    } else if (hasTopSpace) {
      action = 'one_hand_climb';
    } else {
      action = 'blocked';
      reachable = false;
    }
  } else if (obstacleHeight <= lm.chestHeight + armBonus * 0.30) {
    tier = 'chest';
    if (!headroomClear) {
      action = 'blocked';
      reachable = false;
    } else if (thinObstacle && hasLandingSpace && speedReadyForVault && obstacleHeight <= lm.pelvisHeight + 0.16 * scale) {
      action = 'vault';
    } else if (hasTopSpace) {
      action = 'two_hand_mantle';
    } else {
      action = 'blocked';
      reachable = false;
    }
  } else if (obstacleHeight <= lm.headHeight + armBonus * 0.45) {
    tier = 'head';
    if (!headroomClear) {
      action = 'blocked';
      reachable = false;
    } else if (hasTopSpace || (thinObstacle && hasLandingSpace)) {
      action = 'jump_ledge_catch';
    } else {
      action = 'blocked';
      reachable = false;
    }
  } else {
    tier = 'above_head';
    const maxGrab = lm.jumpGrabReach + armBonus * 0.25;
    if (!headroomClear || obstacleWidth < 0.45 * scale) {
      reachable = false;
      action = 'blocked';
    } else if (obstacleHeight <= maxGrab && (hasTopSpace || hasLandingSpace)) {
      reachable = true;
      action = 'jump_ledge_catch';
    } else if (obstacleHeight <= 5.5 * scale && hasTopSpace) {
      reachable = true;
      action = 'wall_climb';
    } else {
      reachable = false;
      action = 'blocked';
    }
  }

  // Running can bridge the gap between the comfortable step and the
  // mandatory hands-first zone, but never on a narrow or obstructed landing.
  if (headroomClear && hasTopSpace && obstacleDepth >= 0.58 * scale &&
      obstacleHeight > lm.midShinHeight && obstacleHeight < minAutomaticMantleHeight(p) &&
      approachSpeed >= 2.75 * scale) {
    action = 'running_step_up';
    reachable = true;
  }

  const limbReachScore = THREE.MathUtils.clamp(
    (lm.jumpGrabReach - obstacleHeight) / Math.max(0.4, lm.jumpGrabReach),
    0,
    1
  );

  return {
    tier,
    action,
    landmarkLabel: LANDMARK_LABELS[tier],
    actionLabel: ACTION_LABELS[action],
    obstacleHeight,
    obstacleDepth,
    obstacleWidth,
    reachable,
    hasLandingSpace,
    limbReachScore,
  };
}

const _rayOrig = new THREE.Vector3();
const _rayDir = new THREE.Vector3();
const _down = new THREE.Vector3(0, -1, 0);
const _up = new THREE.Vector3(0, 1, 0);
const _right = new THREE.Vector3();
const _faceHit: RaycastHit = { dist: 0, point: new THREE.Vector3(), normal: new THREE.Vector3(), collider: null as never };
const _topHit: RaycastHit = { dist: 0, point: new THREE.Vector3(), normal: new THREE.Vector3(), collider: null as never };
const _farHit: RaycastHit = { dist: 0, point: new THREE.Vector3(), normal: new THREE.Vector3(), collider: null as never };
const _headHit: RaycastHit = { dist: 0, point: new THREE.Vector3(), normal: new THREE.Vector3(), collider: null as never };

export function createEmptyAdaptiveProbe(p: AnthropometryConfig): AdaptiveProbeResult {
  return {
    found: false,
    dist: 99,
    topY: 0,
    landingY: 0,
    lipPoint: new THREE.Vector3(),
    wallNormal: new THREE.Vector3(0, 0, 1),
    landingPoint: new THREE.Vector3(),
    decision: evaluateAdaptiveObstacle({
      obstacleHeight: 0,
      obstacleDepth: 0,
      obstacleWidth: 0,
      approachSpeed: 0,
      hasLandingSpace: true,
      hasTopSpace: true,
      headroomClear: true,
      anthropometry: p,
    }),
  };
}

/**
 * Probes ahead in moveDir and resolves full adaptive obstacle metrics:
 * height relative to character body landmarks, obstacle depth & lateral width,
 * approach speed, limb reach, and landing clearance behind/atop the obstacle.
 */
export function probeAdaptiveObstacle(
  world: CollisionWorld,
  pelvisPos: THREE.Vector3,
  moveDir: THREE.Vector3,
  floorY: number,
  approachSpeed: number,
  p: AnthropometryConfig,
  out: AdaptiveProbeResult
): AdaptiveProbeResult {
  out.found = false;
  if (floorY < -9 || moveDir.lengthSq() < 0.01) return out;

  const scale = p.footSoleOffset / 0.08;
  const lm = getBodyLandmarks(p);
  const dLen = Math.hypot(moveDir.x, moveDir.z);
  if (dLen < 1e-4) return out;
  _rayDir.set(moveDir.x / dLen, 0, moveDir.z / dLen);

  // Sample multiple heights so low curbs, waist rails, and tall walls are all caught cleanly
  const sampleYs = [
    floorY + Math.max(0.05, lm.ankleHeight * 0.72),
    floorY + lm.midShinHeight,
    floorY + lm.kneeHeight,
    floorY + lm.pelvisHeight * 0.92,
    floorY + lm.chestHeight,
  ];
  const maxProbeDist = THREE.MathUtils.clamp((0.68 + approachSpeed * 0.14) * scale, 0.65 * scale, 1.35 * scale);

  let bestDist = maxProbeDist;
  let bestHit = false;
  let hitX = 0;
  let hitZ = 0;
  let normX = 0;
  let normZ = 1;
  let hitCollider = _faceHit.collider;

  for (let i = 0; i < sampleYs.length; i++) {
    _rayOrig.set(pelvisPos.x, sampleYs[i], pelvisPos.z);
    if (world.raycast(_rayOrig, _rayDir, bestDist, _faceHit)) {
      if (
        Math.abs(_faceHit.normal.y) < 0.38 &&
        _faceHit.collider.surfaceType !== 'ramp' &&
        _faceHit.collider.surfaceType !== 'stairs'
      ) {
        bestDist = _faceHit.dist;
        hitX = _faceHit.point.x;
        hitZ = _faceHit.point.z;
        normX = _faceHit.normal.x;
        normZ = _faceHit.normal.z;
        hitCollider = _faceHit.collider;
        bestHit = true;
      }
    }
  }

  if (!bestHit) return out;

  const nLen = Math.hypot(normX, normZ);
  if (nLen < 1e-4) return out;
  normX /= nLen;
  normZ /= nLen;

  const approachDot = _rayDir.x * normX + _rayDir.z * normZ;
  if (approachDot > -0.45) return out;

  // Measure obstacle top height
  const topSampleX = hitX - normX * 0.08 * scale;
  const topSampleZ = hitZ - normZ * 0.08 * scale;
  _rayOrig.set(topSampleX, floorY + 5.8 * scale, topSampleZ);
  if (!world.raycast(_rayOrig, _down, 6.2 * scale, _topHit)) return out;
  if (_topHit.collider.surfaceType === 'stairs' || _topHit.collider.surfaceType === 'ramp') return out;

  const obstacleHeight = _topHit.point.y - floorY;
  if (obstacleHeight <= 0.03 * scale || _topHit.normal.y < 0.84) return out;

  // Measure obstacle depth along -wallNormal by marching across the top surface
  let obstacleDepth = 1.4 * scale;
  for (let d = 0.14 * scale; d <= 1.35 * scale; d += 0.12 * scale) {
    _rayOrig.set(hitX - normX * d, _topHit.point.y + 0.20, hitZ - normZ * d);
    const stepTop = world.raycast(_rayOrig, _down, 0.35, _farHit);
    if (!stepTop || Math.abs(stepTop.point.y - _topHit.point.y) > 0.12 * scale) {
      obstacleDepth = Math.max(0.08 * scale, d - 0.06 * scale);
      break;
    }
  }

  // Measure approximate lateral width of obstacle at chest/top height
  _right.set(-normZ, 0, normX);
  let leftSpan = 0;
  let rightSpan = 0;
  const widthRayY = Math.min(_topHit.point.y - 0.03 * scale, floorY + obstacleHeight * 0.55);
  for (let s = 0.20 * scale; s <= 1.0 * scale; s += 0.25 * scale) {
    _rayOrig.set(hitX + normX * 0.4 + _right.x * s, widthRayY, hitZ + normZ * 0.4 + _right.z * s);
    if (world.raycast(_rayOrig, _rayDir.set(-normX, 0, -normZ), 0.75, _farHit) && _farHit.collider === hitCollider) {
      rightSpan = s;
    }
    _rayOrig.set(hitX + normX * 0.4 - _right.x * s, widthRayY, hitZ + normZ * 0.4 - _right.z * s);
    if (world.raycast(_rayOrig, _rayDir.set(-normX, 0, -normZ), 0.75, _farHit) && _farHit.collider === hitCollider) {
      leftSpan = s;
    }
  }
  const obstacleWidth = 0.22 * scale + leftSpan + rightSpan;

  // Check landing space behind thin obstacle (or atop deep obstacle)
  const farProbeDist = obstacleDepth + 0.46 * scale;
  const farX = hitX - normX * farProbeDist;
  const farZ = hitZ - normZ * farProbeDist;
  _rayOrig.set(farX, _topHit.point.y + 0.45, farZ);
  const farGround = world.raycast(_rayOrig, _down, _topHit.point.y - floorY + 1.4 * scale, _farHit);
  const landingY = farGround ? farGround.point.y : -10;
  const hasLandingSpace =
    !!farGround &&
    farGround.normal.y > 0.82 &&
    landingY > floorY - 0.65 * scale &&
    landingY <= _topHit.point.y + 0.08 * scale;

  // Check flat top landing depth (>= 0.42m behind lip)
  _rayOrig.set(hitX - normX * 0.42 * scale, _topHit.point.y + 0.35, hitZ - normZ * 0.42 * scale);
  const topDepthHit = world.raycast(_rayOrig, _down, 0.52, _farHit);
  const hasTopSpace =
    !!topDepthHit &&
    topDepthHit.normal.y > 0.85 &&
    Math.abs(topDepthHit.point.y - _topHit.point.y) <= 0.12 * scale;

  // Check headroom above obstacle top
  const standingH = lm.headHeight;
  _rayOrig.set(hitX - normX * 0.26 * scale, _topHit.point.y + 0.06, hitZ - normZ * 0.26 * scale);
  const headBlocked = !!world.raycast(_rayOrig, _up, Math.max(0.75, standingH * 0.68), _headHit);

  out.found = true;
  out.dist = bestDist;
  out.topY = _topHit.point.y;
  out.landingY = landingY;
  out.lipPoint.set(hitX, _topHit.point.y, hitZ);
  out.wallNormal.set(normX, 0, normZ);
  out.landingPoint.set(farX, landingY > -9 ? landingY : floorY, farZ);
  out.decision = evaluateAdaptiveObstacle({
    obstacleHeight,
    obstacleDepth,
    obstacleWidth,
    approachSpeed,
    hasLandingSpace,
    hasTopSpace,
    headroomClear: !headBlocked,
    anthropometry: p,
  });
  return out;
}
