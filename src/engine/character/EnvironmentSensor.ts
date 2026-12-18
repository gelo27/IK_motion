import * as THREE from 'three';
import { DEFAULT_ANTHROPOMETRY } from './BiomechanicsConfig';
import type { CollisionWorld } from '../world/CollisionWorld';
import type { RaycastHit } from '../types';

export interface LedgeProbeResult {
  found: boolean;
  ledgeLip: THREE.Vector3;
  wallNormal: THREE.Vector3;
  topY: number;
  heightDelta: number;
  dist: number;
}

export interface WallClimbProbeResult {
  found: boolean;
  wallPoint: THREE.Vector3;
  wallNormal: THREE.Vector3;
  ledgeLip: THREE.Vector3;
  topY: number;
  heightDelta: number;
  dist: number;
}

export interface WallHandContact {
  active: boolean;
  point: THREE.Vector3;
  normal: THREE.Vector3;
  dist: number;
  pushStrength: number; // 0..1 when compressing / pushing off
}

export interface WallProbeResult {
  left: WallHandContact;
  right: WallHandContact;
  frontBlocked: boolean;
  frontNormal: THREE.Vector3;
  frontDist: number;
}

const _rayOrigin = new THREE.Vector3();
const _rayDir = new THREE.Vector3();
const _down = new THREE.Vector3(0, -1, 0);
const _hit: RaycastHit = {
  dist: 0,
  point: new THREE.Vector3(),
  normal: new THREE.Vector3(),
  collider: null as never,
};
const _topHit: RaycastHit = {
  dist: 0,
  point: new THREE.Vector3(),
  normal: new THREE.Vector3(),
  collider: null as never,
};
const _headHit: RaycastHit = {
  dist: 0,
  point: new THREE.Vector3(),
  normal: new THREE.Vector3(),
  collider: null as never,
};

function makeEmptyWallContact(): WallHandContact {
  return {
    active: false,
    point: new THREE.Vector3(),
    normal: new THREE.Vector3(0, 0, 1),
    dist: 99,
    pushStrength: 0,
  };
}

export function createEmptyLedgeProbe(): LedgeProbeResult {
  return {
    found: false,
    ledgeLip: new THREE.Vector3(),
    wallNormal: new THREE.Vector3(0, 0, 1),
    topY: 0,
    heightDelta: 0,
    dist: 99,
  };
}

export function createEmptyWallClimbProbe(): WallClimbProbeResult {
  return {
    found: false,
    wallPoint: new THREE.Vector3(),
    wallNormal: new THREE.Vector3(0, 0, 1),
    ledgeLip: new THREE.Vector3(),
    topY: 0,
    heightDelta: 0,
    dist: 99,
  };
}

export function createEmptyWallProbe(): WallProbeResult {
  return {
    left: makeEmptyWallContact(),
    right: makeEmptyWallContact(),
    frontBlocked: false,
    frontNormal: new THREE.Vector3(0, 0, 1),
    frontDist: 99,
  };
}

/**
 * Pure threshold helper (unit-tested) to decide whether an obstacle face is a climbable ledge
 * requiring hands (hip height up to reachable upper ledges) vs a tall wall.
 */
export function isClimbableLedgeHeight(heightDelta: number, topNormalY: number, hipHeight = DEFAULT_ANTHROPOMETRY.standingPelvisHeight, maxHeight = 1.28): boolean {
  return topNormalY > 0.86 && heightDelta + 1e-5 >= hipHeight && heightDelta <= maxHeight;
}

/**
 * Pure threshold helper to decide whether a tall vertical wall has a valid climbable height
 * above single-step mantle height and within climbable reach.
 */
export function isClimbableWallHeight(heightDelta: number, topNormalY: number, minHeight = 1.28, maxHeight = 5.5): boolean {
  return topNormalY > 0.86 && heightDelta > minHeight && heightDelta <= maxHeight;
}

/**
 * Probes forward in moveDir for a vertical obstacle face whose top surface is higher than knee height
 * (at least hip height) with clear headroom above it, suitable for hand-assisted mantling.
 */
export function probeClimbableLedge(
  world: CollisionWorld,
  pelvisPos: THREE.Vector3,
  moveDir: THREE.Vector3,
  floorY: number,
  out: LedgeProbeResult,
  hipHeight = DEFAULT_ANTHROPOMETRY.standingPelvisHeight,
  maxHeight = 1.28,
  standingHeight = 1.8
): LedgeProbeResult {
  out.found = false;

  const dirLen = Math.hypot(moveDir.x, moveDir.z);
  if (dirLen < 0.1) return out;

  _rayDir.set(moveDir.x / dirLen, 0, moveDir.z / dirLen);

  // Probe from shin-top to chest heights (ignoring stairs and ramps)
  const probeHeights = [floorY + hipHeight * 0.5, floorY + hipHeight * 0.82, floorY + hipHeight, floorY + maxHeight * 0.93];
  let bestWallHit = false;
  let wallDist = 0.68;
  let wallPointX = 0;
  let wallPointZ = 0;
  let wallNormalX = 0;
  let wallNormalZ = 1;

  for (let i = 0; i < probeHeights.length; i++) {
    _rayOrigin.set(pelvisPos.x, probeHeights[i], pelvisPos.z);
    if (world.raycast(_rayOrigin, _rayDir, wallDist, _hit)) {
      if (
        Math.abs(_hit.normal.y) < 0.38 &&
        _hit.collider.surfaceType !== 'ramp' &&
        _hit.collider.surfaceType !== 'stairs'
      ) {
        wallDist = _hit.dist;
        wallPointX = _hit.point.x;
        wallPointZ = _hit.point.z;
        wallNormalX = _hit.normal.x;
        wallNormalZ = _hit.normal.z;
        bestWallHit = true;
      }
    }
  }

  if (!bestWallHit) return out;

  // Guard against intermediate stair steps below knee height (e.g. a 0.18m..0.27m step closer than the higher riser)
  _rayOrigin.set(pelvisPos.x, floorY + 0.14, pelvisPos.z);
  if (world.raycast(_rayOrigin, _rayDir, wallDist - 0.12, _hit)) {
    if (Math.abs(_hit.normal.y) < 0.5) {
      return out;
    }
  }

  // Normalize horizontal wall normal
  const nLen = Math.hypot(wallNormalX, wallNormalZ);
  if (nLen < 1e-4) return out;
  wallNormalX /= nLen;
  wallNormalZ /= nLen;

  // Must be approaching the wall face (not brushing parallel)
  const approachDot = _rayDir.x * wallNormalX + _rayDir.z * wallNormalZ;
  if (approachDot > -0.45) return out;

  // Probe top surface 0.14m behind the wall face
  const topSampleX = wallPointX - wallNormalX * 0.14;
  const topSampleZ = wallPointZ - wallNormalZ * 0.14;
  _rayOrigin.set(topSampleX, floorY + maxHeight + 0.37, topSampleZ);

  if (!world.raycast(_rayOrigin, _down, maxHeight + 0.34, _topHit)) {
    return out;
  }
  if (_topHit.collider.surfaceType === 'stairs' || _topHit.collider.surfaceType === 'ramp') {
    return out;
  }

  const heightDelta = _topHit.point.y - floorY;
  if (!isClimbableLedgeHeight(heightDelta, _topHit.normal.y, hipHeight, maxHeight)) {
    return out;
  }

  // Verify solid flat landing space 0.42m behind the lip (reject narrow walls/stair flights)
  const backSampleX = wallPointX - wallNormalX * 0.42;
  const backSampleZ = wallPointZ - wallNormalZ * 0.42;
  _rayOrigin.set(backSampleX, _topHit.point.y + 0.45, backSampleZ);
  if (!world.raycast(_rayOrigin, _down, 0.70, _hit)) {
    return out;
  }
  if (
    _hit.collider.surfaceType === 'stairs' ||
    _hit.collider.surfaceType === 'ramp' ||
    Math.abs(_hit.point.y - _topHit.point.y) > 0.14 ||
    _hit.normal.y < 0.86
  ) {
    return out;
  }

  // Ensure standing headroom above both the lip and landing area
  _rayOrigin.set(backSampleX, _topHit.point.y + 0.08, backSampleZ);
  _rayDir.set(0, 1, 0);
  if (world.raycast(_rayOrigin, _rayDir, standingHeight - 0.08, _headHit)) {
    return out;
  }

  out.found = true;
  out.ledgeLip.set(wallPointX, _topHit.point.y, wallPointZ);
  out.wallNormal.set(wallNormalX, 0, wallNormalZ);
  out.topY = _topHit.point.y;
  out.heightDelta = heightDelta;
  out.dist = wallDist;
  return out;
}

/**
 * Probes forward in moveDir for a tall vertical wall above single-step mantle height
 * that has continuous vertical surface up to a flat top landing with standing headroom.
 */
export function probeClimbableWall(
  world: CollisionWorld,
  pelvisPos: THREE.Vector3,
  moveDir: THREE.Vector3,
  floorY: number,
  out: WallClimbProbeResult,
  minHeight = 1.28,
  maxWallHeight = 5.5,
  standingHeight = 1.8
): WallClimbProbeResult {
  out.found = false;

  const dirLen = Math.hypot(moveDir.x, moveDir.z);
  if (dirLen < 0.1) return out;

  _rayDir.set(moveDir.x / dirLen, 0, moveDir.z / dirLen);

  // Probe forward at pelvis and chest heights
  const probeHeights = [pelvisPos.y - 0.08, pelvisPos.y + 0.28, pelvisPos.y + 0.56];
  let bestWallHit = false;
  let wallDist = 0.72;
  let wallPointX = 0;
  let wallPointZ = 0;
  let wallNormalX = 0;
  let wallNormalZ = 1;

  for (let i = 0; i < probeHeights.length; i++) {
    _rayOrigin.set(pelvisPos.x, probeHeights[i], pelvisPos.z);
    if (world.raycast(_rayOrigin, _rayDir, wallDist, _hit)) {
      if (
        Math.abs(_hit.normal.y) < 0.35 &&
        _hit.collider.surfaceType !== 'ramp' &&
        _hit.collider.surfaceType !== 'stairs'
      ) {
        wallDist = _hit.dist;
        wallPointX = _hit.point.x;
        wallPointZ = _hit.point.z;
        wallNormalX = _hit.normal.x;
        wallNormalZ = _hit.normal.z;
        bestWallHit = true;
      }
    }
  }

  if (!bestWallHit) return out;

  const nLen = Math.hypot(wallNormalX, wallNormalZ);
  if (nLen < 1e-4) return out;
  wallNormalX /= nLen;
  wallNormalZ /= nLen;

  // Must be approaching the wall face
  const approachDot = _rayDir.x * wallNormalX + _rayDir.z * wallNormalZ;
  if (approachDot > -0.50) return out;

  // Verify lateral width of wall (>= 0.52m across at chest height) so narrow poles are skipped
  const rightX = -wallNormalZ;
  const rightZ = wallNormalX;
  _rayDir.set(-wallNormalX, 0, -wallNormalZ);
  for (const side of [-1, 1] as const) {
    _rayOrigin.set(
      wallPointX + wallNormalX * 0.45 + rightX * side * 0.26,
      pelvisPos.y + 0.30,
      wallPointZ + wallNormalZ * 0.45 + rightZ * side * 0.26
    );
    if (!world.raycast(_rayOrigin, _rayDir, 0.65, _hit)) return out;
    if (Math.abs(_hit.normal.y) >= 0.35 || _hit.dist > 0.55) return out;
  }

  // Trace upward along the wall face to find the top edge lip
  const maxProbeY = floorY + maxWallHeight + 0.45;
  let lipProbeY = pelvisPos.y + 0.25;
  let foundTopBreak = false;
  for (let y = pelvisPos.y + 0.25; y <= maxProbeY; y += 0.25) {
    _rayOrigin.set(
      wallPointX + wallNormalX * 0.45,
      y,
      wallPointZ + wallNormalZ * 0.45
    );
    const hit = world.raycast(_rayOrigin, _rayDir, 0.65, _hit);
    if (!hit || hit.dist > 0.56 || Math.abs(hit.normal.y) >= 0.38) {
      lipProbeY = y;
      foundTopBreak = true;
      break;
    }
  }
  if (!foundTopBreak) return out;

  // Probe top surface just behind the lip
  const topSampleX = wallPointX - wallNormalX * 0.16;
  const topSampleZ = wallPointZ - wallNormalZ * 0.16;
  _rayOrigin.set(topSampleX, lipProbeY + 0.22, topSampleZ);
  if (!world.raycast(_rayOrigin, _down, 0.65, _topHit)) {
    return out;
  }
  if (_topHit.collider.surfaceType === 'stairs' || _topHit.collider.surfaceType === 'ramp') {
    return out;
  }

  const heightDelta = _topHit.point.y - floorY;
  if (!isClimbableWallHeight(heightDelta, _topHit.normal.y, minHeight, maxWallHeight)) {
    return out;
  }
  // If already close enough to top for a direct single-step mantle, let probeClimbableLedge handle it
  if (_topHit.point.y - pelvisPos.y < 0.34) {
    return out;
  }

  // Require a solid walkable platform at least 0.72m deep behind the lip (reject thin barrier walls)
  const backSampleX = wallPointX - wallNormalX * 0.72;
  const backSampleZ = wallPointZ - wallNormalZ * 0.72;
  _rayOrigin.set(backSampleX, _topHit.point.y + 0.45, backSampleZ);
  if (!world.raycast(_rayOrigin, _down, 0.70, _hit)) {
    return out;
  }
  if (
    _hit.collider.surfaceType === 'stairs' ||
    _hit.collider.surfaceType === 'ramp' ||
    Math.abs(_hit.point.y - _topHit.point.y) > 0.14 ||
    _hit.normal.y < 0.86
  ) {
    return out;
  }

  // Ensure standing headroom above both the lip and landing zone
  _rayDir.set(0, 1, 0);
  _rayOrigin.set(topSampleX, _topHit.point.y + 0.08, topSampleZ);
  if (world.raycast(_rayOrigin, _rayDir, standingHeight - 0.08, _headHit)) {
    return out;
  }
  _rayOrigin.set(backSampleX, _topHit.point.y + 0.08, backSampleZ);
  if (world.raycast(_rayOrigin, _rayDir, standingHeight - 0.08, _headHit)) {
    return out;
  }

  out.found = true;
  out.wallPoint.set(wallPointX, pelvisPos.y, wallPointZ);
  out.wallNormal.set(wallNormalX, 0, wallNormalZ);
  out.ledgeLip.set(wallPointX, _topHit.point.y, wallPointZ);
  out.topY = _topHit.point.y;
  out.heightDelta = heightDelta;
  out.dist = wallDist;
  return out;
}

/**
 * Probes surrounding vertical walls at chest/shoulder height so hands brace and push off naturally
 * instead of clipping or leaning awkwardly into walls.
 */
export function probeWallContacts(
  world: CollisionWorld,
  chestPos: THREE.Vector3,
  fwd: THREE.Vector3,
  right: THREE.Vector3,
  moveDir: THREE.Vector3,
  moveMag: number,
  floorY: number,
  out: WallProbeResult
): WallProbeResult {
  out.left.active = false;
  out.left.dist = 99;
  out.left.pushStrength = 0;

  out.right.active = false;
  out.right.dist = 99;
  out.right.pushStrength = 0;

  out.frontBlocked = false;
  out.frontDist = 99;

  const probeY = chestPos.y + 0.02;
  const maxWallDist = 0.78;

  // Helper to test a ray and verify it is a real wall (not a flat floor/low step/ramp)
  const testWallRay = (dx: number, dz: number, sideHint: -1 | 0 | 1) => {
    const len = Math.hypot(dx, dz);
    if (len < 1e-4) return;
    _rayOrigin.set(chestPos.x, probeY, chestPos.z);
    _rayDir.set(dx / len, 0, dz / len);

    if (!world.raycast(_rayOrigin, _rayDir, maxWallDist, _hit)) return;
    if (Math.abs(_hit.normal.y) >= 0.38) return;
    if (_hit.collider.surfaceType === 'ramp') return;

    // Check obstacle height so low curbs don't trigger wall bracing
    const topHeight = _hit.collider.aabbMax.y - floorY;
    if (topHeight < 0.48) return;

    const normalDotMove = moveMag > 0.1 ? -(moveDir.x * _hit.normal.x + moveDir.z * _hit.normal.z) : 0;
    const proximity = THREE.MathUtils.clamp((maxWallDist - _hit.dist) / (maxWallDist - 0.30), 0, 1);
    const pushStrength = THREE.MathUtils.clamp(proximity * (0.55 + Math.max(0, normalDotMove) * 0.65), 0, 1);

    const lateralDot = _hit.point.x - chestPos.x;
    const lateralZ = _hit.point.z - chestPos.z;
    const rightProj = lateralDot * right.x + lateralZ * right.z;

    const assignToSide = (contact: WallHandContact) => {
      if (_hit.dist < contact.dist) {
        contact.active = true;
        contact.point.copy(_hit.point);
        contact.normal.copy(_hit.normal);
        contact.dist = _hit.dist;
        contact.pushStrength = pushStrength;
      }
    };

    if (sideHint === -1) {
      assignToSide(out.left);
    } else if (sideHint === 1) {
      assignToSide(out.right);
    } else {
      // Front ray: record front block and engage both hands symmetrically when bracing head-on
      if (_hit.dist < out.frontDist) {
        out.frontBlocked = true;
        out.frontDist = _hit.dist;
        out.frontNormal.copy(_hit.normal);
      }
      assignToSide(out.left);
      assignToSide(out.right);
    }
  };

  // Forward, front-left, front-right, left, right rays
  testWallRay(fwd.x, fwd.z, 0);
  testWallRay(fwd.x * 0.78 - right.x * 0.62, fwd.z * 0.78 - right.z * 0.62, -1);
  testWallRay(fwd.x * 0.78 + right.x * 0.62, fwd.z * 0.78 + right.z * 0.62, 1);
  testWallRay(-right.x, -right.z, -1);
  testWallRay(right.x, right.z, 1);

  return out;
}

export interface BeamProbeResult {
  onBeam: boolean;
  centerOffset: number; // lateral offset from beam center (+ = shifted right)
  beamWidth: number;
  floorY: number;
}

export interface DuckUnderProbeResult {
  shouldDuck: boolean;
  clearance: number;
}

export interface WallLeanProbeResult {
  found: boolean;
  wallPoint: THREE.Vector3;
  wallNormal: THREE.Vector3;
  dist: number;
  side: -1 | 0 | 1; // -1 left, 0 back, 1 right
}

export interface SeatProbeResult {
  found: boolean;
  seatPoint: THREE.Vector3;
  seatNormal: THREE.Vector3; // outward forward direction when seated
  seatY: number;
  floorY: number;
  dist: number;
}

const _sideRayDir = new THREE.Vector3();
const _upRayDir = new THREE.Vector3(0, 1, 0);

/**
 * Probes airborne character vicinity for a horizontal ledge lip within overhead arm reach
 * so falling or jumping characters can catch and hang onto a ledge (`ledge_catch` -> `ledge_hang`).
 */
export function probeLedgeCatch(
  world: CollisionWorld,
  pelvisPos: THREE.Vector3,
  chestPos: THREE.Vector3,
  fwd: THREE.Vector3,
  moveDir: THREE.Vector3,
  standingHeight: number,
  armReach: number,
  out: LedgeProbeResult
): LedgeProbeResult {
  out.found = false;
  const scale = standingHeight / 1.8;
  const dirX = moveDir.lengthSq() > 0.05 ? moveDir.x : fwd.x;
  const dirZ = moveDir.lengthSq() > 0.05 ? moveDir.z : fwd.z;
  const dLen = Math.hypot(dirX, dirZ);
  if (dLen < 1e-4) return out;
  _rayDir.set(dirX / dLen, 0, dirZ / dLen);

  // Probe wall face between pelvis and overhead reach
  const minProbeY = pelvisPos.y - 0.15 * scale;
  const maxProbeY = chestPos.y + armReach * 1.05;
  let wallHit = false;
  let wallDist = 0.72 * scale;
  let wallX = 0;
  let wallZ = 0;
  let normX = 0;
  let normZ = 1;

  for (let y = minProbeY; y <= maxProbeY; y += 0.22 * scale) {
    _rayOrigin.set(pelvisPos.x, y, pelvisPos.z);
    if (world.raycast(_rayOrigin, _rayDir, wallDist, _hit)) {
      if (Math.abs(_hit.normal.y) < 0.35 && _hit.collider.surfaceType !== 'ramp') {
        wallDist = _hit.dist;
        wallX = _hit.point.x;
        wallZ = _hit.point.z;
        normX = _hit.normal.x;
        normZ = _hit.normal.z;
        wallHit = true;
      }
    }
  }
  if (!wallHit) return out;

  const nLen = Math.hypot(normX, normZ);
  if (nLen < 1e-4) return out;
  normX /= nLen;
  normZ /= nLen;

  // Probe top lip just inside the wall face
  const sampleX = wallX - normX * 0.14 * scale;
  const sampleZ = wallZ - normZ * 0.14 * scale;
  _rayOrigin.set(sampleX, chestPos.y + armReach * 1.25, sampleZ);
  if (!world.raycast(_rayOrigin, _down, armReach * 1.45 + 0.65 * scale, _topHit)) return out;
  if (_topHit.normal.y < 0.85 || _topHit.collider.surfaceType === 'ramp') return out;

  const topY = _topHit.point.y;
  // Ledge lip must sit roughly between chest and overhead reach
  if (topY < pelvisPos.y + 0.22 * scale || topY > chestPos.y + armReach * 1.08) return out;

  // Ensure sufficient drop below lip to actually hang (not a flat floor!)
  _rayOrigin.set(wallX + normX * 0.32 * scale, topY - 0.05 * scale, wallZ + normZ * 0.32 * scale);
  const underHit = world.raycast(_rayOrigin, _down, 2.2 * scale, _hit);
  const underY = underHit ? underHit.point.y : topY - 2.2 * scale;
  if (topY - underY < 1.15 * scale) return out;

  // Ensure headroom above the lip so hands can grip
  _rayOrigin.set(sampleX, topY + 0.06, sampleZ);
  if (world.raycast(_rayOrigin, _upRayDir, 0.72 * scale, _headHit)) return out;

  out.found = true;
  out.ledgeLip.set(wallX, topY, wallZ);
  out.wallNormal.set(normX, 0, normZ);
  out.topY = topY;
  out.heightDelta = topY - underY;
  out.dist = wallDist;
  return out;
}

/**
 * Detects whether the character is standing on a narrow elevated beam (drop-off on both left and right sides).
 */
export function probeBeamBalance(
  world: CollisionWorld,
  pelvisPos: THREE.Vector3,
  right: THREE.Vector3,
  floorY: number,
  scale: number,
  out: BeamProbeResult
): BeamProbeResult {
  out.onBeam = false;
  out.centerOffset = 0;
  out.beamWidth = 0;
  out.floorY = floorY;
  if (floorY < 0.32 * scale) return out;

  const probeY = floorY + 0.25 * scale;
  let leftEdge = -1;
  let rightEdge = -1;
  const maxHalf = 0.46 * scale;

  for (let d = 0.08 * scale; d <= maxHalf; d += 0.07 * scale) {
    if (leftEdge < 0) {
      _rayOrigin.set(pelvisPos.x - right.x * d, probeY, pelvisPos.z - right.z * d);
      const h = world.raycast(_rayOrigin, _down, 0.90 * scale, _hit);
      if (!h || floorY - h.point.y > 0.32 * scale) leftEdge = d;
    }
    if (rightEdge < 0) {
      _rayOrigin.set(pelvisPos.x + right.x * d, probeY, pelvisPos.z + right.z * d);
      const h = world.raycast(_rayOrigin, _down, 0.90 * scale, _hit);
      if (!h || floorY - h.point.y > 0.32 * scale) rightEdge = d;
    }
    if (leftEdge >= 0 && rightEdge >= 0) break;
  }

  if (leftEdge > 0 && rightEdge > 0) {
    const width = leftEdge + rightEdge;
    if (width <= 0.78 * scale) {
      out.onBeam = true;
      out.beamWidth = width;
      // Positive centerOffset means character is shifted right relative to beam center
      out.centerOffset = (leftEdge - rightEdge) * 0.5;
    }
  }
  return out;
}

/**
 * Detects low overhead beams/lintels ahead while walking so the character automatically ducks (`duck_under`)
 * when clearance is between crouch floor and standing head height.
 */
export function probeDuckUnder(
  world: CollisionWorld,
  pelvisPos: THREE.Vector3,
  moveDir: THREE.Vector3,
  floorY: number,
  standingHeight: number,
  pelvisHeight: number,
  out: DuckUnderProbeResult
): DuckUnderProbeResult {
  out.shouldDuck = false;
  out.clearance = Infinity;
  if (floorY < -9 || moveDir.lengthSq() < 0.05) return out;

  const scale = standingHeight / 1.8;
  const dLen = Math.hypot(moveDir.x, moveDir.z);
  if (dLen < 1e-4) return out;
  const dx = moveDir.x / dLen;
  const dz = moveDir.z / dLen;

  let minClear = Infinity;
  for (let dist = 0.0; dist <= 0.85 * scale; dist += 0.22 * scale) {
    _rayOrigin.set(pelvisPos.x + dx * dist, floorY + 0.20 * scale, pelvisPos.z + dz * dist);
    const hit = world.raycast(_rayOrigin, _upRayDir, standingHeight + 0.15 * scale, _headHit);
    if (hit && hit.normal.y < -0.45) {
      const clear = hit.point.y - floorY;
      if (clear < minClear) minClear = clear;
    }
  }

  // Duck under applies when clearance is lower than standing head height yet still walkable while bent (above pelvis)
  if (minClear < standingHeight - 0.04 * scale && minClear >= pelvisHeight * 0.98) {
    out.shouldDuck = true;
    out.clearance = minClear;
  }
  return out;
}

/**
 * Probes behind and laterally from an idle character for a tall vertical wall to lean against (`wall_lean`).
 */
export function probeWallLean(
  world: CollisionWorld,
  chestPos: THREE.Vector3,
  fwd: THREE.Vector3,
  right: THREE.Vector3,
  floorY: number,
  scale: number,
  out: WallLeanProbeResult
): WallLeanProbeResult {
  out.found = false;
  out.dist = 99;
  out.side = 0;

  const dirs: Array<[number, number, -1 | 0 | 1]> = [
    [-fwd.x, -fwd.z, 0],
    [-right.x, -right.z, -1],
    [right.x, right.z, 1],
  ];

  const maxDist = 0.56 * scale;
  for (const [dx, dz, side] of dirs) {
    _rayOrigin.set(chestPos.x, chestPos.y - 0.04 * scale, chestPos.z);
    _sideRayDir.set(dx, 0, dz).normalize();
    if (world.raycast(_rayOrigin, _sideRayDir, maxDist, _hit)) {
      if (Math.abs(_hit.normal.y) < 0.28 && _hit.collider.surfaceType !== 'ramp') {
        const wallTop = _hit.collider.aabbMax.y - floorY;
        if (wallTop >= 1.25 * scale && _hit.dist < out.dist) {
          out.found = true;
          out.wallPoint.copy(_hit.point);
          out.wallNormal.copy(_hit.normal);
          out.dist = _hit.dist;
          out.side = side;
        }
      }
    }
  }
  return out;
}

/**
 * Probes near the character (behind, forward, or beside) for a flat seatable surface
 * between 0.26m and 0.68m above the floor (`sit` / `stand_up`).
 */
export function probeSeatableSurface(
  world: CollisionWorld,
  pelvisPos: THREE.Vector3,
  fwd: THREE.Vector3,
  right: THREE.Vector3,
  floorY: number,
  scale: number,
  out: SeatProbeResult
): SeatProbeResult {
  out.found = false;
  out.dist = 99;
  if (floorY < -9) return out;

  const minSeatH = 0.26 * scale;
  const maxSeatH = 0.68 * scale;

  // Check radial ring around character (preferring behind, then sides, then front)
  const candidates: Array<[number, number, number]> = [
    [-fwd.x, -fwd.z, 0.42 * scale],
    [-fwd.x, -fwd.z, 0.68 * scale],
    [fwd.x, fwd.z, 0.55 * scale],
    [-right.x, -right.z, 0.55 * scale],
    [right.x, right.z, 0.55 * scale],
  ];

  for (const [dx, dz, dist] of candidates) {
    const sx = pelvisPos.x + dx * dist;
    const sz = pelvisPos.z + dz * dist;
    _rayOrigin.set(sx, floorY + maxSeatH + 0.35 * scale, sz);
    const topHit = world.raycast(_rayOrigin, _down, maxSeatH + 0.45 * scale, _topHit);
    if (!topHit || topHit.normal.y < 0.90 || topHit.collider.surfaceType === 'ramp') continue;

    const h = topHit.point.y - floorY;
    if (h < minSeatH || h > maxSeatH) continue;

    // Ensure standing/sitting headroom above the seat
    _rayOrigin.set(sx, topHit.point.y + 0.05, sz);
    if (world.raycast(_rayOrigin, _upRayDir, 1.05 * scale, _headHit)) continue;

    // Determine outward edge direction (facing away from seat center toward character's floor)
    const dirToCharX = pelvisPos.x - sx;
    const dirToCharZ = pelvisPos.z - sz;
    const len = Math.hypot(dirToCharX, dirToCharZ);
    const outX = len > 0.05 ? dirToCharX / len : fwd.x;
    const outZ = len > 0.05 ? dirToCharZ / len : fwd.z;

    out.found = true;
    out.seatPoint.set(sx, topHit.point.y, sz);
    out.seatNormal.set(outX, 0, outZ);
    out.seatY = topHit.point.y;
    out.floorY = floorY;
    out.dist = dist;
    return out;
  }

  return out;
}
