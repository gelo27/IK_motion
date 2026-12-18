import * as THREE from 'three';
import { solveTwoBoneIK, ELBOW_LIMITS, KNEE_LIMITS } from '../math/ikSolver';
import { dampValue } from '../math/spring';
import type { RaycastHit } from '../types';
import type { CollisionWorld } from '../world/CollisionWorld';
import type { AnthropometryConfig } from './BiomechanicsConfig';

const _fwd = new THREE.Vector3();
const _right = new THREE.Vector3();
const _up = new THREE.Vector3(0, 1, 0);
const _down = new THREE.Vector3(0, -1, 0);
const _rayOrig = new THREE.Vector3();
const _rayDir = new THREE.Vector3();
const _handGoal = new THREE.Vector3();
const _elbowGoal = new THREE.Vector3();
const _pole = new THREE.Vector3();
const _rollSweepStart = new THREE.Vector3();
const _rollSweepEnd = new THREE.Vector3();
const _hit: RaycastHit = { dist: 0, point: new THREE.Vector3(), normal: new THREE.Vector3(), collider: null as never };

export interface VaultState {
  active: boolean;
  progress: number;
  duration: number;
  cooldown: number;
  handSide: -1 | 1;
  startPelvis: THREE.Vector3;
  railLip: THREE.Vector3;
  wallNormal: THREE.Vector3;
  railTopY: number;
  landingPos: THREE.Vector3;
  lHandSpot: THREE.Vector3;
  rHandSpot: THREE.Vector3;
  targetPelvisPos: THREE.Vector3;
  targetPelvisVel: THREE.Vector3;
  targetYaw: number;
}

export function createVaultState(): VaultState {
  return {
    active: false,
    progress: 0,
    duration: 0.64,
    cooldown: 0,
    handSide: 1,
    startPelvis: new THREE.Vector3(),
    railLip: new THREE.Vector3(),
    wallNormal: new THREE.Vector3(0, 0, 1),
    railTopY: 0,
    landingPos: new THREE.Vector3(),
    lHandSpot: new THREE.Vector3(),
    rHandSpot: new THREE.Vector3(),
    targetPelvisPos: new THREE.Vector3(),
    targetPelvisVel: new THREE.Vector3(),
    targetYaw: 0,
  };
}

export function beginVault(
  v: VaultState,
  pelvisPos: THREE.Vector3,
  lipPoint: THREE.Vector3,
  wallNormal: THREE.Vector3,
  topY: number,
  landingPoint: THREE.Vector3,
  approachSpeed: number,
  p: AnthropometryConfig
): void {
  const scale = p.footSoleOffset / 0.08;
  v.active = true;
  v.progress = 0;
  v.duration = THREE.MathUtils.clamp(0.72 - approachSpeed * 0.04, 0.52, 0.72);
  v.startPelvis.copy(pelvisPos);
  v.railLip.copy(lipPoint);
  v.wallNormal.copy(wallNormal);
  v.railTopY = topY;
  v.landingPos.set(landingPoint.x, landingPoint.y + p.standingPelvisHeight - 0.03 * scale, landingPoint.z);

  _fwd.set(-wallNormal.x, 0, -wallNormal.z).normalize();
  _right.set(_fwd.z, 0, -_fwd.x).normalize();
  v.targetYaw = Math.atan2(_fwd.x, _fwd.z);
  v.handSide = Math.random() > 0.5 ? 1 : -1;

  v.lHandSpot
    .set(lipPoint.x, topY + 0.05 * scale, lipPoint.z)
    .addScaledVector(_fwd, 0.12 * scale)
    .addScaledVector(_right, -p.shoulderHalfWidth * 0.92);
  v.rHandSpot
    .set(lipPoint.x, topY + 0.05 * scale, lipPoint.z)
    .addScaledVector(_fwd, 0.12 * scale)
    .addScaledVector(_right, p.shoulderHalfWidth * 0.92);

  v.targetPelvisPos.copy(pelvisPos);
  v.targetPelvisVel.set(0, 0, 0);
}

export function stepVaultPose(
  v: VaultState,
  dt: number,
  p: AnthropometryConfig,
  lShoulder: THREE.Vector3,
  rShoulder: THREE.Vector3,
  lHip: THREE.Vector3,
  rHip: THREE.Vector3,
  outChestOffset: THREE.Vector3,
  outHeadOffset: THREE.Vector3,
  outLElbow: THREE.Vector3,
  outLHand: THREE.Vector3,
  outRElbow: THREE.Vector3,
  outRHand: THREE.Vector3,
  outLFoot: THREE.Vector3,
  outLKnee: THREE.Vector3,
  outRFoot: THREE.Vector3,
  outRKnee: THREE.Vector3
): { completed: boolean; lHandContact: boolean; rHandContact: boolean } {
  const prevY = v.targetPelvisPos.y;
  const prevX = v.targetPelvisPos.x;
  const prevZ = v.targetPelvisPos.z;

  v.progress = Math.min(1, v.progress + dt / v.duration);
  const t = v.progress;
  const scale = p.footSoleOffset / 0.08;

  _fwd.set(-v.wallNormal.x, 0, -v.wallNormal.z).normalize();
  _right.set(_fwd.z, 0, -_fwd.x).normalize();

  // Parabolic pelvis trajectory over the rail with subtle lateral speed-vault kick
  const horizT = THREE.MathUtils.smoothstep(t, 0.06, 0.94);
  const arcLift = Math.sin(THREE.MathUtils.clamp((t - 0.12) / 0.76, 0, 1) * Math.PI);
  const peakPelvisY = v.railTopY + 0.42 * scale;
  const baseLineY = THREE.MathUtils.lerp(v.startPelvis.y, v.landingPos.y, horizT);
  const targetY = Math.max(baseLineY, THREE.MathUtils.lerp(baseLineY, peakPelvisY, arcLift));

  const sideSwing = Math.sin(THREE.MathUtils.clamp((t - 0.18) / 0.62, 0, 1) * Math.PI) * v.handSide * -0.18 * scale;
  const tx = THREE.MathUtils.lerp(v.startPelvis.x, v.landingPos.x, horizT) + _right.x * sideSwing;
  const tz = THREE.MathUtils.lerp(v.startPelvis.z, v.landingPos.z, horizT) + _right.z * sideSwing;
  v.targetPelvisPos.set(tx, targetY, tz);

  const invDt = 1 / Math.max(1e-4, dt);
  v.targetPelvisVel.set((tx - prevX) * invDt, (targetY - prevY) * invDt, (tz - prevZ) * invDt);

  // Athletic forward dive lean over hands, leveling at touchdown
  const lean = THREE.MathUtils.lerp(0.18, 0.85, Math.sin(THREE.MathUtils.clamp(t / 0.85, 0, 1) * Math.PI));
  outChestOffset
    .set(0, Math.cos(lean) * p.spineLen, 0)
    .addScaledVector(_fwd, Math.sin(lean) * p.spineLen);
  outHeadOffset
    .set(0, p.neckLen * 0.96, 0)
    .addScaledVector(_fwd, 0.08 * scale);

  const plantActive = t >= 0.14 && t <= 0.68;
  const reachT = THREE.MathUtils.smoothstep(t, 0, 0.22);
  const releaseT = THREE.MathUtils.smoothstep(t, 0.62, 0.90);

  const solveVaultArm = (
    shoulder: THREE.Vector3,
    spot: THREE.Vector3,
    side: -1 | 1,
    outElbow: THREE.Vector3,
    outHand: THREE.Vector3
  ) => {
    const restX = shoulder.x + _right.x * side * 0.14 * scale + _fwd.x * 0.10 * scale;
    const restY = shoulder.y - 0.36 * scale;
    const restZ = shoulder.z + _right.z * side * 0.14 * scale + _fwd.z * 0.10 * scale;
    if (t < 0.22) {
      _handGoal.set(
        THREE.MathUtils.lerp(restX, spot.x, reachT),
        THREE.MathUtils.lerp(restY, spot.y, reachT),
        THREE.MathUtils.lerp(restZ, spot.z, reachT)
      );
    } else if (t <= 0.62) {
      _handGoal.copy(spot);
    } else {
      _handGoal.set(
        THREE.MathUtils.lerp(spot.x, restX, releaseT),
        THREE.MathUtils.lerp(spot.y, restY, releaseT),
        THREE.MathUtils.lerp(spot.z, restZ, releaseT)
      );
    }
    _pole
      .copy(_right).multiplyScalar(side * 0.55)
      .addScaledVector(_fwd, -0.78)
      .addScaledVector(_up, -0.22)
      .normalize();
    solveTwoBoneIK(shoulder, _handGoal, _pole, p.upperArmLen, p.forearmLen, outElbow, outHand, 0.98, ELBOW_LIMITS);
  };

  solveVaultArm(lShoulder, v.lHandSpot, -1, outLElbow, outLHand);
  solveVaultArm(rShoulder, v.rHandSpot, 1, outRElbow, outRHand);

  // Legs tuck high & sweep laterally past the hand-vault pivot
  const tuck = Math.sin(THREE.MathUtils.clamp((t - 0.10) / 0.78, 0, 1) * Math.PI);
  const legSwingSide = -v.handSide * 0.28 * scale * tuck;
  const solveVaultLeg = (hip: THREE.Vector3, side: -1 | 1, outFoot: THREE.Vector3, outKnee: THREE.Vector3) => {
    const footLift = (0.48 + (side === -v.handSide ? 0.08 : 0)) * scale * tuck;
    const footFwd = THREE.MathUtils.lerp(-0.18, 0.22, t) * scale;
    _handGoal
      .copy(hip)
      .addScaledVector(_fwd, footFwd)
      .addScaledVector(_right, side * 0.04 * scale + legSwingSide);
    _handGoal.y = Math.max(
      v.railTopY + p.footSoleOffset + 0.08 * scale * tuck,
      hip.y - (p.thighLen + p.shinLen) * 0.88 + footLift
    );
    _pole
      .copy(_fwd).multiplyScalar(0.75)
      .addScaledVector(_right, (side * 0.25 - v.handSide * 0.45 * tuck))
      .addScaledVector(_up, 0.30 * tuck)
      .normalize();
    solveTwoBoneIK(hip, _handGoal, _pole, p.thighLen, p.shinLen, outKnee, outFoot, 0.992, KNEE_LIMITS);
  };

  solveVaultLeg(lHip, -1, outLFoot, outLKnee);
  solveVaultLeg(rHip, 1, outRFoot, outRKnee);

  if (t >= 1.0) {
    v.active = false;
    v.cooldown = 0.45;
  }
  return {
    completed: t >= 1.0,
    lHandContact: plantActive,
    rHandContact: plantActive,
  };
}

export type LedgeHangPhase = 'none' | 'catch' | 'hang' | 'shimmy' | 'drop';

export interface LedgeHangState {
  active: boolean;
  phase: LedgeHangPhase;
  timer: number;
  cooldown: number;
  lipPoint: THREE.Vector3;
  wallNormal: THREE.Vector3;
  topY: number;
  targetYaw: number;
  targetPelvisPos: THREE.Vector3;
  targetPelvisVel: THREE.Vector3;
  lHandPos: THREE.Vector3;
  rHandPos: THREE.Vector3;
  shimmyPhase: number;
  shimmyDir: number;
}

export function createLedgeHangState(): LedgeHangState {
  return {
    active: false,
    phase: 'none',
    timer: 0,
    cooldown: 0,
    lipPoint: new THREE.Vector3(),
    wallNormal: new THREE.Vector3(0, 0, 1),
    topY: 0,
    targetYaw: 0,
    targetPelvisPos: new THREE.Vector3(),
    targetPelvisVel: new THREE.Vector3(),
    lHandPos: new THREE.Vector3(),
    rHandPos: new THREE.Vector3(),
    shimmyPhase: 0,
    shimmyDir: 0,
  };
}

export function beginLedgeCatch(
  lh: LedgeHangState,
  lipPoint: THREE.Vector3,
  wallNormal: THREE.Vector3,
  topY: number,
  pelvisPos: THREE.Vector3,
  p: AnthropometryConfig,
  initialPhase: 'catch' | 'drop' = 'catch'
): void {
  const scale = p.footSoleOffset / 0.08;
  lh.active = true;
  lh.phase = initialPhase;
  lh.timer = 0;
  lh.lipPoint.copy(lipPoint);
  lh.wallNormal.copy(wallNormal).normalize();
  lh.topY = topY;

  _fwd.set(-lh.wallNormal.x, 0, -lh.wallNormal.z).normalize();
  _right.set(_fwd.z, 0, -_fwd.x).normalize();
  lh.targetYaw = Math.atan2(_fwd.x, _fwd.z);

  const armReach = p.upperArmLen + p.forearmLen;
  const hangPelvisY = topY - p.spineLen - armReach * 0.72;
  lh.targetPelvisPos
    .set(lipPoint.x, initialPhase === 'drop' ? topY - 0.15 * scale : Math.min(pelvisPos.y, hangPelvisY + 0.14 * scale), lipPoint.z)
    .addScaledVector(lh.wallNormal, 0.30 * scale);
  lh.targetPelvisVel.set(0, 0, 0);

  lh.lHandPos.set(lipPoint.x, topY + 0.03 * scale, lipPoint.z).addScaledVector(_right, -p.shoulderHalfWidth);
  lh.rHandPos.set(lipPoint.x, topY + 0.03 * scale, lipPoint.z).addScaledVector(_right, p.shoulderHalfWidth);
  lh.shimmyPhase = 0;
  lh.shimmyDir = 0;
}

export function stepLedgeHang(
  lh: LedgeHangState,
  dt: number,
  world: CollisionWorld,
  p: AnthropometryConfig,
  vertIn: number,
  latIn: number,
  lShoulder: THREE.Vector3,
  rShoulder: THREE.Vector3,
  lHip: THREE.Vector3,
  rHip: THREE.Vector3,
  outChestOffset: THREE.Vector3,
  outHeadOffset: THREE.Vector3,
  outLElbow: THREE.Vector3,
  outLHand: THREE.Vector3,
  outRElbow: THREE.Vector3,
  outRHand: THREE.Vector3,
  outLFoot: THREE.Vector3,
  outLKnee: THREE.Vector3,
  outRFoot: THREE.Vector3,
  outRKnee: THREE.Vector3
): { requestMantle: boolean; released: boolean } {
  const scale = p.footSoleOffset / 0.08;
  const armReach = p.upperArmLen + p.forearmLen;
  lh.timer += dt;

  _fwd.set(-lh.wallNormal.x, 0, -lh.wallNormal.z).normalize();
  _right.set(_fwd.z, 0, -_fwd.x).normalize();

  if (lh.phase === 'catch' && lh.timer >= 0.24) {
    lh.phase = 'hang';
    lh.timer = 0;
  }

  if (lh.phase === 'drop') {
    // Controlled drop down from ledge: smoothly lower or push away before releasing
    const pushOut = lh.timer < 0.28;
    const desiredY = lh.topY - p.spineLen - armReach * 0.74 - lh.timer * 0.9 * scale;
    const desiredX = lh.lipPoint.x + lh.wallNormal.x * (0.34 + lh.timer * 0.55) * scale;
    const desiredZ = lh.lipPoint.z + lh.wallNormal.z * (0.34 + lh.timer * 0.55) * scale;
    const prevX = lh.targetPelvisPos.x;
    const prevY = lh.targetPelvisPos.y;
    const prevZ = lh.targetPelvisPos.z;
    lh.targetPelvisPos.set(
      dampValue(prevX, desiredX, 14, dt),
      dampValue(prevY, desiredY, 14, dt),
      dampValue(prevZ, desiredZ, 14, dt)
    );
    const invDt = 1 / Math.max(1e-4, dt);
    lh.targetPelvisVel.set((lh.targetPelvisPos.x - prevX) * invDt, (lh.targetPelvisPos.y - prevY) * invDt, (lh.targetPelvisPos.z - prevZ) * invDt);
    outChestOffset.set(0, p.spineLen * 0.96, 0).addScaledVector(_fwd, 0.06 * scale);
    outHeadOffset.set(0, p.neckLen, 0);

    // Hands lower from lip then release
    const releaseMix = THREE.MathUtils.smoothstep(lh.timer, 0.14, 0.32);
    const solveDropArm = (shoulder: THREE.Vector3, spot: THREE.Vector3, side: -1 | 1, outE: THREE.Vector3, outH: THREE.Vector3) => {
      _handGoal.copy(spot).lerp(_elbowGoal.copy(shoulder).addScaledVector(_right, side * 0.16 * scale).addScaledVector(_up, -0.35 * scale), releaseMix);
      _pole.copy(lh.wallNormal).multiplyScalar(0.55).addScaledVector(_right, side * 0.45).addScaledVector(_up, -0.6).normalize();
      solveTwoBoneIK(shoulder, _handGoal, _pole, p.upperArmLen, p.forearmLen, outE, outH, 0.98, ELBOW_LIMITS);
    };
    solveDropArm(lShoulder, lh.lHandPos, -1, outLElbow, outLHand);
    solveDropArm(rShoulder, lh.rHandPos, 1, outRElbow, outRHand);

    const solveDropLeg = (hip: THREE.Vector3, side: -1 | 1, outF: THREE.Vector3, outK: THREE.Vector3) => {
      _handGoal.copy(hip).addScaledVector(_up, -(p.thighLen + p.shinLen) * 0.88).addScaledVector(_fwd, 0.06 * scale);
      _pole.copy(_fwd).addScaledVector(_right, side * 0.15).normalize();
      solveTwoBoneIK(hip, _handGoal, _pole, p.thighLen, p.shinLen, outK, outF, 0.99, KNEE_LIMITS);
    };
    solveDropLeg(lHip, -1, outLFoot, outLKnee);
    solveDropLeg(rHip, 1, outRFoot, outRKnee);

    if (!pushOut && lh.timer >= 0.34) {
      lh.active = false;
      lh.phase = 'none';
      lh.cooldown = 0.50;
      return { requestMantle: false, released: true };
    }
    return { requestMantle: false, released: false };
  }

  // Pull-up onto ledge when pressing forward
  if (lh.phase !== 'catch' && vertIn > 0.38 && lh.timer > 0.18) {
    return { requestMantle: true, released: false };
  }
  // Controlled release when pressing back
  if (lh.phase !== 'catch' && vertIn < -0.45 && lh.timer > 0.18) {
    lh.phase = 'drop';
    lh.timer = 0;
    return { requestMantle: false, released: false };
  }

  // Lateral shimmy along the ledge lip
  let shimmySpeed = 0;
  if (lh.phase !== 'catch' && Math.abs(latIn) > 0.22) {
    const dir = Math.sign(latIn);
    _rayOrig
      .set(lh.lipPoint.x + _right.x * dir * 0.42 * scale + lh.wallNormal.x * 0.30, lh.topY - 0.12 * scale, lh.lipPoint.z + _right.z * dir * 0.42 * scale + lh.wallNormal.z * 0.30);
    const contWall = world.raycast(_rayOrig, _fwd, 0.72, _hit);
    _rayOrig.set(lh.lipPoint.x + _right.x * dir * 0.42 * scale - lh.wallNormal.x * 0.12, lh.topY + 0.25, lh.lipPoint.z + _right.z * dir * 0.42 * scale - lh.wallNormal.z * 0.12);
    const contTop = world.raycast(_rayOrig, _down, 0.45, _hit);
    if (contWall && contTop && Math.abs(contTop.point.y - lh.topY) < 0.10 * scale) {
      shimmySpeed = latIn * 0.82 * scale;
      lh.phase = 'shimmy';
      lh.shimmyDir = dir;
      lh.shimmyPhase = (lh.shimmyPhase + dt * Math.abs(shimmySpeed) * 2.4) % 1;
    } else {
      lh.phase = 'hang';
      lh.shimmyDir = 0;
    }
  } else if (lh.phase !== 'catch') {
    lh.phase = 'hang';
    lh.shimmyDir = 0;
  }

  if (Math.abs(shimmySpeed) > 0.01) {
    lh.lipPoint.addScaledVector(_right, shimmySpeed * dt);
  }

  const hangPelvisY = lh.topY - p.spineLen - armReach * 0.70;
  const hangStandOff = 0.29 * scale;
  const swayY = lh.phase === 'shimmy' ? Math.sin(lh.shimmyPhase * Math.PI * 2) * 0.025 * scale : 0;
  const prevX = lh.targetPelvisPos.x;
  const prevY = lh.targetPelvisPos.y;
  const prevZ = lh.targetPelvisPos.z;
  lh.targetPelvisPos.x = dampValue(prevX, lh.lipPoint.x + lh.wallNormal.x * hangStandOff, 16, dt);
  lh.targetPelvisPos.z = dampValue(prevZ, lh.lipPoint.z + lh.wallNormal.z * hangStandOff, 16, dt);
  lh.targetPelvisPos.y = dampValue(prevY, hangPelvisY + swayY, 15, dt);
  const invDt = 1 / Math.max(1e-4, dt);
  lh.targetPelvisVel.set((lh.targetPelvisPos.x - prevX) * invDt, (lh.targetPelvisPos.y - prevY) * invDt, (lh.targetPelvisPos.z - prevZ) * invDt);

  outChestOffset.set(0, p.spineLen * 0.96, 0).addScaledVector(_fwd, 0.07 * scale);
  outHeadOffset.set(0, p.neckLen * 0.96, 0).addScaledVector(_fwd, 0.04 * scale);

  // Hand-over-hand shimmy arc on the ledge lip
  const lLift = lh.phase === 'shimmy' ? Math.max(0, Math.sin(lh.shimmyPhase * Math.PI * 2)) * 0.06 * scale : 0;
  const rLift = lh.phase === 'shimmy' ? Math.max(0, -Math.sin(lh.shimmyPhase * Math.PI * 2)) * 0.06 * scale : 0;
  const lReachLat = lh.phase === 'shimmy' ? Math.sin(lh.shimmyPhase * Math.PI * 2) * 0.06 * lh.shimmyDir * scale : 0;
  const rReachLat = lh.phase === 'shimmy' ? -Math.sin(lh.shimmyPhase * Math.PI * 2) * 0.06 * lh.shimmyDir * scale : 0;

  lh.lHandPos
    .set(lh.lipPoint.x, lh.topY + 0.035 * scale + lLift, lh.lipPoint.z)
    .addScaledVector(_right, -p.shoulderHalfWidth + lReachLat)
    .addScaledVector(_fwd, 0.04 * scale);
  lh.rHandPos
    .set(lh.lipPoint.x, lh.topY + 0.035 * scale + rLift, lh.lipPoint.z)
    .addScaledVector(_right, p.shoulderHalfWidth + rReachLat)
    .addScaledVector(_fwd, 0.04 * scale);

  const solveHangArm = (shoulder: THREE.Vector3, spot: THREE.Vector3, side: -1 | 1, outE: THREE.Vector3, outH: THREE.Vector3) => {
    _pole.copy(lh.wallNormal).multiplyScalar(0.55).addScaledVector(_right, side * 0.55).addScaledVector(_up, -0.55).normalize();
    solveTwoBoneIK(shoulder, spot, _pole, p.upperArmLen, p.forearmLen, outE, outH, 0.992, ELBOW_LIMITS);
  };
  solveHangArm(lShoulder, lh.lHandPos, -1, outLElbow, outLHand);
  solveHangArm(rShoulder, lh.rHandPos, 1, outRElbow, outRHand);

  // Feet brace gently against the wall face below pelvis
  const legBraceY = lh.targetPelvisPos.y - (p.thighLen + p.shinLen) * 0.72;
  const legSway = lh.phase === 'shimmy' ? Math.cos(lh.shimmyPhase * Math.PI * 2) * 0.05 * scale : 0;
  const solveHangLeg = (hip: THREE.Vector3, side: -1 | 1, yOff: number, outF: THREE.Vector3, outK: THREE.Vector3) => {
    _handGoal
      .set(lh.lipPoint.x, legBraceY + yOff, lh.lipPoint.z)
      .addScaledVector(lh.wallNormal, 0.14 * scale)
      .addScaledVector(_right, side * p.hipHalfWidth + legSway);
    _pole.copy(_fwd).multiplyScalar(0.75).addScaledVector(_right, side * 0.35).normalize();
    solveTwoBoneIK(hip, _handGoal, _pole, p.thighLen, p.shinLen, outK, outF, 0.985, KNEE_LIMITS);
  };
  solveHangLeg(lHip, -1, 0.05 * scale, outLFoot, outLKnee);
  solveHangLeg(rHip, 1, -0.05 * scale, outRFoot, outRKnee);

  return { requestMantle: false, released: false };
}

export type SitPhase = 'none' | 'sitting_down' | 'seated' | 'standing_up';

export interface SitState {
  phase: SitPhase;
  progress: number;
  seatPoint: THREE.Vector3;
  seatNormal: THREE.Vector3;
  seatY: number;
  floorY: number;
  targetYaw: number;
  startPelvis: THREE.Vector3;
  targetPelvisPos: THREE.Vector3;
  targetPelvisVel: THREE.Vector3;
  lFootSpot: THREE.Vector3;
  rFootSpot: THREE.Vector3;
}

export function createSitState(): SitState {
  return {
    phase: 'none',
    progress: 0,
    seatPoint: new THREE.Vector3(),
    seatNormal: new THREE.Vector3(0, 0, 1),
    seatY: 0,
    floorY: 0,
    targetYaw: 0,
    startPelvis: new THREE.Vector3(),
    targetPelvisPos: new THREE.Vector3(),
    targetPelvisVel: new THREE.Vector3(),
    lFootSpot: new THREE.Vector3(),
    rFootSpot: new THREE.Vector3(),
  };
}

export function beginSit(
  s: SitState,
  pelvisPos: THREE.Vector3,
  seatPoint: THREE.Vector3,
  seatNormal: THREE.Vector3,
  seatY: number,
  floorY: number,
  p: AnthropometryConfig
): void {
  const scale = p.footSoleOffset / 0.08;
  s.phase = 'sitting_down';
  s.progress = 0;
  s.seatPoint.copy(seatPoint);
  s.seatNormal.copy(seatNormal).normalize();
  s.seatY = seatY;
  s.floorY = floorY;
  s.targetYaw = Math.atan2(s.seatNormal.x, s.seatNormal.z);
  s.startPelvis.copy(pelvisPos);
  s.targetPelvisPos.copy(pelvisPos);
  s.targetPelvisVel.set(0, 0, 0);

  _fwd.copy(s.seatNormal);
  _right.set(_fwd.z, 0, -_fwd.x).normalize();

  const footFwd = Math.max(0.24, (p.shinLen - Math.max(0, seatY - floorY) * 0.25)) + 0.14 * scale;
  s.lFootSpot
    .set(seatPoint.x, floorY + p.footSoleOffset, seatPoint.z)
    .addScaledVector(_fwd, footFwd)
    .addScaledVector(_right, -p.hipHalfWidth * 1.05);
  s.rFootSpot
    .set(seatPoint.x, floorY + p.footSoleOffset, seatPoint.z)
    .addScaledVector(_fwd, footFwd)
    .addScaledVector(_right, p.hipHalfWidth * 1.05);
}

export function beginStandUp(s: SitState, pelvisPos: THREE.Vector3): void {
  if (s.phase === 'sitting_down' || s.phase === 'seated') {
    s.phase = 'standing_up';
    s.progress = 0;
    s.startPelvis.copy(pelvisPos);
  }
}

export function stepSitPose(
  s: SitState,
  dt: number,
  p: AnthropometryConfig,
  lShoulder: THREE.Vector3,
  rShoulder: THREE.Vector3,
  lHip: THREE.Vector3,
  rHip: THREE.Vector3,
  outChestOffset: THREE.Vector3,
  outHeadOffset: THREE.Vector3,
  outLElbow: THREE.Vector3,
  outLHand: THREE.Vector3,
  outRElbow: THREE.Vector3,
  outRHand: THREE.Vector3,
  outLFoot: THREE.Vector3,
  outLKnee: THREE.Vector3,
  outRFoot: THREE.Vector3,
  outRKnee: THREE.Vector3
): { finishedStand: boolean } {
  const scale = p.footSoleOffset / 0.08;
  _fwd.copy(s.seatNormal);
  _right.set(_fwd.z, 0, -_fwd.x).normalize();

  const seatedPelvisY = s.seatY + 0.135 * scale;
  const standPelvisY = s.floorY + p.standingPelvisHeight;
  const standCenterX = (s.lFootSpot.x + s.rFootSpot.x) * 0.5;
  const standCenterZ = (s.lFootSpot.z + s.rFootSpot.z) * 0.5;

  const prevX = s.targetPelvisPos.x;
  const prevY = s.targetPelvisPos.y;
  const prevZ = s.targetPelvisPos.z;

  let leanAngle = 0.08;
  let sitWeight = 1;

  if (s.phase === 'sitting_down') {
    s.progress = Math.min(1, s.progress + dt / 0.55);
    const u = THREE.MathUtils.smoothstep(s.progress, 0, 1);
    s.targetPelvisPos.set(
      THREE.MathUtils.lerp(s.startPelvis.x, s.seatPoint.x, u),
      THREE.MathUtils.lerp(s.startPelvis.y, seatedPelvisY, u),
      THREE.MathUtils.lerp(s.startPelvis.z, s.seatPoint.z, u)
    );
    leanAngle = Math.sin(u * Math.PI) * 0.34 - 0.04 * u;
    sitWeight = u;
    if (s.progress >= 1) {
      s.phase = 'seated';
      s.progress = 0;
    }
  } else if (s.phase === 'seated') {
    s.targetPelvisPos.set(s.seatPoint.x, seatedPelvisY, s.seatPoint.z);
    leanAngle = -0.05;
    sitWeight = 1;
  } else if (s.phase === 'standing_up') {
    s.progress = Math.min(1, s.progress + dt / 0.52);
    const u = THREE.MathUtils.smoothstep(s.progress, 0, 1);
    const rise = THREE.MathUtils.smoothstep(s.progress, 0.18, 0.96);
    const fwdShift = THREE.MathUtils.smoothstep(s.progress, 0.0, 0.65);
    s.targetPelvisPos.set(
      THREE.MathUtils.lerp(s.seatPoint.x, standCenterX, fwdShift),
      THREE.MathUtils.lerp(seatedPelvisY, standPelvisY, rise),
      THREE.MathUtils.lerp(s.seatPoint.z, standCenterZ, fwdShift)
    );
    // Natural sit-to-stand: pitch torso forward over feet before extending knees
    leanAngle = Math.sin(Math.min(1, s.progress * 1.15) * Math.PI) * 0.52;
    sitWeight = 1 - rise;
    if (s.progress >= 1) {
      s.phase = 'none';
      return { finishedStand: true };
    }
  }

  const invDt = 1 / Math.max(1e-4, dt);
  s.targetPelvisVel.set(
    (s.targetPelvisPos.x - prevX) * invDt,
    (s.targetPelvisPos.y - prevY) * invDt,
    (s.targetPelvisPos.z - prevZ) * invDt
  );

  outChestOffset
    .set(0, Math.cos(leanAngle) * p.spineLen, 0)
    .addScaledVector(_fwd, Math.sin(leanAngle) * p.spineLen);
  outHeadOffset
    .set(0, p.neckLen, 0)
    .addScaledVector(_fwd, 0.03 * scale);

  // Arms rest comfortably on thighs/seat edge while sitting, or push forward during stand-up
  const solveSitArm = (shoulder: THREE.Vector3, side: -1 | 1, outE: THREE.Vector3, outH: THREE.Vector3) => {
    const thighRest = _handGoal
      .copy(s.targetPelvisPos)
      .addScaledVector(_fwd, (0.28 + (s.phase === 'standing_up' ? 0.12 : 0)) * scale)
      .addScaledVector(_right, side * (p.hipHalfWidth + 0.07 * scale));
    thighRest.y = s.targetPelvisPos.y + 0.06 * scale * sitWeight + (shoulder.y - 0.35 * scale) * (1 - sitWeight);
    _pole.copy(_fwd).multiplyScalar(-0.45).addScaledVector(_right, side * 0.65).addScaledVector(_up, -0.55).normalize();
    solveTwoBoneIK(shoulder, thighRest, _pole, p.upperArmLen, p.forearmLen, outE, outH, 0.985, ELBOW_LIMITS);
  };
  solveSitArm(lShoulder, -1, outLElbow, outLHand);
  solveSitArm(rShoulder, 1, outRElbow, outRHand);

  // Feet stay planted on the floor while knees flex adaptively to seatY - floorY
  const solveSitLeg = (hip: THREE.Vector3, footSpot: THREE.Vector3, side: -1 | 1, outF: THREE.Vector3, outK: THREE.Vector3) => {
    _pole.copy(_fwd).multiplyScalar(0.90).addScaledVector(_right, side * 0.16).normalize();
    solveTwoBoneIK(hip, footSpot, _pole, p.thighLen, p.shinLen, outK, outF, 0.992, KNEE_LIMITS);
  };
  solveSitLeg(lHip, s.lFootSpot, -1, outLFoot, outLKnee);
  solveSitLeg(rHip, s.rFootSpot, 1, outRFoot, outRKnee);

  return { finishedStand: false };
}

export interface HeavyLiftState {
  active: boolean;
  progress: number;
  duration: number;
  crateMassKg: number;
  crateHalf: number;
  cratePos: THREE.Vector3;
  targetPelvisPos: THREE.Vector3;
  targetYaw: number;
}

export function createHeavyLiftState(): HeavyLiftState {
  return {
    active: false,
    progress: 0,
    duration: 0.54,
    crateMassKg: 0,
    crateHalf: 0.25,
    cratePos: new THREE.Vector3(),
    targetPelvisPos: new THREE.Vector3(),
    targetYaw: 0,
  };
}

export interface RollState {
  active: boolean;
  progress: number;
  duration: number;
  cooldown: number;
  floorY: number;
  dir: THREE.Vector3;
  targetYaw: number;
  initialHorizSpeed: number;
  retainedSpeed: number;
  exitSpeed: number;
  entryHeight: number;
  currentHorizSpeed: number;
  impactSpeed: number;
  shoulderSide: -1 | 1;
  targetPelvisPos: THREE.Vector3;
  targetPelvisVel: THREE.Vector3;
  lFootSpot: THREE.Vector3;
  rFootSpot: THREE.Vector3;
}

export function createRollState(): RollState {
  return {
    active: false,
    progress: 0,
    duration: 0.68,
    cooldown: 0,
    floorY: 0,
    dir: new THREE.Vector3(0, 0, 1),
    targetYaw: 0,
    initialHorizSpeed: 0,
    retainedSpeed: 0,
    exitSpeed: 0,
    entryHeight: 0,
    currentHorizSpeed: 0,
    impactSpeed: 0,
    shoulderSide: 1,
    targetPelvisPos: new THREE.Vector3(),
    targetPelvisVel: new THREE.Vector3(),
    lFootSpot: new THREE.Vector3(),
    rFootSpot: new THREE.Vector3(),
  };
}

export function beginRoll(
  r: RollState,
  pelvisPos: THREE.Vector3,
  rollDir: THREE.Vector3,
  floorY: number,
  impactSpeed: number,
  horizSpeed: number,
  p: AnthropometryConfig
): void {
  const scale = p.footSoleOffset / 0.08;
  r.active = true;
  r.progress = 0;
  r.duration = THREE.MathUtils.clamp(0.62 + impactSpeed * 0.012, 0.64, 0.78);
  r.floorY = floorY;
  r.impactSpeed = impactSpeed;
  r.dir.set(rollDir.x, 0, rollDir.z);
  if (r.dir.lengthSq() < 1e-4) r.dir.set(0, 0, 1);
  else r.dir.normalize();
  r.targetYaw = Math.atan2(r.dir.x, r.dir.z);
  r.shoulderSide = 1;

  // Convert vertical drop energy into forward shoulder-roll momentum that exponentially decays
  const absorbedFromFall = impactSpeed * 0.36;
  r.initialHorizSpeed = THREE.MathUtils.clamp(Math.max(horizSpeed * 0.90, absorbedFromFall), 3.1, 5.9) * scale;
  r.currentHorizSpeed = r.initialHorizSpeed;
  r.retainedSpeed = THREE.MathUtils.clamp(0.85 + horizSpeed * 0.20, 0.90, 1.90) * scale;
  r.exitSpeed = 0;
  r.entryHeight = Math.max(floorY + 0.47 * scale, Math.min(pelvisPos.y, floorY + p.standingPelvisHeight));

  r.targetPelvisPos.set(
    pelvisPos.x,
    r.entryHeight,
    pelvisPos.z
  );
  r.targetPelvisVel.set(r.dir.x * r.initialHorizSpeed, -Math.min(2.2, impactSpeed * 0.18), r.dir.z * r.initialHorizSpeed);
}

/** Guard the actual rolling/coasting footprint against obstacles and unsupported floor. */
export function canAdvanceLandingRoll(
  world: CollisionWorld, position: THREE.Vector3, dir: THREE.Vector3,
  floorY: number, distance: number, scale: number, upright: boolean,
): boolean {
  _rollSweepStart.set(position.x, floorY + 0.29 * scale, position.z);
  _rollSweepEnd.copy(_rollSweepStart).addScaledVector(dir, distance);
  if (world.capsuleBlocked(_rollSweepStart, _rollSweepEnd, 0.30 * scale, floorY + 0.055 * scale)) return false;
  if (upright) {
    _rollSweepStart.y = _rollSweepEnd.y = floorY + 1.08 * scale;
    if (world.capsuleBlocked(_rollSweepStart, _rollSweepEnd, 0.26 * scale, floorY + 0.055 * scale)) return false;
  }
  _rollSweepEnd.set(position.x, floorY + 0.5 * scale, position.z).addScaledVector(dir, distance + 0.10 * scale);
  const support = world.raycast(_rollSweepEnd, _down, 0.72 * scale, _hit);
  return !!support && support.normal.y > 0.65 &&
    support.point.y >= floorY - 0.20 * scale && support.point.y <= floorY + 0.15 * scale;
}

const _rollBodyUp = new THREE.Vector3();
const _rollBodyForward = new THREE.Vector3();
const _rollTuck = new THREE.Vector3();

export function stepRollPose(
  r: RollState,
  dt: number,
  world: CollisionWorld,
  p: AnthropometryConfig,
  lShoulder: THREE.Vector3,
  rShoulder: THREE.Vector3,
  lHip: THREE.Vector3,
  rHip: THREE.Vector3,
  outChestOffset: THREE.Vector3,
  outHeadOffset: THREE.Vector3,
  outLElbow: THREE.Vector3,
  outLHand: THREE.Vector3,
  outRElbow: THREE.Vector3,
  outRHand: THREE.Vector3,
  outLFoot: THREE.Vector3,
  outLKnee: THREE.Vector3,
  outRFoot: THREE.Vector3,
  outRKnee: THREE.Vector3
): { completed: boolean; lHandContact: boolean; rHandContact: boolean } {
  const scale = p.footSoleOffset / 0.08;
  const prevX = r.targetPelvisPos.x;
  const prevY = r.targetPelvisPos.y;
  const prevZ = r.targetPelvisPos.z;

  r.progress = Math.min(1, r.progress + dt / r.duration);
  const t = r.progress;

  _fwd.copy(r.dir);
  _right.set(_fwd.z, 0, -_fwd.x).normalize();

  // Dissipate the impact without decaying all the way to a standstill.
  // A normalized exponential has precisely the retained speed at the handoff.
  const tail = Math.exp(-2.5);
  const factor = (Math.exp(-2.5 * t) - tail) / (1 - tail);
  const wantedSpeed = THREE.MathUtils.lerp(r.retainedSpeed, r.initialHorizSpeed, factor);
  const canAdvance = canAdvanceLandingRoll(world, r.targetPelvisPos, _fwd, r.floorY, wantedSpeed * dt, scale, t > 0.72);
  const advanceDist = canAdvance ? wantedSpeed * dt : 0;
  r.currentHorizSpeed = advanceDist / Math.max(dt, 1e-4);

  const nextX = r.targetPelvisPos.x + _fwd.x * advanceDist;
  const nextZ = r.targetPelvisPos.z + _fwd.z * advanceDist;

  // Keep floor height synced with terrain beneath the roll path
  _rayOrig.set(nextX, r.targetPelvisPos.y + 0.85 * scale, nextZ);
  const floorHit = world.raycast(_rayOrig, _down, 2.2 * scale, _hit);
  if (floorHit && floorHit.normal.y > 0.65) {
    r.floorY = dampValue(r.floorY, floorHit.point.y, 18, dt);
  }

  // Pelvis height trajectory: cushion drop -> low compact tuck -> athletic stand rise
  const standY = r.floorY + p.standingPelvisHeight * 0.96;
  const tuckY = r.floorY + 0.36 * scale;
  let targetPelvisY: number;
  if (t < 0.22) {
    const u = THREE.MathUtils.smoothstep(t, 0, 0.22);
    targetPelvisY = THREE.MathUtils.lerp(r.entryHeight, tuckY, u);
  } else if (t < 0.66) {
    const midRoll = Math.sin(((t - 0.22) / 0.44) * Math.PI);
    targetPelvisY = tuckY + 0.05 * scale * midRoll;
  } else {
    const riseU = THREE.MathUtils.smoothstep(t, 0.66, 1.0);
    targetPelvisY = THREE.MathUtils.lerp(tuckY, standY, riseU);
  }

  // One continuous rotation in the roll plane, with only a small diagonal
  // shoulder bias. The legs, arms and spine use that same moving frame.
  const pitch = 0.10 + Math.PI * 2 * THREE.MathUtils.smoothstep(t, 0.02, 0.86);
  _rollBodyUp.copy(_up).multiplyScalar(Math.cos(pitch)).addScaledVector(_fwd, Math.sin(pitch));
  _rollBodyForward.copy(_fwd).multiplyScalar(Math.cos(pitch)).addScaledVector(_up, -Math.sin(pitch));

  const tuckEnvelope = Math.sin(THREE.MathUtils.clamp((t - 0.10) / 0.66, 0, 1) * Math.PI);
  const latShoulderTilt = r.shoulderSide * 0.055 * scale * tuckEnvelope;
  outChestOffset
    .set(0, Math.cos(pitch) * p.spineLen, 0)
    .addScaledVector(_fwd, Math.sin(pitch) * p.spineLen)
    .addScaledVector(_right, latShoulderTilt)
    .setLength(p.spineLen);

  // Head tucks diagonally away from leading shoulder while staying clear of the ground plane
  const headPitch = pitch + 0.50 * tuckEnvelope;
  outHeadOffset
    .set(0, Math.cos(headPitch) * p.neckLen, 0)
    .addScaledVector(_fwd, Math.sin(headPitch) * p.neckLen)
    .addScaledVector(_right, -r.shoulderSide * 0.03 * scale * tuckEnvelope)
    .setLength(p.neckLen);
  // Raise the rolling body when inverted instead of telescoping the neck
  // or letting the collision solver repeatedly push its head out of the floor.
  targetPelvisY = Math.max(targetPelvisY,
    r.floorY + 0.17 * scale - outChestOffset.y,
    r.floorY + 0.21 * scale - outChestOffset.y - outHeadOffset.y);
  r.targetPelvisPos.set(nextX, targetPelvisY, nextZ);
  const invDt = 1 / Math.max(1e-4, dt);
  r.targetPelvisVel.set((nextX - prevX) * invDt, (targetPelvisY - prevY) * invDt, (nextZ - prevZ) * invDt);

  // Arms: diagonal breakfall slap at entry (0..0.28) -> tight tuck -> forward balance uncoil
  const slapBlend = t < 0.28 ? Math.sin((t / 0.28) * Math.PI) : 0;
  const solveRollArm = (shoulder: THREE.Vector3, side: -1 | 1, outElbow: THREE.Vector3, outHand: THREE.Vector3) => {
    const reachGroundX = r.targetPelvisPos.x + _fwd.x * (0.44 + (side === r.shoulderSide ? 0.08 : -0.06)) * scale + _right.x * side * (p.shoulderHalfWidth + 0.08 * scale);
    const reachGroundZ = r.targetPelvisPos.z + _fwd.z * (0.44 + (side === r.shoulderSide ? 0.08 : -0.06)) * scale + _right.z * side * (p.shoulderHalfWidth + 0.08 * scale);
    const reachGroundY = r.floorY + 0.08 * scale;

    _rollTuck.copy(r.targetPelvisPos)
      .addScaledVector(_rollBodyUp, 0.19 * scale)
      .addScaledVector(_rollBodyForward, 0.19 * scale)
      .addScaledVector(_right, side * p.shoulderHalfWidth * 0.82);
    const tuckHandX = _rollTuck.x, tuckHandZ = _rollTuck.z;
    const tuckHandY = Math.max(r.floorY + 0.07 * scale, _rollTuck.y);

    const standHandX = shoulder.x + _fwd.x * 0.18 * scale + _right.x * side * 0.10 * scale;
    const standHandZ = shoulder.z + _fwd.z * 0.18 * scale + _right.z * side * 0.10 * scale;
    const standHandY = shoulder.y - 0.34 * scale;

    if (t < 0.26) {
      _handGoal.set(
        THREE.MathUtils.lerp(tuckHandX, reachGroundX, slapBlend),
        THREE.MathUtils.lerp(tuckHandY, reachGroundY, slapBlend),
        THREE.MathUtils.lerp(tuckHandZ, reachGroundZ, slapBlend)
      );
    } else if (t < 0.68) {
      _handGoal.set(tuckHandX, tuckHandY, tuckHandZ);
    } else {
      const u = THREE.MathUtils.smoothstep(t, 0.68, 1.0);
      _handGoal.set(
        THREE.MathUtils.lerp(tuckHandX, standHandX, u),
        THREE.MathUtils.lerp(tuckHandY, standHandY, u),
        THREE.MathUtils.lerp(tuckHandZ, standHandZ, u)
      );
    }
    _pole
      .copy(_rollBodyForward).multiplyScalar(-0.45)
      .addScaledVector(_right, side * 0.65)
      .addScaledVector(_rollBodyUp, -0.35)
      .normalize();
    solveTwoBoneIK(shoulder, _handGoal, _pole, p.upperArmLen, p.forearmLen, outElbow, outHand, 0.985, ELBOW_LIMITS);
  };
  solveRollArm(lShoulder, -1, outLElbow, outLHand);
  solveRollArm(rShoulder, 1, outRElbow, outRHand);

  // Legs: absorb landing -> tuck tightly during somersault -> plant staggered feet cleanly to stand up
  const legTuck = Math.sin(THREE.MathUtils.clamp((t - 0.12) / 0.58, 0, 1) * Math.PI);
  const standBlend = THREE.MathUtils.smoothstep(t, 0.60, 0.94);
  const solveRollLeg = (hip: THREE.Vector3, side: -1 | 1, outFoot: THREE.Vector3, outKnee: THREE.Vector3) => {
    _rollTuck.copy(r.targetPelvisPos)
      .addScaledVector(_rollBodyUp, THREE.MathUtils.lerp(-0.50, -0.24, legTuck) * scale)
      .addScaledVector(_rollBodyForward, (0.10 + 0.13 * legTuck + side * 0.035) * scale)
      .addScaledVector(_right, side * (p.hipHalfWidth + 0.025 * scale));
    const tuckFootX = _rollTuck.x, tuckFootZ = _rollTuck.z;
    const tuckFootY = Math.max(r.floorY + p.footSoleOffset, _rollTuck.y);

    const plantFwd = side < 0 ? 0.16 * scale : -0.10 * scale;
    const plantFootX = r.targetPelvisPos.x + _fwd.x * plantFwd + _right.x * side * p.hipHalfWidth;
    const plantFootZ = r.targetPelvisPos.z + _fwd.z * plantFwd + _right.z * side * p.hipHalfWidth;
    const plantFootY = r.floorY + p.footSoleOffset;

    _handGoal.set(
      THREE.MathUtils.lerp(tuckFootX, plantFootX, standBlend),
      THREE.MathUtils.lerp(tuckFootY, plantFootY, standBlend),
      THREE.MathUtils.lerp(tuckFootZ, plantFootZ, standBlend)
    );
    if (legTuck > 0.15 && t < 0.62) {
      _handGoal.y = Math.max(r.floorY + p.footSoleOffset + 0.04 * scale, _handGoal.y);
    }
    _pole
      .copy(_rollBodyForward).lerp(_fwd, standBlend).multiplyScalar(0.85)
      .addScaledVector(_right, side * 0.22)
      .addScaledVector(_rollBodyUp, 0.35 * legTuck)
      .normalize();
    solveTwoBoneIK(hip, _handGoal, _pole, p.thighLen, p.shinLen, outKnee, outFoot, 0.992, KNEE_LIMITS);
  };
  solveRollLeg(lHip, -1, outLFoot, outLKnee);
  solveRollLeg(rHip, 1, outRFoot, outRKnee);

  r.lFootSpot.copy(outLFoot);
  r.rFootSpot.copy(outRFoot);

  if (t >= 1.0) {
    r.exitSpeed = canAdvance && canAdvanceLandingRoll(world, r.targetPelvisPos, _fwd, r.floorY, 0.24 * scale, scale, true)
      ? r.retainedSpeed : 0;
    r.active = false;
    r.cooldown = 0.55;
  }
  return {
    completed: t >= 1.0,
    lHandContact: t >= 0.06 && t <= 0.26,
    rHandContact: t >= 0.06 && t <= 0.26,
  };
}

