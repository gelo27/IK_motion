import * as THREE from 'three';
import { solveTwoBoneIK, KNEE_LIMITS, ELBOW_LIMITS } from '../math/ikSolver';
import { dampValue } from '../math/spring';
import type { CollisionWorld } from '../world/CollisionWorld';
import type { RaycastHit } from '../types';
import type { AnthropometryConfig } from './BiomechanicsConfig';

export type StanceMode = 'stand' | 'crouch' | 'kneel_crawl' | 'prone_crawl';

export interface CeilingClassification {
  stance: StanceMode;
  crouchDepth: number;
  blocked: boolean;
}

export interface CrawlPoseOutput {
  pelvisY: number;
  pelvisTwist: number;
  shoulderTwist: number;
  pelvicList: number;
  weightShift: number;
  chestOffset: THREE.Vector3;
  headOffset: THREE.Vector3;
  headPitch: number;
  lKneeTarget: THREE.Vector3;
  rKneeTarget: THREE.Vector3;
  lFootTarget: THREE.Vector3;
  rFootTarget: THREE.Vector3;
  lFootPitch: number;
  rFootPitch: number;
  lElbowTarget: THREE.Vector3;
  lHandTarget: THREE.Vector3;
  rElbowTarget: THREE.Vector3;
  rHandTarget: THREE.Vector3;
  lHandContactActive: boolean;
  rHandContactActive: boolean;
  lKneeContactActive: boolean;
  rKneeContactActive: boolean;
  stepEvents: Array<{ side: -1 | 1; strength: number; surfaceType: string }>;
}

const _rayOrigin = new THREE.Vector3();
const _rayDown = new THREE.Vector3(0, -1, 0);
const _upVec = new THREE.Vector3(0, 1, 0);
const _hit: RaycastHit = {
  dist: 0,
  point: new THREE.Vector3(),
  normal: new THREE.Vector3(0, 1, 0),
  collider: null as never,
};
const _poleHint = new THREE.Vector3();
const _clampedEnd = new THREE.Vector3();
const _kneePos = new THREE.Vector3();
const _footPos = new THREE.Vector3();
const _handGoal = new THREE.Vector3();

/**
 * Pure clearance classifier (unit-tested):
 * - Without active crouch (C), character always stays standing (never auto-crouches/auto-crawls).
 * - With active crouch (C), character crouches in open air and transitions into kneel/prone crawl
 *   ONLY when overhead clearance directly over the character requires it.
 */
export function classifyCeilingStance(
  clearance: number,
  p: AnthropometryConfig,
  crouchActive = false,
  carrying = false
): CeilingClassification {
  const standingHeight = p.standingPelvisHeight + p.spineLen + p.neckLen + 0.218;
  const scale = standingHeight / 1.85;

  const minCrouchClearance = 1.22 * scale;
  const minKneelClearance = 0.78 * scale;
  const minProneClearance = 0.40 * scale;

  if (carrying) {
    const blocked = clearance < minCrouchClearance;
    if (!crouchActive) {
      return { stance: 'stand', crouchDepth: 0, blocked };
    }
    return {
      stance: 'crouch',
      crouchDepth: 0.22 * scale,
      blocked,
    };
  }

  const blocked = clearance < minProneClearance;
  if (!crouchActive) {
    return { stance: 'stand', crouchDepth: 0, blocked };
  }

  let stance: StanceMode = 'crouch';
  if (clearance < minKneelClearance) {
    stance = 'prone_crawl';
  } else if (clearance < minCrouchClearance) {
    stance = 'kneel_crawl';
  }

  const adaptiveCrouchT = Number.isFinite(clearance)
    ? THREE.MathUtils.clamp((1.68 * scale - clearance) / (0.44 * scale), 0, 1)
    : 0;
  const crouchDepth = stance === 'crouch' ? THREE.MathUtils.lerp(0.22, 0.50, adaptiveCrouchT) * scale : 0;
  return { stance, crouchDepth, blocked };
}

export class CrawlLocomotion {
  public crouchRequested = false;
  public wasUnderCeiling = false;
  public targetStance: StanceMode = 'stand';
  public kneelBlend = 0;
  public proneBlend = 0;
  public cycle = 0;

  private prevLHandSwing = false;
  private prevRHandSwing = false;
  private prevLKneeSwing = false;
  private prevRKneeSwing = false;

  public readonly pose: CrawlPoseOutput = {
    pelvisY: 0.5,
    pelvisTwist: 0,
    shoulderTwist: 0,
    pelvicList: 0,
    weightShift: 0,
    chestOffset: new THREE.Vector3(),
    headOffset: new THREE.Vector3(),
    headPitch: 0,
    lKneeTarget: new THREE.Vector3(),
    rKneeTarget: new THREE.Vector3(),
    lFootTarget: new THREE.Vector3(),
    rFootTarget: new THREE.Vector3(),
    lFootPitch: -1.15,
    rFootPitch: -1.15,
    lElbowTarget: new THREE.Vector3(),
    lHandTarget: new THREE.Vector3(),
    rElbowTarget: new THREE.Vector3(),
    rHandTarget: new THREE.Vector3(),
    lHandContactActive: false,
    rHandContactActive: false,
    lKneeContactActive: false,
    rKneeContactActive: false,
    stepEvents: [],
  };

  public get crawlBlend(): number {
    return Math.min(1, this.kneelBlend + this.proneBlend);
  }

  public get isCrawling(): boolean {
    return this.kneelBlend > 0.06 || this.proneBlend > 0.06 || this.targetStance === 'kneel_crawl' || this.targetStance === 'prone_crawl';
  }

  public reset(): void {
    this.crouchRequested = false;
    this.wasUnderCeiling = false;
    this.targetStance = 'stand';
    this.kneelBlend = 0;
    this.proneBlend = 0;
    this.cycle = 0;
    this.prevLHandSwing = false;
    this.prevRHandSwing = false;
    this.prevLKneeSwing = false;
    this.prevRKneeSwing = false;
    this.pose.stepEvents.length = 0;
  }

  public updateBlends(stance: StanceMode, dt: number): void {
    this.targetStance = stance;
    const targetKneel = stance === 'kneel_crawl' ? 1 : 0;
    const targetProne = stance === 'prone_crawl' ? 1 : 0;
    this.kneelBlend = dampValue(this.kneelBlend, targetKneel, targetKneel > this.kneelBlend ? 9.5 : 7.5, dt);
    this.proneBlend = dampValue(this.proneBlend, targetProne, targetProne > this.proneBlend ? 8.5 : 6.5, dt);
    if (this.kneelBlend < 0.002 && targetKneel === 0) this.kneelBlend = 0;
    if (this.proneBlend < 0.002 && targetProne === 0) this.proneBlend = 0;
  }

  private sampleGroundY(world: CollisionWorld, x: number, refY: number, z: number, fallbackY: number): { y: number; surfaceType: string } {
    _rayOrigin.set(x, refY + 0.55, z);
    const hit = world.raycast(_rayOrigin, _rayDown, 2.2, _hit);
    if (hit && hit.normal.y > 0.55 && hit.point.y <= refY + 0.35) {
      return { y: hit.point.y, surfaceType: hit.collider.surfaceType };
    }
    return { y: fallbackY, surfaceType: 'floor' };
  }

  /**
   * Computes full biomechanical crawl pose (hands-and-knees or prone belly crawl)
   * with distance-synced contralateral gait, terrain probing, and ceiling-safe headroom.
   */
  public computePose(
    dt: number,
    world: CollisionWorld,
    p: AnthropometryConfig,
    pelvisPos: THREE.Vector3,
    fwd: THREE.Vector3,
    right: THREE.Vector3,
    floorY: number,
    clearance: number,
    horizSpeed: number,
    moveMag: number,
    timeSec: number
  ): CrawlPoseOutput {
    this.pose.stepEvents.length = 0;
    const h = p.footSoleOffset / 0.08;
    const proneWeight = this.proneBlend / Math.max(1e-4, this.kneelBlend + this.proneBlend);
    const isProneDom = proneWeight >= 0.5;

    // Distance-synced gait cycle (zero foot/hand skating)
    const strideLen = THREE.MathUtils.lerp(0.74 * h, 0.62 * h, proneWeight);
    const activeMove = horizSpeed > 0.08 || moveMag > 0.08;
    if (activeMove) {
      const effectiveSpeed = Math.max(horizSpeed, moveMag * 0.25);
      this.cycle = (this.cycle + (effectiveSpeed * dt) / Math.max(0.3, strideLen)) % 1.0;
    }

    const strideBlend = THREE.MathUtils.clamp(horizSpeed / 0.32, 0, 1);
    const twoPi = Math.PI * 2;
    const cSin = Math.sin(this.cycle * twoPi);
    const cCos = Math.cos(this.cycle * twoPi);
    const breathe = Math.sin(timeSec * 2.4) * 0.006 * h * (1 - strideBlend * 0.5);

    // Clear ceiling headroom limits
    const headRadius = 0.15 * h;
    const chestRadius = 0.16 * h;
    const maxHeadY = Number.isFinite(clearance) ? floorY + clearance - headRadius - 0.035 * h : Infinity;
    const maxChestY = Number.isFinite(clearance) ? floorY + clearance - chestRadius - 0.035 * h : Infinity;

    // --- 1. Pelvis, Chest & Head Posture ---
    const tightKneel = Number.isFinite(clearance) ? THREE.MathUtils.clamp((0.98 * h - clearance) / (0.20 * h), 0, 1) : 0;
    const kneelPelvisH = THREE.MathUtils.lerp(0.49 * h, 0.43 * h, tightKneel);
    const pronePelvisH = 0.155 * h;
    const basePelvisY = floorY + THREE.MathUtils.lerp(kneelPelvisH, pronePelvisH, proneWeight);
    const crawlBounce = (Math.abs(cSin) - 0.5) * (isProneDom ? 0.012 : 0.018) * h * strideBlend;
    this.pose.pelvisY = basePelvisY + crawlBounce;

    // Spine pitch: ~77° in kneel crawl (chest slightly higher than hips), ~87° in prone belly crawl
    const kneelSpinePitch = THREE.MathUtils.lerp(1.34, 1.49, tightKneel);
    const proneSpinePitch = 1.54;
    const spinePitch = THREE.MathUtils.lerp(kneelSpinePitch, proneSpinePitch, proneWeight);

    const chestUp = Math.cos(spinePitch) * p.spineLen + breathe;
    const chestFwd = Math.sin(spinePitch) * p.spineLen;
    let clampedChestUp = chestUp;
    if (this.pose.pelvisY + clampedChestUp > maxChestY) {
      clampedChestUp = Math.max(0.01 * h, maxChestY - this.pose.pelvisY);
    }

    // Weight shift & contralateral spine twist
    const shiftAmp = THREE.MathUtils.lerp(0.032, 0.040, proneWeight) * h * strideBlend;
    this.pose.weightShift = -cSin * shiftAmp;
    this.pose.pelvisTwist = cCos * THREE.MathUtils.lerp(0.11, 0.16, proneWeight) * strideBlend;
    this.pose.shoulderTwist = -cCos * THREE.MathUtils.lerp(0.13, 0.20, proneWeight) * strideBlend;
    this.pose.pelvicList = cSin * THREE.MathUtils.lerp(0.022, 0.014, proneWeight) * strideBlend;

    this.pose.chestOffset
      .set(0, clampedChestUp, 0)
      .addScaledVector(fwd, chestFwd)
      .addScaledVector(right, this.pose.weightShift);

    // Head offset: look forward along crawl direction while staying strictly below overhead clearance
    const kneelHeadUp = THREE.MathUtils.lerp(0.13 * h, 0.04 * h, tightKneel);
    const proneHeadUp = 0.045 * h;
    let headUp = THREE.MathUtils.lerp(kneelHeadUp, proneHeadUp, proneWeight);
    const absChestY = this.pose.pelvisY + clampedChestUp;
    if (absChestY + headUp > maxHeadY) {
      headUp = Math.max(-0.02 * h, maxHeadY - absChestY);
    }
    const headFwd = Math.sqrt(Math.max(0.04, p.neckLen * p.neckLen - headUp * headUp));
    this.pose.headOffset.set(0, headUp, 0).addScaledVector(fwd, headFwd);
    // Slight upward chin tilt when prone so visor looks forward down the tunnel, slight level tilt on knees
    this.pose.headPitch = THREE.MathUtils.lerp(0.12 + tightKneel * 0.12, -0.08, proneWeight);

    // --- 2. Contralateral Limb Gait (LHand + RLeg @ 0.0, RHand + LLeg @ 0.5) ---
    // Helper evaluates stance/swing progress for a limb phase
    const evalLimbPhase = (phaseOffset: number) => {
      const pNorm = (this.cycle + phaseOffset) % 1.0;
      const swingEnd = 0.44;
      const isSwing = strideBlend > 0.12 && pNorm < swingEnd;
      let strokeProgress = 0; // +1 = max forward, -1 = max back
      let lift = 0;
      if (strideBlend <= 0.12) {
        // Natural staggered idle rest pose so left/right limbs don't look robotic-symmetric
        strokeProgress = phaseOffset < 0.25 ? 0.22 : -0.22;
        lift = 0;
      } else if (isSwing) {
        const u = pNorm / swingEnd;
        const smoothU = u * u * (3 - 2 * u);
        strokeProgress = THREE.MathUtils.lerp(-1, 1, smoothU) * strideBlend;
        lift = Math.sin(u * Math.PI) * strideBlend;
      } else {
        const u = (pNorm - swingEnd) / (1.0 - swingEnd);
        strokeProgress = THREE.MathUtils.lerp(1, -1, u) * strideBlend;
        lift = 0;
      }
      return { isSwing, strokeProgress, lift };
    };

    const lHandPh = evalLimbPhase(0.0);
    const rKneePh = evalLimbPhase(0.0);
    const rHandPh = evalLimbPhase(0.5);
    const lKneePh = evalLimbPhase(0.5);

    // Emit soft contact sounds when limbs plant
    if (this.prevLHandSwing && !lHandPh.isSwing) {
      this.pose.stepEvents.push({ side: -1, strength: 0.28, surfaceType: 'floor' });
    }
    if (this.prevRHandSwing && !rHandPh.isSwing) {
      this.pose.stepEvents.push({ side: 1, strength: 0.28, surfaceType: 'floor' });
    }
    if (this.prevLKneeSwing && !lKneePh.isSwing) {
      this.pose.stepEvents.push({ side: -1, strength: 0.25, surfaceType: 'floor' });
    }
    if (this.prevRKneeSwing && !rKneePh.isSwing) {
      this.pose.stepEvents.push({ side: 1, strength: 0.25, surfaceType: 'floor' });
    }
    this.prevLHandSwing = lHandPh.isSwing;
    this.prevRHandSwing = rHandPh.isSwing;
    this.prevLKneeSwing = lKneePh.isSwing;
    this.prevRKneeSwing = rKneePh.isSwing;

    this.pose.lHandContactActive = !lHandPh.isSwing;
    this.pose.rHandContactActive = !rHandPh.isSwing;
    this.pose.lKneeContactActive = !lKneePh.isSwing;
    this.pose.rKneeContactActive = !rKneePh.isSwing;

    const chestPosX = pelvisPos.x + this.pose.chestOffset.x;
    const chestPosY = this.pose.pelvisY + this.pose.chestOffset.y;
    const chestPosZ = pelvisPos.z + this.pose.chestOffset.z;

    // --- 3. Arms IK (Blend between Kneel Crawl palm-on-floor & Prone Commando forearm-pull) ---
    const solveCrawlArm = (
      side: -1 | 1,
      ph: { isSwing: boolean; strokeProgress: number; lift: number },
      outElbow: THREE.Vector3,
      outHand: THREE.Vector3
    ) => {
      const shoulderX = chestPosX + right.x * side * p.shoulderHalfWidth;
      const shoulderY = chestPosY;
      const shoulderZ = chestPosZ + right.z * side * p.shoulderHalfWidth;
      _poleHint.set(shoulderX, shoulderY, shoulderZ); // temporarily holds shoulder pos

      // Kneel hand target
      const kneelReach = THREE.MathUtils.lerp(0.06 * h, 0.22 * h, (ph.strokeProgress + 1) * 0.5);
      const kneelLat = side * (p.shoulderHalfWidth + 0.015 * h);
      const kHandX = chestPosX + fwd.x * kneelReach + right.x * kneelLat;
      const kHandZ = chestPosZ + fwd.z * kneelReach + right.z * kneelLat;
      const kGround = this.sampleGroundY(world, kHandX, this.pose.pelvisY, kHandZ, floorY);
      const kHandY = kGround.y + 0.06 * h + ph.lift * 0.085 * h;

      // Prone hand target (reaches further forward and slightly inward during commando pull)
      const proneReach = THREE.MathUtils.lerp(0.16 * h, 0.42 * h, (ph.strokeProgress + 1) * 0.5);
      const proneLat = side * (p.shoulderHalfWidth + 0.01 * h - 0.05 * h * ((ph.strokeProgress + 1) * 0.5));
      const pHandX = chestPosX + fwd.x * proneReach + right.x * proneLat;
      const pHandZ = chestPosZ + fwd.z * proneReach + right.z * proneLat;
      const pGround = this.sampleGroundY(world, pHandX, this.pose.pelvisY, pHandZ, floorY);
      const pHandY = pGround.y + 0.06 * h + ph.lift * 0.042 * h;

      _handGoal.set(
        THREE.MathUtils.lerp(kHandX, pHandX, proneWeight),
        THREE.MathUtils.lerp(kHandY, pHandY, proneWeight),
        THREE.MathUtils.lerp(kHandZ, pHandZ, proneWeight)
      );

      // Elbow pole: back+out+slightly up in kneel crawl -> strongly outward & low in prone crawl
      const kPoleX = -fwd.x * 0.78 + right.x * side * 0.48;
      const kPoleY = 0.28;
      const kPoleZ = -fwd.z * 0.78 + right.z * side * 0.48;

      const pPoleX = -fwd.x * 0.22 + right.x * side * 0.94;
      const pPoleY = -0.18;
      const pPoleZ = -fwd.z * 0.22 + right.z * side * 0.94;

      _clampedEnd.set(
        THREE.MathUtils.lerp(kPoleX, pPoleX, proneWeight),
        THREE.MathUtils.lerp(kPoleY, pPoleY, proneWeight),
        THREE.MathUtils.lerp(kPoleZ, pPoleZ, proneWeight)
      ).normalize();

      solveTwoBoneIK(
        _poleHint,
        _handGoal,
        _clampedEnd,
        p.upperArmLen,
        p.forearmLen,
        outElbow,
        outHand,
        0.992,
        ELBOW_LIMITS
      );

      // Keep elbow above floor
      const elbowFloor = this.sampleGroundY(world, outElbow.x, this.pose.pelvisY, outElbow.z, floorY).y;
      if (outElbow.y < elbowFloor + 0.065 * h) {
        outElbow.y = elbowFloor + 0.065 * h;
      }
    };

    solveCrawlArm(-1, lHandPh, this.pose.lElbowTarget, this.pose.lHandTarget);
    solveCrawlArm(1, rHandPh, this.pose.rElbowTarget, this.pose.rHandTarget);

    // --- 4. Legs IK (Blend between Kneel Crawl & Prone Commando Frog-Leg Push) ---
    const solveCrawlLeg = (
      side: -1 | 1,
      ph: { isSwing: boolean; strokeProgress: number; lift: number },
      outKnee: THREE.Vector3,
      outFoot: THREE.Vector3
    ): number => {
      const hipX = pelvisPos.x + right.x * side * p.hipHalfWidth;
      const hipY = this.pose.pelvisY;
      const hipZ = pelvisPos.z + right.z * side * p.hipHalfWidth;
      _poleHint.set(hipX, hipY, hipZ);

      // A) Kneel crawl leg targets: knee directly on ground under/ahead of hip, foot trailing behind
      const kStride = THREE.MathUtils.lerp(0.14 * h, 0.18 * h, tightKneel);
      const kKneeFwd = THREE.MathUtils.lerp(-kStride, kStride, (ph.strokeProgress + 1) * 0.5);
      const kKneeLat = side * (p.hipHalfWidth + 0.028 * h);
      const kKneeX = pelvisPos.x + fwd.x * kKneeFwd + right.x * kKneeLat;
      const kKneeZ = pelvisPos.z + fwd.z * kKneeFwd + right.z * kKneeLat;
      const kKneeGround = this.sampleGroundY(world, kKneeX, this.pose.pelvisY, kKneeZ, floorY);
      const kKneeY = kKneeGround.y + 0.085 * h + ph.lift * 0.075 * h;

      const kFootDy = 0.055 * h;
      const kFootHoriz = Math.sqrt(Math.max(0.01, p.shinLen * p.shinLen - kFootDy * kFootDy));
      const kFootBack = kKneeFwd - kFootHoriz;
      const kFootX = pelvisPos.x + fwd.x * kFootBack + right.x * (kKneeLat + side * 0.012 * h);
      const kFootZ = pelvisPos.z + fwd.z * kFootBack + right.z * (kKneeLat + side * 0.012 * h);
      const kFootGround = this.sampleGroundY(world, kFootX, this.pose.pelvisY, kFootZ, floorY);
      const kFootY = kFootGround.y + 0.140 * h + ph.lift * 0.045 * h;

      // B) Prone crawl leg targets: frog-leg pull forward (strokeProgress=+1) -> push straight back (strokeProgress=-1)
      const cockFactor = (ph.strokeProgress + 1) * 0.5; // 1 = cocked forward to push, 0 = extended back
      const pFootBack = THREE.MathUtils.lerp(-0.80 * h, -0.49 * h, cockFactor);
      const pFootLat = side * (p.hipHalfWidth + 0.03 * h + 0.05 * h * cockFactor);
      const pFootX = pelvisPos.x + fwd.x * pFootBack + right.x * pFootLat;
      const pFootZ = pelvisPos.z + fwd.z * pFootBack + right.z * pFootLat;
      const pFootGround = this.sampleGroundY(world, pFootX, this.pose.pelvisY, pFootZ, floorY);
      const pFootY = pFootGround.y + 0.138 * h + ph.lift * 0.035 * h;

      // Solve prone leg via 2-bone IK with outward lateral pole so knee slides along floor
      _footPos.set(pFootX, pFootY, pFootZ);
      _clampedEnd
        .copy(right).multiplyScalar(side * 0.94)
        .addScaledVector(fwd, 0.25)
        .addScaledVector(_upVec, 0.08)
        .normalize();

      solveTwoBoneIK(
        _poleHint,
        _footPos,
        _clampedEnd,
        p.thighLen,
        p.shinLen,
        _kneePos,
        _footPos,
        0.992,
        KNEE_LIMITS
      );
      const pKneeFloor = this.sampleGroundY(world, _kneePos.x, this.pose.pelvisY, _kneePos.z, floorY).y;
      _kneePos.y = Math.max(_kneePos.y, pKneeFloor + 0.085 * h);

      // Blend Kneel & Prone leg targets cleanly
      outKnee.set(
        THREE.MathUtils.lerp(kKneeX, _kneePos.x, proneWeight),
        THREE.MathUtils.lerp(kKneeY, _kneePos.y, proneWeight),
        THREE.MathUtils.lerp(kKneeZ, _kneePos.z, proneWeight)
      );
      outFoot.set(
        THREE.MathUtils.lerp(kFootX, _footPos.x, proneWeight),
        THREE.MathUtils.lerp(kFootY, _footPos.y, proneWeight),
        THREE.MathUtils.lerp(kFootZ, _footPos.z, proneWeight)
      );

      // Enforce thigh and shin bone length consistency after blend
      if (proneWeight > 0.05 && proneWeight < 0.95) {
        _clampedEnd.copy(right).multiplyScalar(side * 0.72).addScaledVector(fwd, 0.65).normalize();
        solveTwoBoneIK(_poleHint, outFoot, _clampedEnd, p.thighLen, p.shinLen, outKnee, outFoot, 0.992, KNEE_LIMITS);
      }

      return THREE.MathUtils.lerp(-0.82, -0.76, proneWeight) - ph.lift * 0.14;
    };

    this.pose.lFootPitch = solveCrawlLeg(-1, lKneePh, this.pose.lKneeTarget, this.pose.lFootTarget);
    this.pose.rFootPitch = solveCrawlLeg(1, rKneePh, this.pose.rKneeTarget, this.pose.rFootTarget);

    return this.pose;
  }
}
