import * as THREE from 'three';
import { solveTwoBoneIK, KNEE_LIMITS, ELBOW_LIMITS } from '../math/ikSolver';
import { dampValue, dampAngle } from '../math/spring';
import type { RaycastHit } from '../types';
import type { CollisionWorld } from '../world/CollisionWorld';

export interface SurfaceTractionFrame {
  surfaceFriction: number;
  tractionFactor: number;
  slipIntensity: number;
  sliding: boolean;
  slideBlend: number;
  slopeAngleRad: number;
  downhillDir: THREE.Vector3;
  slideGravityX: number;
  slideGravityZ: number;
  pelvisDrop: number;
  torsoTwist: number;
  chestLeanX: number;
  chestLeanZ: number;
  stanceSide: -1 | 1;
  exitedFast: boolean;
  triggerSlipStumble: boolean;
  slipPushX: number;
  slipPushZ: number;
  emitSkidCue: boolean;
}

// Module-scoped scratch vectors (Zero-GC)
const _rayOrigin = new THREE.Vector3();
const _rayDown = new THREE.Vector3(0, -1, 0);
const _upVec = new THREE.Vector3(0, 1, 0);
const _groundHit: RaycastHit = {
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
const _slideRight = new THREE.Vector3();
const _sampleXZ = new THREE.Vector3();
const _pole = new THREE.Vector3();
const _elbow = new THREE.Vector3();
const _hand = new THREE.Vector3();
const _handGoal = new THREE.Vector3();

/**
 * GTA 4-style Surface Traction, Low-Friction Skidding & Steep Slope Sliding controller.
 * - Normal flat & moderate-ramp high-friction geometry preserves full 1.0 traction (zero regression).
 * - Steep slopes exceeding human boot static friction (`tan(angle) > mu * 0.72`) or icy slopes trigger
 *   a braced `slope_slide` downhill surf stance with gravity pull along the slope tangent.
 * - Low-friction flat surfaces (`friction < 0.65`) reduce drive/braking authority so momentum skids
 *   naturally and hard cuts trigger balance slip recovery.
 */
export class SurfaceTractionController {
  public surfaceFriction = 0.88;
  public tractionFactor = 1.0;
  public slipIntensity = 0;
  public sliding = false;
  public slideBlend = 0;
  public slopeAngleRad = 0;
  public stanceSide: -1 | 1 = 1;
  public readonly downhillDir = new THREE.Vector3(0, 0, 1);

  private slideTime = 0;
  private skidCueTimer = 0;
  private slipCooldown = 0;
  private prevHorizVx = 0;
  private prevHorizVz = 0;

  public readonly frame: SurfaceTractionFrame = {
    surfaceFriction: 0.88,
    tractionFactor: 1.0,
    slipIntensity: 0,
    sliding: false,
    slideBlend: 0,
    slopeAngleRad: 0,
    downhillDir: this.downhillDir,
    slideGravityX: 0,
    slideGravityZ: 0,
    pelvisDrop: 0,
    torsoTwist: 0,
    chestLeanX: 0,
    chestLeanZ: 0,
    stanceSide: 1,
    exitedFast: false,
    triggerSlipStumble: false,
    slipPushX: 0,
    slipPushZ: 0,
    emitSkidCue: false,
  };

  public reset(): void {
    this.surfaceFriction = 0.88;
    this.tractionFactor = 1.0;
    this.slipIntensity = 0;
    this.sliding = false;
    this.slideBlend = 0;
    this.slopeAngleRad = 0;
    this.stanceSide = 1;
    this.downhillDir.set(0, 0, 1);
    this.slideTime = 0;
    this.skidCueTimer = 0;
    this.slipCooldown = 0;
    this.prevHorizVx = 0;
    this.prevHorizVz = 0;
    this.frame.surfaceFriction = 0.88;
    this.frame.tractionFactor = 1.0;
    this.frame.slipIntensity = 0;
    this.frame.sliding = false;
    this.frame.slideBlend = 0;
    this.frame.slopeAngleRad = 0;
    this.frame.slideGravityX = 0;
    this.frame.slideGravityZ = 0;
    this.frame.pelvisDrop = 0;
    this.frame.torsoTwist = 0;
    this.frame.chestLeanX = 0;
    this.frame.chestLeanZ = 0;
    this.frame.exitedFast = false;
    this.frame.triggerSlipStumble = false;
    this.frame.emitSkidCue = false;
  }

  public step(
    dt: number,
    world: CollisionWorld | undefined,
    pelvisPos: THREE.Vector3,
    pelvisVel: THREE.Vector3,
    fwd: THREE.Vector3,
    right: THREE.Vector3,
    moveDir: THREE.Vector3,
    moveMag: number,
    gravity: number,
    eligible: boolean,
    scale: number
  ): SurfaceTractionFrame {
    const stepDt = Math.max(0, Math.min(dt, 0.05));
    if (this.slipCooldown > 0) this.slipCooldown = Math.max(0, this.slipCooldown - stepDt);

    this.frame.exitedFast = false;
    this.frame.triggerSlipStumble = false;
    this.frame.emitSkidCue = false;

    let rawFriction = 0.88;
    let ny = 1.0;
    let isStair = false;
    let downX = this.downhillDir.x;
    let downZ = this.downhillDir.z;

    if (eligible && world) {
      _rayOrigin.set(pelvisPos.x, pelvisPos.y + 0.35 * scale, pelvisPos.z);
      const hit = world.raycast(_rayOrigin, _rayDown, 2.2 * scale, _groundHit);
      if (hit && hit.point.y >= pelvisPos.y - 1.55 * scale) {
        rawFriction = THREE.MathUtils.clamp(hit.collider.friction ?? 0.85, 0.08, 1.0);
        isStair = hit.collider.surfaceType === 'stairs';
        ny = THREE.MathUtils.clamp(hit.normal.y, 0.05, 1.0);
        const latLen = Math.hypot(hit.normal.x, hit.normal.z);
        if (latLen > 1e-4) {
          downX = hit.normal.x / latLen;
          downZ = hit.normal.z / latLen;
          this.downhillDir.set(downX, 0, downZ);
        }
      }
    }

    this.surfaceFriction = dampValue(this.surfaceFriction, rawFriction, 16, stepDt);
    const slopeAngle = Math.acos(ny);
    this.slopeAngleRad = slopeAngle;
    const tanSlope = Math.sqrt(Math.max(0, 1 - ny * ny)) / Math.max(0.05, ny);
    const muStatic = rawFriction * 0.72;
    const downhillSpeed = pelvisVel.x * downX + pelvisVel.z * downZ;
    const horizSpeed = Math.hypot(pelvisVel.x, pelvisVel.z);

    const wasSliding = this.sliding;
    if (!eligible || isStair) {
      this.sliding = false;
    } else if (!this.sliding) {
      const steepBreak = tanSlope > muStatic * 0.98 && slopeAngle > 0.42;
      const slickSlopeBreak = rawFriction < 0.38 && slopeAngle > 0.21;
      if (steepBreak || slickSlopeBreak) {
        this.sliding = true;
        this.slideTime = 0;
        const sideDot = pelvisVel.x * right.x + pelvisVel.z * right.z;
        this.stanceSide = sideDot >= 0 ? 1 : -1;
      }
    } else {
      const stillTooSteep = tanSlope > muStatic * 0.78 && slopeAngle > 0.30;
      const stillSlickSliding = rawFriction < 0.42 && slopeAngle > 0.17 && downhillSpeed > 0.9;
      const momentumCarry = downhillSpeed > 1.35 && slopeAngle > 0.18;
      if (!stillTooSteep && !stillSlickSliding && !momentumCarry) {
        this.sliding = false;
      }
    }

    if (wasSliding && !this.sliding && horizSpeed > 2.35 && this.slideTime > 0.14) {
      this.frame.exitedFast = true;
      this.frame.slipPushX = horizSpeed > 0.1 ? pelvisVel.x / horizSpeed : downX;
      this.frame.slipPushZ = horizSpeed > 0.1 ? pelvisVel.z / horizSpeed : downZ;
    }

    if (this.sliding) {
      this.slideTime += stepDt;
      this.skidCueTimer -= stepDt;
      if (this.skidCueTimer <= 0 && horizSpeed > 1.2) {
        this.frame.emitSkidCue = true;
        this.skidCueTimer = THREE.MathUtils.clamp(0.32 - horizSpeed * 0.03, 0.12, 0.28);
      }
    } else {
      this.slideTime = 0;
      this.skidCueTimer = 0;
    }

    this.slideBlend = dampValue(this.slideBlend, this.sliding ? 1 : 0, this.sliding ? 12 : 9, stepDt);

    // Effective horizontal drive/brake traction factor
    let targetTraction = 1.0;
    if (this.sliding) {
      targetTraction = THREE.MathUtils.clamp(0.16 + rawFriction * 0.24, 0.16, 0.42);
    } else if (eligible && rawFriction < 0.65) {
      targetTraction = THREE.MathUtils.clamp(0.22 + (rawFriction / 0.65) * 0.78, 0.22, 1.0);
    }
    this.tractionFactor = dampValue(this.tractionFactor, targetTraction, 14, stepDt);

    // Compute slip intensity when carving/braking on slick flat ground or sliding
    let wantSlip = this.sliding ? THREE.MathUtils.clamp(0.35 + downhillSpeed * 0.15, 0.35, 1.0) : 0;
    if (!this.sliding && eligible && rawFriction < 0.55 && horizSpeed > 0.9) {
      const vxNorm = pelvisVel.x / horizSpeed;
      const vzNorm = pelvisVel.z / horizSpeed;
      const align = moveMag > 0.12 ? vxNorm * moveDir.x + vzNorm * moveDir.z : -0.5;
      const misalign = THREE.MathUtils.clamp((0.6 - align) * 0.7, 0, 1);
      wantSlip = Math.max(wantSlip, misalign * (1 - rawFriction / 0.55) * THREE.MathUtils.clamp(horizSpeed / 3.0, 0.2, 1.0));

      if (
        this.slipCooldown <= 0 &&
        rawFriction < 0.30 &&
        horizSpeed > 2.8 &&
        align < 0.05
      ) {
        this.frame.triggerSlipStumble = true;
        this.frame.slipPushX = vxNorm;
        this.frame.slipPushZ = vzNorm;
        this.slipCooldown = 0.85;
      }
    }
    this.slipIntensity = dampValue(this.slipIntensity, wantSlip, 12, stepDt);

    // Downhill gravity acceleration along slope tangent (resisted by kinetic boot friction)
    let gravAccelMag = 0;
    if (this.sliding) {
      const sinA = Math.sin(slopeAngle);
      const netTangential = Math.max(0.10, sinA - rawFriction * 0.58 * ny);
      gravAccelMag = gravity * netTangential;
    }

    const slideW = this.slideBlend;
    const speedFactor = THREE.MathUtils.clamp(horizSpeed / 5.0, 0, 1);
    // Uphill lean-back brace if facing downhill, forward crouch surf if turned
    const facingDownDot = fwd.x * downX + fwd.z * downZ;
    const braceBackSign = facingDownDot >= 0 ? -1 : 1;

    this.frame.surfaceFriction = this.surfaceFriction;
    this.frame.tractionFactor = this.tractionFactor;
    this.frame.slipIntensity = this.slipIntensity;
    this.frame.sliding = this.sliding;
    this.frame.slideBlend = this.slideBlend;
    this.frame.slopeAngleRad = slopeAngle;
    this.frame.slideGravityX = downX * gravAccelMag;
    this.frame.slideGravityZ = downZ * gravAccelMag;
    this.frame.stanceSide = this.stanceSide;
    this.frame.pelvisDrop = (0.14 + 0.09 * speedFactor) * slideW * scale;
    this.frame.torsoTwist = this.stanceSide * 0.42 * slideW;
    this.frame.chestLeanX = downX * braceBackSign * (0.11 + 0.07 * speedFactor) * slideW * scale;
    this.frame.chestLeanZ = downZ * braceBackSign * (0.11 + 0.07 * speedFactor) * slideW * scale;

    this.prevHorizVx = pelvisVel.x;
    this.prevHorizVz = pelvisVel.z;
    void this.prevHorizVx;
    void this.prevHorizVz;

    return this.frame;
  }

  /**
   * Computes surfer-style downhill braced foot placement during `slope_slide`.
   */
  public applySlideFootPose(
    side: -1 | 1,
    hipPos: THREE.Vector3,
    pelvisPos: THREE.Vector3,
    fwd: THREE.Vector3,
    right: THREE.Vector3,
    world: CollisionWorld,
    legScale: number,
    footSoleOffset: number,
    thighLen: number,
    shinLen: number,
    smoothFloorY: number,
    dt: number,
    outTarget: THREE.Vector3,
    outKneeTarget: THREE.Vector3,
    outPlantedNormal: THREE.Vector3,
    prevKneePos: THREE.Vector3,
    footVel: THREE.Vector3,
    kneeVel: THREE.Vector3,
    prevTargetPos: THREE.Vector3,
    outPitch: { pitch: number; roll: number; yaw: number; supportGroundY: number }
  ): void {
    const down = this.downhillDir;
    _slideRight.set(-down.z, 0, down.x);
    const isLead = side === this.stanceSide;
    const fwdShift = (isLead ? 0.27 : -0.18) * legScale;
    const latShift = side * (isLead ? 0.15 : 0.20) * legScale;

    _sampleXZ
      .copy(pelvisPos)
      .addScaledVector(down, fwdShift)
      .addScaledVector(_slideRight, latShift);

    _rayOrigin.set(_sampleXZ.x, Math.max(hipPos.y + 0.65, pelvisPos.y + 0.60), _sampleXZ.z);
    const hit = world.raycast(_rayOrigin, _rayDown, 3.0 * legScale, _footHit);
    const groundY = hit ? hit.point.y : smoothFloorY;
    outPitch.supportGroundY = hit ? hit.point.y : -10;
    if (hit) outPlantedNormal.copy(_footHit.normal);

    outTarget.set(_sampleXZ.x, groundY + footSoleOffset, _sampleXZ.z);
    const invDt = 1 / Math.max(1e-4, dt);
    footVel.copy(outTarget).sub(prevTargetPos).multiplyScalar(invDt);
    if (footVel.lengthSq() > 400) footVel.setLength(20);
    prevTargetPos.copy(outTarget);

    // Ski-brace pitch angled to slope with upturned leading toe
    outPitch.pitch = isLead ? -this.slopeAngleRad * 0.55 + 0.24 : -this.slopeAngleRad * 0.45 - 0.08;
    outPitch.roll = side * -0.12;
    outPitch.yaw = dampAngle(outPitch.yaw, Math.atan2(down.x, down.z) + this.stanceSide * 0.48, 12, dt);

    _pole
      .copy(fwd)
      .multiplyScalar(0.55)
      .addScaledVector(down, 0.35)
      .addScaledVector(right, side * 0.24)
      .addScaledVector(_upVec, 0.18)
      .normalize();

    const prevKx = outKneeTarget.x;
    const prevKy = outKneeTarget.y;
    const prevKz = outKneeTarget.z;
    solveTwoBoneIK(hipPos, outTarget, _pole, thighLen, shinLen, outKneeTarget, outTarget, 0.992, KNEE_LIMITS, prevKneePos);
    kneeVel.set(
      (outKneeTarget.x - prevKx) * invDt,
      (outKneeTarget.y - prevKy) * invDt,
      (outKneeTarget.z - prevKz) * invDt
    );
    if (kneeVel.lengthSq() > 400) kneeVel.setLength(20);
  }

  /**
   * Drives counterbalance surf arms + low trailing brace arm during `slope_slide`.
   */
  public applySlideArmPose(
    lShoulder: THREE.Vector3,
    rShoulder: THREE.Vector3,
    fwd: THREE.Vector3,
    right: THREE.Vector3,
    upperArmLen: number,
    forearmLen: number,
    armScale: number,
    timeSec: number,
    outLElbow: THREE.Vector3,
    outLHand: THREE.Vector3,
    outRElbow: THREE.Vector3,
    outRHand: THREE.Vector3
  ): void {
    const w = THREE.MathUtils.clamp(this.slideBlend, 0, 1);
    if (w <= 0.02) return;

    for (const side of [-1, 1] as const) {
      const shoulder = side < 0 ? lShoulder : rShoulder;
      const outElbow = side < 0 ? outLElbow : outRElbow;
      const outHand = side < 0 ? outLHand : outRHand;
      const isTrailing = side !== this.stanceSide;
      const osc = Math.sin(timeSec * 6.5 + (side < 0 ? 0 : Math.PI)) * 0.06 * armScale;

      _handGoal
        .copy(shoulder)
        .addScaledVector(right, side * (isTrailing ? 0.36 : 0.42) * armScale)
        .addScaledVector(fwd, (isTrailing ? -0.14 : 0.20) * armScale)
        .addScaledVector(this.downhillDir, (isTrailing ? -0.18 : 0.14) * armScale);
      _handGoal.y += (isTrailing ? -0.22 : -0.02) * armScale + osc;

      _pole
        .copy(right)
        .multiplyScalar(side * 0.55)
        .addScaledVector(fwd, -0.55)
        .addScaledVector(_upVec, -0.45)
        .normalize();

      solveTwoBoneIK(shoulder, _handGoal, _pole, upperArmLen, forearmLen, _elbow, _hand, 0.96, ELBOW_LIMITS);
      outElbow.lerp(_elbow, w);
      outHand.lerp(_hand, w);
    }
  }
}
