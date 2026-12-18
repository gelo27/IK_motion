import * as THREE from 'three';
import { ELBOW_LIMITS, KNEE_LIMITS, solveTwoBoneIK } from '../math/ikSolver';
import { dampAngle, dampValue, wrapAngle } from '../math/spring';
import type { CharacterLocomotionState } from '../types';
import {
  getLadderWorldPoint,
  getNearestRungIndex,
  injectLadderImpulse,
  type LadderDef,
  type LadderKind,
} from '../world/LadderBuilder';
import type { AnthropometryConfig } from './BiomechanicsConfig';

export type LadderPhase = 'none' | 'climbing' | 'sliding' | 'top_out' | 'mount_top';

export interface LadderFramePose {
  active: boolean;
  locomotionState: CharacterLocomotionState;
  targetYaw: number;
  targetPelvisPos: THREE.Vector3;
  targetPelvisVel: THREE.Vector3;
  chestOffset: THREE.Vector3;
  headOffset: THREE.Vector3;
  pelvisTwist: number;
  shoulderTwist: number;
  pelvicList: number;
  weightShift: number;
  lElbowTarget: THREE.Vector3;
  lHandTarget: THREE.Vector3;
  rElbowTarget: THREE.Vector3;
  rHandTarget: THREE.Vector3;
  lHandPalmNormal: THREE.Vector3;
  rHandPalmNormal: THREE.Vector3;
  lHandContactActive: boolean;
  rHandContactActive: boolean;
  lFootTarget: THREE.Vector3;
  lKneeTarget: THREE.Vector3;
  rFootTarget: THREE.Vector3;
  rKneeTarget: THREE.Vector3;
  footPitch: number;
  lFootPitchOffset: number;
  rFootPitchOffset: number;
  footRoll: number;
  lFootRoll: number;
  rFootRoll: number;
  rungEventKind: LadderKind | null;
  rungEventStrength: number;
  slideEvent: boolean;
}

const _up = new THREE.Vector3(0, 1, 0);
const _diff = new THREE.Vector3();
const _rel = new THREE.Vector3();
const _pt = new THREE.Vector3();
const _handGoal = new THREE.Vector3();
const _footGoal = new THREE.Vector3();
const _armPole = new THREE.Vector3();
const _kneePole = new THREE.Vector3();
const _shoulderEst = new THREE.Vector3();
const _lShoulderEst = new THREE.Vector3();
const _rShoulderEst = new THREE.Vector3();
const _lHipEst = new THREE.Vector3();
const _rHipEst = new THREE.Vector3();
const _chestDir = new THREE.Vector3();
const _tmpGoal = new THREE.Vector3();
const _lipCenter = new THREE.Vector3();
const _standTarget = new THREE.Vector3();

const LIMB_IS_HAND = [true, false, true, false] as const;
const LIMB_SIDE: readonly (-1 | 1)[] = [-1, 1, 1, -1] as const;

export class LadderLocomotion {
  public phase: LadderPhase = 'none';
  public ladder: LadderDef | null = null;
  public cooldown = 0;
  public topMountCooldown = 0;
  public progressS = 0;
  public currentYaw = 0;
  public targetYaw = 0;

  // 4-limb discrete rung-stepping gait (0=LHand, 1=RFoot, 2=RHand, 3=LFoot)
  public activeLimb: -1 | 0 | 1 | 2 | 3 = -1;
  public lastLimb: 0 | 1 | 2 | 3 = 3;
  public swingT = 0;
  private readonly limbRungIdx = [2, 0, 3, 1];
  private readonly limbFromPos = [
    new THREE.Vector3(),
    new THREE.Vector3(),
    new THREE.Vector3(),
    new THREE.Vector3(),
  ];
  private readonly limbNextPos = [
    new THREE.Vector3(),
    new THREE.Vector3(),
    new THREE.Vector3(),
    new THREE.Vector3(),
  ];
  private readonly limbPlantedPos = [
    new THREE.Vector3(),
    new THREE.Vector3(),
    new THREE.Vector3(),
    new THREE.Vector3(),
  ];
  private readonly limbCurPos = [
    new THREE.Vector3(),
    new THREE.Vector3(),
    new THREE.Vector3(),
    new THREE.Vector3(),
  ];
  private readonly limbCurS = [0, 0, 0, 0];

  // Top-out / mount-top transition state
  private transProgress = 0;
  private transDuration = 0.92;
  private transLeadSide: -1 | 1 = 1;
  private transStartYaw = 0;
  private slideSpeed = 0;
  private slideSoundTimer = 0;
  private readonly transStartPelvis = new THREE.Vector3();
  private readonly transStartLFoot = new THREE.Vector3();
  private readonly transStartRFoot = new THREE.Vector3();
  private readonly transStartLHand = new THREE.Vector3();
  private readonly transStartRHand = new THREE.Vector3();
  private ascentLoadShift = 0;
  private ascentDrive = 1;
  private readonly prevPelvisPos = new THREE.Vector3();

  public readonly pose: LadderFramePose = {
    active: false,
    locomotionState: 'ladder_climb',
    targetYaw: 0,
    targetPelvisPos: new THREE.Vector3(),
    targetPelvisVel: new THREE.Vector3(),
    chestOffset: new THREE.Vector3(0, 0.4, 0),
    headOffset: new THREE.Vector3(0, 0.3, 0),
    pelvisTwist: 0,
    shoulderTwist: 0,
    pelvicList: 0,
    weightShift: 0,
    lElbowTarget: new THREE.Vector3(),
    lHandTarget: new THREE.Vector3(),
    rElbowTarget: new THREE.Vector3(),
    rHandTarget: new THREE.Vector3(),
    lHandPalmNormal: new THREE.Vector3(0, 0, 1),
    rHandPalmNormal: new THREE.Vector3(0, 0, 1),
    lHandContactActive: false,
    rHandContactActive: false,
    lFootTarget: new THREE.Vector3(),
    lKneeTarget: new THREE.Vector3(),
    rFootTarget: new THREE.Vector3(),
    rKneeTarget: new THREE.Vector3(),
    footPitch: 0.28,
    lFootPitchOffset: 0,
    rFootPitchOffset: 0,
    footRoll: 0,
    lFootRoll: 0,
    rFootRoll: 0,
    rungEventKind: null,
    rungEventStrength: 0,
    slideEvent: false,
  };

  public get active(): boolean {
    return this.phase !== 'none' && this.ladder !== null;
  }

  public reset(): void {
    this.phase = 'none';
    this.ladder = null;
    this.cooldown = 0;
    this.topMountCooldown = 0;
    this.progressS = 0;
    this.activeLimb = -1;
    this.lastLimb = 3;
    this.swingT = 0;
    this.ascentLoadShift = 0;
    this.ascentDrive = 1;
    this.transProgress = 0;
    this.slideSpeed = 0;
    this.slideSoundTimer = 0;
    this.pose.active = false;
    this.pose.locomotionState = 'idle';
    this.pose.lFootRoll = 0;
    this.pose.rFootRoll = 0;
    this.pose.footRoll = 0;
    this.pose.rungEventKind = null;
    this.pose.rungEventStrength = 0;
    this.pose.slideEvent = false;
    this.pose.lFootPitchOffset = this.pose.rFootPitchOffset = 0;
  }

  public tickCooldowns(dt: number): void {
    if (this.cooldown > 0) this.cooldown = Math.max(0, this.cooldown - dt);
    if (this.topMountCooldown > 0) this.topMountCooldown = Math.max(0, this.topMountCooldown - dt);
  }

  private getStandOff(ladder: LadderDef, h: number): number {
    if (ladder.kind === 'steep_ship') return 0.44 * h;
    if (ladder.kind === 'angled_aluminum') return 0.41 * h;
    if (ladder.kind === 'rope_ladder') return 0.39 * h;
    return 0.40 * h;
  }

  private getHandOffsetLat(ladder: LadderDef, side: -1 | 1, p: AnthropometryConfig): number {
    const h = p.footSoleOffset / 0.08;
    if (ladder.hasSideHandrails) {
      return side * (ladder.width * 0.5 + 0.015 * h);
    }
    return side * Math.min(ladder.width * 0.40, p.shoulderHalfWidth * 0.94);
  }

  private getHandOffsetNorm(ladder: LadderDef, h: number): number {
    if (ladder.hasSideHandrails) return ladder.handrailOutOffset;
    return 0.035 * h;
  }

  private getFootOffsetLat(ladder: LadderDef, side: -1 | 1, p: AnthropometryConfig): number {
    const h = p.footSoleOffset / 0.08;
    return side * Math.min(ladder.width * 0.34, p.hipHalfWidth * 0.95 + 0.015 * h);
  }

  private getFootOffsetNorm(ladder: LadderDef, h: number): number {
    if (ladder.kind === 'steep_ship') return 0.065 * h;
    return 0.048 * h;
  }

  private computeLimbGoal(
    ladder: LadderDef,
    limbIdx: 0 | 1 | 2 | 3,
    rungIdx: number,
    p: AnthropometryConfig,
    out: THREE.Vector3
  ): number {
    const h = p.footSoleOffset / 0.08;
    const isHand = LIMB_IS_HAND[limbIdx];
    const side = LIMB_SIDE[limbIdx];
    const clampedIdx = THREE.MathUtils.clamp(rungIdx, 0, ladder.rungPositions.length - 1);
    const s = ladder.rungPositions[clampedIdx];
    const lat = isHand ? this.getHandOffsetLat(ladder, side, p) : this.getFootOffsetLat(ladder, side, p);
    const norm = isHand ? this.getHandOffsetNorm(ladder, h) : this.getFootOffsetNorm(ladder, h);
    getLadderWorldPoint(ladder, s, lat, norm, out);
    // Raise foot target by sole thickness along world up so boot rests on top of rung
    if (!isHand) {
      out.y += p.footSoleOffset * 0.72;
    }
    return s;
  }

  public tryEngage(
    ladders: LadderDef[],
    pelvisPos: THREE.Vector3,
    pelvisVel: THREE.Vector3,
    floorY: number,
    grounded: boolean,
    ragdollMode: boolean,
    getUpBlend: number,
    isCarrying: boolean,
    isCrawling: boolean,
    moveDir: THREE.Vector3,
    moveMag: number,
    currentYaw: number,
    p: AnthropometryConfig,
    lFootPos: THREE.Vector3,
    rFootPos: THREE.Vector3
  ): boolean {
    if (this.active || this.cooldown > 0 || ragdollMode || getUpBlend < 0.9 || isCarrying || isCrawling) {
      return false;
    }
    const h = p.footSoleOffset / 0.08;

    // 1. Check Top-Entry Mount (walking toward ladder edge while standing on top platform)
    if (grounded && this.topMountCooldown <= 0 && moveMag > 0.14) {
      for (let i = 0; i < ladders.length; i++) {
        const lad = ladders[i];
        if (Math.abs(floorY - lad.topDeckY) > 0.30 * h) continue;
        _rel.copy(pelvisPos).sub(lad.topCenter);
        const lat = _rel.dot(lad.climbRight);
        if (Math.abs(lat) > lad.width * 0.5 + 0.34 * h) continue;
        const outProj = _rel.dot(lad.outHoriz); // negative = on deck behind topCenter
        if (outProj < -0.96 * h || outProj > 0.18 * h) continue;
        const approachOut = moveDir.dot(lad.outHoriz);
        if (approachOut < 0.45) continue;

        this.startTopMount(lad, pelvisPos, currentYaw, lFootPos, rFootPos, p);
        return true;
      }
    }

    // 2. Check Bottom / Mid-Ladder Engagement
    for (let i = 0; i < ladders.length; i++) {
      const lad = ladders[i];
      _rel.copy(pelvisPos).sub(lad.bottomCenter);
      const lat = _rel.dot(lad.climbRight);
      if (Math.abs(lat) > lad.width * 0.5 + 0.34 * h) continue;

      const sProj = _rel.dot(lad.axisUp);
      if (sProj < -0.25 * h || sProj > lad.length - 0.15 * h) continue;

      const clampedS = THREE.MathUtils.clamp(sProj, 0.2 * h, lad.length - 0.35 * h);
      getLadderWorldPoint(lad, clampedS, 0, 0, _pt);
      const horizDist = Math.hypot(pelvisPos.x - _pt.x, pelvisPos.z - _pt.z);
      const maxDist = grounded ? 0.78 * h : 0.92 * h;
      if (horizDist > maxDist) continue;

      if (grounded) {
        if (moveMag < 0.14) continue;
        const intoLadder = moveDir.dot(lad.climbFwd);
        if (intoLadder < 0.38) continue;
      } else if (pelvisVel.y < -5.5) {
        continue;
      }

      this.startBottomClimb(lad, clampedS, pelvisPos, currentYaw, p);
      return true;
    }

    return false;
  }

  private startBottomClimb(
    ladder: LadderDef,
    initialS: number,
    pelvisPos: THREE.Vector3,
    currentYaw: number,
    p: AnthropometryConfig
  ): void {
    const h = p.footSoleOffset / 0.08;
    this.ladder = ladder;
    this.phase = 'climbing';
    this.progressS = THREE.MathUtils.clamp(initialS, 0.90 * h, ladder.length - 0.38 * h);
    this.currentYaw = currentYaw;
    this.targetYaw = Math.atan2(ladder.climbFwd.x, ladder.climbFwd.z);
    this.slideSpeed = 0;
    this.slideSoundTimer = 0;

    this.initLimbsAtPelvisS(ladder, this.progressS, p);

    const standOff = this.getStandOff(ladder, h);
    getLadderWorldPoint(ladder, this.progressS, 0, standOff, this.pose.targetPelvisPos);
    this.prevPelvisPos.copy(pelvisPos);
    this.pose.targetPelvisVel.set(0, 0, 0);
    this.pose.active = true;
    this.pose.locomotionState = 'ladder_climb';

    if (ladder.isFlexible) {
      injectLadderImpulse(ladder, -0.28, 0.06, -0.07);
    }
  }

  private initLimbsAtPelvisS(ladder: LadderDef, pelvisS: number, p: AnthropometryConfig): void {
    const h = p.footSoleOffset / 0.08;
    const legReach = p.thighLen + p.shinLen;
    const baseFootS = Math.max(0.08, pelvisS - legReach * 0.80);
    const baseHandS = Math.min(ladder.length - 0.06, pelvisS + 0.52 * h);

    const rFootIdx = getNearestRungIndex(ladder, baseFootS);
    const nextFootIdx = Math.min(ladder.rungPositions.length - 1, rFootIdx + 1);
    const lFootIdx =
      pelvisS - ladder.rungPositions[nextFootIdx] >= legReach * 0.45 ? nextFootIdx : rFootIdx;
    const lHandIdx = getNearestRungIndex(ladder, baseHandS);
    const rHandIdx = Math.min(ladder.rungPositions.length - 1, lHandIdx + 1);

    // 0=LHand, 1=RFoot, 2=RHand, 3=LFoot
    const initIdx = [lHandIdx, rFootIdx, rHandIdx, lFootIdx];
    for (let i = 0; i < 4; i++) {
      const idx = i as 0 | 1 | 2 | 3;
      this.limbRungIdx[i] = initIdx[i];
      this.limbCurS[i] = this.computeLimbGoal(ladder, idx, initIdx[i], p, this.limbPlantedPos[i]);
      this.limbCurPos[i].copy(this.limbPlantedPos[i]);
      this.limbFromPos[i].copy(this.limbPlantedPos[i]);
      this.limbNextPos[i].copy(this.limbPlantedPos[i]);
    }
    this.activeLimb = -1;
    this.lastLimb = 3;
    this.swingT = 0;
  }

  private startTopMount(
    ladder: LadderDef,
    pelvisPos: THREE.Vector3,
    currentYaw: number,
    lFootPos: THREE.Vector3,
    rFootPos: THREE.Vector3,
    p: AnthropometryConfig
  ): void {
    this.ladder = ladder;
    this.phase = 'mount_top';
    this.transProgress = 0;
    this.transDuration = 1.05;
    this.transStartYaw = currentYaw;
    this.currentYaw = currentYaw;
    this.targetYaw = Math.atan2(ladder.climbFwd.x, ladder.climbFwd.z);
    this.transLeadSide = lFootPos.y >= rFootPos.y ? -1 : 1;
    this.transStartPelvis.copy(pelvisPos);
    this.transStartLFoot.copy(lFootPos);
    this.transStartRFoot.copy(rFootPos);
    this.prevPelvisPos.copy(pelvisPos);

    const h = p.footSoleOffset / 0.08;
    const ladYaw = this.targetYaw;
    const fX = Math.sin(ladYaw), fZ = Math.cos(ladYaw);
    const rX = Math.cos(ladYaw), rZ = -Math.sin(ladYaw);
    this.transStartLHand.set(
      pelvisPos.x - rX * p.shoulderHalfWidth + fX * 0.10 * h,
      pelvisPos.y + 0.05 * h,
      pelvisPos.z - rZ * p.shoulderHalfWidth + fZ * 0.10 * h
    );
    this.transStartRHand.set(
      pelvisPos.x + rX * p.shoulderHalfWidth + fX * 0.10 * h,
      pelvisPos.y + 0.05 * h,
      pelvisPos.z + rZ * p.shoulderHalfWidth + fZ * 0.10 * h
    );

    this.pose.active = true;
    this.pose.locomotionState = 'ladder_mount_top';
    this.pose.targetPelvisPos.copy(pelvisPos);
    this.pose.targetPelvisVel.set(0, 0, 0);
  }

  private startTopOut(ladder: LadderDef, pelvisPos: THREE.Vector3): void {
    this.ladder = ladder;
    this.phase = 'top_out';
    this.transProgress = 0;
    this.transDuration = 0.92;
    this.transStartPelvis.copy(pelvisPos);
    this.prevPelvisPos.copy(pelvisPos);
    this.transStartLFoot.copy(this.limbCurPos[3]);
    this.transStartRFoot.copy(this.limbCurPos[1]);
    this.transStartLHand.copy(this.limbCurPos[0]);
    this.transStartRHand.copy(this.limbCurPos[2]);
    this.transLeadSide = this.limbCurPos[3].y >= this.limbCurPos[1].y ? -1 : 1;
    this.targetYaw = Math.atan2(ladder.climbFwd.x, ladder.climbFwd.z);
    this.pose.locomotionState = 'ladder_top_out';
  }

  public jumpOff(outLaunchVel: THREE.Vector3): void {
    const lad = this.ladder;
    if (lad) {
      outLaunchVel.copy(lad.outHoriz).multiplyScalar(2.7);
      outLaunchVel.y = 5.6;
      if (lad.isFlexible) {
        injectLadderImpulse(lad, -0.75, 0, 0);
      }
    } else {
      outLaunchVel.set(0, 5.2, 0);
    }
    this.phase = 'none';
    this.ladder = null;
    this.cooldown = 0.55;
    this.pose.active = false;
  }

  public cancel(cooldown = 0.45): void {
    this.phase = 'none';
    this.ladder = null;
    this.cooldown = Math.max(this.cooldown, cooldown);
    this.pose.active = false;
  }

  public update(
    dt: number,
    p: AnthropometryConfig,
    pelvisPos: THREE.Vector3,
    vertInput: number,
    latInput: number,
    wantsSprint = false
  ): { dismountedBottom: boolean; completedTopOut: boolean } {
    this.pose.rungEventKind = null;
    this.pose.rungEventStrength = 0;
    this.pose.slideEvent = false;
    this.pose.lFootPitchOffset = this.pose.rFootPitchOffset = 0;

    if (!this.ladder || this.phase === 'none') {
      this.pose.active = false;
      return { dismountedBottom: false, completedTopOut: false };
    }

    if (this.phase === 'top_out') {
      return this.updateTopOut(dt, p);
    }
    if (this.phase === 'mount_top') {
      return this.updateMountTop(dt, p);
    }
    if (this.phase === 'sliding') {
      return this.updateRailSlide(dt, p, vertInput, wantsSprint);
    }
    return this.updateClimbing(dt, p, pelvisPos, vertInput, latInput, wantsSprint);
  }

  private updateClimbing(
    dt: number,
    p: AnthropometryConfig,
    pelvisPos: THREE.Vector3,
    vertInput: number,
    latInput: number,
    wantsSprint = false
  ): { dismountedBottom: boolean; completedTopOut: boolean } {
    const lad = this.ladder!;
    const h = p.footSoleOffset / 0.08;
    const standOff = this.getStandOff(lad, h);
    const cmd = Math.abs(vertInput) > 0.08 ? THREE.MathUtils.clamp(vertInput, -1, 1) : 0;

    // 1. Check bottom dismount
    const bottomDismountS = 0.58 * h;
    if (cmd < -0.15 && this.progressS <= bottomDismountS) {
      getLadderWorldPoint(lad, 0.15 * h, 0, standOff + 0.12 * h, _pt);
      this.pose.lFootTarget.copy(_pt).addScaledVector(lad.climbRight, -p.hipHalfWidth);
      this.pose.lFootTarget.y = lad.bottomFloorY + p.footSoleOffset;
      this.pose.rFootTarget.copy(_pt).addScaledVector(lad.climbRight, p.hipHalfWidth);
      this.pose.rFootTarget.y = lad.bottomFloorY + p.footSoleOffset;
      if (lad.isFlexible) {
        injectLadderImpulse(lad, 0.25, 0, 0);
      }
      this.phase = 'none';
      this.ladder = null;
      this.cooldown = 0.52;
      this.pose.active = false;
      this.pose.locomotionState = 'idle';
      this.pose.lFootRoll = 0;
      this.pose.rFootRoll = 0;
      this.pose.footRoll = 0;
      return { dismountedBottom: true, completedTopOut: false };
    }

    // 1b. Transition into fast outer-rail sliding when eligible and holding Sprint + Down
    if (lad.supportsRailSlide && wantsSprint && cmd < -0.15 && this.progressS > bottomDismountS + 0.15 * h) {
      this.phase = 'sliding';
      this.activeLimb = -1;
      this.slideSpeed = 1.45 * h;
      this.slideSoundTimer = 0.01;
      return this.updateRailSlide(dt, p, vertInput, wantsSprint);
    }

    // 2. Check top-out transition at upper rungs
    const topOutS = lad.length - 0.30 * h;
    if (cmd > 0.08 && this.progressS >= topOutS) {
      this.startTopOut(lad, pelvisPos);
      return this.updateTopOut(dt, p);
    }

    // 3. Advance progress along ladder axis
    const fastAscent = wantsSprint && cmd > 0.08;
    const allowRungSkip = fastAscent || cmd < 0; // Preserve existing controlled descent.
    const speedUp = lad.kind === 'rope_ladder' ? 1.05 * h : lad.kind === 'steep_ship' ? 1.24 * h : 1.15 * h;
    const speedDown = lad.kind === 'rope_ladder' ? 1.00 * h : 1.12 * h;
    // A four-beat climb must not advance faster than the contact cycle can support.
    const stepDur = (lad.kind === 'rope_ladder' ? 0.15 : 0.115) * (fastAscent ? 0.86 : 1);
    const legReach = p.thighLen + p.shinLen;
    const armReach = p.upperArmLen + p.forearmLen;
    // Leave more extension reserve on swaying ladders.
    const maxFootSpan = legReach * (lad.isFlexible ? 0.65 : 0.71);
    const maxHandSpan = armReach * (lad.isFlexible ? 0.82 : 0.90);
    const footStride = allowRungSkip && 2 * lad.rungSpacing <= maxFootSpan ? 2 : 1;
    const handStride = allowRungSkip && 2 * lad.rungSpacing <= maxHandSpan ? 2 : 1;
    // One limb moves at a time. Count two hands and two feet, with shorter
    // spacing/limbs requiring more contacts for the same body displacement.
    const contactSpeed = lad.rungSpacing / (stepDur * (2 / footStride + 2 / handStride)) * 0.82;
    const climbRate = cmd > 0 ? cmd * Math.min(speedUp * (fastAscent ? 1.36 : 1), contactSpeed) : cmd < 0 ? cmd * Math.min(speedDown, contactSpeed) : 0;
    const ascending = cmd > 0.08;
    const footSwing = this.activeLimb === 1 || this.activeLimb === 3;
    // Keep forward progress, but let the visible lift follow the planted foot's
    // push instead of pulling the torso at an exact constant rate like an elevator.
    const beat = footSwing ? 0.82 + 0.22 * this.swingT : 1.13;
    this.ascentDrive = ascending ? dampValue(this.ascentDrive, beat, 18, dt) : 1;
    this.progressS = THREE.MathUtils.clamp(
      this.progressS + climbRate * this.ascentDrive * dt,
      bottomDismountS - 0.04 * h,
      lad.length - 0.26 * h
    );

    // Subtle dynamic sway on flexible rope ladder
    if (lad.isFlexible) {
      const frac = THREE.MathUtils.clamp(this.progressS / lad.length, 0, 1);
      lad.targetBowOffset = -0.075 * h * Math.sin(Math.PI * frac);
      if (Math.abs(latInput) > 0.1) {
        injectLadderImpulse(lad, 0, latInput * 0.45 * dt, lad.targetBowOffset);
      }
    }

    // 4. Refresh currently planted limb world positions (essential when rope ladder sways!)
    for (let i = 0; i < 4; i++) {
      const idx = i as 0 | 1 | 2 | 3;
      this.limbCurS[i] = this.computeLimbGoal(lad, idx, this.limbRungIdx[i], p, this.limbPlantedPos[i]);
      if (this.activeLimb !== i) {
        this.limbCurPos[i].copy(this.limbPlantedPos[i]);
      } else {
        // Keep destination synced with live swaying rungs
        const nextIdx = this.nextTargetRungForLimb(lad, idx, climbRate >= 0 ? 1 : -1, p);
        this.computeLimbGoal(lad, idx, nextIdx, p, this.limbNextPos[i]);
      }
    }

    // 5. 4-Beat Contralateral Limb Stepping (LHand -> RFoot -> RHand -> LFoot)
    const nomFootDrop = legReach * 0.67;
    const nomFootS = THREE.MathUtils.clamp(this.progressS - nomFootDrop, 0.06, lad.length - 0.25);
    const nomHandS = THREE.MathUtils.clamp(this.progressS + 0.52 * h, 0.35, lad.length - 0.04);
    const minLandDrop = legReach * 0.42;

    if (this.activeLimb === -1) {
      const moveSign = climbRate >= 0 ? 1 : -1;
      const dirSign = climbRate < -0.05 ? -1 : 1;
      const predictedS = this.progressS + climbRate * stepDur * 0.55;
      let bestScore = -Infinity;
      let chosen: 0 | 1 | 2 | 3 | null = null;
      let chosenRung = 0;
      for (let k = 1; k <= 4; k++) {
        const idx = ((this.lastLimb + k) % 4) as 0 | 1 | 2 | 3;
        const isHand = LIMB_IS_HAND[idx];
        const idealS = isHand ? nomHandS : nomFootS;
        const lagS = (idealS - this.limbCurS[idx]) * moveSign;
        const curRung = this.limbRungIdx[idx];
        let nextRung = curRung + dirSign;
        if (nextRung < 0 || nextRung >= lad.rungPositions.length) continue;

        const leap = curRung + dirSign * 2;
        const canConsiderLeap = allowRungSkip && leap > 0 && leap < lad.rungPositions.length - 1 &&
          Math.abs(climbRate) > 0.06 &&
          Math.abs(lad.rungPositions[leap] - this.limbCurS[idx]) <= (isHand ? maxHandSpan : maxFootSpan) + 1e-6;
        if (canConsiderLeap) {
          const landDrop = predictedS - lad.rungPositions[leap];
          const side = LIMB_SIDE[idx];
          getLadderWorldPoint(lad, predictedS, side * (isHand ? p.shoulderHalfWidth : p.hipHalfWidth), standOff, _rel);
          if (isHand) {
            const lean = lad.tiltRad * 0.72 + 0.10;
            _rel.addScaledVector(_up, Math.cos(lean) * p.spineLen * 0.96)
              .addScaledVector(lad.climbFwd, Math.sin(lean) * p.spineLen * 0.96);
          }
          this.computeLimbGoal(lad, idx, leap, p, _tmpGoal);
          const landingReach = (isHand ? armReach : legReach) * (lad.isFlexible ? 0.91 : 0.95);
          const hasRoom = isHand || landDrop >= minLandDrop;
          if (hasRoom && _rel.distanceToSquared(_tmpGoal) <= landingReach * landingReach) {
            nextRung = leap;
          } else if (!isHand && dirSign > 0 && !hasRoom) {
            // Reserve the longer step while this foot still has comfortable
            // extension. Other limbs can move meanwhile; never drag a foot
            // along behind the body just to wait for a skip.
            this.computeLimbGoal(lad, idx, curRung, p, _tmpGoal);
            if (_rel.distanceToSquared(_tmpGoal) < (legReach * 0.81) ** 2) continue;
          }
        }

        if (!isHand && dirSign > 0 && nextRung !== leap &&
            predictedS - lad.rungPositions[nextRung] < minLandDrop) continue;
        const score = lagS + (k === 1 ? (ascending ? 0.10 : 0.05) * h : 0);
        if (score > bestScore) {
          bestScore = score;
          chosen = idx;
          chosenRung = nextRung;
        }
      }
      if (chosen !== null && bestScore > (Math.abs(climbRate) > 0.06 ? 0.015 : lad.rungSpacing * 0.85)) {
        this.activeLimb = chosen;
        this.lastLimb = chosen;
        this.swingT = 0;
        this.limbFromPos[chosen].copy(this.limbPlantedPos[chosen]);
        this.limbRungIdx[chosen] = chosenRung;
        this.computeLimbGoal(lad, chosen, chosenRung, p, this.limbNextPos[chosen]);
      }
    }

    if (this.activeLimb !== -1) {
      const idx = this.activeLimb;
      const speedScale = THREE.MathUtils.clamp(Math.abs(climbRate) / (1.05 * h), 1.0, 1.45);
      this.swingT = Math.min(1, this.swingT + (dt / stepDur) * speedScale);
      const handSwing = LIMB_IS_HAND[idx];
      const u = THREE.MathUtils.smoothstep(this.swingT, ascending ? (handSwing ? 0.12 : 0.18) : 0, 1);
      // Clear the rung before lifting, and return toward it before taking load.
      const clearance = ascending
        ? THREE.MathUtils.smoothstep(this.swingT, 0, 0.24) * (1 - THREE.MathUtils.smoothstep(this.swingT, 0.39, 1))
        : Math.sin(u * Math.PI);
      const arcOut = (handSwing ? 0.095 : 0.085) * h * clearance;
      if (ascending && !handSwing) {
        const ankleFlex = 0.19 * clearance;
        if (idx === 3) this.pose.lFootPitchOffset = -ankleFlex;
        else this.pose.rFootPitchOffset = -ankleFlex;
      }

      this.limbCurPos[idx]
        .copy(this.limbFromPos[idx])
        .lerp(this.limbNextPos[idx], u)
        .addScaledVector(lad.outNormal, arcOut);

      if (this.swingT >= 1.0) {
        this.limbCurPos[idx].copy(this.limbNextPos[idx]);
        this.limbPlantedPos[idx].copy(this.limbNextPos[idx]);
        this.pose.rungEventKind = lad.kind;
        this.pose.rungEventStrength = LIMB_IS_HAND[idx] ? 0.35 : 0.65;
        if (lad.isFlexible) {
          const sideSign = LIMB_SIDE[idx];
          injectLadderImpulse(lad, LIMB_IS_HAND[idx] ? -0.14 : 0.18, sideSign * 0.11, lad.targetBowOffset);
        }
        this.activeLimb = -1;
      }
    }

    // 6. Pelvis position, velocity, and body frame
    const legacySway = this.activeLimb !== -1
      ? -LIMB_SIDE[this.activeLimb] * 0.028 * h * Math.sin(this.swingT * Math.PI)
      : 0;
    const supportSide = this.activeLimb === 1 ? -1 : this.activeLimb === 3 ? 1
      : THREE.MathUtils.clamp((this.limbCurS[1] - this.limbCurS[3]) / lad.rungSpacing, -1, 1);
    this.ascentLoadShift = ascending
      ? dampValue(this.ascentLoadShift, supportSide * 0.053 * h, 13, dt) : 0;
    const latSway = ascending ? this.ascentLoadShift : legacySway;
    const bodyIn = ascending ? 0.014 * h * Math.max(0, this.ascentDrive - 0.80) / 0.33 : 0;
    getLadderWorldPoint(lad, this.progressS, latSway, standOff - bodyIn, this.pose.targetPelvisPos);

    const invDt = 1 / Math.max(1e-4, dt);
    this.pose.targetPelvisVel
      .copy(this.pose.targetPelvisPos)
      .sub(this.prevPelvisPos)
      .multiplyScalar(invDt);
    if (this.pose.targetPelvisVel.lengthSq() > 25) this.pose.targetPelvisVel.setLength(5);
    this.prevPelvisPos.copy(this.pose.targetPelvisPos);

    this.targetYaw = Math.atan2(lad.climbFwd.x, lad.climbFwd.z);
    this.currentYaw = dampAngle(this.currentYaw, this.targetYaw, 14, dt);
    this.pose.targetYaw = this.currentYaw;

    // 7. Biomechanical spine & head posture adapted to ladder inclination
    const handDiff = THREE.MathUtils.clamp((this.limbCurPos[0].y - this.limbCurPos[2].y) / (0.30 * h), -1, 1);
    const handReach = this.activeLimb === 0 ? 1 : this.activeLimb === 2 ? -1 : 0;
    const targetShoulderTwist = handDiff * (ascending ? 0.07 : 0.13) + handReach *
      (ascending ? 0.10 * Math.sin(this.swingT * Math.PI) : 0.14);
    const targetPelvisTwist = ascending ? -targetShoulderTwist * 0.38
      : handDiff * 0.06 + (this.activeLimb === 1 ? -0.09 : this.activeLimb === 3 ? 0.09 : 0);
    const targetList = ascending ? latSway * 0.36
      : this.activeLimb === 1 ? -0.032 : this.activeLimb === 3 ? 0.032 : 0;

    this.pose.shoulderTwist = dampValue(this.pose.shoulderTwist, targetShoulderTwist, 11, dt);
    this.pose.pelvisTwist = dampValue(this.pose.pelvisTwist, targetPelvisTwist, 11, dt);
    this.pose.pelvicList = dampValue(this.pose.pelvicList, targetList, 11, dt);
    this.pose.weightShift = dampValue(this.pose.weightShift, latSway, 11, dt);

    // Torso aligns subtly with ladder axis (tilts slightly into angled ladders, upright on vertical/steep)
    const leanAlongLadder = lad.kind === 'rope_ladder' ? 0.14 : lad.tiltRad * 0.72 + 0.10;
    _chestDir
      .copy(_up)
      .multiplyScalar(Math.cos(leanAlongLadder))
      .addScaledVector(lad.climbFwd, Math.sin(leanAlongLadder))
      .normalize();
    this.pose.chestOffset
      .copy(_chestDir)
      .multiplyScalar(p.spineLen * 0.96)
      .addScaledVector(lad.climbRight, this.pose.weightShift * 0.8);

    const lookFwd = climbRate < -0.1 ? 0.08 : 0.02;
    this.pose.headOffset
      .set(0, p.neckLen * 0.96, 0)
      .addScaledVector(lad.climbFwd, lookFwd * h);

    // 8. Solve Arms & Legs IK onto rung / handrail targets
    _shoulderEst.copy(this.pose.targetPelvisPos).add(this.pose.chestOffset);
    _lShoulderEst.copy(_shoulderEst).addScaledVector(lad.climbRight, -p.shoulderHalfWidth);
    _rShoulderEst.copy(_shoulderEst).addScaledVector(lad.climbRight, p.shoulderHalfWidth);
    _lHipEst.copy(this.pose.targetPelvisPos).addScaledVector(lad.climbRight, -p.hipHalfWidth);
    _rHipEst.copy(this.pose.targetPelvisPos).addScaledVector(lad.climbRight, p.hipHalfWidth);

    const solveLadArm = (
      shoulder: THREE.Vector3,
      goal: THREE.Vector3,
      side: -1 | 1,
      isSwing: boolean,
      outElbow: THREE.Vector3,
      outHand: THREE.Vector3,
      outNorm: THREE.Vector3
    ): boolean => {
      _armPole
        .copy(lad.outNormal)
        .multiplyScalar(0.45)
        .addScaledVector(lad.climbRight, side * 0.35)
        .addScaledVector(_up, -0.82)
        .normalize();
      solveTwoBoneIK(shoulder, goal, _armPole, p.upperArmLen, p.forearmLen, outElbow, outHand, 0.995, ELBOW_LIMITS);
      if (lad.hasSideHandrails) {
        outNorm.copy(lad.climbRight).multiplyScalar(-side);
      } else {
        outNorm.copy(lad.outNormal);
      }
      return !isSwing && outHand.distanceToSquared(goal) < 0.004;
    };

    this.pose.lHandContactActive = solveLadArm(
      _lShoulderEst,
      this.limbCurPos[0],
      -1,
      this.activeLimb === 0,
      this.pose.lElbowTarget,
      this.pose.lHandTarget,
      this.pose.lHandPalmNormal
    );
    this.pose.rHandContactActive = solveLadArm(
      _rShoulderEst,
      this.limbCurPos[2],
      1,
      this.activeLimb === 2,
      this.pose.rElbowTarget,
      this.pose.rHandTarget,
      this.pose.rHandPalmNormal
    );

    const solveLadLeg = (
      hip: THREE.Vector3,
      goal: THREE.Vector3,
      side: -1 | 1,
      outKnee: THREE.Vector3,
      outFoot: THREE.Vector3
    ) => {
      _kneePole
        .copy(lad.climbFwd)
        .multiplyScalar(0.95)
        .addScaledVector(lad.climbRight, side * 0.07)
        .addScaledVector(_up, 0.28)
        .normalize();
      solveTwoBoneIK(hip, goal, _kneePole, p.thighLen, p.shinLen, outKnee, outFoot, 0.992, KNEE_LIMITS);
    };

    solveLadLeg(_lHipEst, this.limbCurPos[3], -1, this.pose.lKneeTarget, this.pose.lFootTarget);
    solveLadLeg(_rHipEst, this.limbCurPos[1], 1, this.pose.rKneeTarget, this.pose.rFootTarget);

    this.pose.footPitch = lad.kind === 'steep_ship' ? 0.08 : THREE.MathUtils.clamp(0.42 - lad.tiltRad * 0.65, 0.14, 0.45);
    this.pose.footRoll = 0;
    this.pose.lFootRoll = 0;
    this.pose.rFootRoll = 0;
    this.pose.locomotionState = cmd < -0.10 ? 'ladder_descend' : 'ladder_climb';
    this.pose.active = true;

    return { dismountedBottom: false, completedTopOut: false };
  }

  private updateRailSlide(
    dt: number,
    p: AnthropometryConfig,
    vertInput: number,
    wantsSprint: boolean
  ): { dismountedBottom: boolean; completedTopOut: boolean } {
    const lad = this.ladder!;
    const h = p.footSoleOffset / 0.08;
    const cmd = Math.abs(vertInput) > 0.08 ? THREE.MathUtils.clamp(vertInput, -1, 1) : 0;
    const bottomDismountS = 0.58 * h;

    // If user releases Sprint or stops holding Down mid-ladder, grab back onto rungs cleanly
    if (!lad.supportsRailSlide || !wantsSprint || cmd > -0.12) {
      this.phase = 'climbing';
      this.slideSpeed = 0;
      this.initLimbsAtPelvisS(lad, this.progressS, p);
      this.pose.rungEventKind = lad.kind;
      this.pose.rungEventStrength = 0.62;
      this.pose.lFootRoll = 0;
      this.pose.rFootRoll = 0;
      this.pose.footRoll = 0;
      return this.updateClimbing(dt, p, this.pose.targetPelvisPos, vertInput, 0, false);
    }

    const standOff = this.getStandOff(lad, h) - 0.03 * h;
    const maxSlideSpeed = lad.kind === 'vertical_steel' ? 4.35 * h : 3.75 * h;
    this.slideSpeed = dampValue(this.slideSpeed, maxSlideSpeed, 8.5, dt);
    this.progressS = Math.max(bottomDismountS - 0.02 * h, this.progressS - this.slideSpeed * dt);

    if (this.progressS <= bottomDismountS) {
      getLadderWorldPoint(lad, 0.15 * h, 0, standOff + 0.15 * h, _pt);
      this.pose.lFootTarget.copy(_pt).addScaledVector(lad.climbRight, -p.hipHalfWidth);
      this.pose.lFootTarget.y = lad.bottomFloorY + p.footSoleOffset;
      this.pose.rFootTarget.copy(_pt).addScaledVector(lad.climbRight, p.hipHalfWidth);
      this.pose.rFootTarget.y = lad.bottomFloorY + p.footSoleOffset;
      this.pose.rungEventKind = lad.kind;
      this.pose.rungEventStrength = 0.72;
      this.phase = 'none';
      this.ladder = null;
      this.cooldown = 0.52;
      this.slideSpeed = 0;
      this.pose.active = false;
      this.pose.locomotionState = 'idle';
      this.pose.lFootRoll = 0;
      this.pose.rFootRoll = 0;
      this.pose.footRoll = 0;
      return { dismountedBottom: true, completedTopOut: false };
    }

    this.slideSoundTimer -= dt;
    if (this.slideSoundTimer <= 0) {
      this.pose.slideEvent = true;
      this.slideSoundTimer = 0.115;
    }

    getLadderWorldPoint(lad, this.progressS, 0, standOff, this.pose.targetPelvisPos);
    const invDt = 1 / Math.max(1e-4, dt);
    this.pose.targetPelvisVel.copy(this.pose.targetPelvisPos).sub(this.prevPelvisPos).multiplyScalar(invDt);
    if (this.pose.targetPelvisVel.lengthSq() > 49) this.pose.targetPelvisVel.setLength(7);
    this.prevPelvisPos.copy(this.pose.targetPelvisPos);

    this.targetYaw = Math.atan2(lad.climbFwd.x, lad.climbFwd.z);
    this.currentYaw = dampAngle(this.currentYaw, this.targetYaw, 14, dt);
    this.pose.targetYaw = this.currentYaw;
    this.pose.pelvisTwist = dampValue(this.pose.pelvisTwist, 0, 12, dt);
    this.pose.shoulderTwist = dampValue(this.pose.shoulderTwist, 0, 12, dt);
    this.pose.pelvicList = dampValue(this.pose.pelvicList, 0, 12, dt);
    this.pose.weightShift = dampValue(this.pose.weightShift, 0, 12, dt);

    const leanAlongLadder = lad.tiltRad * 0.55 + 0.05;
    _chestDir
      .copy(_up)
      .multiplyScalar(Math.cos(leanAlongLadder))
      .addScaledVector(lad.climbFwd, Math.sin(leanAlongLadder))
      .normalize();
    this.pose.chestOffset.copy(_chestDir).multiplyScalar(p.spineLen * 0.96);
    this.pose.headOffset.set(0, p.neckLen * 0.96, 0).addScaledVector(lad.climbFwd, 0.07 * h);

    // Hands & boots clamp directly along the outer vertical side rails
    _shoulderEst.copy(this.pose.targetPelvisPos).add(this.pose.chestOffset);
    _lShoulderEst.copy(_shoulderEst).addScaledVector(lad.climbRight, -p.shoulderHalfWidth);
    _rShoulderEst.copy(_shoulderEst).addScaledVector(lad.climbRight, p.shoulderHalfWidth);
    _lHipEst.copy(this.pose.targetPelvisPos).addScaledVector(lad.climbRight, -p.hipHalfWidth);
    _rHipEst.copy(this.pose.targetPelvisPos).addScaledVector(lad.climbRight, p.hipHalfWidth);

    const handS = Math.min(lad.length + Math.max(0, lad.topExtensionHeight) - 0.05, this.progressS + 0.44 * h);
    const railHandLat = lad.width * 0.5 + 0.018 * h;
    const solveSlideHand = (
      side: -1 | 1,
      shoulder: THREE.Vector3,
      outElbow: THREE.Vector3,
      outHand: THREE.Vector3,
      outNorm: THREE.Vector3
    ) => {
      getLadderWorldPoint(lad, handS, side * railHandLat, 0.01 * h, _handGoal);
      _armPole
        .copy(lad.outNormal)
        .multiplyScalar(0.45)
        .addScaledVector(lad.climbRight, side * 0.42)
        .addScaledVector(_up, -0.78)
        .normalize();
      solveTwoBoneIK(shoulder, _handGoal, _armPole, p.upperArmLen, p.forearmLen, outElbow, outHand, 0.992, ELBOW_LIMITS);
      outNorm.copy(lad.climbRight).multiplyScalar(-side);
    };

    solveSlideHand(-1, _lShoulderEst, this.pose.lElbowTarget, this.pose.lHandTarget, this.pose.lHandPalmNormal);
    solveSlideHand(1, _rShoulderEst, this.pose.rElbowTarget, this.pose.rHandTarget, this.pose.rHandPalmNormal);
    this.pose.lHandContactActive = true;
    this.pose.rHandContactActive = true;

    const legReach = p.thighLen + p.shinLen;
    const lFootS = Math.max(0.08, this.progressS - legReach * 0.68);
    const rFootS = Math.max(0.08, this.progressS - legReach * 0.74);
    const railFootLat = lad.width * 0.5 + 0.026 * h;
    const footNorm = 0.028 * h;

    const solveSlideFoot = (
      side: -1 | 1,
      footS: number,
      hip: THREE.Vector3,
      outKnee: THREE.Vector3,
      outFoot: THREE.Vector3
    ) => {
      getLadderWorldPoint(lad, footS, side * railFootLat, footNorm, _footGoal);
      _kneePole
        .copy(lad.climbFwd)
        .multiplyScalar(0.90)
        .addScaledVector(lad.climbRight, side * 0.18)
        .addScaledVector(_up, 0.18)
        .normalize();
      solveTwoBoneIK(hip, _footGoal, _kneePole, p.thighLen, p.shinLen, outKnee, outFoot, 0.992, KNEE_LIMITS);
    };

    solveSlideFoot(-1, lFootS, _lHipEst, this.pose.lKneeTarget, this.pose.lFootTarget);
    solveSlideFoot(1, rFootS, _rHipEst, this.pose.rKneeTarget, this.pose.rFootTarget);

    this.pose.footPitch = 0.16;
    this.pose.footRoll = 0;
    this.pose.lFootRoll = 0.20;
    this.pose.rFootRoll = -0.20;
    this.pose.locomotionState = 'ladder_slide';
    this.pose.active = true;

    return { dismountedBottom: false, completedTopOut: false };
  }

  private nextTargetRungForLimb(ladder: LadderDef, limbIdx: 0 | 1 | 2 | 3, _dir: number, _p: AnthropometryConfig): number {
    return THREE.MathUtils.clamp(this.limbRungIdx[limbIdx], 0, ladder.rungPositions.length - 1);
  }

  private updateTopOut(dt: number, p: AnthropometryConfig): { dismountedBottom: boolean; completedTopOut: boolean } {
    const lad = this.ladder!;
    const h = p.footSoleOffset / 0.08;
    this.transProgress = Math.min(1, this.transProgress + dt / this.transDuration);
    const t = this.transProgress;

    _lipCenter.set(lad.topCenter.x, lad.topDeckY, lad.topCenter.z);
    const topStandForward = (lad.kind === 'rope_ladder' ? 0.68 : 0.58) * h;
    _standTarget
      .copy(_lipCenter)
      .addScaledVector(lad.climbFwd, topStandForward)
      .addScaledVector(_up, p.standingPelvisHeight - 0.02 * h);

    // 1. Pelvis trajectory: rise above top lip first, then glide forward onto platform, then stand upright
    const risePelvisPos = _pt
      .copy(_lipCenter)
      .addScaledVector(lad.outHoriz, 0.22 * h)
      .addScaledVector(_up, 0.44 * h);
    const lipMidPos = _rel
      .copy(_lipCenter)
      .addScaledVector(lad.climbFwd, 0.16 * h)
      .addScaledVector(_up, 0.68 * h);

    if (t < 0.36) {
      const u = THREE.MathUtils.smoothstep(t / 0.36, 0, 1);
      this.pose.targetPelvisPos.lerpVectors(this.transStartPelvis, risePelvisPos, u);
    } else if (t < 0.72) {
      const u = THREE.MathUtils.smoothstep((t - 0.36) / 0.36, 0, 1);
      this.pose.targetPelvisPos.lerpVectors(risePelvisPos, lipMidPos, u);
    } else {
      const u = THREE.MathUtils.smoothstep((t - 0.72) / 0.28, 0, 1);
      this.pose.targetPelvisPos.lerpVectors(lipMidPos, _standTarget, u);
    }

    const invDt = 1 / Math.max(1e-4, dt);
    this.pose.targetPelvisVel.copy(this.pose.targetPelvisPos).sub(this.prevPelvisPos).multiplyScalar(invDt);
    if (this.pose.targetPelvisVel.lengthSq() > 25) this.pose.targetPelvisVel.setLength(5);
    this.prevPelvisPos.copy(this.pose.targetPelvisPos);

    this.targetYaw = Math.atan2(lad.climbFwd.x, lad.climbFwd.z);
    this.currentYaw = dampAngle(this.currentYaw, this.targetYaw, 14, dt);
    this.pose.targetYaw = this.currentYaw;
    this.pose.pelvisTwist = dampValue(this.pose.pelvisTwist, 0, 14, dt);
    this.pose.shoulderTwist = dampValue(this.pose.shoulderTwist, 0, 14, dt);
    this.pose.pelvicList = dampValue(this.pose.pelvicList, 0, 14, dt);
    this.pose.weightShift = 0;

    // Lean torso forward over deck during pull-up, then straighten upright
    const lean = t < 0.55
      ? THREE.MathUtils.lerp(0.18, 0.68, THREE.MathUtils.smoothstep(t, 0.1, 0.50))
      : THREE.MathUtils.lerp(0.68, 0.04, THREE.MathUtils.smoothstep(t, 0.55, 0.96));
    this.pose.chestOffset
      .set(0, p.spineLen * Math.cos(lean), 0)
      .addScaledVector(lad.climbFwd, p.spineLen * Math.sin(lean));
    this.pose.headOffset.set(0, p.neckLen * 0.98, 0).addScaledVector(lad.climbFwd, 0.04 * h);

    // 2. Hands: grip top safety rails (vertical_steel) OR press palms on top deck edge, then release
    _shoulderEst.copy(this.pose.targetPelvisPos).add(this.pose.chestOffset);
    _lShoulderEst.copy(_shoulderEst).addScaledVector(lad.climbRight, -p.shoulderHalfWidth);
    _rShoulderEst.copy(_shoulderEst).addScaledVector(lad.climbRight, p.shoulderHalfWidth);

    const useRails = lad.topExtensionHeight > 0.25;
    const solveTopHand = (
      side: -1 | 1,
      shoulder: THREE.Vector3,
      startHand: THREE.Vector3,
      outElbow: THREE.Vector3,
      outHand: THREE.Vector3,
      outNorm: THREE.Vector3
    ): boolean => {
      const spotX = _lipCenter.x + lad.climbFwd.x * (useRails ? 0.02 : 0.22 * h) + lad.climbRight.x * side * (useRails ? lad.width * 0.5 : p.shoulderHalfWidth);
      const spotY = lad.topDeckY + (useRails ? 0.56 * h : 0.06 * h);
      const spotZ = _lipCenter.z + lad.climbFwd.z * (useRails ? 0.02 : 0.22 * h) + lad.climbRight.z * side * (useRails ? lad.width * 0.5 : p.shoulderHalfWidth);

      const relX = shoulder.x + lad.climbRight.x * side * 0.06 * h + lad.climbFwd.x * 0.08 * h;
      const relY = shoulder.y - 0.44 * h;
      const relZ = shoulder.z + lad.climbRight.z * side * 0.06 * h + lad.climbFwd.z * 0.08 * h;

      if (t < 0.22) {
        const u = THREE.MathUtils.smoothstep(t / 0.22, 0, 1);
        _handGoal.set(
          THREE.MathUtils.lerp(startHand.x, spotX, u),
          THREE.MathUtils.lerp(startHand.y, spotY + 0.06 * h * Math.sin(u * Math.PI), u),
          THREE.MathUtils.lerp(startHand.z, spotZ, u)
        );
      } else if (t <= 0.66) {
        _handGoal.set(spotX, spotY, spotZ);
      } else {
        const u = THREE.MathUtils.smoothstep((t - 0.66) / 0.30, 0, 1);
        _handGoal.set(
          THREE.MathUtils.lerp(spotX, relX, u),
          THREE.MathUtils.lerp(spotY, relY, u),
          THREE.MathUtils.lerp(spotZ, relZ, u)
        );
      }

      _armPole
        .copy(lad.climbRight)
        .multiplyScalar(side * 0.58)
        .addScaledVector(lad.outHoriz, 0.72)
        .addScaledVector(_up, -0.30)
        .normalize();
      solveTwoBoneIK(shoulder, _handGoal, _armPole, p.upperArmLen, p.forearmLen, outElbow, outHand, 0.985, ELBOW_LIMITS);
      if (useRails) {
        outNorm.copy(lad.climbRight).multiplyScalar(-side);
      } else {
        outNorm.set(0, 1, 0);
      }
      return t >= 0.22 && t <= 0.66;
    };

    this.pose.lHandContactActive = solveTopHand(-1, _lShoulderEst, this.transStartLHand, this.pose.lElbowTarget, this.pose.lHandTarget, this.pose.lHandPalmNormal);
    this.pose.rHandContactActive = solveTopHand(1, _rShoulderEst, this.transStartRHand, this.pose.rElbowTarget, this.pose.rHandTarget, this.pose.rHandPalmNormal);

    // 3. Lead & Trail Feet step cleanly over the top lip onto the platform deck
    _lHipEst.copy(this.pose.targetPelvisPos).addScaledVector(lad.climbRight, -p.hipHalfWidth);
    _rHipEst.copy(this.pose.targetPelvisPos).addScaledVector(lad.climbRight, p.hipHalfWidth);

    const solveTopFoot = (
      side: -1 | 1,
      hip: THREE.Vector3,
      startFoot: THREE.Vector3,
      isLead: boolean,
      outKnee: THREE.Vector3,
      outFoot: THREE.Vector3
    ) => {
      const startT = isLead ? 0.26 : 0.46;
      const endT = isLead ? 0.68 : 0.90;
      const landDist = ((lad.kind === 'rope_ladder' ? 0.14 : 0) + (isLead ? 0.48 : 0.58)) * h;
      const deckY = lad.topDeckY + p.footSoleOffset;
      const apexY = lad.topDeckY + p.footSoleOffset + 0.14 * h;

      const clearX = _lipCenter.x + lad.outHoriz.x * 0.14 * h + lad.climbRight.x * side * p.hipHalfWidth;
      const clearZ = _lipCenter.z + lad.outHoriz.z * 0.14 * h + lad.climbRight.z * side * p.hipHalfWidth;
      const endX = _lipCenter.x + lad.climbFwd.x * landDist + lad.climbRight.x * side * p.hipHalfWidth;
      const endZ = _lipCenter.z + lad.climbFwd.z * landDist + lad.climbRight.z * side * p.hipHalfWidth;

      if (t < startT) {
        _footGoal.copy(startFoot);
      } else {
        const u = THREE.MathUtils.clamp((t - startT) / (endT - startT), 0, 1);
        if (u < 0.46) {
          const q = THREE.MathUtils.smoothstep(u / 0.46, 0, 1);
          _footGoal.set(
            THREE.MathUtils.lerp(startFoot.x, clearX, q),
            THREE.MathUtils.lerp(startFoot.y, apexY, q),
            THREE.MathUtils.lerp(startFoot.z, clearZ, q)
          );
        } else {
          const q = THREE.MathUtils.smoothstep((u - 0.46) / 0.54, 0, 1);
          _footGoal.set(
            THREE.MathUtils.lerp(clearX, endX, q),
            THREE.MathUtils.lerp(apexY, deckY, q),
            THREE.MathUtils.lerp(clearZ, endZ, q)
          );
        }
      }

      _kneePole.copy(lad.climbFwd).multiplyScalar(0.95).addScaledVector(lad.climbRight, side * 0.07).normalize();
      solveTwoBoneIK(hip, _footGoal, _kneePole, p.thighLen, p.shinLen, outKnee, outFoot, 0.996, KNEE_LIMITS);
    };

    solveTopFoot(-1, _lHipEst, this.transStartLFoot, this.transLeadSide === -1, this.pose.lKneeTarget, this.pose.lFootTarget);
    solveTopFoot(1, _rHipEst, this.transStartRFoot, this.transLeadSide === 1, this.pose.rKneeTarget, this.pose.rFootTarget);

    this.pose.footPitch = THREE.MathUtils.lerp(0.25, 0, THREE.MathUtils.smoothstep(t, 0.45, 0.92));
    this.pose.footRoll = 0;
    this.pose.lFootRoll = 0;
    this.pose.rFootRoll = 0;
    this.pose.locomotionState = 'ladder_top_out';
    this.pose.active = true;

    if (t >= 1.0) {
      this.pose.rungEventKind = lad.kind;
      this.pose.rungEventStrength = 0.7;
      this.phase = 'none';
      this.ladder = null;
      this.cooldown = 0.55;
      this.topMountCooldown = 0.95;
      this.pose.active = false;
      this.pose.locomotionState = 'idle';
      return { dismountedBottom: false, completedTopOut: true };
    }

    return { dismountedBottom: false, completedTopOut: false };
  }

  private updateMountTop(dt: number, p: AnthropometryConfig): { dismountedBottom: boolean; completedTopOut: boolean } {
    const lad = this.ladder!;
    const h = p.footSoleOffset / 0.08;
    const standOff = this.getStandOff(lad, h);
    this.transProgress = Math.min(1, this.transProgress + dt / this.transDuration);
    const t = this.transProgress;

    _lipCenter.set(lad.topCenter.x, lad.topDeckY, lad.topCenter.z);
    const ladYaw = Math.atan2(lad.climbFwd.x, lad.climbFwd.z);

    // Phase 0..0.42: Turn 180 deg to face ladder while crouching at top deck edge & reaching hands down
    const turnDiff = wrapAngle(ladYaw - this.transStartYaw);
    const turnU = THREE.MathUtils.smoothstep(t / 0.44, 0, 1);
    this.currentYaw = wrapAngle(this.transStartYaw + turnDiff * turnU);
    this.targetYaw = ladYaw;
    this.pose.targetYaw = this.currentYaw;

    // Target rungs at end of top-mount (pelvis around length - 0.58*h)
    const endS = Math.max(0.75 * h, lad.length - 0.58 * h);
    const endPelvis = getLadderWorldPoint(lad, endS, 0, standOff, _standTarget);

    const deckBack = (lad.kind === 'rope_ladder' ? 0.52 : 0.34) * h;
    const crouchPelvisMult = lad.topExtensionHeight > 0.25 || lad.hasSideHandrails ? 0.64 : 0.46;
    const crouchDeckPos = _pt
      .copy(_lipCenter)
      .addScaledVector(lad.climbFwd, deckBack)
      .addScaledVector(_up, p.standingPelvisHeight * crouchPelvisMult);
    const edgeDropPos = _rel
      .copy(_lipCenter)
      .addScaledVector(lad.outHoriz, standOff * 0.78)
      .addScaledVector(_up, 0.20 * h);

    if (t < 0.42) {
      const u = THREE.MathUtils.smoothstep(t / 0.42, 0, 1);
      this.pose.targetPelvisPos.lerpVectors(this.transStartPelvis, crouchDeckPos, u);
    } else if (t < 0.72) {
      const u = THREE.MathUtils.smoothstep((t - 0.42) / 0.30, 0, 1);
      this.pose.targetPelvisPos.lerpVectors(crouchDeckPos, edgeDropPos, u);
    } else {
      const u = THREE.MathUtils.smoothstep((t - 0.72) / 0.28, 0, 1);
      this.pose.targetPelvisPos.lerpVectors(edgeDropPos, endPelvis, u);
    }

    const invDt = 1 / Math.max(1e-4, dt);
    this.pose.targetPelvisVel.copy(this.pose.targetPelvisPos).sub(this.prevPelvisPos).multiplyScalar(invDt);
    if (this.pose.targetPelvisVel.lengthSq() > 25) this.pose.targetPelvisVel.setLength(5);
    this.prevPelvisPos.copy(this.pose.targetPelvisPos);

    this.pose.pelvisTwist = dampValue(this.pose.pelvisTwist, 0, 12, dt);
    this.pose.shoulderTwist = dampValue(this.pose.shoulderTwist, 0, 12, dt);
    this.pose.pelvicList = dampValue(this.pose.pelvicList, 0, 12, dt);
    this.pose.weightShift = 0;

    // Torso leans forward over hands as character backs onto the rungs
    const baseLean = lad.topExtensionHeight > 0.25 ? 0.16 : 0.24;
    const peakLeanAmp = lad.topExtensionHeight > 0.25 ? 0.44 : 0.68;
    const lean = Math.sin(THREE.MathUtils.clamp(t / 0.88, 0, 1) * Math.PI) * peakLeanAmp + baseLean;
    const bodyFwdX = Math.sin(this.currentYaw);
    const bodyFwdZ = Math.cos(this.currentYaw);
    const bodyRightX = Math.cos(this.currentYaw);
    const bodyRightZ = -Math.sin(this.currentYaw);

    this.pose.chestOffset.set(
      bodyFwdX * p.spineLen * Math.sin(lean),
      p.spineLen * Math.cos(lean),
      bodyFwdZ * p.spineLen * Math.sin(lean)
    );
    this.pose.headOffset.set(bodyFwdX * 0.06 * h, p.neckLen * 0.96, bodyFwdZ * 0.06 * h);

    // Target upper rung / rail goals aligned with climbing stance at handoff
    const topIdx = lad.rungPositions.length - 1;
    const rHandIdx = getNearestRungIndex(lad, Math.min(lad.length - 0.05, endS + 0.50 * h));
    const lHandIdx = Math.max(0, rHandIdx - 1);
    const rFootIdx = getNearestRungIndex(lad, Math.max(0.08, endS - 0.65 * h));
    const lFootIdx = Math.min(topIdx, rFootIdx + 1);

    _shoulderEst.copy(this.pose.targetPelvisPos).add(this.pose.chestOffset);
    _lShoulderEst.set(
      _shoulderEst.x - bodyRightX * p.shoulderHalfWidth,
      _shoulderEst.y,
      _shoulderEst.z - bodyRightZ * p.shoulderHalfWidth
    );
    _rShoulderEst.set(
      _shoulderEst.x + bodyRightX * p.shoulderHalfWidth,
      _shoulderEst.y,
      _shoulderEst.z + bodyRightZ * p.shoulderHalfWidth
    );

    const solveMountHand = (
      side: -1 | 1,
      shoulder: THREE.Vector3,
      startHand: THREE.Vector3,
      limbIdx: 0 | 2,
      rungIdx: number,
      outElbow: THREE.Vector3,
      outHand: THREE.Vector3,
      outNorm: THREE.Vector3
    ): boolean => {
      this.computeLimbGoal(lad, limbIdx, rungIdx, p, _tmpGoal);

      // Stage 1 hold on top safety rail / top handrail / deck lip while lowering hips over edge
      const holdFwd = lad.topExtensionHeight > 0.25 ? 0.02 : lad.hasSideHandrails ? 0.06 * h : deckBack - 0.22 * h;
      const holdLat = lad.topExtensionHeight > 0.25 || lad.hasSideHandrails ? side * lad.width * 0.5 : side * p.shoulderHalfWidth;
      const holdX = _lipCenter.x + lad.climbFwd.x * holdFwd + lad.climbRight.x * holdLat;
      const holdY = lad.topDeckY + (lad.topExtensionHeight > 0.25 ? 0.52 * h : lad.hasSideHandrails ? 0.42 * h : 0.05 * h);
      const holdZ = _lipCenter.z + lad.climbFwd.z * holdFwd + lad.climbRight.z * holdLat;

      if (t < 0.40) {
        const u = THREE.MathUtils.smoothstep(t / 0.40, 0, 1);
        _handGoal.set(
          THREE.MathUtils.lerp(startHand.x, holdX, u),
          THREE.MathUtils.lerp(startHand.y, holdY, u) + 0.06 * h * Math.sin(u * Math.PI),
          THREE.MathUtils.lerp(startHand.z, holdZ, u)
        );
      } else if (t < 0.74) {
        _handGoal.set(holdX, holdY, holdZ);
      } else {
        const u = THREE.MathUtils.smoothstep((t - 0.74) / 0.26, 0, 1);
        _handGoal.set(
          THREE.MathUtils.lerp(holdX, _tmpGoal.x, u),
          THREE.MathUtils.lerp(holdY, _tmpGoal.y, u),
          THREE.MathUtils.lerp(holdZ, _tmpGoal.z, u)
        );
      }

      _armPole
        .set(-bodyFwdX * 0.45 + bodyRightX * side * 0.55, -0.70, -bodyFwdZ * 0.45 + bodyRightZ * side * 0.55)
        .normalize();
      solveTwoBoneIK(shoulder, _handGoal, _armPole, p.upperArmLen, p.forearmLen, outElbow, outHand, 0.992, ELBOW_LIMITS);
      if (lad.hasSideHandrails) {
        outNorm.copy(lad.climbRight).multiplyScalar(-side);
      } else if (t < 0.74 && lad.topExtensionHeight <= 0.25) {
        outNorm.set(0, 1, 0);
      } else {
        outNorm.copy(lad.outNormal);
      }
      return t >= 0.36;
    };

    this.pose.lHandContactActive = solveMountHand(-1, _lShoulderEst, this.transStartLHand, 0, lHandIdx, this.pose.lElbowTarget, this.pose.lHandTarget, this.pose.lHandPalmNormal);
    this.pose.rHandContactActive = solveMountHand(1, _rShoulderEst, this.transStartRHand, 2, rHandIdx, this.pose.rElbowTarget, this.pose.rHandTarget, this.pose.rHandPalmNormal);

    // Feet: hold on deck during turn, then step down one after another over the lip onto upper rungs
    _lHipEst.set(
      this.pose.targetPelvisPos.x - bodyRightX * p.hipHalfWidth,
      this.pose.targetPelvisPos.y,
      this.pose.targetPelvisPos.z - bodyRightZ * p.hipHalfWidth
    );
    _rHipEst.set(
      this.pose.targetPelvisPos.x + bodyRightX * p.hipHalfWidth,
      this.pose.targetPelvisPos.y,
      this.pose.targetPelvisPos.z + bodyRightZ * p.hipHalfWidth
    );

    const solveMountFoot = (
      side: -1 | 1,
      hip: THREE.Vector3,
      startFoot: THREE.Vector3,
      limbIdx: 1 | 3,
      rungIdx: number,
      isFirst: boolean,
      outKnee: THREE.Vector3,
      outFoot: THREE.Vector3
    ) => {
      const startT = isFirst ? 0.38 : 0.62;
      const endT = isFirst ? 0.72 : 0.96;
      this.computeLimbGoal(lad, limbIdx, rungIdx, p, _tmpGoal);

      const footHoldFwd = (lad.kind === 'rope_ladder' ? 0.44 : 0.24) * h;
      const deckHoldX = _lipCenter.x + lad.climbFwd.x * footHoldFwd + lad.climbRight.x * side * p.hipHalfWidth;
      const deckHoldZ = _lipCenter.z + lad.climbFwd.z * footHoldFwd + lad.climbRight.z * side * p.hipHalfWidth;
      const deckHoldY = lad.topDeckY + p.footSoleOffset;
      const clearX = _lipCenter.x + lad.outHoriz.x * 0.20 * h + lad.climbRight.x * side * p.hipHalfWidth;
      const clearZ = _lipCenter.z + lad.outHoriz.z * 0.20 * h + lad.climbRight.z * side * p.hipHalfWidth;
      const clearY = lad.topDeckY + p.footSoleOffset + 0.11 * h;

      if (t < startT) {
        const u = THREE.MathUtils.smoothstep(t / startT, 0, 1);
        _footGoal.set(
          THREE.MathUtils.lerp(startFoot.x, deckHoldX, u),
          deckHoldY,
          THREE.MathUtils.lerp(startFoot.z, deckHoldZ, u)
        );
      } else {
        const u = THREE.MathUtils.clamp((t - startT) / (endT - startT), 0, 1);
        if (u < 0.45) {
          const q = THREE.MathUtils.smoothstep(u / 0.45, 0, 1);
          _footGoal.set(
            THREE.MathUtils.lerp(deckHoldX, clearX, q),
            THREE.MathUtils.lerp(deckHoldY, clearY, q),
            THREE.MathUtils.lerp(deckHoldZ, clearZ, q)
          );
        } else {
          const q = THREE.MathUtils.smoothstep((u - 0.45) / 0.55, 0, 1);
          _footGoal.set(
            THREE.MathUtils.lerp(clearX, _tmpGoal.x, q),
            THREE.MathUtils.lerp(clearY, _tmpGoal.y, q),
            THREE.MathUtils.lerp(clearZ, _tmpGoal.z, q)
          );
        }
      }

      _kneePole
        .set(bodyFwdX * 0.95 + bodyRightX * side * 0.08, 0.24, bodyFwdZ * 0.95 + bodyRightZ * side * 0.08)
        .normalize();
      solveTwoBoneIK(hip, _footGoal, _kneePole, p.thighLen, p.shinLen, outKnee, outFoot, 0.994, KNEE_LIMITS);
    };

    solveMountFoot(-1, _lHipEst, this.transStartLFoot, 3, lFootIdx, this.transLeadSide === -1, this.pose.lKneeTarget, this.pose.lFootTarget);
    solveMountFoot(1, _rHipEst, this.transStartRFoot, 1, rFootIdx, this.transLeadSide === 1, this.pose.rKneeTarget, this.pose.rFootTarget);

    this.pose.footPitch = THREE.MathUtils.lerp(0, 0.28, THREE.MathUtils.smoothstep(t, 0.55, 1.0));
    this.pose.footRoll = 0;
    this.pose.lFootRoll = 0;
    this.pose.rFootRoll = 0;
    this.pose.locomotionState = 'ladder_mount_top';
    this.pose.active = true;

    if (t >= 1.0) {
      // Hand off seamlessly into active climbing right on those upper rungs!
      this.phase = 'climbing';
      this.progressS = endS;
      this.limbRungIdx[0] = lHandIdx;
      this.limbRungIdx[1] = rFootIdx;
      this.limbRungIdx[2] = rHandIdx;
      this.limbRungIdx[3] = lFootIdx;
      for (let i = 0; i < 4; i++) {
        this.limbCurS[i] = this.computeLimbGoal(lad, i as 0 | 1 | 2 | 3, this.limbRungIdx[i], p, this.limbPlantedPos[i]);
        this.limbCurPos[i].copy(this.limbPlantedPos[i]);
        this.limbFromPos[i].copy(this.limbPlantedPos[i]);
        this.limbNextPos[i].copy(this.limbPlantedPos[i]);
      }
      this.activeLimb = -1;
      this.lastLimb = 3;
      this.swingT = 0;
      this.pose.rungEventKind = lad.kind;
      this.pose.rungEventStrength = 0.55;
      if (lad.isFlexible) {
        injectLadderImpulse(lad, -0.22, 0.05, -0.06);
      }
    }

    return { dismountedBottom: false, completedTopOut: false };
  }
}
