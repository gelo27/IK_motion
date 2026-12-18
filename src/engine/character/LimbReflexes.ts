import * as THREE from 'three';
import { solveTwoBoneIK, ELBOW_LIMITS } from '../math/ikSolver';
import { dampValue } from '../math/spring';
import type { RaycastHit } from '../types';
import type { CollisionWorld } from '../world/CollisionWorld';

export type LimbRegion = 'torso' | 'lArm' | 'rArm' | 'lLeg' | 'rLeg' | 'head';

export interface LimbToneState {
  torso: number;
  lArm: number;
  rArm: number;
  lLeg: number;
  rLeg: number;
}

export interface LimbReflexFrame {
  clutchActive: boolean;
  clutchSide: -1 | 1;
  clutchWeight: number;
  lBraceActive: boolean;
  rBraceActive: boolean;
  lBracePoint: THREE.Vector3;
  lBraceNormal: THREE.Vector3;
  lBraceWeight: number;
  rBracePoint: THREE.Vector3;
  rBraceNormal: THREE.Vector3;
  rBraceWeight: number;
  arrestNormal: THREE.Vector3;
  arrestStrength: number;
}

// Module-scoped scratch vectors (Zero-GC)
const _dir = new THREE.Vector3();
const _rayOrigin = new THREE.Vector3();
const _rayDir = new THREE.Vector3();
const _upVec = new THREE.Vector3(0, 1, 0);
const _goal = new THREE.Vector3();
const _pole = new THREE.Vector3();
const _elbow = new THREE.Vector3();
const _hand = new THREE.Vector3();
const _hit: RaycastHit = {
  dist: 0,
  point: new THREE.Vector3(),
  normal: new THREE.Vector3(),
  collider: null as never,
};

/**
 * GTA 4 RAGE/Euphoria-inspired hybrid active ragdoll reflex layer:
 * 1. Per-limb muscle compliance (`LimbToneState`) — localized PD softening on struck limbs
 *    without forcing full-body ragdoll.
 * 2. Hit-site defensive clutching / head-guard reflex when struck on torso/arms/head.
 * 3. Predictive stagger wall/crate reach-and-brace with physical arrest damping.
 */
export class LimbReflexController {
  public clutchTimer = 0;
  public clutchBlend = 0;
  public clutchSide: -1 | 1 = 1;
  public clutchTarget: 'chest' | 'head' | 'shoulder' = 'chest';
  public clutchSeverity = 0;

  public lBraceBlend = 0;
  public rBraceBlend = 0;

  public readonly frame: LimbReflexFrame = {
    clutchActive: false,
    clutchSide: 1,
    clutchWeight: 0,
    lBraceActive: false,
    rBraceActive: false,
    lBracePoint: new THREE.Vector3(),
    lBraceNormal: new THREE.Vector3(0, 0, 1),
    lBraceWeight: 0,
    rBracePoint: new THREE.Vector3(),
    rBraceNormal: new THREE.Vector3(0, 0, 1),
    rBraceWeight: 0,
    arrestNormal: new THREE.Vector3(),
    arrestStrength: 0,
  };

  public reset(): void {
    this.clutchTimer = 0;
    this.clutchBlend = 0;
    this.clutchSide = 1;
    this.clutchTarget = 'chest';
    this.clutchSeverity = 0;
    this.lBraceBlend = 0;
    this.rBraceBlend = 0;
    this.frame.clutchActive = false;
    this.frame.clutchWeight = 0;
    this.frame.lBraceActive = false;
    this.frame.rBraceActive = false;
    this.frame.lBraceWeight = 0;
    this.frame.rBraceWeight = 0;
    this.frame.arrestNormal.set(0, 0, 0);
    this.frame.arrestStrength = 0;
  }

  /**
   * Triggers a localized pain-clutch / protective guard reflex when struck.
   */
  public triggerHitReflex(region: LimbRegion, hitSideRightDot: number, speed: number): void {
    if (!Number.isFinite(speed) || speed < 2.2) return;
    const sev = THREE.MathUtils.clamp((speed - 2.0) / 7.5, 0.2, 1.0);
    const dur = 0.34 + sev * 0.44;
    if (region === 'head') {
      this.clutchTarget = 'head';
      this.clutchSide = hitSideRightDot >= 0 ? 1 : -1;
    } else if (region === 'lArm') {
      // Opposite right hand reaches toward injured left shoulder/chest
      this.clutchTarget = 'shoulder';
      this.clutchSide = 1;
    } else if (region === 'rArm') {
      // Opposite left hand reaches toward injured right shoulder/chest
      this.clutchTarget = 'shoulder';
      this.clutchSide = -1;
    } else if (region === 'torso') {
      this.clutchTarget = 'chest';
      this.clutchSide = hitSideRightDot >= 0 ? -1 : 1;
    } else {
      return;
    }
    this.clutchTimer = Math.max(this.clutchTimer, dur);
    this.clutchSeverity = Math.max(this.clutchSeverity, sev);
  }

  /**
   * Advances timers, evaluates defensive hit clutch and predictive stagger wall/crate reach-to-brace.
   */
  public step(
    dt: number,
    eligible: boolean,
    isStaggering: boolean,
    world: CollisionWorld | undefined,
    chestPos: THREE.Vector3,
    chestVel: THREE.Vector3,
    fwd: THREE.Vector3,
    right: THREE.Vector3,
    stumblePushX: number,
    stumblePushZ: number,
    scale: number
  ): LimbReflexFrame {
    const stepDt = Math.max(0, Math.min(dt, 0.05));
    if (this.clutchTimer > 0) {
      this.clutchTimer = Math.max(0, this.clutchTimer - stepDt);
    } else {
      this.clutchSeverity = dampValue(this.clutchSeverity, 0, 5, stepDt);
    }

    const wantClutch = eligible && this.clutchTimer > 0.01;
    this.clutchBlend = dampValue(this.clutchBlend, wantClutch ? Math.min(1, 0.45 + this.clutchSeverity * 0.55) : 0, wantClutch ? 18 : 8, stepDt);

    this.frame.clutchActive = this.clutchBlend > 0.03;
    this.frame.clutchSide = this.clutchSide;
    this.frame.clutchWeight = this.clutchBlend;

    // Predictive Euphoria stagger wall/crate reach-and-brace
    let wantLBrace = false;
    let wantRBrace = false;
    this.frame.arrestNormal.set(0, 0, 0);
    this.frame.arrestStrength = 0;

    if (eligible && isStaggering && world) {
      const vx = chestVel.x + stumblePushX * 1.45;
      const vz = chestVel.z + stumblePushZ * 1.45;
      const spd = Math.hypot(vx, vz);
      if (spd > 0.45) {
        _dir.set(vx / spd, 0, vz / spd);
      } else {
        _dir.copy(fwd);
      }

      const maxReach = 0.88 * scale;
      let arrestNx = 0;
      let arrestNz = 0;
      let arrestMax = 0;

      for (let side = -1; side <= 1; side += 2) {
        _rayOrigin
          .copy(chestPos)
          .addScaledVector(right, side * 0.14 * scale);
        _rayOrigin.y -= 0.04 * scale;

        _rayDir
          .copy(_dir)
          .multiplyScalar(0.86)
          .addScaledVector(right, side * 0.34)
          .normalize();

        const hit = world.raycast(_rayOrigin, _rayDir, maxReach, _hit);
        if (hit && Math.abs(hit.normal.y) < 0.38) {
          const intoWall = -(chestVel.x * hit.normal.x + chestVel.z * hit.normal.z);
          const prox = THREE.MathUtils.clamp((maxReach - hit.dist) / (0.48 * scale), 0, 1);
          if (prox > 0.08 && (intoWall > 0.18 || hit.dist < 0.56 * scale)) {
            if (side < 0) {
              wantLBrace = true;
              this.frame.lBracePoint.copy(hit.point).addScaledVector(hit.normal, 0.048 * scale);
              this.frame.lBraceNormal.copy(hit.normal);
            } else {
              wantRBrace = true;
              this.frame.rBracePoint.copy(hit.point).addScaledVector(hit.normal, 0.048 * scale);
              this.frame.rBraceNormal.copy(hit.normal);
            }
            const sideStrength = THREE.MathUtils.clamp(prox * (0.45 + Math.max(0, intoWall) * 0.25), 0, 1);
            arrestNx += hit.normal.x;
            arrestNz += hit.normal.z;
            if (sideStrength > arrestMax) arrestMax = sideStrength;
          }
        }
      }

      if (arrestMax > 0.02) {
        const len = Math.hypot(arrestNx, arrestNz);
        if (len > 1e-4) {
          this.frame.arrestNormal.set(arrestNx / len, 0, arrestNz / len);
          this.frame.arrestStrength = arrestMax;
        }
      }
    }

    this.lBraceBlend = dampValue(this.lBraceBlend, wantLBrace ? 1 : 0, wantLBrace ? 22 : 10, stepDt);
    this.rBraceBlend = dampValue(this.rBraceBlend, wantRBrace ? 1 : 0, wantRBrace ? 22 : 10, stepDt);

    this.frame.lBraceActive = this.lBraceBlend > 0.04 && wantLBrace;
    this.frame.lBraceWeight = this.lBraceBlend;
    this.frame.rBraceActive = this.rBraceBlend > 0.04 && wantRBrace;
    this.frame.rBraceWeight = this.rBraceBlend;

    return this.frame;
  }

  /**
   * Applies defensive hit clutching / head guard and predictive stagger wall reach IK onto arm targets.
   */
  public applyArmReflexIK(
    lShoulder: THREE.Vector3,
    rShoulder: THREE.Vector3,
    chestPos: THREE.Vector3,
    fwd: THREE.Vector3,
    right: THREE.Vector3,
    upperArmLen: number,
    forearmLen: number,
    scale: number,
    outLElbow: THREE.Vector3,
    outLHand: THREE.Vector3,
    outRElbow: THREE.Vector3,
    outRHand: THREE.Vector3,
    outLPalmNormal: THREE.Vector3,
    outRPalmNormal: THREE.Vector3,
    outLContact: { active: boolean },
    outRContact: { active: boolean }
  ): void {
    // 1. Localized pain clutch / head guard
    if (this.frame.clutchActive) {
      const w = this.frame.clutchWeight;
      const cSide = this.frame.clutchSide;
      const cShoulder = cSide < 0 ? lShoulder : rShoulder;
      const cElbow = cSide < 0 ? outLElbow : outRElbow;
      const cHand = cSide < 0 ? outLHand : outRHand;

      if (this.clutchTarget === 'head') {
        _goal
          .copy(chestPos)
          .addScaledVector(_upVec, 0.27 * scale)
          .addScaledVector(fwd, 0.14 * scale)
          .addScaledVector(right, cSide * 0.13 * scale);
      } else if (this.clutchTarget === 'shoulder') {
        _goal
          .copy(chestPos)
          .addScaledVector(_upVec, 0.04 * scale)
          .addScaledVector(fwd, 0.16 * scale)
          .addScaledVector(right, -cSide * 0.09 * scale);
      } else {
        _goal
          .copy(chestPos)
          .addScaledVector(_upVec, -0.05 * scale)
          .addScaledVector(fwd, 0.17 * scale)
          .addScaledVector(right, -cSide * 0.04 * scale);
      }

      _pole
        .copy(right)
        .multiplyScalar(cSide * 0.72)
        .addScaledVector(fwd, -0.35)
        .addScaledVector(_upVec, -0.45)
        .normalize();

      solveTwoBoneIK(cShoulder, _goal, _pole, upperArmLen, forearmLen, _elbow, _hand, 0.985, ELBOW_LIMITS);
      cElbow.lerp(_elbow, w);
      cHand.lerp(_hand, w);

      // Opposite arm flinches outward slightly for balance unless cradling head
      if (this.clutchTarget === 'head') {
        const oSide = -cSide;
        const oShoulder = oSide < 0 ? lShoulder : rShoulder;
        const oElbow = oSide < 0 ? outLElbow : outRElbow;
        const oHand = oSide < 0 ? outLHand : outRHand;
        _goal
          .copy(chestPos)
          .addScaledVector(_upVec, 0.25 * scale)
          .addScaledVector(fwd, 0.14 * scale)
          .addScaledVector(right, oSide * 0.15 * scale);
        _pole
          .copy(right)
          .multiplyScalar(oSide * 0.72)
          .addScaledVector(fwd, -0.35)
          .addScaledVector(_upVec, -0.45)
          .normalize();
        solveTwoBoneIK(oShoulder, _goal, _pole, upperArmLen, forearmLen, _elbow, _hand, 0.985, ELBOW_LIMITS);
        oElbow.lerp(_elbow, w * 0.8);
        oHand.lerp(_hand, w * 0.8);
      } else {
        const oSide = -cSide;
        const oShoulder = oSide < 0 ? lShoulder : rShoulder;
        const oElbow = oSide < 0 ? outLElbow : outRElbow;
        const oHand = oSide < 0 ? outLHand : outRHand;
        _goal
          .copy(oShoulder)
          .addScaledVector(right, oSide * 0.28 * scale)
          .addScaledVector(fwd, 0.08 * scale)
          .addScaledVector(_upVec, -0.22 * scale);
        _pole
          .copy(right)
          .multiplyScalar(oSide * 0.6)
          .addScaledVector(fwd, -0.6)
          .addScaledVector(_upVec, -0.4)
          .normalize();
        solveTwoBoneIK(oShoulder, _goal, _pole, upperArmLen, forearmLen, _elbow, _hand, 0.985, ELBOW_LIMITS);
        oElbow.lerp(_elbow, w * 0.55);
        oHand.lerp(_hand, w * 0.55);
      }
    }

    // 2. Predictive stagger wall/crate reach-and-brace overrides clutching arm near impact
    if (this.frame.lBraceActive) {
      _pole
        .copy(this.frame.lBraceNormal)
        .multiplyScalar(0.65)
        .addScaledVector(right, -0.45)
        .addScaledVector(_upVec, -0.55)
        .normalize();
      solveTwoBoneIK(lShoulder, this.frame.lBracePoint, _pole, upperArmLen, forearmLen, _elbow, _hand, 0.99, ELBOW_LIMITS);
      outLElbow.lerp(_elbow, this.frame.lBraceWeight);
      outLHand.lerp(_hand, this.frame.lBraceWeight);
      outLPalmNormal.copy(this.frame.lBraceNormal);
      if (this.frame.lBraceWeight > 0.35) outLContact.active = true;
    }

    if (this.frame.rBraceActive) {
      _pole
        .copy(this.frame.rBraceNormal)
        .multiplyScalar(0.65)
        .addScaledVector(right, 0.45)
        .addScaledVector(_upVec, -0.55)
        .normalize();
      solveTwoBoneIK(rShoulder, this.frame.rBracePoint, _pole, upperArmLen, forearmLen, _elbow, _hand, 0.99, ELBOW_LIMITS);
      outRElbow.lerp(_elbow, this.frame.rBraceWeight);
      outRHand.lerp(_hand, this.frame.rBraceWeight);
      outRPalmNormal.copy(this.frame.rBraceNormal);
      if (this.frame.rBraceWeight > 0.35) outRContact.active = true;
    }
  }
}
