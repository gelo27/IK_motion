import * as THREE from 'three';
import { KNEE_LIMITS, solveTwoBoneIK, type JointFlexionLimits } from '../math/ikSolver';
import type { CollisionWorld } from '../world/CollisionWorld';
import type { AnthropometryConfig } from './BiomechanicsConfig';

export interface LegContactProfile {
  targetSpeed?: number;
  realizedSpeed: number;
  targetBend: JointFlexionLimits;
  ankleClearanceBelowHip?: number;
  recoverRaisedAnkle?: boolean;
  preservePlantedAnkle?: boolean;
  useMotorBendHint?: boolean;
  extendedShinContact: boolean;
  torsoClearance: number;
}

/** The first migrated profile; states may supply another profile without changing the solver. */
export const LEDGE_LEG_PROFILE: Readonly<LegContactProfile> = Object.freeze({
  targetSpeed: 5.2,
  realizedSpeed: 7.5,
  targetBend: Object.freeze({ min: 0.06, max: 2.35 }),
  ankleClearanceBelowHip: 0.08,
  recoverRaisedAnkle: true,
  extendedShinContact: true,
  torsoClearance: 0.155,
});

/** Keep verified ground plants; constrain the free leg without pulling up its support foot. */
export const RAISED_STEP_LEG_PROFILE: Readonly<LegContactProfile> = Object.freeze({
  realizedSpeed: 10,
  targetBend: KNEE_LIMITS,
  extendedShinContact: true,
  torsoClearance: 0,
  preservePlantedAnkle: true,
});

/** Rungs are narrow, existing authored anchors win over positional smoothing. */
export const LADDER_RUNG_LEG_PROFILE: Readonly<LegContactProfile> = Object.freeze({
  realizedSpeed: 10,
  targetBend: KNEE_LIMITS,
  extendedShinContact: false,
  torsoClearance: 0,
  preservePlantedAnkle: true,
  useMotorBendHint: false,
});

export interface LegContactIntent {
  profile: Readonly<LegContactProfile>;
  /** Ignore floor colliders at or below this level when checking the limb shaft. */
  supportFloor: number;
  leftPlanted?: boolean;
  rightPlanted?: boolean;
}

interface LegNode {
  pos: THREE.Vector3;
  vel: THREE.Vector3;
  invMass: number;
}

export interface LegMotorPose {
  knee: THREE.Vector3;
  ankle: THREE.Vector3;
  previousKnee: THREE.Vector3;
  previousAnkle: THREE.Vector3;
  kneeVelocity: THREE.Vector3;
  ankleVelocity: THREE.Vector3;
}

/**
 * Owns the contact-driven leg calculation. A state supplies a wanted ankle
 * and bend hint; physics supplies its provisional position and the last
 * actual pose. The solver only commits a new final candidate if it is clear.
 */
export class LegPoseSolver {
  private readonly delta = new THREE.Vector3();
  private readonly upper = new THREE.Vector3();
  private readonly lower = new THREE.Vector3();
  private readonly pole = new THREE.Vector3();
  private readonly axis = new THREE.Vector3();
  private readonly pivot = new THREE.Vector3();
  private readonly bend = new THREE.Vector3();
  private readonly kneeCandidate = new THREE.Vector3();
  private readonly ankleCandidate = new THREE.Vector3();
  private readonly draftKnee = new THREE.Vector3();
  private readonly draftAnkle = new THREE.Vector3();
  private readonly sample = new THREE.Vector3();
  private readonly sampleOrigin = new THREE.Vector3();

  public solveMotorTarget(
    hip: THREE.Vector3, wantedAnkle: THREE.Vector3, bendHint: THREE.Vector3,
    pose: LegMotorPose, p: AnthropometryConfig, profile: Readonly<LegContactProfile>, dt: number,
  ): void {
    const scale = p.footSoleOffset / 0.08;
    this.delta.copy(wantedAnkle);
    if (profile.ankleClearanceBelowHip !== undefined) {
      this.delta.y = Math.min(this.delta.y, hip.y - (p.thighLen + p.shinLen) * profile.ankleClearanceBelowHip);
    }
    if (profile.targetSpeed !== undefined) {
      this.delta.sub(pose.previousAnkle).clampLength(0, profile.targetSpeed * scale * dt).add(pose.previousAnkle);
    }
    pose.ankle.copy(this.delta);
    solveTwoBoneIK(hip, pose.ankle, bendHint, p.thighLen, p.shinLen,
      pose.knee, pose.ankle, 0.997, profile.targetBend, pose.previousKnee);
    this.updateMotorHistory(pose, dt, 10);
  }

  /** Fixtures like ladder rungs already have an exact contact-space solution. */
  public acceptContactTargets(
    wantedKnee: THREE.Vector3, wantedAnkle: THREE.Vector3, pose: LegMotorPose, dt: number, velocityLimit: number,
  ): void {
    pose.knee.copy(wantedKnee);
    pose.ankle.copy(wantedAnkle);
    this.updateMotorHistory(pose, dt, velocityLimit);
  }

  private updateMotorHistory(pose: LegMotorPose, dt: number, velocityLimit: number): void {
    const invDt = 1 / Math.max(1e-4, dt);
    pose.ankleVelocity.copy(pose.ankle).sub(pose.previousAnkle).multiplyScalar(invDt).clampLength(0, velocityLimit);
    pose.kneeVelocity.copy(pose.knee).sub(pose.previousKnee).multiplyScalar(invDt).clampLength(0, velocityLimit);
    pose.previousAnkle.copy(pose.ankle);
    pose.previousKnee.copy(pose.knee);
  }

  /** Preserve the amount of bend while orienting it into the requested plane. */
  public alignKneeBend(
    hip: THREE.Vector3, knee: THREE.Vector3, foot: THREE.Vector3, bendHint: THREE.Vector3,
    blend: number, leaveAlignedCosine?: number,
  ): void {
    this.axis.subVectors(foot, hip);
    const lenSq = this.axis.lengthSq();
    if (lenSq < 1e-5) return;
    this.axis.divideScalar(Math.sqrt(lenSq));
    const along = this.delta.subVectors(knee, hip).dot(this.axis);
    this.pivot.copy(hip).addScaledVector(this.axis, along);
    this.bend.subVectors(knee, this.pivot);
    this.pole.copy(bendHint).addScaledVector(this.axis, -bendHint.dot(this.axis));
    if (this.pole.lengthSq() < 1e-6) return;
    this.pole.normalize();
    const length = this.bend.length();
    if (length < 1e-5) return;
    if (leaveAlignedCosine !== undefined && this.bend.dot(this.pole) / length > leaveAlignedCosine) return;
    this.pole.multiplyScalar(length).add(this.pivot);
    knee.lerp(this.pole, blend);
  }

  /** Distributed shin contacts for a provisional pose, before finalization. */
  public resolveShinContacts(knee: LegNode, foot: LegNode, world: CollisionWorld, scale: number): void {
    const radius = 0.048 * scale;
    for (let i = 1; i <= 3; i++) {
      const t = i * 0.25, k = 1 - t;
      this.sample.copy(knee.pos).lerp(foot.pos, t);
      this.sampleOrigin.copy(this.sample);
      if (!world.resolveSphere(this.sample, null, radius, 0, 0)) continue;
      this.delta.subVectors(this.sample, this.sampleOrigin).clampLength(0, radius);
      const w = k * k * knee.invMass + t * t * foot.invMass;
      if (w <= 1e-8) continue;
      knee.pos.addScaledVector(this.delta, k * knee.invMass / w);
      foot.pos.addScaledVector(this.delta, t * foot.invMass / w);
    }
  }

  public finalize(
    hip: THREE.Vector3, knee: LegNode, foot: LegNode, previousKnee: THREE.Vector3, previousFoot: THREE.Vector3,
    ankleGoal: THREE.Vector3, fallbackBend: THREE.Vector3, p: AnthropometryConfig,
    intent: Readonly<LegContactIntent>, world: CollisionWorld, dt: number, planted = false,
  ): void {
    const scale = p.footSoleOffset / 0.08;
    this.draftKnee.copy(knee.pos);
    this.draftAnkle.copy(foot.pos);
    this.upper.subVectors(this.draftKnee, hip);
    this.lower.subVectors(this.draftAnkle, this.draftKnee);
    const overFolded = this.upper.angleTo(this.lower) > KNEE_LIMITS.max;
    let heightAdjusted = false;
    const keepContact = planted && intent.profile.preservePlantedAnkle === true;
    const recoverAnkle = intent.profile.recoverRaisedAnkle && this.draftAnkle.y > hip.y + 0.05 * scale;
    if (!keepContact && (overFolded || recoverAnkle)) {
      this.pole.copy(overFolded ? this.upper : fallbackBend);
      solveTwoBoneIK(hip, overFolded ? this.draftAnkle : ankleGoal, this.pole, p.thighLen, p.shinLen,
        this.kneeCandidate, this.ankleCandidate, 0.997, KNEE_LIMITS, this.draftKnee);
      const travel = Math.max(this.draftKnee.distanceTo(this.kneeCandidate), this.draftAnkle.distanceTo(this.ankleCandidate));
      const cap = (overFolded ? 10 : 4.3) * scale * dt;
      const blend = travel > 0 ? Math.min(overFolded ? 1 : 0.65, cap / travel) : 0;
      this.kneeCandidate.lerp(this.draftKnee, 1 - blend);
      this.ankleCandidate.lerp(this.draftAnkle, 1 - blend);
      if (this.chainIsClear(hip, this.kneeCandidate, this.ankleCandidate, world, intent.supportFloor, scale, 0.045)) {
        this.draftKnee.copy(this.kneeCandidate);
        this.draftAnkle.copy(this.ankleCandidate);
        heightAdjusted = true;
      }
    }

    const maxTravel = intent.profile.realizedSpeed * scale * dt;
    const travel = Math.max(previousKnee.distanceTo(this.draftKnee), keepContact ? 0 : previousFoot.distanceTo(this.draftAnkle));
    if (travel > maxTravel) {
      const shortest = maxTravel / travel;
      // Legal bend and geometry have priority over temporal smoothing; search toward the solved pose.
      for (let attempt = 0; attempt < 4; attempt++) {
        const blend = shortest + (1 - shortest) * attempt / 4;
        const mid = this.kneeCandidate.copy(previousKnee).lerp(this.draftKnee, blend);
        const end = keepContact ? this.ankleCandidate.copy(this.draftAnkle)
          : this.ankleCandidate.copy(previousFoot).lerp(this.draftAnkle, blend);
        if (this.upper.subVectors(mid, hip).angleTo(this.lower.subVectors(end, mid)) > KNEE_LIMITS.max ||
            !this.chainIsClear(hip, mid, end, world, intent.supportFloor, scale, 0.034)) continue;
        knee.pos.copy(mid);
        foot.pos.copy(end);
        const invDt = 1 / Math.max(1e-4, dt);
        knee.vel.subVectors(mid, previousKnee).multiplyScalar(invDt);
        if (!keepContact) foot.vel.subVectors(end, previousFoot).multiplyScalar(invDt);
        return;
      }
    }

    if (heightAdjusted) {
      knee.pos.copy(this.draftKnee);
      foot.pos.copy(this.draftAnkle);
      if (foot.vel.y > 0) foot.vel.y *= 0.2;
      if (knee.vel.y > 0) knee.vel.y *= 0.5;
    }
  }

  private chainIsClear(
    hip: THREE.Vector3, knee: THREE.Vector3, foot: THREE.Vector3, world: CollisionWorld,
    floor: number, scale: number, shinRadius: number,
  ): boolean {
    return !world.capsuleBlocked(knee, foot, shinRadius * scale, floor) &&
      !world.capsuleBlocked(hip, knee, 0.035 * scale, floor);
  }
}
