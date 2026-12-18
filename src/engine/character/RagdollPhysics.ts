import * as THREE from 'three';
import { closestSegmentParameters } from '../math/segmentContact';
import { applySpringForce, dampValue } from '../math/spring';
import { FullBodyIK, type BodyIKChain } from '../math/FullBodyIK';
import { solveTwoBoneIK, KNEE_LIMITS, ELBOW_LIMITS } from '../math/ikSolver';
import type { CollisionWorld } from '../world/CollisionWorld';
import type { CarryLoadState } from '../types';
import { DEFAULT_ANTHROPOMETRY } from './BiomechanicsConfig';
import type { GaitFrameOutput } from './GaitController';
import type { LimbRegion, LimbToneState } from './LimbReflexes';

export interface PhysicsNode {
  pos: THREE.Vector3;
  prevPos: THREE.Vector3;
  renderPrevPos: THREE.Vector3;
  vel: THREE.Vector3;
  r: number;
  mass: number;
  invMass: number;
}

export interface RigAnchors {
  fwd: THREE.Vector3;
  right: THREE.Vector3;
  lHip: THREE.Vector3;
  rHip: THREE.Vector3;
  lShoulder: THREE.Vector3;
  rShoulder: THREE.Vector3;
}

function makeNode(x: number, y: number, z: number, r: number, mass: number): PhysicsNode {
  return {
    pos: new THREE.Vector3(x, y, z),
    prevPos: new THREE.Vector3(x, y, z),
    renderPrevPos: new THREE.Vector3(x, y, z),
    vel: new THREE.Vector3(),
    r,
    mass,
    invMass: 1 / mass,
  };
}

// Module-scoped scratch vectors (Zero-GC)
const _diff = new THREE.Vector3();
const _v1 = new THREE.Vector3();
const _v2 = new THREE.Vector3();
const _closest = new THREE.Vector3();
const _midA = new THREE.Vector3();
const _midB = new THREE.Vector3();
const _torsoVel = new THREE.Vector3();
const _chestTarget = new THREE.Vector3();
const _headTarget = new THREE.Vector3();
const _rollChestVelocity = new THREE.Vector3();
const _rollHeadVelocity = new THREE.Vector3();
const _pivotQ = new THREE.Quaternion();
const _footPivotQ = new THREE.Quaternion();
const _upAxis = new THREE.Vector3(0, 1, 0);
const _hitNormal = new THREE.Vector3();
const _legAxis = new THREE.Vector3();
const _armAxis = new THREE.Vector3();
const _proj = new THREE.Vector3();
const _bend = new THREE.Vector3();
const _centerMass = new THREE.Vector3();
const _centerVelocity = new THREE.Vector3();
const _supportPoint = new THREE.Vector3();

interface BodyCapsule {
  a: THREE.Vector3; b: THREE.Vector3;
  ownerA: PhysicsNode; ownerB: PhysicsNode;
  radius: number; group: number;
  trim: number;
  distal: boolean;
}

export class RagdollPhysics {
  public anthropometry = { ...DEFAULT_ANTHROPOMETRY };
  public pelvis = makeNode(0, 0.92, 0, 0.14, 3.0);
  public chest = makeNode(0, 1.32, 0, 0.16, 2.8);
  public head = makeNode(0, 1.62, 0, 0.15, 1.4);

  public lKnee = makeNode(-0.14, 0.52, 0.04, 0.085, 1.0);
  public lFoot = makeNode(-0.14, 0.08, 0, 0.08, 1.15);
  public rKnee = makeNode(0.14, 0.52, 0.04, 0.085, 1.0);
  public rFoot = makeNode(0.14, 0.08, 0, 0.08, 1.15);

  public lElbow = makeNode(-0.28, 1.08, 0, 0.065, 0.7);
  public lHand = makeNode(-0.31, 0.82, 0, 0.06, 0.6);
  public rElbow = makeNode(0.28, 1.08, 0, 0.065, 0.7);
  public rHand = makeNode(0.31, 0.82, 0, 0.06, 0.6);

  public allNodes: PhysicsNode[] = [
    this.pelvis,
    this.chest,
    this.head,
    this.lKnee,
    this.lFoot,
    this.rKnee,
    this.rFoot,
    this.lElbow,
    this.lHand,
    this.rElbow,
    this.rHand,
  ];

  private rollMode = false;
  private rollPoseInitialized = false;
  private readonly previousRollChest = new THREE.Vector3();
  private readonly previousRollHead = new THREE.Vector3();
  private climbMode = false;
  private ladderMode = false;
  private ropeMode = false;
  private crawlFactor = 0;
  private proneFactor = 0;
  private activeFootTraction = 1.0;
  private mantleLegContacts = false;
  private readonly mantleFootGoals = [new THREE.Vector3(), new THREE.Vector3()];
  private mantleFloor = 0;
  private readonly stepOrigins = this.allNodes.map(() => new THREE.Vector3());
  private readonly traversalHands = [new THREE.Vector3(),new THREE.Vector3()];
  private readonly traversalHandNormals = [new THREE.Vector3(),new THREE.Vector3()];
  private readonly traversalHandActive = [false,false];
  private readonly traversalPalm = new THREE.Vector3();
  private readonly traversalElbow = new THREE.Vector3();
  private readonly traversalPole = new THREE.Vector3();
  private readonly contactParams = new THREE.Vector2();
  private readonly contactA = new THREE.Vector3();
  private readonly contactB = new THREE.Vector3();
  private readonly contactNormal = new THREE.Vector3();
  private readonly contactStartA = new THREE.Vector3();
  private readonly contactStartB = new THREE.Vector3();
  private capsules: BodyCapsule[] | null = null;

  private solveBodyContacts(anchors: RigAnchors, active = false): void {
    if (!this.capsules) {
      const segment = (a: THREE.Vector3,b: THREE.Vector3,ownerA: PhysicsNode,ownerB: PhysicsNode,radius: number,group: number,trim=0): BodyCapsule =>
        ({a,b,ownerA,ownerB,radius,group,trim,distal: a === ownerA.pos && group >= 2});
      this.capsules = [
        segment(this.pelvis.pos,this.chest.pos,this.pelvis,this.chest,0.155,0),
        segment(this.head.pos,this.head.pos,this.head,this.head,0.15,1),
        segment(anchors.lHip,this.lKnee.pos,this.pelvis,this.lKnee,0.083,2,0.20),
        segment(this.lKnee.pos,this.lFoot.pos,this.lKnee,this.lFoot,0.070,2),
        segment(anchors.rHip,this.rKnee.pos,this.pelvis,this.rKnee,0.083,3,0.20),
        segment(this.rKnee.pos,this.rFoot.pos,this.rKnee,this.rFoot,0.070,3),
        segment(anchors.lShoulder,this.lElbow.pos,this.chest,this.lElbow,0.066,4,0.22),
        segment(this.lElbow.pos,this.lHand.pos,this.lElbow,this.lHand,0.055,4),
        segment(anchors.rShoulder,this.rElbow.pos,this.chest,this.rElbow,0.066,5,0.22),
        segment(this.rElbow.pos,this.rHand.pos,this.rElbow,this.rHand,0.055,5),
        segment(this.lFoot.pos,this.lFoot.pos,this.lFoot,this.lFoot,0.09,2),
        segment(this.rFoot.pos,this.rFoot.pos,this.rFoot,this.rFoot,0.09,3),
        segment(this.lHand.pos,this.lHand.pos,this.lHand,this.lHand,0.065,4),
        segment(this.rHand.pos,this.rHand.pos,this.rHand,this.rHand,0.065,5),
      ];
    }
    const scale = this.anthropometry.footSoleOffset / 0.08;
    const capsules = this.capsules;
    for (let i=0;i<capsules.length;i++) {
      const a=capsules[i];
      for(let j=i+1;j<capsules.length;j++) {
        const b=capsules[j];
        // Adjacent bones are intentionally connected, not independent colliders.
        if(a.group===b.group || (a.group===0 && b.group===1)) continue;
        // Active poses already have dedicated torso and endpoint constraints.
        // Add continuous contact where two limb shafts can cross between nodes.
        if (active && (!a.distal || !b.distal || a.ownerA === a.ownerB || b.ownerA === b.ownerB)) continue;
        this.contactStartA.copy(a.a).lerp(a.b,a.trim);
        this.contactStartB.copy(b.a).lerp(b.b,b.trim);
        closestSegmentParameters(this.contactStartA,a.b,this.contactStartB,b.b,this.contactParams);
        const t=a.trim+(1-a.trim)*this.contactParams.x;
        const u=b.trim+(1-b.trim)*this.contactParams.y;
        this.contactA.copy(a.a).lerp(a.b,t);
        this.contactB.copy(b.a).lerp(b.b,u);
        this.contactNormal.subVectors(this.contactB,this.contactA);
        const distance=this.contactNormal.length(), minimum=(a.radius+b.radius)*scale;
        if(distance>=minimum) continue;
        if(distance>1e-7) this.contactNormal.divideScalar(distance);
        else {
          // Prefer the pre-step side at the crossing, so a zero distance does
          // not choose either side arbitrarily and kick the limbs apart.
          this.contactNormal.copy(b.ownerA.prevPos).lerp(b.ownerB.prevPos, u)
            .sub(this.contactStartA.copy(a.ownerA.prevPos).lerp(a.ownerB.prevPos, t));
          if (this.contactNormal.lengthSq() < 1e-9) {
            this.contactNormal.subVectors(b.b,b.a).cross(this.contactStartA.subVectors(a.b,a.a));
          }
          if(this.contactNormal.lengthSq()<1e-9) this.contactNormal.copy(anchors.right).multiplyScalar(j%2?1:-1);
          this.contactNormal.normalize();
        }
        // Barycentric gradients, combined for point colliders and shared physical owners.
        const wa0=1-t,wa1=t,wb0=1-u,wb1=u;
        const ga0=-wa0+(a.ownerA===a.ownerB?-wa1:0)+(a.ownerA===b.ownerA?wb0:0)+(a.ownerA===b.ownerB?wb1:0);
        const ga1=a.ownerB===a.ownerA?0:-wa1+(a.ownerB===b.ownerA?wb0:0)+(a.ownerB===b.ownerB?wb1:0);
        const gb0=b.ownerA===a.ownerA||b.ownerA===a.ownerB?0:wb0+(b.ownerA===b.ownerB?wb1:0);
        const gb1=b.ownerB===a.ownerA||b.ownerB===a.ownerB||b.ownerB===b.ownerA?0:wb1;
        const mA0 = a.ownerA.invMass, mB0 = b.ownerA.invMass;
        // Do not move a hand fixed to a rung, rope or ledge.
        const mA1 = active && a.group >= 4 && this.traversalHandActive[a.group - 4] ? 0 : a.ownerB.invMass;
        const mB1 = active && b.group >= 4 && this.traversalHandActive[b.group - 4] ? 0 : b.ownerB.invMass;
        const denom=ga0*ga0*mA0+ga1*ga1*mA1+gb0*gb0*mB0+gb1*gb1*mB1;
        if(denom<1e-9) continue;
        const correction=Math.min((active ? 0.020 : 0.045)*scale,Math.max(0,minimum-distance-0.002*scale))*0.85/denom;
        a.ownerA.pos.addScaledVector(this.contactNormal,ga0*mA0*correction);
        a.ownerB.pos.addScaledVector(this.contactNormal,ga1*mA1*correction);
        b.ownerA.pos.addScaledVector(this.contactNormal,gb0*mB0*correction);
        b.ownerB.pos.addScaledVector(this.contactNormal,gb1*mB1*correction);
      }
    }
  }

  private readonly bodyIK = new FullBodyIK();
  private readonly bodyIKOffset = new THREE.Vector3();
  private readonly bodyIKChains: BodyIKChain[] = Array.from({length: 4}, (_, i) => ({
    root: new THREE.Vector3(), mid: new THREE.Vector3(), end: new THREE.Vector3(),
    target: new THREE.Vector3(), pole: new THREE.Vector3(),
    proximalLength: i < 2 ? this.anthropometry.thighLen : this.anthropometry.upperArmLen,
    distalLength: i < 2 ? this.anthropometry.shinLen : this.anthropometry.forearmLen,
    limits: i < 2 ? KNEE_LIMITS : ELBOW_LIMITS, weight: 0, priority: i < 2 ? 3 : 1,
  }));

  public applyBodyIK(dt: number, gait: GaitFrameOutput, leftTarget: THREE.Vector3, rightTarget: THREE.Vector3,
    leftSupport: boolean, rightSupport: boolean, iterations = 4): void {
    // Do not alter the proven locomotion cycle. Assist only supported hand interactions.
    if (this.ragdollMode || !this.grounded || gait.mantleActive || this.getUpBlend < 0.9 ||
        this.hitStun > 0 || this.landingTier > 0 || (!gait.lHandContactActive && !gait.rHandContactActive)) return;
    const anchors = this.updateAnchors(gait.pelvisTwist, gait.shoulderTwist, gait.pelvicList);
    const chains = this.bodyIKChains;
    for (let i = 0; i < 4; i++) {
      const c = chains[i];
      const left = i % 2 === 0;
      const leg = i < 2;
      c.proximalLength = leg ? this.anthropometry.thighLen : this.anthropometry.upperArmLen;
      c.distalLength = leg ? this.anthropometry.shinLen : this.anthropometry.forearmLen;
      c.root.copy(leg ? (left ? anchors.lHip : anchors.rHip) : (left ? anchors.lShoulder : anchors.rShoulder));
      c.mid.copy(leg ? (left ? this.lKnee.pos : this.rKnee.pos) : (left ? this.lElbow.pos : this.rElbow.pos));
      c.end.copy(leg ? (left ? this.lFoot.pos : this.rFoot.pos) : (left ? this.lHand.pos : this.rHand.pos));
      c.target.copy(leg ? (left ? leftTarget : rightTarget) : (left ? gait.lHandTarget : gait.rHandTarget));
      c.pole.copy(anchors.fwd).multiplyScalar(leg ? 1 : -1).addScaledVector(anchors.right, left ? -0.25 : 0.25).normalize();
      c.weight = leg ? (left ? Number(leftSupport) : Number(rightSupport)) : (left ? Number(gait.lHandContactActive) : Number(gait.rHandContactActive));
    }
    this.bodyIK.solve(chains, this.bodyIKOffset, iterations, 0.045);
    // Bounded force assistance rather than teleporting physical nodes or moving planted feet.
    this.bodyIKOffset.y = 0;
    this.pelvis.vel.addScaledVector(this.bodyIKOffset, 24 * dt);
    this.chest.vel.addScaledVector(this.bodyIKOffset, 32 * dt);
  }

  public facingYaw = 0;
  public ragdollMode = false;
  public grounded = true;
  public wasGrounded = true;
  public groundY = 0;
  public jumpTimer = 0;
  public minVelY = 0;
  public landingSquash = 0;
  public landingSide: -1 | 0 | 1 = 0;
  public landingBalanceTimer = 0;
  public landingTier: 0 | 1 | 2 | 3 = 0;
  public landingTimer = 0;
  public landingDuration = 0;
  public landingImpactVel = 0;
  public hitStun = 0;
  public muscleTone = 1;
  public readonly limbTone: LimbToneState = {
    torso: 1,
    lArm: 1,
    rArm: 1,
    lLeg: 1,
    rLeg: 1,
  };
  private readonly limbShockHold = {
    torso: 0,
    lArm: 0,
    rArm: 0,
    lLeg: 0,
    rLeg: 0,
  };
  private shockTime = 0;
  private protectiveTime = 0;
  private ragdollActiveTime = 0;
  private readonly reactionTarget = new THREE.Vector3();
  private readonly reactionAxis = new THREE.Vector3();
  private readonly reactionUp = new THREE.Vector3();
  private readonly reactionVelocity = new THREE.Vector3();
  private readonly reactionMid = new THREE.Vector3();
  private readonly reactionEnd = new THREE.Vector3();
  private readonly reactionRayHit = { dist: 0, point: new THREE.Vector3(), normal: new THREE.Vector3(), collider: null as never };
  private readonly recoveryOrigin = new THREE.Vector3();
  private readonly recoveryHit = { dist: 0, point: new THREE.Vector3(), normal: new THREE.Vector3(), collider: null as never };
  private recoveryFloor = 0;
  public recoveryPhase = 0;
  private recoveryElapsed = 0;
  private readonly recoveryStart = Array.from({length: 11}, () => new THREE.Vector3());
  private readonly recoveryPose = Array.from({length: 11}, () => new THREE.Vector3());
  private readonly recoveryCheck = new THREE.Vector3();
  private readonly recoveryRoot = new THREE.Vector3();
  private readonly recoveryPole = new THREE.Vector3();
  private recoveryFacing = 0;
  private recoveryProne = false;

  public mapNodeToRegion(node: PhysicsNode): LimbRegion {
    if (node === this.head) return 'head';
    if (node === this.lElbow || node === this.lHand) return 'lArm';
    if (node === this.rElbow || node === this.rHand) return 'rArm';
    if (node === this.lKnee || node === this.lFoot) return 'lLeg';
    if (node === this.rKnee || node === this.rFoot) return 'rLeg';
    return 'torso';
  }

  public registerLimbImpact(nodeOrRegion: PhysicsNode | LimbRegion, speed: number): LimbRegion {
    const region: LimbRegion = typeof nodeOrRegion === 'string' ? nodeOrRegion : this.mapNodeToRegion(nodeOrRegion);
    if (!Number.isFinite(speed) || speed < 1.8) return region;
    const severity = THREE.MathUtils.clamp((speed - 1.8) / 8.0, 0.12, 1.0);
    const gripProtected = this.climbMode || this.ladderMode || this.ropeMode;
    const factor = gripProtected ? 0.18 : 1.0;

    if (region === 'head' || region === 'torso') {
      const drop = severity * (region === 'head' ? 0.68 : 0.56) * factor;
      this.limbTone.torso = Math.min(this.limbTone.torso, Math.max(0.28, 1 - drop));
      this.limbShockHold.torso = Math.max(this.limbShockHold.torso, 0.08 + severity * 0.28);
    } else if (region === 'lArm') {
      this.limbTone.lArm = Math.min(this.limbTone.lArm, Math.max(0.20, 1 - severity * 0.78 * factor));
      this.limbShockHold.lArm = Math.max(this.limbShockHold.lArm, 0.10 + severity * 0.34);
      this.limbTone.torso = Math.min(this.limbTone.torso, Math.max(0.55, 1 - severity * 0.16 * factor));
    } else if (region === 'rArm') {
      this.limbTone.rArm = Math.min(this.limbTone.rArm, Math.max(0.20, 1 - severity * 0.78 * factor));
      this.limbShockHold.rArm = Math.max(this.limbShockHold.rArm, 0.10 + severity * 0.34);
      this.limbTone.torso = Math.min(this.limbTone.torso, Math.max(0.55, 1 - severity * 0.16 * factor));
    } else if (region === 'lLeg') {
      this.limbTone.lLeg = Math.min(this.limbTone.lLeg, Math.max(0.35, 1 - severity * 0.64 * factor));
      this.limbShockHold.lLeg = Math.max(this.limbShockHold.lLeg, 0.08 + severity * 0.26);
    } else if (region === 'rLeg') {
      this.limbTone.rLeg = Math.min(this.limbTone.rLeg, Math.max(0.35, 1 - severity * 0.64 * factor));
      this.limbShockHold.rLeg = Math.max(this.limbShockHold.rLeg, 0.08 + severity * 0.26);
    }
    return region;
  }

  public stepLimbCompliance(dt: number): void {
    const stepDt = Math.max(0, Math.min(dt, 0.05));
    const keys: Array<keyof LimbToneState> = ['torso', 'lArm', 'rArm', 'lLeg', 'rLeg'];
    for (let i = 0; i < keys.length; i++) {
      const k = keys[i];
      if (this.limbShockHold[k] > 0) {
        this.limbShockHold[k] = Math.max(0, this.limbShockHold[k] - stepDt);
      } else if (this.limbTone[k] < 0.9999) {
        this.limbTone[k] = dampValue(this.limbTone[k], 1, k === 'torso' ? 3.8 : 3.2, stepDt);
        if (this.limbTone[k] > 0.998) this.limbTone[k] = 1;
      }
    }
  }

  public registerImpact(speed: number, headHit = false): void {
    if (!Number.isFinite(speed) || speed < 2) return;
    const severity = THREE.MathUtils.clamp((speed - 2) / 9 + (headHit ? 0.18 : 0), 0, 1);
    this.muscleTone = Math.min(this.muscleTone, 1 - severity * 0.92);
    this.shockTime = Math.max(this.shockTime, 0.10 + severity * 0.75);
    this.protectiveTime = Math.max(this.protectiveTime, 0.18 + severity * 0.32);
    if (severity > 0.8 && this.recoveryPhase > 0) this.recoveryPhase = 0;
  }

  public beginRecovery(world: CollisionWorld): boolean {
    if (!this.ragdollMode || this.recoveryPhase > 0) return false;
    if (this.pelvis.vel.lengthSq() > 2.25 || this.shockTime > 0) return false;
    this.reactionTarget.copy(this.pelvis.pos).addScaledVector(_upAxis, 0.25);
    const hit = world.raycast(this.reactionTarget, this.reactionAxis.set(0,-1,0), 1.2, this.recoveryHit);
    if (!hit || hit.normal.y < 0.65 || this.pelvis.pos.y - hit.point.y > 0.65) return false;
    this.recoveryFloor = hit.point.y;
    this.recoveryOrigin.copy(this.pelvis.pos);
    this.recoveryOrigin.y = this.recoveryFloor;
    const a = this.updateAnchors(0,0,0);
    this.recoveryProne = a.fwd.y < 0;
    this.reactionAxis.copy(this.chest.pos).sub(this.pelvis.pos);
    this.reactionAxis.y = 0;
    this.recoveryFacing = this.reactionAxis.lengthSq() > 0.04
      ? Math.atan2(this.reactionAxis.x, this.reactionAxis.z) + (this.recoveryProne ? 0 : Math.PI)
      : this.facingYaw;
    for (let i=0;i<this.allNodes.length;i++) this.recoveryStart[i].copy(this.allNodes[i].pos);
    // Choose a heading from the actual side of the torso to avoid crossing limbs.
    if (Math.hypot(a.right.x,a.right.z) > 0.35) this.recoveryFacing = Math.atan2(-a.right.z,a.right.x);
    if (!this.recoveryPoseClear(world)) return false;
    this.recoveryPhase = 0.001;
    this.recoveryElapsed = 0;
    this.autoRecoverEligible = true;
    return true;
  }

  private applyFallResponse(dt: number, world: CollisionWorld): void {
    this.shockTime = Math.max(0, this.shockTime - dt);
    this.protectiveTime = Math.max(0, this.protectiveTime - dt);
    this.stepLimbCompliance(dt);
    if (this.ragdollMode) {
      this.ragdollActiveTime += dt;
    } else {
      this.ragdollActiveTime = 0;
    }
    if (this.shockTime === 0) this.muscleTone = dampValue(this.muscleTone, 1, 2.2, dt);
    if (this.recoveryPhase > 0) {
      this.applyRecovery(dt, world);
      return;
    }

    const scale = this.anthropometry.footSoleOffset / 0.08;
    const pelvisSpeedSq = this.pelvis.vel.lengthSq();
    const chestSpeedSq = this.chest.vel.lengthSq();
    const speed = Math.sqrt(Math.max(pelvisSpeedSq, chestSpeedSq));
    const fallSpeed = Math.max(0, -this.head.vel.y, -this.pelvis.vel.y);
    const airborneDanger = fallSpeed > 3.6 && (!this.grounded || this.ragdollMode);
    const euphoriaActive =
      this.ragdollMode &&
      this.ragdollActiveTime < 2.2 &&
      (this.protectiveTime > 0 || speed > 1.15 || fallSpeed > 1.2);
    if (!airborneDanger && !euphoriaActive) return;

    const a = this.updateAnchors(0, 0, 0);
    const reflexFade = this.ragdollMode ? THREE.MathUtils.clamp(1 - this.ragdollActiveTime / 2.2, 0.2, 1.0) : 1.0;
    const weight =
      Math.max(0.18, this.muscleTone) *
      reflexFade *
      THREE.MathUtils.clamp(fallSpeed / 4.5 + speed / 5.5 + this.protectiveTime, 0.15, 1.0);
    this.reactionUp.subVectors(this.head.pos, this.chest.pos);
    if (this.reactionUp.lengthSq() > 1e-6) this.reactionUp.normalize();
    else this.reactionUp.set(0, 1, 0);
    this.reactionVelocity.copy(this.chest.vel);

    // 1. Predictive GTA IV/V Euphoria Arm Reflex:
    //    - Raycast ground/obstacle ahead of torso velocity to brace/breakfall with outstretched hands
    //    - Guard head/face only during high-speed impacts or inverted slams
    //    - Windmill gently for balance while tumbling
    let hasBreakfallSurface = false;
    if (this.ragdollMode && speed > 0.9) {
      this.reactionAxis.copy(this.chest.vel).addScaledVector(_upAxis, -1.6);
      if (this.reactionAxis.lengthSq() > 1e-4) {
        this.reactionAxis.normalize();
        const rayDist = (0.95 + Math.min(0.45, speed * 0.06)) * scale;
        const groundHit = world.raycast(this.chest.pos, this.reactionAxis, rayDist, this.reactionRayHit);
        if (groundHit && groundHit.dist < rayDist * 0.92) {
          hasBreakfallSurface = true;
        }
      }
    }

    const violentHeadGuard =
      !this.ragdollMode ||
      (this.shockTime > 0.22 && speed > 4.8 && !hasBreakfallSurface) ||
      fallSpeed > 7.5;

    for (let side = -1; side <= 1; side += 2) {
      const hand = side < 0 ? this.lHand : this.rHand;
      const elbow = side < 0 ? this.lElbow : this.rElbow;
      const shoulder = side < 0 ? a.lShoulder : a.rShoulder;

      if (hasBreakfallSurface && !violentHeadGuard) {
        // Outstretched breakfall brace onto approaching surface
        this.reactionTarget
          .copy(this.reactionRayHit.point)
          .addScaledVector(this.reactionRayHit.normal, 0.08 * scale)
          .addScaledVector(a.right, side * (this.anthropometry.shoulderHalfWidth + 0.18 * scale));
        this.reactionAxis
          .copy(a.right).multiplyScalar(side * 0.55)
          .addScaledVector(this.reactionRayHit.normal, 0.45)
          .addScaledVector(a.fwd, -0.35);
      } else if (violentHeadGuard) {
        // Guard cranium/temples against violent slam
        this.reactionTarget
          .copy(this.head.pos)
          .addScaledVector(a.right, side * (this.head.r + hand.r + 0.045 * scale))
          .addScaledVector(a.fwd, 0.10 * scale)
          .addScaledVector(this.reactionUp, -0.025 * scale);
        this.reactionAxis.copy(a.right).multiplyScalar(side).addScaledVector(a.fwd, -0.35);
      } else {
        // Natural human balance windmill / reach away from fall direction
        const armPhase = this.ragdollActiveTime * 7.5 + (side < 0 ? 0 : Math.PI);
        const reach = (this.anthropometry.upperArmLen + this.anthropometry.forearmLen) * 0.84;
        this.reactionTarget
          .copy(shoulder)
          .addScaledVector(a.right, side * reach * 0.62)
          .addScaledVector(a.fwd, reach * (0.48 + Math.sin(armPhase) * 0.24))
          .addScaledVector(_upAxis, -reach * (0.18 - Math.cos(armPhase) * 0.22));
        this.reactionAxis.copy(a.right).multiplyScalar(side * 0.6).addScaledVector(a.fwd, -0.45);
      }

      solveTwoBoneIK(
        shoulder,
        this.reactionTarget,
        this.reactionAxis,
        this.anthropometry.upperArmLen,
        this.anthropometry.forearmLen,
        this.reactionMid,
        this.reactionEnd,
        0.985,
        ELBOW_LIMITS
      );
      const armKp = hasBreakfallSurface ? 175 : violentHeadGuard ? 150 : 95;
      const armKd = hasBreakfallSurface ? 16 : 12;
      applySpringForce(hand.pos, hand.vel, this.reactionEnd, this.reactionVelocity, armKp * weight, armKd * weight, dt, 180);
      applySpringForce(elbow.pos, elbow.vel, this.reactionMid, this.reactionVelocity, armKp * 0.68 * weight, armKd * 0.75 * weight, dt, 140);
    }

    // 2. Active Neck / Head Protection: prevent face from slapping limp onto concrete during slides/tumbles
    if (this.ragdollMode) {
      const headRay = world.raycast(this.head.pos, this.reactionAxis.set(0, -1, 0), 0.48 * scale, this.reactionRayHit);
      if (headRay && headRay.dist < 0.36 * scale && speed > 0.8) {
        const protectLift = (0.36 * scale - headRay.dist) / (0.36 * scale);
        this.head.vel.y += protectLift * weight * 14.5 * dt;
        // Tuck chin toward chest
        this.reactionTarget.copy(this.chest.pos).sub(this.head.pos);
        if (this.reactionTarget.lengthSq() > 1e-4) {
          this.reactionTarget.normalize();
          this.head.vel.addScaledVector(this.reactionTarget, protectLift * weight * 4.5 * dt);
        }
      }
    }

    // 3. Protective Leg Flexion / Stumble-Step Tone: avoid stiff stick-legs during fall/slide
    if (this.ragdollMode && speed > 1.2) {
      const legLen = this.anthropometry.thighLen + this.anthropometry.shinLen;
      for (let side = -1; side <= 1; side += 2) {
        const hip = side < 0 ? a.lHip : a.rHip;
        const knee = side < 0 ? this.lKnee : this.rKnee;
        const foot = side < 0 ? this.lFoot : this.rFoot;
        const stepPhase = Math.sin(this.ragdollActiveTime * 8.5 + (side < 0 ? 0 : Math.PI));
        // Pull foot slightly up under hip with subtle alternating step-catch bias
        this.reactionTarget
          .copy(hip)
          .addScaledVector(_upAxis, -legLen * (0.72 + stepPhase * 0.08))
          .addScaledVector(a.fwd, (0.14 + stepPhase * 0.16) * scale);
        applySpringForce(foot.pos, foot.vel, this.reactionTarget, this.pelvis.vel, 85 * weight, 10 * weight, dt, 110);
        // Encourage natural forward knee bend rather than locked straight legs
        this.reactionTarget
          .copy(hip)
          .lerp(foot.pos, 0.5)
          .addScaledVector(a.fwd, 0.22 * scale);
        applySpringForce(knee.pos, knee.vel, this.reactionTarget, this.pelvis.vel, 72 * weight, 9 * weight, dt, 95);
      }
    }

    // 4. Gentle abdominal curl during high-speed horizontal tumble (without spinning like a pinwheel)
    if (this.ragdollMode && this.protectiveTime > 0 && pelvisSpeedSq > 6.5) {
      this.reactionAxis.copy(this.pelvis.vel);
      this.reactionAxis.y = 0;
      const hSpd = this.reactionAxis.length();
      if (hSpd > 1.6) {
        this.reactionAxis.divideScalar(hSpd);
        const impulse = Math.min(3.8, hSpd * 1.1) * weight * dt;
        this.chest.vel.addScaledVector(this.reactionAxis, impulse);
        this.pelvis.vel.addScaledVector(this.reactionAxis, (-impulse * this.chest.mass) / this.pelvis.mass);
      }
    }
  }

  /** Build a coherent anatomical pose using fixed foot contacts and two-bone IK.
   * The recovery pose is driven kinematically; passive ragdoll constraints must
   * not fight its motors. World collisions and impact interruption remain active.
   */
  private buildRecoveryPose(height: number, lean: number, handSupport: number, footOffset: number): void {
    const p=this.anthropometry, pose=this.recoveryPose;
    const f=this.reactionAxis.set(Math.sin(this.recoveryFacing),0,Math.cos(this.recoveryFacing));
    const r=this.reactionUp.set(f.z,0,-f.x);
    const h=p.footSoleOffset/0.08;
    const standing=Math.min(p.standingPelvisHeight, p.footSoleOffset+(p.thighLen+p.shinLen)*0.984);
    const hipY=THREE.MathUtils.lerp(Math.max(0.30*h,p.footSoleOffset+(p.thighLen+p.shinLen)*0.36),standing,height);
    pose[0].copy(this.recoveryOrigin).addScaledVector(f,-0.16*h*(1-height));
    pose[0].y+=hipY;
    pose[1].copy(pose[0]).addScaledVector(f,Math.sin(lean)*p.spineLen);
    pose[1].y+=Math.cos(lean)*p.spineLen;
    pose[2].copy(pose[1]).addScaledVector(f,Math.sin(lean*0.55)*p.neckLen);
    pose[2].y+=Math.cos(lean*0.55)*p.neckLen;
    for(let side=-1;side<=1;side+=2){
      const knee=side<0?3:5, foot=knee+1, elbow=side<0?7:9, hand=elbow+1;
      this.recoveryRoot.copy(pose[0]).addScaledVector(r,side*p.hipHalfWidth);
      pose[foot].copy(this.recoveryOrigin).addScaledVector(r,side*p.hipHalfWidth)
        .addScaledVector(f,footOffset*h*(1-height));
      pose[foot].y+=p.footSoleOffset;
      this.recoveryPole.copy(f);
      solveTwoBoneIK(this.recoveryRoot,pose[foot],this.recoveryPole,p.thighLen,p.shinLen,pose[knee],pose[foot],0.999,KNEE_LIMITS);
      this.recoveryRoot.copy(pose[1]).addScaledVector(r,side*p.shoulderHalfWidth);
      this.reactionTarget.copy(this.recoveryRoot).addScaledVector(r,side*0.055*h)
        .addScaledVector(_upAxis,-(p.upperArmLen+p.forearmLen)*0.96);
      this.recoveryCheck.copy(this.recoveryOrigin).addScaledVector(r,side*(p.shoulderHalfWidth+0.10*h))
        .addScaledVector(f,(this.recoveryProne?0.40:-0.25)*h);
      this.recoveryCheck.y+=this.allNodes[hand].r+0.025*h;
      pose[hand].copy(this.reactionTarget).lerp(this.recoveryCheck,handSupport);
      this.recoveryPole.copy(f).negate().addScaledVector(r,side*0.35);
      solveTwoBoneIK(this.recoveryRoot,pose[hand],this.recoveryPole,p.upperArmLen,p.forearmLen,pose[elbow],pose[hand],0.999,ELBOW_LIMITS);
    }
  }

  private recoveryPoseClear(world: CollisionWorld): boolean {
    this.buildRecoveryPose(1,0,0,0);
    // Both feet need usable support, and the destination must fit the entire body.
    for(const i of [4,6]){
      this.recoveryCheck.copy(this.recoveryPose[i]).addScaledVector(_upAxis,0.12);
      const hit=world.raycast(this.recoveryCheck,this.recoveryPole.set(0,-1,0),0.40,this.recoveryHit);
      if(!hit||hit.normal.y<0.65||Math.abs(hit.point.y-this.recoveryFloor)>0.055) return false;
    }
    for(let i=0;i<this.allNodes.length;i++){
      this.recoveryCheck.copy(this.recoveryPose[i]);
      world.resolveSphere(this.recoveryCheck,null,this.allNodes[i].r,0,0);
      if(this.recoveryCheck.distanceToSquared(this.recoveryPose[i])>0.0025) return false;
    }
    return true;
  }

  private applyRecovery(dt: number, world: CollisionWorld): void {
    this.recoveryElapsed+=dt;
    this.recoveryPhase=Math.min(2.35,this.recoveryPhase+dt*Math.max(0.65,this.muscleTone));
    const t=this.recoveryPhase;
    const smooth=(a:number,b:number)=>THREE.MathUtils.smoothstep(t,a,b);
    // Back: sit up with rear hand support. Front: push up on hands.
    const rise=smooth(0.85,2.10);
    const transfer=smooth(0.55,1.10);
    const lean=THREE.MathUtils.lerp(this.recoveryProne?1.05:-0.60,0.58,transfer)*(1-rise);
    const support=1-smooth(0.85,1.55);
    this.buildRecoveryPose(rise,lean,support,0.10);
    const blend=smooth(0,0.65);
    let blocked=false;
    for(let i=0;i<this.allNodes.length;i++){
      const n=this.allNodes[i];
      this.recoveryCheck.copy(this.recoveryStart[i]).lerp(this.recoveryPose[i],blend);
      this.recoveryRoot.copy(this.recoveryCheck);
      world.resolveSphere(this.recoveryCheck,null,n.r,0,0);
      if(this.recoveryCheck.distanceToSquared(this.recoveryRoot)>0.0225) blocked=true;
      n.vel.subVectors(this.recoveryCheck,n.pos).multiplyScalar(1/Math.max(dt,1e-4));
      if(n.vel.lengthSq()>36)n.vel.setLength(6);
      n.pos.copy(this.recoveryCheck);
      n.prevPos.copy(n.pos);
    }
    if(blocked && t>0.75){
      this.recoveryPhase=0;
      // Preserve the stand request until there is room for a safe retry.
      this.autoRecoverEligible=true;
      this.autoRecoverTimer=0;
      return;
    }
    if(t>=2.35){
      // The target has already blended in; no teleport or height-based deadlock.
      if(!this.recoveryPoseClear(world)){
        this.recoveryPhase=0; this.autoRecoverEligible=true; this.autoRecoverTimer=0; return;
      }
      this.facingYaw=this.recoveryFacing;
      this.ragdollMode=false;
      this.grounded=true;
      this.wasGrounded=true;
      this.getUpBlend=0.90;
      this.recoveryPhase=0;
      this.autoRecoverEligible=false;
      this.autoRecoverTimer=0;
      for(const node of this.allNodes) node.vel.set(0,0,0);
      this.updateAnchors(0,0,0);
    }
  }
  public getUpBlend = 1.0;
  public autoRecoverEligible = false;
  public autoRecoverTimer = 0;
  public slipOffTimer = 0;
  public slipStartGroundY = 0;
  public isJumpAirborne = false;
  public stumbleTimer = 0;
  public airTime = 0;
  public airFlailIntensity = 0;
  public slipDir = new THREE.Vector3();
  public lastImpactTime = 0;

  public anchors: RigAnchors = {
    fwd: new THREE.Vector3(0, 0, 1),
    right: new THREE.Vector3(1, 0, 0),
    lHip: new THREE.Vector3(),
    rHip: new THREE.Vector3(),
    lShoulder: new THREE.Vector3(),
    rShoulder: new THREE.Vector3(),
  };

  private readonly fallUp = new THREE.Vector3(0, 1, 0);
  private readonly fallRight = new THREE.Vector3(1, 0, 0);
  private readonly nextFallUp = new THREE.Vector3();
  private readonly fallRotation = new THREE.Quaternion();
  private fallFrameActive = false;
  private _pRight = new THREE.Vector3();
  private _sRight = new THREE.Vector3();

  public updateAnchors(pelvisTwist: number, shoulderTwist: number, pelvicList: number): RigAnchors {
    this.anchors.fwd.set(Math.sin(this.facingYaw), 0, Math.cos(this.facingYaw));
    this.anchors.right.set(Math.cos(this.facingYaw), 0, -Math.sin(this.facingYaw));

    if (this.ragdollMode && this.recoveryPhase > 0) {
      this.anchors.right.set(Math.cos(this.recoveryFacing),0,-Math.sin(this.recoveryFacing));
      this.nextFallUp.subVectors(this.chest.pos,this.pelvis.pos).normalize();
      this.anchors.right.addScaledVector(this.nextFallUp,-this.anchors.right.dot(this.nextFallUp)).normalize();
      this.anchors.fwd.crossVectors(this.anchors.right,this.nextFallUp).normalize();
      this.anchors.lHip.copy(this.pelvis.pos).addScaledVector(this.anchors.right,-this.anthropometry.hipHalfWidth);
      this.anchors.rHip.copy(this.pelvis.pos).addScaledVector(this.anchors.right,this.anthropometry.hipHalfWidth);
      this.anchors.lShoulder.copy(this.chest.pos).addScaledVector(this.anchors.right,-this.anthropometry.shoulderHalfWidth);
      this.anchors.rShoulder.copy(this.chest.pos).addScaledVector(this.anchors.right,this.anthropometry.shoulderHalfWidth);
      return this.anchors;
    }
    if (this.ragdollMode) {
      // Parallel transport the body frame as the spine falls; joints no longer
      // stay fixed to world-horizontal yaw while the torso rolls.
      this.nextFallUp.subVectors(this.chest.pos, this.pelvis.pos);
      if (this.nextFallUp.lengthSq() < 1e-8) this.nextFallUp.copy(this.fallUp);
      else this.nextFallUp.normalize();
      if (!this.fallFrameActive) {
        this.fallRight.copy(this.anchors.right);
        this.fallUp.set(0, 1, 0);
        this.fallFrameActive = true;
      }
      this.fallRotation.setFromUnitVectors(this.fallUp, this.nextFallUp);
      this.fallRight.applyQuaternion(this.fallRotation).normalize();
      this.fallUp.copy(this.nextFallUp);
      this.anchors.right.copy(this.fallRight);
      this.anchors.fwd.crossVectors(this.fallRight, this.fallUp).normalize();
      this.anchors.lHip.copy(this.pelvis.pos).addScaledVector(this.fallRight, -this.anthropometry.hipHalfWidth);
      this.anchors.rHip.copy(this.pelvis.pos).addScaledVector(this.fallRight, this.anthropometry.hipHalfWidth);
      this.anchors.lShoulder.copy(this.chest.pos).addScaledVector(this.fallRight, -this.anthropometry.shoulderHalfWidth);
      this.anchors.rShoulder.copy(this.chest.pos).addScaledVector(this.fallRight, this.anthropometry.shoulderHalfWidth);
      return this.anchors;
    }
    this.fallFrameActive = false;
    const pYaw = this.facingYaw + pelvisTwist;
    this._pRight.set(Math.cos(pYaw), 0, -Math.sin(pYaw));
    this.anchors.lHip
      .copy(this.pelvis.pos)
      .addScaledVector(this._pRight, -this.anthropometry.hipHalfWidth);
    this.anchors.lHip.y += pelvicList;
    this.anchors.rHip
      .copy(this.pelvis.pos)
      .addScaledVector(this._pRight, this.anthropometry.hipHalfWidth);
    this.anchors.rHip.y -= pelvicList;

    const sYaw = this.facingYaw + shoulderTwist;
    this._sRight.set(Math.cos(sYaw), 0, -Math.sin(sYaw));
    this.anchors.lShoulder
      .copy(this.chest.pos)
      .addScaledVector(this._sRight, -this.anthropometry.shoulderHalfWidth);
    this.anchors.rShoulder
      .copy(this.chest.pos)
      .addScaledVector(this._sRight, this.anthropometry.shoulderHalfWidth);

    return this.anchors;
  }

  public resetAt(x: number, y: number, z: number, yaw = 0): void {
    this.rollMode = false;
    this.rollPoseInitialized = false;
    this.ragdollMode = false;
    this.climbMode = false;
    this.ropeMode = false;
    this.crawlFactor = 0;
    this.proneFactor = 0;
    this.activeFootTraction = 1.0;
    this.traversalHandActive.fill(false);
    this.mantleLegContacts = false;
    this.getUpBlend = 1.0;
    this.hitStun = 0;
    this.muscleTone = 1;
    this.limbTone.torso = 1;
    this.limbTone.lArm = 1;
    this.limbTone.rArm = 1;
    this.limbTone.lLeg = 1;
    this.limbTone.rLeg = 1;
    this.limbShockHold.torso = 0;
    this.limbShockHold.lArm = 0;
    this.limbShockHold.rArm = 0;
    this.limbShockHold.lLeg = 0;
    this.limbShockHold.rLeg = 0;
    this.shockTime = 0;
    this.protectiveTime = 0;
    this.ragdollActiveTime = 0;
    this.recoveryPhase = 0;
    this.landingSquash = 0;
    this.landingBalanceTimer = 0;
    this.landingSide = 0;
    this.landingTier = 0;
    this.landingTimer = 0;
    this.landingDuration = 0;
    this.landingImpactVel = 0;
    this.autoRecoverEligible = false;
    this.autoRecoverTimer = 0;
    this.slipOffTimer = 0;
    this.slipStartGroundY = y;
    this.isJumpAirborne = false;
    this.stumbleTimer = 0;
    this.airTime = 0;
    this.airFlailIntensity = 0;
    this.slipDir.set(0, 0, 0);
    this.jumpTimer = 0;
    this.minVelY = 0;
    this.grounded = true;
    this.wasGrounded = true;
    this.facingYaw = yaw;

    const rightX = Math.cos(yaw);
    const rightZ = -Math.sin(yaw);

    const p = this.anthropometry;
    const h = p.footSoleOffset / 0.08;
    const pelvisY = y + p.standingPelvisHeight - 0.002 * h;
    const chestY = pelvisY + p.spineLen;
    this.pelvis.pos.set(x, pelvisY, z);
    this.chest.pos.set(x, chestY, z);
    this.head.pos.set(x, chestY + p.neckLen, z);
    const kneeY = y + p.footSoleOffset + p.shinLen;
    this.lKnee.pos.set(x - rightX * p.hipHalfWidth, kneeY, z - rightZ * p.hipHalfWidth);
    this.lFoot.pos.set(x - rightX * p.hipHalfWidth, y + p.footSoleOffset, z - rightZ * p.hipHalfWidth);
    this.rKnee.pos.set(x + rightX * p.hipHalfWidth, kneeY, z + rightZ * p.hipHalfWidth);
    this.rFoot.pos.set(x + rightX * p.hipHalfWidth, y + p.footSoleOffset, z + rightZ * p.hipHalfWidth);
    const elbowWidth = p.shoulderHalfWidth + 0.035 * h;
    const handWidth = elbowWidth + 0.02 * h;
    const elbowY = chestY - p.upperArmLen + 0.01 * h;
    const handY = elbowY - p.forearmLen;
    this.lElbow.pos.set(x - rightX * elbowWidth, elbowY, z - rightZ * elbowWidth);
    this.lHand.pos.set(x - rightX * handWidth, handY, z - rightZ * handWidth);
    this.rElbow.pos.set(x + rightX * elbowWidth, elbowY, z + rightZ * elbowWidth);
    this.rHand.pos.set(x + rightX * handWidth, handY, z + rightZ * handWidth);
    const radii = [0.14,0.16,0.15,0.085,0.08,0.085,0.08,0.065,0.06,0.065,0.06];
    for (let i = 0; i < this.allNodes.length; i++) this.allNodes[i].r = radii[i] * h;

    for (let i = 0; i < this.allNodes.length; i++) {
      this.allNodes[i].vel.set(0, 0, 0);
      this.allNodes[i].prevPos.copy(this.allNodes[i].pos);
      this.allNodes[i].renderPrevPos.copy(this.allNodes[i].pos);
    }
    this.updateAnchors(0, 0, 0);
  }

  public pivotLimbsAroundPelvis(
    deltaYaw: number,
    leftSwingStart: THREE.Vector3 | null,
    rightSwingStart: THREE.Vector3 | null
  ): void {
    if (Math.abs(deltaYaw) <= 1e-4) return;
    _pivotQ.setFromAxisAngle(_upAxis, deltaYaw * 0.85);
    const pivotNodes = [this.lElbow, this.lHand, this.rElbow, this.rHand, this.lKnee, this.rKnee];
    for (let i = 0; i < pivotNodes.length; i++) {
      pivotNodes[i].pos.sub(this.pelvis.pos).applyQuaternion(_pivotQ).add(this.pelvis.pos);
      pivotNodes[i].vel.applyQuaternion(_pivotQ);
    }

    _footPivotQ.setFromAxisAngle(_upAxis, deltaYaw * 0.55);
    if (leftSwingStart) {
      leftSwingStart.sub(this.pelvis.pos).applyQuaternion(_footPivotQ).add(this.pelvis.pos);
    }
    if (rightSwingStart) {
      rightSwingStart.sub(this.pelvis.pos).applyQuaternion(_footPivotQ).add(this.pelvis.pos);
    }
  }

  public captureRenderPose(): void {
    for (const node of this.allNodes) node.renderPrevPos.copy(node.pos);
  }

  public applyActiveLocomotionForces(
    dt: number,
    gravity: number,
    stiffness: number,
    desiredVx: number,
    desiredVz: number,
    gaitOut: GaitFrameOutput,
    lFootTarget: THREE.Vector3,
    lFootVel: THREE.Vector3,
    lKneeTarget: THREE.Vector3,
    lKneeVel: THREE.Vector3,
    rFootTarget: THREE.Vector3,
    rFootVel: THREE.Vector3,
    rKneeTarget: THREE.Vector3,
    rKneeVel: THREE.Vector3,
    leftPlanted = false,
    rightPlanted = false,
    carry?: CarryLoadState
  ): void {
    const inLandingRoll = gaitOut.locomotionState === 'roll';
    this.rollMode = inLandingRoll;
    if (!inLandingRoll) this.rollPoseInitialized = false;
    this.climbMode = !!gaitOut.climbActive;
    this.ladderMode = !!gaitOut.ladderActive;
    this.ropeMode = !!gaitOut.ropeActive;
    this.crawlFactor = gaitOut.crawlBlend ?? 0;
    this.proneFactor = gaitOut.proneBlend ?? 0;
    const traction = THREE.MathUtils.clamp(gaitOut.tractionFactor ?? 1.0, 0.15, 1.0);
    this.activeFootTraction = traction;
    this.mantleLegContacts = gaitOut.mantleActive && !!gaitOut.mantleLegTransfer;
    if (this.mantleLegContacts) {
      this.mantleFootGoals[0].copy(lFootTarget);
      this.mantleFootGoals[1].copy(rFootTarget);
      this.mantleFloor = Math.min(gaitOut.terrain.centerY, gaitOut.terrain.aheadY) - 0.20 * this.anthropometry.footSoleOffset / 0.08;
    }
    const carrying = !!(carry?.active && !this.ragdollMode && !gaitOut.ropeActive && !gaitOut.climbActive && !gaitOut.mantleActive && !gaitOut.ladderActive && !gaitOut.traversalOverrideActive);
    const simMass = carrying ? carry!.massKg / 5 : 0;
    const carryMassRatio = 14.1 / (14.1 + simMass);
    const traversal =
      gaitOut.mantleActive ||
      gaitOut.climbActive ||
      gaitOut.ropeActive ||
      !!gaitOut.ladderActive ||
      !!gaitOut.traversalOverrideActive ||
      gaitOut.locomotionState === 'squeeze' ||
      gaitOut.locomotionState === 'push' ||
      gaitOut.locomotionState === 'pull';
    this.traversalHandActive[0] = traversal && (gaitOut.lHandContactActive || !!gaitOut.ropeActive);
    this.traversalHandActive[1] = traversal && (gaitOut.rHandContactActive || !!gaitOut.ropeActive);
    this.traversalHands[0].copy(gaitOut.lHandTarget);
    this.traversalHands[1].copy(gaitOut.rHandTarget);
    this.traversalHandNormals[0].copy(gaitOut.lHandPalmNormal);
    this.traversalHandNormals[1].copy(gaitOut.rHandPalmNormal);
    const stiff = stiffness * (0.32 + 0.68 * this.getUpBlend) * (0.20 + 0.80 * this.muscleTone);

    // Gravity compensation when grounded, climbing/hanging, or in kinematic traversal override so PD springs track targets accurately
    if (this.grounded || gaitOut.climbActive || gaitOut.mantleActive || gaitOut.ropeActive || gaitOut.ladderActive || gaitOut.traversalZeroGravity) {
      for (let i = 0; i < this.allNodes.length; i++) {
        this.allNodes[i].vel.y += gravity * dt * Math.min(1.0, stiff);
      }
      if (carrying && simMass > 0) {
        const loadPull = simMass * gravity * 0.42 * dt;
        this.chest.vel.y -= (loadPull * 0.50) / this.chest.mass;
        this.pelvis.vel.y -= (loadPull * 0.22) / this.pelvis.mass;
        this.lHand.vel.y -= (loadPull * 0.14) / this.lHand.mass;
        this.rHand.vel.y -= (loadPull * 0.14) / this.rHand.mass;
      }
    }

    if (gaitOut.mantleActive) {
      applySpringForce(
        this.pelvis.pos,
        this.pelvis.vel,
        gaitOut.mantleTargetPelvis,
        _torsoVel.set(0, gaitOut.targetPelvisVelY, 0),
        440 * stiff,
        28,
        dt
      );
    } else if (gaitOut.climbActive || gaitOut.ropeActive || gaitOut.ladderActive) {
      const kp = gaitOut.ropeActive ? 580 * stiff : gaitOut.ladderActive ? 450 * stiff : 420 * stiff;
      const kd = gaitOut.ropeActive ? 48 : 29;
      applySpringForce(
        this.pelvis.pos,
        this.pelvis.vel,
        gaitOut.climbTargetPelvis,
        gaitOut.climbTargetVel,
        kp,
        kd,
        dt
      );
    } else if (gaitOut.traversalOverrideActive && gaitOut.traversalTargetPelvis && gaitOut.traversalTargetVel) {
      applySpringForce(
        this.pelvis.pos,
        this.pelvis.vel,
        gaitOut.traversalTargetPelvis,
        gaitOut.traversalTargetVel,
        460 * stiff,
        32,
        dt
      );
    } else {
      let accel = (this.grounded ? (gaitOut.locomotionState === 'run' ? 19.0 : 15.5) * stiff : 4.6 * stiff * (1 - 0.72 * this.airFlailIntensity)) * carryMassRatio;
      if (this.grounded) {
        accel *= traction;
        if (gaitOut.locomotionState === 'pivot_turn') accel = 26.0 * stiff * traction;
        else if (gaitOut.locomotionState === 'stumble') accel *= 0.28;
        else if (gaitOut.slopeSlideActive || gaitOut.locomotionState === 'slope_slide') accel *= 0.25;
        else if (gaitOut.locomotionState === 'hard_stop') accel *= 1.45;
        else if (gaitOut.locomotionState === 'stop') accel *= 0.84;
      }
      if (this.hitStun > 0) accel *= 0.18;
      else if (this.stumbleTimer > 0 && Math.abs(desiredVx) + Math.abs(desiredVz) < 0.1) accel *= 0.24;
      const blend = Math.min(1, accel * dt);
      const sgx = gaitOut.slideGravityX ?? 0;
      const sgz = gaitOut.slideGravityZ ?? 0;
      const sgLen = this.grounded && gaitOut.slopeSlideActive ? Math.hypot(sgx, sgz) : 0;
      if (sgLen > 1e-4) {
        const sdx = sgx / sgLen;
        const sdz = sgz / sgLen;
        const curDown = this.pelvis.vel.x * sdx + this.pelvis.vel.z * sdz;
        const desDown = desiredVx * sdx + desiredVz * sdz;
        const nextDown =
          desDown < -0.15
            ? curDown + (desDown - curDown) * blend
            : curDown > desDown
              ? curDown + (desDown - curDown) * (blend * 0.08)
              : curDown + (desDown - curDown) * blend;
        const perpX = -sdz;
        const perpZ = sdx;
        const curLat = this.pelvis.vel.x * perpX + this.pelvis.vel.z * perpZ;
        const desLat = desiredVx * perpX + desiredVz * perpZ;
        const nextLat = curLat + (desLat - curLat) * blend;
        this.pelvis.vel.x = sdx * nextDown + perpX * nextLat + sgx * dt;
        this.pelvis.vel.z = sdz * nextDown + perpZ * nextLat + sgz * dt;
        this.chest.vel.x += sgx * 0.65 * dt;
        this.chest.vel.z += sgz * 0.65 * dt;
      } else {
        this.pelvis.vel.x += (desiredVx - this.pelvis.vel.x) * blend;
        this.pelvis.vel.z += (desiredVz - this.pelvis.vel.z) * blend;
      }

      // Capture-point feedback: balance against the actual support segment, not
      // the pelvis alone. Restrict to near-idle upright stance so crawling on all fours is not opposed.
      if (this.grounded && this.crawlFactor < 0.2 && this.hitStun <= 0 && this.getUpBlend > 0.9 &&
          this.slipOffTimer <= 0 && this.landingTier === 0 && !gaitOut.slopeSlideActive && traction > 0.55 &&
          (leftPlanted || rightPlanted) && Math.hypot(desiredVx, desiredVz) < 0.35) {
        _centerMass.set(0, 0, 0);
        _centerVelocity.set(0, 0, 0);
        let mass = 0;
        for (const node of this.allNodes) {
          _centerMass.addScaledVector(node.pos, node.mass);
          _centerVelocity.addScaledVector(node.vel, node.mass);
          mass += node.mass;
        }
        if (carrying && simMass > 0) {
          _centerMass.addScaledVector(carry!.worldPos, simMass);
          _centerVelocity.addScaledVector(this.pelvis.vel, simMass);
          mass += simMass;
        }
        _centerMass.divideScalar(mass);
        _centerVelocity.divideScalar(mass);
        const horizon = Math.sqrt(Math.max(0.15, _centerMass.y - this.groundY) / Math.max(1, gravity));
        const cx = _centerMass.x + _centerVelocity.x * horizon;
        const cz = _centerMass.z + _centerVelocity.z * horizon;
        if (leftPlanted && rightPlanted) {
          const dx = rFootTarget.x - lFootTarget.x, dz = rFootTarget.z - lFootTarget.z;
          const t = THREE.MathUtils.clamp(((cx - lFootTarget.x) * dx + (cz - lFootTarget.z) * dz) / Math.max(1e-8, dx * dx + dz * dz), 0, 1);
          _supportPoint.copy(lFootTarget).lerp(rFootTarget, t);
        } else {
          _supportPoint.copy(leftPlanted ? lFootTarget : rFootTarget);
        }
        const ex = cx - _supportPoint.x, ez = cz - _supportPoint.z;
        const error = Math.hypot(ex, ez);
        const deadZone = 0.065;
        if (error > deadZone) {
          const gain = Math.min(2.5, (error - deadZone) * 12) / error;
          this.pelvis.vel.x -= ex * gain * dt;
          this.pelvis.vel.z -= ez * gain * dt;
        }
      }

      if (this.grounded) {
        const pyErr = gaitOut.targetPelvisY - this.pelvis.pos.y;
        const pvErr = gaitOut.targetPelvisVelY - this.pelvis.vel.y;
        this.pelvis.vel.y += (pyErr * 340 * stiff + pvErr * 22) * dt;
      }
    }

    const torsoTone = this.limbTone.torso;
    const lLegTone = this.limbTone.lLeg;
    const rLegTone = this.limbTone.rLeg;
    const lArmTone = this.limbTone.lArm;
    const rArmTone = this.limbTone.rArm;

    const postureGain =
      (this.hitStun > 0
        ? 0.30
        : this.grounded
          ? this.stumbleTimer > 0
            ? 0.88
            : 1.0
          : Math.max(0.74, 1.0 - this.airFlailIntensity * 0.22)) *
      (0.4 + 0.6 * this.getUpBlend);
    // Feed real vertical velocity so torso/chest/head climb smoothly WITH pelvis on ramps & stairs!
    _torsoVel.set(this.pelvis.vel.x, this.pelvis.vel.y, this.pelvis.vel.z);

    _chestTarget.copy(this.pelvis.pos).add(gaitOut.chestOffset);
    const chestStiff = gaitOut.ropeActive ? 520 : 390;
    const chestKd = gaitOut.ropeActive ? 44 : 28;
    let chestVelocity = _torsoVel;
    let headVelocity = _torsoVel;
    if (inLandingRoll) {
      // Track the rotating spine and neck, not just the pelvis translation.
      // Otherwise the PD damping resists the intended tuck and then snaps to catch up.
      if (this.rollPoseInitialized) {
        const invDt = 1 / Math.max(1e-4, dt);
        chestVelocity = _rollChestVelocity.subVectors(gaitOut.chestOffset, this.previousRollChest)
          .multiplyScalar(invDt).clampLength(0, 5.5).add(_torsoVel);
        headVelocity = _rollHeadVelocity.subVectors(gaitOut.headOffset, this.previousRollHead)
          .multiplyScalar(invDt).clampLength(0, 5.5).add(chestVelocity);
      }
      this.previousRollChest.copy(gaitOut.chestOffset);
      this.previousRollHead.copy(gaitOut.headOffset);
      this.rollPoseInitialized = true;
    }
    applySpringForce(this.chest.pos, this.chest.vel, _chestTarget, chestVelocity, chestStiff * stiff * postureGain * torsoTone, chestKd * postureGain * torsoTone, dt);

    _headTarget.copy(this.chest.pos).add(gaitOut.headOffset);
    applySpringForce(this.head.pos, this.head.vel, _headTarget, headVelocity, 330 * stiff * postureGain * torsoTone, 24 * postureGain * torsoTone, dt);

    // Feet & Knees PD tracking with target velocity feedforward
    const isRunning = gaitOut.locomotionState === 'run';
    const isStumble = gaitOut.locomotionState === 'stumble';
    const legGain = gaitOut.mantleActive || gaitOut.climbActive || gaitOut.ladderActive || gaitOut.traversalOverrideActive ? 1.25 : (isRunning ? 1.65 : isStumble ? 1.42 : 1.0) + 0.15 * this.crawlFactor;
    const legMaxAccel = gaitOut.mantleActive ? 340 : isRunning ? 520 : isStumble ? 320 : 180;
    const footKd = isRunning ? 52 : gaitOut.ropeActive ? 38 : 32;
    const kneeKd = isRunning ? 45 : gaitOut.ropeActive ? 34 : 26;
    applySpringForce(this.lFoot.pos, this.lFoot.vel, lFootTarget, lFootVel, 480 * stiff * legGain * lLegTone, footKd * lLegTone, dt, legMaxAccel);
    applySpringForce(this.lKnee.pos, this.lKnee.vel, lKneeTarget, lKneeVel, 370 * stiff * legGain * lLegTone, kneeKd * lLegTone, dt, legMaxAccel);
    applySpringForce(this.rFoot.pos, this.rFoot.vel, rFootTarget, rFootVel, 480 * stiff * legGain * rLegTone, footKd * rLegTone, dt, legMaxAccel);
    applySpringForce(this.rKnee.pos, this.rKnee.vel, rKneeTarget, rKneeVel, 370 * stiff * legGain * rLegTone, kneeKd * rLegTone, dt, legMaxAccel);

    // Arms (stronger stiffness + critical damping + local velocity feedforward when sprinting, on rope, on ladder, or carrying weight)
    const armRunBoost = isRunning ? 2.65 : 1.0;
    const armKd = isRunning ? 46 : gaitOut.ropeActive ? 34 : carrying ? 26 : 19;
    const handKd = isRunning ? 45 : gaitOut.ropeActive ? 34 : carrying ? 25 : 18;
    const armMaxAccel = isRunning ? 480 : gaitOut.ropeActive ? 280 : carrying ? 240 : 180;
    const lArmStiff = (gaitOut.mantleActive || gaitOut.climbActive || gaitOut.ropeActive || gaitOut.ladderActive || gaitOut.traversalOverrideActive || gaitOut.lHandContactActive || carrying ? 1.72 : armRunBoost + 0.25 * this.crawlFactor) * lArmTone;
    const rArmStiff = (gaitOut.mantleActive || gaitOut.climbActive || gaitOut.ropeActive || gaitOut.ladderActive || gaitOut.traversalOverrideActive || gaitOut.rHandContactActive || carrying ? 1.72 : armRunBoost + 0.25 * this.crawlFactor) * rArmTone;
    const isClimbingTraversal = !!(gaitOut.mantleActive || gaitOut.climbActive || gaitOut.ladderActive || gaitOut.traversalOverrideActive);
    const armVelRef = gaitOut.locomotionState === 'ladder_slide' ? gaitOut.climbTargetVel : isClimbingTraversal ? _v1.set(0, 0, 0) : _torsoVel;
    const lElbowVelRef = !isClimbingTraversal && gaitOut.lElbowVel ? gaitOut.lElbowVel : armVelRef;
    const lHandVelRef = !isClimbingTraversal && gaitOut.lHandVel ? gaitOut.lHandVel : armVelRef;
    const rElbowVelRef = !isClimbingTraversal && gaitOut.rElbowVel ? gaitOut.rElbowVel : armVelRef;
    const rHandVelRef = !isClimbingTraversal && gaitOut.rHandVel ? gaitOut.rHandVel : armVelRef;

    applySpringForce(this.lElbow.pos, this.lElbow.vel, gaitOut.lElbowTarget, lElbowVelRef, 235 * stiff * postureGain * lArmStiff, armKd * postureGain * lArmTone, dt, armMaxAccel);
    applySpringForce(this.lHand.pos, this.lHand.vel, gaitOut.lHandTarget, lHandVelRef, 220 * stiff * postureGain * lArmStiff, handKd * postureGain * lArmTone, dt, armMaxAccel);
    applySpringForce(this.rElbow.pos, this.rElbow.vel, gaitOut.rElbowTarget, rElbowVelRef, 235 * stiff * postureGain * rArmStiff, armKd * postureGain * rArmTone, dt, armMaxAccel);
    applySpringForce(this.rHand.pos, this.rHand.vel, gaitOut.rHandTarget, rHandVelRef, 220 * stiff * postureGain * rArmStiff, handKd * postureGain * rArmTone, dt, armMaxAccel);
  }

  public integrateAndSolve(
    dt: number,
    gravity: number,
    world: CollisionWorld,
    pelvisTwist: number,
    shoulderTwist: number,
    pelvicList: number,
    nowMs: number,
    onImpact?: (intensity: number) => void,
    lSwinging = false,
    rSwinging = false
  ): void {
    const recoveryWasActive = this.recoveryPhase > 0;
    this.applyFallResponse(dt, world);
    if (recoveryWasActive) return;
    // Apply gravity and subtle aerodynamic damping, then integrate positions
    const airDamp = Math.max(0, 1 - 0.35 * dt);
    for (let i = 0; i < this.allNodes.length; i++) {
      const n = this.allNodes[i];
      this.stepOrigins[i].copy(n.pos);
      n.vel.y -= gravity * dt;
      n.vel.multiplyScalar(airDamp);
      if (n.vel.lengthSq() > 1225) {
        n.vel.setLength(35);
      }
      n.pos.addScaledVector(n.vel, dt);
      n.prevPos.copy(n.pos);
    }

    const iterations = this.ragdollMode ? 9 : 6;
    const lShinR = !this.ragdollMode && lSwinging ? 0.042 : 0.065;
    const rShinR = !this.ragdollMode && rSwinging ? 0.042 : 0.065;
    const rollHeadClearance = this.rollMode && !this.ragdollMode ? this.anthropometry.footSoleOffset * 0.50 : 0;

    for (let iter = 0; iter < iterations; iter++) {
      this.solveDistance(this.pelvis, this.chest, this.anthropometry.spineLen, 0.96);
      this.solveDistance(this.chest, this.head, this.anthropometry.neckLen, 0.96);

      const anchors = this.updateAnchors(pelvisTwist, shoulderTwist, pelvicList);
      this.solveAnchorDistance(anchors.lHip, this.lKnee, this.anthropometry.thighLen, 0.96, this.pelvis);
      this.solveDistance(this.lKnee, this.lFoot, this.anthropometry.shinLen, 0.96);

      this.solveAnchorDistance(anchors.rHip, this.rKnee, this.anthropometry.thighLen, 0.96, this.pelvis);
      this.solveDistance(this.rKnee, this.rFoot, this.anthropometry.shinLen, 0.96);

      this.solveAnchorDistance(anchors.lShoulder, this.lElbow, this.anthropometry.upperArmLen, 0.92, this.chest);
      this.solveDistance(this.lElbow, this.lHand, this.anthropometry.forearmLen, 0.92);

      this.solveAnchorDistance(anchors.rShoulder, this.rElbow, this.anthropometry.upperArmLen, 0.92, this.chest);
      this.solveDistance(this.rElbow, this.rHand, this.anthropometry.forearmLen, 0.92);

      // Anatomical hinge / cone constraints (prevent backward knee bending & extreme spine inversion)
      if ((this.climbMode || this.ladderMode) && !this.ragdollMode) {
        const fwdW = this.ladderMode ? 0.96 : 0.80;
        const outW = this.ladderMode ? 0.06 : 0.48;
        _v2.copy(anchors.fwd).multiplyScalar(fwdW).addScaledVector(anchors.right, -outW).normalize();
        this.constrainKneeHinge(anchors.lHip, this.lKnee, this.lFoot, _v2);
        _v2.copy(anchors.fwd).multiplyScalar(fwdW).addScaledVector(anchors.right, outW).normalize();
        this.constrainKneeHinge(anchors.rHip, this.rKnee, this.rFoot, _v2);
      } else if (this.proneFactor > 0.2 && !this.ragdollMode) {
        _v2
          .copy(anchors.fwd)
          .multiplyScalar(1 - this.proneFactor * 0.72)
          .addScaledVector(anchors.right, -this.proneFactor * 0.92)
          .addScaledVector(_upAxis, this.proneFactor * 0.10)
          .normalize();
        this.constrainKneeHinge(anchors.lHip, this.lKnee, this.lFoot, _v2);
        _v2
          .copy(anchors.fwd)
          .multiplyScalar(1 - this.proneFactor * 0.72)
          .addScaledVector(anchors.right, this.proneFactor * 0.92)
          .addScaledVector(_upAxis, this.proneFactor * 0.10)
          .normalize();
        this.constrainKneeHinge(anchors.rHip, this.rKnee, this.rFoot, _v2);
      } else {
        this.constrainKneeHinge(anchors.lHip, this.lKnee, this.lFoot, anchors.fwd);
        this.constrainKneeHinge(anchors.rHip, this.rKnee, this.rFoot, anchors.fwd);
      }
      if (!this.ropeMode) {
        this.constrainElbowHinge(anchors.lShoulder, this.lElbow, this.lHand, anchors.fwd);
        this.constrainElbowHinge(anchors.rShoulder, this.rElbow, this.rHand, anchors.fwd);
      }
      this.constrainSpineCone(this.pelvis, this.chest, this.head);

      // Positional flexion constraints complement the directional hinge guards.
      this.constrainFlexion(anchors.lHip, this.lKnee, this.lFoot, KNEE_LIMITS.max);
      this.constrainFlexion(anchors.rHip, this.rKnee, this.rFoot, KNEE_LIMITS.max);
      this.constrainFlexion(anchors.lShoulder, this.lElbow, this.lHand, ELBOW_LIMITS.max);
      this.constrainFlexion(anchors.rShoulder, this.rElbow, this.rHand, ELBOW_LIMITS.max);
      // Broad shoulder cone prevents extreme backwards elevation, without restricting overhead reach.
      this.constrainShoulder(anchors.lShoulder, this.lElbow, anchors.fwd, this.ragdollMode ? 0.22 : 0.35);
      this.constrainShoulder(anchors.rShoulder, this.rElbow, anchors.fwd, this.ragdollMode ? 0.22 : 0.35);

      // Passive ragdoll resolves all capsules; active poses retain explicit contacts.
      if (this.ragdollMode) {
        this.solveBodyContacts(anchors);
      } else {
      // Distance alone also permits a mirrored pose. Preserve anatomical order
      // relative to the current body frame before resolving world contacts.
      const half = this.anthropometry.hipHalfWidth;
      this.keepSide(this.lFoot, this.pelvis, anchors.right, -1, half * 0.46);
      this.keepSide(this.rFoot, this.pelvis, anchors.right, 1, half * 0.46);
      this.keepSide(this.lKnee, this.pelvis, anchors.right, -1, half * 0.55);
      this.keepSide(this.rKnee, this.pelvis, anchors.right, 1, half * 0.55);
      this.keepSide(this.lElbow, this.chest, anchors.right, -1, half * 0.6);
      this.keepSide(this.rElbow, this.chest, anchors.right, 1, half * 0.6);
      if (this.ladderMode || !this.traversalHandActive[0]) this.keepSide(this.lHand, this.chest, anchors.right, -1, half * 0.2);
      if (this.ladderMode || !this.traversalHandActive[1]) this.keepSide(this.rHand, this.chest, anchors.right, 1, half * 0.2);
      // Self-collisions
      this.pushOutOfSegment(this.lElbow, this.pelvis.pos, this.chest.pos, 0.175);
      this.pushOutOfSegment(this.lHand, this.pelvis.pos, this.chest.pos, 0.175);
      this.pushOutOfSegment(this.rElbow, this.pelvis.pos, this.chest.pos, 0.175);
      this.pushOutOfSegment(this.rHand, this.pelvis.pos, this.chest.pos, 0.175);

      const headHandSep = this.ropeMode ? 0.16 : this.crawlFactor > 0.3 ? 0.20 : 0.22;
      this.separateNodes(this.head, this.lHand, headHandSep);
      this.separateNodes(this.head, this.rHand, headHandSep);
      this.separateNodes(this.lKnee, this.rKnee, 0.22);
      this.separateNodes(this.lFoot, this.rFoot, 0.20);
      this.separateSegmentMid(anchors.lHip, this.lKnee, anchors.rHip, this.rKnee, 0.19);
      this.separateSegmentMid(this.lKnee.pos, this.lFoot, this.rKnee.pos, this.rFoot, 0.18);
      this.separateNodes(this.lHand, this.rHand, 0.15);
      if (iter >= iterations - 2) this.solveBodyContacts(anchors, true);
      }

      // World OBB sphere constraints
      for (let i = 0; i < this.allNodes.length; i++) {
        const n = this.allNodes[i];
        world.resolveSphere(n.pos, null, n.r + (n === this.head ? rollHeadClearance : 0), 0.1, 0.85);
      }

      // Mid-shin capsule collision against stairs/edges so shins never slice through step nosings
      if (this.mantleLegContacts && !this.ragdollMode) {
        this.resolveMantleShin(this.lKnee, this.lFoot, world);
        this.resolveMantleShin(this.rKnee, this.rFoot, world);
      } else {
        this.resolveMidSegmentWorld(this.lKnee, this.lFoot, lShinR, world);
        this.resolveMidSegmentWorld(this.rKnee, this.rFoot, rShinR, world);
      }
      if (!this.ragdollMode && this.mantleLegContacts) {
        const scale=this.anthropometry.footSoleOffset/0.08;
        // Knee and foot contacts with the torso are solved again after world correction.
        this.pushOutOfSegment(this.lKnee,this.pelvis.pos,this.chest.pos,0.155*scale);
        this.pushOutOfSegment(this.rKnee,this.pelvis.pos,this.chest.pos,0.155*scale);
        this.pushOutOfSegment(this.lFoot,this.pelvis.pos,this.chest.pos,0.155*scale);
        this.pushOutOfSegment(this.rFoot,this.pelvis.pos,this.chest.pos,0.155*scale);
        world.resolveSphere(this.lKnee.pos,null,this.lKnee.r,0,0);
        world.resolveSphere(this.rKnee.pos,null,this.rKnee.r,0,0);
        world.resolveSphere(this.lFoot.pos,null,this.lFoot.r,0,0);
        world.resolveSphere(this.rFoot.pos,null,this.rFoot.r,0,0);
      }
      if (this.ragdollMode) {
        const scale = this.anthropometry.footSoleOffset / 0.08;
        this.resolveMidSegmentWorld(this.pelvis, this.chest, 0.13 * scale, world);
        this.resolveMidSegmentWorld(this.chest, this.head, 0.075 * scale, world);
        this.resolveMidSegmentWorld(this.lElbow, this.lHand, 0.05 * scale, world);
        this.resolveMidSegmentWorld(this.rElbow, this.rHand, 0.05 * scale, world);
      }
    }

    // The PD motors alone can lag behind a moving torso. Re-solve a reachable
    // planted palm against the actual, post-physics shoulder. Keep world collision.
    if (!this.ragdollMode && (this.traversalHandActive[0]||this.traversalHandActive[1])) {
      const a=this.updateAnchors(pelvisTwist,shoulderTwist,pelvicList);
      for(let i=0;i<2;i++){
        if(!this.traversalHandActive[i]) continue;
        const hand=i===0?this.lHand:this.rHand, elbow=i===0?this.lElbow:this.rElbow;
        const shoulder=i===0?a.lShoulder:a.rShoulder;
        const goal=this.traversalHands[i], normal=this.traversalHandNormals[i];
        if (this.ropeMode) {
          this.traversalPole
            .copy(a.fwd).multiplyScalar(0.32)
            .addScaledVector(a.right, i === 0 ? -0.76 : 0.76)
            .addScaledVector(_upAxis, -0.56)
            .normalize();
        } else if (this.ladderMode) {
          // Rail palm normals point inward; they must not pull elbows across the torso.
          this.traversalPole.copy(a.fwd).multiplyScalar(-0.45)
            .addScaledVector(a.right, i === 0 ? -0.42 : 0.42)
            .addScaledVector(_upAxis, -0.78).normalize();
        } else {
          this.traversalPole
            .copy(normal)
            .multiplyScalar(this.climbMode ? 0.46 : 1.0)
            .addScaledVector(a.right, i === 0 ? (this.climbMode ? -0.34 : -0.35) : (this.climbMode ? 0.34 : 0.35));
          this.traversalPole.y -= this.climbMode ? 0.82 : 0.8;
        }
        solveTwoBoneIK(shoulder,goal,this.traversalPole,this.anthropometry.upperArmLen,this.anthropometry.forearmLen,
          this.traversalElbow,this.traversalPalm,0.999,ELBOW_LIMITS);
        const maxHandErrSq = this.ropeMode ? 0.025 : 0.0025;
        if(this.traversalPalm.distanceToSquared(goal)>maxHandErrSq) continue;
        world.resolveSphere(this.traversalElbow,null,elbow.r,0,0);
        world.resolveSphere(this.traversalPalm,null,hand.r,0,0);
        if(this.traversalPalm.distanceToSquared(goal)>maxHandErrSq) continue;
        // A new contact can be a full arm span away on its first frame.
        const reach = Math.max(elbow.pos.distanceTo(this.traversalElbow), hand.pos.distanceTo(this.traversalPalm));
        const blend = reach > 0 ? Math.min(1, 9 * dt / reach) : 1;
        elbow.pos.lerp(this.traversalElbow,0.85 * blend);
        hand.pos.lerp(this.traversalPalm,blend * (this.ropeMode ? 0.92 : 1.0));
      }
    }

    // Velocity reconciliation & restitution
    const invDt = 1 / Math.max(1e-4, dt);
    for (let i = 0; i < this.allNodes.length; i++) {
      const n = this.allNodes[i];
      // Limit a single solver correction before converting it back to velocity.
      // Retain the motion of the torso and let final world contacts take priority.
      if (!this.ragdollMode && n !== this.pelvis && n !== this.chest) {
        const origin = this.stepOrigins[i];
        _v2.subVectors(this.pelvis.pos, this.stepOrigins[0]).add(origin);
        _v1.subVectors(n.pos, _v2);
        const budget = (n === this.head ? 8 : 14) * dt;
        if (_v1.lengthSq() > budget * budget) {
          n.pos.copy(_v2).add(_v1.setLength(budget));
          if (n === this.lKnee || n === this.rKnee) {
            this.pushOutOfSegment(n, this.pelvis.pos, this.chest.pos, 0.10 * this.anthropometry.footSoleOffset / 0.08);
          }
        }
        // The motion budget can leave a knee behind the rotating pelvis.
        if (n === this.lKnee || n === this.rKnee) {
          this.keepSide(n, this.pelvis, this.anchors.right, n === this.lKnee ? -1 : 1, this.anthropometry.hipHalfWidth * 0.55);
        }
        if (n === this.head) this.constrainSpineCone(this.pelvis, this.chest, this.head, true);
      }
      _v1.copy(n.pos).sub(n.prevPos).multiplyScalar(invDt);
      n.vel.addScaledVector(_v1, this.ragdollMode ? 0.34 : 0.62);
      if (this.ragdollMode && n.vel.lengthSq() > 1225) n.vel.setLength(35);

      const isActiveFoot = !this.ragdollMode && (n === this.lFoot || n === this.rFoot);
      // CollisionWorld.resolveSphere uses (friction * obb.friction) as tangential velocity retention;
      // low-traction ice/chutes need high retention so feet glide smoothly rather than snagging.
      const footTractionFric = this.activeFootTraction < 0.85 ? 6.5 : 0.992;
      const fric = isActiveFoot ? (this.slipOffTimer > 0 ? 0.18 : footTractionFric) : this.ragdollMode ? 0.84 : 0.80;
      const rest = this.ragdollMode ? 0.03 : 0.12;
      const hit = world.resolveSphere(n.pos, n.vel, n.r + (n === this.head ? rollHeadClearance : 0), rest, fric, _hitNormal);
      if (hit && n.vel.lengthSq() > 20 && nowMs - this.lastImpactTime > 120) {
        this.lastImpactTime = nowMs;
        onImpact?.(n.vel.length() * 0.24);
      }
    }

    if (!this.ragdollMode) {
      this.resolveActiveContacts(world);
      if (rollHeadClearance > 0) world.resolveSphere(this.head.pos, this.head.vel, this.head.r + rollHeadClearance, 0, 1);
    }

    if (!this.ragdollMode && this.mantleLegContacts) {
      const anchors = this.updateAnchors(pelvisTwist, shoulderTwist, pelvicList);
      this.correctRaisedMantleLeg(anchors.lHip, anchors, this.lKnee, this.lFoot, this.mantleFootGoals[0], -1, world);
      this.correctRaisedMantleLeg(anchors.rHip, anchors, this.rKnee, this.rFoot, this.mantleFootGoals[1], 1, world);
    }


    // Inter-joint viscous damping in ragdollMode eliminates floppy rubber-string jitter
    if (this.ragdollMode && this.recoveryPhase === 0) {
      const jointDamp = Math.min(0.32, 4.8 * dt);
      this.dampJointVelocity(this.pelvis, this.chest, jointDamp * 1.15);
      this.dampJointVelocity(this.chest, this.head, jointDamp * 1.10);
      this.dampJointVelocity(this.pelvis, this.lKnee, jointDamp);
      this.dampJointVelocity(this.pelvis, this.rKnee, jointDamp);
      this.dampJointVelocity(this.lKnee, this.lFoot, jointDamp * 0.95);
      this.dampJointVelocity(this.rKnee, this.rFoot, jointDamp * 0.95);
      this.dampJointVelocity(this.chest, this.lElbow, jointDamp * 0.85);
      this.dampJointVelocity(this.chest, this.rElbow, jointDamp * 0.85);
      this.dampJointVelocity(this.lElbow, this.lHand, jointDamp * 0.85);
      this.dampJointVelocity(this.rElbow, this.rHand, jointDamp * 0.85);
    }

    // Update get-up blend
    if (!this.ragdollMode && this.getUpBlend < 1.0) {
      this.getUpBlend = dampValue(this.getUpBlend, 1.0, 5.5, dt);
      if (this.getUpBlend > 0.995) this.getUpBlend = 1.0;
    }
  }

  // Contact projection may undo the neck cone or move a knee through the
  // midline. Share residual flexion with the chest when the head is blocked.
  private resolveActiveContacts(world: CollisionWorld): void {
    const right = this.anchors.right;
    const gap = _diff.subVectors(this.rKnee.pos, this.lKnee.pos).dot(right);
    const minGap = this.anthropometry.hipHalfWidth * 0.55;
    if (gap < minGap) {
      for (let pass = 0; pass < 2; pass++) {
        const err = minGap - _diff.subVectors(this.rKnee.pos, this.lKnee.pos).dot(right);
        if (err <= 1e-6) break;
        this.lKnee.pos.addScaledVector(right, -err * 0.5);
        this.rKnee.pos.addScaledVector(right, err * 0.5);
        world.resolveSphere(this.lKnee.pos, null, this.lKnee.r, 0, 0);
        world.resolveSphere(this.rKnee.pos, null, this.rKnee.r, 0, 0);
      }
    }
    for (let pass = 0; pass < 4; pass++) {
      _v1.subVectors(this.chest.pos, this.pelvis.pos).normalize();
      _v2.subVectors(this.head.pos, this.chest.pos).normalize();
      const dot = _v1.dot(_v2);
      if (dot >= 0.34) break;
      _diff.subVectors(_v2, _v1).normalize();
      this.chest.pos.addScaledVector(_diff, Math.min(0.028, (0.35 - dot) * 0.16));
      world.resolveSphere(this.chest.pos, null, this.chest.r, 0, 0);
      this.constrainSpineCone(this.pelvis, this.chest, this.head, true);
      world.resolveSphere(this.head.pos, null, this.head.r, 0, 0);
    }
  }

  // The ledge contact can eject a tucked ankle well above its hip. Blend back
  // toward the reachable motor target, but only if the entire new leg is clear.
  private correctRaisedMantleLeg(
    hip: THREE.Vector3, anchors: RigAnchors, knee: PhysicsNode, foot: PhysicsNode,
    goal: THREE.Vector3, side: -1 | 1, world: CollisionWorld,
  ): void {
    const p = this.anthropometry;
    const scale = p.footSoleOffset / 0.08;
    if (foot.pos.y <= hip.y + 0.05 * scale) return;
    this.traversalPole.copy(anchors.fwd).addScaledVector(anchors.right, side * 0.42).normalize();
    solveTwoBoneIK(hip, goal, this.traversalPole, p.thighLen, p.shinLen, this.traversalElbow, this.traversalPalm,
      0.997, KNEE_LIMITS, knee.pos);
    this.traversalElbow.lerp(knee.pos,0.35);
    this.traversalPalm.lerp(foot.pos,0.35);
    const ground = this.mantleFloor;
    if (world.capsuleBlocked(this.traversalElbow, this.traversalPalm, 0.045 * scale, ground) ||
        world.capsuleBlocked(hip, this.traversalElbow, 0.035 * scale, ground)) return;
    knee.pos.copy(this.traversalElbow);
    foot.pos.copy(this.traversalPalm);
    if (foot.vel.y > 0) foot.vel.y *= 0.2;
    if (knee.vel.y > 0) knee.vel.y *= 0.5;
  }

  /** A lip can cut an end of the shin while its middle and joints are clear. */
  private resolveMantleShin(knee: PhysicsNode, foot: PhysicsNode, world: CollisionWorld): void {
    const radius = 0.048 * this.anthropometry.footSoleOffset / 0.08;
    for (let i = 1; i <= 3; i++) {
      const t = i * 0.25, k = 1 - t;
      _midA.copy(knee.pos).lerp(foot.pos, t);
      _midB.copy(_midA);
      if (!world.resolveSphere(_midA, null, radius, 0, 0)) continue;
      _diff.subVectors(_midA, _midB).clampLength(0, radius);
      const w = k * k * knee.invMass + t * t * foot.invMass;
      knee.pos.addScaledVector(_diff, k * knee.invMass / w);
      foot.pos.addScaledVector(_diff, t * foot.invMass / w);
    }
  }

  private resolveMidSegmentWorld(a: PhysicsNode, b: PhysicsNode, radius: number, world: CollisionWorld): void {
    _midA.copy(a.pos).add(b.pos).multiplyScalar(0.5);
    _midB.copy(_midA);
    if (world.resolveSphere(_midA, null, radius, 0.05, 0.9)) {
      _diff.copy(_midA).sub(_midB);
      a.pos.addScaledVector(_diff, 0.5);
      b.pos.addScaledVector(_diff, 0.5);
    }
  }

  private keepSide(node: PhysicsNode, root: PhysicsNode, right: THREE.Vector3, side: number, margin: number): void {
    const deficit = margin - side * (node.pos.dot(right) - root.pos.dot(right));
    if (deficit > 0) node.pos.addScaledVector(right, side * Math.min(0.025, deficit * 0.65));
  }

  private constrainKneeHinge(
    hipPos: THREE.Vector3,
    knee: PhysicsNode,
    foot: PhysicsNode,
    bodyFwd: THREE.Vector3
  ): void {
    _legAxis.copy(foot.pos).sub(hipPos);
    const lenSq = _legAxis.lengthSq();
    if (lenSq < 1e-5) return;
    _legAxis.divideScalar(Math.sqrt(lenSq));

    _v1.copy(knee.pos).sub(hipPos);
    const projLen = _v1.dot(_legAxis);
    _proj.copy(hipPos).addScaledVector(_legAxis, projLen);
    _bend.copy(knee.pos).sub(_proj);

    // Project the bend into the sagittal plane perpendicular to the leg.
    // Preserve bend magnitude instead of introducing arbitrary sideways motion.
    _v2.copy(bodyFwd).addScaledVector(_legAxis, -bodyFwd.dot(_legAxis));
    if (_v2.lengthSq() < 1e-6) return;
    _v2.normalize();
    const bendLength = _bend.length();
    if (bendLength < 1e-5) return;
    const alignment = _bend.dot(_v2) / bendLength;
    if (this.ragdollMode && this.recoveryPhase === 0 && alignment > -0.20) return;
    _v2.multiplyScalar(bendLength).add(_proj);
    knee.pos.lerp(_v2, this.recoveryPhase > 0 ? 0.65 : this.ragdollMode ? 0.32 : 0.30);
  }

  private constrainElbowHinge(
    shoulderPos: THREE.Vector3,
    elbow: PhysicsNode,
    hand: PhysicsNode,
    bodyFwd: THREE.Vector3
  ): void {
    _armAxis.copy(hand.pos).sub(shoulderPos);
    const lenSq = _armAxis.lengthSq();
    if (lenSq < 1e-5) return;
    _armAxis.divideScalar(Math.sqrt(lenSq));

    _v1.copy(elbow.pos).sub(shoulderPos);
    const projLen = _v1.dot(_armAxis);
    _proj.copy(shoulderPos).addScaledVector(_armAxis, projLen);
    _bend.copy(elbow.pos).sub(_proj);

    // Elbows bend backward (negative dot with bodyFwd)
    const fwdDot = _bend.dot(bodyFwd);
    if (fwdDot > 0.03) {
      elbow.pos.addScaledVector(bodyFwd, (0.03 - fwdDot) * 0.55);
    }
  }

  private constrainFlexion(root: THREE.Vector3, mid: PhysicsNode, end: PhysicsNode, maxFlexion: number): void {
    _v1.subVectors(mid.pos, root);
    _v2.subVectors(end.pos, mid.pos);
    const a = _v1.length(), b = _v2.length();
    if (a < 1e-6 || b < 1e-6) return;
    _v1.divideScalar(a);
    _v2.divideScalar(b);
    const minDot = Math.cos(maxFlexion);
    const dot = THREE.MathUtils.clamp(_v1.dot(_v2), -1, 1);
    if (dot >= minDot) return;
    _v2.addScaledVector(_v1, -dot);
    if (_v2.lengthSq() < 1e-8) {
      _v2.set(Math.abs(_v1.x) < 0.9 ? 1 : 0, Math.abs(_v1.x) < 0.9 ? 0 : 1, 0);
      _v2.addScaledVector(_v1, -_v2.dot(_v1));
    }
    _v2.normalize().multiplyScalar(b * Math.sin(maxFlexion)).addScaledVector(_v1, b * minDot).add(mid.pos);
    end.pos.lerp(_v2, 0.45);
  }

  private constrainShoulder(root: THREE.Vector3, elbow: PhysicsNode, forward: THREE.Vector3, blend = 0.35): void {
    _v1.subVectors(elbow.pos, root);
    const length = _v1.length();
    if (length < 1e-6) return;
    _v1.divideScalar(length);
    const back = _v1.dot(forward);
    // Limit posterior swing to approximately 65 degrees from the frontal plane.
    const min = -0.9063;
    if (back >= min) return;
    _v1.addScaledVector(forward, -back);
    if (_v1.lengthSq() < 1e-8) _v1.set(0, -1, 0);
    _v1.normalize().multiplyScalar(Math.sqrt(1 - min * min)).addScaledVector(forward, min);
    _v1.multiplyScalar(length).add(root);
    elbow.pos.lerp(_v1, blend);
  }

  private dampJointVelocity(a: PhysicsNode, b: PhysicsNode, factor: number): void {
    _v1.copy(b.vel).sub(a.vel);
    const wSum = a.invMass + b.invMass;
    if (wSum < 1e-6) return;
    a.vel.addScaledVector(_v1, factor * (a.invMass / wSum));
    b.vel.addScaledVector(_v1, -factor * (b.invMass / wSum));
  }

  private constrainSpineCone(pelvis: PhysicsNode, chest: PhysicsNode, head: PhysicsNode, project = false): void {
    // Keep neck from folding completely backward into spine
    _v1.copy(chest.pos).sub(pelvis.pos);
    _v2.copy(head.pos).sub(chest.pos);
    const l1 = _v1.length();
    const l2 = _v2.length();
    if (l1 > 1e-4 && l2 > 1e-4) {
      _v1.divideScalar(l1);
      _v2.divideScalar(l2);
      const dot = _v1.dot(_v2);
      if (dot < 0.35) {
        if (project) {
          // Keep neck length when projecting the final active pose onto the cone.
          _v2.addScaledVector(_v1, -dot);
          if (_v2.lengthSq() < 1e-8) {
            _v2.copy(this.anchors.fwd).addScaledVector(_v1, -this.anchors.fwd.dot(_v1));
            if (_v2.lengthSq() < 1e-8) _v2.crossVectors(_v1, this.anchors.right);
          }
          head.pos.copy(chest.pos).addScaledVector(_v1, 0.35 * l2)
            .addScaledVector(_v2.normalize(), Math.sqrt(1 - 0.35 ** 2) * l2);
          return;
        }
        // Nudge head softly toward spine continuation cone
        head.pos.addScaledVector(_v1, (0.35 - dot) * l2 * 0.45);
      }
    }
  }

  private solveDistance(a: PhysicsNode, b: PhysicsNode, restLen: number, stiffness: number): void {
    _diff.copy(b.pos).sub(a.pos);
    const len = _diff.length();
    if (len < 1e-6) return;
    const wSum = a.invMass + b.invMass;
    if (wSum < 1e-6) return;
    const corr = ((len - restLen) / len) * stiffness;
    a.pos.addScaledVector(_diff, corr * (a.invMass / wSum));
    b.pos.addScaledVector(_diff, -corr * (b.invMass / wSum));
  }

  private solveAnchorDistance(anchorPos: THREE.Vector3, node: PhysicsNode, restLen: number, stiffness: number, parent?: PhysicsNode): void {
    _diff.copy(node.pos).sub(anchorPos);
    const len = _diff.length();
    if (len < 1e-6) return;
    const corr = ((len - restLen) / len) * stiffness;
    if (this.ragdollMode && parent) {
      const sum = parent.invMass + node.invMass;
      const parentWeight = parent.invMass / sum;
      parent.pos.addScaledVector(_diff, corr * parentWeight);
      node.pos.addScaledVector(_diff, -corr * (1 - parentWeight));
    } else {
      node.pos.addScaledVector(_diff, -corr);
    }
  }

  private pushOutOfSegment(node: PhysicsNode, segA: THREE.Vector3, segB: THREE.Vector3, segRadius: number): void {
    _v1.copy(segB).sub(segA);
    const lenSq = _v1.lengthSq();
    if (lenSq < 1e-6) return;
    const t = Math.max(0, Math.min(1, _v2.copy(node.pos).sub(segA).dot(_v1) / lenSq));
    _closest.copy(segA).addScaledVector(_v1, t);
    _diff.copy(node.pos).sub(_closest);
    const dist = _diff.length();
    const minD = node.r + segRadius;
    if (dist < minD) {
      if (dist > 1e-5) {
        node.pos.addScaledVector(_diff, (minD - dist) / dist);
      } else {
        // Resolve a centered node toward its anatomical side, not world +X.
        const left = node === this.lKnee || node === this.lFoot || node === this.lElbow || node === this.lHand;
        _diff.copy(this.anchors.right).addScaledVector(_v1, -this.anchors.right.dot(_v1) / lenSq);
        if (_diff.lengthSq() <= 1e-9) _diff.copy(this.anchors.fwd).addScaledVector(_v1, -this.anchors.fwd.dot(_v1) / lenSq);
        if (_diff.lengthSq() > 1e-9) node.pos.addScaledVector(_diff.normalize(), left ? -minD : minD);
      }
    }
  }

  private separateNodes(a: PhysicsNode, b: PhysicsNode, minDist: number): void {
    _diff.copy(b.pos).sub(a.pos);
    const dist = _diff.length();
    if (dist < minDist && dist > 1e-5) {
      const push = (minDist - dist) / dist;
      const wSum = a.invMass + b.invMass;
      a.pos.addScaledVector(_diff, -push * (a.invMass / wSum));
      b.pos.addScaledVector(_diff, push * (b.invMass / wSum));
    }
  }

  private separateSegmentMid(
    a1: THREE.Vector3,
    a2Node: PhysicsNode,
    b1: THREE.Vector3,
    b2Node: PhysicsNode,
    minDist: number
  ): void {
    _midA.copy(a1).add(a2Node.pos).multiplyScalar(0.5);
    _midB.copy(b1).add(b2Node.pos).multiplyScalar(0.5);
    _diff.copy(_midB).sub(_midA);
    const dist = _diff.length();
    if (dist < minDist && dist > 1e-5) {
      const push = ((minDist - dist) / dist) * 0.6;
      a2Node.pos.addScaledVector(_diff, -push);
      b2Node.pos.addScaledVector(_diff, push);
    }
  }
}
