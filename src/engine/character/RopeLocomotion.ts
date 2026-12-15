import * as THREE from 'three';
import { ELBOW_LIMITS, KNEE_LIMITS, solveTwoBoneIK } from '../math/ikSolver';
import { dampAngle, dampValue } from '../math/spring';
import type { CollisionWorld } from '../world/CollisionWorld';
import type { RopeClosestHit, VerletRope } from '../world/VerletRope';
import type { AnthropometryConfig } from './BiomechanicsConfig';

export interface RopeFramePose {
  active: boolean;
  isClimbing: boolean;
  isDescending: boolean;
  targetYaw: number;
  targetPelvisPos: THREE.Vector3;
  targetPelvisVel: THREE.Vector3;
  chestOffset: THREE.Vector3;
  headOffset: THREE.Vector3;
  pelvisTwist: number;
  shoulderTwist: number;
  pelvicList: number;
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
}

const _hit: RopeClosestHit = { s: 0, dist: 0, point: new THREE.Vector3() };
const _handHit: RopeClosestHit = { s: 0, dist: 0, point: new THREE.Vector3() };
const _ropeTan = new THREE.Vector3();
const _ropeUp = new THREE.Vector3();
const _bodyFwd = new THREE.Vector3();
const _bodyRight = new THREE.Vector3();
const _pumpPerp = new THREE.Vector3();
const _up = new THREE.Vector3(0, 1, 0);
const _down = new THREE.Vector3(0, -1, 0);
const _rayOrigin = new THREE.Vector3();
const _rayHit = { dist: 0, point: new THREE.Vector3(), normal: new THREE.Vector3(), collider: null as never };
const _handGoal = new THREE.Vector3();
const _armPole = new THREE.Vector3();
const _footGoal = new THREE.Vector3();
const _kneePole = new THREE.Vector3();
const _shoulderEst = new THREE.Vector3();
const _hipEst = new THREE.Vector3();
const _footGripTarget = new THREE.Vector3();
const _recoil = new THREE.Vector3();
const _diff = new THREE.Vector3();

export class RopeLocomotion {
  public active = false;
  public cooldown = 0;
  public climbPhase = 0;
  public currentYaw = 0;
  public swingBlend = 0;
  public lastHandStepSign = 1;
  private pumpHoldTime = 0;
  private readonly lastPumpDir = new THREE.Vector3();
  private readonly smoothedRopeUp = new THREE.Vector3(0, 1, 0);

  public readonly pose: RopeFramePose = {
    active: false,
    isClimbing: false,
    isDescending: false,
    targetYaw: 0,
    targetPelvisPos: new THREE.Vector3(),
    targetPelvisVel: new THREE.Vector3(),
    chestOffset: new THREE.Vector3(0, 0.4, 0),
    headOffset: new THREE.Vector3(0, 0.3, 0),
    pelvisTwist: 0,
    shoulderTwist: 0,
    pelvicList: 0,
    lElbowTarget: new THREE.Vector3(),
    lHandTarget: new THREE.Vector3(),
    rElbowTarget: new THREE.Vector3(),
    rHandTarget: new THREE.Vector3(),
    lHandPalmNormal: new THREE.Vector3(1, 0, 0),
    rHandPalmNormal: new THREE.Vector3(-1, 0, 0),
    lHandContactActive: false,
    rHandContactActive: false,
    lFootTarget: new THREE.Vector3(),
    lKneeTarget: new THREE.Vector3(),
    rFootTarget: new THREE.Vector3(),
    rKneeTarget: new THREE.Vector3(),
    footPitch: -0.25,
  };

  public reset(): void {
    this.active = false;
    this.cooldown = 0;
    this.climbPhase = 0;
    this.swingBlend = 0;
    this.pumpHoldTime = 0;
    this.lastPumpDir.set(0, 0, 0);
    this.smoothedRopeUp.set(0, 1, 0);
    this.pose.active = false;
    this.pose.isClimbing = false;
    this.pose.isDescending = false;
    this.pose.lHandContactActive = false;
    this.pose.rHandContactActive = false;
  }

  public tryEngage(
    rope: VerletRope,
    pelvisPos: THREE.Vector3,
    pelvisVel: THREE.Vector3,
    chestPos: THREE.Vector3,
    lHandPos: THREE.Vector3,
    rHandPos: THREE.Vector3,
    grounded: boolean,
    ragdollMode: boolean,
    getUpBlend: number,
    moveDir: THREE.Vector3,
    moveMag: number,
    currentFacingYaw: number
  ): boolean {
    if (this.active || this.cooldown > 0 || ragdollMode || getUpBlend < 0.9) {
      return false;
    }

    rope.closestPoint(chestPos, _hit);
    let bestDist = _hit.dist;
    let bestS = _hit.s;
    const grabPoint = _hit.point;

    if (!grounded) {
      rope.closestPoint(lHandPos, _handHit);
      if (_handHit.dist < bestDist) {
        bestDist = _handHit.dist;
        bestS = _handHit.s;
        grabPoint.copy(_handHit.point);
      }
      rope.closestPoint(rHandPos, _handHit);
      if (_handHit.dist < bestDist) {
        bestDist = _handHit.dist;
        bestS = _handHit.s;
        grabPoint.copy(_handHit.point);
      }
    }

    const maxGrabDist = grounded ? 0.56 : 0.78;
    if (bestDist > maxGrabDist) return false;

    // Require intentional approach when grounded so standing near rope doesn't magnet-snap unexpectedly
    if (grounded) {
      _diff.set(grabPoint.x - pelvisPos.x, 0, grabPoint.z - pelvisPos.z);
      const horizDist = _diff.length();
      if (horizDist > 0.36 && moveMag < 0.12) return false;
      if (horizDist > 0.08 && moveMag > 0.12) {
        const approach = (_diff.x * moveDir.x + _diff.z * moveDir.z) / horizDist;
        if (approach < 0.15) return false;
      }
    }

    // Grab slightly above chest (around reach height) if jumping or walking up
    const initialS = THREE.MathUtils.clamp(bestS - 0.24, 0.85, rope.totalLength - 0.52);
    rope.samplePoint(initialS, grabPoint);

    this.active = true;
    this.climbPhase = 0;
    this.swingBlend = 0;
    this.pumpHoldTime = 0;
    this.lastPumpDir.set(0, 0, 0);

    const dx = grabPoint.x - pelvisPos.x;
    const dz = grabPoint.z - pelvisPos.z;
    if (dx * dx + dz * dz > 0.02) {
      this.currentYaw = Math.atan2(dx, dz);
    } else {
      this.currentYaw = currentFacingYaw;
    }

    rope.attachRider(initialS, grabPoint, pelvisVel);
    this.smoothedRopeUp.subVectors(rope.anchor, rope.attachPos);
    if (this.smoothedRopeUp.lengthSq() > 1e-5) this.smoothedRopeUp.normalize();
    else this.smoothedRopeUp.set(0, 1, 0);
    this.pose.active = true;
    this.pose.targetYaw = this.currentYaw;
    this.pose.targetPelvisPos.copy(pelvisPos);
    this.pose.targetPelvisVel.copy(rope.attachVel);
    return true;
  }

  public update(
    dt: number,
    rope: VerletRope,
    world: CollisionWorld,
    p: AnthropometryConfig,
    pelvisVel: THREE.Vector3,
    vertClimbInput: number,
    swingDirWorld: THREE.Vector3,
    swingMag: number,
    gravity: number,
    timeSec: number
  ): { dismounted: boolean; climbStrokeSound: boolean; slideBrakeSound: boolean } {
    const h = p.footSoleOffset / 0.08;
    let climbStrokeSound = false;
    let slideBrakeSound = false;

    // 1. Climb up (athletic hand-over-hand) vs Descend (faster controlled friction slide + leg brake)
    const climbCmd = Math.abs(vertClimbInput) > 0.08 ? vertClimbInput : 0;
    const climbSpeed = climbCmd > 0 ? climbCmd * 1.18 * h : climbCmd < 0 ? climbCmd * 2.05 * h : 0;

    if (climbCmd < -0.15 && rope.attachS >= rope.totalLength - 0.72) {
      _rayOrigin.set(rope.attachPos.x, rope.attachPos.y + 0.15, rope.attachPos.z);
      const groundHit = world.raycast(_rayOrigin, _down, 2.2, _rayHit);
      if (groundHit && rope.attachPos.y - groundHit.point.y <= p.standingPelvisHeight + 0.58 * h) {
        this.dismountToGround(rope);
        return { dismounted: true, climbStrokeSound: false, slideBrakeSound: false };
      }
    }

    // Compute smooth pendulum chord direction before climb impulses so recoil uses current orientation
    _ropeUp.subVectors(rope.anchor, rope.attachPos);
    const upLen = _ropeUp.length();
    if (upLen > 1e-4) _ropeUp.divideScalar(upLen);
    else _ropeUp.set(0, 1, 0);

    _bodyFwd.set(Math.sin(this.currentYaw), 0, Math.cos(this.currentYaw));
    _bodyFwd.addScaledVector(_ropeUp, -_bodyFwd.dot(_ropeUp));
    if (_bodyFwd.lengthSq() < 1e-6) _bodyFwd.set(0, 0, 1);
    else _bodyFwd.normalize();
    _bodyRight.crossVectors(_ropeUp, _bodyFwd).normalize();

    const prevS = rope.attachS;
    rope.attachS = THREE.MathUtils.clamp(rope.attachS - climbSpeed * dt, 0.78, rope.totalLength - 0.42);
    const actualClimbRate = (prevS - rope.attachS) / Math.max(1e-4, dt);
    const isClimbingUp = actualClimbRate > 0.08;
    const isDescending = actualClimbRate < -0.08;
    const isMovingOnRope = isClimbingUp || isDescending;

    if (isMovingOnRope) {
      const cycleDiv = isClimbingUp ? 0.68 * h : 0.92 * h;
      const prevCycle = Math.floor(this.climbPhase * 2);
      this.climbPhase = (this.climbPhase + (Math.abs(actualClimbRate) / cycleDiv) * dt) % 1.0;
      const nextCycle = Math.floor(this.climbPhase * 2);
      if (nextCycle !== prevCycle) {
        this.lastHandStepSign = nextCycle % 2 === 0 ? 1 : -1;
        if (isClimbingUp) {
          climbStrokeSound = true;
          _recoil.copy(_bodyRight).multiplyScalar(this.lastHandStepSign * 0.14).addScaledVector(_bodyFwd, -0.10);
          rope.applyImpulseAt(rope.attachS, _recoil);
        } else {
          slideBrakeSound = true;
          _recoil.copy(_bodyRight).multiplyScalar(this.lastHandStepSign * 0.06).addScaledVector(_bodyFwd, 0.06);
          rope.applyImpulseAt(rope.attachS, _recoil);
        }
      }
    }

    // 2. Realistic pendulum swing pumping: modest body-kick initiation + strong phase-resonant boost

    const swingAngle = rope.getSwingAngleRad();
    const angleLimitFactor = 1 - THREE.MathUtils.smoothstep(swingAngle, 0.58, 1.08);

    if (swingMag > 0.08) {
      _pumpPerp.copy(swingDirWorld).addScaledVector(_ropeUp, -swingDirWorld.dot(_ropeUp));
      const pLen = _pumpPerp.length();
      if (pLen > 1e-4) _pumpPerp.divideScalar(pLen);

      // Recharging rhythmic stroke: switching pump direction (or starting after release) resets stroke energy;
      // holding a single direction statically tapers off so you must rock in rhythm with the pendulum.
      if (this.lastPumpDir.lengthSq() < 0.25 || this.lastPumpDir.dot(_pumpPerp) < 0.45) {
        this.pumpHoldTime = 0;
      } else {
        this.pumpHoldTime += dt;
      }
      this.lastPumpDir.copy(_pumpPerp);

      const strokeEnvelope = Math.exp(-this.pumpHoldTime * 2.1);
      const gravScale = Math.max(0.65, gravity / 18);
      const vAlongPump = rope.attachVel.dot(_pumpPerp);
      const baseKick = 2.15 * (0.28 + 0.72 * strokeEnvelope);
      const inPhaseBoost = vAlongPump > 0.12
        ? 4.65 * strokeEnvelope * THREE.MathUtils.smoothstep(vAlongPump, 0.12, 2.2) * Math.max(0.2, Math.cos(swingAngle))
        : 0;
      const pumpStrength = (baseKick + inPhaseBoost) * Math.min(1, swingMag) * angleLimitFactor * gravScale;
      rope.pumpAccel.copy(_pumpPerp).multiplyScalar(pumpStrength);
    } else {
      this.pumpHoldTime = Math.max(0, this.pumpHoldTime - dt * 2.5);
      if (this.pumpHoldTime <= 0.05) this.lastPumpDir.set(0, 0, 0);
      rope.pumpAccel.set(0, 0, 0);
    }

    // 3. Couple lower-leg rope grip so legs straighten & hold the lower rope during climb, descent & swing
    const legLen = p.thighLen + p.shinLen;
    const armReachEst = p.upperArmLen + p.forearmLen;
    const estHangDrop = isClimbingUp ? armReachEst * 0.58 : isDescending ? armReachEst * 0.65 : armReachEst * 0.68;
    const estLegSpan = estHangDrop + p.spineLen + legLen * 0.72; // ~1.38m * h below hands
    const desiredFootS = rope.attachS + estLegSpan;
    const footGripS = Math.min(desiredFootS, rope.totalLength - 0.05);
    if (footGripS > rope.attachS + 0.45 * h) {
      _footGripTarget
        .copy(rope.attachPos)
        .addScaledVector(_ropeUp, -(footGripS - rope.attachS));
      if (swingMag > 0.08 && !isClimbingUp && !isDescending) {
        // Subtle leg-throw kick in the pump direction so pumping visually drives hips & legs
        _footGripTarget.addScaledVector(_pumpPerp, 0.14 * Math.min(1, swingMag) * h);
      }
      rope.setFootGrip(footGripS, _footGripTarget);
    } else {
      rope.clearFootGrip();
    }

    // 4. Step Verlet rope + coupled rider particle
    rope.step(dt, gravity, world);

    // 4. Construct stable anatomical body frame around the global upper pendulum chord
    // (avoiding single-segment kinks that would whip the pelvis and feet in a feedback loop)
    _ropeUp.subVectors(rope.anchor, rope.attachPos);
    const postUpLen = _ropeUp.length();
    if (postUpLen > 1e-4) _ropeUp.divideScalar(postUpLen);
    else _ropeUp.set(0, 1, 0);

    rope.sampleTangent(Math.max(0.2, rope.attachS - 0.15), _ropeTan);
    _ropeUp.multiplyScalar(0.88).addScaledVector(_ropeTan, -0.12).normalize();
    const smoothLerp = 1 - Math.exp(-18 * dt);
    this.smoothedRopeUp.lerp(_ropeUp, smoothLerp).normalize();
    _ropeUp.copy(this.smoothedRopeUp);
    _ropeTan.copy(_ropeUp).negate();

    // Orient facing yaw smoothly toward active swing motion when swinging strongly, else keep facing rope
    const horizVelSq = rope.attachVel.x * rope.attachVel.x + rope.attachVel.z * rope.attachVel.z;
    if (swingMag > 0.15) {
      const targetSwingYaw = Math.atan2(swingDirWorld.x, swingDirWorld.z);
      this.currentYaw = dampAngle(this.currentYaw, targetSwingYaw, 2.0, dt);
    } else if (horizVelSq > 1.8 && !isMovingOnRope) {
      const velYaw = Math.atan2(rope.attachVel.x, rope.attachVel.z);
      this.currentYaw = dampAngle(this.currentYaw, velYaw, 1.8, dt);
    }

    _bodyFwd.set(Math.sin(this.currentYaw), 0, Math.cos(this.currentYaw));
    _bodyFwd.addScaledVector(_ropeUp, -_bodyFwd.dot(_ropeUp));
    if (_bodyFwd.lengthSq() < 1e-6) _bodyFwd.set(0, 0, 1);
    else _bodyFwd.normalize();
    _bodyRight.crossVectors(_bodyFwd, _ropeTan).normalize();

    const vFwd = rope.attachVel.dot(_bodyFwd);
    const vLat = rope.attachVel.dot(_bodyRight);
    const swingSpeed = Math.hypot(vFwd, vLat);
    this.swingBlend = dampValue(this.swingBlend, THREE.MathUtils.clamp(swingSpeed / 2.6, 0, 1), 6, dt);

    // Biomechanical torso lean & shoulder/pelvis twist
    const climbStrokeWave = isClimbingUp ? Math.sin(this.climbPhase * Math.PI * 2) : 0;
    const climbLiftWave = isClimbingUp ? Math.abs(Math.sin(this.climbPhase * Math.PI * 2)) : 0;
    const descMicroWave = isDescending ? Math.sin(this.climbPhase * Math.PI * 2) : 0;

    const targetShoulderTwist = isClimbingUp
      ? climbStrokeWave * 0.24
      : isDescending
        ? descMicroWave * 0.06
        : THREE.MathUtils.clamp(vLat * 0.04, -0.14, 0.14);
    const targetPelvisTwist = isClimbingUp
      ? -climbStrokeWave * 0.12
      : isDescending
        ? 0
        : THREE.MathUtils.clamp(-vLat * 0.03, -0.10, 0.10);
    const targetPelvicList = isClimbingUp
      ? climbStrokeWave * 0.035
      : isDescending
        ? 0
        : THREE.MathUtils.clamp(vLat * 0.012, -0.04, 0.04);

    this.pose.shoulderTwist = dampValue(this.pose.shoulderTwist, targetShoulderTwist, 12, dt);
    this.pose.pelvisTwist = dampValue(this.pose.pelvisTwist, targetPelvisTwist, 12, dt);
    this.pose.pelvicList = dampValue(this.pose.pelvicList, targetPelvicList, 12, dt);

    // Chest hangs comfortably below overhead hands; descending leans slightly back into braking friction
    const armReach = p.upperArmLen + p.forearmLen;
    const hangDrop = isClimbingUp
      ? armReach * 0.58 - climbLiftWave * 0.04 * h
      : isDescending
        ? armReach * 0.65
        : armReach * 0.70;
    const chestBackStandOff = (isDescending ? 0.29 : 0.25) * h;
    const descentLeanOffset = isDescending ? -0.13 : 0;
    const pumpFwdLean = !isClimbingUp && !isDescending && swingMag > 0.08
      ? swingDirWorld.dot(_bodyFwd) * 0.14 * Math.min(1, swingMag)
      : 0;
    const pumpLatLean = !isClimbingUp && !isDescending && swingMag > 0.08
      ? swingDirWorld.dot(_bodyRight) * 0.10 * Math.min(1, swingMag)
      : 0;
    const swingLeanBack = THREE.MathUtils.clamp(vFwd * 0.065 + descentLeanOffset + pumpFwdLean, -0.28, 0.28);

    _shoulderEst
      .copy(rope.attachPos)
      .addScaledVector(_ropeUp, -hangDrop)
      .addScaledVector(_bodyFwd, -chestBackStandOff);

    // Pelvis sits spineLen below shoulders along rope-down + swing/pump lean
    this.pose.targetPelvisPos
      .copy(_shoulderEst)
      .addScaledVector(_ropeUp, -p.spineLen * Math.cos(swingLeanBack))
      .addScaledVector(_bodyFwd, -p.spineLen * Math.sin(swingLeanBack) * 0.55)
      .addScaledVector(_bodyRight, p.spineLen * pumpLatLean * 0.65);

    this.pose.targetPelvisVel.copy(rope.attachVel);
    this.pose.targetYaw = this.currentYaw;

    this.pose.chestOffset
      .copy(_shoulderEst)
      .sub(this.pose.targetPelvisPos);

    // Head looks slightly up when climbing up, down at rope/floor when descending, or forward into swing
    const headPitchFwd = isClimbingUp ? 0.02 : isDescending ? 0.15 : 0.07;
    const headHeightScale = isClimbingUp ? 1.02 : isDescending ? 0.92 : 0.96;
    this.pose.headOffset
      .copy(_ropeUp).multiplyScalar(p.neckLen * headHeightScale)
      .addScaledVector(_bodyFwd, headPitchFwd * h);

    // 5. Hand-over-hand Arms IK
    const lShoulderEst = _shoulderEst.clone().addScaledVector(_bodyRight, -p.shoulderHalfWidth);
    const rShoulderEst = _shoulderEst.clone().addScaledVector(_bodyRight, p.shoulderHalfWidth);

    const solveRopeHand = (
      side: -1 | 1,
      shoulder: THREE.Vector3,
      outElbow: THREE.Vector3,
      outHand: THREE.Vector3,
      outNormal: THREE.Vector3
    ): boolean => {
      let sGrip = rope.attachS + side * 0.085 * h;
      let reachOut = 0;
      let isReaching = false;

      if (isClimbingUp) {
        // 2-beat alternating hand-over-hand upward pull
        const myPhase = side < 0 ? this.climbPhase : (this.climbPhase + 0.5) % 1.0;
        if (myPhase < 0.5) {
          // Reaching / repositioning arm overhead around the stationary hand
          const u = myPhase / 0.5;
          const su = THREE.MathUtils.smoothstep(u, 0, 1);
          sGrip = rope.attachS + THREE.MathUtils.lerp(0.06, -0.34, su) * h;
          reachOut = Math.sin(u * Math.PI) * 0.14 * h;
          isReaching = true;
        } else {
          // Locked pulling arm (moves smoothly downward relative to rising torso)
          const u = (myPhase - 0.5) / 0.5;
          sGrip = rope.attachS + THREE.MathUtils.lerp(-0.34, 0.06, u) * h;
        }
      } else if (isDescending) {
        // Real descent: BOTH hands remain overhead/face-height controlling friction slide,
        // taking light alternating upper brake holds without ever reaching down near the hips.
        const myPhase = side < 0 ? this.climbPhase : (this.climbPhase + 0.5) % 1.0;
        if (myPhase < 0.35) {
          // Brief overhead release to slide/re-grip higher while opposite hand brakes
          const u = myPhase / 0.35;
          const su = THREE.MathUtils.smoothstep(u, 0, 1);
          sGrip = rope.attachS + THREE.MathUtils.lerp(-0.04, -0.26, su) * h;
          reachOut = Math.sin(u * Math.PI) * 0.055 * h;
          isReaching = true;
        } else {
          // Gloved friction slide down from forehead to chin height
          const u = (myPhase - 0.35) / 0.65;
          sGrip = rope.attachS + THREE.MathUtils.lerp(-0.26, -0.04, u) * h;
        }
      }

      sGrip = THREE.MathUtils.clamp(sGrip, 0.25, rope.totalLength - 0.12);
      rope.samplePoint(sGrip, _handGoal);
      _handGoal
        .addScaledVector(_bodyRight, side * (0.028 * h + reachOut * 0.75))
        .addScaledVector(_bodyFwd, -(0.025 * h + reachOut));

      _armPole
        .copy(_bodyFwd).multiplyScalar(isDescending ? 0.36 : 0.32)
        .addScaledVector(_bodyRight, side * (isDescending ? 0.62 : 0.76))
        .addScaledVector(_ropeUp, isDescending ? -0.68 : -0.56)
        .normalize();

      solveTwoBoneIK(
        shoulder,
        _handGoal,
        _armPole,
        p.upperArmLen,
        p.forearmLen,
        outElbow,
        outHand,
        0.992,
        ELBOW_LIMITS
      );

      // Palm faces inward toward the rope centerline
      outNormal
        .copy(_bodyRight).multiplyScalar(-side * 0.85)
        .addScaledVector(_bodyFwd, 0.52)
        .normalize();

      return !isReaching;
    };

    this.pose.lHandContactActive = solveRopeHand(-1, lShoulderEst, this.pose.lElbowTarget, this.pose.lHandTarget, this.pose.lHandPalmNormal);
    this.pose.rHandContactActive = solveRopeHand(1, rShoulderEst, this.pose.rElbowTarget, this.pose.rHandTarget, this.pose.rHandPalmNormal);

    // 6. Biomechanical Legs: hold & align the rope across climbing, descending, AND swinging
    const kickFwd = THREE.MathUtils.clamp(vFwd * 0.13 + (swingMag > 0.1 ? swingDirWorld.dot(_bodyFwd) * 0.22 : 0), -0.42, 0.52);
    const kickLat = THREE.MathUtils.clamp(vLat * 0.10, -0.26, 0.26);
    const availableTail = rope.totalLength - rope.attachS;

    const solveRopeLeg = (
      side: -1 | 1,
      outFoot: THREE.Vector3,
      outKnee: THREE.Vector3
    ) => {
      _hipEst.copy(this.pose.targetPelvisPos).addScaledVector(_bodyRight, side * p.hipHalfWidth);

      if (availableTail >= 0.85 * h) {
        if (isClimbingUp) {
          // Contralateral leg drive & clamp along the straightened rope
          const legPhase = side < 0 ? (this.climbPhase + 0.5) % 1.0 : this.climbPhase;
          const drive = Math.sin(legPhase * Math.PI * 2); // +1 = tuck/drive knee up, -1 = push down
          const ropeFootS = THREE.MathUtils.clamp(
            rope.attachS + (1.24 - drive * 0.18) * h,
            rope.attachS + 0.78 * h,
            rope.totalLength - 0.05
          );
          rope.samplePoint(ropeFootS, _footGoal);
          _footGoal
            .addScaledVector(_bodyRight, side * (0.062 * h + Math.max(0, drive) * 0.03 * h))
            .addScaledVector(_bodyFwd, -0.025 * h + Math.max(0, drive) * 0.045 * h);
        } else {
          // Both descending AND swinging: legs clamp & hold the lower rope straight!
          const swingPulse = !isDescending ? THREE.MathUtils.clamp(vFwd * 0.025, -0.06, 0.06) : 0;
          const ropeFootS = THREE.MathUtils.clamp(
            rope.attachS + (1.38 + side * 0.03 - swingPulse) * h,
            rope.attachS + 0.78 * h,
            rope.totalLength - 0.05
          );
          rope.samplePoint(ropeFootS, _footGoal);
          _footGoal
            .addScaledVector(_bodyRight, side * 0.052 * h)
            .addScaledVector(_bodyFwd, -0.025 * h);
        }
      } else {
        // Near bottom tip of rope where rope ends above ankles
        const dropDist = legLen * 0.86;
        _footGoal
          .copy(_hipEst)
          .addScaledVector(_ropeUp, -dropDist)
          .addScaledVector(_bodyFwd, kickFwd * 0.45 * h)
          .addScaledVector(_bodyRight, side * 0.045 * h + kickLat * 0.45 * h);
      }

      _kneePole
        .copy(_bodyFwd).multiplyScalar(0.84)
        .addScaledVector(_bodyRight, side * (isClimbingUp ? 0.36 : 0.26))
        .addScaledVector(_ropeUp, isDescending ? 0.34 : 0.28)
        .normalize();

      solveTwoBoneIK(
        _hipEst,
        _footGoal,
        _kneePole,
        p.thighLen,
        p.shinLen,
        outKnee,
        outFoot,
        0.988,
        KNEE_LIMITS
      );
    };

    solveRopeLeg(-1, this.pose.lFootTarget, this.pose.lKneeTarget);
    solveRopeLeg(1, this.pose.rFootTarget, this.pose.rKneeTarget);

    this.pose.footPitch = isClimbingUp ? 0.22 : isDescending ? -0.18 : -0.12;
    this.pose.active = true;
    this.pose.isClimbing = isClimbingUp;
    this.pose.isDescending = isDescending;

    return { dismounted: false, climbStrokeSound, slideBrakeSound };
  }

  public dismountToGround(rope: VerletRope): void {
    rope.detachRider();
    this.active = false;
    this.cooldown = 0.58;
    this.pose.active = false;
    this.pose.isClimbing = false;
    this.pose.isDescending = false;
  }

  public jumpOff(
    rope: VerletRope,
    moveDir: THREE.Vector3,
    moveMag: number,
    outLaunchVel: THREE.Vector3,
    dt = 1 / 120
  ): void {
    // Inherit real tangential swing velocity + athletic upward kick + optional directional steer
    outLaunchVel.copy(rope.attachVel);

    const horizSpeed = Math.hypot(outLaunchVel.x, outLaunchVel.z);
    if (horizSpeed > 0.6) {
      outLaunchVel.x *= 1.14;
      outLaunchVel.z *= 1.14;
    }

    if (moveMag > 0.12) {
      outLaunchVel.x += moveDir.x * 2.8 * moveMag;
      outLaunchVel.z += moveDir.z * 2.8 * moveMag;
    } else if (horizSpeed < 0.4) {
      // Gentle forward push off the rope if jumping straight from dead hang
      outLaunchVel.x += Math.sin(this.currentYaw) * 2.4;
      outLaunchVel.z += Math.cos(this.currentYaw) * 2.4;
    }

    outLaunchVel.y = THREE.MathUtils.clamp(outLaunchVel.y + 5.9, 4.8, 10.2);

    // Conservation of momentum: equal-and-opposite kick into the Verlet rope
    _recoil.copy(outLaunchVel).multiplyScalar(-0.34);
    rope.applyVelocityKickAt(rope.attachS, _recoil, dt);

    rope.detachRider();
    this.active = false;
    this.cooldown = 1.05;
    this.pose.active = false;
    this.pose.isClimbing = false;
    this.pose.isDescending = false;
  }
}
