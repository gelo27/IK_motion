import * as THREE from 'three';
import type { CollisionWorld } from '../world/CollisionWorld';
import type { RaycastHit } from '../types';
import { dampValue } from '../math/spring';

const _rayOrigin = new THREE.Vector3();
const _rayDown = new THREE.Vector3(0, -1, 0);
const _rayHit: RaycastHit = {
  dist: 0,
  point: new THREE.Vector3(),
  normal: new THREE.Vector3(0, 1, 0),
  collider: null as never,
};
const _stepRight = new THREE.Vector3();
const _candidate = new THREE.Vector3();

export interface StumbleFootTarget {
  pos: THREE.Vector3;
  isSwing: boolean;
  swingT: number;
  lift: number;
  pitch: number;
  roll: number;
  supported: boolean;
  groundY: number;
}

export interface StumbleRecoveryFrame {
  active: boolean;
  severity: number;
  stepIndex: number;
  pelvisDrop: number;
  chestLeanX: number;
  chestLeanZ: number;
  pelvisTwist: number;
  torsoTwist: number;
  pelvicList: number;
  headLookX: number;
  headLookZ: number;
  windmillPhase: number;
  emitStepSide: -1 | 0 | 1;
  emitStepStrength: number;
  shouldCollapse: boolean;
  left: StumbleFootTarget;
  right: StumbleFootTarget;
}

export class StumbleRecoveryController {
  public active = false;
  public elapsed = 0;
  public duration = 0;
  public cooldown = 0;
  public severity = 0;
  public stepIndex = 0;
  public stepTimer = 0;
  public stepDuration = 0.24;
  public leadSide: -1 | 1 = 1;
  public consecutiveUnsupportedSteps = 0;

  public readonly stumbleDir = new THREE.Vector3(0, 0, 1);
  private readonly lStart = new THREE.Vector3();
  private readonly rStart = new THREE.Vector3();
  private readonly lGoal = new THREE.Vector3();
  private readonly rGoal = new THREE.Vector3();
  private lSupported = true;
  private rSupported = true;
  private lGroundY = 0;
  private rGroundY = 0;
  private smoothLeanX = 0;
  private smoothLeanZ = 0;
  private smoothDrop = 0;

  public readonly frame: StumbleRecoveryFrame = {
    active: false,
    severity: 0,
    stepIndex: 0,
    pelvisDrop: 0,
    chestLeanX: 0,
    chestLeanZ: 0,
    pelvisTwist: 0,
    torsoTwist: 0,
    pelvicList: 0,
    headLookX: 0,
    headLookZ: 0,
    windmillPhase: 0,
    emitStepSide: 0,
    emitStepStrength: 0,
    shouldCollapse: false,
    left: {
      pos: new THREE.Vector3(),
      isSwing: false,
      swingT: 0,
      lift: 0,
      pitch: 0,
      roll: 0,
      supported: true,
      groundY: 0,
    },
    right: {
      pos: new THREE.Vector3(),
      isSwing: false,
      swingT: 0,
      lift: 0,
      pitch: 0,
      roll: 0,
      supported: true,
      groundY: 0,
    },
  };

  public reset(): void {
    this.active = false;
    this.elapsed = 0;
    this.duration = 0;
    this.cooldown = 0;
    this.severity = 0;
    this.stepIndex = 0;
    this.stepTimer = 0;
    this.consecutiveUnsupportedSteps = 0;
    this.smoothLeanX = 0;
    this.smoothLeanZ = 0;
    this.smoothDrop = 0;
    this.frame.active = false;
    this.frame.severity = 0;
    this.frame.emitStepSide = 0;
    this.frame.shouldCollapse = false;
  }

  /**
   * Triggers or intensifies an active GTA 4 Euphoria stumble episode from an external
   * shove, ball impact, wall bump, or loss-of-balance capture-point error.
   */
  public trigger(
    dirX: number,
    dirZ: number,
    intensity: number,
    pelvisPos: THREE.Vector3,
    lFootPos: THREE.Vector3,
    rFootPos: THREE.Vector3,
    world: CollisionWorld,
    gravity: number,
    pelvisVel: THREE.Vector3,
    pelvisRight: THREE.Vector3,
    charScale = 1.0
  ): void {
    const len = Math.hypot(dirX, dirZ);
    if (len < 1e-4 && Math.hypot(pelvisVel.x, pelvisVel.z) < 0.15) return;

    const nx = len >= 1e-4 ? dirX / len : pelvisVel.x / Math.max(0.15, Math.hypot(pelvisVel.x, pelvisVel.z));
    const nz = len >= 1e-4 ? dirZ / len : pelvisVel.z / Math.max(0.15, Math.hypot(pelvisVel.x, pelvisVel.z));
    const clampedSev = THREE.MathUtils.clamp(intensity, 0.25, 1.0);

    if (!this.active) {
      this.active = true;
      this.elapsed = 0;
      this.stepIndex = 0;
      this.stepTimer = 0;
      this.consecutiveUnsupportedSteps = 0;
      this.stumbleDir.set(nx, 0, nz);
      this.severity = clampedSev;
      this.duration = THREE.MathUtils.lerp(0.45, 0.95, clampedSev);
      this.lStart.copy(lFootPos);
      this.rStart.copy(rFootPos);
      this.lGoal.copy(lFootPos);
      this.rGoal.copy(rFootPos);

      // Pick first catch-foot based on lateral push bias & which foot lags further behind stumbleDir
      const latDot = nx * pelvisRight.x + nz * pelvisRight.z;
      const lDot = (lFootPos.x - pelvisPos.x) * nx + (lFootPos.z - pelvisPos.z) * nz;
      const rDot = (rFootPos.x - pelvisPos.x) * nx + (rFootPos.z - pelvisPos.z) * nz;
      if (Math.abs(latDot) > 0.35) {
        this.leadSide = latDot > 0 ? 1 : -1;
      } else {
        this.leadSide = lDot < rDot ? -1 : 1;
      }

      this.planCatchStep(
        this.leadSide,
        pelvisPos,
        pelvisVel,
        pelvisRight,
        world,
        gravity,
        charScale
      );
    } else {
      // Redirect or escalate existing stagger cleanly without snapping current swing leg
      this.stumbleDir.lerp(_candidate.set(nx, 0, nz), 0.55).normalize();
      this.severity = Math.max(this.severity, clampedSev);
      this.duration = Math.max(this.duration, this.elapsed + THREE.MathUtils.lerp(0.35, 0.72, clampedSev));
    }
  }

  private planCatchStep(
    side: -1 | 1,
    pelvisPos: THREE.Vector3,
    pelvisVel: THREE.Vector3,
    pelvisRight: THREE.Vector3,
    world: CollisionWorld,
    gravity: number,
    charScale: number
  ): void {
    const legReach = 0.86 * charScale;
    const h = Math.max(0.45 * charScale, pelvisPos.y - (this.leadSide === -1 ? this.lGoal.y : this.rGoal.y) + 0.08 * charScale);
    const omega = Math.sqrt(Math.max(0.18, h) / Math.max(1.0, gravity));

    // Extrapolated COM (Capture Point) + proactive overshoot along stumbleDir
    const capX = pelvisPos.x + pelvisVel.x * omega * 1.18;
    const capZ = pelvisPos.z + pelvisVel.z * omega * 1.18;
    const overshoot = (0.14 + 0.24 * this.severity) * charScale;

    // Wide lateral base perpendicular to stagger direction prevents scissoring/crossing legs
    _stepRight.set(-this.stumbleDir.z, 0, this.stumbleDir.x);
    const sideDot = _stepRight.x * pelvisRight.x + _stepRight.z * pelvisRight.z;
    if (sideDot < 0) _stepRight.negate();

    const lateralSpeed = Math.abs(pelvisVel.dot(pelvisRight));
    const lateralBias = Math.abs(this.stumbleDir.dot(pelvisRight));
    const stanceHalfWidth = (0.19 + 0.09 * this.severity +
      0.035 * lateralBias * Math.min(1, lateralSpeed / 3)) * charScale;
    let targetX = capX + this.stumbleDir.x * overshoot + _stepRight.x * side * stanceHalfWidth;
    let targetZ = capZ + this.stumbleDir.z * overshoot + _stepRight.z * side * stanceHalfWidth;

    // A sideways shove can otherwise carry the trailing foot across the pelvis.
    const lateral = side * ((targetX - pelvisPos.x) * pelvisRight.x + (targetZ - pelvisPos.z) * pelvisRight.z);
    const correction = side * Math.max(0, 0.12 * charScale - lateral);
    targetX += correction * pelvisRight.x;
    targetZ += correction * pelvisRight.z;

    // Clamp catch step within anatomical horizontal reach from pelvis
    const dx = targetX - pelvisPos.x;
    const dz = targetZ - pelvisPos.z;
    const dist = Math.hypot(dx, dz);
    const maxStepDist = legReach * (0.64 + 0.10 * lateralBias * Math.min(1, lateralSpeed / 3));
    if (dist > maxStepDist && dist > 1e-4) {
      targetX = pelvisPos.x + (dx / dist) * maxStepDist;
      targetZ = pelvisPos.z + (dz / dist) * maxStepDist;
    }

    // Prefer a foothold with room for the next opposite foot. Probe only
    // when planning a step, then re-evaluate with fresh momentum on landing.
    const reachX = targetX - pelvisPos.x;
    const reachZ = targetZ - pelvisPos.z;
    const across = reachX * pelvisRight.x + reachZ * pelvisRight.z;
    const width = Math.min(0.18 * charScale, Math.abs(across));
    const advance = 0.19 * charScale;
    let floorY = pelvisPos.y - 0.85 * charScale;
    let supported = false;
    for (let attempt = 0; attempt < 3; attempt++) {
      const fraction = 1 - attempt * 0.24;
      const x = pelvisPos.x + reachX * fraction;
      const z = pelvisPos.z + reachZ * fraction;
      _rayOrigin.set(x, pelvisPos.y + 0.55 * charScale, z);
      const first = world.raycast(_rayOrigin, _rayDown, 2.2 * charScale, _rayHit);
      if (!first || first.normal.y <= 0.55) continue;
      const y = first.point.y;
      if (pelvisPos.y - y < 0.32 * charScale || pelvisPos.y - y >= 1.32 * charScale) continue;

      // Keep the longest feasible single step if every follow-up is blocked.
      if (!supported) {
        targetX = x;
        targetZ = z;
        floorY = y;
        supported = true;
      }
      const separation = across * fraction + side * width;
      _rayOrigin.set(x - pelvisRight.x * separation + this.stumbleDir.x * advance,
        pelvisPos.y + 0.55 * charScale,
        z - pelvisRight.z * separation + this.stumbleDir.z * advance);
      const next = world.raycast(_rayOrigin, _rayDown, 2.2 * charScale, _rayHit);
      if (next && next.normal.y > 0.55 && Math.abs(next.point.y - y) <= 0.28 * charScale) {
        targetX = x;
        targetZ = z;
        floorY = y;
        break;
      }
    }

    if (!supported) {
      this.consecutiveUnsupportedSteps += 1;
    } else {
      this.consecutiveUnsupportedSteps = 0;
    }

    const footSole = 0.08 * charScale;
    if (side === -1) {
      this.lStart.copy(this.lGoal);
      this.lGoal.set(targetX, floorY + footSole, targetZ);
      this.lSupported = supported;
      this.lGroundY = floorY;
    } else {
      this.rStart.copy(this.rGoal);
      this.rGoal.set(targetX, floorY + footSole, targetZ);
      this.rSupported = supported;
      this.rGroundY = floorY;
    }

    this.stepDuration = THREE.MathUtils.clamp(0.26 - this.severity * 0.065 - 0.025 * lateralBias * Math.min(1, lateralSpeed / 3), 0.16, 0.28);
  }

  public step(
    dt: number,
    world: CollisionWorld,
    pelvisPos: THREE.Vector3,
    pelvisVel: THREE.Vector3,
    lFootPos: THREE.Vector3,
    rFootPos: THREE.Vector3,
    pelvisFwd: THREE.Vector3,
    pelvisRight: THREE.Vector3,
    gravity: number,
    eligible: boolean,
    charScale = 1.0
  ): StumbleRecoveryFrame {
    const f = this.frame;
    f.emitStepSide = 0;
    f.emitStepStrength = 0;
    f.shouldCollapse = false;

    if (this.cooldown > 0) {
      this.cooldown = Math.max(0, this.cooldown - dt);
    }

    if (!this.active) {
      f.active = false;
      f.severity = 0;
      return f;
    }

    if (!eligible) {
      this.active = false;
      this.cooldown = 0.2;
      f.active = false;
      return f;
    }

    this.elapsed += dt;
    this.stepTimer += dt;

    // Update stumble direction smoothly toward current horizontal momentum if falling fast
    const hSpd = Math.hypot(pelvisVel.x, pelvisVel.z);
    if (hSpd > 0.65) {
      _candidate.set(pelvisVel.x / hSpd, 0, pelvisVel.z / hSpd);
      this.stumbleDir.lerp(_candidate, Math.min(1, 5.5 * dt)).normalize();
    }

    const footMidX = (this.lGoal.x + this.rGoal.x) * 0.5;
    const footMidZ = (this.lGoal.z + this.rGoal.z) * 0.5;
    const comDisp = Math.hypot(pelvisPos.x - footMidX, pelvisPos.z - footMidZ);

    // Advance alternating catch steps while still unstable
    const swingT = THREE.MathUtils.clamp(this.stepTimer / Math.max(0.08, this.stepDuration), 0, 1);
    if (swingT >= 1) {
      f.emitStepSide = this.leadSide;
      f.emitStepStrength = THREE.MathUtils.clamp(0.65 + this.severity * 0.35, 0.55, 1.0);

      // Check if we have recovered balance (slowed down and COM inside foot polygon)
      const timeRemaining = this.duration - this.elapsed;
      const settled = hSpd < 0.72 && comDisp < 0.22 * charScale && this.elapsed >= 0.26;
      const expired = timeRemaining <= 0 && hSpd < 1.35;

      // Collapse into ragdoll if pushed off an unsupported drop or uncontrollable velocity
      if (this.consecutiveUnsupportedSteps >= 2 || (this.elapsed > 0.85 && hSpd > 4.9 && comDisp > 0.38 * charScale)) {
        f.shouldCollapse = true;
        this.active = false;
        f.active = false;
        return f;
      }

      if (settled || expired || this.stepIndex >= 6) {
        if (hSpd > 4.2 && comDisp > 0.34 * charScale) {
          f.shouldCollapse = true;
        }
        this.active = false;
        this.cooldown = 0.18;
        f.active = false;
        return f;
      }

      // Trigger next alternating catch step
      this.stepTimer = 0;
      this.stepIndex += 1;
      this.leadSide = this.leadSide === -1 ? 1 : -1;
      this.severity = Math.max(0.2, this.severity * 0.84);
      this.planCatchStep(
        this.leadSide,
        pelvisPos,
        pelvisVel,
        pelvisRight,
        world,
        gravity,
        charScale
      );
    }

    const activeSwingT = THREE.MathUtils.clamp(this.stepTimer / Math.max(0.08, this.stepDuration), 0, 1);
    const smoothU = THREE.MathUtils.smoothstep(activeSwingT, 0, 1);
    const archLift = Math.sin(activeSwingT * Math.PI) * (0.095 + 0.085 * this.severity) * charScale;

    // Left foot interpolation vs planted hold
    if (this.leadSide === -1) {
      f.left.pos.lerpVectors(this.lStart, this.lGoal, smoothU);
      f.left.pos.y += archLift;
      f.left.isSwing = activeSwingT < 0.94;
      f.left.swingT = activeSwingT;
      f.left.lift = archLift;
      f.left.pitch = Math.sin(activeSwingT * Math.PI) * 0.24;
      f.left.roll = -0.10 * this.severity;
    } else {
      f.left.pos.copy(this.lGoal);
      f.left.isSwing = false;
      f.left.swingT = 0;
      f.left.lift = 0;
      f.left.pitch = 0;
      f.left.roll = 0;
    }
    f.left.supported = this.lSupported;
    f.left.groundY = this.lGroundY;

    // Right foot interpolation vs planted hold
    if (this.leadSide === 1) {
      f.right.pos.lerpVectors(this.rStart, this.rGoal, smoothU);
      f.right.pos.y += archLift;
      f.right.isSwing = activeSwingT < 0.94;
      f.right.swingT = activeSwingT;
      f.right.lift = archLift;
      f.right.pitch = Math.sin(activeSwingT * Math.PI) * 0.24;
      f.right.roll = 0.10 * this.severity;
    } else {
      f.right.pos.copy(this.rGoal);
      f.right.isSwing = false;
      f.right.swingT = 0;
      f.right.lift = 0;
      f.right.pitch = 0;
      f.right.roll = 0;
    }
    f.right.supported = this.rSupported;
    f.right.groundY = this.rGroundY;

    // Keep unused start anchors synced with real foot positions smoothly
    if (this.leadSide === 1) this.lStart.copy(lFootPos);
    else this.rStart.copy(rFootPos);

    // Upper-body counter-lean (hips pushed ahead while torso lags opposite stumble direction, then snaps upright)
    const decay = THREE.MathUtils.clamp(1 - this.elapsed / Math.max(0.25, this.duration + 0.15), 0.18, 1.0);
    const leanMag = Math.min(0.24, (0.08 + hSpd * 0.045) * this.severity * decay) * charScale;
    const rawLeanX = -this.stumbleDir.x * leanMag;
    const rawLeanZ = -this.stumbleDir.z * leanMag;
    this.smoothLeanX = dampValue(this.smoothLeanX, rawLeanX, 14, dt);
    this.smoothLeanZ = dampValue(this.smoothLeanZ, rawLeanZ, 14, dt);

    const impactDip = Math.sin(Math.min(1, activeSwingT * 1.4) * Math.PI) * 0.045;
    const targetDrop = (0.055 + 0.085 * this.severity + impactDip) * charScale * decay;
    this.smoothDrop = dampValue(this.smoothDrop, targetDrop, 15, dt);

    // Asymmetric pelvic list & shoulder whip during stagger steps
    const dirDotFwd = this.stumbleDir.dot(pelvisFwd);
    const dirDotRight = this.stumbleDir.dot(pelvisRight);
    f.pelvisTwist = this.leadSide * 0.18 * this.severity * decay;
    f.torsoTwist = -this.leadSide * 0.28 * this.severity * decay + dirDotRight * 0.16;
    f.pelvicList = (this.leadSide * 0.036 + dirDotRight * 0.032) * this.severity * decay;

    f.active = true;
    f.severity = this.severity * decay;
    f.stepIndex = this.stepIndex;
    f.pelvisDrop = this.smoothDrop;
    f.chestLeanX = this.smoothLeanX;
    f.chestLeanZ = this.smoothLeanZ;
    f.headLookX = this.stumbleDir.x * 0.055 * this.severity;
    f.headLookZ = this.stumbleDir.z * 0.055 * this.severity;
    f.windmillPhase = this.elapsed * (9.5 + 3.5 * this.severity) + (dirDotFwd < 0 ? Math.PI * 0.5 : 0);

    return f;
  }
}
