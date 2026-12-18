import * as THREE from 'three';
import { wrapAngle } from '../math/spring';

const _steerDir = new THREE.Vector3();

export interface MomentumPivotState {
  active: boolean;
  progress: number;
  duration: number;
  cooldown: number;
  entrySpeed: number;
  turnSign: -1 | 1; // -1 = turning left, +1 = turning right
  plantSide: -1 | 1; // outside braking foot (-1 = left, +1 = right)
  entryYaw: number;
  exitYaw: number;
  entryDir: THREE.Vector3;
  exitDir: THREE.Vector3;
  plantSpot: THREE.Vector3;
  skidSoundEmitted: boolean;
  driveSoundEmitted: boolean;
}

export interface MomentumPivotFrame {
  active: boolean;
  t: number;
  desiredVx: number;
  desiredVz: number;
  targetYaw: number;
  pelvisDrop: number;
  chestBrakeFwd: number;
  chestBankLat: number;
  headLookYaw: number;
  torsoTwist: number;
  pelvisTwist: number;
  pelvicList: number;
  skidAmount: number; // 0..1 peak during braking plant
  driveAmount: number; // 0..1 peak during push-off into exitDir
  justStarted: boolean;
  emitSkidStep: boolean;
  emitDriveStep: boolean;
}

export class MomentumPivotController {
  public readonly state: MomentumPivotState = {
    active: false,
    progress: 0,
    duration: 0.46,
    cooldown: 0,
    entrySpeed: 0,
    turnSign: 1,
    plantSide: -1,
    entryYaw: 0,
    exitYaw: 0,
    entryDir: new THREE.Vector3(0, 0, 1),
    exitDir: new THREE.Vector3(0, 0, -1),
    plantSpot: new THREE.Vector3(),
    skidSoundEmitted: false,
    driveSoundEmitted: false,
  };

  public readonly frame: MomentumPivotFrame = {
    active: false,
    t: 0,
    desiredVx: 0,
    desiredVz: 0,
    targetYaw: 0,
    pelvisDrop: 0,
    chestBrakeFwd: 0,
    chestBankLat: 0,
    headLookYaw: 0,
    torsoTwist: 0,
    pelvisTwist: 0,
    pelvicList: 0,
    skidAmount: 0,
    driveAmount: 0,
    justStarted: false,
    emitSkidStep: false,
    emitDriveStep: false,
  };

  public reset(): void {
    this.state.active = false;
    this.state.progress = 0;
    this.state.cooldown = 0;
    this.state.skidSoundEmitted = false;
    this.state.driveSoundEmitted = false;
    this.frame.active = false;
    this.frame.t = 0;
    this.frame.justStarted = false;
    this.frame.emitSkidStep = false;
    this.frame.emitDriveStep = false;
  }

  /**
   * Checks whether current horizontal velocity vs desired move direction warrants
   * a GTA 4-style inertial skid-plant 180°/sharp pivot turn.
   */
  public tryTrigger(
    pelvisVelX: number,
    pelvisVelZ: number,
    moveDirX: number,
    moveDirZ: number,
    moveMag: number,
    facingYaw: number,
    eligible: boolean,
    charScale = 1.0
  ): boolean {
    if (this.state.active || this.state.cooldown > 0 || !eligible || moveMag < 0.25) {
      return false;
    }
    const speed = Math.hypot(pelvisVelX, pelvisVelZ);
    if (speed < 2.25 * Math.sqrt(Math.max(0.7, charScale))) {
      return false;
    }
    const moveLen = Math.hypot(moveDirX, moveDirZ);
    if (moveLen < 1e-4) return false;

    const vx = pelvisVelX / speed;
    const vz = pelvisVelZ / speed;
    const mx = moveDirX / moveLen;
    const mz = moveDirZ / moveLen;

    // Dot < -0.28 means > ~106 deg sharp reversal against momentum
    const dot = vx * mx + vz * mz;
    if (dot > -0.28) return false;

    // Cross Y determines turn side; fall back to slight right turn on exact 180 deg
    const crossY = vx * mz - vz * mx;
    const turnSign: -1 | 1 = crossY >= 0 ? 1 : -1;

    this.state.active = true;
    this.state.progress = 0;
    this.state.entrySpeed = speed;
    this.state.duration = THREE.MathUtils.clamp(0.32 + speed * 0.042, 0.38, 0.56);
    this.state.turnSign = turnSign;
    this.state.plantSide = turnSign > 0 ? -1 : 1;
    this.state.entryDir.set(vx, 0, vz);
    this.state.exitDir.set(mx, 0, mz);
    this.state.entryYaw = facingYaw;
    this.state.exitYaw = Math.atan2(mx, mz);
    this.state.skidSoundEmitted = false;
    this.state.driveSoundEmitted = false;

    this.frame.active = true;
    this.frame.justStarted = true;
    return true;
  }

  public step(
    dt: number,
    targetExitSpeed: number,
    liveMoveDirX: number,
    liveMoveDirZ: number,
    liveMoveMag: number,
    eligible: boolean
  ): MomentumPivotFrame {
    const f = this.frame;
    f.justStarted = false;
    f.emitSkidStep = false;
    f.emitDriveStep = false;

    if (!this.state.active) {
      if (this.state.cooldown > 0) {
        this.state.cooldown = Math.max(0, this.state.cooldown - dt);
      }
      f.active = false;
      f.t = 0;
      f.skidAmount = 0;
      f.driveAmount = 0;
      return f;
    }

    if (!eligible) {
      this.state.active = false;
      this.state.cooldown = 0.25;
      f.active = false;
      return f;
    }

    // Allow subtle steering updates to exitDir while committed to the pivot
    if (liveMoveMag > 0.25) {
      const mLen = Math.hypot(liveMoveDirX, liveMoveDirZ);
      if (mLen > 1e-4) {
        const lx = liveMoveDirX / mLen;
        const lz = liveMoveDirZ / mLen;
        if (lx * this.state.entryDir.x + lz * this.state.entryDir.z < 0.35) {
          _steerDir.set(lx, 0, lz);
          this.state.exitDir.lerp(_steerDir, Math.min(1, 6 * dt)).normalize();
          this.state.exitYaw = Math.atan2(this.state.exitDir.x, this.state.exitDir.z);
        }
      }
    }

    this.state.progress += dt;
    const t = Math.min(1, this.state.progress / Math.max(0.08, this.state.duration));
    f.active = true;
    f.t = t;

    // 1. Velocity envelope: carry momentum along entryDir -> zero at t=0.46 -> drive out along exitDir
    const brakeT = THREE.MathUtils.smoothstep(t, 0.0, 0.48);
    const entryCarry = this.state.entrySpeed * (1 - brakeT);
    const driveT = THREE.MathUtils.smoothstep(t, 0.44, 1.0);
    const driveGoal = Math.max(this.state.entrySpeed * 0.72, targetExitSpeed);
    const exitSpeed = driveGoal * driveT;

    f.desiredVx = this.state.entryDir.x * entryCarry + this.state.exitDir.x * exitSpeed;
    f.desiredVz = this.state.entryDir.z * entryCarry + this.state.exitDir.z * exitSpeed;

    // 2. Yaw whip: torso/hips delay during initial skid plant, then whip smoothly through turnSign
    const yawBlend = THREE.MathUtils.smoothstep(t, 0.14, 0.84);
    let yawDiff = wrapAngle(this.state.exitYaw - this.state.entryYaw);
    // Keep rotation side consistent if near exact 180 deg
    if (Math.abs(Math.abs(yawDiff) - Math.PI) < 0.25) {
      yawDiff = this.state.turnSign * Math.abs(yawDiff);
    }
    f.targetYaw = wrapAngle(this.state.entryYaw + yawDiff * yawBlend);

    // 3. Skid & drive curves
    const skidBell = Math.sin(THREE.MathUtils.clamp(t / 0.56, 0, 1) * Math.PI);
    const speedScale = THREE.MathUtils.clamp(this.state.entrySpeed / 5.2, 0.55, 1.25);
    f.skidAmount = skidBell * speedScale;
    f.driveAmount = Math.sin(THREE.MathUtils.clamp((t - 0.40) / 0.60, 0, 1) * Math.PI) * speedScale;

    // 4. Biomechanical crouch drop, counter-lean & inward turn banking
    f.pelvisDrop = Math.sin(t * Math.PI) * 0.115 * speedScale;
    // Lean back against entryDir while braking, then pitch forward into exitDir
    f.chestBrakeFwd = (-0.17 * f.skidAmount) + (0.14 * f.driveAmount);
    // Bank strongly inward into the curve around peak yaw angular velocity
    const bankBell = Math.sin(THREE.MathUtils.clamp((t - 0.12) / 0.72, 0, 1) * Math.PI);
    f.chestBankLat = this.state.turnSign * 0.145 * bankBell * speedScale;

    // 5. Head leads the turn early (looks toward exitDir) & shoulders twist against hips
    const headLeadBlend = THREE.MathUtils.smoothstep(t, 0.05, 0.58);
    f.headLookYaw = wrapAngle(this.state.entryYaw + yawDiff * headLeadBlend - f.targetYaw);
    const whipWave = Math.sin(t * Math.PI * 1.15);
    f.torsoTwist = -this.state.turnSign * 0.34 * whipWave * speedScale;
    f.pelvisTwist = this.state.turnSign * 0.24 * whipWave * speedScale;
    f.pelvicList = this.state.turnSign * 0.032 * bankBell * speedScale;

    if (!this.state.skidSoundEmitted && t >= 0.08) {
      this.state.skidSoundEmitted = true;
      f.emitSkidStep = true;
    }
    if (!this.state.driveSoundEmitted && t >= 0.52) {
      this.state.driveSoundEmitted = true;
      f.emitDriveStep = true;
    }

    if (t >= 1) {
      this.state.active = false;
      this.state.cooldown = 0.22;
      f.active = false;
    }

    return f;
  }
}
