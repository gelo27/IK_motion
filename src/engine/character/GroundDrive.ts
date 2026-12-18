import { MathUtils } from 'three';
import { wrapAngle } from '../math/spring';

const START_DURATION = 0.16;
const MAX_DRIVE_LEAD = 0.28;

export class GroundDrive {
  private ramp = START_DURATION;
  private moving = false;
  private settledTime = 0;

  public reset(): void {
    this.ramp = START_DURATION;
    this.moving = false;
    this.settledTime = 0;
  }

  /** Shape powered acceleration, never alter the measured momentum used for braking. */
  public update(dt: number, moveMag: number, horizontalSpeed: number, eligible: boolean): number {
    if (!eligible) {
      this.reset();
      return 1;
    }
    if (moveMag <= 0.08) {
      this.moving = false;
      this.settledTime = horizontalSpeed <= 0.24 ? this.settledTime + dt : 0;
      return 1;
    }
    if (!this.moving && this.settledTime >= 0.045) this.ramp = 0;
    this.moving = true;
    this.settledTime = 0;
    this.ramp = Math.min(START_DURATION, this.ramp + dt);
    return 0.08 + 0.92 * MathUtils.smoothstep(this.ramp / START_DURATION, 0, 1);
  }
}

/** Keep ordinary running push-off close to where the hips are facing. */
export function groundDriveYaw(facingYaw: number, requestedYaw: number): number {
  return facingYaw + MathUtils.clamp(wrapAngle(requestedYaw - facingYaw), -MAX_DRIVE_LEAD, MAX_DRIVE_LEAD);
}
