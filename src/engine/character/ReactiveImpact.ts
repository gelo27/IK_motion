import * as THREE from 'three';

/**
 * Spring-damped upper-body reactive impact state.
 * Drives directional chest/head deflection and shoulder twist when struck by balls,
 * sweepers, or brisk shoulder/wall collisions without forcing a full ragdoll.
 */
export class ReactiveImpactController {
  public readonly chestOffset = new THREE.Vector3();
  public readonly chestVel = new THREE.Vector3();
  public readonly headOffset = new THREE.Vector3();
  public readonly headVel = new THREE.Vector3();
  public twistAngle = 0;
  public twistVel = 0;
  public wallBumpCooldown = 0;

  public reset(): void {
    this.chestOffset.set(0, 0, 0);
    this.chestVel.set(0, 0, 0);
    this.headOffset.set(0, 0, 0);
    this.headVel.set(0, 0, 0);
    this.twistAngle = 0;
    this.twistVel = 0;
    this.wallBumpCooldown = 0;
  }

  /**
   * Injects a directional physical impact impulse.
   * @param dirX Normalized world-space push direction X
   * @param dirY Normalized world-space push direction Y
   * @param dirZ Normalized world-space push direction Z
   * @param speed Relative impact speed (m/s)
   * @param hitSideRightDot Signed dot product of hit offset with character right vector (-1 left, +1 right)
   * @param isHeadHit True when the head/neck absorbed the strike
   */
  public applyImpact(
    dirX: number,
    dirY: number,
    dirZ: number,
    speed: number,
    hitSideRightDot = 0,
    isHeadHit = false
  ): void {
    if (!Number.isFinite(speed) || speed <= 0.4) return;
    const len = Math.hypot(dirX, dirY, dirZ);
    if (len < 1e-5) return;
    const nx = dirX / len;
    const ny = dirY / len;
    const nz = dirZ / len;

    const scale = THREE.MathUtils.clamp((speed - 0.8) / 8.5, 0.12, 1.35);
    const chestImpulse = 1.65 * scale * (isHeadHit ? 0.55 : 1.0);
    const headImpulse = 2.15 * scale * (isHeadHit ? 1.45 : 0.85);

    this.chestVel.x += nx * chestImpulse;
    this.chestVel.y += THREE.MathUtils.clamp(ny * chestImpulse * 0.45 - 0.25 * scale, -1.2, 0.6);
    this.chestVel.z += nz * chestImpulse;

    this.headVel.x += nx * headImpulse;
    this.headVel.y += THREE.MathUtils.clamp(ny * headImpulse * 0.35 - 0.18 * scale, -1.4, 0.5);
    this.headVel.z += nz * headImpulse;

    // Torque around vertical spine axis based on lateral hit side & impact vector
    const sideClamp = THREE.MathUtils.clamp(hitSideRightDot, -1, 1);
    this.twistVel += sideClamp * (2.6 + 2.2 * scale);
  }

  public step(dt: number): void {
    if (dt <= 0) return;
    const stepDt = Math.min(dt, 0.05);
    if (this.wallBumpCooldown > 0) {
      this.wallBumpCooldown = Math.max(0, this.wallBumpCooldown - stepDt);
    }

    // Spring-damper back to neutral posture
    const chestK = 95;
    const chestD = 12.5;
    this.chestVel.x += (-chestK * this.chestOffset.x - chestD * this.chestVel.x) * stepDt;
    this.chestVel.y += (-chestK * 1.15 * this.chestOffset.y - chestD * this.chestVel.y) * stepDt;
    this.chestVel.z += (-chestK * this.chestOffset.z - chestD * this.chestVel.z) * stepDt;
    this.chestOffset.addScaledVector(this.chestVel, stepDt);

    const maxChest = 0.24;
    const chestLen = this.chestOffset.length();
    if (chestLen > maxChest) {
      this.chestOffset.multiplyScalar(maxChest / chestLen);
      this.chestVel.multiplyScalar(0.5);
    }

    const headK = 110;
    const headD = 13.5;
    this.headVel.x += (-headK * this.headOffset.x - headD * this.headVel.x) * stepDt;
    this.headVel.y += (-headK * 1.15 * this.headOffset.y - headD * this.headVel.y) * stepDt;
    this.headVel.z += (-headK * this.headOffset.z - headD * this.headVel.z) * stepDt;
    this.headOffset.addScaledVector(this.headVel, stepDt);

    const maxHead = 0.19;
    const headLen = this.headOffset.length();
    if (headLen > maxHead) {
      this.headOffset.multiplyScalar(maxHead / headLen);
      this.headVel.multiplyScalar(0.5);
    }

    const twistK = 88;
    const twistD = 11.5;
    this.twistVel += (-twistK * this.twistAngle - twistD * this.twistVel) * stepDt;
    this.twistAngle = THREE.MathUtils.clamp(this.twistAngle + this.twistVel * stepDt, -0.65, 0.65);
  }
}
