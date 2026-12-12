import * as THREE from 'three';

/** Clamp rotation relative to a reference orientation around a unit local axis.
 * Quaternion hemisphere normalization keeps twist in [-PI, PI].
 */
export class SwingTwistLimiter {
  private readonly q = new THREE.Quaternion();
  private readonly twist = new THREE.Quaternion();
  private readonly swing = new THREE.Quaternion();
  private readonly inverse = new THREE.Quaternion();
  private readonly axis = new THREE.Vector3();
  private readonly identity = new THREE.Quaternion();

  clamp(rotation: THREE.Quaternion, axis: THREE.Vector3, maxSwing: number, minTwist: number, maxTwist: number, out: THREE.Quaternion): void {
    this.axis.copy(axis).normalize();
    this.q.copy(rotation).normalize();
    if (this.q.w < 0) this.q.set(-this.q.x, -this.q.y, -this.q.z, -this.q.w);
    const p = this.q.x * this.axis.x + this.q.y * this.axis.y + this.q.z * this.axis.z;
    this.twist.set(this.axis.x * p, this.axis.y * p, this.axis.z * p, this.q.w);
    if (this.twist.lengthSq() < 1e-12) this.twist.identity();
    else this.twist.normalize();
    this.swing.copy(this.q).multiply(this.inverse.copy(this.twist).invert()).normalize();
    const angle = 2 * Math.atan2(p, this.q.w);
    const clamped = THREE.MathUtils.clamp(angle, minTwist, maxTwist);
    this.twist.setFromAxisAngle(this.axis, clamped);
    const swingAngle = this.identity.angleTo(this.swing);
    if (swingAngle > maxSwing && swingAngle > 1e-7) this.swing.slerp(this.identity, 1 - maxSwing / swingAngle);
    out.copy(this.swing).multiply(this.twist).normalize();
  }
}
