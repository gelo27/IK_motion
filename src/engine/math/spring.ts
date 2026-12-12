import * as THREE from 'three';

export function wrapAngle(angle: number): number {
  let a = angle;
  while (a > Math.PI) a -= Math.PI * 2;
  while (a < -Math.PI) a += Math.PI * 2;
  return a;
}

export function dampValue(current: number, target: number, lambda: number, dt: number): number {
  return THREE.MathUtils.lerp(current, target, 1 - Math.exp(-lambda * dt));
}

export function dampAngle(current: number, target: number, lambda: number, dt: number): number {
  const diff = wrapAngle(target - current);
  return current + diff * (1 - Math.exp(-lambda * dt));
}

/**
 * Semi-implicit spring-damper velocity impulse (Zero-GC).
 */
export function applySpringForce(
  pos: THREE.Vector3,
  vel: THREE.Vector3,
  targetPos: THREE.Vector3,
  targetVel: THREE.Vector3,
  stiffness: number,
  damping: number,
  dt: number,
  maxAccel = 180
): void {
  const dx = targetPos.x - pos.x;
  const dy = targetPos.y - pos.y;
  const dz = targetPos.z - pos.z;

  const dvx = targetVel.x - vel.x;
  const dvy = targetVel.y - vel.y;
  const dvz = targetVel.z - vel.z;

  let ax = dx * stiffness + dvx * damping;
  let ay = dy * stiffness + dvy * damping;
  let az = dz * stiffness + dvz * damping;

  const aSq = ax * ax + ay * ay + az * az;
  if (aSq > maxAccel * maxAccel) {
    const scale = maxAccel / Math.sqrt(aSq);
    ax *= scale;
    ay *= scale;
    az *= scale;
  }

  vel.x += ax * dt;
  vel.y += ay * dt;
  vel.z += az * dt;
}
