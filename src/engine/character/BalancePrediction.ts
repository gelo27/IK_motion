import type { Vector3 } from 'three';

/** Horizontal capture point relative to the current support segment.
 * A carried load shifts the estimated combined COM, using the same scaled
 * mass convention as RagdollPhysics. No raycasts or allocations per frame.
 */
export function predictSupportError(
  pelvis: Vector3, velocity: Vector3, left: Vector3, right: Vector3,
  leftSupport: boolean, rightSupport: boolean, floorY: number,
  gravity: number, scale: number, loadMass = 0, loadPosition?: Vector3
): number {
  const massFraction = loadPosition ? Math.max(0, loadMass / 5) / (14.1 + Math.max(0, loadMass / 5)) : 0;
  const horizon = Math.sqrt(Math.max(0.15, pelvis.y - floorY) / Math.max(1, gravity));
  const x = pelvis.x + velocity.x * horizon + (loadPosition ? (loadPosition.x - pelvis.x) * massFraction : 0);
  const z = pelvis.z + velocity.z * horizon + (loadPosition ? (loadPosition.z - pelvis.z) * massFraction : 0);
  if (!leftSupport && !rightSupport) return Infinity;
  const a = leftSupport ? left : right;
  const b = rightSupport ? right : left;
  const dx = b.x - a.x, dz = b.z - a.z;
  const len = dx * dx + dz * dz;
  const t = len > 1e-8 ? Math.max(0, Math.min(1, ((x - a.x) * dx + (z - a.z) * dz) / len)) : 0;
  return Math.max(0, Math.hypot(x - a.x - dx * t, z - a.z - dz * t) - 0.09 * scale);
}

/** Strong impacts, failed support, or a falling body take priority over grip.
 * Mild catch steps keep both arms occupied and recover with the legs.
 */
export function shouldReleaseLoad(ragdoll: boolean, hitStun: number, severity: number,
  unsupportedSteps: number, lateralSpeed: number, loadRatio: number): boolean {
  const load = Math.max(0, Math.min(1.3, loadRatio));
  return ragdoll || hitStun > 0.35 || unsupportedSteps >= 2 ||
    (severity >= 0.72 && Math.abs(lateralSpeed) > 3.0 - 0.65 * load);
}
