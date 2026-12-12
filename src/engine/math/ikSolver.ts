import * as THREE from 'three';

// Module-scoped scratch vectors for Zero-GC IK solving
const _toTarget = new THREE.Vector3();
const _dir = new THREE.Vector3();
const _bendDir = new THREE.Vector3();
const _previousBend = new THREE.Vector3();

/** Flexion in radians: zero is straight, PI is fully folded. */
export interface JointFlexionLimits { min: number; max: number; }
export const KNEE_LIMITS: JointFlexionLimits = { min: 0.035, max: 2.62 };
export const ELBOW_LIMITS: JointFlexionLimits = { min: 0.02, max: 2.70 };

/**
 * Analytical 2-Bone IK solver using the Law of Cosines with soft hyperextension compression.
 * Prevents unnatural robotic knee-snapping by softly compressing near full extension.
 *
 * @param root World position of hip/shoulder joint
 * @param target Desired world position of foot/hand
 * @param poleHint World-space direction hint for mid-joint bending (e.g. forward for knee, backward for elbow)
 * @param len1 Proximal bone length (thigh or upper arm)
 * @param len2 Distal bone length (shin or forearm)
 * @param outMid Output world position for the mid joint (knee/elbow)
 * @param outClampedEnd Optional output clamped end-effector position
 * @param softStretchZone Fraction of (len1 + len2) where soft extension begins (default 0.992)
 */
export function solveTwoBoneIK(
  root: THREE.Vector3,
  target: THREE.Vector3,
  poleHint: THREE.Vector3,
  len1: number,
  len2: number,
  outMid: THREE.Vector3,
  outClampedEnd?: THREE.Vector3,
  softStretchZone = 0.992,
  limits?: JointFlexionLimits,
  previousMid?: THREE.Vector3
): number {
  if (!Number.isFinite(len1) || !Number.isFinite(len2) || len1 <= 0 || len2 <= 0) {
    throw new RangeError('IK bone lengths must be finite and positive');
  }
  if (!Number.isFinite(root.x) || !Number.isFinite(root.y) || !Number.isFinite(root.z) ||
      !Number.isFinite(target.x) || !Number.isFinite(target.y) || !Number.isFinite(target.z) ||
      !Number.isFinite(poleHint.x) || !Number.isFinite(poleHint.y) || !Number.isFinite(poleHint.z)) {
    throw new RangeError('IK vectors must be finite');
  }
  _toTarget.subVectors(target, root);
  const rawDist = _toTarget.length();
  const maxTotal = len1 + len2;
  const margin = Math.min(len1, len2) * 0.004;
  let minReach = Math.abs(len1 - len2) + margin;
  let hardMax = maxTotal - margin;
  if (limits) {
    const min = THREE.MathUtils.clamp(limits.min, 0, Math.PI);
    const max = THREE.MathUtils.clamp(limits.max, min, Math.PI);
    minReach = Math.max(minReach, Math.min(hardMax, Math.sqrt(Math.max(0, len1 * len1 + len2 * len2 + 2 * len1 * len2 * Math.cos(max)))));
    hardMax = Math.max(minReach, Math.min(hardMax, Math.sqrt(Math.max(0, len1 * len1 + len2 * len2 + 2 * len1 * len2 * Math.cos(min)))));
  }
  const zone = Number.isFinite(softStretchZone) ? THREE.MathUtils.clamp(softStretchZone, 0, 1) : 0.992;
  const softStart = THREE.MathUtils.clamp(maxTotal * zone, minReach, hardMax);

  let dist = rawDist;
  if (dist < minReach) {
    dist = minReach;
  } else if (dist > softStart) {
    // Smooth exponential asymptotic approach to hardMax (soft knee/elbow hyperextension guard)
    const excess = dist - softStart;
    const range = hardMax - softStart;
    dist = range > 0 ? softStart - range * Math.expm1(-excess / range) : hardMax;
    dist = Math.min(hardMax, dist);
  }

  if (rawDist > 1e-6) {
    _dir.copy(_toTarget).divideScalar(rawDist);
  } else {
    _dir.set(0, -1, 0);
  }

  if (outClampedEnd) {
    outClampedEnd.copy(root).addScaledVector(_dir, dist);
  }

  const cosA = THREE.MathUtils.clamp(
    (len1 * len1 + dist * dist - len2 * len2) / (2 * len1 * dist),
    -1,
    1
  );
  const sinA = Math.sqrt(Math.max(0, 1 - cosA * cosA));

  // Orthogonalize pole hint against limb axis
  _bendDir.copy(poleHint).addScaledVector(_dir, -poleHint.dot(_dir));
  if (previousMid && _bendDir.lengthSq() < 0.01) {
    _previousBend.subVectors(previousMid, root);
    _previousBend.addScaledVector(_dir, -_previousBend.dot(_dir));
    if (_previousBend.lengthSq() > 1e-10) {
      _previousBend.normalize();
      const weight = THREE.MathUtils.clamp(_bendDir.length() / 0.1, 0, 1);
      if (_bendDir.lengthSq() > 1e-10) _bendDir.normalize();
      _bendDir.multiplyScalar(weight).addScaledVector(_previousBend, 1 - weight);
    }
  }
  if (_bendDir.lengthSq() < 1e-6) {
    // Fallback orthogonal axis if poleHint is collinear with _dir
    _bendDir.set(0, 0, 1);
    _bendDir.addScaledVector(_dir, -_bendDir.dot(_dir));
    if (_bendDir.lengthSq() < 1e-6) {
      _bendDir.set(1, 0, 0).addScaledVector(_dir, -_dir.x);
    }
  }
  _bendDir.normalize();

  outMid
    .copy(root)
    .addScaledVector(_dir, len1 * cosA)
    .addScaledVector(_bendDir, len1 * sinA);

  return dist;
}
