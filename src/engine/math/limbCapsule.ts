import * as THREE from 'three';

const axis = new THREE.Vector3();
const up = new THREE.Vector3(0, 1, 0);

/** Keep the visible capsule attached to both solved joints, even when constraints compete. */
export function fitLimbCapsule(
  mesh: THREE.Object3D, proximal: THREE.Vector3, distal: THREE.Vector3,
  baseLength: number, proximalOverhang: number, distalOverhang: number,
): void {
  axis.subVectors(distal, proximal);
  const length = axis.length();
  mesh.position.copy(proximal).lerp(distal, 0.5);
  if (length > 1e-6) {
    axis.multiplyScalar(1 / length);
    mesh.quaternion.setFromUnitVectors(up, axis);
    mesh.position.addScaledVector(axis, (distalOverhang - proximalOverhang) * 0.5);
  }
  mesh.scale.y = (length + proximalOverhang + distalOverhang) / baseLength;
}
