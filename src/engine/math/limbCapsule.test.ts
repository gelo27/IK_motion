import test from 'node:test';
import assert from 'node:assert/strict';
import * as THREE from 'three';
import { fitLimbCapsule } from './limbCapsule';

test('limb capsule stays attached to interpolated joints at changing reach and direction', () => {
  const mesh = new THREE.Object3D();
  const root = new THREE.Vector3(1, 2, -1);
  const baseLength = 0.464;
  for (const offset of [new THREE.Vector3(0, -0.43, 0), new THREE.Vector3(0.18, -0.19, 0.28), new THREE.Vector3(0, 0.15, 0)]) {
    const end = root.clone().add(offset);
    const axis = offset.clone().normalize();
    fitLimbCapsule(mesh, root, end, baseLength, 0, 0.08);
    mesh.updateMatrix();
    const startCap = new THREE.Vector3(0, -baseLength / 2, 0).applyMatrix4(mesh.matrix);
    const endCap = new THREE.Vector3(0, baseLength / 2, 0).applyMatrix4(mesh.matrix);
    assert.ok(startCap.distanceTo(root) < 1e-8);
    assert.ok(endCap.distanceTo(end.clone().addScaledVector(axis, 0.08)) < 1e-8);
  }
});
