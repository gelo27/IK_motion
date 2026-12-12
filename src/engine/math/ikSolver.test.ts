import test from 'node:test';
import assert from 'node:assert/strict';
import * as THREE from 'three';
import { solveTwoBoneIK } from './ikSolver';

test('solveTwoBoneIK maintains exact thigh and shin bone lengths for reachable targets', () => {
  const hip = new THREE.Vector3(0, 0.90, 0);
  const foot = new THREE.Vector3(0, 0.25, 0.12);
  const pole = new THREE.Vector3(0, 0, 1);
  const knee = new THREE.Vector3();

  const len1 = 0.42;
  const len2 = 0.42;
  solveTwoBoneIK(hip, foot, pole, len1, len2, knee);

  const dHipKnee = hip.distanceTo(knee);
  const dKneeFoot = knee.distanceTo(foot);

  assert.ok(Math.abs(dHipKnee - len1) < 1e-4, `Expected thigh=${len1}, got ${dHipKnee}`);
  assert.ok(Math.abs(dKneeFoot - len2) < 1e-4, `Expected shin=${len2}, got ${dKneeFoot}`);
  assert.ok(knee.z > foot.z, 'Knee should bend forward along the pole hint');
});

test('solveTwoBoneIK softly prevents rigid full-extension snapping', () => {
  const hip = new THREE.Vector3(0, 1.0, 0);
  const farFoot = new THREE.Vector3(0, 0.0, 0); // dist 1.0 > 0.42 + 0.42 = 0.84
  const pole = new THREE.Vector3(0, 0, 1);
  const knee = new THREE.Vector3();
  const clampedEnd = new THREE.Vector3();

  const dist = solveTwoBoneIK(hip, farFoot, pole, 0.42, 0.42, knee, clampedEnd);

  assert.ok(dist < 0.84, `Expected soft extension < 0.84, got ${dist}`);
  assert.ok(Math.abs(hip.distanceTo(knee) - 0.42) < 1e-4);
  assert.ok(knee.z > 0.01, 'Knee should retain slight forward bend under full reach');
});
