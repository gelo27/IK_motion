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

test('IK preserves lengths across character scales and unreachable targets', () => {
  const root = new THREE.Vector3();
  const mid = new THREE.Vector3();
  const end = new THREE.Vector3();
  const pole = new THREE.Vector3(0, 0, 1);
  for (const scale of [0.001, 0.1, 1, 10, 100]) {
    for (const ratio of [0, 0.01, 0.5, 1, 1.5, 3]) {
      const a = 0.43 * scale, b = 0.32 * scale;
      const target = new THREE.Vector3(0, -(a + b) * ratio, 0);
      const reach = solveTwoBoneIK(root, target, pole, a, b, mid, end);
      assert.ok(Number.isFinite(reach));
      assert.ok(Math.abs(root.distanceTo(mid) - a) < scale * 1e-8);
      assert.ok(Math.abs(mid.distanceTo(end) - b) < scale * 1e-8);
    }
  }
});

test('IK remains finite with collinear pole and extreme soft zone', () => {
  const root = new THREE.Vector3();
  const target = new THREE.Vector3(0, 0, 3);
  const mid = new THREE.Vector3();
  const end = new THREE.Vector3();
  for (const zone of [-1, 0, 0.992, 1, 2, NaN]) {
    const distance = solveTwoBoneIK(root, target, target, 0.4, 0.3, mid, end, zone);
    assert.ok(Number.isFinite(distance));
    assert.ok(Math.abs(root.distanceTo(mid) - 0.4) < 1e-8);
    assert.ok(Math.abs(mid.distanceTo(end) - 0.3) < 1e-8);
  }
});

test('IK rejects non-positive lengths and non-finite inputs', () => {
  const v = new THREE.Vector3();
  assert.throws(() => solveTwoBoneIK(v, v, v, 0, 1, new THREE.Vector3()), RangeError);
  assert.throws(() => solveTwoBoneIK(v, v, v, 1, NaN, new THREE.Vector3()), RangeError);
  assert.throws(() => solveTwoBoneIK(v, new THREE.Vector3(NaN, 0, 0), v, 1, 1, new THREE.Vector3()), RangeError);
});
