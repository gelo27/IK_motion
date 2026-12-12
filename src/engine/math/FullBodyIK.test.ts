import test from 'node:test';
import assert from 'node:assert/strict';
import * as THREE from 'three';
import { FullBodyIK, type BodyIKChain } from './FullBodyIK';
import { KNEE_LIMITS } from './ikSolver';

function chain(x: number, targetY: number, weight = 1, priority = 1): BodyIKChain {
  return {
    root: new THREE.Vector3(x, 0, 0),
    mid: new THREE.Vector3(x, -0.4, 0.1),
    end: new THREE.Vector3(x, -0.7, 0),
    target: new THREE.Vector3(x, targetY, 0),
    pole: new THREE.Vector3(0, 0, 1),
    proximalLength: 0.43, distalLength: 0.43,
    limits: KNEE_LIMITS, weight, priority,
  };
}
test('shared root improves unreachable contacts within the translation budget', () => {
  const solver = new FullBodyIK(), offset = new THREE.Vector3();
  const chains = [chain(-0.14, -1), chain(0.14, -1)];
  const error = solver.solve(chains, offset, 4, 0.08);
  assert.ok(offset.y < 0);
  assert.ok(offset.length() <= 0.08 + 1e-9);
  assert.ok(error < 0.1);
  for (const c of chains) {
    assert.ok(Math.abs(c.root.clone().add(offset).distanceTo(c.mid) - 0.43) < 1e-8);
    assert.ok(Math.abs(c.mid.distanceTo(c.end) - 0.43) < 1e-8);
  }
});
test('opposing contacts bias the shared root toward higher priority', () => {
  const solver = new FullBodyIK(), offset = new THREE.Vector3();
  solver.solve([chain(-0.14, -1, 1, 4), chain(0.14, 1, 1, 1)], offset);
  assert.ok(offset.y < 0);
});
test('disabled chains remain unchanged and zero budget fixes the root', () => {
  const solver = new FullBodyIK(), offset = new THREE.Vector3(1, 1, 1);
  const disabled = chain(0, -2, 0);
  const before = disabled.end.clone();
  solver.solve([disabled, chain(1, -2)], offset, 4, 0);
  assert.equal(offset.length(), 0);
  assert.ok(disabled.end.equals(before));
});
