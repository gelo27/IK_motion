import test from 'node:test';
import assert from 'node:assert/strict';
import * as THREE from 'three';
import { CollisionWorld } from './CollisionWorld';

test('CollisionWorld raycast detects flat floor, stair step, and tilted ramp normals', () => {
  const world = new CollisionWorld();
  // Floor top at y=0
  world.addOBB(0, -0.5, 0, 20, 1.0, 20, 0, 0, 0, 'floor');
  // Stair step top at y=0.20 around z=-2
  world.addOBB(0, 0.10, -2, 4, 0.20, 0.6, 0, 0, 0, 'stairs');
  // Tilted ramp around x=5, rotated around X by +0.3 rad
  world.addOBB(5, 0.5, 0, 3, 0.2, 4, 0.3, 0, 0, 'ramp');

  const down = new THREE.Vector3(0, -1, 0);

  const floorHit = world.raycast(new THREE.Vector3(0, 2, 0), down, 5);
  assert.ok(floorHit);
  assert.ok(Math.abs(floorHit.point.y - 0) < 1e-4);
  assert.ok(floorHit.normal.y > 0.999);

  const stairHit = world.raycast(new THREE.Vector3(0, 2, -2), down, 5);
  assert.ok(stairHit);
  assert.ok(Math.abs(stairHit.point.y - 0.20) < 1e-4);
  assert.equal(stairHit.collider.surfaceType, 'stairs');

  const rampHit = world.raycast(new THREE.Vector3(5, 3, 0), down, 5);
  assert.ok(rampHit);
  assert.ok(rampHit.normal.y < 0.97 && rampHit.normal.y > 0.90, `Expected tilted normal.y, got ${rampHit.normal.y}`);
  assert.equal(rampHit.collider.surfaceType, 'ramp');
});

test('CollisionWorld resolveSphere pushes penetrating sphere out of OBB', () => {
  const world = new CollisionWorld();
  world.addOBB(0, -0.5, 0, 10, 1.0, 10, 0, 0, 0, 'floor');

  const pos = new THREE.Vector3(0, 0.04, 0);
  const vel = new THREE.Vector3(0, -2.0, 0);
  const hit = world.resolveSphere(pos, vel, 0.10, 0.2, 0.9);

  assert.equal(hit, true);
  assert.ok(Math.abs(pos.y - 0.10) < 1e-4, `Expected resolved y=0.10, got ${pos.y}`);
  assert.ok(vel.y >= 0, 'Downward velocity should be bounced/zeroed after ground collision');
});

test('CollisionWorld updateOBBTransform, enabled toggle, and removeOBB update raycast hits', () => {
  const world = new CollisionWorld();
  const obb = world.addOBB(0, 0.25, 0, 0.5, 0.5, 0.5, 0, 0, 0, 'wood');
  const down = new THREE.Vector3(0, -1, 0);

  let hit = world.raycast(new THREE.Vector3(0, 2, 0), down, 5);
  assert.ok(hit);
  assert.ok(Math.abs(hit.point.y - 0.5) < 1e-4);

  obb.enabled = false;
  assert.equal(world.raycast(new THREE.Vector3(0, 2, 0), down, 5), null);

  obb.enabled = true;
  world.updateOBBTransform(obb, new THREE.Vector3(3, 1.25, 0), new THREE.Quaternion());
  assert.equal(world.raycast(new THREE.Vector3(0, 2, 0), down, 5), null);

  hit = world.raycast(new THREE.Vector3(3, 3, 0), down, 5);
  assert.ok(hit);
  assert.ok(Math.abs(hit.point.y - 1.5) < 1e-4);

  world.removeOBB(obb);
  assert.equal(world.raycast(new THREE.Vector3(3, 3, 0), down, 5), null);
});

