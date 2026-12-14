import test from 'node:test';
import assert from 'node:assert/strict';
import * as THREE from 'three';
import { CollisionWorld } from '../world/CollisionWorld';
import {
  createEmptyLedgeProbe,
  createEmptyWallClimbProbe,
  createEmptyWallProbe,
  isClimbableLedgeHeight,
  isClimbableWallHeight,
  probeClimbableLedge,
  probeClimbableWall,
  probeWallContacts,
} from './EnvironmentSensor';

test('isClimbableLedgeHeight separates hip-high ledges from low steps and tall walls', () => {
  assert.equal(isClimbableLedgeHeight(0.18, 1.0), false); // ordinary stair step
  assert.equal(isClimbableLedgeHeight(0.56, 1.0), false);  // below hip height
  assert.equal(isClimbableLedgeHeight(1.05, 1.0), true);  // chest-high platform
  assert.equal(isClimbableLedgeHeight(1.90, 1.0), false); // too tall wall
  assert.equal(isClimbableLedgeHeight(0.60, 0.5), false); // too sloped top
});

test('probeClimbableLedge detects hip-to-chest ledge ahead and rejects tall walls', () => {
  const world = new CollisionWorld();
  world.addOBB(0, -0.5, 0, 20, 1.0, 20, 0, 0, 0, 'floor');
  // 1.0m tall platform at z = -1.5 (front face at z = -0.75)
  world.addOBB(0, 0.50, -1.5, 2.0, 1.0, 1.5, 0, 0, 0, 'stone');
  // 2.4m tall wall at x = 3.0, z = -1.5 (front face at z = -0.9)
  world.addOBB(3.0, 1.2, -1.5, 2.0, 2.4, 1.2, 0, 0, 0, 'stone');

  const out = createEmptyLedgeProbe();
  const moveFwd = new THREE.Vector3(0, 0, -1);

  probeClimbableLedge(world, new THREE.Vector3(0, 0.85, -0.32), moveFwd, 0, out);
  assert.equal(out.found, true);
  assert.ok(Math.abs(out.topY - 1.0) < 0.02);
  assert.ok(out.wallNormal.z > 0.9);

  probeClimbableLedge(world, new THREE.Vector3(3.0, 0.85, -0.45), moveFwd, 0, out);
  assert.equal(out.found, false);
});

test('probeWallContacts detects front and side walls for hand bracing and push-off', () => {
  const world = new CollisionWorld();
  world.addOBB(0, -0.5, 0, 20, 1.0, 20, 0, 0, 0, 'floor');
  // Tall wall right in front at z = -1.0 (face at z = -0.75)
  world.addOBB(0, 1.2, -1.0, 4.0, 2.4, 0.5, 0, 0, 0, 'stone');

  const out = createEmptyWallProbe();
  const chestPos = new THREE.Vector3(0, 1.25, -0.35);
  const fwd = new THREE.Vector3(0, 0, -1);
  const right = new THREE.Vector3(1, 0, 0);
  const moveFwd = new THREE.Vector3(0, 0, -1);

  probeWallContacts(world, chestPos, fwd, right, moveFwd, 1.0, 0, out);
  assert.equal(out.frontBlocked, true);
  assert.ok(out.frontDist < 0.5);
  assert.ok(out.left.active || out.right.active);
  assert.ok(Math.max(out.left.pushStrength, out.right.pushStrength) > 0.3);
});

test('probeClimbableLedge rejects stepped staircases (even untagged steep steps)', () => {
  const world = new CollisionWorld();
  world.addOBB(0, -0.5, 0, 20, 1.0, 20, 0, 0, 0, 'floor');
  // Steep 0.27m x 0.48m stairs tagged 'stone' (untagged) to test purely geometric rejection
  for (let i = 0; i < 6; i++) {
    const h = (i + 1) * 0.27;
    const z = -1.0 - i * 0.48;
    world.addOBB(0, h * 0.5, z, 3.0, h, 0.48, 0, 0, 0, 'stone');
  }

  const out = createEmptyLedgeProbe();
  const moveFwd = new THREE.Vector3(0, 0, -1);

  // Stand right before step 1 (face at z = -0.76) -> step 2 is 0.54m high at z = -1.24 (within 0.76m!)
  probeClimbableLedge(world, new THREE.Vector3(0, 0.85, -0.56), moveFwd, 0, out);
  assert.equal(out.found, false, 'Intermediate steps must never trigger hand mantle climb');
});


test('climb threshold follows standing hip height rather than current crouch',()=>{
  assert.equal(isClimbableLedgeHeight(0.932,1),true);
  assert.equal(isClimbableLedgeHeight(0.90,1),false);
  assert.equal(isClimbableLedgeHeight(0.78,1,0.75,1.1),true);
  assert.equal(isClimbableLedgeHeight(1.0,1,1.1,1.5),false);
});

test('probeClimbableWall detects tall walls with landing top and rejects thin/low/blocked obstacles', () => {
  assert.equal(isClimbableWallHeight(3.0, 1.0), true);
  assert.equal(isClimbableWallHeight(1.1, 1.0), false);
  assert.equal(isClimbableWallHeight(7.0, 1.0), false);

  const world = new CollisionWorld();
  world.addOBB(0, -0.5, 0, 30, 1.0, 30, 0, 0, 0, 'floor');
  // 3.0m climbable wall with deep 2.6m top platform at x = 0, z = -2.0 (front face at z = -0.7)
  world.addOBB(0, 1.5, -2.0, 3.6, 3.0, 2.6, 0, 0, 0, 'stone');
  // Thin 0.5m barrier wall at x = 5.0, z = -1.0 (front face at z = -0.75)
  world.addOBB(5.0, 1.25, -1.0, 3.0, 2.5, 0.5, 0, 0, 0, 'stone');
  // Narrow 0.35m pole at x = -5.0, z = -1.5 (front face at z = -0.75)
  world.addOBB(-5.0, 1.5, -1.5, 0.35, 3.0, 1.5, 0, 0, 0, 'stone');

  const out = createEmptyWallClimbProbe();
  const moveFwd = new THREE.Vector3(0, 0, -1);

  probeClimbableWall(world, new THREE.Vector3(0, 0.9, -0.25), moveFwd, 0, out);
  assert.equal(out.found, true);
  assert.ok(Math.abs(out.topY - 3.0) < 0.02);
  assert.ok(out.wallNormal.z > 0.9);

  probeClimbableWall(world, new THREE.Vector3(5.0, 0.9, -0.30), moveFwd, 0, out);
  assert.equal(out.found, false, 'Thin wall without landing platform must not trigger climb');

  probeClimbableWall(world, new THREE.Vector3(-5.0, 0.9, -0.30), moveFwd, 0, out);
  assert.equal(out.found, false, 'Narrow pole must not trigger climb');
});
