import test from 'node:test';
import assert from 'node:assert/strict';
import * as THREE from 'three';
import { VerletRope } from './VerletRope';
import { CollisionWorld } from './CollisionWorld';

test('VerletRope preserves total length under gravity with zero stretch drift', () => {
  const rope = new VerletRope(new THREE.Vector3(0, 6, 0), 4.6, 25, 0.032);
  const world = new CollisionWorld();
  world.addOBB(0, -0.5, 0, 40, 1, 40, 0, 0, 0, 'floor', 0.9);

  // Displace tip horizontally and let it swing under gravity
  rope.nodes[rope.nodeCount - 1].pos.x += 2.2;
  for (let step = 0; step < 360; step++) {
    rope.step(1 / 120, 18.0, world);
  }

  let measuredLen = 0;
  for (let i = 0; i < rope.nodeCount - 1; i++) {
    measuredLen += rope.nodes[i].pos.distanceTo(rope.nodes[i + 1].pos);
  }
  assert.ok(Math.abs(measuredLen - rope.totalLength) < 0.03, `Expected inextensible length ~${rope.totalLength}, got ${measuredLen}`);
  assert.ok(rope.nodes[0].pos.distanceTo(rope.anchor) < 1e-6, 'Anchor node must stay pinned');
});

test('VerletRope supports heavy attached rider without stretching beyond attachS', () => {
  const anchor = new THREE.Vector3(0, 6, 0);
  const rope = new VerletRope(anchor, 4.6, 25, 0.032);
  const startPos = new THREE.Vector3(0, 3.2, 0);
  const startVel = new THREE.Vector3(4.0, 0, 0);

  rope.attachRider(2.8, startPos, startVel);
  for (let step = 0; step < 240; step++) {
    rope.step(1 / 120, 18.0);
  }

  const distToAnchor = rope.attachPos.distanceTo(anchor);
  assert.ok(distToAnchor <= rope.attachS + 0.015, `Rider must not stretch rope past attachS (${distToAnchor} <= ${rope.attachS})`);
  assert.ok(rope.getSwingAngleRad() > 0.15, 'Initial tangential velocity must produce real pendulum swing');
});

test('VerletRope swing pumping builds angular amplitude from rest', () => {
  const anchor = new THREE.Vector3(0, 6, 0);
  const rope = new VerletRope(anchor, 4.6, 25, 0.032);
  rope.attachRider(2.6, new THREE.Vector3(0, 3.4, 0), new THREE.Vector3(0, 0, 0));

  let maxAngle = 0;
  for (let step = 0; step < 300; step++) {
    // Pump in +X for 0.6s, then -X for 0.6s
    const dir = step % 144 < 72 ? 1 : -1;
    rope.pumpAccel.set(dir * 7.5, 0, 0);
    rope.step(1 / 120, 18.0);
    maxAngle = Math.max(maxAngle, rope.getSwingAngleRad());
  }

  assert.ok(maxAngle > 0.30, `Expected pumped swing angle > 0.30 rad, got ${maxAngle}`);
});

test('VerletRope closestPoint and samplePoint/Tangent stay consistent', () => {
  const rope = new VerletRope(new THREE.Vector3(10, 5.5, -8), 4.5, 25, 0.032);
  const hit = { s: 0, dist: 0, point: new THREE.Vector3() };
  rope.closestPoint(new THREE.Vector3(10.3, 3.5, -8), hit);

  assert.ok(Math.abs(hit.s - 2.0) < 0.05, `Expected s ≈ 2.0, got ${hit.s}`);
  assert.ok(Math.abs(hit.dist - 0.3) < 0.05, `Expected dist ≈ 0.3, got ${hit.dist}`);

  const tan = rope.sampleTangent(2.0, new THREE.Vector3());
  assert.ok(tan.y < -0.99, `Tangent should point downward along hanging rope, got (${tan.x}, ${tan.y}, ${tan.z})`);
});

test('VerletRope climb and sudden stop remain non-bouncy without vertical radial rebound', () => {
  const anchor = new THREE.Vector3(0, 6, 0);
  const rope = new VerletRope(anchor, 4.6, 25, 0.032);
  rope.attachRider(3.6, new THREE.Vector3(0, 2.4, 0), new THREE.Vector3());

  // Climb smoothly upward for 0.75s
  for (let step = 0; step < 90; step++) {
    rope.attachS = Math.max(0.8, rope.attachS - 1.45 / 120);
    rope.step(1 / 120, 18.0);
  }

  // Stop climbing abruptly and measure radial distance drift and vertical velocity rebound
  const stoppedS = rope.attachS;
  let maxRadialError = 0;
  let maxPostStopVelY = 0;
  let minPostStopVelY = Infinity;

  for (let step = 0; step < 60; step++) {
    rope.step(1 / 120, 18.0);
    const dist = rope.attachPos.distanceTo(anchor);
    maxRadialError = Math.max(maxRadialError, Math.abs(dist - stoppedS));
    if (step >= 4) {
      maxPostStopVelY = Math.max(maxPostStopVelY, Math.abs(rope.attachVel.y));
      minPostStopVelY = Math.min(minPostStopVelY, rope.attachVel.y);
    }
  }

  assert.ok(maxRadialError < 0.01, `Expected negligible radial rope stretch/bounce after climb stop, got ${maxRadialError.toFixed(4)}m`);
  assert.ok(maxPostStopVelY < 0.22, `Expected damped zero-bounce stop without vertical springiness, got |vy|=${maxPostStopVelY.toFixed(4)} m/s (min=${minPostStopVelY.toFixed(4)})`);
});

