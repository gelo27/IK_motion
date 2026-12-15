import test from 'node:test';
import assert from 'node:assert/strict';
import * as THREE from 'three';
import { DEFAULT_ANTHROPOMETRY } from './BiomechanicsConfig';
import { RopeLocomotion } from './RopeLocomotion';
import { VerletRope } from '../world/VerletRope';
import { CollisionWorld } from '../world/CollisionWorld';
import { RagdollPhysics } from './RagdollPhysics';
import { GaitController } from './GaitController';
import type { SimulationParams } from '../types';

test('RopeLocomotion engages nearby rope, climbs hand-over-hand upward, and respects top clamp', () => {
  const rope = new VerletRope(new THREE.Vector3(0, 5.4, 0), 4.6, 25, 0.036);
  const world = new CollisionWorld();
  world.addOBB(0, -0.5, 0, 40, 1, 40, 0, 0, 0, 'floor', 0.9);
  const loco = new RopeLocomotion();

  const pelvis = new THREE.Vector3(0, 0.95, 0.35);
  const chest = new THREE.Vector3(0, 1.35, 0.35);
  const lHand = new THREE.Vector3(-0.2, 1.1, 0.35);
  const rHand = new THREE.Vector3(0.2, 1.1, 0.35);
  const vel = new THREE.Vector3(0, 0, -1.8);
  const moveDir = new THREE.Vector3(0, 0, -1);

  const grabbed = loco.tryEngage(rope, pelvis, vel, chest, lHand, rHand, true, false, 1.0, moveDir, 1.0, Math.PI);
  assert.equal(grabbed, true);
  assert.equal(loco.active, true);

  const startS = rope.attachS;
  const zeroDir = new THREE.Vector3();
  let strokeCount = 0;

  for (let i = 0; i < 180; i++) {
    const res = loco.update(1 / 120, rope, world, DEFAULT_ANTHROPOMETRY, vel, 1.0, zeroDir, 0, 18.0, i / 120);
    if (res.climbStrokeSound) strokeCount++;
    assert.equal(res.dismounted, false);
  }

  assert.ok(rope.attachS < startS - 1.2, `Expected upward climb reducing attachS (${rope.attachS} < ${startS - 1.2})`);
  assert.ok(strokeCount >= 2, `Expected alternating hand strokes during climb, got ${strokeCount}`);
  assert.ok(rope.attachS >= 0.78, 'Must stay clamped safely below top anchor');
});

test('RopeLocomotion swings realistically and jumpOff inherits tangential velocity + kicks rope', () => {
  const rope = new VerletRope(new THREE.Vector3(0, 5.4, 0), 4.6, 25, 0.036);
  const world = new CollisionWorld();
  world.addOBB(0, -0.5, 0, 40, 1, 40, 0, 0, 0, 'floor', 0.9);
  const loco = new RopeLocomotion();

  const pelvis = new THREE.Vector3(0, 2.2, 0.25);
  const chest = new THREE.Vector3(0, 2.6, 0.25);
  const vel = new THREE.Vector3(0, 0, 0);
  const moveDir = new THREE.Vector3(0, 0, -1);

  assert.equal(loco.tryEngage(rope, pelvis, vel, chest, chest, chest, false, false, 1.0, moveDir, 1.0, Math.PI), true);

  // Pump swing toward -Z, then reverse to +Z so we pass fast through the bottom
  const swingDir = new THREE.Vector3(0, 0, -1);
  for (let i = 0; i < 90; i++) {
    loco.update(1 / 120, rope, world, DEFAULT_ANTHROPOMETRY, vel, 0, swingDir, 1.0, 18.0, i / 120);
  }
  swingDir.set(0, 0, 1);
  for (let i = 90; i < 150; i++) {
    loco.update(1 / 120, rope, world, DEFAULT_ANTHROPOMETRY, vel, 0, swingDir, 1.0, 18.0, i / 120);
  }

  assert.ok(rope.attachVel.z > 1.0, `Expected forward swing velocity along +Z, got ${rope.attachVel.z}`);

  const launchVel = new THREE.Vector3();
  loco.jumpOff(rope, swingDir, 1.0, launchVel, 1 / 120);

  assert.equal(loco.active, false);
  assert.equal(rope.attached, false);
  assert.ok(launchVel.z > 2.5, `Expected inherited tangential + push launch velocity, got ${launchVel.z}`);
  assert.ok(launchVel.y >= 4.8, `Expected upward jump boost, got ${launchVel.y}`);
});

test('RopeLocomotion dismounts cleanly when climbing down to the floor', () => {
  const rope = new VerletRope(new THREE.Vector3(0, 5.4, 0), 4.6, 25, 0.036);
  const world = new CollisionWorld();
  world.addOBB(0, -0.5, 0, 40, 1, 40, 0, 0, 0, 'floor', 0.9);
  const loco = new RopeLocomotion();

  const pelvis = new THREE.Vector3(0, 0.95, 0.25);
  const chest = new THREE.Vector3(0, 1.35, 0.25);
  loco.tryEngage(rope, pelvis, new THREE.Vector3(), chest, chest, chest, true, false, 1.0, new THREE.Vector3(0, 0, -1), 1.0, Math.PI);

  let dismounted = false;
  for (let i = 0; i < 120; i++) {
    const res = loco.update(1 / 120, rope, world, DEFAULT_ANTHROPOMETRY, new THREE.Vector3(), -1.0, new THREE.Vector3(), 0, 18.0, i / 120);
    if (res.dismounted) {
      dismounted = true;
      break;
    }
  }

  assert.equal(dismounted, true);
  assert.equal(loco.active, false);
  assert.equal(rope.attached, false);
});

test('RopeLocomotion descends via controlled overhead friction slide rather than inverted climbing', () => {
  const rope = new VerletRope(new THREE.Vector3(0, 5.4, 0), 4.6, 25, 0.036);
  const world = new CollisionWorld();
  world.addOBB(0, -0.5, 0, 40, 1, 40, 0, 0, 0, 'floor', 0.9);
  const loco = new RopeLocomotion();

  const pelvis = new THREE.Vector3(0, 3.2, 0.25);
  const chest = new THREE.Vector3(0, 3.6, 0.25);
  assert.equal(
    loco.tryEngage(rope, pelvis, new THREE.Vector3(), chest, chest, chest, false, false, 1.0, new THREE.Vector3(0, 0, -1), 1.0, Math.PI),
    true
  );

  for (let i = 0; i < 60; i++) {
    const res = loco.update(1 / 120, rope, world, DEFAULT_ANTHROPOMETRY, new THREE.Vector3(), -1.0, new THREE.Vector3(), 0, 18.0, i / 120);
    assert.equal(res.dismounted, false);
    assert.equal(loco.pose.isClimbing, false);
    assert.equal(loco.pose.isDescending, true);
    assert.equal(rope.footGripActive, true);
    const chestY = loco.pose.targetPelvisPos.y + loco.pose.chestOffset.y;
    assert.ok(loco.pose.lHandTarget.y > chestY + 0.12, 'Left hand must stay overhead while descending');
    assert.ok(loco.pose.rHandTarget.y > chestY + 0.12, 'Right hand must stay overhead while descending');
    const ropeAtFoot = rope.samplePoint(rope.footGripS, new THREE.Vector3());
    assert.ok(loco.pose.lFootTarget.distanceTo(ropeAtFoot) < 0.18, 'Left foot must clamp onto rope');
    assert.ok(loco.pose.rFootTarget.distanceTo(ropeAtFoot) < 0.18, 'Right foot must clamp onto rope');
  }
});

test('RopeLocomotion requires rhythmic phase pumping for large arcs rather than static 1G thrust', () => {
  const world = new CollisionWorld();
  world.addOBB(0, -0.5, 0, 40, 1, 40, 0, 0, 0, 'floor', 0.9);

  // Case A: static one-way push for 2.0s stays modest (no instant 60 deg rocket push)
  const ropeStatic = new VerletRope(new THREE.Vector3(0, 5.4, 0), 4.8, 25, 0.036);
  const locoStatic = new RopeLocomotion();
  const pelvis = new THREE.Vector3(0, 2.4, 0.25);
  const chest = new THREE.Vector3(0, 2.8, 0.25);
  locoStatic.tryEngage(ropeStatic, pelvis, new THREE.Vector3(), chest, chest, chest, false, false, 1.0, new THREE.Vector3(0, 0, -1), 1.0, Math.PI);

  let maxStaticAngle = 0;
  const staticDir = new THREE.Vector3(1, 0, 0);
  for (let i = 0; i < 240; i++) {
    locoStatic.update(1 / 120, ropeStatic, world, DEFAULT_ANTHROPOMETRY, new THREE.Vector3(), 0, staticDir, 1.0, 18.0, i / 120);
    maxStaticAngle = Math.max(maxStaticAngle, ropeStatic.getSwingAngleRad());
  }

  // Case B: rhythmic in-phase pumping (pushing with current velocity) builds noticeably larger arc
  const ropePump = new VerletRope(new THREE.Vector3(0, 5.4, 0), 4.8, 25, 0.036);
  const locoPump = new RopeLocomotion();
  locoPump.tryEngage(ropePump, pelvis, new THREE.Vector3(), chest, chest, chest, false, false, 1.0, new THREE.Vector3(0, 0, -1), 1.0, Math.PI);

  let maxPumpAngle = 0;
  const pumpDir = new THREE.Vector3(1, 0, 0);
  for (let i = 0; i < 360; i++) {
    if (i > 40) {
      pumpDir.set(ropePump.attachVel.x >= 0 ? 1 : -1, 0, 0);
    }
    locoPump.update(1 / 120, ropePump, world, DEFAULT_ANTHROPOMETRY, new THREE.Vector3(), 0, pumpDir, 1.0, 18.0, i / 120);
    maxPumpAngle = Math.max(maxPumpAngle, ropePump.getSwingAngleRad());
  }

  assert.ok(maxStaticAngle < 0.42, `Static hold should not rocket out past 24 deg, got ${maxStaticAngle}`);
  assert.ok(maxPumpAngle > maxStaticAngle + 0.16, `Rhythmic resonant pumping (${maxPumpAngle}) must outperform static hold (${maxStaticAngle})`);
});

test('Coupled RagdollPhysics + RopeLocomotion settles cleanly after climbing upward and stopping without bungee rebound', () => {
  const rope = new VerletRope(new THREE.Vector3(0, 5.8, 0), 5.0, 25, 0.036);
  const world = new CollisionWorld();
  world.addOBB(0, -0.5, 0, 40, 1, 40, 0, 0, 0, 'floor', 0.9);
  const ragdoll = new RagdollPhysics();
  const gait = new GaitController();
  const loco = new RopeLocomotion();

  ragdoll.resetAt(0, 0.02, 0.25, Math.PI);
  gait.resetAt(ragdoll.lFoot.pos, ragdoll.rFoot.pos, ragdoll.lKnee.pos, ragdoll.rKnee.pos);

  const params: SimulationParams = {
    walkSpeed: 3.4,
    stepHeight: 0.22,
    stiffness: 1.0,
    gravity: 18.0,
    ikFootLock: true,
    showIkDebug: false,
    quality: 'auto',
    soundEnabled: false,
    sweeperEnabled: false,
  };

  const dt = 1 / 120;
  const moveDir = new THREE.Vector3(0, 0, -1);
  const grabbed = loco.tryEngage(
    rope,
    ragdoll.pelvis.pos,
    ragdoll.pelvis.vel,
    ragdoll.chest.pos,
    ragdoll.lHand.pos,
    ragdoll.rHand.pos,
    true,
    false,
    1.0,
    moveDir,
    1.0,
    Math.PI
  );
  assert.equal(grabbed, true);

  // Climb upward for 1.0s then stop abruptly for 0.8s
  let maxSettledVelY = 0;
  let minSettledPelvisY = Infinity;
  let maxSettledPelvisY = -Infinity;

  for (let step = 0; step < 216; step++) {
    const climbing = step < 120;
    const vertIn = climbing ? 1.0 : 0;
    const terrainProbe = gait.probeTerrain(world, ragdoll.pelvis.pos, moveDir, false);
    const res = loco.update(dt, rope, world, ragdoll.anthropometry, ragdoll.pelvis.vel, vertIn, new THREE.Vector3(), 0, params.gravity, step * dt);
    assert.equal(res.dismounted, false);

    const gaitOut = gait.applyRopePose(loco.pose, terrainProbe, dt);

    ragdoll.applyActiveLocomotionForces(
      dt,
      params.gravity,
      params.stiffness,
      0,
      0,
      gaitOut,
      gait.left.targetPos,
      gait.left.footVel,
      gait.left.kneeTarget,
      gait.left.kneeVel,
      gait.right.targetPos,
      gait.right.footVel,
      gait.right.kneeTarget,
      gait.right.kneeVel
    );
    ragdoll.integrateAndSolve(dt, params.gravity, world, gait.pelvisTwist, gait.shoulderTwist, gait.pelvicList, step * 8, undefined, true, true);

    if (step >= 145) {
      maxSettledVelY = Math.max(maxSettledVelY, Math.abs(ragdoll.pelvis.vel.y));
      minSettledPelvisY = Math.min(minSettledPelvisY, ragdoll.pelvis.pos.y);
      maxSettledPelvisY = Math.max(maxSettledPelvisY, ragdoll.pelvis.pos.y);
    }
  }

  const verticalOscillation = maxSettledPelvisY - minSettledPelvisY;
  assert.ok(maxSettledVelY < 0.35, `Expected damped pelvis vertical speed after stopping climb, got ${maxSettledVelY.toFixed(3)} m/s`);
  assert.ok(verticalOscillation < 0.035, `Expected minimal bungee oscillation on stop (<0.035m), got ${verticalOscillation.toFixed(4)}m`);
});

