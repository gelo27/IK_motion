import assert from 'node:assert/strict';
import test from 'node:test';
import * as THREE from 'three';
import { CollisionWorld } from '../world/CollisionWorld';
import type { SimulationParams } from '../types';
import { GaitController } from './GaitController';
import { MomentumPivotController } from './MomentumPivot';

const TEST_PARAMS: SimulationParams = {
  characterHeight: 1.8,
  legRatio: 1,
  armRatio: 1,
  walkSpeed: 3.4,
  stepHeight: 0.22,
  stiffness: 1.0,
  gravity: 18.0,
  ikFootLock: true,
  showIkDebug: false,
  quality: 'auto',
  soundEnabled: false,
  sweeperEnabled: false,
  runStyle: 'athletic',
  dynamicRunLean: 47,
};

test('MomentumPivotController triggers on 180-deg sprint reversal, skids before reversing, and finishes cleanly', () => {
  const piv = new MomentumPivotController();

  // Does not trigger on gentle turn or slow speed
  assert.equal(piv.tryTrigger(0, 1.5, 0, -1, 1, 0, true), false);
  assert.equal(piv.tryTrigger(0, 5.2, 0.3, 0.95, 1, 0, true), false);

  // Triggers on sharp sprint reversal (+Z -> -Z)
  assert.equal(piv.tryTrigger(0, 5.4, 0.1, -1, 1, 0, true), true);
  assert.equal(piv.state.active, true);

  let sawSkidCarry = false;
  let sawDriveOut = false;
  let sawSkidStep = false;
  let sawDriveStep = false;
  let maxDrop = 0;

  for (let i = 0; i < 45; i++) {
    const f = piv.step(1 / 60, 5.4, 0.1, -1, 1, true);
    if (!f.active) break;
    if (f.t < 0.30 && f.desiredVz > 0.5) sawSkidCarry = true;
    if (f.t > 0.65 && f.desiredVz < -1.0) sawDriveOut = true;
    if (f.emitSkidStep) sawSkidStep = true;
    if (f.emitDriveStep) sawDriveStep = true;
    maxDrop = Math.max(maxDrop, f.pelvisDrop);
  }

  assert.equal(sawSkidCarry, true, 'should carry initial momentum forward during braking skid phase');
  assert.equal(sawDriveOut, true, 'should accelerate cleanly into new exit direction');
  assert.equal(sawSkidStep, true, 'should emit braking skid step cue');
  assert.equal(sawDriveStep, true, 'should emit drive-out step cue');
  assert.ok(maxDrop > 0.06, 'should dip pelvis during pivot compression');
  assert.equal(piv.state.active, false, 'pivot should finish within duration');
  assert.ok(piv.state.cooldown > 0, 'cooldown should prevent immediate re-trigger');
});

test('GaitController emits pivot_turn with grounded IK feet and banks torso on high-speed curved turns', () => {
  const world = new CollisionWorld();
  world.addOBB(0, -0.5, 0, 40, 1.0, 40, 0, 0, 0, 'floor');

  const gait = new GaitController();
  const pelvis = new THREE.Vector3(0, 0.93, 0);
  const pelvisVel = new THREE.Vector3(0, 0, 5.0);
  const lHip = new THREE.Vector3(-0.135, 0.93, 0);
  const rHip = new THREE.Vector3(0.135, 0.93, 0);
  const lShoulder = new THREE.Vector3(-0.215, 1.33, 0);
  const rShoulder = new THREE.Vector3(0.215, 1.33, 0);
  const fwd = new THREE.Vector3(0, 0, 1);
  const right = new THREE.Vector3(-1, 0, 0);
  const moveDir = new THREE.Vector3(0, 0, -1);

  gait.resetAt(
    new THREE.Vector3(-0.14, 0.08, 0),
    new THREE.Vector3(0.14, 0.08, 0),
    new THREE.Vector3(-0.14, 0.5, 0.04),
    new THREE.Vector3(0.14, 0.5, 0.04)
  );

  // Trigger pivot turn directly as SimulationEngine does
  assert.equal(gait.momentumPivot.tryTrigger(0, 5.0, 0, -1, 1, 0, true, 1), true);
  let sawPivotState = false;
  for (let i = 0; i < 15; i++) {
    const pf = gait.momentumPivot.step(1 / 60, 5.0, 0, -1, 1, true);
    pelvisVel.set(pf.desiredVx, 0, pf.desiredVz);
    const out = gait.update(
      1 / 60,
      world,
      TEST_PARAMS,
      pelvis,
      pelvisVel,
      lHip,
      rHip,
      lShoulder,
      rShoulder,
      fwd,
      right,
      moveDir,
      1,
      2.5,
      true,
      0,
      0,
      0,
      0,
      false,
      1,
      i * (1 / 60)
    );
    if (out.locomotionState === 'pivot_turn') sawPivotState = true;
    assert.ok(Number.isFinite(gait.left.targetPos.y) && gait.left.targetPos.y >= 0.06);
    assert.ok(Number.isFinite(gait.right.targetPos.y) && gait.right.targetPos.y >= 0.06);
  }
  assert.equal(sawPivotState, true);

  // Test dynamic turn banking when sprinting along a curve
  gait.momentumPivot.reset();
  pelvisVel.set(0, 0, 5.5);
  moveDir.set(0, 0, 1);
  let bankedRightLat = 0;
  for (let i = 0; i < 12; i++) {
    const out = gait.update(
      1 / 60,
      world,
      TEST_PARAMS,
      pelvis,
      pelvisVel,
      lHip,
      rHip,
      lShoulder,
      rShoulder,
      fwd,
      right,
      moveDir,
      1,
      5.0,
      true,
      0,
      0,
      0,
      0,
      false,
      1,
      i * (1 / 60)
    );
    bankedRightLat = out.chestOffset.dot(right);
  }
  assert.ok(bankedRightLat > 0.09, `Expected strong inward banking (>0.09m), got ${bankedRightLat}`);

  // Test hard_stop state when releasing controls while still moving fast
  const stopOut = gait.update(
    1 / 60,
    world,
    TEST_PARAMS,
    pelvis,
    new THREE.Vector3(0, 0, 2.2),
    lHip,
    rHip,
    lShoulder,
    rShoulder,
    fwd,
    right,
    new THREE.Vector3(0, 0, 0),
    0,
    0,
    true,
    0,
    0,
    0,
    0,
    false,
    1,
    1.0
  );
  assert.equal(stopOut.locomotionState, 'hard_stop');
});

test('GaitController emits start_move, stop, turn_in_place, and inertial accel/brake pitch', () => {
  const world = new CollisionWorld();
  world.addOBB(0, -0.5, 0, 40, 1.0, 40, 0, 0, 0, 'floor');

  const gait = new GaitController();
  const pelvis = new THREE.Vector3(0, 0.93, 0);
  const lHip = new THREE.Vector3(-0.135, 0.93, 0);
  const rHip = new THREE.Vector3(0.135, 0.93, 0);
  const lShoulder = new THREE.Vector3(-0.215, 1.33, 0);
  const rShoulder = new THREE.Vector3(0.215, 1.33, 0);
  const fwd = new THREE.Vector3(0, 0, 1);
  const right = new THREE.Vector3(-1, 0, 0);

  gait.resetAt(
    new THREE.Vector3(-0.14, 0.08, 0),
    new THREE.Vector3(0.14, 0.08, 0),
    new THREE.Vector3(-0.14, 0.5, 0.04),
    new THREE.Vector3(0.14, 0.5, 0.04)
  );

  // Idle -> turn in place
  const turnOut = gait.update(
    1 / 60, world, TEST_PARAMS, pelvis, new THREE.Vector3(0, 0, 0.05),
    lHip, rHip, lShoulder, rShoulder, fwd, right, new THREE.Vector3(0, 0, 1),
    0, 1.4, true, 0, 0, 0, 0, false, 1, 0.1
  );
  assert.equal(turnOut.locomotionState, 'turn_in_place');

  // Sudden push-off acceleration -> start_move + forward pitch lean
  let sawStartMove = false;
  let maxStartLean = 0;
  for (let i = 1; i <= 10; i++) {
    const out = gait.update(
      1 / 60, world, TEST_PARAMS, pelvis, new THREE.Vector3(0, 0, i * 0.09),
      lHip, rHip, lShoulder, rShoulder, fwd, right, new THREE.Vector3(0, 0, 1),
      1, 0, true, 0, 0, 0, 0, false, 1, 0.1 + i / 60
    );
    if (out.locomotionState === 'start_move') sawStartMove = true;
    maxStartLean = Math.max(maxStartLean, out.chestOffset.z);
  }
  assert.equal(sawStartMove, true);
  assert.ok(maxStartLean > 0.04, `Expected forward start lean, got ${maxStartLean}`);

  // Gentle walk stop -> stop state
  const stopOut = gait.update(
    1 / 60, world, TEST_PARAMS, pelvis, new THREE.Vector3(0, 0, 0.8),
    lHip, rHip, lShoulder, rShoulder, fwd, right, new THREE.Vector3(0, 0, 0),
    0, 0, true, 0, 0, 0, 0, false, 1, 0.5
  );
  assert.equal(stopOut.locomotionState, 'stop');
});


test('running right-angle cut uses short braking, leads right, and does not launch after release', () => {
  const piv = new MomentumPivotController();
  assert.equal(piv.tryTrigger(0, 5.4, 1, 0, 1, 0, true), true);
  assert.equal(piv.state.turnSign, 1);
  assert.equal(piv.state.plantSide, -1);
  const dt = 1 / 120;
  let carried = 0;
  let sawBrake = false;
  for (let i = 0; i < 80; i++) {
    const inputHeld = i < 10;
    const f = piv.step(dt, inputHeld ? 5.4 : 0, 1, 0, inputHeld ? 1 : 0, true);
    if (!f.active) break;
    carried += Math.max(0, f.desiredVz) * dt;
    if (f.t >= 0.42) sawBrake ||= f.desiredVz < 0.2;
    assert.ok(f.targetYaw >= -1e-6, 'yaw must take the requested right turn');
    assert.ok(f.desiredVx < 1e-6, 'released input must not produce a drive step');
  }
  assert.ok(sawBrake);
  assert.ok(carried < 0.46, `braking command carried ${carried.toFixed(3)}m`);
});

test('outside foot holds a fixed ground plant while hips move through a pivot', () => {
  const world = new CollisionWorld();
  world.addOBB(0, -0.5, 0, 20, 1, 20, 0, 0, 0, 'floor');
  const gait = new GaitController();
  const left = new THREE.Vector3(-0.14, 0.08, 0), right = new THREE.Vector3(0.14, 0.08, 0);
  gait.resetAt(left, right, left.clone().setY(0.50), right.clone().setY(0.50));
  assert.ok(gait.momentumPivot.tryTrigger(0, 5, 0, -1, 1, 0, true));
  const dt = 1 / 120;
  let spot: THREE.Vector3 | undefined;
  for (let frame = 0; frame < 35; frame++) {
    const f = gait.momentumPivot.step(dt, 5, 0, -1, 1, true);
    const pelvis = new THREE.Vector3(0, 0.9, frame * 0.008);
    gait.update(dt, world, TEST_PARAMS, pelvis, new THREE.Vector3(f.desiredVx, 0, f.desiredVz),
      pelvis.clone().add(new THREE.Vector3(-0.14, 0, 0)),
      pelvis.clone().add(new THREE.Vector3(0.14, 0, 0)),
      pelvis.clone().add(new THREE.Vector3(-0.21, 0.4, 0)),
      pelvis.clone().add(new THREE.Vector3(0.21, 0.4, 0)),
      new THREE.Vector3(0, 0, 1), new THREE.Vector3(1, 0, 0),
      new THREE.Vector3(0, 0, -1), 1, 0, true, 0, 0, 0, 0, false, 1, frame * dt);
    if (f.t < 0.24 || f.t > 0.66) continue;
    const support = gait.momentumPivot.state.plantSide < 0 ? gait.left : gait.right;
    assert.ok(support.locked);
    spot ??= support.plantedPos.clone();
    assert.ok(spot.distanceTo(support.plantedPos) < 1e-6, 'support foot slid with the hips');
  }
  assert.ok(spot, 'expected to sample the support interval');
});
