import assert from 'node:assert/strict';
import test from 'node:test';
import * as THREE from 'three';
import type { SimulationParams } from '../types';
import { CollisionWorld } from '../world/CollisionWorld';
import { GaitController } from './GaitController';
import { RagdollPhysics } from './RagdollPhysics';
import { StumbleRecoveryController } from './StumbleRecovery';

const BASE_PARAMS: SimulationParams = {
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

test('StumbleRecoveryController plans capture-point catch steps in push direction and settles', () => {
  const world = new CollisionWorld();
  world.addOBB(0, -0.5, 0, 40, 1.0, 40, 0, 0, 0, 'floor', 0.9);

  const stumble = new StumbleRecoveryController();
  const pelvisPos = new THREE.Vector3(0, 0.92, 0);
  const pelvisVel = new THREE.Vector3(-2.6, 0, -0.4); // shoved strongly to the left (-X)
  const lFoot = new THREE.Vector3(-0.14, 0.08, 0);
  const rFoot = new THREE.Vector3(0.14, 0.08, 0);
  const fwd = new THREE.Vector3(0, 0, 1);
  const right = new THREE.Vector3(1, 0, 0);

  stumble.trigger(-1, -0.15, 0.78, pelvisPos, lFoot, rFoot, world, 18.0, pelvisVel, right, 1.0);
  assert.equal(stumble.active, true);
  assert.equal(stumble.leadSide, -1, 'leftward shove should catch with left foot first');

  let sawSwing = false;
  let sawStepSound = false;
  let minTargetX = 0;

  for (let i = 0; i < 90; i++) {
    const dt = 1 / 60;
    pelvisPos.addScaledVector(pelvisVel, dt);
    pelvisVel.multiplyScalar(0.92);
    const frame = stumble.step(dt, world, pelvisPos, pelvisVel, lFoot, rFoot, fwd, right, 18.0, true, 1.0);
    if (!frame.active) break;

    if (frame.left.isSwing || frame.right.isSwing) sawSwing = true;
    if (frame.emitStepSide !== 0) sawStepSound = true;
    minTargetX = Math.min(minTargetX, frame.left.pos.x, frame.right.pos.x);
    assert.ok(frame.chestLeanX > 0, 'counter-lean should oppose leftward shove (+X lag)');
  }

  assert.equal(sawSwing, true, 'should execute airborne swing arcs for catch steps');
  assert.equal(sawStepSound, true, 'should emit footstep impact cue on catch plant');
  assert.ok(minTargetX < -0.32, `catch steps should plant well toward fall direction, got minX=${minTargetX.toFixed(3)}`);
  assert.equal(stumble.active, false, 'should settle cleanly after decelerating');
});

test('StumbleRecoveryController escalates to collapse when catch steps find no ground support', () => {
  const world = new CollisionWorld();
  // Small platform ending at x = 0.25; void beyond x > 0.25
  world.addOBB(-1.5, -0.5, 0, 3.5, 1.0, 4.0, 0, 0, 0, 'floor', 0.9);

  const stumble = new StumbleRecoveryController();
  const pelvisPos = new THREE.Vector3(0.20, 0.92, 0);
  const pelvisVel = new THREE.Vector3(3.4, 0, 0);
  const lFoot = new THREE.Vector3(0.10, 0.08, 0);
  const rFoot = new THREE.Vector3(0.22, 0.08, 0);
  const fwd = new THREE.Vector3(0, 0, 1);
  const right = new THREE.Vector3(1, 0, 0);

  stumble.trigger(1, 0, 0.95, pelvisPos, lFoot, rFoot, world, 18.0, pelvisVel, right, 1.0);

  let collapsed = false;
  for (let i = 0; i < 60; i++) {
    const dt = 1 / 60;
    pelvisPos.addScaledVector(pelvisVel, dt);
    const frame = stumble.step(dt, world, pelvisPos, pelvisVel, lFoot, rFoot, fwd, right, 18.0, true, 1.0);
    if (frame.shouldCollapse) {
      collapsed = true;
      break;
    }
  }

  assert.equal(collapsed, true, 'stepping into unsupported drop twice should escalate to ragdoll collapse');
});

test('Coupled RagdollPhysics + GaitController enters stumble on lateral shove and recovers upright', () => {
  const world = new CollisionWorld();
  world.addOBB(0, -0.5, 0, 40, 1.0, 40, 0, 0, 0, 'floor', 0.9);

  const ragdoll = new RagdollPhysics();
  const gait = new GaitController();
  ragdoll.resetAt(0, 0.02, 0, 0);
  gait.resetAt(ragdoll.lFoot.pos, ragdoll.rFoot.pos, ragdoll.lKnee.pos, ragdoll.rKnee.pos);

  // Settle standing for 10 substeps
  const dt = 1 / 120;
  const zeroMove = new THREE.Vector3(0, 0, 1);
  for (let i = 0; i < 10; i++) {
    const a = ragdoll.updateAnchors(gait.pelvisTwist, gait.shoulderTwist, gait.pelvicList);
    const out = gait.update(
      dt, world, BASE_PARAMS, ragdoll.pelvis.pos, ragdoll.pelvis.vel,
      a.lHip, a.rHip, a.lShoulder, a.rShoulder, a.fwd, a.right,
      zeroMove, 0, 0, true, 0, 0, 0, 0, false, 1.0, i * dt
    );
    ragdoll.applyActiveLocomotionForces(
      dt, BASE_PARAMS.gravity, BASE_PARAMS.stiffness, 0, 0, out,
      gait.left.targetPos, gait.left.footVel, gait.left.kneeTarget, gait.left.kneeVel,
      gait.right.targetPos, gait.right.footVel, gait.right.kneeTarget, gait.right.kneeVel
    );
    ragdoll.integrateAndSolve(dt, BASE_PARAMS.gravity, world, gait.pelvisTwist, gait.shoulderTwist, gait.pelvicList, i * 8);
  }

  // Apply strong lateral shove
  ragdoll.pelvis.vel.set(2.8, 0, -0.6);
  ragdoll.chest.vel.set(3.2, 0, -0.6);
  ragdoll.stumbleTimer = 0.55;
  gait.stumbleRecovery.trigger(
    2.8, -0.6, 0.72, ragdoll.pelvis.pos, ragdoll.lFoot.pos, ragdoll.rFoot.pos,
    world, BASE_PARAMS.gravity, ragdoll.pelvis.vel, ragdoll.anchors.right, 1.0
  );

  let sawStumbleState = false;
  for (let i = 10; i < 200; i++) {
    if (ragdoll.stumbleTimer > 0) ragdoll.stumbleTimer = Math.max(0, ragdoll.stumbleTimer - dt);
    const a = ragdoll.updateAnchors(gait.pelvisTwist, gait.shoulderTwist, gait.pelvicList);
    const out = gait.update(
      dt, world, BASE_PARAMS, ragdoll.pelvis.pos, ragdoll.pelvis.vel,
      a.lHip, a.rHip, a.lShoulder, a.rShoulder, a.fwd, a.right,
      zeroMove, 0, 0, true, 0, 0, 0, 0, false, 1.0, i * dt,
      0, 0, 0, 0, ragdoll.slipDir, ragdoll.stumbleTimer
    );
    if (out.locomotionState === 'stumble') sawStumbleState = true;
    ragdoll.applyActiveLocomotionForces(
      dt, BASE_PARAMS.gravity, BASE_PARAMS.stiffness, 0, 0, out,
      gait.left.targetPos, gait.left.footVel, gait.left.kneeTarget, gait.left.kneeVel,
      gait.right.targetPos, gait.right.footVel, gait.right.kneeTarget, gait.right.kneeVel
    );
    ragdoll.integrateAndSolve(dt, BASE_PARAMS.gravity, world, gait.pelvisTwist, gait.shoulderTwist, gait.pelvicList, i * 8);
  }

  assert.equal(sawStumbleState, true, 'coupled physics should enter stumble locomotion state');
  assert.equal(ragdoll.ragdollMode, false, 'character should catch balance without collapsing');
  assert.ok(ragdoll.pelvis.pos.y > 0.78 && ragdoll.pelvis.pos.y < 1.05, `character should stay upright after recovery, got y=${ragdoll.pelvis.pos.y.toFixed(3)}`);
});

test('lateral catch steps keep both feet on their own side across repeated pushes', () => {
  const world = new CollisionWorld();
  world.addOBB(0, -0.5, 0, 40, 1, 40, 0, 0, 0, 'floor', 0.9);
  for (const yaw of [0, 1.2, -2.5]) for (const sign of [-1, 1]) {
    const right = new THREE.Vector3(Math.cos(yaw), 0, -Math.sin(yaw));
    const fwd = new THREE.Vector3(Math.sin(yaw), 0, Math.cos(yaw));
    const pelvis = new THREE.Vector3(0, 0.92, 0);
    const vel = right.clone().multiplyScalar(2.8 * sign);
    const l = right.clone().multiplyScalar(-0.14).setY(0.08);
    const r = right.clone().multiplyScalar(0.14).setY(0.08);
    const controller = new StumbleRecoveryController();
    controller.trigger(vel.x, vel.z, 0.85, pelvis, l, r, world, 18, vel, right, 1);
    let swings = 0;
    for (let i = 0; i < 120; i++) {
      const frame = controller.step(1/120, world, pelvis, vel, l, r, fwd, right, 18, true, 1);
      if (!frame.active) break;
      l.copy(frame.left.pos);
      r.copy(frame.right.pos);
      if (frame.left.isSwing) swings |= 1;
      if (frame.right.isSwing) swings |= 2;
      assert.ok(l.dot(right) < 0 && r.dot(right) > 0);
    }
    assert.equal(swings, 3);
  }
});

test('catch step shortens before an edge when the second foot would miss', () => {
  function firstPlant(edge: number) {
    const world = new CollisionWorld();
    world.addOBB(0, -0.5, edge - 2, 4, 1, 4, 0, 0, 0, 'floor', 0.9);
    const pelvis = new THREE.Vector3(0, 0.92, 0);
    const vel = new THREE.Vector3(0, 0, 2.6);
    const left = new THREE.Vector3(-0.14, 0.08, 0);
    const right = new THREE.Vector3(0.14, 0.08, 0);
    const axis = new THREE.Vector3(1, 0, 0);
    const fwd = new THREE.Vector3(0, 0, 1);
    const controller = new StumbleRecoveryController();
    controller.trigger(0, 1, 0.8, pelvis, left, right, world, 18, vel, axis, 1);
    for (let i = 0; i < 40; i++) {
      const f = controller.step(1/120, world, pelvis, vel, left, right, fwd, axis, 18, true, 1);
      if (f.right.swingT > 0.94) return f.right.pos.z;
    }
    assert.fail('missing first plant');
  }
  const flat = firstPlant(2);
  const short = firstPlant(0.63);
  assert.ok(flat < 0.63 && flat + 0.19 > 0.63);
  assert.ok(short > 0.25 && short + 0.19 < 0.63);
});
