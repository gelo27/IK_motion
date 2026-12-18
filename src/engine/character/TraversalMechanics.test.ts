import test from 'node:test';
import assert from 'node:assert/strict';
import * as THREE from 'three';
import { CollisionWorld } from '../world/CollisionWorld';
import { GaitController } from './GaitController';
import { RagdollPhysics } from './RagdollPhysics';
import {
  probeBeamBalance,
  probeDuckUnder,
  probeLedgeCatch,
  probeSeatableSurface,
  probeWallLean,
} from './EnvironmentSensor';
import { DEFAULT_ANTHROPOMETRY } from './BiomechanicsConfig';
import { canAdvanceLandingRoll } from './TraversalMechanics';
import type { LedgeProbeResult } from './EnvironmentSensor';
import type { SimulationParams } from '../types';

const BASE_PARAMS: SimulationParams = {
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

test('Environment probes detect beam_balance, duck_under, wall_lean, seat, and ledge_catch', () => {
  const world = new CollisionWorld();
  world.addOBB(0, -0.5, 0, 40, 1.0, 40, 0, 0, 0, 'floor', 0.9);

  // Narrow elevated beam (0.56m wide, 0.72m topY)
  world.addOBB(6.0, 0.61, 0, 0.56, 0.22, 6.0, 0, 0, 0, 'wood', 0.9);
  const beamOut = { onBeam: false, centerOffset: 0, beamWidth: 0, floorY: 0 };
  probeBeamBalance(world, new THREE.Vector3(6.08, 1.65, 0), new THREE.Vector3(1, 0, 0), 0.72, 1.0, beamOut);
  assert.equal(beamOut.onBeam, true);
  assert.ok(beamOut.centerOffset > 0.05);

  // Overhead beam at 1.44m bottom height -> triggers duck_under without crouch toggle
  world.addOBB(-6.0, 1.56, 2.0, 2.6, 0.24, 1.2, 0, 0, 0, 'wood', 0.9);
  const duckOut = { shouldDuck: false, clearance: Infinity };
  probeDuckUnder(world, new THREE.Vector3(-6.0, 0.93, 1.15), new THREE.Vector3(0, 0, 1), 0, 1.80, 0.93, duckOut);
  assert.equal(duckOut.shouldDuck, true);
  assert.ok(duckOut.clearance > 1.3 && duckOut.clearance < 1.55);

  // Vertical wall right beside idle character -> wall_lean
  world.addOBB(10.55, 1.4, 0, 0.4, 2.8, 4.0, 0, 0, 0, 'stone', 0.9);
  const leanOut = { found: false, wallPoint: new THREE.Vector3(), wallNormal: new THREE.Vector3(), dist: 99, side: 0 as const };
  probeWallLean(
    world,
    new THREE.Vector3(10.0, 1.32, 0),
    new THREE.Vector3(0, 0, 1),
    new THREE.Vector3(1, 0, 0),
    0,
    1.0,
    leanOut
  );
  assert.equal(leanOut.found, true);
  assert.equal(leanOut.side, 1);

  // Seatable bench behind character (0.45m high)
  world.addOBB(0, 0.225, -4.0, 1.4, 0.45, 0.46, 0, 0, 0, 'wood', 0.9);
  const seatOut = { found: false, seatPoint: new THREE.Vector3(), seatNormal: new THREE.Vector3(), seatY: 0, floorY: 0, dist: 99 };
  probeSeatableSurface(
    world,
    new THREE.Vector3(0, 0.93, -3.45),
    new THREE.Vector3(0, 0, 1),
    new THREE.Vector3(1, 0, 0),
    0,
    1.0,
    seatOut
  );
  assert.equal(seatOut.found, true);
  assert.ok(Math.abs(seatOut.seatY - 0.45) < 0.05);

  // High catchable ledge lip (1.76m topY) while airborne
  world.addOBB(0, 0.88, 10.0, 2.8, 1.76, 1.2, 0, 0, 0, 'stone', 0.9);
  const ledgeOut: LedgeProbeResult = {
    found: false,
    wallNormal: new THREE.Vector3(),
    ledgeLip: new THREE.Vector3(),
    topY: 0,
    heightDelta: 0,
    dist: 99,
  };
  probeLedgeCatch(
    world,
    new THREE.Vector3(0, 1.18, 8.98),
    new THREE.Vector3(0, 1.58, 8.98),
    new THREE.Vector3(0, 0, 1),
    new THREE.Vector3(0, 0, 1),
    1.80,
    0.54,
    ledgeOut
  );
  assert.equal(ledgeOut.found, true);
  assert.ok(Math.abs(ledgeOut.topY - 1.76) < 0.05);
});

test('GaitController drives vault, ledge hang/shimmy/drop, sit/stand_up, push, pull, heavy_lift, duck_under, beam_balance, wall_lean, and wall_slide', () => {
  const world = new CollisionWorld();
  world.addOBB(0, -0.5, 0, 80, 1.0, 80, 0, 0, 0, 'floor', 0.9);
  // Thin 0.95m waist rail for vault
  world.addOBB(0, 0.475, 0.55, 2.6, 0.95, 0.22, 0, 0, 0, 'wood', 0.9);
  // Bench for sit / stand_up
  world.addOBB(12, 0.225, 0, 1.4, 0.45, 0.46, 0, 0, 0, 'wood', 0.9);
  // Overhead beam for duck_under
  world.addOBB(-12, 1.56, 0.8, 2.6, 0.24, 1.2, 0, 0, 0, 'wood', 0.9);
  // Beam for beam_balance
  world.addOBB(18, 0.61, 0, 0.56, 0.22, 6.0, 0, 0, 0, 'wood', 0.9);
  // Wall for wall_lean & wall_slide
  world.addOBB(24.5, 1.5, 0, 0.5, 3.0, 6.0, 0, 0, 0, 'stone', 0.9);
  // High ledge for airborne ledge_catch
  world.addOBB(-18, 0.88, 1.0, 2.8, 1.76, 1.2, 0, 0, 0, 'stone', 0.9);

  const dt = 1 / 120;
  const ragdoll = new RagdollPhysics();
  const gait = new GaitController();

  // 1. Vault over 0.95m fence
  ragdoll.resetAt(0, 0.02, 0, 0);
  gait.resetAt(ragdoll.lFoot.pos, ragdoll.rFoot.pos, ragdoll.lKnee.pos, ragdoll.rKnee.pos);
  ragdoll.pelvis.vel.set(0, 0, 2.8);
  let sawVault = false;
  for (let i = 0; i < 40; i++) {
    const anchors = ragdoll.updateAnchors(gait.pelvisTwist, gait.shoulderTwist, gait.pelvicList);
    const out = gait.update(
      dt, world, BASE_PARAMS, ragdoll.pelvis.pos, ragdoll.pelvis.vel,
      anchors.lHip, anchors.rHip, anchors.lShoulder, anchors.rShoulder,
      anchors.fwd, anchors.right, new THREE.Vector3(0, 0, 1), 1.0, 0, true, 0, 0, 0, 0, false, 1.0, i * dt
    );
    if (out.locomotionState === 'vault') sawVault = true;
    ragdoll.pelvis.pos.z += 2.8 * dt;
  }
  assert.equal(sawVault, true);

  // 2. Sit -> stand_up on bench at x = 12
  ragdoll.resetAt(12, 0.02, 0.55, 0);
  gait.resetAt(ragdoll.lFoot.pos, ragdoll.rFoot.pos, ragdoll.lKnee.pos, ragdoll.rKnee.pos);
  let anchors = ragdoll.updateAnchors(0, 0, 0);
  gait.update(
    dt, world, BASE_PARAMS, ragdoll.pelvis.pos, ragdoll.pelvis.vel,
    anchors.lHip, anchors.rHip, anchors.lShoulder, anchors.rShoulder,
    anchors.fwd, anchors.right, new THREE.Vector3(0, 0, 1), 0, 0, true, 0, 0, 0, 0, false, 1.0, 0
  );
  assert.equal(gait.seatProbe.found, true);
  assert.equal(gait.toggleSit(world, ragdoll.pelvis.pos, anchors.fwd, anchors.right, 0), true);
  let outSit = gait.update(
    dt, world, BASE_PARAMS, ragdoll.pelvis.pos, ragdoll.pelvis.vel,
    anchors.lHip, anchors.rHip, anchors.lShoulder, anchors.rShoulder,
    anchors.fwd, anchors.right, new THREE.Vector3(0, 0, 1), 0, 0, true, 0, 0, 0, 0, false, 1.0, dt
  );
  assert.equal(outSit.locomotionState, 'sit');
  assert.equal(gait.toggleSit(world, ragdoll.pelvis.pos, anchors.fwd, anchors.right, 0), false);
  outSit = gait.update(
    dt, world, BASE_PARAMS, ragdoll.pelvis.pos, ragdoll.pelvis.vel,
    anchors.lHip, anchors.rHip, anchors.lShoulder, anchors.rShoulder,
    anchors.fwd, anchors.right, new THREE.Vector3(0, 0, 1), 0, 0, true, 0, 0, 0, 0, false, 1.0, dt * 2
  );
  assert.equal(outSit.locomotionState, 'stand_up');

  // 3. Push & Pull & Heavy Lift
  ragdoll.resetAt(0, 0.02, -5, 0);
  gait.resetAt(ragdoll.lFoot.pos, ragdoll.rFoot.pos, ragdoll.lKnee.pos, ragdoll.rKnee.pos);
  anchors = ragdoll.updateAnchors(0, 0, 0);
  gait.setPushPullState('push', new THREE.Vector3(0, 0.25, -4.4), 0.23, 20, new THREE.Vector3(0, 0, -1));
  const outPush = gait.update(
    dt, world, BASE_PARAMS, ragdoll.pelvis.pos, new THREE.Vector3(0, 0, 1.1),
    anchors.lHip, anchors.rHip, anchors.lShoulder, anchors.rShoulder,
    anchors.fwd, anchors.right, new THREE.Vector3(0, 0, 1), 1.0, 0, true, 0, 0, 0, 0, false, 1.0, 0
  );
  assert.equal(outPush.locomotionState, 'push');
  assert.equal(outPush.lHandContactActive, true);

  gait.setPushPullState('pull', new THREE.Vector3(0, 0.25, -4.4), 0.23, 20, new THREE.Vector3(0, 0, -1));
  const outPull = gait.update(
    dt, world, BASE_PARAMS, ragdoll.pelvis.pos, new THREE.Vector3(0, 0, -1.0),
    anchors.lHip, anchors.rHip, anchors.lShoulder, anchors.rShoulder,
    anchors.fwd, anchors.right, new THREE.Vector3(0, 0, -1), 1.0, 0, true, 0, 0, 0, 0, false, 1.0, dt
  );
  assert.equal(outPull.locomotionState, 'pull');
  gait.setPushPullState('none');

  gait.startHeavyLift(new THREE.Vector3(0, 0.29, -4.5), 30, 0.27, ragdoll.pelvis.pos);
  const outLift = gait.update(
    dt, world, BASE_PARAMS, ragdoll.pelvis.pos, ragdoll.pelvis.vel,
    anchors.lHip, anchors.rHip, anchors.lShoulder, anchors.rShoulder,
    anchors.fwd, anchors.right, new THREE.Vector3(0, 0, 1), 0, 0, true, 0, 0, 0, 0, false, 1.0, 0
  );
  assert.equal(outLift.locomotionState, 'heavy_lift');
  gait.heavyLift.active = false;

  // 4. Ledge catch -> Ledge hang -> Shimmy -> Drop
  ragdoll.resetAt(-18, 1.15, -0.02, 0);
  gait.resetAt(ragdoll.lFoot.pos, ragdoll.rFoot.pos, ragdoll.lKnee.pos, ragdoll.rKnee.pos);
  anchors = ragdoll.updateAnchors(0, 0, 0);
  const outCatch = gait.update(
    dt, world, BASE_PARAMS, new THREE.Vector3(-18, 1.18, -0.02), new THREE.Vector3(0, -0.8, 0.4),
    anchors.lHip, anchors.rHip, anchors.lShoulder, anchors.rShoulder,
    anchors.fwd, anchors.right, new THREE.Vector3(0, 0, 1), 0.5, 0, false, 0, 0, 0, 0, false, 1.0, 0
  );
  assert.equal(outCatch.locomotionState, 'ledge_catch');
  // Advance past catch phase (0.24s) + settle delay (0.18s) into hang, shimmy, and drop
  for (let i = 0; i < 55; i++) {
    gait.update(
      dt, world, BASE_PARAMS, gait.ledgeHang.targetPelvisPos, new THREE.Vector3(),
      anchors.lHip, anchors.rHip, anchors.lShoulder, anchors.rShoulder,
      anchors.fwd, anchors.right, new THREE.Vector3(1, 0, 0), 0, 0, false, 0, 0, 0, 0, false, 1.0, i * dt, 0, 0, 0, 0, undefined, 0, 0, 0
    );
  }
  const outShimmy = gait.update(
    dt, world, BASE_PARAMS, gait.ledgeHang.targetPelvisPos, new THREE.Vector3(),
    anchors.lHip, anchors.rHip, anchors.lShoulder, anchors.rShoulder,
    anchors.fwd, anchors.right, new THREE.Vector3(1, 0, 0), 1, 0, false, 0, 0, 0, 0, false, 1.0, 0.5, 0, 0, 0, 0, undefined, 0, 0, 0.8
  );
  assert.equal(outShimmy.locomotionState, 'ledge_shimmy');
  const outDrop = gait.update(
    dt, world, BASE_PARAMS, gait.ledgeHang.targetPelvisPos, new THREE.Vector3(),
    anchors.lHip, anchors.rHip, anchors.lShoulder, anchors.rShoulder,
    anchors.fwd, anchors.right, new THREE.Vector3(0, 0, -1), 1, 0, false, 0, 0, 0, 0, false, 1.0, 0.52, 0, 0, 0, 0, undefined, 0, -0.9, 0
  );
  assert.equal(outDrop.locomotionState, 'ledge_drop');
  gait.releaseLedgeHang(0);

  // 5. Duck under overhead gantry
  ragdoll.resetAt(-12, 0.02, 0, 0);
  gait.resetAt(ragdoll.lFoot.pos, ragdoll.rFoot.pos, ragdoll.lKnee.pos, ragdoll.rKnee.pos);
  anchors = ragdoll.updateAnchors(0, 0, 0);
  gait.setCrouchActive(true);
  let sawDuck = false;
  for (let i = 0; i < 30; i++) {
    const out = gait.update(
      dt, world, BASE_PARAMS, ragdoll.pelvis.pos, new THREE.Vector3(0, 0, 1.6),
      anchors.lHip, anchors.rHip, anchors.lShoulder, anchors.rShoulder,
      anchors.fwd, anchors.right, new THREE.Vector3(0, 0, 1), 1.0, 0, true, 0, 0, 0, 0, false, 1.0, i * dt
    );
    if (out.locomotionState === 'duck_under') sawDuck = true;
  }
  assert.equal(sawDuck, true);

  // 6. Beam balance
  ragdoll.resetAt(18, 0.72, 0, 0);
  gait.resetAt(ragdoll.lFoot.pos, ragdoll.rFoot.pos, ragdoll.lKnee.pos, ragdoll.rKnee.pos);
  anchors = ragdoll.updateAnchors(0, 0, 0);
  let sawBeam = false;
  for (let i = 0; i < 40; i++) {
    const out = gait.update(
      dt, world, BASE_PARAMS, ragdoll.pelvis.pos, new THREE.Vector3(0, 0, 1.0),
      anchors.lHip, anchors.rHip, anchors.lShoulder, anchors.rShoulder,
      anchors.fwd, anchors.right, new THREE.Vector3(0, 0, 1), 0.5, 0, true, 0, 0, 0, 0, false, 1.0, i * dt
    );
    if (out.locomotionState === 'beam_balance') sawBeam = true;
  }
  assert.equal(sawBeam, true);

  // 7. Wall lean & Wall slide
  ragdoll.resetAt(23.95, 0.02, 0, 0);
  gait.resetAt(ragdoll.lFoot.pos, ragdoll.rFoot.pos, ragdoll.lKnee.pos, ragdoll.rKnee.pos);
  anchors = ragdoll.updateAnchors(0, 0, 0);
  let sawWallLean = false;
  for (let i = 0; i < 40; i++) {
    const out = gait.update(
      dt, world, BASE_PARAMS, ragdoll.pelvis.pos, new THREE.Vector3(),
      anchors.lHip, anchors.rHip, anchors.lShoulder, anchors.rShoulder,
      anchors.fwd, anchors.right, new THREE.Vector3(0, 0, 1), 0, 0, true, 0, 0, 0, 0, false, 1.0, i * dt
    );
    if (out.locomotionState === 'wall_lean') sawWallLean = true;
  }
  assert.equal(sawWallLean, true);

  ragdoll.resetAt(23.85, 1.0, 0, 0);
  gait.resetAt(ragdoll.lFoot.pos, ragdoll.rFoot.pos, ragdoll.lKnee.pos, ragdoll.rKnee.pos);
  anchors = ragdoll.updateAnchors(0, 0, 0);
  const outWallSlide = gait.update(
    dt, world, BASE_PARAMS, ragdoll.pelvis.pos, new THREE.Vector3(0, -2.5, 0),
    anchors.lHip, anchors.rHip, anchors.lShoulder, anchors.rShoulder,
    anchors.fwd, anchors.right, new THREE.Vector3(1, 0, 0), 0.8, 0, false, 0, 0, 0, 0, false, 1.0, 0, 0, 0, 0.25
  );
  assert.equal(outWallSlide.locomotionState, 'wall_slide');
});

test('Shoulder-height cube push/pull keeps hands within anatomical reach', () => {
  const world = new CollisionWorld();
  world.addOBB(0, -0.5, 0, 40, 1.0, 40, 0, 0, 0, 'floor', 0.9);
  const dt = 1 / 120;
  const ragdoll = new RagdollPhysics();
  const gait = new GaitController();
  ragdoll.resetAt(0, 0, -2.0, 0);
  gait.resetAt(ragdoll.lFoot.pos, ragdoll.rFoot.pos, ragdoll.lKnee.pos, ragdoll.rKnee.pos);
  const anchors = ragdoll.updateAnchors(0, 0, 0);
  const armMax = DEFAULT_ANTHROPOMETRY.upperArmLen + DEFAULT_ANTHROPOMETRY.forearmLen + 0.04;

  // Shoulder-height 1.30m cube (half=0.65, y=0.65, 46kg)
  gait.setPushPullState('push', new THREE.Vector3(0, 0.65, -0.95), 0.65, 46, new THREE.Vector3(0, 0, -1));
  const outPush = gait.update(
    dt, world, BASE_PARAMS, ragdoll.pelvis.pos, new THREE.Vector3(0, 0, 0.9),
    anchors.lHip, anchors.rHip, anchors.lShoulder, anchors.rShoulder,
    anchors.fwd, anchors.right, new THREE.Vector3(0, 0, 1), 1.0, 0, true, 0, 0, 0, 0, false, 1.0, 0
  );
  assert.equal(outPush.locomotionState, 'push');
  assert.ok(outPush.lHandTarget.distanceTo(anchors.lShoulder) <= armMax);
  assert.ok(outPush.rHandTarget.distanceTo(anchors.rShoulder) <= armMax);

  gait.setPushPullState('pull', new THREE.Vector3(0, 0.65, -0.95), 0.65, 46, new THREE.Vector3(0, 0, -1));
  const outPull = gait.update(
    dt, world, BASE_PARAMS, ragdoll.pelvis.pos, new THREE.Vector3(0, 0, -0.8),
    anchors.lHip, anchors.rHip, anchors.lShoulder, anchors.rShoulder,
    anchors.fwd, anchors.right, new THREE.Vector3(0, 0, -1), 1.0, 0, true, 0, 0, 0, 0, false, 1.0, dt
  );
  assert.equal(outPull.locomotionState, 'pull');
  assert.ok(outPull.lHandTarget.distanceTo(anchors.lShoulder) <= armMax);
  assert.ok(outPull.rHandTarget.distanceTo(anchors.rShoulder) <= armMax);
});

test('Step-over over 0.46m knee hurdle resolves without blocked conflict and clears hurdle', () => {
  const world = new CollisionWorld();
  world.addOBB(0, -0.5, 0, 40, 1.0, 40, 0, 0, 0, 'floor', 0.9);
  // Exact 0.46m hurdle height that previously collided with ObstacleLocomotion.classify() > 0.40m
  world.addOBB(0, 0.23, 0.48, 2.6, 0.46, 0.18, 0, 0, 0, 'wood', 0.9);

  const dt = 1 / 120;
  const ragdoll = new RagdollPhysics();
  const gait = new GaitController();
  ragdoll.resetAt(0, 0, 0, 0);
  gait.resetAt(ragdoll.lFoot.pos, ragdoll.rFoot.pos, ragdoll.lKnee.pos, ragdoll.rKnee.pos);

  let sawStepOver = false;
  let sawBlocked = false;
  let maxFootY = 0;

  for (let i = 0; i < 90; i++) {
    const anchors = ragdoll.updateAnchors(gait.pelvisTwist, gait.shoulderTwist, gait.pelvicList);
    const out = gait.update(
      dt, world, BASE_PARAMS, ragdoll.pelvis.pos, new THREE.Vector3(0, 0, 1.5),
      anchors.lHip, anchors.rHip, anchors.lShoulder, anchors.rShoulder,
      anchors.fwd, anchors.right, new THREE.Vector3(0, 0, 1), 1.0, 0, true, 0, 0, 0, 0, false, 1.0, i * dt
    );
    if (gait.obstacles.action === 'blocked') sawBlocked = true;
    if (out.locomotionState === 'step_over') sawStepOver = true;
    maxFootY = Math.max(maxFootY, gait.left.targetPos.y, gait.right.targetPos.y);
    ragdoll.pelvis.pos.z += 1.5 * dt;
  }

  assert.equal(sawBlocked, false);
  assert.equal(sawStepOver, true);
  assert.ok(maxFootY > 0.46 + DEFAULT_ANTHROPOMETRY.footSoleOffset);
});

test('Landing roll dissipates the impact, protects the head, and retains exit momentum', () => {
  const world = new CollisionWorld();
  world.addOBB(0, -0.5, 0, 40, 1.0, 40, 0, 0, 0, 'floor', 0.9);
  const dt = 1 / 120;
  const ragdoll = new RagdollPhysics();
  const gait = new GaitController();
  ragdoll.resetAt(0, 0, 0, 0);
  gait.resetAt(ragdoll.lFoot.pos, ragdoll.rFoot.pos, ragdoll.lKnee.pos, ragdoll.rKnee.pos);

  gait.startRoll(ragdoll.pelvis.pos, new THREE.Vector3(0, 0, 1), 0, 11.2, 3.5);
  const initialSpeed = gait.roll.initialHorizSpeed;
  let minPelvisY = Infinity;
  let minHeadY = Infinity;
  let sawRollState = false;
  let peakInvertedFootLift = 0;
  gait.pelvisTwist = 0.38;
  gait.shoulderTwist = -0.45;

  for (let i = 0; i < 120 && gait.roll.active; i++) {
    const anchors = ragdoll.updateAnchors(gait.pelvisTwist, gait.shoulderTwist, gait.pelvicList);
    const out = gait.update(
      dt, world, BASE_PARAMS, ragdoll.pelvis.pos, ragdoll.pelvis.vel,
      anchors.lHip, anchors.rHip, anchors.lShoulder, anchors.rShoulder,
      anchors.fwd, anchors.right, new THREE.Vector3(0, 0, 1), 0, 0, true, 0, 0, 0, 0, false, 1.0, i * dt
    );
    if (out.locomotionState === 'roll') sawRollState = true;
    if (out.traversalTargetPelvis) ragdoll.pelvis.pos.copy(out.traversalTargetPelvis);
    if (out.traversalTargetVel) ragdoll.pelvis.vel.copy(out.traversalTargetVel);
    minPelvisY = Math.min(minPelvisY, gait.roll.targetPelvisPos.y);
    assert.ok(gait.right.targetPos.clone().sub(gait.left.targetPos).x > 0.16, 'feet do not cross during tuck');
    if (out.chestOffset.y < -0.3) {
      peakInvertedFootLift = Math.max(peakInvertedFootLift,
        Math.min(gait.left.targetPos.y, gait.right.targetPos.y) - gait.roll.targetPelvisPos.y);
      assert.ok(Math.abs(gait.pelvisTwist) + Math.abs(gait.shoulderTwist) < 0.10, 'settle running twist before inversion');
    }
    minHeadY = Math.min(minHeadY, gait.roll.targetPelvisPos.y + out.chestOffset.y + out.headOffset.y);
  }

  assert.equal(sawRollState, true);
  assert.equal(gait.roll.active, false);
  assert.ok(gait.roll.currentHorizSpeed < initialSpeed * 0.5);
  assert.ok(gait.roll.exitSpeed >= 1.2);
  assert.ok(gait.roll.targetPelvisPos.z > 1.2);
  assert.ok(minPelvisY < 0.50);
  assert.ok(minHeadY >= 0.18);
  assert.ok(peakInvertedFootLift > 0.12, "tucked feet rotate with the body instead of aiming at the floor");
});

test('landing-roll travel guard rejects a low block, a torso-height obstacle, and a ledge', () => {
  const p = new THREE.Vector3(0, 0.8, 0);
  const dir = new THREE.Vector3(0, 0, 1);
  const floor = () => {
    const world = new CollisionWorld();
    world.addOBB(0, -0.5, 0, 8, 1, 8, 0, 0, 0, 'floor');
    return world;
  };
  const open = floor();
  assert.ok(canAdvanceLandingRoll(open, p, dir, 0, 0.6, 1, true));
  const low = floor();
  low.addOBB(0, 0.12, 0.65, 1, 0.24, 0.2, 0, 0, 0, 'stone');
  assert.equal(canAdvanceLandingRoll(low, p, dir, 0, 0.6, 1, false), false);
  const tall = floor();
  tall.addOBB(0, 1.14, 0.65, 1, 0.35, 0.2, 0, 0, 0, 'stone');
  assert.equal(canAdvanceLandingRoll(tall, p, dir, 0, 0.6, 1, true), false);
  const edge = new CollisionWorld();
  edge.addOBB(0, -0.5, -2, 4, 1, 4.85, 0, 0, 0, 'floor');
  assert.equal(canAdvanceLandingRoll(edge, p, dir, 0, 0.6, 1, false), false);
});

test('Natural Euphoria ragdoll reacts actively to fall and settles cleanly without NaNs', () => {
  const world = new CollisionWorld();
  world.addOBB(0, -0.5, 0, 40, 1.0, 40, 0, 0, 0, 'floor', 0.9);
  const ragdoll = new RagdollPhysics();
  ragdoll.resetAt(0, 3.2, 0, 0);
  for (const n of ragdoll.allNodes) {
    n.vel.set(0.6, -11.5, 1.8);
  }
  ragdoll.chest.vel.z += 2.2;
  ragdoll.head.vel.z += 2.4;
  ragdoll.ragdollMode = true;
  ragdoll.grounded = false;
  ragdoll.registerImpact(15.0, false);

  const dt = 1 / 120;
  for (let i = 0; i < 300; i++) {
    ragdoll.integrateAndSolve(dt, 18.0, world, 0, 0, 0, i * 8, undefined, true, true);
  }

  for (const n of ragdoll.allNodes) {
    assert.ok(Number.isFinite(n.pos.x) && Number.isFinite(n.pos.y) && Number.isFinite(n.pos.z));
  }
  assert.ok(ragdoll.pelvis.pos.y > 0.05 && ragdoll.pelvis.pos.y < 1.0);
  assert.ok(ragdoll.pelvis.vel.length() < 1.5);
});

