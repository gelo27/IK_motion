import assert from 'node:assert/strict';
import test from 'node:test';
import * as THREE from 'three';
import type { SimulationParams } from '../types';
import { CollisionWorld } from '../world/CollisionWorld';
import { GaitController } from './GaitController';
import { RagdollPhysics } from './RagdollPhysics';
import { SurfaceTractionController } from './SurfaceTraction';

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
  recoverySteps: true,
};

test('SurfaceTraction preserves full 1.0 traction on moderate 15.5-deg ramp without false sliding', () => {
  const world = new CollisionWorld();
  world.addOBB(0, 0.74, 0, 4.0, 0.30, 8.0, 0.27, 0, 0, 'ramp', 0.92);

  const traction = new SurfaceTractionController();
  const pelvisPos = new THREE.Vector3(0, 1.82, 0);
  const pelvisVel = new THREE.Vector3(0, 0, 1.5);
  const fwd = new THREE.Vector3(0, 0, 1);
  const right = new THREE.Vector3(1, 0, 0);

  let frame = traction.step(1 / 60, world, pelvisPos, pelvisVel, fwd, right, fwd, 1, 18, true, 1.0);
  for (let i = 0; i < 20; i++) {
    frame = traction.step(1 / 60, world, pelvisPos, pelvisVel, fwd, right, fwd, 1, 18, true, 1.0);
  }

  assert.equal(frame.sliding, false, 'normal 15.5 deg ramp with high friction should never trigger slope_slide');
  assert.ok(frame.tractionFactor > 0.98, `traction should stay full 1.0 on high-friction ramp, got ${frame.tractionFactor}`);
});

test('Coupled RagdollPhysics + GaitController slides down 35-deg chute in slope_slide and recovers at bottom', () => {
  const world = new CollisionWorld();
  world.addOBB(0, -0.5, 0, 40, 1.0, 40, 0, 0, 0, 'floor', 0.90);
  // 35-deg slope (rx = +0.61 -> downhill is +Z) starting high at -Z, landing smoothly onto y=0 floor at +Z
  world.addOBB(0, 0.86, 0, 3.6, 0.26, 4.6, 0.61, 0, 0, 'ramp', 0.45);

  const ragdoll = new RagdollPhysics();
  const gait = new GaitController();
  // Start near top of slope (z = -1.2 -> top surface is ~ 0.86 + 0.13*0.82 + 1.2*tan(0.61)*cos? let's compute exact y via raycast)
  const hit = world.raycast(new THREE.Vector3(0, 5, -1.2), new THREE.Vector3(0, -1, 0), 10);
  assert.ok(hit, 'should hit upper slope');
  ragdoll.resetAt(0, hit.point.y, -1.2, 0);
  gait.resetAt(ragdoll.lFoot.pos, ragdoll.rFoot.pos, ragdoll.lKnee.pos, ragdoll.rKnee.pos);

  const dt = 1 / 120;
  const zeroMove = new THREE.Vector3(0, 0, 1);
  let sawSlopeSlide = false;
  let peakDownhillZ = 0;

  for (let i = 0; i < 180; i++) {
    const a = ragdoll.updateAnchors(gait.pelvisTwist, gait.shoulderTwist, gait.pelvicList);
    const out = gait.update(
      dt, world, BASE_PARAMS, ragdoll.pelvis.pos, ragdoll.pelvis.vel,
      a.lHip, a.rHip, a.lShoulder, a.rShoulder, a.fwd, a.right,
      zeroMove, 0, 0, ragdoll.grounded, ragdoll.hitStun,
      0, 0, 0, ragdoll.ragdollMode, 1.0, i * dt
    );
    if (out.locomotionState === 'slope_slide') sawSlopeSlide = true;
    peakDownhillZ = Math.max(peakDownhillZ, ragdoll.pelvis.vel.z);

    ragdoll.applyActiveLocomotionForces(
      dt, BASE_PARAMS.gravity, BASE_PARAMS.stiffness, 0, 0, out,
      gait.left.targetPos, gait.left.footVel, gait.left.kneeTarget, gait.left.kneeVel,
      gait.right.targetPos, gait.right.footVel, gait.right.kneeTarget, gait.right.kneeVel,
      true, true
    );
    ragdoll.integrateAndSolve(dt, BASE_PARAMS.gravity, world, gait.pelvisTwist, gait.shoulderTwist, gait.pelvicList, i * 8);

    const floorHit = world.raycast(new THREE.Vector3(ragdoll.pelvis.pos.x, ragdoll.pelvis.pos.y + 0.3, ragdoll.pelvis.pos.z), new THREE.Vector3(0, -1, 0), 3);
    if (floorHit) ragdoll.groundY = Math.max(0, floorHit.point.y);
  }

  assert.equal(sawSlopeSlide, true, 'should enter slope_slide state on 35-deg chute');
  assert.ok(peakDownhillZ > 2.2, `gravity slide along slope tangent should accelerate downhill (+Z), got ${peakDownhillZ.toFixed(2)}`);
  assert.equal(ragdoll.ragdollMode, false, 'should slide smoothly and recover without collapsing into full ragdoll');
});

test('Low-friction ice surface reduces traction, increases skid coasting, and triggers sharp-cut slip imbalance', () => {
  const world = new CollisionWorld();
  world.addOBB(0, 0, 0, 20, 0.2, 20, 0, 0, 0, 'floor', 0.16);

  const traction = new SurfaceTractionController();
  const pelvisPos = new THREE.Vector3(0, 1.02, 0);
  const pelvisVel = new THREE.Vector3(0, 0, 3.3);
  const fwd = new THREE.Vector3(0, 0, 1);
  const right = new THREE.Vector3(1, 0, 0);
  const reverseCut = new THREE.Vector3(0, 0, -1);

  let frame = traction.step(1 / 60, world, pelvisPos, pelvisVel, fwd, right, reverseCut, 1, 18, true, 1.0);
  let sawSlipStumble = frame.triggerSlipStumble;
  for (let i = 0; i < 15; i++) {
    frame = traction.step(1 / 60, world, pelvisPos, pelvisVel, fwd, right, reverseCut, 1, 18, true, 1.0);
    if (frame.triggerSlipStumble) sawSlipStumble = true;
  }

  assert.ok(frame.tractionFactor < 0.50, `icy friction=0.16 should significantly lower tractionFactor, got ${frame.tractionFactor.toFixed(2)}`);
  assert.ok(frame.slipIntensity > 0.35, `sharp reversal on ice should produce high slipIntensity, got ${frame.slipIntensity.toFixed(2)}`);
  assert.equal(sawSlipStumble, true, 'hard braking/cut on icy surface at speed should trigger slip stumble recovery');
});
