import test from 'node:test';
import assert from 'node:assert/strict';
import * as THREE from 'three';
import { CollisionWorld } from '../world/CollisionWorld';
import { DEFAULT_ANTHROPOMETRY } from './BiomechanicsConfig';
import { LEDGE_LEG_PROFILE, RAISED_STEP_LEG_PROFILE, LegPoseSolver, type LegMotorPose } from './LegPoseSolver';

const dt = 1 / 120;
const body = DEFAULT_ANTHROPOMETRY;
const intent = { profile: LEDGE_LEG_PROFILE, supportFloor: 0 };
const axis = new THREE.Vector3(0, 0, 1);
const point = (x: number, y: number, z: number) => new THREE.Vector3(x, y, z);

test('motor target limits reach and foot travel before computing feedforward speed', () => {
  const solver = new LegPoseSolver();
  const hip = point(0, 0.79, 0);
  const previous = point(0, 0.08, 0.05);
  const pose: LegMotorPose = {
    knee: new THREE.Vector3(), ankle: new THREE.Vector3(),
    previousKnee: point(0, 0.43, 0.22), previousAnkle: previous.clone(),
    kneeVelocity: new THREE.Vector3(), ankleVelocity: new THREE.Vector3(),
  };
  solver.solveMotorTarget(hip, point(0, 0.12, 3), axis, pose, body, intent.profile, dt);
  assert.ok(pose.ankle.distanceTo(previous) <= (intent.profile.targetSpeed ?? Infinity) * dt + 1e-8);
  assert.ok(Math.abs(pose.knee.distanceTo(hip) - body.thighLen) < 1e-7);
  assert.ok(Math.abs(pose.knee.distanceTo(pose.ankle) - body.shinLen) < 1e-7);
  assert.ok(pose.ankleVelocity.distanceTo(pose.ankle.clone().sub(previous).divideScalar(dt)) < 1e-7);
});

test('final leg correction limits a shared clear chain, and never smooths into a wall', () => {
  const solver = new LegPoseSolver();
  const world = new CollisionWorld();
  const hip = point(0.42, 0.90, 0);
  const oldKnee = point(-0.24, 0.52, 0.16), oldFoot = point(-0.24, 0.10, 0);
  const create = () => ({
    knee: { pos: point(0.24, 0.52, 0.16), vel: new THREE.Vector3(), invMass: 1 },
    foot: { pos: point(0.24, 0.10, 0), vel: new THREE.Vector3(), invMass: 1 },
  });

  const clear = create();
  solver.finalize(hip, clear.knee, clear.foot, oldKnee, oldFoot, clear.foot.pos.clone(), axis, body, intent, world, dt);
  assert.ok(clear.knee.pos.distanceTo(oldKnee) <= intent.profile.realizedSpeed * dt + 1e-8);
  assert.ok(clear.foot.pos.distanceTo(oldFoot) <= intent.profile.realizedSpeed * dt + 1e-8);

  world.addOBB(-0.05, 0.35, 0, 0.40, 0.70, 0.80, 0, 0, 0, 'stone');
  const blocked = create();
  assert.equal(world.capsuleBlocked(hip, blocked.knee.pos, 0.035, 0), false);
  solver.finalize(hip, blocked.knee, blocked.foot, oldKnee, oldFoot, blocked.foot.pos.clone(), axis, body, intent, world, dt);
  assert.equal(world.capsuleBlocked(blocked.knee.pos, blocked.foot.pos, 0.034, 0), false);
  assert.ok(blocked.foot.pos.x > 0.18, 'should keep the already resolved safe pose instead of crossing the wall');
});

test('shared knee guide changes the bend plane without straightening the joint', () => {
  const solver = new LegPoseSolver();
  const hip = point(0, 0.9, 0);
  const knee = point(0.13, 0.49, 0);
  const foot = point(0, 0.10, 0);
  solver.alignKneeBend(hip, knee, foot, axis, 1);
  assert.ok(Math.abs(knee.x) < 1e-8);
  assert.ok(Math.abs(knee.z - 0.13) < 1e-8);
  assert.ok(Math.abs(knee.y - 0.49) < 1e-8);
});

test('raised-step policy does not temporally pull a planted ankle away from its resolved contact', () => {
  const solver = new LegPoseSolver();
  const world = new CollisionWorld();
  const hip = point(0.24, 0.86, 0);
  const oldKnee = point(0.02, 0.52, 0.16), oldFoot = point(0.05, 0.10, 0);
  const knee = {pos:point(0.24, 0.52, 0.16),vel:new THREE.Vector3(),invMass:1};
  const planted = point(0.24,0.10,0);
  const foot = {pos:planted.clone(),vel:new THREE.Vector3(),invMass:1};
  solver.finalize(hip,knee,foot,oldKnee,oldFoot,planted,axis,body,{profile:RAISED_STEP_LEG_PROFILE,supportFloor:0},world,dt,true);
  assert.ok(foot.pos.equals(planted) && foot.vel.lengthSq() === 0);
});
