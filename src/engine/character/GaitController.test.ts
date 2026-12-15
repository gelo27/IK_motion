import test from 'node:test';
import assert from 'node:assert/strict';
import * as THREE from 'three';
import { CollisionWorld } from '../world/CollisionWorld';
import { GaitController, classifyLandingImpact, classifyTerrainProbe, evaluateLandingCurve } from './GaitController';
import { RagdollPhysics } from './RagdollPhysics';
import type { CarryLoadState, SimulationParams } from '../types';

test('classifyTerrainProbe detects stair ascent vs stair descent vs smooth ramp', () => {
  // Stair ascent: flat center at 0.20, flat ahead at 0.38
  const ascent = classifyTerrainProbe(0.20, 0.38, 0.02, 1.0, 1.0, 0.36);
  assert.equal(ascent.isStairAscent, true);
  assert.equal(ascent.isSlope, false);
  assert.ok(ascent.slopeGrade > 0.4);
  assert.ok(ascent.supportY > 0.20 && ascent.supportY < 0.38);

  // Stair descent: flat center at 0.40, flat ahead at 0.20
  const descent = classifyTerrainProbe(0.40, 0.20, 0.60, 1.0, 1.0, 0.36);
  assert.equal(descent.isStairDescent, true);
  assert.equal(descent.isStairAscent, false);
  assert.ok(descent.slopeGrade < -0.4);
  assert.ok(descent.supportY < 0.40 && descent.supportY > 0.20);

  // Smooth ramp: tilted normal.y = 0.94
  const ramp = classifyTerrainProbe(0.50, 0.62, 0.38, 0.94, 0.94, 0.36);
  assert.equal(ramp.isSlope, true);
  assert.equal(ramp.isStairAscent, false);
  assert.equal(ramp.isStairDescent, false);
  // Smooth ramp must NOT pre-lift supportY above centerY (prevents floating)
  assert.equal(ramp.supportY, 0.50);
});

test('classifyLandingImpact separates light, medium, and heavy drops with distinct durations and squashes', () => {
  const step = classifyLandingImpact(1.1);
  assert.equal(step.tier, 0);

  const light = classifyLandingImpact(3.16);
  assert.equal(light.tier, 1);
  assert.ok(light.squash >= 0.09 && light.squash < 0.18);
  assert.ok(light.duration < 0.35);

  const medium = classifyLandingImpact(5.05);
  assert.equal(medium.tier, 2);
  assert.ok(medium.squash >= 0.24 && medium.squash < 0.35);
  assert.ok(medium.duration > light.duration && medium.duration < 0.65);

  const heavy = classifyLandingImpact(6.85);
  assert.equal(heavy.tier, 3);
  assert.ok(heavy.squash >= 0.44 && heavy.squash <= 0.52);
  assert.ok(heavy.duration > medium.duration);
  assert.ok(heavy.speedScale < medium.speedScale);

  // Peak absorption curves peak near ~0.2..0.3 and return to 0 at progress 1.0
  assert.ok(evaluateLandingCurve(3, 0.22) > 0.90);
  assert.equal(evaluateLandingCurve(3, 1.0), 0);
});

test('Carrying a heavy cube adapts posture, cradle arm IK, gait cadence and blocks run/climb/wall-brace', () => {
  const world = new CollisionWorld();
  world.addOBB(0, -0.5, 0, 40, 1.0, 40, 0, 0, 0, 'floor', 0.9);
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
  const moveFwd = new THREE.Vector3(0, 0, 1);

  const runLoop = (carrying: boolean) => {
    const ragdoll = new RagdollPhysics();
    const gait = new GaitController();
    ragdoll.resetAt(0, 0.02, 0, 0);
    gait.resetAt(ragdoll.lFoot.pos, ragdoll.rFoot.pos, ragdoll.lKnee.pos, ragdoll.rKnee.pos);

    const carry: CarryLoadState = {
      active: carrying,
      massKg: carrying ? 30 : 0,
      half: 0.27,
      loadRatio: carrying ? 1.0 : 0,
      worldPos: new THREE.Vector3(0, 0.95, 0.45),
    };

    let lastOut = null as ReturnType<GaitController['update']> | null;
    let maxPelvisY = 0;
    let minPelvisY = Infinity;
    let bothHandsOnCube = false;

    for (let i = 0; i < 160; i++) {
      const anchors = ragdoll.updateAnchors(gait.pelvisTwist, gait.shoulderTwist, gait.pelvicList);
      if (carrying) {
        carry.worldPos.set(
          ragdoll.pelvis.pos.x + anchors.fwd.x * 0.44,
          ragdoll.pelvis.pos.y + 0.16,
          ragdoll.pelvis.pos.z + anchors.fwd.z * 0.44
        );
      }
      const speed = carrying ? params.walkSpeed * 0.62 : params.walkSpeed * 1.55;
      const out = gait.update(
        dt, world, params, ragdoll.pelvis.pos, ragdoll.pelvis.vel,
        anchors.lHip, anchors.rHip, anchors.lShoulder, anchors.rShoulder,
        anchors.fwd, anchors.right, moveFwd, 1.0, 0, true,
        0, 0, 0, 0, false, 1.0, i * dt,
        0, 0, 0, 0, undefined, 0, 0, 0,
        carrying ? carry : undefined
      );
      lastOut = out;

      ragdoll.applyActiveLocomotionForces(
        dt, params.gravity, params.stiffness, 0, speed, out,
        gait.left.targetPos, gait.left.footVel, gait.left.kneeTarget, gait.left.kneeVel,
        gait.right.targetPos, gait.right.footVel, gait.right.kneeTarget, gait.right.kneeVel,
        true, true, carrying ? carry : undefined
      );
      ragdoll.integrateAndSolve(dt, params.gravity, world, gait.pelvisTwist, gait.shoulderTwist, gait.pelvicList, i * 8, undefined, gait.left.isSwing, gait.right.isSwing);

      if (i > 90) {
        maxPelvisY = Math.max(maxPelvisY, out.targetPelvisY);
        minPelvisY = Math.min(minPelvisY, out.targetPelvisY);
        if (carrying) {
          const leftSide = out.lHandTarget.x < gait.carryHoldPos.x - 0.14;
          const rightSide = out.rHandTarget.x > gait.carryHoldPos.x + 0.14;
          const nearCube =
            out.lHandTarget.distanceTo(gait.carryHoldPos) < 0.42 &&
            out.rHandTarget.distanceTo(gait.carryHoldPos) < 0.42 &&
            gait.carryHoldPos.z > ragdoll.pelvis.pos.z + 0.30;
          bothHandsOnCube = leftSide && rightSide && nearCube;
        }
      }
    }

    return { gait, lastOut: lastOut!, minPelvisY, maxPelvisY, bothHandsOnCube };
  };

  const unloaded = runLoop(false);
  const carried = runLoop(true);

  assert.ok(unloaded.gait.runBlend > 0.6, 'Unloaded high-speed gait enters runBlend');
  assert.equal(carried.gait.runBlend, 0, 'Carrying a cube must suppress runBlend');
  assert.equal(carried.lastOut.locomotionState, 'walk', 'Carrying cube moves in weighted walk state, not run');
  assert.equal(carried.bothHandsOnCube, true, 'Both hands should cradle the carried cube');
  assert.ok(
    carried.minPelvisY < unloaded.maxPelvisY - 0.03,
    `Heavy carry should lower targetPelvisY (${carried.minPelvisY.toFixed(3)} < ${unloaded.maxPelvisY.toFixed(3)})`
  );
  assert.ok(
    carried.lastOut.chestOffset.z < unloaded.lastOut.chestOffset.z - 0.04,
    `Heavy carry should lean torso backward to counterbalance (${carried.lastOut.chestOffset.z.toFixed(3)} < ${unloaded.lastOut.chestOffset.z.toFixed(3)})`
  );

  // Verify climb/mantle & wall-brace are blocked when carrying near a 1.0m platform and tall wall
  const obstacleWorld = new CollisionWorld();
  obstacleWorld.addOBB(0, -0.5, 0, 20, 1.0, 20, 0, 0, 0, 'floor', 0.9);
  obstacleWorld.addOBB(0, 0.50, -0.85, 2.4, 1.0, 1.2, 0, 0, 0, 'stone', 0.9); // 1.0m climbable ledge
  obstacleWorld.addOBB(0, 1.25, 0.85, 3.0, 2.5, 0.5, 0, 0, 0, 'stone', 0.9); // tall wall

  const carryObstacle = new CarryLoadStateFixture();
  const ragdoll2 = new RagdollPhysics();
  const gait2 = new GaitController();
  ragdoll2.resetAt(0, 0.02, -0.1, Math.PI);
  gait2.resetAt(ragdoll2.lFoot.pos, ragdoll2.rFoot.pos, ragdoll2.lKnee.pos, ragdoll2.rKnee.pos);

  for (let i = 0; i < 40; i++) {
    const anchors = ragdoll2.updateAnchors(0, 0, 0);
    carryObstacle.worldPos.set(ragdoll2.pelvis.pos.x, ragdoll2.pelvis.pos.y + 0.16, ragdoll2.pelvis.pos.z - 0.42);
    const out = gait2.update(
      dt, obstacleWorld, params, ragdoll2.pelvis.pos, ragdoll2.pelvis.vel,
      anchors.lHip, anchors.rHip, anchors.lShoulder, anchors.rShoulder,
      anchors.fwd, anchors.right, new THREE.Vector3(0, 0, -1), 1.0, 0, true,
      0, 0, 0, 0, false, 1.0, i * dt,
      0, 0, 0, 0, undefined, 0, 1.0, 0,
      carryObstacle
    );
    assert.equal(out.mantleActive, false, 'Mantle must be blocked while carrying');
    assert.equal(out.climbActive, false, 'Wall climb must be blocked while carrying');
    assert.equal(out.wallPushStrength, 0, 'Wall hand-brace push-off must be blocked while carrying');
  }
});

class CarryLoadStateFixture implements CarryLoadState {
  public active = true;
  public massKg = 18;
  public half = 0.23;
  public loadRatio = 18 / 30;
  public worldPos = new THREE.Vector3(0, 1.0, -0.4);
}

