import assert from 'node:assert/strict';
import test from 'node:test';
import * as THREE from 'three';
import type { SimulationParams } from '../types';
import { CollisionWorld } from '../world/CollisionWorld';
import { GaitController } from './GaitController';
import { RagdollPhysics } from './RagdollPhysics';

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

test('Per-limb muscle compliance softens struck arm PD response while keeping legs and opposite arm stiff', () => {
  const world = new CollisionWorld();
  world.addOBB(0, -0.5, 0, 40, 1.0, 40, 0, 0, 0, 'floor', 0.9);

  const ragdoll = new RagdollPhysics();
  const gait = new GaitController();
  ragdoll.resetAt(0, 0.02, 0, 0);
  gait.resetAt(ragdoll.lFoot.pos, ragdoll.rFoot.pos, ragdoll.lKnee.pos, ragdoll.rKnee.pos);

  const region = ragdoll.registerLimbImpact(ragdoll.rHand, 7.5);
  assert.equal(region, 'rArm');
  assert.ok(ragdoll.limbTone.rArm < 0.45, `rArm tone should yield cleanly, got ${ragdoll.limbTone.rArm}`);
  assert.equal(ragdoll.limbTone.lArm, 1, 'unstruck left arm should keep full tone');
  assert.equal(ragdoll.limbTone.lLeg, 1, 'legs should stay stiff to preserve balance');
  assert.equal(ragdoll.limbTone.rLeg, 1, 'legs should stay stiff to preserve balance');

  // Identical lateral perturbation on both hands: right hand should displace farther due to lower PD tone
  ragdoll.lHand.vel.x -= 2.2;
  ragdoll.rHand.vel.x += 2.2;

  const dt = 1 / 120;
  const zeroMove = new THREE.Vector3(0, 0, 1);
  let maxRDisp = 0;
  let maxLDisp = 0;

  for (let i = 0; i < 160; i++) {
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

    maxRDisp = Math.max(maxRDisp, Math.abs(ragdoll.rHand.pos.x - out.rHandTarget.x));
    maxLDisp = Math.max(maxLDisp, Math.abs(ragdoll.lHand.pos.x - out.lHandTarget.x));
  }

  assert.ok(
    maxRDisp > maxLDisp * 1.15,
    `compliant right hand should yield noticeably more than stiff left hand (${maxRDisp.toFixed(3)} vs ${maxLDisp.toFixed(3)})`
  );
  assert.ok(ragdoll.limbTone.rArm > 0.90, `limb tone should recover smoothly toward 1.0, got ${ragdoll.limbTone.rArm}`);
});

test('LimbReflexController drives defensive clutch and head guard on upper-body impacts', () => {
  const world = new CollisionWorld();
  world.addOBB(0, -0.5, 0, 40, 1.0, 40, 0, 0, 0, 'floor', 0.9);

  const gait = new GaitController();
  const lFoot = new THREE.Vector3(-0.14, 0.08, 0);
  const rFoot = new THREE.Vector3(0.14, 0.08, 0);
  const lKnee = new THREE.Vector3(-0.14, 0.50, 0.04);
  const rKnee = new THREE.Vector3(0.14, 0.50, 0.04);
  gait.resetAt(lFoot, rFoot, lKnee, rKnee);

  const pelvisPos = new THREE.Vector3(0, 0.92, 0);
  const pelvisVel = new THREE.Vector3(0, 0, 0);
  const lHip = new THREE.Vector3(-0.11, 0.92, 0);
  const rHip = new THREE.Vector3(0.11, 0.92, 0);
  const lShoulder = new THREE.Vector3(-0.19, 1.32, 0);
  const rShoulder = new THREE.Vector3(0.19, 1.32, 0);
  const fwd = new THREE.Vector3(0, 0, 1);
  const right = new THREE.Vector3(1, 0, 0);
  const zeroMove = new THREE.Vector3(0, 0, 1);

  const dt = 1 / 60;
  const baselineOut = gait.update(
    dt, world, BASE_PARAMS, pelvisPos, pelvisVel,
    lHip, rHip, lShoulder, rShoulder, fwd, right,
    zeroMove, 0, 0, true, 0, 0, 0, 0, false, 1.0, 0
  );
  const baselineLHandY = baselineOut.lHandTarget.y;

  // Strong head impact -> defensive cranium guard raises both hands near head
  gait.limbReflexes.triggerHitReflex('head', 0.5, 6.8);
  let peakLHandY = baselineLHandY;
  for (let i = 1; i <= 20; i++) {
    const out = gait.update(
      dt, world, BASE_PARAMS, pelvisPos, pelvisVel,
      lHip, rHip, lShoulder, rShoulder, fwd, right,
      zeroMove, 0, 0, true, 0, 0, 0, 0, false, 1.0, i * dt
    );
    peakLHandY = Math.max(peakLHandY, out.lHandTarget.y);
  }
  assert.ok(peakLHandY > baselineLHandY + 0.35, `head guard should lift hand toward head (${baselineLHandY.toFixed(2)} -> ${peakLHandY.toFixed(2)})`);

  // Wait for clutch timer to finish and decay back toward idle
  let settledLHandY = peakLHandY;
  for (let i = 21; i <= 110; i++) {
    const out = gait.update(
      dt, world, BASE_PARAMS, pelvisPos, pelvisVel,
      lHip, rHip, lShoulder, rShoulder, fwd, right,
      zeroMove, 0, 0, true, 0, 0, 0, 0, false, 1.0, i * dt
    );
    settledLHandY = out.lHandTarget.y;
  }
  assert.ok(settledLHandY < peakLHandY - 0.25, 'defensive head guard should relax smoothly once threat passes');
});

test('Predictive stagger wall reach-and-brace engages hand contact and arrest normal near obstacle', () => {
  const world = new CollisionWorld();
  world.addOBB(0, -0.5, 0, 40, 1.0, 40, 0, 0, 0, 'floor', 0.9);
  // Wall at x = 0.65 (normal pointing -X toward character)
  world.addOBB(1.15, 1.2, 0, 1.0, 2.4, 6.0, 0, 0, 0, 'stone', 0.9);

  const gait = new GaitController();
  const lFoot = new THREE.Vector3(-0.14, 0.08, 0);
  const rFoot = new THREE.Vector3(0.14, 0.08, 0);
  const lKnee = new THREE.Vector3(-0.14, 0.50, 0.04);
  const rKnee = new THREE.Vector3(0.14, 0.50, 0.04);
  gait.resetAt(lFoot, rFoot, lKnee, rKnee);

  const pelvisPos = new THREE.Vector3(0.10, 0.92, 0);
  const pelvisVel = new THREE.Vector3(2.2, 0, 0); // stumbling directly toward the +X wall
  const lHip = new THREE.Vector3(-0.01, 0.92, 0);
  const rHip = new THREE.Vector3(0.21, 0.92, 0);
  const lShoulder = new THREE.Vector3(-0.09, 1.32, 0);
  const rShoulder = new THREE.Vector3(0.29, 1.32, 0);
  const fwd = new THREE.Vector3(0, 0, 1);
  const right = new THREE.Vector3(1, 0, 0);
  const zeroMove = new THREE.Vector3(0, 0, 1);

  let bracedHandContact = false;
  let arrestStrengthMax = 0;
  let palmNormalX = 0;

  const dt = 1 / 60;
  for (let i = 0; i < 16; i++) {
    const out = gait.update(
      dt, world, BASE_PARAMS, pelvisPos, pelvisVel,
      lHip, rHip, lShoulder, rShoulder, fwd, right,
      zeroMove, 0, 0, true, 0, 0.45, 0, 0, false, 1.0, i * dt
    );
    if (out.lHandContactActive || out.rHandContactActive) {
      bracedHandContact = true;
      palmNormalX = out.lHandContactActive ? out.lHandPalmNormal.x : out.rHandPalmNormal.x;
    }
    arrestStrengthMax = Math.max(arrestStrengthMax, out.braceArrestStrength ?? 0);
  }

  assert.equal(bracedHandContact, true, 'stumbling toward wall should plant hand contact onto wall');
  assert.ok(palmNormalX < -0.7, `palm normal should point away from +X wall (-X), got ${palmNormalX.toFixed(2)}`);
  assert.ok(arrestStrengthMax > 0.25, `should report positive wall brace arrest strength, got ${arrestStrengthMax.toFixed(2)}`);
});
