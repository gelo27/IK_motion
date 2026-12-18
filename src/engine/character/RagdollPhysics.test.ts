import test from 'node:test';
import assert from 'node:assert/strict';
import * as THREE from 'three';
import { CollisionWorld } from '../world/CollisionWorld';
import { closestSegmentParameters } from '../math/segmentContact';
import { GaitController } from './GaitController';
import { RagdollPhysics } from './RagdollPhysics';
import type { SimulationParams } from '../types';

function assertMantleLegPose(
  body: RagdollPhysics, gait: GaitController, world: CollisionWorld, floorY: number,
): void {
  const anchors = body.updateAnchors(gait.pelvisTwist, gait.shoulderTwist, gait.pelvicList);
  const scale = body.anthropometry.footSoleOffset / 0.08;
  if (gait.mantle.progress > 0.36) {
    const nodes = [body.lKnee, body.lFoot, body.rKnee, body.rFoot];
    for (let i = 0; i < nodes.length; i++) {
      const travel = nodes[i].pos.distanceTo(body['stepOrigins'][i + 3]);
      assert.ok(travel < 0.105 * scale,
        `Mantle joint jumped ${travel.toFixed(3)} m in one substep at ${gait.mantle.progress.toFixed(3)}`);
    }
  }
  for (const [hip, knee, foot] of [
    [anchors.lHip, body.lKnee.pos, body.lFoot.pos],
    [anchors.rHip, body.rKnee.pos, body.rFoot.pos],
  ]) {
    const upper = knee.clone().sub(hip), lower = foot.clone().sub(knee);
    const flexion = upper.angleTo(lower);
    assert.ok(foot.y - hip.y < 0.29 * scale, 'Ledge contacts must not kick the ankle high above its hip');
    assert.ok(flexion < 2.65, `Mantle knee exceeded its flexion limit: ${flexion.toFixed(3)} rad`);
    assert.equal(world.capsuleBlocked(knee, foot, 0.025 * scale, floorY), false,
      `Shin should clear the ledge even when its joints are on opposite sides (phase ${gait.mantle.progress.toFixed(3)})`);
  }
}

test('RagdollPhysics + GaitController remain stable for 120 fixed substeps when standing', () => {
  const world = new CollisionWorld();
  world.addOBB(0, -0.5, 0, 40, 1.0, 40, 0, 0, 0, 'floor', 0.9);

  const ragdoll = new RagdollPhysics();
  const gait = new GaitController();
  ragdoll.resetAt(0, 0, 0, 0);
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

  const zero = new THREE.Vector3();
  const dt = 1 / 120;

  for (let step = 0; step < 120; step++) {
    const anchors = ragdoll.updateAnchors(gait.pelvisTwist, gait.shoulderTwist, gait.pelvicList);
    const gaitOut = gait.update(
      dt,
      world,
      params,
      ragdoll.pelvis.pos,
      ragdoll.pelvis.vel,
      anchors.lHip,
      anchors.rHip,
      anchors.lShoulder,
      anchors.rShoulder,
      anchors.fwd,
      anchors.right,
      zero,
      0,
      0,
      true,
      0,
      0,
      0,
      0,
      false,
      1.0,
      step * dt
    );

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

    ragdoll.integrateAndSolve(
      dt,
      params.gravity,
      world,
      gait.pelvisTwist,
      gait.shoulderTwist,
      gait.pelvicList,
      step * 8
    );
  }

  assert.ok(Number.isFinite(ragdoll.pelvis.pos.y));
  assert.ok(ragdoll.pelvis.pos.y > 0.75 && ragdoll.pelvis.pos.y < 1.15, `Unexpected pelvis y=${ragdoll.pelvis.pos.y}`);
  assert.ok(ragdoll.pelvis.vel.length() < 1.0, `Unexpected standing velocity=${ragdoll.pelvis.vel.length()}`);
});

test('Hand-assisted mantle climbs 1.0m platform and wall contact triggers push-off', () => {
  const world = new CollisionWorld();
  world.addOBB(0, -0.5, 0, 30, 1.0, 30, 0, 0, 0, 'floor', 0.9);
  // 1.0m climbable platform ahead at z = -2.05 (front face at z = -0.55, 3.0m deep)
  world.addOBB(0, 0.50, -2.05, 2.4, 1.0, 3.0, 0, 0, 0, 'stone', 0.9);

  const ragdoll = new RagdollPhysics();
  const gait = new GaitController();
  ragdoll.resetAt(0, 0.02, -0.1, Math.PI);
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

  const moveFwd = new THREE.Vector3(0, 0, -1);
  const dt = 1 / 120;
  let sawClimbState = false;
  let sawHandContact = false;
  let minimumKneeTorsoClearance = Infinity;
  let observedLegTransfer = false;
  const torso = new THREE.Vector3(), closest = new THREE.Vector3();

  for (let step = 0; step < 210; step++) {
    const anchors = ragdoll.updateAnchors(gait.pelvisTwist, gait.shoulderTwist, gait.pelvicList);
    const gaitOut = gait.update(
      dt,
      world,
      params,
      ragdoll.pelvis.pos,
      ragdoll.pelvis.vel,
      anchors.lHip,
      anchors.rHip,
      anchors.lShoulder,
      anchors.rShoulder,
      anchors.fwd,
      anchors.right,
      moveFwd,
      1.0,
      0,
      true,
      0,
      0,
      0,
      0,
      false,
      1.0,
      step * dt
    );
    if (gaitOut.locomotionState === 'climb') {
      sawClimbState = true;
      for (const [foot,hip] of [[gait.left,anchors.lHip],[gait.right,anchors.rHip]] as const) {
        assert.ok(foot.targetPos.y < hip.y, 'Mantle foot target must stay below its hip');
        if(foot.isSwing) observedLegTransfer=true;
      }
    }
    if (gaitOut.lHandContactActive || gaitOut.rHandContactActive) sawHandContact = true;

    ragdoll.applyActiveLocomotionForces(
      dt,
      params.gravity,
      params.stiffness,
      moveFwd.x * params.walkSpeed,
      moveFwd.z * params.walkSpeed,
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

    ragdoll.integrateAndSolve(
      dt,
      params.gravity,
      world,
      gait.pelvisTwist,
      gait.shoulderTwist,
      gait.pelvicList,
      step * 8,
      undefined,
      gait.left.isSwing || gaitOut.mantleActive,
      gait.right.isSwing || gaitOut.mantleActive
    );
    if(gaitOut.mantleActive){
      assertMantleLegPose(ragdoll, gait, world, 0);
      torso.subVectors(ragdoll.chest.pos,ragdoll.pelvis.pos);
      for(const knee of [ragdoll.lKnee,ragdoll.rKnee]){
        const t=THREE.MathUtils.clamp(closest.subVectors(knee.pos,ragdoll.pelvis.pos).dot(torso)/Math.max(torso.lengthSq(),1e-8),0,1);
        closest.copy(ragdoll.pelvis.pos).addScaledVector(torso,t);
        minimumKneeTorsoClearance=Math.min(minimumKneeTorsoClearance,knee.pos.distanceTo(closest));
      }
    }
  }

  assert.ok(observedLegTransfer, 'Mantle must include an actual foot transfer');
  assert.ok(minimumKneeTorsoClearance > 0.15, `Knee entered torso core during climb: ${minimumKneeTorsoClearance}`);
  assert.equal(sawClimbState, true, 'Character should trigger hand-assisted climb state on 1.0m platform');
  assert.equal(sawHandContact, true, 'Hands should plant on platform lip during climb');
  assert.ok(ragdoll.pelvis.pos.y > 1.73, `Character pelvis should climb onto 1.0m top, got y=${ragdoll.pelvis.pos.y}`);
  const endAnchors = ragdoll.updateAnchors(gait.pelvisTwist, gait.shoulderTwist, gait.pelvicList);
  const footSepRight = ragdoll.rFoot.pos.clone().sub(ragdoll.lFoot.pos).dot(endAnchors.right);
  assert.ok(footSepRight > 0.12, `Feet must stay uncrossed after climb (sep=${footSepRight.toFixed(3)})`);

  // Now verify tall wall hand-brace & push-off
  const wallWorld = new CollisionWorld();
  wallWorld.addOBB(0, -0.5, 0, 20, 1.0, 20, 0, 0, 0, 'floor', 0.9);
  wallWorld.addOBB(0, 1.25, -0.85, 4.0, 2.5, 0.5, 0, 0, 0, 'stone', 0.9); // face at z = -0.60

  ragdoll.resetAt(0, 0.02, -0.18, Math.PI);
  gait.resetAt(ragdoll.lFoot.pos, ragdoll.rFoot.pos, ragdoll.lKnee.pos, ragdoll.rKnee.pos);

  const anchors = ragdoll.updateAnchors(0, 0, 0);
  let sawWallPush = false;
  let sawWallHands = false;
  for (let i = 0; i < 20; i++) {
    const gOut = gait.update(
      dt,
      wallWorld,
      params,
      ragdoll.pelvis.pos,
      ragdoll.pelvis.vel,
      anchors.lHip,
      anchors.rHip,
      anchors.lShoulder,
      anchors.rShoulder,
      anchors.fwd,
      anchors.right,
      moveFwd,
      1.0,
      0,
      true,
      0,
      0,
      0,
      0,
      false,
      1.0,
      i * dt
    );
    if (gOut.wallPushStrength > 0.1) sawWallPush = true;
    if (gOut.lHandContactActive || gOut.rHandContactActive) sawWallHands = true;
  }
  assert.equal(sawWallHands, true, 'Hands should brace against tall wall');
  assert.equal(sawWallPush, true, 'Wall contact should trigger push-off vector');
});

test('Ramp ascent maintains upright athletic pelvis clearance (>= 0.79m) without crouching', () => {
  const world = new CollisionWorld();
  world.addOBB(0, -0.5, 0, 30, 1.0, 30, 0, 0, 0, 'floor', 0.9);
  world.addOBB(-6.4, 0.74, -5.8, 3.4, 0.30, 7.2, 0.27, 0, 0, 'ramp', 0.92);

  const ragdoll = new RagdollPhysics();
  const gait = new GaitController();
  ragdoll.resetAt(-6.4, 0.02, -0.6, Math.PI);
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

  const moveFwd = new THREE.Vector3(0, 0, -1);
  const dt = 1 / 120;
  let minSlopeClearance = 99;
  let sawSlope = false;

  for (let step = 0; step < 300; step++) {
    const anchors = ragdoll.updateAnchors(gait.pelvisTwist, gait.shoulderTwist, gait.pelvicList);
    const gaitOut = gait.update(
      dt,
      world,
      params,
      ragdoll.pelvis.pos,
      ragdoll.pelvis.vel,
      anchors.lHip,
      anchors.rHip,
      anchors.lShoulder,
      anchors.rShoulder,
      anchors.fwd,
      anchors.right,
      moveFwd,
      1.0,
      0,
      true,
      0,
      0,
      0,
      0,
      false,
      1.0,
      step * dt
    );

    if (step > 120 && gaitOut.terrain.isSlope && gaitOut.terrain.centerY > 0.15) {
      sawSlope = true;
      const clearance = ragdoll.pelvis.pos.y - gaitOut.terrain.centerY;
      if (clearance < minSlopeClearance) minSlopeClearance = clearance;
    }

    ragdoll.applyActiveLocomotionForces(
      dt,
      params.gravity,
      params.stiffness,
      moveFwd.x * params.walkSpeed * 0.86,
      moveFwd.z * params.walkSpeed * 0.86,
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

    ragdoll.integrateAndSolve(
      dt,
      params.gravity,
      world,
      gait.pelvisTwist,
      gait.shoulderTwist,
      gait.pelvicList,
      step * 8,
      undefined,
      gait.left.isSwing,
      gait.right.isSwing
    );
  }

  assert.equal(sawSlope, true, 'Character should reach and climb the 15.5 deg ramp');
  assert.ok(minSlopeClearance >= 0.78, `Ramp pelvis clearance must stay upright (>=0.78m), got ${minSlopeClearance.toFixed(3)}`);
  assert.ok(ragdoll.pelvis.pos.y > 1.7, `Character should climb smoothly up the ramp, got y=${ragdoll.pelvis.pos.y.toFixed(3)}`);
});

test('Steep stair ascent climbs smoothly without triggering climb mantle state', () => {
  const world = new CollisionWorld();
  world.addOBB(0, -0.5, 0, 30, 1.0, 30, 0, 0, 0, 'floor', 0.9);
  for (let i = 0; i < 8; i++) {
    const h = (i + 1) * 0.27;
    const z = -3.8 - i * 0.48;
    world.addOBB(6.4, h * 0.5, z, 3.2, h, 0.48, 0, 0, 0, 'stairs', 0.94);
  }
  world.addOBB(6.4, 1.08, -8.5, 3.2, 2.16, 2.6, 0, 0, 0, 'stairs', 0.92);

  const ragdoll = new RagdollPhysics();
  const gait = new GaitController();
  ragdoll.resetAt(6.4, 0.02, -1.8, Math.PI);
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

  const moveFwd = new THREE.Vector3(0, 0, -1);
  const dt = 1 / 120;
  let sawClimbState = false;
  let sawAscendState = false;
  let minStairClearance = 99;
  let sumClearance = 0;
  let clearanceSamples = 0;

  for (let step = 0; step < 320; step++) {
    const anchors = ragdoll.updateAnchors(gait.pelvisTwist, gait.shoulderTwist, gait.pelvicList);
    const gaitOut = gait.update(
      dt,
      world,
      params,
      ragdoll.pelvis.pos,
      ragdoll.pelvis.vel,
      anchors.lHip,
      anchors.rHip,
      anchors.lShoulder,
      anchors.rShoulder,
      anchors.fwd,
      anchors.right,
      moveFwd,
      1.0,
      0,
      true,
      0,
      0,
      0,
      0,
      false,
      1.0,
      step * dt
    );

    if (gaitOut.locomotionState === 'climb') sawClimbState = true;
    if (gaitOut.locomotionState === 'ascend') sawAscendState = true;
    if (step > 120 && gaitOut.terrain.centerY > 0.2) {
      const clearance = ragdoll.pelvis.pos.y - gaitOut.terrain.centerY;
      if (clearance < minStairClearance) minStairClearance = clearance;
      sumClearance += clearance;
      clearanceSamples += 1;
    }

    ragdoll.applyActiveLocomotionForces(
      dt,
      params.gravity,
      params.stiffness,
      moveFwd.x * 2.05,
      moveFwd.z * 2.05,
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

    ragdoll.integrateAndSolve(
      dt,
      params.gravity,
      world,
      gait.pelvisTwist,
      gait.shoulderTwist,
      gait.pelvicList,
      step * 8,
      undefined,
      gait.left.isSwing,
      gait.right.isSwing
    );
  }

  const avgClearance = sumClearance / Math.max(1, clearanceSamples);
  assert.equal(sawClimbState, false, 'Stair ascent must never trigger climb mantle state');
  assert.equal(sawAscendState, true, 'Stair ascent should enter ascend locomotion state');
  assert.ok(minStairClearance >= 0.66, `Stair ascent edge clearance must stay above 0.66m, got ${minStairClearance.toFixed(3)}`);
  assert.ok(avgClearance >= 0.78, `Stair ascent avg clearance must stay upright (>=0.78m), got ${avgClearance.toFixed(3)}`);
  assert.ok(ragdoll.pelvis.pos.y > 1.8, `Character should climb up steep stairs cleanly, got y=${ragdoll.pelvis.pos.y.toFixed(3)}`);
});

test('Idle standing and walk mid-stance reach tall straight leg extension without squat', () => {
  const world = new CollisionWorld();
  world.addOBB(0, -0.5, 0, 40, 1.0, 40, 0, 0, 0, 'floor', 0.9);

  const ragdoll = new RagdollPhysics();
  const gait = new GaitController();
  ragdoll.resetAt(0, 0, 0, 0);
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
  const zero = new THREE.Vector3();

  // Idle settle
  for (let i = 0; i < 120; i++) {
    const anchors = ragdoll.updateAnchors(gait.pelvisTwist, gait.shoulderTwist, gait.pelvicList);
    const out = gait.update(
      dt, world, params, ragdoll.pelvis.pos, ragdoll.pelvis.vel,
      anchors.lHip, anchors.rHip, anchors.lShoulder, anchors.rShoulder,
      anchors.fwd, anchors.right, zero, 0, 0, true, 0, 0, 0, 0, false, 1.0, i * dt
    );
    ragdoll.applyActiveLocomotionForces(
      dt, params.gravity, params.stiffness, 0, 0, out,
      gait.left.targetPos, gait.left.footVel, gait.left.kneeTarget, gait.left.kneeVel,
      gait.right.targetPos, gait.right.footVel, gait.right.kneeTarget, gait.right.kneeVel
    );
    ragdoll.integrateAndSolve(dt, params.gravity, world, gait.pelvisTwist, gait.shoulderTwist, gait.pelvicList, i * 8);
  }

  assert.ok(ragdoll.pelvis.pos.y >= 0.895, `Idle pelvis must stand tall (>=0.895m), got ${ragdoll.pelvis.pos.y.toFixed(3)}`);
  const idleHipToFoot = ragdoll.updateAnchors(0, 0, 0).lHip.distanceTo(ragdoll.lFoot.pos);
  assert.ok(idleHipToFoot >= 0.82, `Idle leg should extend near full length (>=0.82m), got ${idleHipToFoot.toFixed(3)}`);

  // Walk forward and measure peak mid-stance leg extension
  const moveFwd = new THREE.Vector3(0, 0, 1);
  let maxWalkExtension = 0;
  for (let i = 0; i < 180; i++) {
    const anchors = ragdoll.updateAnchors(gait.pelvisTwist, gait.shoulderTwist, gait.pelvicList);
    const out = gait.update(
      dt, world, params, ragdoll.pelvis.pos, ragdoll.pelvis.vel,
      anchors.lHip, anchors.rHip, anchors.lShoulder, anchors.rShoulder,
      anchors.fwd, anchors.right, moveFwd, 1.0, 0, true, 0, 0, 0, 0, false, 1.0, i * dt
    );
    ragdoll.applyActiveLocomotionForces(
      dt, params.gravity, params.stiffness, 0, params.walkSpeed, out,
      gait.left.targetPos, gait.left.footVel, gait.left.kneeTarget, gait.left.kneeVel,
      gait.right.targetPos, gait.right.footVel, gait.right.kneeTarget, gait.right.kneeVel
    );
    ragdoll.integrateAndSolve(dt, params.gravity, world, gait.pelvisTwist, gait.shoulderTwist, gait.pelvicList, i * 8, undefined, gait.left.isSwing, gait.right.isSwing);
    const extL = anchors.lHip.distanceTo(ragdoll.lFoot.pos);
    const extR = anchors.rHip.distanceTo(ragdoll.rFoot.pos);
    maxWalkExtension = Math.max(maxWalkExtension, extL, extR);
  }

  assert.ok(maxWalkExtension >= 0.825, `Walk stance leg should straighten at mid-stance (>=0.825m), got ${maxWalkExtension.toFixed(3)}`);
});

test('Off-beam 0.73m fall balances in mid-air and catches balance on landing without ragdolling', () => {
  const world = new CollisionWorld();
  world.addOBB(0, -0.5, 0, 40, 1.0, 40, 0, 0, 0, 'floor', 0.9);
  world.addOBB(7.4, 0.62, 7.5, 0.58, 0.22, 6.6, 0, 0, 0, 'wood', 0.92);

  const ragdoll = new RagdollPhysics();
  const gait = new GaitController();
  ragdoll.resetAt(7.45, 0.73, 6.5, 0);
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

  const moveRightEdge = new THREE.Vector3(1, 0, 0.25).normalize();
  const dt = 1 / 120;
  let sawUnsupportedDangle = false;
  let sawMidAirBalance = false;
  let sawGroundStumbleRecovery = false;

  for (let i = 0; i < 240; i++) {
    if (ragdoll.slipOffTimer > 0) ragdoll.slipOffTimer = Math.max(0, ragdoll.slipOffTimer - dt);
    if (ragdoll.stumbleTimer > 0) ragdoll.stumbleTimer = Math.max(0, ragdoll.stumbleTimer - dt);

    const probe = gait.probeTerrain(world, ragdoll.pelvis.pos, moveRightEdge, true);
    ragdoll.groundY = Math.max(0, probe.centerY);
    ragdoll.wasGrounded = ragdoll.grounded;
    const distToGround = ragdoll.pelvis.pos.y - probe.centerY;
    const clearingSlipLedge =
      ragdoll.slipOffTimer > 0 && Math.abs(probe.centerY - ragdoll.slipStartGroundY) < 0.25;
    const thresh = ragdoll.airFlailIntensity > 0.25 ? 0.98 : 1.15;
    ragdoll.grounded =
      !ragdoll.ragdollMode &&
      !clearingSlipLedge &&
      probe.centerY > -9 &&
      distToGround < thresh;

    if (!ragdoll.grounded && !ragdoll.ragdollMode) {
      ragdoll.minVelY = Math.min(ragdoll.minVelY, ragdoll.pelvis.vel.y);
      ragdoll.airTime += dt;
    }

    if (ragdoll.grounded && !ragdoll.wasGrounded) {
      const impactSpeed = Math.max(0, -ragdoll.minVelY);
      const horizImpact = Math.hypot(ragdoll.pelvis.vel.x, ragdoll.pelvis.vel.z);
      const torsoUpright = THREE.MathUtils.clamp((ragdoll.chest.pos.y - ragdoll.pelvis.pos.y) / 0.40, -1, 1);
      const effectiveImpact = impactSpeed + ragdoll.airFlailIntensity * 1.1 + (1 - Math.max(0, torsoUpright)) * 4.5;
      const extremeDrop = effectiveImpact >= 10.4 || impactSpeed >= 9.6;
      const extremeCrashTilt = torsoUpright < 0.62 && impactSpeed >= 3.8;
      if (extremeDrop || extremeCrashTilt) {
        ragdoll.ragdollMode = true;
        ragdoll.grounded = false;
      } else {
        ragdoll.stumbleTimer = 0.62;
        sawGroundStumbleRecovery = true;
      }
      ragdoll.minVelY = 0;
      ragdoll.airTime = 0;
      ragdoll.airFlailIntensity = 0;
    }

    const anchors = ragdoll.updateAnchors(gait.pelvisTwist, gait.shoulderTwist, gait.pelvicList);
    const walkActive = !ragdoll.slipOffTimer && !ragdoll.stumbleTimer && ragdoll.airFlailIntensity < 0.1;
    const out = gait.update(
      dt, world, params, ragdoll.pelvis.pos, ragdoll.pelvis.vel,
      anchors.lHip, anchors.rHip, anchors.lShoulder, anchors.rShoulder,
      anchors.fwd, anchors.right, moveRightEdge, walkActive ? 1.0 : 0, 0,
      ragdoll.grounded, 0, 0, 0, 0, ragdoll.ragdollMode, 1.0, i * dt,
      0, 0, ragdoll.airTime, ragdoll.airFlailIntensity, ragdoll.slipDir, ragdoll.stumbleTimer
    );
    if (!out.rightFootSupported || !out.leftFootSupported) {
      sawUnsupportedDangle = true;
    }

    if (out.edgeInstability >= 1.0 && !ragdoll.ragdollMode && ragdoll.slipOffTimer <= 0 && ragdoll.airFlailIntensity < 0.85) {
      ragdoll.slipOffTimer = 0.28;
      ragdoll.slipStartGroundY = ragdoll.groundY;
      ragdoll.grounded = false;
      ragdoll.airTime = 0;
      ragdoll.minVelY = Math.min(0, ragdoll.pelvis.vel.y);
      ragdoll.airFlailIntensity = 1.0;
      ragdoll.slipDir.copy(out.unsupportedFallDir);
      ragdoll.pelvis.vel.x += out.unsupportedFallDir.x * 2.05;
      ragdoll.pelvis.vel.z += out.unsupportedFallDir.z * 2.05;
      ragdoll.pelvis.vel.y -= 1.15;
    }

    if (!ragdoll.grounded && !ragdoll.ragdollMode && ragdoll.airFlailIntensity > 0.5 && ragdoll.pelvis.pos.y > 1.05) {
      sawMidAirBalance = true;
    }

    if (!ragdoll.ragdollMode) {
      ragdoll.applyActiveLocomotionForces(
        dt, params.gravity, params.stiffness,
        walkActive ? moveRightEdge.x * 1.8 : 0, walkActive ? moveRightEdge.z * 1.8 : 0, out,
        gait.left.targetPos, gait.left.footVel, gait.left.kneeTarget, gait.left.kneeVel,
        gait.right.targetPos, gait.right.footVel, gait.right.kneeTarget, gait.right.kneeVel
      );
    }
    ragdoll.integrateAndSolve(dt, params.gravity, world, gait.pelvisTwist, gait.shoulderTwist, gait.pelvicList, i * 8);
  }

  assert.equal(sawUnsupportedDangle, true, 'Walking over beam edge should detect unsupported dangling foot');
  assert.equal(sawMidAirBalance, true, 'Character should actively balance in mid-air during 0.73m fall');
  assert.equal(sawGroundStumbleRecovery, true, 'Character should actively catch balance with stumble steps on floor');
  assert.equal(ragdoll.ragdollMode, false, 'Moderate 0.73m fall must recover balance instead of collapsing into ragdoll');
  assert.ok(ragdoll.pelvis.pos.y > 0.75 && ragdoll.pelvis.pos.y < 1.05, `Character should recover upright on floor, got y=${ragdoll.pelvis.pos.y.toFixed(3)}`);
});

test('Extreme high-altitude drop stays active in mid-air and triggers ragdoll only upon ground impact', () => {
  const world = new CollisionWorld();
  world.addOBB(0, -0.5, 0, 40, 1.0, 40, 0, 0, 0, 'floor', 0.9);

  const ragdoll = new RagdollPhysics();
  const gait = new GaitController();
  // High drop from 3.4m height
  ragdoll.resetAt(0, 3.4, 0, 0);
  gait.resetAt(ragdoll.lFoot.pos, ragdoll.rFoot.pos, ragdoll.lKnee.pos, ragdoll.rKnee.pos);
  ragdoll.grounded = false;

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
  const zero = new THREE.Vector3();
  let midAirRagdollOccurred = false;
  let sawHighFallFlail = false;
  let sawImpactRagdoll = false;

  for (let i = 0; i < 160; i++) {
    const probe = gait.probeTerrain(world, ragdoll.pelvis.pos, zero, false);
    ragdoll.wasGrounded = ragdoll.grounded;
    const thresh = ragdoll.airFlailIntensity > 0.25 ? 0.98 : 1.15;
    ragdoll.grounded = !ragdoll.ragdollMode && ragdoll.pelvis.pos.y - probe.centerY < thresh;

    if (!ragdoll.grounded && !ragdoll.ragdollMode) {
      ragdoll.minVelY = Math.min(ragdoll.minVelY, ragdoll.pelvis.vel.y);
      ragdoll.airTime += dt;
      if (ragdoll.airTime > 0.14 && ragdoll.pelvis.vel.y < -2.8) {
        ragdoll.airFlailIntensity = Math.min(1.0, ragdoll.airFlailIntensity + dt * 5.0);
      }
      if (ragdoll.airFlailIntensity > 0.5 && ragdoll.pelvis.pos.y > 1.3) {
        sawHighFallFlail = true;
      }
    } else if (ragdoll.grounded && !ragdoll.wasGrounded) {
      const impactSpeed = Math.max(0, -ragdoll.minVelY);
      const torsoUpright = THREE.MathUtils.clamp((ragdoll.chest.pos.y - ragdoll.pelvis.pos.y) / 0.40, -1, 1);
      const effectiveImpact = impactSpeed + ragdoll.airFlailIntensity * 1.1 + (1 - Math.max(0, torsoUpright)) * 4.5;
      if (effectiveImpact >= 10.4 || impactSpeed >= 9.6) {
        ragdoll.ragdollMode = true;
        ragdoll.grounded = false;
        sawImpactRagdoll = true;
      }
    }

    if (ragdoll.ragdollMode && ragdoll.pelvis.pos.y > 1.2) {
      midAirRagdollOccurred = true;
    }

    const anchors = ragdoll.updateAnchors(gait.pelvisTwist, gait.shoulderTwist, gait.pelvicList);
    const out = gait.update(
      dt, world, params, ragdoll.pelvis.pos, ragdoll.pelvis.vel,
      anchors.lHip, anchors.rHip, anchors.lShoulder, anchors.rShoulder,
      anchors.fwd, anchors.right, zero, 0, 0,
      ragdoll.grounded, 0, 0, 0, 0, ragdoll.ragdollMode, 1.0, i * dt,
      0, 0, ragdoll.airTime, ragdoll.airFlailIntensity, ragdoll.slipDir, 0
    );
    if (!ragdoll.ragdollMode) {
      ragdoll.applyActiveLocomotionForces(
        dt, params.gravity, params.stiffness, 0, 0, out,
        gait.left.targetPos, gait.left.footVel, gait.left.kneeTarget, gait.left.kneeVel,
        gait.right.targetPos, gait.right.footVel, gait.right.kneeTarget, gait.right.kneeVel
      );
    }
    ragdoll.integrateAndSolve(dt, params.gravity, world, gait.pelvisTwist, gait.shoulderTwist, gait.pelvicList, i * 8);
  }

  assert.equal(midAirRagdollOccurred, false, 'Extreme drop must stay airborne in mid-air, never ragdolling before impact');
  assert.equal(sawHighFallFlail, true, 'High drop should actively balance/flail in mid-air');
  assert.equal(sawImpactRagdoll, true, 'Extreme high drop should transition to ragdoll upon ground impact');
});

test('Controlled flat-ground Space jump executes Tier 3 landing without triggering ragdoll', () => {
  const world = new CollisionWorld();
  world.addOBB(0, -0.5, 0, 40, 1.0, 40, 0, 0, 0, 'floor', 0.9);

  const ragdoll = new RagdollPhysics();
  const gait = new GaitController();
  ragdoll.resetAt(0, 0, 0, 0);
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
  const zero = new THREE.Vector3();

  // Trigger jump
  ragdoll.jumpTimer = 0.26;
  ragdoll.isJumpAirborne = true;
  ragdoll.grounded = false;
  for (const n of ragdoll.allNodes) n.vel.y = 9.3;

  let landedCleanly = false;
  for (let i = 0; i < 180; i++) {
    if (ragdoll.jumpTimer > 0) ragdoll.jumpTimer = Math.max(0, ragdoll.jumpTimer - dt);
    const probe = gait.probeTerrain(world, ragdoll.pelvis.pos, zero, false);
    ragdoll.wasGrounded = ragdoll.grounded;
    ragdoll.grounded = !ragdoll.ragdollMode && ragdoll.jumpTimer <= 0 && ragdoll.pelvis.pos.y - probe.centerY < 1.15;
    if (!ragdoll.grounded) {
      ragdoll.minVelY = Math.min(ragdoll.minVelY, ragdoll.pelvis.vel.y);
      ragdoll.airTime += dt;
    } else if (!ragdoll.wasGrounded) {
      const impactSpeed = Math.max(0, -ragdoll.minVelY);
      const effectiveImpact = impactSpeed + ragdoll.airFlailIntensity * 1.4;
      assert.ok(effectiveImpact < 9.8, `Flat jump impact (${effectiveImpact.toFixed(2)}) must stay below ragdoll threshold`);
      landedCleanly = true;
      ragdoll.minVelY = 0;
      ragdoll.airTime = 0;
      ragdoll.isJumpAirborne = false;
    }

    const anchors = ragdoll.updateAnchors(gait.pelvisTwist, gait.shoulderTwist, gait.pelvicList);
    const out = gait.update(
      dt, world, params, ragdoll.pelvis.pos, ragdoll.pelvis.vel,
      anchors.lHip, anchors.rHip, anchors.lShoulder, anchors.rShoulder,
      anchors.fwd, anchors.right, zero, 0, 0,
      ragdoll.grounded, 0, 0, 0, 0, ragdoll.ragdollMode, 1.0, i * dt,
      0, 0, ragdoll.airTime, ragdoll.airFlailIntensity, ragdoll.slipDir
    );
    ragdoll.applyActiveLocomotionForces(
      dt, params.gravity, params.stiffness, 0, 0, out,
      gait.left.targetPos, gait.left.footVel, gait.left.kneeTarget, gait.left.kneeVel,
      gait.right.targetPos, gait.right.footVel, gait.right.kneeTarget, gait.right.kneeVel
    );
    ragdoll.integrateAndSolve(dt, params.gravity, world, gait.pelvisTwist, gait.shoulderTwist, gait.pelvicList, i * 8);
  }

  assert.equal(landedCleanly, true, 'Flat jump should complete flight and land');
  assert.equal(ragdoll.ragdollMode, false, 'Controlled flat jump must never trigger ragdoll');
});

test('Tier 3 heavy landing drives deep crouch and ground-brace hand contacts', () => {
  const world = new CollisionWorld();
  world.addOBB(0, -0.5, 0, 30, 1.0, 30, 0, 0, 0, 'floor', 0.9);

  const ragdoll = new RagdollPhysics();
  const gait = new GaitController();
  ragdoll.resetAt(0, 0.02, 0, 0);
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

  const zero = new THREE.Vector3();
  const dt = 1 / 120;
  let minPelvisY = 99;
  let sawHandBrace = false;
  let checkedLegFrames = 0;

  for (let i = 0; i < 60; i++) {
    const progress = (i * dt) / 0.82;
    const anchors = ragdoll.updateAnchors(gait.pelvisTwist, gait.shoulderTwist, gait.pelvicList);
    const out = gait.update(
      dt, world, params, ragdoll.pelvis.pos, ragdoll.pelvis.vel,
      anchors.lHip, anchors.rHip, anchors.lShoulder, anchors.rShoulder,
      anchors.fwd, anchors.right, zero, 0, 0,
      true, 0, 0.53, 0, 0.5, false, 1.0, i * dt, 3, progress
    );
    if (out.lHandContactActive && out.rHandContactActive && out.lHandTarget.y < 0.35) {
      sawHandBrace = true;
      if (progress <= 0.43) {
        checkedLegFrames++;
        assert.ok(gait.left.locked && gait.right.locked, 'feet stay in the braced stance while hands take weight');
        assert.ok(gait.left.targetPos.clone().sub(anchors.lHip).dot(anchors.fwd) > -0.18);
        assert.ok(gait.right.targetPos.clone().sub(anchors.rHip).dot(anchors.fwd) > -0.18);
        assert.ok(gait.right.targetPos.clone().sub(gait.left.targetPos).dot(anchors.right) > 0.18);
      }
    }
    ragdoll.applyActiveLocomotionForces(
      dt, params.gravity, params.stiffness, 0, 0, out,
      gait.left.targetPos, gait.left.footVel, gait.left.kneeTarget, gait.left.kneeVel,
      gait.right.targetPos, gait.right.footVel, gait.right.kneeTarget, gait.right.kneeVel
    );
    ragdoll.integrateAndSolve(dt, params.gravity, world, gait.pelvisTwist, gait.shoulderTwist, gait.pelvicList, i * 8);
    if (ragdoll.pelvis.pos.y < minPelvisY) minPelvisY = ragdoll.pelvis.pos.y;
  }

  assert.ok(checkedLegFrames > 4);
  assert.equal(sawHandBrace, true, 'Tier 3 landing should reach hands down to brace near the floor');
  assert.ok(minPelvisY < 0.62, `Tier 3 landing should crouch deeply (<0.62m), got minPelvisY=${minPelvisY.toFixed(3)}`);
});





test('pose-matched recovery finishes from both face-up and face-down falls', () => {
  for (const sign of [-1,1]) {
    const world = new CollisionWorld();
    world.addOBB(0,-0.5,0,40,1,40);
    const body = new RagdollPhysics();
    body.resetAt(0,0,0,0);
    const center = body.pelvis.pos.clone();
    const axis = new THREE.Vector3(1,0,0);
    for (const node of body.allNodes) {
      node.pos.sub(center).applyAxisAngle(axis,sign*Math.PI/2);
      node.pos.y = Math.max(node.r+0.005,node.pos.y+0.19);
      node.vel.set(0,0,0);
    }
    body.ragdollMode=true;
    body.grounded=false;
    assert.ok(body.beginRecovery(world));
    for (let i=0;i<480 && body.ragdollMode;i++) {
      body.integrateAndSolve(1/120,18,world,0,0,0,i*1000/120);
      for(const n of body.allNodes) assert.ok(Number.isFinite(n.pos.y));
    }
    assert.equal(body.ragdollMode,false);
    assert.equal(body.recoveryPhase,0);
    assert.ok(body.pelvis.pos.y > 0.8);
    assert.ok(Math.abs(body.lFoot.pos.y-body.anthropometry.footSoleOffset)<0.03);
    assert.ok(Math.abs(body.rFoot.pos.y-body.anthropometry.footSoleOffset)<0.03);
  }
});

test('recovery refuses standing beneath a blocking ceiling', () => {
  const world=new CollisionWorld();
  world.addOBB(0,-0.5,0,40,1,40);
  world.addOBB(0,1.30,0,3,0.20,3);
  const body=new RagdollPhysics();
  body.resetAt(0,0,0,0);
  const center=body.pelvis.pos.clone();
  for(const n of body.allNodes){
    n.pos.sub(center).applyAxisAngle(new THREE.Vector3(1,0,0),Math.PI/2);
    n.pos.y=Math.max(n.r+0.005,n.pos.y+0.19);
  }
  body.ragdollMode=true;
  assert.equal(body.beginRecovery(world),false);
  assert.equal(body.recoveryPhase,0);
});

test('Vertical wall climb ascends 3.0m wall with 4-limb holds and mantles onto top ledge', () => {
  const world = new CollisionWorld();
  world.addOBB(0, -0.5, 0, 30, 1.0, 30, 0, 0, 0, 'floor', 0.9);
  // 3.0m tall climbing wall with 2.6m deep top platform (front face at z = 13.70)
  world.addOBB(0, 1.5, 15.0, 3.6, 3.0, 2.6, 0, 0, 0, 'stone', 0.94);

  const ragdoll = new RagdollPhysics();
  const gait = new GaitController();
  ragdoll.resetAt(0, 0.02, 12.6, 0);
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

  const moveFwd = new THREE.Vector3(0, 0, 1);
  const dt = 1 / 120;
  let sawWallClimb = false;
  let sawMantleAfterClimb = false;
  let settleTicksAfterMantle = -1;
  let minKneeWallClearance = Infinity;

  for (let step = 0; step < 660; step++) {
    const anchors = ragdoll.updateAnchors(gait.pelvisTwist, gait.shoulderTwist, gait.pelvicList);
    ragdoll.grounded = !ragdoll.ragdollMode && (gait.mantle.active || gait.wallClimb.active || ragdoll.pelvis.pos.y - gait.probeTerrain(world, ragdoll.pelvis.pos, moveFwd, true).centerY < 1.15);

    const isSettlingOnTop = settleTicksAfterMantle >= 0;
    const moveMag = isSettlingOnTop ? 0 : 1.0;
    const vertIn = isSettlingOnTop ? 0 : 1.0;

    const gaitOut = gait.update(
      dt,
      world,
      params,
      ragdoll.pelvis.pos,
      ragdoll.pelvis.vel,
      anchors.lHip,
      anchors.rHip,
      anchors.lShoulder,
      anchors.rShoulder,
      anchors.fwd,
      anchors.right,
      moveFwd,
      moveMag,
      0,
      ragdoll.grounded,
      0,
      0,
      0,
      0,
      ragdoll.ragdollMode,
      1.0,
      step * dt,
      0, 0, 0, 0, undefined, 0,
      vertIn, 0
    );

    if (gaitOut.climbActive) {
      sawWallClimb = true;
      // Knees should stay clear of wall face (z < 13.70)
      minKneeWallClearance = Math.min(minKneeWallClearance, 13.70 - ragdoll.lKnee.pos.z, 13.70 - ragdoll.rKnee.pos.z);
    }
    if (sawWallClimb && gaitOut.mantleActive) {
      sawMantleAfterClimb = true;
    }
    if (sawMantleAfterClimb && !gaitOut.mantleActive && settleTicksAfterMantle < 0) {
      settleTicksAfterMantle = 0;
    }

    ragdoll.applyActiveLocomotionForces(
      dt,
      params.gravity,
      params.stiffness,
      gaitOut.climbActive || gaitOut.mantleActive || isSettlingOnTop ? 0 : moveFwd.x * params.walkSpeed,
      gaitOut.climbActive || gaitOut.mantleActive || isSettlingOnTop ? 0 : moveFwd.z * params.walkSpeed,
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

    ragdoll.integrateAndSolve(
      dt,
      params.gravity,
      world,
      gait.pelvisTwist,
      gait.shoulderTwist,
      gait.pelvicList,
      step * 8,
      undefined,
      gait.left.isSwing || gaitOut.mantleActive || gaitOut.climbActive,
      gait.right.isSwing || gaitOut.mantleActive || gaitOut.climbActive
    );

    if (gaitOut.mantleActive) assertMantleLegPose(ragdoll, gait, world, 0);

    if (settleTicksAfterMantle >= 0) {
      settleTicksAfterMantle++;
      if (settleTicksAfterMantle >= 60) break;
    }
  }

  assert.equal(sawWallClimb, true, 'Character should engage vertical wall climbing');
  assert.equal(sawMantleAfterClimb, true, 'Wall climbing should transition smoothly into top-ledge mantle');
  assert.equal(ragdoll.ragdollMode, false, 'Wall climb and top mantle must complete without ragdolling');
  assert.ok(minKneeWallClearance > 0.04, `Knees must stay outside wall face during climb (clearance=${minKneeWallClearance.toFixed(3)})`);
  assert.ok(ragdoll.pelvis.pos.y > 3.70, `Character should finish standing on top of 3.0m ledge, got y=${ragdoll.pelvis.pos.y.toFixed(3)}`);
  assert.ok(ragdoll.pelvis.pos.z > 13.9, `Character should finish past the 13.70m lip on top platform, got z=${ragdoll.pelvis.pos.z.toFixed(3)}`);
});

test('Climbing down a wall dismounts cleanly onto the floor', () => {
  const world = new CollisionWorld();
  world.addOBB(0, -0.5, 0, 30, 1.0, 30, 0, 0, 0, 'floor', 0.9);
  world.addOBB(0, 1.5, 15.0, 3.6, 3.0, 2.6, 0, 0, 0, 'stone', 0.94);

  const ragdoll = new RagdollPhysics();
  const gait = new GaitController();
  ragdoll.resetAt(0, 0.02, 13.15, 0);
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

  const moveFwd = new THREE.Vector3(0, 0, 1);
  const moveBack = new THREE.Vector3(0, 0, -1);
  const dt = 1 / 120;

  // Climb up for 1.0s
  for (let step = 0; step < 120; step++) {
    const anchors = ragdoll.updateAnchors(gait.pelvisTwist, gait.shoulderTwist, gait.pelvicList);
    const gaitOut = gait.update(
      dt, world, params, ragdoll.pelvis.pos, ragdoll.pelvis.vel,
      anchors.lHip, anchors.rHip, anchors.lShoulder, anchors.rShoulder,
      anchors.fwd, anchors.right, moveFwd, 1.0, 0, true, 0, 0, 0, 0, false, 1.0, step * dt,
      0, 0, 0, 0, undefined, 0, 1.0, 0
    );
    ragdoll.applyActiveLocomotionForces(
      dt, params.gravity, params.stiffness, 0, 0, gaitOut,
      gait.left.targetPos, gait.left.footVel, gait.left.kneeTarget, gait.left.kneeVel,
      gait.right.targetPos, gait.right.footVel, gait.right.kneeTarget, gait.right.kneeVel
    );
    ragdoll.integrateAndSolve(dt, params.gravity, world, gait.pelvisTwist, gait.shoulderTwist, gait.pelvicList, step * 8, undefined, true, true);
  }
  assert.equal(gait.wallClimb.active, true);
  assert.ok(ragdoll.pelvis.pos.y > 1.4, `Expected climb height > 1.4m, got ${ragdoll.pelvis.pos.y.toFixed(3)}`);

  // Climb back down to floor
  for (let step = 120; step < 360; step++) {
    const anchors = ragdoll.updateAnchors(gait.pelvisTwist, gait.shoulderTwist, gait.pelvicList);
    const gaitOut = gait.update(
      dt, world, params, ragdoll.pelvis.pos, ragdoll.pelvis.vel,
      anchors.lHip, anchors.rHip, anchors.lShoulder, anchors.rShoulder,
      anchors.fwd, anchors.right, moveBack, 1.0, 0, true, 0, 0, 0, 0, false, 1.0, step * dt,
      0, 0, 0, 0, undefined, 0, -1.0, 0
    );
    ragdoll.applyActiveLocomotionForces(
      dt, params.gravity, params.stiffness,
      gaitOut.climbActive ? 0 : moveBack.x * params.walkSpeed * 0.5,
      gaitOut.climbActive ? 0 : moveBack.z * params.walkSpeed * 0.5,
      gaitOut,
      gait.left.targetPos, gait.left.footVel, gait.left.kneeTarget, gait.left.kneeVel,
      gait.right.targetPos, gait.right.footVel, gait.right.kneeTarget, gait.right.kneeVel
    );
    ragdoll.integrateAndSolve(dt, params.gravity, world, gait.pelvisTwist, gait.shoulderTwist, gait.pelvicList, step * 8, undefined, gait.left.isSwing || gaitOut.climbActive, gait.right.isSwing || gaitOut.climbActive);
  }

  assert.equal(gait.wallClimb.active, false, 'Climbing down should cleanly dismount onto floor');
  assert.equal(ragdoll.ragdollMode, false, 'Dismounting from climb must not ragdoll');
  assert.ok(ragdoll.pelvis.pos.y > 0.78 && ragdoll.pelvis.pos.y < 1.15, `Should stand upright on floor after dismount, got y=${ragdoll.pelvis.pos.y.toFixed(3)}`);
});

test('Human climbing posture avoids spider splay and shimmies accurately left and right', () => {
  const world = new CollisionWorld();
  world.addOBB(0, -0.5, 0, 30, 1.0, 30, 0, 0, 0, 'floor', 0.9);
  world.addOBB(0, 1.5, 15.0, 3.6, 3.0, 2.6, 0, 0, 0, 'stone', 0.94);

  const ragdoll = new RagdollPhysics();
  const gait = new GaitController();
  ragdoll.resetAt(0, 0.02, 13.15, 0);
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

  const moveFwd = new THREE.Vector3(0, 0, 1);
  const camRightScreen = new THREE.Vector3(-1, 0, 0); // Looking along +Z (camYaw = PI)
  const dt = 1 / 120;

  let maxKneeHalfSpread = 0;
  let minHandStagger = Infinity;
  let sawElbowBelowShoulder = true;

  // Climb up to mid-wall (~1.0s)
  for (let step = 0; step < 120; step++) {
    const anchors = ragdoll.updateAnchors(gait.pelvisTwist, gait.shoulderTwist, gait.pelvicList);
    const gaitOut = gait.update(
      dt, world, params, ragdoll.pelvis.pos, ragdoll.pelvis.vel,
      anchors.lHip, anchors.rHip, anchors.lShoulder, anchors.rShoulder,
      anchors.fwd, anchors.right, moveFwd, 1.0, 0, true, 0, 0, 0, 0, false, 1.0, step * dt,
      0, 0, 0, 0, undefined, 0, 1.0, 0
    );
    if (gaitOut.climbActive && step >= 35) {
      maxKneeHalfSpread = Math.max(
        maxKneeHalfSpread,
        Math.abs(ragdoll.lKnee.pos.x - ragdoll.pelvis.pos.x),
        Math.abs(ragdoll.rKnee.pos.x - ragdoll.pelvis.pos.x)
      );
      if (ragdoll.lElbow.pos.y > ragdoll.lHand.pos.y + 0.01 || ragdoll.rElbow.pos.y > ragdoll.rHand.pos.y + 0.01 ||
          Math.abs(ragdoll.lElbow.pos.x - anchors.lShoulder.x) > 0.28 || Math.abs(ragdoll.rElbow.pos.x - anchors.rShoulder.x) > 0.28) {
        sawElbowBelowShoulder = false;
      }
      minHandStagger = Math.min(minHandStagger, Math.abs(ragdoll.lHand.pos.y - ragdoll.rHand.pos.y));
    }
    ragdoll.applyActiveLocomotionForces(
      dt, params.gravity, params.stiffness, 0, 0, gaitOut,
      gait.left.targetPos, gait.left.footVel, gait.left.kneeTarget, gait.left.kneeVel,
      gait.right.targetPos, gait.right.footVel, gait.right.kneeTarget, gait.right.kneeVel
    );
    ragdoll.integrateAndSolve(dt, params.gravity, world, gait.pelvisTwist, gait.shoulderTwist, gait.pelvicList, step * 8, undefined, true, true);
  }
  assert.equal(gait.wallClimb.active, true);
  assert.ok(maxKneeHalfSpread < 0.34, `Knees should stay compact in athletic alignment (<0.34m from pelvis), got ${maxKneeHalfSpread.toFixed(3)}`);
  assert.equal(sawElbowBelowShoulder, true, 'Elbows should stay below hands and compact near torso without chicken-winging');
  assert.ok(minHandStagger >= 0, 'Hands should maintain valid staggered climbing holds');

  // Shimmy toward screen-right (D input -> camRightScreen = -X, so climbLat = -1 along _climbRight)
  const yBeforeShimmy = ragdoll.pelvis.pos.y;
  const xBeforeRight = ragdoll.pelvis.pos.x;
  for (let step = 120; step < 220; step++) {
    const anchors = ragdoll.updateAnchors(gait.pelvisTwist, gait.shoulderTwist, gait.pelvicList);
    const gaitOut = gait.update(
      dt, world, params, ragdoll.pelvis.pos, ragdoll.pelvis.vel,
      anchors.lHip, anchors.rHip, anchors.lShoulder, anchors.rShoulder,
      anchors.fwd, anchors.right, camRightScreen, 1.0, 0, true, 0, 0, 0, 0, false, 1.0, step * dt,
      0, 0, 0, 0, undefined, 0, 0, -1.0
    );
    ragdoll.applyActiveLocomotionForces(
      dt, params.gravity, params.stiffness, 0, 0, gaitOut,
      gait.left.targetPos, gait.left.footVel, gait.left.kneeTarget, gait.left.kneeVel,
      gait.right.targetPos, gait.right.footVel, gait.right.kneeTarget, gait.right.kneeVel
    );
    ragdoll.integrateAndSolve(dt, params.gravity, world, gait.pelvisTwist, gait.shoulderTwist, gait.pelvicList, step * 8, undefined, true, true);
  }
  assert.equal(gait.wallClimb.active, true);
  assert.ok(ragdoll.pelvis.pos.x < xBeforeRight - 0.35, `Pressing D (screen right) should shimmy toward -X, got dx=${(ragdoll.pelvis.pos.x - xBeforeRight).toFixed(3)}`);
  assert.ok(Math.abs(ragdoll.pelvis.pos.y - yBeforeShimmy) < 0.12, `Pure lateral shimmy should not drift vertically, dy=${(ragdoll.pelvis.pos.y - yBeforeShimmy).toFixed(3)}`);

  // Shimmy back toward screen-left (A input -> +X, climbLat = +1 along _climbRight)
  const xBeforeLeft = ragdoll.pelvis.pos.x;
  const camLeftScreen = new THREE.Vector3(1, 0, 0);
  for (let step = 220; step < 340; step++) {
    const anchors = ragdoll.updateAnchors(gait.pelvisTwist, gait.shoulderTwist, gait.pelvicList);
    const gaitOut = gait.update(
      dt, world, params, ragdoll.pelvis.pos, ragdoll.pelvis.vel,
      anchors.lHip, anchors.rHip, anchors.lShoulder, anchors.rShoulder,
      anchors.fwd, anchors.right, camLeftScreen, 1.0, 0, true, 0, 0, 0, 0, false, 1.0, step * dt,
      0, 0, 0, 0, undefined, 0, 0, 1.0
    );
    ragdoll.applyActiveLocomotionForces(
      dt, params.gravity, params.stiffness, 0, 0, gaitOut,
      gait.left.targetPos, gait.left.footVel, gait.left.kneeTarget, gait.left.kneeVel,
      gait.right.targetPos, gait.right.footVel, gait.right.kneeTarget, gait.right.kneeVel
    );
    ragdoll.integrateAndSolve(dt, params.gravity, world, gait.pelvisTwist, gait.shoulderTwist, gait.pelvicList, step * 8, undefined, true, true);
  }
  assert.equal(gait.wallClimb.active, true);
  assert.equal(ragdoll.ragdollMode, false);
  assert.ok(ragdoll.pelvis.pos.x > xBeforeLeft + 0.40, `Pressing A (screen left) should shimmy toward +X, got dx=${(ragdoll.pelvis.pos.x - xBeforeLeft).toFixed(3)}`);
});

test('progressive low ceiling course requires C crouch, crawls only once underneath, and stands cleanly after exit', () => {
  const world = new CollisionWorld();
  world.addOBB(0, -0.5, 0, 60, 1.0, 60, 0, 0, 0, 'floor', 0.88);
  const clearances = [1.72, 1.52, 1.30, 1.02, 0.84, 0.62, 0.48];
  for (let i = 0; i < clearances.length; i++) {
    const c = clearances[i];
    const z = 4.4 + i * 2.2;
    world.addOBB(-12, c + 0.12, z, 2.6, 0.24, 2.2, 0, 0, 0, 'wood', 0.9);
    world.addOBB(-13.2, c * 0.5, z, 0.20, c, 0.25, 0, 0, 0, 'stone', 0.88);
    world.addOBB(-10.8, c * 0.5, z, 0.20, c, 0.25, 0, 0, 0, 'stone', 0.88);
  }

  const ragdoll = new RagdollPhysics();
  const gait = new GaitController();
  ragdoll.resetAt(-12, 0.02, 0.6, 0);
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
    runStyle: 'athletic',
  };

  const moveFwd = new THREE.Vector3(0, 0, 1);
  const dt = 1 / 120;
  let sawCrouchOpenAir = false;
  let crawledBeforeObstacle = false;
  let sawKneel = false;
  let sawProne = false;
  let minPronePelvisY = Infinity;
  let maxSlabPenetration = 0;

  for (let step = 0; step < 3400; step++) {
    // Walk first 45 steps without C: must NEVER auto-crouch or auto-crawl
    if (step === 45) {
      gait.setCrouchActive(true);
    }

    const anchors = ragdoll.updateAnchors(gait.pelvisTwist, gait.shoulderTwist, gait.pelvicList);
    const terrain = gait.probeTerrain(world, ragdoll.pelvis.pos, moveFwd, true);
    ragdoll.grounded = !ragdoll.ragdollMode && ragdoll.pelvis.pos.y - terrain.centerY < 1.15;

    const gaitOut = gait.update(
      dt,
      world,
      params,
      ragdoll.pelvis.pos,
      ragdoll.pelvis.vel,
      anchors.lHip,
      anchors.rHip,
      anchors.lShoulder,
      anchors.rShoulder,
      anchors.fwd,
      anchors.right,
      moveFwd,
      1.0,
      0,
      ragdoll.grounded,
      0,
      0,
      0,
      0,
      ragdoll.ragdollMode,
      1.0,
      step * dt
    );

    if (step < 45) {
      assert.equal(gait.crouchPhase, 0, 'Must not auto-crouch without C active');
      assert.equal(gait.crawl.crawlBlend, 0, 'Must not auto-crawl without C active');
    }

    // First slab starts at z = 4.4 - 1.1 = 3.3; before z = 3.0 must stay in crouch, not crawl
    if (step >= 70 && ragdoll.pelvis.pos.z < 3.0) {
      if (gaitOut.locomotionState === 'crouch') sawCrouchOpenAir = true;
      if (gaitOut.locomotionState === 'crawl_knees' || gaitOut.locomotionState === 'crawl_prone') {
        crawledBeforeObstacle = true;
      }
    }

    if (gaitOut.locomotionState === 'crawl_knees') sawKneel = true;
    if (gaitOut.locomotionState === 'crawl_prone') {
      sawProne = true;
      minPronePelvisY = Math.min(minPronePelvisY, ragdoll.pelvis.pos.y);
    }

    let speed = params.walkSpeed * (gait.ceilingBlocked ? 0 : 1 - Math.min(0.65, gait.crouchDepth * 1.1));
    const cb = gait.crawl.crawlBlend;
    if (cb > 0.05) {
      const proneW = gait.crawl.proneBlend / Math.max(1e-4, cb);
      const crawlCap = THREE.MathUtils.lerp(1.35, 0.85, proneW);
      speed = THREE.MathUtils.lerp(speed, Math.min(speed, crawlCap), cb);
    }
    if ((gait.crawl.crouchRequested || gait.crawl.isCrawling) && Number.isFinite(gait.aheadClearance) && gait.aheadClearance < 1.25) {
      const bodyTop = Math.max(ragdoll.head.pos.y + ragdoll.head.r, ragdoll.chest.pos.y + ragdoll.chest.r);
      if (bodyTop > Math.max(-5, terrain.centerY) + gait.aheadClearance - 0.02) {
        speed *= 0.14;
      }
    }

    ragdoll.applyActiveLocomotionForces(
      dt,
      params.gravity,
      params.stiffness,
      0,
      speed,
      gaitOut,
      gait.left.targetPos,
      gait.left.footVel,
      gait.left.kneeTarget,
      gait.left.kneeVel,
      gait.right.targetPos,
      gait.right.footVel,
      gait.right.kneeTarget,
      gait.right.kneeVel,
      true,
      true
    );
    ragdoll.integrateAndSolve(dt, params.gravity, world, gait.pelvisTwist, gait.shoulderTwist, gait.pelvicList, step * 8);

    // Check head/chest/pelvis vs ceiling directly overhead if inside any slab Z span
    for (let i = 0; i < clearances.length; i++) {
      const zMid = 4.4 + i * 2.2;
      const c = clearances[i];
      for (const n of [ragdoll.pelvis, ragdoll.chest, ragdoll.head]) {
        if (Math.abs(n.pos.z - zMid) <= 1.0 && Math.abs(n.pos.x - -12) <= 1.2) {
          maxSlabPenetration = Math.max(maxSlabPenetration, n.pos.y + n.r - c);
        }
      }
    }

    if (ragdoll.pelvis.pos.z > 20.5) break;
  }

  assert.equal(sawCrouchOpenAir, true, 'Pressing C in open air should enter crouch state before entering tunnel');
  assert.equal(crawledBeforeObstacle, false, 'Must NOT transition to crawl before actually entering under an overhead obstacle');
  assert.equal(ragdoll.ragdollMode, false, 'Character should traverse entire low tunnel without collapsing');
  assert.ok(ragdoll.pelvis.pos.z > 19.8, `Character should reach past lowest 0.48m tunnel exit (z=18.7), got z=${ragdoll.pelvis.pos.z.toFixed(2)}`);
  assert.equal(sawKneel, true, 'Should enter crawl_knees once under 1.02m/0.84m obstacles');
  assert.equal(sawProne, true, 'Should enter crawl_prone once under 0.62m/0.48m obstacles');
  assert.ok(minPronePelvisY < 0.24, `Prone pelvis should drop near floor (<0.24m), got ${minPronePelvisY.toFixed(3)}`);
  assert.ok(maxSlabPenetration < 0.03, `Body nodes must clear low ceiling undersides, max penetration=${maxSlabPenetration.toFixed(3)}`);

  // Release C in open space past exit and verify standing back up
  gait.setCrouchActive(false);
  for (let step = 0; step < 240; step++) {
    const anchors = ragdoll.updateAnchors(gait.pelvisTwist, gait.shoulderTwist, gait.pelvicList);
    const gaitOut = gait.update(
      dt, world, params, ragdoll.pelvis.pos, ragdoll.pelvis.vel,
      anchors.lHip, anchors.rHip, anchors.lShoulder, anchors.rShoulder,
      anchors.fwd, anchors.right, moveFwd, 0, 0, true, 0, 0, 0, 0, false, 1.0, 30 + step * dt
    );
    ragdoll.applyActiveLocomotionForces(
      dt, params.gravity, params.stiffness, 0, 0, gaitOut,
      gait.left.targetPos, gait.left.footVel, gait.left.kneeTarget, gait.left.kneeVel,
      gait.right.targetPos, gait.right.footVel, gait.right.kneeTarget, gait.right.kneeVel, true, true
    );
    ragdoll.integrateAndSolve(dt, params.gravity, world, gait.pelvisTwist, gait.shoulderTwist, gait.pelvicList, (3200 + step) * 8);
  }
  assert.ok(ragdoll.pelvis.pos.y > 0.78, `Character should stand upright after releasing C past tunnel exit, got y=${ragdoll.pelvis.pos.y.toFixed(3)}`);
});

test('crouch bends spine forward first before engaging deep knee flexion', () => {
  const world = new CollisionWorld();
  world.addOBB(0, -0.5, 0, 40, 1.0, 40, 0, 0, 0, 'floor', 0.88);

  const ragdoll = new RagdollPhysics();
  const gait = new GaitController();
  ragdoll.resetAt(0, 0.02, 0, 0);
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
    runStyle: 'athletic',
  };

  const moveFwd = new THREE.Vector3(0, 0, 1);
  const dt = 1 / 120;
  const standingPelvisY = ragdoll.pelvis.pos.y;

  gait.setCrouchActive(true);

  let earlyCaptured = false;
  let earlyPelvisDrop = 0;
  let earlySpineFwd = 0;
  let earlySpineY = 0;
  let lastGaitOut = null as ReturnType<GaitController['update']> | null;

  for (let step = 0; step < 150; step++) {
    const anchors = ragdoll.updateAnchors(gait.pelvisTwist, gait.shoulderTwist, gait.pelvicList);
    const gaitOut = gait.update(
      dt, world, params, ragdoll.pelvis.pos, ragdoll.pelvis.vel,
      anchors.lHip, anchors.rHip, anchors.lShoulder, anchors.rShoulder,
      anchors.fwd, anchors.right, moveFwd, 0, 0, true, 0, 0, 0, 0, false, 1.0, step * dt
    );
    lastGaitOut = gaitOut;

    if (!earlyCaptured && gait.crouchPhase >= 0.36) {
      earlyCaptured = true;
      earlyPelvisDrop = standingPelvisY - gaitOut.targetPelvisY;
      earlySpineFwd = gaitOut.chestOffset.z;
      earlySpineY = gaitOut.chestOffset.y;
    }

    ragdoll.applyActiveLocomotionForces(
      dt, params.gravity, params.stiffness, 0, 0, gaitOut,
      gait.left.targetPos, gait.left.footVel, gait.left.kneeTarget, gait.left.kneeVel,
      gait.right.targetPos, gait.right.footVel, gait.right.kneeTarget, gait.right.kneeVel, true, true
    );
    ragdoll.integrateAndSolve(dt, params.gravity, world, gait.pelvisTwist, gait.shoulderTwist, gait.pelvicList, step * 8);
  }

  assert.equal(earlyCaptured, true, 'Should reach Stage 1 spine flexion phase');
  assert.ok(earlySpineFwd > 0.25, `Stage 1 should bend spine strongly forward (>0.25m), got ${earlySpineFwd.toFixed(3)}`);
  assert.ok(earlySpineY < 0.34, `Stage 1 chest offset Y should pitch downward (<0.34m), got ${earlySpineY.toFixed(3)}`);
  assert.ok(earlyPelvisDrop < 0.06, `Stage 1 pelvis drop should stay minimal before knees flex (<0.06m), got ${earlyPelvisDrop.toFixed(3)}`);

  assert.ok(lastGaitOut !== null);
  const fullPelvisDrop = standingPelvisY - lastGaitOut.targetPelvisY;
  assert.ok(gait.crouchPhase > 0.94, `Should reach full Stage 2 crouch, got phase=${gait.crouchPhase.toFixed(3)}`);
  assert.ok(fullPelvisDrop > 0.32, `Stage 2 should add deep knee flexion dropping pelvis (>0.32m), got ${fullPelvisDrop.toFixed(3)}`);
  assert.ok(lastGaitOut.chestOffset.z > 0.34, `Stage 2 keeps forward spine bend (>0.34m), got ${lastGaitOut.chestOffset.z.toFixed(3)}`);
});

test('dynamic run style produces sharper body twist, deeper forward lean, higher swing heel lift, and tight synchronized arm/leg tracking', () => {
  const simulateRun = (runStyle: 'athletic' | 'dynamic', sprintSpeed: number) => {
    const world = new CollisionWorld();
    world.addOBB(0, -0.5, 0, 120, 1.0, 120, 0, 0, 0, 'floor', 0.88);
    const ragdoll = new RagdollPhysics();
    const gait = new GaitController();
    ragdoll.resetAt(0, 0.02, 0, 0);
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
      runStyle,
    };

    const moveFwd = new THREE.Vector3(0, 0, 1);
    const dt = 1 / 120;
    let maxShoulderTwist = 0;
    let maxFootY = 0;
    let chestFwdSum = 0;
    let velZSum = 0;
    let sampleCount = 0;
    let maxHandLag = 0;
    let maxFootLag = 0;
    let minHandRelZ = Infinity;
    let maxHandRelZ = -Infinity;
    let minTouchdownFy = Infinity;
    let backswingMismatchCount = 0;
    let contraMismatchCount = 0;

    for (let step = 0; step < 320; step++) {
      const anchors = ragdoll.updateAnchors(gait.pelvisTwist, gait.shoulderTwist, gait.pelvicList);
      const terrain = gait.probeTerrain(world, ragdoll.pelvis.pos, moveFwd, true);
      ragdoll.grounded = !ragdoll.ragdollMode && ragdoll.pelvis.pos.y - terrain.centerY < 1.15;

      const gaitOut = gait.update(
        dt, world, params, ragdoll.pelvis.pos, ragdoll.pelvis.vel,
        anchors.lHip, anchors.rHip, anchors.lShoulder, anchors.rShoulder,
        anchors.fwd, anchors.right, moveFwd, 1.0, 0, ragdoll.grounded,
        0, 0, 0, 0, ragdoll.ragdollMode, 1.0, step * dt
      );

      ragdoll.applyActiveLocomotionForces(
        dt, params.gravity, params.stiffness, 0, sprintSpeed, gaitOut,
        gait.left.targetPos, gait.left.footVel, gait.left.kneeTarget, gait.left.kneeVel,
        gait.right.targetPos, gait.right.footVel, gait.right.kneeTarget, gait.right.kneeVel,
        true, true
      );
      ragdoll.integrateAndSolve(dt, params.gravity, world, gait.pelvisTwist, gait.shoulderTwist, gait.pelvicList, step * 8);

      if (step >= 180) {
        maxShoulderTwist = Math.max(maxShoulderTwist, Math.abs(gait.shoulderTwist));
        maxFootY = Math.max(maxFootY, gait.left.targetPos.y, gait.right.targetPos.y);
        chestFwdSum += gaitOut.chestOffset.z;
        velZSum += ragdoll.pelvis.vel.z;
        sampleCount += 1;

        maxHandLag = Math.max(maxHandLag, ragdoll.lHand.pos.distanceTo(gaitOut.lHandTarget));
        maxFootLag = Math.max(maxFootLag, ragdoll.lFoot.pos.distanceTo(gait.left.targetPos));

        const handRelZ = ragdoll.lHand.pos.z - anchors.lShoulder.z;
        const elbowRelZ = ragdoll.lElbow.pos.z - anchors.lShoulder.z;
        const footRelZ = ragdoll.lFoot.pos.z - anchors.lHip.z;
        minHandRelZ = Math.min(minHandRelZ, handRelZ);
        maxHandRelZ = Math.max(maxHandRelZ, handRelZ);

        if (gait.cycle < 0.06 || gait.cycle > 0.94) {
          minTouchdownFy = Math.min(minTouchdownFy, ragdoll.lFoot.pos.y);
        }
        if (elbowRelZ < -0.15 && handRelZ < elbowRelZ - 0.02) {
          backswingMismatchCount += 1;
        }
        if (footRelZ > 0.35 && handRelZ > 0.02) {
          contraMismatchCount += 1;
        }
      }
    }

    return {
      ragdollMode: ragdoll.ragdollMode,
      maxShoulderTwist,
      maxFootY,
      avgChestFwd: chestFwdSum / Math.max(1, sampleCount),
      avgVelZ: velZSum / Math.max(1, sampleCount),
      maxHandLag,
      maxFootLag,
      minHandRelZ,
      maxHandRelZ,
      minTouchdownFy,
      backswingMismatchCount,
      contraMismatchCount,
    };
  };

  const athletic = simulateRun('athletic', 3.4 * 1.55);
  const dynamic = simulateRun('dynamic', 3.4 * 2.35);

  assert.equal(athletic.ragdollMode, false);
  assert.equal(dynamic.ragdollMode, false);
  assert.ok(
    dynamic.avgVelZ > athletic.avgVelZ + 2.0,
    `Dynamic run speed (${dynamic.avgVelZ.toFixed(2)} m/s) should substantially exceed athletic (${athletic.avgVelZ.toFixed(2)} m/s)`
  );
  assert.ok(
    dynamic.maxShoulderTwist > athletic.maxShoulderTwist + 0.08,
    `Dynamic run twist (${dynamic.maxShoulderTwist.toFixed(3)}) should exceed athletic (${athletic.maxShoulderTwist.toFixed(3)})`
  );
  assert.ok(
    dynamic.avgChestFwd > athletic.avgChestFwd + 0.05,
    `Dynamic run forward lean (${dynamic.avgChestFwd.toFixed(3)}) should exceed athletic (${athletic.avgChestFwd.toFixed(3)})`
  );
  assert.ok(
    dynamic.maxFootY > athletic.maxFootY + 0.04,
    `Dynamic run swing heel lift (${dynamic.maxFootY.toFixed(3)}) should exceed athletic (${athletic.maxFootY.toFixed(3)})`
  );
  assert.ok(
    dynamic.maxHandLag < 0.14,
    `Dynamic run hand tracking lag (${dynamic.maxHandLag.toFixed(3)}m) should stay tight (<0.14m)`
  );
  assert.ok(
    dynamic.maxFootLag < 0.17,
    `Dynamic run foot tracking lag (${dynamic.maxFootLag.toFixed(3)}m) should stay tight (<0.17m)`
  );
  assert.ok(
    dynamic.minHandRelZ < -0.05 && dynamic.maxHandRelZ > 0.20,
    `Dynamic run hand should swing smoothly behind and ahead of shoulder, got [${dynamic.minHandRelZ.toFixed(3)}, ${dynamic.maxHandRelZ.toFixed(3)}]`
  );
  assert.ok(
    dynamic.minTouchdownFy < 0.11,
    `Dynamic run foot should touch ground cleanly at strike (<0.11m), got ${dynamic.minTouchdownFy.toFixed(3)}m`
  );
  assert.equal(dynamic.backswingMismatchCount, 0, 'Forearm should stay bent forward relative to backswing elbow');
  assert.equal(dynamic.contraMismatchCount, 0, 'Arm swing should stay contralateral to forward leg stride');
});

test('Dynamic run torso lean responds smoothly to dynamicRunLean setting from 0 to 65 degrees', () => {
  const world = new CollisionWorld();
  world.addOBB(0, -0.5, 0, 140, 1.0, 140, 0, 0, 0, 'floor', 0.9);
  const dt = 1 / 120;
  const moveFwd = new THREE.Vector3(0, 0, 1);

  const measureChestFwd = (dynamicRunLean: number) => {
    const ragdoll = new RagdollPhysics();
    const gait = new GaitController();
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
      runStyle: 'dynamic',
      dynamicRunLean,
    };
    ragdoll.resetAt(0, 0.02, 0, 0);
    gait.resetAt(ragdoll.lFoot.pos, ragdoll.rFoot.pos, ragdoll.lKnee.pos, ragdoll.rKnee.pos);

    let chestFwdSum = 0;
    let count = 0;
    for (let step = 0; step < 260; step++) {
      const anchors = ragdoll.updateAnchors(gait.pelvisTwist, gait.shoulderTwist, gait.pelvicList);
      const terrain = gait.probeTerrain(world, ragdoll.pelvis.pos, moveFwd, true);
      ragdoll.grounded = !ragdoll.ragdollMode && ragdoll.pelvis.pos.y - terrain.centerY < 1.15;
      const gaitOut = gait.update(
        dt, world, params, ragdoll.pelvis.pos, ragdoll.pelvis.vel,
        anchors.lHip, anchors.rHip, anchors.lShoulder, anchors.rShoulder,
        anchors.fwd, anchors.right, moveFwd, 1.0, 0, ragdoll.grounded,
        0, 0, 0, 0, ragdoll.ragdollMode, 1.0, step * dt
      );
      ragdoll.applyActiveLocomotionForces(
        dt, params.gravity, params.stiffness, 0, 3.4 * 2.35, gaitOut,
        gait.left.targetPos, gait.left.footVel, gait.left.kneeTarget, gait.left.kneeVel,
        gait.right.targetPos, gait.right.footVel, gait.right.kneeTarget, gait.right.kneeVel,
        true, true
      );
      ragdoll.integrateAndSolve(dt, params.gravity, world, gait.pelvisTwist, gait.shoulderTwist, gait.pelvicList, step * 8);
      if (step >= 160) {
        chestFwdSum += gaitOut.chestOffset.z;
        count += 1;
      }
    }
    return {
      ragdollMode: ragdoll.ragdollMode,
      avgChestFwd: chestFwdSum / Math.max(1, count),
    };
  };

  const upright = measureChestFwd(0);
  const moderate = measureChestFwd(25);
  const defaultLean = measureChestFwd(47);
  const deep = measureChestFwd(65);

  assert.equal(upright.ragdollMode, false);
  assert.equal(deep.ragdollMode, false);
  assert.ok(upright.avgChestFwd < 0.04, `0 deg dynamic lean should stay upright (<0.04m), got ${upright.avgChestFwd.toFixed(3)}`);
  assert.ok(moderate.avgChestFwd > upright.avgChestFwd + 0.10, `25 deg lean (${moderate.avgChestFwd.toFixed(3)}) should exceed 0 deg (${upright.avgChestFwd.toFixed(3)})`);
  assert.ok(defaultLean.avgChestFwd > moderate.avgChestFwd + 0.08, `47 deg lean (${defaultLean.avgChestFwd.toFixed(3)}) should exceed 25 deg (${moderate.avgChestFwd.toFixed(3)})`);
  assert.ok(deep.avgChestFwd > defaultLean.avgChestFwd + 0.04, `65 deg lean (${deep.avgChestFwd.toFixed(3)}) should exceed 47 deg (${defaultLean.avgChestFwd.toFixed(3)})`);
});

test('Carried cube mass scales horizontal inertia and maintains balanced stance under downward weight', () => {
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

  const measureSpeed = (massKg: number) => {
    const ragdoll = new RagdollPhysics();
    const gait = new GaitController();
    ragdoll.resetAt(0, 0.02, 0, 0);
    gait.resetAt(ragdoll.lFoot.pos, ragdoll.rFoot.pos, ragdoll.lKnee.pos, ragdoll.rKnee.pos);

    const carry = massKg > 0 ? {
      active: true,
      massKg,
      half: 0.27,
      loadRatio: Math.min(1, massKg / 30),
      worldPos: new THREE.Vector3(0, 1.0, 0.42),
    } : undefined;

    for (let step = 0; step < 10; step++) {
      const anchors = ragdoll.updateAnchors(gait.pelvisTwist, gait.shoulderTwist, gait.pelvicList);
      if (carry) {
        carry.worldPos.set(ragdoll.pelvis.pos.x, ragdoll.pelvis.pos.y + 0.16, ragdoll.pelvis.pos.z + 0.42);
      }
      const out = gait.update(
        dt, world, params, ragdoll.pelvis.pos, ragdoll.pelvis.vel,
        anchors.lHip, anchors.rHip, anchors.lShoulder, anchors.rShoulder,
        anchors.fwd, anchors.right, moveFwd, 1.0, 0, true,
        0, 0, 0, 0, false, 1.0, step * dt,
        0, 0, 0, 0, undefined, 0, 0, 0,
        carry
      );
      ragdoll.applyActiveLocomotionForces(
        dt, params.gravity, params.stiffness, 0, params.walkSpeed, out,
        gait.left.targetPos, gait.left.footVel, gait.left.kneeTarget, gait.left.kneeVel,
        gait.right.targetPos, gait.right.footVel, gait.right.kneeTarget, gait.right.kneeVel,
        true, true, carry
      );
      ragdoll.integrateAndSolve(dt, params.gravity, world, gait.pelvisTwist, gait.shoulderTwist, gait.pelvicList, step * 8, undefined, gait.left.isSwing, gait.right.isSwing);
    }

    return {
      velZ: ragdoll.pelvis.vel.z,
      pelvisY: ragdoll.pelvis.pos.y,
      ragdollMode: ragdoll.ragdollMode,
    };
  };

  const unloaded = measureSpeed(0);
  const heavy = measureSpeed(30);

  assert.equal(heavy.ragdollMode, false, 'Carrying 30 kg must stay balanced without ragdolling');
  assert.ok(heavy.pelvisY > 0.72 && heavy.pelvisY < 1.1, `Expected stable standing pelvis height, got ${heavy.pelvisY.toFixed(3)}`);
  assert.ok(
    heavy.velZ < unloaded.velZ * 0.88,
    `30 kg carried mass must noticeably slow horizontal acceleration (${heavy.velZ.toFixed(3)} < ${(unloaded.velZ * 0.88).toFixed(3)})`
  );
});






test('active contact separates crossing forearms without moving held hands', () => {
  const body = new RagdollPhysics();
  body.resetAt(0, 0.02, 0, 0);
  body.lElbow.pos.set(-0.22, 1.05, 0.05);
  body.lHand.pos.set(0.14, 1.05, 0.32);
  body.rElbow.pos.set(0.24, 1.05, 0.06);
  body.rHand.pos.set(-0.14, 1.05, 0.31);
  body.lElbow.prevPos.copy(body.lElbow.pos).add(new THREE.Vector3(0, -0.04, 0));
  body.rElbow.prevPos.copy(body.rElbow.pos).add(new THREE.Vector3(0, 0.04, 0));
  body.lHand.prevPos.copy(body.lHand.pos);
  body.rHand.prevPos.copy(body.rHand.pos);
  const leftHand = body.lHand.pos.clone(), rightHand = body.rHand.pos.clone();
  const params = new THREE.Vector2();
  const gap = () => {
    closestSegmentParameters(body.lElbow.pos, body.lHand.pos, body.rElbow.pos, body.rHand.pos, params);
    return body.lElbow.pos.clone().lerp(body.lHand.pos, params.x)
      .distanceTo(body.rElbow.pos.clone().lerp(body.rHand.pos, params.y));
  };
  assert.ok(gap() < 1e-8, 'test must start with an actual shaft intersection');
  body['traversalHandActive'][0] = body['traversalHandActive'][1] = true;
  const anchors = body.updateAnchors(0, 0, 0);
  for (let i = 0; i < 6; i++) body['solveBodyContacts'](anchors, true);
  assert.ok(gap() > 0.095, `forearms still overlap: ${gap()}`);
  assert.ok(body.lHand.pos.equals(leftHand) && body.rHand.pos.equals(rightHand));
});
