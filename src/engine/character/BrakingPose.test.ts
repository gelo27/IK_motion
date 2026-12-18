import test from 'node:test';
import assert from 'node:assert/strict';
import * as THREE from 'three';
import { CollisionWorld } from '../world/CollisionWorld';
import { GaitController } from './GaitController';
import { RagdollPhysics } from './RagdollPhysics';
import type { SimulationParams } from '../types';

const params: SimulationParams = {
  walkSpeed: 3.4, stepHeight: 0.22, stiffness: 1, gravity: 18,
  ikFootLock: true, showIkDebug: false, quality: 'high',
  soundEnabled: false, sweeperEnabled: false, runStyle: 'dynamic',
};

function observeStop(yaw: number, releaseAfter: number, shove = 0, stumbleEnabled = true) {
  const scenarioParams = { ...params, stumbleEnabled };
  const world = new CollisionWorld();
  world.addOBB(0,-0.5,0,80,1,80,0,0,0,'floor',0.9);
  const body = new RagdollPhysics(), gait = new GaitController();
  body.resetAt(0,0.02,0,yaw);
  gait.resetAt(body.lFoot.pos,body.rFoot.pos,body.lKnee.pos,body.rKnee.pos);
  body.grounded = true;
  const direction = new THREE.Vector3(Math.sin(yaw),0,Math.cos(yaw));
  const right = new THREE.Vector3(Math.cos(yaw),0,-Math.sin(yaw));
  const zero = new THREE.Vector3();
  const dt = 1 / 120;
  let minFootGap = Infinity, minKneeGap = Infinity, maxLegStep = 0, maxPlantedShift = 0;
  let maxBackwardBend = 0, minHeight = Infinity, maxCatchVelocityError = 0;
  let collapse = false, stumbling = false, sawCatchSwing = false;
  let phase = 0;
  const states = new Set<string>();
  const previous = [body.lFoot.pos.clone(), body.rFoot.pos.clone(), body.lKnee.pos.clone(), body.rKnee.pos.clone()];
  const previousTargets = [gait.left.targetPos.clone(), gait.right.targetPos.clone()];
  const previousPlant = [gait.left.plantedPos.clone(), gait.right.plantedPos.clone()];
  const previousLock = [false, false];
  for (let f = 0; f < releaseAfter + (shove ? 180 : 100); f++) {
    const released = f >= releaseAfter;
    if (f === releaseAfter) {
      phase = gait.cycle;
      if (shove) body.pelvis.vel.addScaledVector(right, shove);
    }
    const a = body.updateAnchors(gait.pelvisTwist,gait.shoulderTwist,gait.pelvicList);
    const out = gait.update(dt,world,scenarioParams,body.pelvis.pos,body.pelvis.vel,a.lHip,a.rHip,a.lShoulder,a.rShoulder,
      a.fwd,a.right,released ? zero : direction,released ? 0 : 1,0,true,0,0,0,0,false,1,f*dt);
    const speed = released ? 0 : 5.27;
    body.applyActiveLocomotionForces(dt,params.gravity,params.stiffness,speed*direction.x,speed*direction.z,out,
      gait.left.targetPos,gait.left.footVel,gait.left.kneeTarget,gait.left.kneeVel,
      gait.right.targetPos,gait.right.footVel,gait.right.kneeTarget,gait.right.kneeVel,
      gait.left.locked && !gait.left.isSwing,gait.right.locked && !gait.right.isSwing);
    body.integrateAndSolve(dt,params.gravity,world,gait.pelvisTwist,gait.shoulderTwist,gait.pelvicList,f*1000*dt,
      undefined,gait.left.isSwing,gait.right.isSwing);
    const actual = body.updateAnchors(gait.pelvisTwist,gait.shoulderTwist,gait.pelvicList);
    const nodes = [body.lFoot.pos, body.rFoot.pos, body.lKnee.pos, body.rKnee.pos];
    if (released) {
      states.add(out.locomotionState);
      stumbling ||= out.locomotionState === 'stumble';
      sawCatchSwing ||= out.locomotionState === 'stumble' && (gait.left.isSwing || gait.right.isSwing);
      collapse ||= out.stumbleShouldCollapse === true;
      minHeight = Math.min(minHeight,body.pelvis.pos.y);
      minFootGap = Math.min(minFootGap,nodes[1].clone().sub(nodes[0]).dot(right));
      minKneeGap = Math.min(minKneeGap,nodes[3].clone().sub(nodes[2]).dot(right));
      for (let i=0;i<nodes.length;i++) maxLegStep=Math.max(maxLegStep,nodes[i].distanceTo(previous[i]));
      for (let i=0;i<2;i++) {
        const hip = i === 0 ? actual.lHip : actual.rHip;
        const axis = nodes[i].clone().sub(hip).normalize();
        const bend = nodes[i+2].clone().sub(hip);
        const forward = direction.clone().addScaledVector(axis,-direction.dot(axis)).normalize();
        maxBackwardBend = Math.max(maxBackwardBend,-bend.dot(forward));
        const foot = i === 0 ? gait.left : gait.right;
        if (out.locomotionState === 'stumble') {
          const expected = foot.targetPos.clone().sub(previousTargets[i]).multiplyScalar(1 / dt).clampLength(0, 24);
          maxCatchVelocityError = Math.max(maxCatchVelocityError, expected.distanceTo(foot.footVel));
        }
        if (previousLock[i] && foot.locked && !foot.isSwing) {
          const shift = Math.hypot(foot.plantedPos.x-previousPlant[i].x,foot.plantedPos.z-previousPlant[i].z);
          maxPlantedShift = Math.max(maxPlantedShift,shift);
        }
      }
    }
    for (let i=0;i<nodes.length;i++) previous[i].copy(nodes[i]);
    for (let i=0;i<2;i++) {
      const foot = i === 0 ? gait.left : gait.right;
      previousLock[i] = foot.locked && !foot.isSwing;
      previousPlant[i].copy(foot.plantedPos);
      previousTargets[i].copy(foot.targetPos);
    }
  }
  return {phase,minFootGap,minKneeGap,maxLegStep,maxPlantedShift,maxBackwardBend,minHeight,maxCatchVelocityError,collapse,stumbling,sawCatchSwing,finalHeight:body.pelvis.pos.y,finalState:gait.frameOutput.locomotionState,states:[...states]};
}

test('sprint release on flat ground keeps legs ordered through braking', () => {
  const releases = [160, 178, 201, 224, 248, 270];
  for (const yaw of [0, 1.2, -2.5]) for (const release of releases) {
    const sample = observeStop(yaw,release);
    const context = JSON.stringify({yaw, release, ...sample});
    assert.ok(!sample.stumbling && !sample.collapse, context);
    assert.ok(sample.states.includes('hard_stop') && sample.states.includes('idle'), context);
    assert.ok(sample.minFootGap > 0.09 && sample.minKneeGap > 0.06, context);
    assert.ok(sample.maxBackwardBend < 0.09, context);
    assert.ok(sample.maxLegStep < 0.13, context);
    assert.ok(sample.maxPlantedShift < 0.016, context);
  }
});

test('a recoverable lateral trip after sprint takes a catch step instead of collapsing', () => {
  for (const yaw of [0, 1.2, -2.5]) for (const shove of [-3.2, 3.2]) {
    const sample = observeStop(yaw,201,shove);
    const context = JSON.stringify({yaw, shove, ...sample});
    assert.ok(sample.stumbling && sample.sawCatchSwing, context);
    assert.ok(!sample.collapse && sample.finalHeight > 0.76 && sample.finalState === 'idle', context);
    assert.ok(sample.minFootGap > 0.09 && sample.minKneeGap > 0.06, context);
    assert.ok(sample.maxBackwardBend < 0.09 && sample.maxLegStep < 0.15, context);
    assert.ok(sample.maxCatchVelocityError < 1e-6, context);
  }
});


test('disabled stumble reaction leaves regular braking intact and does not enter a catch-step state', () => {
  const braking = observeStop(0, 201, 0, false);
  assert.ok(braking.states.includes('hard_stop') && braking.finalState === 'idle');
  for (const impulse of [-3.2, 3.2]) {
    const pushed = observeStop(0, 201, impulse, false);
    assert.ok(!pushed.stumbling && !pushed.collapse && !pushed.sawCatchSwing);
  }
});
