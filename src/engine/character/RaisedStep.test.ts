import test from 'node:test';
import assert from 'node:assert/strict';
import * as THREE from 'three';
import { CollisionWorld } from '../world/CollisionWorld';
import { GaitController } from './GaitController';
import { RagdollPhysics } from './RagdollPhysics';
import { RAISED_STEP_LEG_PROFILE } from './LegPoseSolver';
import type { SimulationParams } from '../types';

const params: SimulationParams = {
  walkSpeed: 3.4, stepHeight: 0.22, stiffness: 1, gravity: 18,
  ikFootLock: true, showIkDebug: false, quality: 'high', stumbleEnabled: false,
  soundEnabled: false, sweeperEnabled: false,
};

for (const [height, running] of [[0.34, false], [0.51, false], [0.34, true], [0.57, true]] as const) test(`raised obstacle ${height}m (running=${running}) gets a clear lifted and planted foot before pelvic lift`, () => {
  const world = new CollisionWorld();
  world.addOBB(0,-0.5,0,20,1,20,0,0,0,'floor',0.9);
  world.addOBB(0,height/2,2,3,height,2,0,0,0,'stone',0.9);
  const front = 1;
  const body = new RagdollPhysics(), gait = new GaitController();
  body.resetAt(0,0.02,0,0);
  gait.resetAt(body.lFoot.pos,body.rFoot.pos,body.lKnee.pos,body.rKnee.pos);
  body.grounded = true;
  const direction = new THREE.Vector3(0,0,1);
  const dt = 1/120;
  let firstLift = -1, firstPlant = -1, firstPelvisRise = -1, guarded = 0, bothOnTop = false;
  let maxPelvisAfter = 0, prePlantSupportY = 0;
  let firstTransferCap: number | undefined, raisedLeadingFootPeak = 0, maxPush = 0;
  const advancingSwingHeights: number[] = [];
  for (let i=0;i<330;i++) {
    const a = body.updateAnchors(gait.pelvisTwist,gait.shoulderTwist,gait.pelvicList);
    const out = gait.update(dt,world,params,body.pelvis.pos,body.pelvis.vel,a.lHip,a.rHip,a.lShoulder,a.rShoulder,
      a.fwd,a.right,direction,1,0,true,0,0,0,0,false,1,i*dt,0,0,0,0,undefined,0,undefined,undefined,undefined,
      body.lFoot.pos,body.rFoot.pos);
    const speed = Math.min(running ? 4.1 : 2.4, out.stepUpSpeedCap ?? (gait.obstacles.action === 'step-up' ? 1.8 : 4.1));
    if (out.stepUpSpeedCap !== undefined) {
      guarded++;
      if (running) assert.ok(out.stepUpSpeedCap >= 0.60);
      if (out.stepUpSpeedCap > 0 && firstTransferCap === undefined) firstTransferCap = out.stepUpSpeedCap;
      if (firstPlant < 0) {
        const leading = gait.left.isSwing ? gait.left : gait.right.isSwing ? gait.right : undefined;
        if (leading) {
          raisedLeadingFootPeak = Math.max(raisedLeadingFootPeak, leading.targetPos.y);
          if (leading.targetPos.z > front - 0.15 && leading.targetPos.z < front + 0.09) {
            advancingSwingHeights.push(leading.targetPos.y);
          }
        }
      }
      assert.equal(out.legContactIntent?.profile, RAISED_STEP_LEG_PROFILE);
      assert.equal(out.legContactIntent.leftPlanted, gait.left.locked);
      assert.equal(out.legContactIntent.rightPlanted, gait.right.locked);
    }
    const feet = [[gait.left,body.lFoot], [gait.right,body.rFoot]] as const;
    if (firstLift < 0 && feet.some(([foot, node]) => foot.isSwing && node.pos.z < front + 0.04 && node.pos.y > height + 0.08)) firstLift = i;
    if (firstPlant < 0 && out.stepUpSpeedCap === 0 && feet.some(([foot]) => foot.isSwing)) {
      const support = feet.find(([foot]) => !foot.isSwing);
      if (support) prePlantSupportY = Math.max(prePlantSupportY, support[1].pos.y);
    }
    if (firstPlant < 0 && feet.some(([foot,node]) => foot.locked && !foot.isSwing && node.pos.z > front + 0.055 && Math.abs(node.pos.y-(height+0.08)) < 0.052)) firstPlant = i;
    bothOnTop ||= out.stepUpSpeedCap !== undefined && feet.every(([foot,node]) => foot.locked && !foot.isSwing && node.pos.z > front + 0.055 && Math.abs(node.pos.y-(height+0.08)) < 0.06);
    if (!running && (out.stepUpPushAccel ?? 0) > 0) {
      assert.ok(firstPlant >= 0, 'rear leg cannot push before the leading foot has planted');
      const trailing = feet.find(([,node]) => node.pos.y < 0.18);
      assert.ok(trailing && trailing[0].locked && !trailing[0].isSwing);
      maxPush = Math.max(maxPush, out.stepUpPushAccel!);
    }
    if (firstPelvisRise < 0 && out.targetPelvisY > body.anthropometry.standingPelvisHeight + 0.16) firstPelvisRise = i;
    if (firstPlant >= 0) maxPelvisAfter = Math.max(maxPelvisAfter, body.pelvis.pos.y);
    if (process.env.IK_STEP_TRACE && (i % 8 === 0 || i === firstPlant || i === firstLift || i === firstPelvisRise)) console.log(i, Number(body.pelvis.pos.z.toFixed(2)), Number(body.pelvis.pos.y.toFixed(2)), Number(out.targetPelvisY.toFixed(2)), Number(body.lFoot.pos.y.toFixed(2)), Number(body.rFoot.pos.y.toFixed(2)), out.stepUpSpeedCap, gait.adaptiveProbe.decision.action);
    body.applyActiveLocomotionForces(dt,params.gravity,params.stiffness,0,speed,out,
      gait.left.targetPos,gait.left.footVel,gait.left.kneeTarget,gait.left.kneeVel,gait.right.targetPos,gait.right.footVel,
      gait.right.kneeTarget,gait.right.kneeVel,!gait.left.isSwing&&gait.left.locked,!gait.right.isSwing&&gait.right.locked);
    body.integrateAndSolve(dt,params.gravity,world,gait.pelvisTwist,gait.shoulderTwist,gait.pelvicList,i*1000*dt,
      undefined,gait.left.isSwing,gait.right.isSwing);
  }
  const details = JSON.stringify({height,firstLift,firstPlant,firstPelvisRise,guarded,bothOnTop,maxPelvisAfter,prePlantSupportY});
  assert.ok(guarded > 0, details);
  assert.ok(firstLift >= 0 && firstLift < firstPlant && (running || firstPlant < firstPelvisRise), details);
  assert.ok(bothOnTop && maxPelvisAfter > height + 0.76, details);
  if (running) return;
  assert.ok(prePlantSupportY < 0.151, details);
  assert.ok(maxPush > (height > 0.5 ? 5 : 1), `${details}, maxPush=${maxPush}`);
  assert.ok(firstTransferCap !== undefined && firstTransferCap < 0.10, details);
  assert.ok(advancingSwingHeights.length >= 4 && advancingSwingHeights.filter(
    (y) => Math.abs(y - raisedLeadingFootPeak) < 1e-5,
  ).length <= 2, 'a moving swing foot should not pause at peak height');
});
