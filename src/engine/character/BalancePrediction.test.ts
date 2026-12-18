import test from 'node:test';
import assert from 'node:assert/strict';
import * as THREE from 'three';
import { predictSupportError, shouldReleaseLoad } from './BalancePrediction';
import { GaitController } from './GaitController';
import { RagdollPhysics } from './RagdollPhysics';
import { CollisionWorld } from '../world/CollisionWorld';
import type { SimulationParams } from '../types';

const params: SimulationParams = {
  walkSpeed: 3.4, stepHeight: 0.22, stiffness: 1, gravity: 18,
  ikFootLock: true, showIkDebug: false, quality: 'high',
  soundEnabled: false, sweeperEnabled: false, runStyle: 'athletic',
};
test('capture prediction distinguishes stable stance, outgoing momentum, one support and load', () => {
  const p = new THREE.Vector3(0, .92, 0), v = new THREE.Vector3();
  const l = new THREE.Vector3(-.14,.08,0), r = new THREE.Vector3(.14,.08,0);
  const calc = (ls = true, rs = true, mass = 0) =>
    predictSupportError(p,v,l,r,ls,rs,0,18,1,mass,new THREE.Vector3(0,1,.5));
  assert.equal(calc(),0);
  assert.ok(calc(true,false)>0);
  assert.ok(calc(true,true,30)>0);
  v.x=2.8;
  assert.ok(calc()>.32);
  assert.equal(calc(false,false),Infinity);
});

test('severe impacts and lost support override grip; mild impacts keep it', () => {
  assert.equal(shouldReleaseLoad(false,.07,.5,0,2,1),false);
  assert.equal(shouldReleaseLoad(false,.07,.8,0,2.6,1),true);
  assert.equal(shouldReleaseLoad(false,.07,.8,0,2.6,.2),false);
  assert.equal(shouldReleaseLoad(false,0,.4,2,0,0.2),true);
  assert.equal(shouldReleaseLoad(true,0,0,0,0,0.2),true);
});

test('catch steps with a carried box reserve hands for the box, across lateral push directions', () => {
  for(const yaw of [0,1.2,-2.5]) for(const sign of [-1,1]) for(const massKg of [8,30]){
    const body = new RagdollPhysics(), gait = new GaitController(), world = new CollisionWorld();
    world.addOBB(0,-.5,0,20,1,20,0,0,0,'floor',.9);
    body.resetAt(0,.02,0,yaw);
    gait.resetAt(body.lFoot.pos,body.rFoot.pos,body.lKnee.pos,body.rKnee.pos);
    const a = body.updateAnchors(0,0,0);
    const carry = {active:true,massKg,loadRatio:massKg/30,half:.19,
      worldPos:body.pelvis.pos.clone().addScaledVector(a.fwd,.4)};
    const velocity = a.right.clone().multiplyScalar(1.9*sign);
    let active=false, swing=false;
    for(let i=0;i<65;i++){
      const out = gait.update(1/120,world,params,body.pelvis.pos,velocity,
        a.lHip,a.rHip,a.lShoulder,a.rShoulder,a.fwd,a.right,a.fwd,0,0,true,
        0,0,0,0,false,1,i/120,0,0,0,0,undefined,i<24?.18:0,0,0,carry);
      if(out.locomotionState==='stumble'){
        active=true;
        assert.equal(out.lHandContactActive,false);
        assert.equal(out.rHandContactActive,false);
        if(i>25){
          assert.ok(out.lHandTarget.clone().sub(gait.carryHoldPos).dot(a.right)<-.08);
          assert.ok(out.rHandTarget.clone().sub(gait.carryHoldPos).dot(a.right)>.08);
        }
        if(gait.left.isSwing||gait.right.isSwing)swing=true;
        assert.ok(gait.right.targetPos.clone().sub(gait.left.targetPos).dot(a.right)>0);
      }
      velocity.multiplyScalar(.97);
    }
    assert.ok(active && swing);
  }
});

test('unexpected lateral momentum starts anticipatory recovery before impact', () => {
  const body=new RagdollPhysics(), gait=new GaitController(), world=new CollisionWorld();
  world.addOBB(0,-.5,0,20,1,20,0,0,0,'floor',.9);
  body.resetAt(0,.02,0,0);
  gait.resetAt(body.lFoot.pos,body.rFoot.pos,body.lKnee.pos,body.rKnee.pos);
  const a=body.updateAnchors(0,0,0);
  const velocity=new THREE.Vector3(3.6,0,0.5);
  const out=gait.update(1/120,world,params,body.pelvis.pos,velocity,
    a.lHip,a.rHip,a.lShoulder,a.rShoulder,a.fwd,a.right,a.fwd,1,0,true,0,0,0,0,false,1,0);
  assert.equal(out.locomotionState,'stumble');
});
