import test from 'node:test';
import assert from 'node:assert/strict';
import * as THREE from 'three';
import { CollisionWorld } from '../world/CollisionWorld';
import { ObstacleLocomotion } from './ObstacleLocomotion';
import { DEFAULT_ANTHROPOMETRY as p } from './BiomechanicsConfig';
import { classifyTerrainProbe } from './GaitController';
const v=(x:number,y:number,z:number)=>new THREE.Vector3(x,y,z);
function scene(){const w=new CollisionWorld();w.addOBB(0,-0.5,0,20,1,20);return w;}
test('side block does not classify as step and its top is rejected as ground',()=>{
 const w=scene();w.addOBB(-0.65,0.30,0,1,0.60,4,0,0,0,'stone');
 const o=new ObstacleLocomotion();
 assert.equal(o.classify(w,v(0,0.93,0),v(0,0,1),0,p),'none');
 assert.equal(o.acceptsSupport(0.60,1,classifyTerrainProbe(0,0,0,1,1),p),false);
 const target=v(-0.17,0.68,0), normal=v(0,1,0);
 const support=o.correctFoot(w,v(-0.135,0.93,0),v(-0.07,0.08,0),target,v(-0.07,0.08,0),v(0,0,1),v(1,0,0),-1,classifyTerrainProbe(0,0,0,1,1),p,false,normal,true);
 assert.ok(support!==null && Math.abs(support)<1e-6);
 assert.ok(Math.abs(target.y-0.08)<1e-6);
 assert.ok(target.x>=-0.09);
});
test('step-up, step-over, blocked and climb are distinct frontal actions',()=>{
 const o=new ObstacleLocomotion();
 for(const [height,depth,expected] of [[0.18,0.12,'step-over'],[0.30,1.2,'step-up'],[0.60,1.2,'blocked'],[1.0,1.2,'climb']] as const){
   const w=scene();w.addOBB(0,height/2,0.25+depth/2,2,height,depth,0,0,0,'stone');
   assert.equal(o.classify(w,v(0,0.93,0),v(0,0,1),0,p),expected);
 }
});
test('conservative capsule detects a thin obstacle between samples, not the floor',()=>{
 const w=scene();w.addOBB(0,0.5,0.2,0.7,1,0.035);
 assert.equal(w.capsuleBlocked(v(0,0.2,0),v(0,0.2,0.4),0.05,0),true);
 assert.equal(w.capsuleBlocked(v(1,0.08,0),v(1,0.08,0.4),0.06,0),false);
});
