import test from 'node:test';
import assert from 'node:assert/strict';
import * as THREE from 'three';
import { CollisionWorld } from '../world/CollisionWorld';
import { NarrowPassage } from './NarrowPassage';

const forward = new THREE.Vector3(0,0,1);
function corridor(width:number) {
  const world = new CollisionWorld();
  world.addOBB(-(width+0.4)/2,1,0,0.4,2,4);
  world.addOBB((width+0.4)/2,1,0,0.4,2,4);
  return world;
}
test('narrow passage detects facing walls ahead, projects traversal along them and exits',()=>{
  const sensor=new NarrowPassage();
  const world=corridor(0.66);
  sensor.update(world,new THREE.Vector3(0,0.9,-2.35),forward,forward,1,1/120);
  assert.ok(sensor.active);
  assert.ok(Math.abs(sensor.width-0.66)<1e-6);
  assert.ok(Math.abs(sensor.tangent.dot(forward))>0.99);
  assert.ok(Math.abs(sensor.normal.dot(sensor.tangent))<1e-6);
  for(let i=0;i<30;i++) sensor.update(world,new THREE.Vector3(0,0.9,3),forward,forward,1,1/120);
  assert.equal(sensor.active,false);
});
test('single wall and wide corridor do not trigger squeeze',()=>{
  const sensor=new NarrowPassage();
  const world=new CollisionWorld();
  world.addOBB(0.53,1,0,0.4,2,4);
  sensor.update(world,new THREE.Vector3(0,0.9,0),forward,forward,1,1/120);
  assert.equal(sensor.active,false);
  sensor.update(corridor(1.2),new THREE.Vector3(0,0.9,0),forward,forward,1,1/120);
  assert.equal(sensor.active,false);
});
test('gap below minimum clearance is blocked',()=>{
  const sensor=new NarrowPassage();
  sensor.update(corridor(0.35),new THREE.Vector3(0,0.9,0),forward,forward,1,1/120);
  assert.equal(sensor.active,false);
  assert.equal(sensor.blocked,true);
});
test('narrow passage squeeze is blocked when carrying a cube',()=>{
  const sensor=new NarrowPassage();
  const world=corridor(0.66);
  sensor.update(world,new THREE.Vector3(0,0.9,-2.35),forward,forward,1,1/120,true);
  assert.equal(sensor.active,false);
  assert.equal(sensor.blocked,true);
});

