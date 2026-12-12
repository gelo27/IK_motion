import test from 'node:test';
import assert from 'node:assert/strict';
import * as THREE from 'three';
import { closestSegmentParameters } from './segmentContact';

const v=(x:number,y:number,z=0)=>new THREE.Vector3(x,y,z);
test('crossing segments detect contact away from their midpoints',()=>{
 const out=new THREE.Vector2();
 closestSegmentParameters(v(0,0),v(4,0),v(1,-1),v(1,3),out);
 assert.ok(Math.abs(out.x-.25)<1e-8);
 assert.ok(Math.abs(out.y-.25)<1e-8);
});
test('point and segment contacts handle degenerate capsules',()=>{
 const out=new THREE.Vector2();
 closestSegmentParameters(v(1,2),v(1,2),v(0,0),v(4,0),out);
 assert.equal(out.x,0);assert.equal(out.y,.25);
 closestSegmentParameters(v(1,2),v(1,2),v(0,0),v(0,0),out);
 assert.equal(out.x,0);assert.equal(out.y,0);
});
test('parallel disjoint segments clamp to endpoints',()=>{
 const out=new THREE.Vector2();
 closestSegmentParameters(v(0,0),v(1,0),v(2,1),v(3,1),out);
 assert.equal(out.x,1);assert.equal(out.y,0);
});
