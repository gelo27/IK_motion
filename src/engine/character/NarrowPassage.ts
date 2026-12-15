import * as THREE from 'three';
import type { CollisionWorld } from '../world/CollisionWorld';
import type { RaycastHit } from '../types';

const hit = (): RaycastHit => ({dist:0,point:new THREE.Vector3(),normal:new THREE.Vector3(),collider:null as never});

/** Opposed vertical surfaces define a sideways traversal corridor. */
export class NarrowPassage {
  active=false;
  readonly normal=new THREE.Vector3(); // inward normal of the wall we face
  readonly wallPoint=new THREE.Vector3();
  readonly tangent=new THREE.Vector3();
  centerError=0;
  width=0;
  blocked=false;
  private readonly origin=new THREE.Vector3();
  private readonly axis=new THREE.Vector3();
  private readonly reverse=new THREE.Vector3();
  private readonly a=hit();
  private readonly b=hit();
  private exitTime=0;

  reset():void { this.active=false; this.blocked=false; this.exitTime=0; this.centerError=0; }

  update(world:CollisionWorld,pelvis:THREE.Vector3,move:THREE.Vector3,facing:THREE.Vector3,scale:number,dt:number,blockedByCarry = false):void {
    this.blocked=false;
    if (!this.active && move.lengthSq()<0.01) return;
    if(this.active) this.axis.copy(this.normal);
    else this.axis.set(move.z,0,-move.x).normalize();
    this.reverse.copy(this.axis).negate();
    let found=false;
    for(let i=0;i<(this.active?1:3);i++){
      this.origin.copy(pelvis).addScaledVector(move,i*0.26*scale);
      this.origin.y+=0.18*scale;
      const a=world.raycast(this.origin,this.axis,0.85*scale,this.a);
      const b=world.raycast(this.origin,this.reverse,0.85*scale,this.b);
      if(!a||!b||a.collider===b.collider||Math.abs(a.normal.y)>0.22||Math.abs(b.normal.y)>0.22||a.normal.dot(b.normal)>-0.93) continue;
      const width=a.dist+b.dist;
      if(width>0.78*scale) continue;
      if(width<0.43*scale || blockedByCarry){this.active=false;this.blocked=true;continue;}
      const wall=this.active ? b : (facing.dot(this.axis)>=0?a:b);
      this.normal.copy(wall.normal);this.normal.y=0;this.normal.normalize();
      this.wallPoint.copy(wall.point);
      this.tangent.set(this.normal.z,0,-this.normal.x);
      this.centerError=i===0?(width*0.5-wall.dist):0;
      this.width=width;
      this.active=true;this.exitTime=0;found=true;
      break;
    }
    if(!found && this.active){
      this.exitTime+=dt;
      this.centerError=0;
      if(this.exitTime>0.16)this.reset();
    }
  }
}
