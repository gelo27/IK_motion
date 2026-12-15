import * as THREE from 'three';
import type { CollisionWorld } from '../world/CollisionWorld';
import type { RaycastHit } from '../types';
import type { AnthropometryConfig, TerrainProbeResult } from './BiomechanicsConfig';
import { solveTwoBoneIK,KNEE_LIMITS } from '../math/ikSolver';

const down=new THREE.Vector3(0,-1,0);
const hit=():RaycastHit=>({dist:0,point:new THREE.Vector3(),normal:new THREE.Vector3(),collider:null as never});
export type ObstacleAction='none'|'step-up'|'step-over'|'blocked'|'climb';
export class ObstacleLocomotion {
  action:ObstacleAction='none';
  height=0;
  readonly obstacleEnd=new THREE.Vector3();
  private readonly probe=hit();
  private readonly ground=hit();
  private readonly origin=new THREE.Vector3();
  private readonly dir=new THREE.Vector3();
  private readonly candidate=new THREE.Vector3();
  private readonly toe=new THREE.Vector3();
  private readonly heel=new THREE.Vector3();
  private readonly knee=new THREE.Vector3();
  private readonly end=new THREE.Vector3();
  private readonly pole=new THREE.Vector3();
  private readonly start=new THREE.Vector3();
  private readonly path=new THREE.Vector3();

  /** Only a face intersecting the commanded travel direction can trigger traversal. */
  classify(world:CollisionWorld,pelvis:THREE.Vector3,move:THREE.Vector3,floor:number,p:AnthropometryConfig):ObstacleAction {
    this.action='none';this.height=0;
    if(floor< -9||move.lengthSq()<0.01)return this.action;
    const scale=p.footSoleOffset/0.08;
    this.dir.copy(move);this.dir.y=0;this.dir.normalize();
    this.origin.set(pelvis.x,floor+0.07*scale,pelvis.z);
    const face=world.raycast(this.origin,this.dir,0.56*scale,this.probe);
    if(!face||Math.abs(face.normal.y)>0.35||face.normal.dot(this.dir)>-0.45||face.collider.surfaceType==='ramp'||face.collider.surfaceType==='stairs')return this.action;
    const obb=face.collider;
    // Sample the actual top just past the face.
    this.origin.copy(face.point).addScaledVector(this.dir,0.035*scale);
    this.origin.y=floor+p.standingPelvisHeight+p.spineLen+0.2;
    const top=world.raycast(this.origin,down,p.standingPelvisHeight+p.spineLen+0.3,this.ground);
    if(!top||top.collider!==obb||top.normal.y<0.85){
      this.action='blocked';return this.action;
    }
    this.height=top.point.y-floor;
    if(this.height>=p.standingPelvisHeight-1e-5){this.action='climb';return this.action;}
    if(this.height>0.40*scale){this.action='blocked';return this.action;}
    // For a shallow low obstacle check that its far side returns to the same floor.
    this.origin.copy(face.point).addScaledVector(this.dir,0.34*scale);this.origin.y=floor+0.48*scale;
    const far=world.raycast(this.origin,down,0.65*scale,this.ground);
    if(this.height<=0.26*scale&&far&&Math.abs(far.point.y-floor)<0.055*scale&&far.normal.y>0.85){
      this.obstacleEnd.copy(far.point).addScaledVector(this.dir,0.10*scale);
      this.action='step-over';
    } else this.action='step-up';
    return this.action;
  }

  /** Reject a side/top hit if the torso is not approaching that level. */
  acceptsSupport(y:number,normalY:number,terrain:TerrainProbeResult,p:AnthropometryConfig):boolean {
    if(normalY<0.55)return false;
    const scale=p.footSoleOffset/0.08;
    if(y<=terrain.centerY+0.10*scale)return true;
    if(terrain.isStairAscent && y<=Math.max(terrain.centerY,terrain.aheadY)+0.055*scale)return true;
    if(terrain.aheadNormalY<0.985 && y<=Math.max(terrain.centerY,terrain.aheadY)+0.18*scale)return true;
    return this.action==='step-up' && y<=terrain.centerY+this.height+0.04*scale;
  }

  /** Conservative clearance checks for a candidate sole and its full leg.
   * Only used on level terrain; stair/ramp IK retains its established solver.
   */
  correctFoot(world:CollisionWorld,hip:THREE.Vector3,previous:THREE.Vector3,target:THREE.Vector3,
    planted:THREE.Vector3,fwd:THREE.Vector3,right:THREE.Vector3,side:number,terrain:TerrainProbeResult,
    p:AnthropometryConfig,swing:boolean,outNormal:THREE.Vector3,invalidSupport=false):number|null {
    if(terrain.centerY < -9 || terrain.isStairAscent || terrain.isStairDescent || terrain.centerNormalY<0.985 || terrain.aheadNormalY<0.985 || this.action==='step-up')return null;
    const h=p.footSoleOffset/0.08;
    const floor=terrain.centerY;
    const lift=swing?Math.max(0,Math.min((invalidSupport?0.08:0.62)*h,target.y-floor-p.footSoleOffset)):0;
    this.start.copy(target);
    this.pole.copy(fwd).addScaledVector(right,side*0.025);
    // Fast path: only search if the planned foot/leg is close to non-support geometry.
    this.heel.copy(target).addScaledVector(fwd,-0.065*h);
    this.toe.copy(target).addScaledVector(fwd,0.12*h);
    solveTwoBoneIK(hip,target,this.pole,p.thighLen,p.shinLen,this.knee,this.end,0.992,KNEE_LIMITS);
    const suspicious=invalidSupport || target.y>floor+p.footSoleOffset+lift+0.085*h ||
      world.capsuleBlocked(this.heel,this.toe,0.06*h,floor) ||
      world.capsuleBlocked(this.knee,this.end,0.055*h,floor) ||
      world.capsuleBlocked(hip,this.knee,0.065*h,floor) ||
      (swing&&world.capsuleBlocked(previous,target,0.055*h,floor));
    if(!suspicious)return null;
    // Search medial, fore/aft, then the last plant. Preserve left/right separation.
    for(let i=0;i<9;i++){
      this.candidate.copy(i===8?planted:this.start);
      if(i===1||i===2||i===3||i===4)this.candidate.addScaledVector(right,-side*(i<=2?0.06:0.12)*h);
      if(i===2||i===4)this.candidate.addScaledVector(fwd,-0.10*h);
      if(i===5||i===6)this.candidate.addScaledVector(fwd,(i===5?-0.16:0.16)*h);
      if(i===7)this.candidate.copy(hip);
      const medial=this.path.copy(this.candidate).sub(hip).dot(right)*side;
      if(medial < -0.075*h)this.candidate.addScaledVector(right,side*(-0.075*h-medial));
      this.origin.set(this.candidate.x,floor+0.43*h,this.candidate.z);
      const surface=world.raycast(this.origin,down,0.90*h,this.ground);
      if(!surface||!this.acceptsSupport(surface.point.y,surface.normal.y,terrain,p)||Math.abs(surface.point.y-floor)>0.13*h)continue;
      const y=surface.point.y;
      this.candidate.y=y+p.footSoleOffset+lift;
      this.heel.copy(this.candidate).addScaledVector(fwd,-0.065*h);
      this.toe.copy(this.candidate).addScaledVector(fwd,0.12*h);
      if(world.capsuleBlocked(this.heel,this.toe,0.06*h,y))continue;
      solveTwoBoneIK(hip,this.candidate,this.pole,p.thighLen,p.shinLen,this.knee,this.end,0.992,KNEE_LIMITS);
      if(this.end.distanceToSquared(this.candidate)>0.0064*h*h||
        world.capsuleBlocked(hip,this.knee,0.065*h,y)||world.capsuleBlocked(this.knee,this.end,0.055*h,y))continue;
      if(swing&&world.capsuleBlocked(previous,this.candidate,0.045*h,y))continue;
      target.copy(this.candidate);outNormal.copy(surface.normal);return y;
    }
    // Never pull a rejected target up onto a side wall. Keep last usable position
    // if its support is still present, otherwise let edge-support logic recover.
    this.origin.set(planted.x,floor+0.18*h,planted.z);
    const old=world.raycast(this.origin,down,0.60*h,this.ground);
    if(old&&Math.abs(old.point.y-floor)<0.13*h){
      this.candidate.copy(planted);this.candidate.y=old.point.y+p.footSoleOffset;
      this.heel.copy(this.candidate).addScaledVector(fwd,-0.065*h);
      this.toe.copy(this.candidate).addScaledVector(fwd,0.12*h);
      if(!world.capsuleBlocked(this.heel,this.toe,0.06*h,old.point.y)){
        target.copy(this.candidate);outNormal.copy(old.normal);return old.point.y;
      }
    }
    target.copy(hip);target.y=floor+p.footSoleOffset;
    outNormal.set(0,1,0);
    return -10;
  }
}
