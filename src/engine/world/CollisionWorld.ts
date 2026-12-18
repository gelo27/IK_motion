import * as THREE from 'three';
import type { OBBCollider, RaycastHit } from '../types';

const _localOrig = new THREE.Vector3();
const _localDir = new THREE.Vector3();
const _localPos = new THREE.Vector3();
const _closest = new THREE.Vector3();
const _diff = new THREE.Vector3();
const _localNormal = new THREE.Vector3();
const _worldNormal = new THREE.Vector3();
const _tangential = new THREE.Vector3();
const _corner = new THREE.Vector3();

export function createOBBCollider(
  id: number,
  cx: number,
  cy: number,
  cz: number,
  sx: number,
  sy: number,
  sz: number,
  rx = 0,
  ry = 0,
  rz = 0,
  surfaceType: OBBCollider['surfaceType'] = 'floor',
  friction = 0.85,
  mesh?: THREE.Mesh
): OBBCollider {
  const pos = new THREE.Vector3(cx, cy, cz);
  const half = new THREE.Vector3(sx * 0.5, sy * 0.5, sz * 0.5);
  const quat = new THREE.Quaternion().setFromEuler(new THREE.Euler(rx, ry, rz));
  const invQuat = quat.clone().invert();

  // Compute tight world-space AABB for O(1) broadphase culling
  const aabbMin = new THREE.Vector3(Infinity, Infinity, Infinity);
  const aabbMax = new THREE.Vector3(-Infinity, -Infinity, -Infinity);

  for (let ix = -1; ix <= 1; ix += 2) {
    for (let iy = -1; iy <= 1; iy += 2) {
      for (let iz = -1; iz <= 1; iz += 2) {
        _corner.set(ix * half.x, iy * half.y, iz * half.z).applyQuaternion(quat).add(pos);
        aabbMin.min(_corner);
        aabbMax.max(_corner);
      }
    }
  }

  return {
    id,
    pos,
    half,
    quat,
    invQuat,
    aabbMin,
    aabbMax,
    friction,
    surfaceType,
    mesh,
  };
}

function rayIntersectsAABB(
  orig: THREE.Vector3,
  invDirX: number,
  invDirY: number,
  invDirZ: number,
  min: THREE.Vector3,
  max: THREE.Vector3,
  maxDist: number
): boolean {
  let tmin = 0;
  let tmax = maxDist;

  // X
  let t1 = (min.x - orig.x) * invDirX;
  let t2 = (max.x - orig.x) * invDirX;
  if (t1 > t2) { const tmp = t1; t1 = t2; t2 = tmp; }
  tmin = Math.max(tmin, t1);
  tmax = Math.min(tmax, t2);
  if (tmin > tmax) return false;

  // Y
  t1 = (min.y - orig.y) * invDirY;
  t2 = (max.y - orig.y) * invDirY;
  if (t1 > t2) { const tmp = t1; t1 = t2; t2 = tmp; }
  tmin = Math.max(tmin, t1);
  tmax = Math.min(tmax, t2);
  if (tmin > tmax) return false;

  // Z
  t1 = (min.z - orig.z) * invDirZ;
  t2 = (max.z - orig.z) * invDirZ;
  if (t1 > t2) { const tmp = t1; t1 = t2; t2 = tmp; }
  tmin = Math.max(tmin, t1);
  tmax = Math.min(tmax, t2);
  return tmin <= tmax;
}

/** Conservative capsule/OBB test: segment against a radius-expanded local box.
 * Rounded box corners may produce false positives, never intentionally miss a face.
 */
const _sweepA = new THREE.Vector3();
const _sweepB = new THREE.Vector3();
const _sweepDir = new THREE.Vector3();
export class CollisionWorld {
  public capsuleBlocked(a: THREE.Vector3, b: THREE.Vector3, radius: number, supportY: number, ignoreId = -1): boolean {
    for(const obb of this.colliders){
      if(obb.enabled===false || obb.id===ignoreId || obb.aabbMax.y<=supportY+0.012) continue;
      if(Math.max(a.x,b.x)+radius<obb.aabbMin.x || Math.min(a.x,b.x)-radius>obb.aabbMax.x ||
         Math.max(a.y,b.y)+radius<obb.aabbMin.y || Math.min(a.y,b.y)-radius>obb.aabbMax.y ||
         Math.max(a.z,b.z)+radius<obb.aabbMin.z || Math.min(a.z,b.z)-radius>obb.aabbMax.z) continue;
      _sweepA.copy(a).sub(obb.pos).applyQuaternion(obb.invQuat);
      _sweepB.copy(b).sub(obb.pos).applyQuaternion(obb.invQuat);
      _sweepDir.subVectors(_sweepB,_sweepA);
      let lo=0,hi=1,miss=false;
      for(let axis=0;axis<3;axis++){
        const x=_sweepA.getComponent(axis),d=_sweepDir.getComponent(axis),h=obb.half.getComponent(axis)+radius;
        if(Math.abs(d)<1e-8){if(Math.abs(x)>h){miss=true;break;}}
        else {
          const t1=(-h-x)/d,t2=(h-x)/d;
          lo=Math.max(lo,Math.min(t1,t2)); hi=Math.min(hi,Math.max(t1,t2));
          if(lo>hi){miss=true;break;}
        }
      }
      if(!miss)return true;
    }
    return false;
  }

  public colliders: OBBCollider[] = [];
  private nextId = 1;

  public addOBB(
    cx: number,
    cy: number,
    cz: number,
    sx: number,
    sy: number,
    sz: number,
    rx = 0,
    ry = 0,
    rz = 0,
    surfaceType: OBBCollider['surfaceType'] = 'floor',
    friction = 0.85,
    mesh?: THREE.Mesh
  ): OBBCollider {
    const obb = createOBBCollider(
      this.nextId++,
      cx,
      cy,
      cz,
      sx,
      sy,
      sz,
      rx,
      ry,
      rz,
      surfaceType,
      friction,
      mesh
    );
    this.colliders.push(obb);
    return obb;
  }

  public removeOBB(obb: OBBCollider): void {
    const idx = this.colliders.indexOf(obb);
    if (idx >= 0) this.colliders.splice(idx, 1);
  }

  public updateOBBTransform(obb: OBBCollider, pos: THREE.Vector3, quat: THREE.Quaternion): void {
    obb.pos.copy(pos);
    obb.quat.copy(quat);
    obb.invQuat.copy(quat).invert();
    obb.aabbMin.set(Infinity, Infinity, Infinity);
    obb.aabbMax.set(-Infinity, -Infinity, -Infinity);
    for (let ix = -1; ix <= 1; ix += 2) {
      for (let iy = -1; iy <= 1; iy += 2) {
        for (let iz = -1; iz <= 1; iz += 2) {
          _corner.set(ix * obb.half.x, iy * obb.half.y, iz * obb.half.z).applyQuaternion(quat).add(pos);
          obb.aabbMin.min(_corner);
          obb.aabbMax.max(_corner);
        }
      }
    }
  }

  public clear(): void {
    this.colliders.length = 0;
    this.nextId = 1;
  }

  /**
   * High-performance Zero-GC raycast with AABB broadphase culling.
   */
  public raycast(
    origin: THREE.Vector3,
    dir: THREE.Vector3,
    maxDist: number,
    outHit?: RaycastHit
  ): RaycastHit | null {
    let bestT = maxDist;
    let bestCollider: OBBCollider | null = null;
    let bestAxis = -1;
    let bestSign = 0;

    const invDirX = Math.abs(dir.x) < 1e-8 ? 1e8 : 1 / dir.x;
    const invDirY = Math.abs(dir.y) < 1e-8 ? 1e8 : 1 / dir.y;
    const invDirZ = Math.abs(dir.z) < 1e-8 ? 1e8 : 1 / dir.z;

    for (let i = 0; i < this.colliders.length; i++) {
      const obb = this.colliders[i];
      if (obb.enabled === false) continue;

      if (!rayIntersectsAABB(origin, invDirX, invDirY, invDirZ, obb.aabbMin, obb.aabbMax, bestT)) {
        continue;
      }

      _localOrig.copy(origin).sub(obb.pos).applyQuaternion(obb.invQuat);
      _localDir.copy(dir).applyQuaternion(obb.invQuat);

      let tmin = 0;
      let tmax = bestT;
      let hitAxis = -1;
      let hitSign = 0;
      let missed = false;

      // Axis X
      if (Math.abs(_localDir.x) < 1e-7) {
        if (_localOrig.x < -obb.half.x || _localOrig.x > obb.half.x) missed = true;
      } else {
        let t1 = (-obb.half.x - _localOrig.x) / _localDir.x;
        let t2 = (obb.half.x - _localOrig.x) / _localDir.x;
        let sign = -1;
        if (t1 > t2) { const tmp = t1; t1 = t2; t2 = tmp; sign = 1; }
        if (t1 > tmin) { tmin = t1; hitAxis = 0; hitSign = sign; }
        if (t2 < tmax) tmax = t2;
        if (tmin > tmax) missed = true;
      }

      // Axis Y
      if (!missed) {
        if (Math.abs(_localDir.y) < 1e-7) {
          if (_localOrig.y < -obb.half.y || _localOrig.y > obb.half.y) missed = true;
        } else {
          let t1 = (-obb.half.y - _localOrig.y) / _localDir.y;
          let t2 = (obb.half.y - _localOrig.y) / _localDir.y;
          let sign = -1;
          if (t1 > t2) { const tmp = t1; t1 = t2; t2 = tmp; sign = 1; }
          if (t1 > tmin) { tmin = t1; hitAxis = 1; hitSign = sign; }
          if (t2 < tmax) tmax = t2;
          if (tmin > tmax) missed = true;
        }
      }

      // Axis Z
      if (!missed) {
        if (Math.abs(_localDir.z) < 1e-7) {
          if (_localOrig.z < -obb.half.z || _localOrig.z > obb.half.z) missed = true;
        } else {
          let t1 = (-obb.half.z - _localOrig.z) / _localDir.z;
          let t2 = (obb.half.z - _localOrig.z) / _localDir.z;
          let sign = -1;
          if (t1 > t2) { const tmp = t1; t1 = t2; t2 = tmp; sign = 1; }
          if (t1 > tmin) { tmin = t1; hitAxis = 2; hitSign = sign; }
          if (t2 < tmax) tmax = t2;
          if (tmin > tmax) missed = true;
        }
      }

      if (!missed && tmin >= 0 && tmin < bestT && hitAxis !== -1) {
        bestT = tmin;
        bestCollider = obb;
        bestAxis = hitAxis;
        bestSign = hitSign;
      }
    }

    if (!bestCollider) return null;

    _localNormal.set(
      bestAxis === 0 ? bestSign : 0,
      bestAxis === 1 ? bestSign : 0,
      bestAxis === 2 ? bestSign : 0
    );
    _worldNormal.copy(_localNormal).applyQuaternion(bestCollider.quat).normalize();

    if (outHit) {
      outHit.dist = bestT;
      outHit.point.copy(origin).addScaledVector(dir, bestT);
      outHit.normal.copy(_worldNormal);
      outHit.collider = bestCollider;
      return outHit;
    }

    return {
      dist: bestT,
      point: origin.clone().addScaledVector(dir, bestT),
      normal: _worldNormal.clone(),
      collider: bestCollider,
    };
  }

  /**
   * Resolves sphere against all colliders using AABB broadphase.
   * Returns true if any collision occurred (and writes strongest normal into outNormal).
   */
  public resolveSphere(
    pos: THREE.Vector3,
    vel: THREE.Vector3 | null,
    radius: number,
    restitution = 0.12,
    friction = 0.85,
    outNormal?: THREE.Vector3
  ): boolean {
    let collided = false;
    const rSq = radius * radius;

    for (let i = 0; i < this.colliders.length; i++) {
      const obb = this.colliders[i];
      if (obb.enabled === false) continue;

      // Broadphase AABB check
      if (
        pos.x + radius < obb.aabbMin.x ||
        pos.x - radius > obb.aabbMax.x ||
        pos.y + radius < obb.aabbMin.y ||
        pos.y - radius > obb.aabbMax.y ||
        pos.z + radius < obb.aabbMin.z ||
        pos.z - radius > obb.aabbMax.z
      ) {
        continue;
      }

      _localPos.copy(pos).sub(obb.pos).applyQuaternion(obb.invQuat);

      const hx = obb.half.x;
      const hy = obb.half.y;
      const hz = obb.half.z;

      _closest.set(
        Math.max(-hx, Math.min(hx, _localPos.x)),
        Math.max(-hy, Math.min(hy, _localPos.y)),
        Math.max(-hz, Math.min(hz, _localPos.z))
      );

      _diff.copy(_localPos).sub(_closest);
      const distSq = _diff.lengthSq();
      if (distSq >= rSq) continue;

      let penetration = 0;
      if (distSq > 1e-8) {
        const dist = Math.sqrt(distSq);
        _localNormal.copy(_diff).divideScalar(dist);
        penetration = radius - dist;
      } else {
        const dx = hx - Math.abs(_localPos.x);
        const dy = hy - Math.abs(_localPos.y);
        const dz = hz - Math.abs(_localPos.z);
        if (dy <= dx && dy <= dz) {
          _localNormal.set(0, _localPos.y >= 0 ? 1 : -1, 0);
          penetration = dy + radius;
        } else if (dx <= dz) {
          _localNormal.set(_localPos.x >= 0 ? 1 : -1, 0, 0);
          penetration = dx + radius;
        } else {
          _localNormal.set(0, 0, _localPos.z >= 0 ? 1 : -1);
          penetration = dz + radius;
        }
      }

      _worldNormal.copy(_localNormal).applyQuaternion(obb.quat).normalize();
      pos.addScaledVector(_worldNormal, penetration);

      if (vel) {
        const vn = vel.dot(_worldNormal);
        if (vn < 0) {
          vel.addScaledVector(_worldNormal, -(1 + restitution) * vn);
          _tangential.copy(vel).addScaledVector(_worldNormal, -vel.dot(_worldNormal));
          const effFric = Math.min(1, friction * obb.friction);
          vel.sub(_tangential).addScaledVector(_tangential, effFric);
        }
      }

      if (outNormal) {
        outNormal.copy(_worldNormal);
      }
      collided = true;
    }

    return collided;
  }
}
