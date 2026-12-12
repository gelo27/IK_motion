import * as THREE from 'three';

/** Closest points on two finite segments, including degenerate point segments. */
export function closestSegmentParameters(a: THREE.Vector3,b: THREE.Vector3,c: THREE.Vector3,d: THREE.Vector3,out: THREE.Vector2): void {
  const ux=b.x-a.x,uy=b.y-a.y,uz=b.z-a.z;
  const vx=d.x-c.x,vy=d.y-c.y,vz=d.z-c.z;
  const wx=a.x-c.x,wy=a.y-c.y,wz=a.z-c.z;
  const aa=ux*ux+uy*uy+uz*uz, ee=vx*vx+vy*vy+vz*vz;
  const f=vx*wx+vy*wy+vz*wz;
  let s=0,t=0;
  const clamp=(n:number)=>Math.max(0,Math.min(1,n));
  if(aa<=1e-12) t=ee<=1e-12?0:clamp(f/ee);
  else {
    const cc=ux*wx+uy*wy+uz*wz;
    if(ee<=1e-12) s=clamp(-cc/aa);
    else {
      const bb=ux*vx+uy*vy+uz*vz, denom=aa*ee-bb*bb;
      if(denom>1e-12) s=clamp((bb*f-cc*ee)/denom);
      t=(bb*s+f)/ee;
      if(t<0){t=0;s=clamp(-cc/aa);}
      else if(t>1){t=1;s=clamp((bb-cc)/aa);}
    }
  }
  out.set(s,t);
}
