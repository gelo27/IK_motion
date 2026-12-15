import * as THREE from 'three';
import type { CollisionWorld } from './CollisionWorld';

export interface RopeNode {
  pos: THREE.Vector3;
  prevPos: THREE.Vector3;
  vel: THREE.Vector3;
  invMass: number;
}

export interface RopeClosestHit {
  s: number;
  dist: number;
  point: THREE.Vector3;
}

const _diff = new THREE.Vector3();
const _segDir = new THREE.Vector3();
const _proj = new THREE.Vector3();
const _corr = new THREE.Vector3();

export class VerletRope {
  public readonly anchor = new THREE.Vector3();
  public readonly nodeCount: number;
  public readonly segmentLength: number;
  public readonly totalLength: number;
  public readonly radius: number;
  public readonly nodes: RopeNode[] = [];

  // Coupled rider (character) attachment state
  public attached = false;
  public attachS = 2.0;
  public attachMass = 14.1;
  public readonly attachPos = new THREE.Vector3();
  public readonly attachPrevPos = new THREE.Vector3();
  public readonly attachVel = new THREE.Vector3();
  public readonly pumpAccel = new THREE.Vector3();
  public footGripActive = false;
  public footGripS = 3.2;
  public readonly footGripPos = new THREE.Vector3();
  public taut = false;
  public tension = 0;
  private prevAttachS = 2.0;

  constructor(
    anchor: THREE.Vector3,
    totalLength = 4.65,
    nodeCount = 25,
    radius = 0.032,
    nodeMass = 0.25
  ) {
    this.anchor.copy(anchor);
    this.nodeCount = Math.max(4, nodeCount);
    this.totalLength = Math.max(0.5, totalLength);
    this.segmentLength = this.totalLength / (this.nodeCount - 1);
    this.radius = radius;

    const invM = 1 / Math.max(0.05, nodeMass);
    for (let i = 0; i < this.nodeCount; i++) {
      const y = anchor.y - i * this.segmentLength;
      this.nodes.push({
        pos: new THREE.Vector3(anchor.x, y, anchor.z),
        prevPos: new THREE.Vector3(anchor.x, y, anchor.z),
        vel: new THREE.Vector3(),
        invMass: i === 0 ? 0 : invM,
      });
    }
    this.attachPos.copy(this.nodes[Math.min(this.nodeCount - 1, 10)].pos);
    this.attachPrevPos.copy(this.attachPos);
  }

  public reset(): void {
    this.attached = false;
    this.footGripActive = false;
    this.taut = false;
    this.tension = 0;
    this.prevAttachS = this.attachS;
    this.pumpAccel.set(0, 0, 0);
    this.attachVel.set(0, 0, 0);
    for (let i = 0; i < this.nodeCount; i++) {
      const n = this.nodes[i];
      n.pos.set(this.anchor.x, this.anchor.y - i * this.segmentLength, this.anchor.z);
      n.prevPos.copy(n.pos);
      n.vel.set(0, 0, 0);
    }
    this.attachPos.copy(this.nodes[Math.min(this.nodeCount - 1, 10)].pos);
    this.attachPrevPos.copy(this.attachPos);
  }

  /**
   * Attaches a heavy rider (e.g. human character) at arc-length s along the rope,
   * preserving incoming linear momentum into both the rider and adjacent rope nodes.
   */
  public attachRider(s: number, initialPos: THREE.Vector3, initialVel: THREE.Vector3, subDt = 1 / 480): void {
    const clampedS = THREE.MathUtils.clamp(s, 0.72, this.totalLength - 0.38);
    this.attached = true;
    this.attachS = clampedS;
    this.prevAttachS = clampedS;

    // Start attachPos near the closest valid point on the tether sphere so initial catch feels crisp
    _diff.copy(initialPos).sub(this.anchor);
    const d = _diff.length();
    if (d > clampedS && d > 1e-5) {
      this.attachPos.copy(this.anchor).addScaledVector(_diff, clampedS / d);
      this.taut = true;
    } else if (d < 0.25) {
      this.samplePoint(clampedS, this.attachPos);
      this.taut = false;
    } else {
      this.attachPos.copy(initialPos);
      this.taut = false;
    }

    // Preserve tangential velocity (project out radial outward spike if taut)
    this.attachVel.copy(initialVel);
    if (this.taut && d > 1e-5) {
      _diff.divideScalar(d);
      const vOut = this.attachVel.dot(_diff);
      if (vOut > 0) {
        this.attachVel.addScaledVector(_diff, -vOut);
      }
    }
    this.attachPrevPos.copy(this.attachPos).addScaledVector(this.attachVel, -subDt);
    this.pumpAccel.set(0, 0, 0);

    // Impart a gentle fraction of grab momentum into nearby rope nodes without excessive whip
    this.applyImpulseAt(clampedS, _corr.copy(this.attachVel).multiplyScalar(0.10));
  }

  public setFootGrip(s: number, worldPos: THREE.Vector3): void {
    if (!this.attached) return;
    this.footGripActive = true;
    this.footGripS = THREE.MathUtils.clamp(s, this.attachS + 0.35, this.totalLength - 0.04);
    this.footGripPos.copy(worldPos);
  }

  public clearFootGrip(): void {
    this.footGripActive = false;
  }

  public detachRider(): void {
    if (!this.attached) return;
    this.attached = false;
    this.footGripActive = false;
    this.taut = false;
    this.tension = 0;
    this.pumpAccel.set(0, 0, 0);
  }

  public applyImpulseAt(s: number, impulse: THREE.Vector3): void {
    const u = THREE.MathUtils.clamp(s / this.segmentLength, 1, this.nodeCount - 1);
    const i0 = Math.floor(u);
    const i1 = Math.min(this.nodeCount - 1, i0 + 1);
    const f = u - i0;

    if (this.nodes[i0].invMass > 0) {
      this.nodes[i0].prevPos.addScaledVector(impulse, -(1 - f) * (1 / 120) * 0.5);
    }
    if (i1 !== i0 && this.nodes[i1].invMass > 0) {
      this.nodes[i1].prevPos.addScaledVector(impulse, -f * (1 / 120) * 0.5);
    }
  }

  public applyVelocityKickAt(s: number, dv: THREE.Vector3, dt: number): void {
    const u = THREE.MathUtils.clamp(s / this.segmentLength, 1, this.nodeCount - 1);
    const i0 = Math.floor(u);
    const i1 = Math.min(this.nodeCount - 1, i0 + 1);
    const f = u - i0;
    const subDt = dt * 0.5;

    if (this.nodes[i0].invMass > 0) {
      this.nodes[i0].prevPos.addScaledVector(dv, -(1 - f) * subDt);
    }
    if (i1 !== i0 && this.nodes[i1].invMass > 0) {
      this.nodes[i1].prevPos.addScaledVector(dv, -f * subDt);
    }
  }

  public step(dt: number, gravity: number, world?: CollisionWorld, airDrag = 1.05): void {
    // Compensate attachPos & attachPrevPos for climb/descent arc-length changes so climbing
    // does not inject artificial radial velocity or bungee rebound when stopping.
    if (this.attached) {
      const deltaS = this.attachS - this.prevAttachS;
      this.prevAttachS = this.attachS;
      if (Math.abs(deltaS) > 1e-6) {
        _diff.copy(this.attachPos).sub(this.anchor);
        const distNow = _diff.length();
        if (distNow > 1e-5) {
          _diff.divideScalar(distNow);
          if (this.taut || distNow >= this.attachS * 0.96) {
            this.attachPos.addScaledVector(_diff, deltaS);
            this.attachPrevPos.addScaledVector(_diff, deltaS);
          }
          // Remove residual radial velocity along the rope axis so climbing/sliding stays dead-steady
          _corr.copy(this.attachPos).sub(this.attachPrevPos);
          const radStep = _corr.dot(_diff);
          if (Math.abs(radStep) > 1e-6) {
            this.attachPrevPos.addScaledVector(_diff, radStep * 0.85);
          }
        }
      }
    }

    const substeps = 4;
    const subDt = dt / substeps;
    const subDtSq = subDt * subDt;
    const damp = Math.max(0, 1 - airDrag * subDt);
    const riderDamp = Math.max(0, 1 - 0.18 * subDt);

    for (let stepIdx = 0; stepIdx < substeps; stepIdx++) {
      // 1. Verlet integration for all free nodes
      for (let i = 1; i < this.nodeCount; i++) {
        const n = this.nodes[i];
        const vx = (n.pos.x - n.prevPos.x) * damp;
        const vy = (n.pos.y - n.prevPos.y) * damp;
        const vz = (n.pos.z - n.prevPos.z) * damp;
        n.prevPos.copy(n.pos);
        n.pos.x += vx;
        n.pos.y += vy - gravity * subDtSq;
        n.pos.z += vz;
      }

      // 2. Rider integration & exact radial tether constraint (inextensible upper pendulum)
      if (this.attached) {
        const vx = (this.attachPos.x - this.attachPrevPos.x) * riderDamp;
        const vy = (this.attachPos.y - this.attachPrevPos.y) * riderDamp;
        const vz = (this.attachPos.z - this.attachPrevPos.z) * riderDamp;
        this.attachPrevPos.copy(this.attachPos);

        this.attachPos.x += vx + this.pumpAccel.x * subDtSq;
        this.attachPos.y += vy + (this.pumpAccel.y - gravity) * subDtSq;
        this.attachPos.z += vz + this.pumpAccel.z * subDtSq;

        if (world) {
          world.resolveSphere(this.attachPos, null, 0.22, 0.05, 0.85);
        }

        _diff.copy(this.attachPos).sub(this.anchor);
        const dist = _diff.length();
        if (dist > this.attachS && dist > 1e-6) {
          const stretch = dist - this.attachS;
          _diff.divideScalar(dist);
          this.attachPos.copy(this.anchor).addScaledVector(_diff, this.attachS);
          // Damp outward/rebound radial velocity on the tether sphere so catches & stops don't bounce
          _corr.copy(this.attachPos).sub(this.attachPrevPos);
          const radVelStep = _corr.dot(_diff);
          if (radVelStep < 0) {
            this.attachPrevPos.addScaledVector(_diff, radVelStep * 0.75);
          }
          this.taut = true;
          this.tension = THREE.MathUtils.clamp(stretch / Math.max(0.002, gravity * subDtSq), 0.2, 2.5);
        } else {
          this.taut = false;
          this.tension = 0;
        }
      }

      // 3. Alternating Gauss-Seidel distance & bending constraints + rider coupling
      const uAttach = this.attached
        ? THREE.MathUtils.clamp(this.attachS / this.segmentLength, 0.5, this.nodeCount - 1.5)
        : -1;
      const k0 = Math.floor(uAttach);
      const k1 = Math.min(this.nodeCount - 1, k0 + 1);
      const kf = uAttach - k0;

      const footCoupled = this.attached && this.footGripActive && this.footGripS > this.attachS + 0.32;
      const uFoot = footCoupled
        ? THREE.MathUtils.clamp(this.footGripS / this.segmentLength, 0.5, this.nodeCount - 1.001)
        : -1;
      const f0 = Math.floor(uFoot);
      const f1 = Math.min(this.nodeCount - 1, f0 + 1);
      const ff = uFoot - f0;

      const iterations = 24;
      for (let iter = 0; iter < iterations; iter++) {
        this.nodes[0].pos.copy(this.anchor);

        if (this.attached) {
          // Couple the two straddling rope nodes tightly to the heavy character grip point (one-way, no springy back-tug)
          const n0 = this.nodes[k0];
          const n1 = this.nodes[k1];
          _proj.lerpVectors(n0.pos, n1.pos, kf);
          _corr.copy(this.attachPos).sub(_proj);
          if (n0.invMass > 0) n0.pos.addScaledVector(_corr, (1 - kf) * 0.94);
          if (n1.invMass > 0) n1.pos.addScaledVector(_corr, kf * 0.94);

          if (footCoupled) {
            const fn0 = this.nodes[f0];
            const fn1 = this.nodes[f1];
            _proj.lerpVectors(fn0.pos, fn1.pos, ff);
            _corr.copy(this.footGripPos).sub(_proj);
            if (fn0.invMass > 0) fn0.pos.addScaledVector(_corr, (1 - ff) * 0.36);
            if (fn1.invMass > 0) fn1.pos.addScaledVector(_corr, ff * 0.36);
          }
        }

        const forward = (iter & 1) === 0;
        for (let step = 0; step < this.nodeCount - 1; step++) {
          const i = forward ? step : this.nodeCount - 2 - step;
          const a = this.nodes[i];
          const b = this.nodes[i + 1];
          _diff.subVectors(b.pos, a.pos);
          const d = _diff.length();
          if (d < 1e-6) continue;
          const invSum = a.invMass + b.invMass;
          if (invSum <= 0) continue;
          const error = (d - this.segmentLength) / d;
          const wA = a.invMass / invSum;
          const wB = b.invMass / invSum;
          a.pos.addScaledVector(_diff, error * wA);
          b.pos.addScaledVector(_diff, -error * wB);
        }

        // Mild skip-1 bending resistance so rope curves cleanly without sharp kinks or bounce
        if (iter % 2 === 0) {
          const bendMax = this.segmentLength * 1.94;
          for (let i = 0; i < this.nodeCount - 2; i++) {
            const a = this.nodes[i];
            const c = this.nodes[i + 2];
            _diff.subVectors(c.pos, a.pos);
            const d = _diff.length();
            if (d > 1e-5 && d < bendMax) {
              const invSum = a.invMass + c.invMass;
              if (invSum <= 0) continue;
              const push = ((d - bendMax) / d) * 0.018;
              a.pos.addScaledVector(_diff, push * (a.invMass / invSum));
              c.pos.addScaledVector(_diff, -push * (c.invMass / invSum));
            }
          }
        }

        // Keep rope nodes out of world geometry (floor, platforms, crates)
        if (world && iter >= iterations - 2) {
          for (let i = 1; i < this.nodeCount; i++) {
            world.resolveSphere(this.nodes[i].pos, null, this.radius, 0.05, 0.85);
          }
        }
      }
    }

    // 4. Update explicit velocities for external collisions & rider readout
    const invSubDt = 1 / Math.max(1e-5, subDt);
    for (let i = 1; i < this.nodeCount; i++) {
      const n = this.nodes[i];
      n.vel.copy(n.pos).sub(n.prevPos).multiplyScalar(invSubDt);
    }
    if (this.attached) {
      this.attachVel.copy(this.attachPos).sub(this.attachPrevPos).multiplyScalar(invSubDt);
    }
  }

  public samplePoint(s: number, out: THREE.Vector3): THREE.Vector3 {
    const u = THREE.MathUtils.clamp(s / this.segmentLength, 0, this.nodeCount - 1);
    const i0 = Math.min(this.nodeCount - 2, Math.floor(u));
    const f = u - i0;
    return out.lerpVectors(this.nodes[i0].pos, this.nodes[i0 + 1].pos, f);
  }

  /** Returns unit tangent pointing DOWN the rope (from anchor toward bottom tip). */
  public sampleTangent(s: number, out: THREE.Vector3): THREE.Vector3 {
    const u = THREE.MathUtils.clamp(s / this.segmentLength, 0, this.nodeCount - 1.001);
    const i0 = Math.min(this.nodeCount - 2, Math.floor(u));
    out.subVectors(this.nodes[i0 + 1].pos, this.nodes[i0].pos);
    const len = out.length();
    if (len > 1e-6) return out.divideScalar(len);
    return out.set(0, -1, 0);
  }

  public sampleVelocity(s: number, out: THREE.Vector3): THREE.Vector3 {
    const u = THREE.MathUtils.clamp(s / this.segmentLength, 0, this.nodeCount - 1);
    const i0 = Math.min(this.nodeCount - 2, Math.floor(u));
    const f = u - i0;
    return out.lerpVectors(this.nodes[i0].vel, this.nodes[i0 + 1].vel, f);
  }

  public closestPoint(point: THREE.Vector3, outHit: RopeClosestHit): RopeClosestHit {
    let bestDistSq = Infinity;
    let bestS = 0;

    for (let i = 0; i < this.nodeCount - 1; i++) {
      const a = this.nodes[i].pos;
      const b = this.nodes[i + 1].pos;
      _segDir.subVectors(b, a);
      const lenSq = _segDir.lengthSq();
      let t = 0;
      if (lenSq > 1e-8) {
        _diff.subVectors(point, a);
        t = THREE.MathUtils.clamp(_diff.dot(_segDir) / lenSq, 0, 1);
      }
      _proj.copy(a).addScaledVector(_segDir, t);
      const dSq = _proj.distanceToSquared(point);
      if (dSq < bestDistSq) {
        bestDistSq = dSq;
        bestS = (i + t) * this.segmentLength;
        outHit.point.copy(_proj);
      }
    }

    outHit.s = bestS;
    outHit.dist = Math.sqrt(bestDistSq);
    return outHit;
  }

  /** Collides an external dynamic sphere (ball, crate, walking limb) against the free rope. */
  public resolveExternalSphere(
    pos: THREE.Vector3,
    vel: THREE.Vector3,
    radius: number,
    sphereMass = 1.0,
    dt = 1 / 120
  ): boolean {
    let hitAny = false;
    const minD = radius + this.radius;
    const minDSq = minD * minD;
    const subDt = dt * 0.5;

    for (let i = 1; i < this.nodeCount; i++) {
      const n = this.nodes[i];
      _diff.subVectors(n.pos, pos);
      const dSq = _diff.lengthSq();
      if (dSq >= minDSq || dSq < 1e-8) continue;

      const d = Math.sqrt(dSq);
      _diff.divideScalar(d);
      const pen = minD - d;

      const nodeMass = 1 / Math.max(1e-4, n.invMass);
      const wNode = sphereMass / (sphereMass + nodeMass);
      const wSphere = 1 - wNode;

      n.pos.addScaledVector(_diff, pen * wNode);
      pos.addScaledVector(_diff, -pen * wSphere);

      const relVn = _segDir.subVectors(vel, n.vel).dot(_diff);
      if (relVn > 0) {
        const j = relVn * 1.15;
        n.prevPos.addScaledVector(_diff, -j * wNode * subDt);
        vel.addScaledVector(_diff, -j * wSphere * 0.65);
      }
      hitAny = true;
    }
    return hitAny;
  }

  public getSwingAngleRad(): number {
    const refPos = this.attached ? this.attachPos : this.nodes[this.nodeCount - 1].pos;
    _diff.subVectors(refPos, this.anchor);
    const len = _diff.length();
    if (len < 1e-5) return 0;
    return Math.acos(THREE.MathUtils.clamp(-_diff.y / len, -1, 1));
  }
}
