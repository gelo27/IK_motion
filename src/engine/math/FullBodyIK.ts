import * as THREE from 'three';
import { solveTwoBoneIK, type JointFlexionLimits } from '../math/ikSolver';

export interface BodyIKChain {
  root: THREE.Vector3;
  mid: THREE.Vector3;
  end: THREE.Vector3;
  target: THREE.Vector3;
  pole: THREE.Vector3;
  proximalLength: number;
  distalLength: number;
  limits: JointFlexionLimits;
  weight: number;
  priority: number;
}

/** Bounded shared-root position solver. All targets are world-space.
 * A common translation couples chains; the root budget is measured from
 * the input pose, not accumulated across iterations.
 */
export class FullBodyIK {
  private readonly offset = new THREE.Vector3();
  private readonly correction = new THREE.Vector3();
  private readonly axis = new THREE.Vector3();
  private readonly root = new THREE.Vector3();
  private readonly mid = new THREE.Vector3();
  private readonly end = new THREE.Vector3();

  solve(chains: readonly BodyIKChain[], outOffset: THREE.Vector3, iterations = 4, rootBudget = 0.08): number {
    this.offset.set(0, 0, 0);
    const budget = Math.max(0, rootBudget);
    const count = Math.max(1, Math.min(8, Math.floor(iterations)));
    for (let pass = 0; pass < count; pass++) {
      this.correction.set(0, 0, 0);
      let total = 0;
      for (const chain of chains) {
        const w = THREE.MathUtils.clamp(chain.weight, 0, 1) * Math.max(0, chain.priority);
        if (w === 0) continue;
        this.root.copy(chain.root).add(this.offset);
        this.axis.subVectors(chain.target, this.root);
        const dist = this.axis.length();
        const a = chain.proximalLength, b = chain.distalLength;
        const maxReach = Math.sqrt(a*a + b*b + 2*a*b*Math.cos(chain.limits.min)) * 0.99;
        const minReach = Math.sqrt(Math.max(0, a*a + b*b + 2*a*b*Math.cos(chain.limits.max)));
        if (dist > 1e-7) {
          const error = dist - THREE.MathUtils.clamp(dist, minReach, maxReach);
          this.correction.addScaledVector(this.axis, w * error / dist);
        }
        total += w;
      }
      if (total <= 0) break;
      this.offset.addScaledVector(this.correction, 0.65 / total);
      if (this.offset.lengthSq() > budget * budget) this.offset.setLength(budget);
    }
    outOffset.copy(this.offset);
    let maxError = 0;
    for (const chain of chains) {
      const w = THREE.MathUtils.clamp(chain.weight, 0, 1);
      if (w === 0) continue;
      this.root.copy(chain.root).add(this.offset);
      solveTwoBoneIK(this.root, chain.target, chain.pole, chain.proximalLength,
        chain.distalLength, this.mid, this.end, 0.992, chain.limits, chain.mid);
      chain.mid.lerp(this.mid, w);
      chain.end.lerp(this.end, w);
      maxError = Math.max(maxError, chain.end.distanceTo(chain.target));
    }
    return maxError;
  }
}
