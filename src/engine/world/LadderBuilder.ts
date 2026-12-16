import * as THREE from 'three';

export type LadderKind = 'vertical_steel' | 'angled_aluminum' | 'steep_ship' | 'rope_ladder';

export interface LadderCreateConfig {
  id: string;
  kind: LadderKind;
  bottomCenter: THREE.Vector3;
  topCenter: THREE.Vector3;
  outHoriz: THREE.Vector3;
  width: number;
  rungSpacing: number;
  topDeckY: number;
  bottomFloorY: number;
  hasSideHandrails?: boolean;
  handrailOutOffset?: number;
  topExtensionHeight?: number;
  isFlexible?: boolean;
  supportsRailSlide?: boolean;
}

export interface LadderDef {
  id: string;
  kind: LadderKind;
  bottomCenter: THREE.Vector3;
  topCenter: THREE.Vector3;
  outHoriz: THREE.Vector3;
  climbFwd: THREE.Vector3;
  climbRight: THREE.Vector3;
  axisUp: THREE.Vector3;
  outNormal: THREE.Vector3;
  length: number;
  width: number;
  rungSpacing: number;
  rungPositions: number[];
  tiltRad: number;
  hasSideHandrails: boolean;
  handrailOutOffset: number;
  topExtensionHeight: number;
  topDeckY: number;
  bottomFloorY: number;
  isFlexible: boolean;
  supportsRailSlide: boolean;
  swayPitch: number;
  swayPitchVel: number;
  swayRoll: number;
  swayRollVel: number;
  bowOffset: number;
  targetBowOffset: number;
  baseQuat: THREE.Quaternion;
  swayQuat: THREE.Quaternion;
  swingPivotGroup?: THREE.Group;
}

const _basisX = new THREE.Vector3();
const _basisY = new THREE.Vector3();
const _basisZ = new THREE.Vector3();
const _basisMat = new THREE.Matrix4();
const _qPitch = new THREE.Quaternion();
const _qRoll = new THREE.Quaternion();
const _localPt = new THREE.Vector3();
const _up = new THREE.Vector3(0, 1, 0);

export function createLadderDef(cfg: LadderCreateConfig): LadderDef {
  const outHoriz = cfg.outHoriz.clone().setY(0).normalize();
  const climbFwd = outHoriz.clone().negate();
  // Match RagdollPhysics right = (fwd.z, 0, -fwd.x)
  const climbRight = new THREE.Vector3(climbFwd.z, 0, -climbFwd.x).normalize();

  const span = new THREE.Vector3().subVectors(cfg.topCenter, cfg.bottomCenter);
  const length = Math.max(0.5, span.length());
  const axisUp = span.clone().divideScalar(length);

  // Perpendicular outward normal from ladder face toward climber
  const outNormal = new THREE.Vector3().crossVectors(axisUp, climbRight).normalize();
  const tiltRad = Math.acos(THREE.MathUtils.clamp(axisUp.dot(_up), -1, 1));

  // Right-handed basis: X = cross(axisUp, outNormal) = -climbRight, Y = axisUp, Z = outNormal
  _basisY.copy(axisUp);
  _basisZ.copy(outNormal);
  _basisX.crossVectors(_basisY, _basisZ).normalize();
  _basisMat.makeBasis(_basisX, _basisY, _basisZ);
  const baseQuat = new THREE.Quaternion().setFromRotationMatrix(_basisMat);

  // Discrete rung distances along axisUp from bottomCenter
  const rungPositions: number[] = [];
  const startS = cfg.kind === 'rope_ladder' ? 0.12 : cfg.rungSpacing * 0.92;
  const endS = length - (cfg.kind === 'steep_ship' ? 0.16 : 0.08);
  for (let s = startS; s <= endS + 1e-4; s += cfg.rungSpacing) {
    rungPositions.push(Math.min(endS, s));
  }
  if (rungPositions.length === 0) {
    rungPositions.push(length * 0.5);
  }

  return {
    id: cfg.id,
    kind: cfg.kind,
    bottomCenter: cfg.bottomCenter.clone(),
    topCenter: cfg.topCenter.clone(),
    outHoriz,
    climbFwd,
    climbRight,
    axisUp,
    outNormal,
    length,
    width: cfg.width,
    rungSpacing: cfg.rungSpacing,
    rungPositions,
    tiltRad,
    hasSideHandrails: !!cfg.hasSideHandrails,
    handrailOutOffset: cfg.handrailOutOffset ?? 0,
    topExtensionHeight: cfg.topExtensionHeight ?? 0,
    topDeckY: cfg.topDeckY,
    bottomFloorY: cfg.bottomFloorY,
    isFlexible: !!cfg.isFlexible,
    supportsRailSlide: cfg.supportsRailSlide ?? (cfg.kind === 'vertical_steel' || cfg.kind === 'angled_aluminum'),
    swayPitch: 0,
    swayPitchVel: 0,
    swayRoll: 0,
    swayRollVel: 0,
    bowOffset: 0,
    targetBowOffset: 0,
    baseQuat,
    swayQuat: new THREE.Quaternion(),
  };
}

export function getLadderWorldPoint(
  ladder: LadderDef,
  s: number,
  lateralOffset: number,
  normalOffset: number,
  out: THREE.Vector3
): THREE.Vector3 {
  const distFromTop = ladder.length - s;
  _localPt
    .copy(ladder.axisUp)
    .multiplyScalar(-distFromTop)
    .addScaledVector(ladder.climbRight, lateralOffset)
    .addScaledVector(ladder.outNormal, normalOffset);

  if (ladder.isFlexible) {
    _localPt.applyQuaternion(ladder.swayQuat);
    const frac = THREE.MathUtils.clamp(s / Math.max(0.1, ladder.length), 0, 1);
    const bow = ladder.bowOffset * Math.sin(Math.PI * frac);
    _localPt.addScaledVector(ladder.outNormal, bow);
  }

  return out.copy(ladder.topCenter).add(_localPt);
}

export function getNearestRungIndex(ladder: LadderDef, s: number): number {
  const rungs = ladder.rungPositions;
  let bestIdx = 0;
  let bestDist = Infinity;
  for (let i = 0; i < rungs.length; i++) {
    const d = Math.abs(rungs[i] - s);
    if (d < bestDist) {
      bestDist = d;
      bestIdx = i;
    }
  }
  return bestIdx;
}

export function injectLadderImpulse(
  ladder: LadderDef,
  pitchImpulse: number,
  rollImpulse: number,
  targetBow = 0
): void {
  if (!ladder.isFlexible) return;
  ladder.swayPitchVel = THREE.MathUtils.clamp(ladder.swayPitchVel + pitchImpulse, -1.8, 1.8);
  ladder.swayRollVel = THREE.MathUtils.clamp(ladder.swayRollVel + rollImpulse, -1.6, 1.6);
  ladder.targetBowOffset = THREE.MathUtils.clamp(targetBow, -0.14, 0.14);
}

export function stepLadders(ladders: LadderDef[], dt: number): void {
  for (let i = 0; i < ladders.length; i++) {
    const lad = ladders[i];
    if (!lad.isFlexible) continue;

    const kSpring = 12.5;
    const cDamp = 2.6;
    const accP = -kSpring * lad.swayPitch - cDamp * lad.swayPitchVel;
    const accR = -kSpring * 0.92 * lad.swayRoll - cDamp * lad.swayRollVel;

    lad.swayPitchVel += accP * dt;
    lad.swayRollVel += accR * dt;
    lad.swayPitch = THREE.MathUtils.clamp(lad.swayPitch + lad.swayPitchVel * dt, -0.24, 0.24);
    lad.swayRoll = THREE.MathUtils.clamp(lad.swayRoll + lad.swayRollVel * dt, -0.18, 0.18);

    const bowBlend = 1 - Math.exp(-8 * dt);
    lad.bowOffset += (lad.targetBowOffset - lad.bowOffset) * bowBlend;
    lad.targetBowOffset *= Math.exp(-3.5 * dt);

    _qPitch.setFromAxisAngle(lad.climbRight, lad.swayPitch);
    _qRoll.setFromAxisAngle(lad.outNormal, -lad.swayRoll);
    lad.swayQuat.copy(_qPitch).multiply(_qRoll);

    if (lad.swingPivotGroup) {
      lad.swingPivotGroup.position.copy(lad.topCenter);
      lad.swingPivotGroup.quaternion.copy(lad.swayQuat).multiply(lad.baseQuat);
    }
  }
}

export interface LadderMeshAssets {
  group: THREE.Group;
  geometries: THREE.BufferGeometry[];
  materials: THREE.Material[];
}

export function buildLadderVisuals(ladder: LadderDef): LadderMeshAssets {
  const geometries: THREE.BufferGeometry[] = [];
  const materials: THREE.Material[] = [];
  const trackGeo = <T extends THREE.BufferGeometry>(g: T): T => {
    geometries.push(g);
    return g;
  };
  const trackMat = <T extends THREE.Material>(m: T): T => {
    materials.push(m);
    return m;
  };

  const root = new THREE.Group();
  const pivot = new THREE.Group();
  pivot.position.copy(ladder.topCenter);
  pivot.quaternion.copy(ladder.baseQuat);
  root.add(pivot);
  ladder.swingPivotGroup = pivot;

  const halfW = ladder.width * 0.5;
  const len = ladder.length;

  if (ladder.kind === 'vertical_steel') {
    const railMat = trackMat(new THREE.MeshStandardMaterial({ color: 0x334155, roughness: 0.42, metalness: 0.72 }));
    const rungMat = trackMat(new THREE.MeshStandardMaterial({ color: 0xeab308, roughness: 0.48, metalness: 0.22 }));
    const bracketMat = trackMat(new THREE.MeshStandardMaterial({ color: 0x64748b, roughness: 0.34, metalness: 0.78 }));
    const footMat = trackMat(new THREE.MeshStandardMaterial({ color: 0x0f172a, roughness: 0.85, metalness: 0.10 }));

    // Side rails extending above topDeckY for safe walk-through grab
    const ext = ladder.topExtensionHeight;
    const totalRailH = len + ext;
    const railGeo = trackGeo(new THREE.BoxGeometry(0.036, totalRailH, 0.056));
    const footGeo = trackGeo(new THREE.BoxGeometry(0.11, 0.025, 0.12));
    for (const side of [-1, 1] as const) {
      const rail = new THREE.Mesh(railGeo, railMat);
      rail.position.set(side * halfW, -len * 0.5 + ext * 0.5, 0);
      rail.castShadow = true;
      pivot.add(rail);

      const foot = new THREE.Mesh(footGeo, footMat);
      foot.position.set(side * halfW, -len + 0.012, 0);
      foot.castShadow = true;
      pivot.add(foot);

      // Top return curve bars toward platform deck
      const topReturn = new THREE.Mesh(trackGeo(new THREE.CylinderGeometry(0.018, 0.018, 0.34, 10)), rungMat);
      topReturn.rotation.x = Math.PI * 0.5;
      topReturn.position.set(side * halfW, ext, -0.17);
      topReturn.castShadow = true;
      pivot.add(topReturn);
    }

    // Knurled steel rungs
    const rungGeo = trackGeo(new THREE.CylinderGeometry(0.017, 0.017, ladder.width - 0.02, 12));
    rungGeo.rotateZ(Math.PI * 0.5);
    const collarGeo = trackGeo(new THREE.CylinderGeometry(0.024, 0.024, 0.026, 10));
    collarGeo.rotateZ(Math.PI * 0.5);

    for (const s of ladder.rungPositions) {
      const yLocal = s - len;
      const rung = new THREE.Mesh(rungGeo, rungMat);
      rung.position.set(0, yLocal, 0);
      rung.castShadow = true;
      pivot.add(rung);

      for (const side of [-1, 1] as const) {
        const collar = new THREE.Mesh(collarGeo, bracketMat);
        collar.position.set(side * (halfW - 0.022), yLocal, 0);
        pivot.add(collar);
      }
    }

    // Wall standoff brackets
    const bracketGeo = trackGeo(new THREE.BoxGeometry(0.04, 0.04, 0.22));
    for (const frac of [0.18, 0.54, 0.90]) {
      const by = -len * (1 - frac);
      for (const side of [-1, 1] as const) {
        const br = new THREE.Mesh(bracketGeo, bracketMat);
        br.position.set(side * halfW, by, -0.11);
        br.castShadow = true;
        pivot.add(br);
      }
    }
  } else if (ladder.kind === 'angled_aluminum') {
    const aluMat = trackMat(new THREE.MeshStandardMaterial({ color: 0xd1d5db, roughness: 0.26, metalness: 0.86 }));
    const rungMat = trackMat(new THREE.MeshStandardMaterial({ color: 0x94a3b8, roughness: 0.36, metalness: 0.72 }));
    const rubberMat = trackMat(new THREE.MeshStandardMaterial({ color: 0x111827, roughness: 0.92, metalness: 0.02 }));
    const capMat = trackMat(new THREE.MeshStandardMaterial({ color: 0xf97316, roughness: 0.45, metalness: 0.12 }));

    const railGeo = trackGeo(new THREE.BoxGeometry(0.032, len + 0.08, 0.068));
    const shoeGeo = trackGeo(new THREE.BoxGeometry(0.06, 0.06, 0.11));
    const topCapGeo = trackGeo(new THREE.BoxGeometry(0.055, 0.09, 0.085));

    for (const side of [-1, 1] as const) {
      const rail = new THREE.Mesh(railGeo, aluMat);
      rail.position.set(side * halfW, -len * 0.5, 0);
      rail.castShadow = true;
      pivot.add(rail);

      const shoe = new THREE.Mesh(shoeGeo, rubberMat);
      shoe.position.set(side * halfW, -len + 0.02, 0.01);
      shoe.castShadow = true;
      pivot.add(shoe);

      const cap = new THREE.Mesh(topCapGeo, capMat);
      cap.position.set(side * halfW, 0.02, -0.01);
      cap.castShadow = true;
      pivot.add(cap);
    }

    // D-shaped ribbed aluminum rungs leveled horizontally in world space
    const rungGeo = trackGeo(new THREE.BoxGeometry(ladder.width - 0.02, 0.030, 0.044));
    for (const s of ladder.rungPositions) {
      const rung = new THREE.Mesh(rungGeo, rungMat);
      rung.position.set(0, s - len, 0);
      rung.rotation.x = ladder.tiltRad;
      rung.castShadow = true;
      pivot.add(rung);
    }
  } else if (ladder.kind === 'steep_ship') {
    const stringerMat = trackMat(new THREE.MeshStandardMaterial({ color: 0x1e293b, roughness: 0.58, metalness: 0.48 }));
    const treadMat = trackMat(new THREE.MeshStandardMaterial({ color: 0xb45309, roughness: 0.72, metalness: 0.08 }));
    const handrailMat = trackMat(new THREE.MeshStandardMaterial({ color: 0x0ea5e9, roughness: 0.30, metalness: 0.62 }));
    const gripMat = trackMat(new THREE.MeshStandardMaterial({ color: 0x0f172a, roughness: 0.85, metalness: 0.05 }));

    const stringerGeo = trackGeo(new THREE.BoxGeometry(0.038, len + 0.06, 0.11));
    const railTubeGeo = trackGeo(new THREE.CylinderGeometry(0.019, 0.019, len + 0.32, 12));
    const stanchionGeo = trackGeo(new THREE.CylinderGeometry(0.015, 0.015, ladder.handrailOutOffset, 8));
    stanchionGeo.rotateX(Math.PI * 0.5);

    for (const side of [-1, 1] as const) {
      const stringer = new THREE.Mesh(stringerGeo, stringerMat);
      stringer.position.set(side * halfW, -len * 0.5, 0);
      stringer.castShadow = true;
      pivot.add(stringer);

      // Tubular cyan-steel handrail above stringer
      const rail = new THREE.Mesh(railTubeGeo, handrailMat);
      rail.position.set(side * (halfW + 0.01), -len * 0.5 + 0.14, ladder.handrailOutOffset);
      rail.castShadow = true;
      pivot.add(rail);

      for (const frac of [0.12, 0.52, 0.92]) {
        const st = new THREE.Mesh(stanchionGeo, stringerMat);
        st.position.set(side * (halfW + 0.005), -len * (1 - frac), ladder.handrailOutOffset * 0.5);
        st.castShadow = true;
        pivot.add(st);
      }
    }

    // Wide horizontal flat treads with non-slip edge nosing
    const treadGeo = trackGeo(new THREE.BoxGeometry(ladder.width - 0.03, 0.032, 0.155));
    const nosingGeo = trackGeo(new THREE.BoxGeometry(ladder.width - 0.03, 0.012, 0.024));
    for (const s of ladder.rungPositions) {
      const treadGroup = new THREE.Group();
      treadGroup.position.set(0, s - len, 0);
      treadGroup.rotation.x = ladder.tiltRad;

      const tread = new THREE.Mesh(treadGeo, treadMat);
      tread.castShadow = true;
      tread.receiveShadow = true;
      treadGroup.add(tread);

      const nosing = new THREE.Mesh(nosingGeo, gripMat);
      nosing.position.set(0, 0.012, 0.068);
      treadGroup.add(nosing);

      pivot.add(treadGroup);
    }
  } else {
    // rope_ladder: flexible braided side ropes + turned oak rungs + iron anchor shackles
    const ropeMat = trackMat(new THREE.MeshStandardMaterial({ color: 0xc29b61, roughness: 0.88, metalness: 0.02 }));
    const woodRungMat = trackMat(new THREE.MeshStandardMaterial({ color: 0x92400e, roughness: 0.68, metalness: 0.05 }));
    const lashMat = trackMat(new THREE.MeshStandardMaterial({ color: 0x451a03, roughness: 0.84, metalness: 0.02 }));
    const steelMat = trackMat(new THREE.MeshStandardMaterial({ color: 0x64748b, roughness: 0.34, metalness: 0.78 }));

    const ropeGeo = trackGeo(new THREE.CylinderGeometry(0.014, 0.014, len, 10));
    const shackleGeo = trackGeo(new THREE.TorusGeometry(0.032, 0.009, 8, 14));
    const anchorArmGeo = trackGeo(new THREE.BoxGeometry(0.06, 0.06, 0.42));

    for (const side of [-1, 1] as const) {
      const rope = new THREE.Mesh(ropeGeo, ropeMat);
      rope.position.set(side * halfW, -len * 0.5, 0);
      rope.castShadow = true;
      pivot.add(rope);

      const shackle = new THREE.Mesh(shackleGeo, steelMat);
      shackle.position.set(side * halfW, 0.02, 0);
      shackle.rotation.y = Math.PI * 0.5;
      pivot.add(shackle);

      // Fixed top cantilever davit arms anchored to deck edge (stay stationary on root)
      const arm = new THREE.Mesh(anchorArmGeo, steelMat);
      arm.position
        .copy(ladder.topCenter)
        .addScaledVector(ladder.climbRight, side * halfW)
        .addScaledVector(ladder.outNormal, -0.18);
      arm.position.y += 0.02;
      arm.castShadow = true;
      root.add(arm);
    }

    const rungGeo = trackGeo(new THREE.CylinderGeometry(0.020, 0.020, ladder.width + 0.06, 12));
    rungGeo.rotateZ(Math.PI * 0.5);
    const lashGeo = trackGeo(new THREE.CylinderGeometry(0.024, 0.024, 0.036, 10));
    lashGeo.rotateZ(Math.PI * 0.5);

    for (const s of ladder.rungPositions) {
      const yLocal = s - len;
      const rung = new THREE.Mesh(rungGeo, woodRungMat);
      rung.position.set(0, yLocal, 0);
      rung.castShadow = true;
      pivot.add(rung);

      for (const side of [-1, 1] as const) {
        const lash = new THREE.Mesh(lashGeo, lashMat);
        lash.position.set(side * halfW, yLocal, 0);
        pivot.add(lash);
      }
    }
  }

  return { group: root, geometries, materials };
}
