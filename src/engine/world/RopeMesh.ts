import * as THREE from 'three';
import type { VerletRope } from './VerletRope';

const _tan = new THREE.Vector3();
const _prevTan = new THREE.Vector3();
const _normal = new THREE.Vector3();
const _binormal = new THREE.Vector3();
const _rotQ = new THREE.Quaternion();
const _up = new THREE.Vector3(0, -1, 0);
const _p0 = new THREE.Vector3();
const _p1 = new THREE.Vector3();
const _p2 = new THREE.Vector3();
const _p3 = new THREE.Vector3();

function createBraidedRopeTextures(maxAnisotropy: number): {
  colorMap: THREE.CanvasTexture;
  bumpMap: THREE.CanvasTexture;
} {
  const size = 256;
  const colorCanvas = document.createElement('canvas');
  colorCanvas.width = size;
  colorCanvas.height = size;
  const cCtx = colorCanvas.getContext('2d')!;

  const bumpCanvas = document.createElement('canvas');
  bumpCanvas.width = size;
  bumpCanvas.height = size;
  const bCtx = bumpCanvas.getContext('2d')!;

  cCtx.fillStyle = '#c89b62';
  cCtx.fillRect(0, 0, size, size);
  bCtx.fillStyle = '#808080';
  bCtx.fillRect(0, 0, size, size);

  // Diagonal braided climbing rope strands
  const strandCount = 6;
  const step = size / strandCount;
  for (let i = -strandCount; i < strandCount * 2; i++) {
    const x0 = i * step;
    cCtx.strokeStyle = i % 2 === 0 ? '#dfb882' : '#9c6e3b';
    cCtx.lineWidth = step * 0.42;
    cCtx.beginPath();
    cCtx.moveTo(x0, 0);
    cCtx.lineTo(x0 + size, size);
    cCtx.stroke();

    // Subtle dark tracer strand for visible twist & motion feedback
    if (i % 3 === 0) {
      cCtx.strokeStyle = '#334155';
      cCtx.lineWidth = step * 0.14;
      cCtx.beginPath();
      cCtx.moveTo(x0 + step * 0.25, 0);
      cCtx.lineTo(x0 + step * 0.25 + size, size);
      cCtx.stroke();
    }

    bCtx.strokeStyle = i % 2 === 0 ? '#d4d4d4' : '#525252';
    bCtx.lineWidth = step * 0.44;
    bCtx.beginPath();
    bCtx.moveTo(x0, 0);
    bCtx.lineTo(x0 + size, size);
    bCtx.stroke();
  }

  const colorMap = new THREE.CanvasTexture(colorCanvas);
  colorMap.colorSpace = THREE.SRGBColorSpace;
  colorMap.wrapS = THREE.RepeatWrapping;
  colorMap.wrapT = THREE.RepeatWrapping;
  colorMap.repeat.set(2, 16);
  colorMap.anisotropy = maxAnisotropy;

  const bumpMap = new THREE.CanvasTexture(bumpCanvas);
  bumpMap.wrapS = THREE.RepeatWrapping;
  bumpMap.wrapT = THREE.RepeatWrapping;
  bumpMap.repeat.set(2, 16);
  bumpMap.anisotropy = maxAnisotropy;

  return { colorMap, bumpMap };
}

export function buildRopeTubeIndices(tubularSegments: number, radialSegments: number): number[] {
  const vertsPerRing = radialSegments + 1;
  const indices: number[] = [];
  for (let i = 0; i < tubularSegments; i++) {
    for (let j = 0; j < radialSegments; j++) {
      const a = i * vertsPerRing + j;
      const b = (i + 1) * vertsPerRing + j;
      const c = (i + 1) * vertsPerRing + (j + 1);
      const d = i * vertsPerRing + (j + 1);
      indices.push(a, d, b);
      indices.push(b, d, c);
    }
  }
  return indices;
}

export class RopeMesh {
  private readonly rope: VerletRope;
  private readonly tubularSegments: number;
  private readonly radialSegments: number;
  private readonly geometry: THREE.BufferGeometry;
  private readonly material: THREE.MeshStandardMaterial;
  private readonly mesh: THREE.Mesh;
  private readonly knotGroup: THREE.Group;
  private readonly textures: THREE.Texture[] = [];
  private readonly extraGeometries: THREE.BufferGeometry[] = [];
  private readonly extraMaterials: THREE.Material[] = [];

  private readonly splineSamples: THREE.Vector3[];
  private readonly posAttr: THREE.BufferAttribute;
  private readonly normAttr: THREE.BufferAttribute;

  constructor(scene: THREE.Scene, rope: VerletRope, maxAnisotropy: number, tubularSegments = 44, radialSegments = 8) {
    this.rope = rope;
    this.tubularSegments = tubularSegments;
    this.radialSegments = radialSegments;
    this.splineSamples = Array.from({ length: tubularSegments + 1 }, () => new THREE.Vector3());

    const { colorMap, bumpMap } = createBraidedRopeTextures(maxAnisotropy);
    this.textures.push(colorMap, bumpMap);

    this.material = new THREE.MeshStandardMaterial({
      color: 0xffffff,
      map: colorMap,
      bumpMap,
      bumpScale: 0.024,
      roughness: 0.84,
      metalness: 0.04,
    });

    const ringCount = tubularSegments + 1;
    const vertsPerRing = radialSegments + 1;
    const vertCount = ringCount * vertsPerRing;

    const positions = new Float32Array(vertCount * 3);
    const normals = new Float32Array(vertCount * 3);
    const uvs = new Float32Array(vertCount * 2);

    for (let i = 0; i <= tubularSegments; i++) {
      const v = i / tubularSegments;
      for (let j = 0; j <= radialSegments; j++) {
        const u = j / radialSegments;
        const idx = i * vertsPerRing + j;
        uvs[idx * 2] = u;
        uvs[idx * 2 + 1] = v;
      }
    }

    const indices = buildRopeTubeIndices(tubularSegments, radialSegments);

    this.geometry = new THREE.BufferGeometry();
    this.posAttr = new THREE.BufferAttribute(positions, 3);
    this.normAttr = new THREE.BufferAttribute(normals, 3);
    this.geometry.setAttribute('position', this.posAttr);
    this.geometry.setAttribute('normal', this.normAttr);
    this.geometry.setAttribute('uv', new THREE.BufferAttribute(uvs, 2));
    this.geometry.setIndex(indices);

    this.mesh = new THREE.Mesh(this.geometry, this.material);
    this.mesh.castShadow = true;
    this.mesh.receiveShadow = true;
    this.mesh.frustumCulled = false;
    scene.add(this.mesh);

    // Composite bottom stopper knot + whipped collar
    this.knotGroup = new THREE.Group();
    const collarGeo = new THREE.CylinderGeometry(rope.radius * 1.15, rope.radius * 1.15, 0.075, 10);
    const knotGeo = new THREE.SphereGeometry(rope.radius * 1.65, 12, 10);
    const collarMat = new THREE.MeshStandardMaterial({ color: 0x0ea5e9, roughness: 0.42, metalness: 0.18 });
    const knotMat = new THREE.MeshStandardMaterial({ color: 0xb08048, roughness: 0.88, metalness: 0.02, bumpMap, bumpScale: 0.02 });
    this.extraGeometries.push(collarGeo, knotGeo);
    this.extraMaterials.push(collarMat, knotMat);

    const collar = new THREE.Mesh(collarGeo, collarMat);
    collar.position.y = 0.045;
    collar.castShadow = true;
    const knot = new THREE.Mesh(knotGeo, knotMat);
    knot.scale.set(1.0, 1.25, 1.0);
    knot.position.y = -0.02;
    knot.castShadow = true;
    this.knotGroup.add(collar, knot);
    scene.add(this.knotGroup);

    this.sync();
  }

  private sampleCatmullRom(t: number, out: THREE.Vector3): void {
    const nodes = this.rope.nodes;
    const maxIdx = nodes.length - 1;
    const scaled = t * maxIdx;
    const i1 = Math.min(maxIdx - 1, Math.floor(scaled));
    const i0 = Math.max(0, i1 - 1);
    const i2 = Math.min(maxIdx, i1 + 1);
    const i3 = Math.min(maxIdx, i1 + 2);
    const u = scaled - i1;
    const u2 = u * u;
    const u3 = u2 * u;

    _p0.copy(nodes[i0].pos);
    _p1.copy(nodes[i1].pos);
    _p2.copy(nodes[i2].pos);
    _p3.copy(nodes[i3].pos);

    out.set(
      0.5 * (2 * _p1.x + (-_p0.x + _p2.x) * u + (2 * _p0.x - 5 * _p1.x + 4 * _p2.x - _p3.x) * u2 + (-_p0.x + 3 * _p1.x - 3 * _p2.x + _p3.x) * u3),
      0.5 * (2 * _p1.y + (-_p0.y + _p2.y) * u + (2 * _p0.y - 5 * _p1.y + 4 * _p2.y - _p3.y) * u2 + (-_p0.y + 3 * _p1.y - 3 * _p2.y + _p3.y) * u3),
      0.5 * (2 * _p1.z + (-_p0.z + _p2.z) * u + (2 * _p0.z - 5 * _p1.z + 4 * _p2.z - _p3.z) * u2 + (-_p0.z + 3 * _p1.z - 3 * _p2.z + _p3.z) * u3)
    );
  }

  public sync(): void {
    const segs = this.tubularSegments;
    const radSegs = this.radialSegments;
    const vertsPerRing = radSegs + 1;
    const r = this.rope.radius;

    for (let i = 0; i <= segs; i++) {
      this.sampleCatmullRom(i / segs, this.splineSamples[i]);
    }

    // Initial parallel-transport frame
    _tan.subVectors(this.splineSamples[1], this.splineSamples[0]);
    if (_tan.lengthSq() < 1e-8) _tan.set(0, -1, 0);
    else _tan.normalize();

    if (Math.abs(_tan.x) < 0.85) _normal.set(1, 0, 0);
    else _normal.set(0, 0, 1);
    _normal.addScaledVector(_tan, -_normal.dot(_tan)).normalize();
    _binormal.crossVectors(_tan, _normal).normalize();
    _prevTan.copy(_tan);

    const posArr = this.posAttr.array as Float32Array;
    const normArr = this.normAttr.array as Float32Array;

    for (let i = 0; i <= segs; i++) {
      const center = this.splineSamples[i];
      if (i > 0) {
        if (i < segs) {
          _tan.subVectors(this.splineSamples[i + 1], this.splineSamples[i - 1]);
        } else {
          _tan.subVectors(this.splineSamples[segs], this.splineSamples[segs - 1]);
        }
        if (_tan.lengthSq() > 1e-8) {
          _tan.normalize();
          _rotQ.setFromUnitVectors(_prevTan, _tan);
          _normal.applyQuaternion(_rotQ).normalize();
          _binormal.crossVectors(_tan, _normal).normalize();
          _prevTan.copy(_tan);
        }
      }

      // Taper slightly right at the tip inside the knot
      const ringRadius = i === segs ? r * 0.85 : r;

      for (let j = 0; j <= radSegs; j++) {
        const theta = (j / radSegs) * Math.PI * 2;
        const cosT = Math.cos(theta);
        const sinT = Math.sin(theta);

        const nx = _normal.x * cosT + _binormal.x * sinT;
        const ny = _normal.y * cosT + _binormal.y * sinT;
        const nz = _normal.z * cosT + _binormal.z * sinT;

        const vIdx = (i * vertsPerRing + j) * 3;
        posArr[vIdx] = center.x + nx * ringRadius;
        posArr[vIdx + 1] = center.y + ny * ringRadius;
        posArr[vIdx + 2] = center.z + nz * ringRadius;

        normArr[vIdx] = nx;
        normArr[vIdx + 1] = ny;
        normArr[vIdx + 2] = nz;
      }
    }

    this.posAttr.needsUpdate = true;
    this.normAttr.needsUpdate = true;

    // Position and orient stopper knot at the rope bottom tip
    const tip = this.rope.nodes[this.rope.nodeCount - 1].pos;
    const preTip = this.rope.nodes[this.rope.nodeCount - 2].pos;
    this.knotGroup.position.copy(tip);
    _tan.subVectors(tip, preTip);
    if (_tan.lengthSq() > 1e-8) {
      _tan.normalize();
      this.knotGroup.quaternion.setFromUnitVectors(_up, _tan);
    }
  }

  public dispose(): void {
    this.geometry.dispose();
    this.material.dispose();
    for (const g of this.extraGeometries) g.dispose();
    for (const m of this.extraMaterials) m.dispose();
    for (const t of this.textures) t.dispose();
  }
}
