import test from 'node:test';
import assert from 'node:assert/strict';
import * as THREE from 'three';
import { buildRopeTubeIndices } from './RopeMesh';

test('buildRopeTubeIndices winds cylinder triangles outward matching parallel-transport radial normals', () => {
  const tubularSegments = 8;
  const radialSegments = 10;
  const radius = 0.036;
  const vertsPerRing = radialSegments + 1;

  // Build two curved rings matching RopeMesh.sync parallel-transport frame
  const centers: THREE.Vector3[] = [];
  for (let i = 0; i <= tubularSegments; i++) {
    const t = i / tubularSegments;
    centers.push(new THREE.Vector3(Math.sin(t * 0.8) * 0.35, -t * 3.0, Math.cos(t * 0.8) * 0.15 - 0.15));
  }

  const positions: THREE.Vector3[] = [];
  const normals: THREE.Vector3[] = [];

  const tan = new THREE.Vector3().subVectors(centers[1], centers[0]).normalize();
  const normal = new THREE.Vector3(1, 0, 0);
  normal.addScaledVector(tan, -normal.dot(tan)).normalize();
  const binormal = new THREE.Vector3().crossVectors(tan, normal).normalize();
  const prevTan = tan.clone();
  const rotQ = new THREE.Quaternion();

  for (let i = 0; i <= tubularSegments; i++) {
    const center = centers[i];
    if (i > 0) {
      if (i < tubularSegments) {
        tan.subVectors(centers[i + 1], centers[i - 1]).normalize();
      } else {
        tan.subVectors(centers[tubularSegments], centers[tubularSegments - 1]).normalize();
      }
      rotQ.setFromUnitVectors(prevTan, tan);
      normal.applyQuaternion(rotQ).normalize();
      binormal.crossVectors(tan, normal).normalize();
      prevTan.copy(tan);
    }

    for (let j = 0; j <= radialSegments; j++) {
      const theta = (j / radialSegments) * Math.PI * 2;
      const cosT = Math.cos(theta);
      const sinT = Math.sin(theta);
      const n = new THREE.Vector3(
        normal.x * cosT + binormal.x * sinT,
        normal.y * cosT + binormal.y * sinT,
        normal.z * cosT + binormal.z * sinT
      );
      normals.push(n);
      positions.push(center.clone().addScaledVector(n, radius));
    }
  }

  const indices = buildRopeTubeIndices(tubularSegments, radialSegments);
  assert.equal(indices.length, tubularSegments * radialSegments * 6);

  const e1 = new THREE.Vector3();
  const e2 = new THREE.Vector3();
  const faceNormal = new THREE.Vector3();
  const avgVertexNormal = new THREE.Vector3();

  for (let t = 0; t < indices.length; t += 3) {
    const i0 = indices[t];
    const i1 = indices[t + 1];
    const i2 = indices[t + 2];

    e1.subVectors(positions[i1], positions[i0]);
    e2.subVectors(positions[i2], positions[i0]);
    faceNormal.crossVectors(e1, e2).normalize();

    avgVertexNormal
      .copy(normals[i0])
      .add(normals[i1])
      .add(normals[i2])
      .normalize();

    const dot = faceNormal.dot(avgVertexNormal);
    assert.ok(dot > 0.92, `Triangle ${t / 3} face normal (${faceNormal.toArray()}) must point outward with vertex normal (${avgVertexNormal.toArray()}), dot=${dot}`);
  }
  assert.equal(vertsPerRing, radialSegments + 1);
});
