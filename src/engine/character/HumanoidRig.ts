import * as THREE from 'three';
import type { GaitController } from './GaitController';
import type { RagdollPhysics } from './RagdollPhysics';
import { fitLimbCapsule } from '../math/limbCapsule';

const _dir = new THREE.Vector3();
const _mid = new THREE.Vector3();
const _up = new THREE.Vector3(0, 1, 0);
const _lookTarget = new THREE.Vector3();
const _fallBasis = new THREE.Matrix4();
const _fallY = new THREE.Vector3();
const _fallX = new THREE.Vector3();
const _fallZ = new THREE.Vector3();
const _renderAnchors = Array.from({length: 4}, () => new THREE.Vector3());

function createRadialShadowTexture(): THREE.CanvasTexture {
  const canvas = document.createElement('canvas');
  canvas.width = 128;
  canvas.height = 128;
  const ctx = canvas.getContext('2d')!;
  const grad = ctx.createRadialGradient(64, 64, 6, 64, 64, 60);
  grad.addColorStop(0, 'rgba(3, 7, 18, 0.72)');
  grad.addColorStop(0.55, 'rgba(3, 7, 18, 0.34)');
  grad.addColorStop(1, 'rgba(3, 7, 18, 0)');
  ctx.fillStyle = grad;
  ctx.fillRect(0, 0, 128, 128);
  const tex = new THREE.CanvasTexture(canvas);
  tex.colorSpace = THREE.SRGBColorSpace;
  return tex;
}

export class HumanoidRig {
  private gazeYaw = 0;
  private gazePitch = 0;
  private gazeInitialized = false;
  private secondaryRoll = 0;
  private secondaryVelocity = 0;
  private readonly renderPoints = Array.from({length: 11}, () => new THREE.Vector3());
  public rootGroup = new THREE.Group();
  public debugGroup = new THREE.Group();

  private geometries: THREE.BufferGeometry[] = [];
  private materials: THREE.Material[] = [];
  private textures: THREE.Texture[] = [];

  private spineMesh: THREE.Group;
  private pelvisMesh: THREE.Group;
  private neckMesh: THREE.Group;
  private headGroup: THREE.Group;

  private lThigh: THREE.Group;
  private lShin: THREE.Group;
  private rThigh: THREE.Group;
  private rShin: THREE.Group;

  private lUpperArm: THREE.Group;
  private lForearm: THREE.Group;
  private rUpperArm: THREE.Group;
  private rForearm: THREE.Group;

  private contactShadow: THREE.Mesh;

  // IK debug indicators
  private lFootMarker: THREE.Mesh;
  private rFootMarker: THREE.Mesh;
  private lKneeMarker: THREE.Mesh;
  private rKneeMarker: THREE.Mesh;
  private lHandMarker: THREE.Mesh;
  private rHandMarker: THREE.Mesh;

  constructor(scene: THREE.Scene) {
    // Calibrated PBR material palette with >= 0.25 roughness contrast
    const matShell = new THREE.MeshStandardMaterial({
      color: 0x38bdf8,
      roughness: 0.38,
      metalness: 0.22,
    });
    const matArmorDark = new THREE.MeshStandardMaterial({
      color: 0x1e293b,
      roughness: 0.72,
      metalness: 0.14,
    });
    const matLimb = new THREE.MeshStandardMaterial({
      color: 0xe2e8f0,
      roughness: 0.62,
      metalness: 0.08,
    });
    const matJoint = new THREE.MeshStandardMaterial({
      color: 0x0ea5e9,
      roughness: 0.28,
      metalness: 0.58,
    });
    const matVisor = new THREE.MeshStandardMaterial({
      color: 0x091526,
      roughness: 0.14,
      metalness: 0.82,
    });
    const matHead = new THREE.MeshStandardMaterial({
      color: 0xf8fafc,
      roughness: 0.42,
      metalness: 0.12,
    });
    this.materials.push(matShell, matArmorDark, matLimb, matJoint, matVisor, matHead);

    // 1. Torso / Spine Assembly (composite multi-part)
    this.spineMesh = this.buildTorsoAssembly(matShell, matArmorDark, matJoint);
    this.pelvisMesh = this.buildPelvisAssembly(matArmorDark, matJoint);
    this.neckMesh = this.buildCapsulePart(0.06, 0.15, matArmorDark, matJoint, false);
    this.headGroup = this.buildHeadAssembly(matHead, matArmorDark, matVisor, matJoint);

    // 2. Legs (Thighs & Shins with knee/ankle joint collars)
    this.lThigh = this.buildLimbSegment(0.084, 0.072, 0.34, matLimb, matJoint, matArmorDark);
    this.lShin = this.buildLimbSegment(0.068, 0.056, 0.34, matJoint, matArmorDark, matLimb);
    this.rThigh = this.buildLimbSegment(0.084, 0.072, 0.34, matLimb, matJoint, matArmorDark);
    this.rShin = this.buildLimbSegment(0.068, 0.056, 0.34, matJoint, matArmorDark, matLimb);

    // 3. Arms (Upper arms & Forearms with wrist cuff)
    this.lUpperArm = this.buildLimbSegment(0.062, 0.054, 0.24, matLimb, matJoint, matArmorDark);
    this.lForearm = this.buildLimbSegment(0.052, 0.044, 0.22, matJoint, matArmorDark, matLimb);
    this.rUpperArm = this.buildLimbSegment(0.062, 0.054, 0.24, matLimb, matJoint, matArmorDark);
    this.rForearm = this.buildLimbSegment(0.052, 0.044, 0.22, matJoint, matArmorDark, matLimb);

    // 4. Ground Contact Shadow Disc
    const shadowTex = createRadialShadowTexture();
    this.textures.push(shadowTex);
    const shadowGeo = new THREE.CircleGeometry(0.55, 24);
    shadowGeo.rotateX(-Math.PI * 0.5);
    this.geometries.push(shadowGeo);
    const shadowMat = new THREE.MeshBasicMaterial({
      map: shadowTex,
      transparent: true,
      opacity: 0.65,
      depthWrite: false,
    });
    this.materials.push(shadowMat);
    this.contactShadow = new THREE.Mesh(shadowGeo, shadowMat);
    this.rootGroup.add(this.contactShadow);

    // 5. Optional IK Debug Markers
    const markerGeo = new THREE.SphereGeometry(0.045, 10, 8);
    this.geometries.push(markerGeo);
    const matFootDbg = new THREE.MeshBasicMaterial({ color: 0x22d3ee, wireframe: true });
    const matKneeDbg = new THREE.MeshBasicMaterial({ color: 0xf59e0b, wireframe: true });
    const matHandDbg = new THREE.MeshBasicMaterial({ color: 0x34d399, wireframe: true });
    this.materials.push(matFootDbg, matKneeDbg, matHandDbg);

    this.lFootMarker = new THREE.Mesh(markerGeo, matFootDbg);
    this.rFootMarker = new THREE.Mesh(markerGeo, matFootDbg);
    this.lKneeMarker = new THREE.Mesh(markerGeo, matKneeDbg);
    this.rKneeMarker = new THREE.Mesh(markerGeo, matKneeDbg);
    this.lHandMarker = new THREE.Mesh(markerGeo, matHandDbg);
    this.rHandMarker = new THREE.Mesh(markerGeo, matHandDbg);
    this.debugGroup.add(
      this.lFootMarker,
      this.rFootMarker,
      this.lKneeMarker,
      this.rKneeMarker,
      this.lHandMarker,
      this.rHandMarker
    );
    this.debugGroup.visible = false;
    this.rootGroup.add(this.debugGroup);

    scene.add(this.rootGroup);
  }

  private trackGeo<T extends THREE.BufferGeometry>(geo: T): T {
    this.geometries.push(geo);
    return geo;
  }

  private simplePart(geometry: THREE.BufferGeometry, material: THREE.Material, castShadow = true): THREE.Group {
    const g = new THREE.Group();
    const mesh = new THREE.Mesh(this.trackGeo(geometry), material);
    mesh.castShadow = castShadow;
    mesh.receiveShadow = true;
    g.add(mesh);
    this.rootGroup.add(g);
    return g;
  }

  private buildTorsoAssembly(matShell: THREE.Material, _matDark: THREE.Material, _matJoint: THREE.Material): THREE.Group {
    // One smooth capsule, aligned with the pelvis-to-chest segment.
    const g = this.simplePart(new THREE.CapsuleGeometry(0.155, 0.30, 6, 14), matShell);
    g.children[0].scale.set(1.10, 1, 0.88);
    return g;
  }

  private buildPelvisAssembly(matDark: THREE.Material, _matJoint: THREE.Material): THREE.Group {
    const g = this.simplePart(new THREE.SphereGeometry(0.14, 14, 10), matDark);
    g.children[0].scale.set(1.12, 0.70, 0.90);
    return g;
  }

  private buildHeadAssembly(matHead: THREE.Material, _matDark: THREE.Material, matVisor: THREE.Material, _matJoint: THREE.Material): THREE.Group {
    const g = this.simplePart(new THREE.SphereGeometry(0.145, 18, 14), matHead);
    // Small flush forward marker retains readable facing direction.
    const marker = new THREE.Mesh(this.trackGeo(new THREE.SphereGeometry(0.145, 16, 8, -0.55, 1.1, 1.30, 0.44)), matVisor);
    marker.rotation.y = Math.PI / 2;
    marker.scale.setScalar(1.006);
    g.add(marker);
    return g;
  }

  private buildCapsulePart(r: number, len: number, matMain: THREE.Material, _matCap: THREE.Material, castShadow = true): THREE.Group {
    return this.simplePart(new THREE.CapsuleGeometry(r, len, 5, 12), matMain, castShadow);
  }

  private buildLimbSegment(rTop: number, rBot: number, len: number, matMain: THREE.Material, _matJoint: THREE.Material, _matTrim: THREE.Material): THREE.Group {
    return this.simplePart(new THREE.CapsuleGeometry((rTop+rBot)*0.5, len, 5, 12), matMain);
  }

  private orientBetween(group: THREE.Group, pA: THREE.Vector3, pB: THREE.Vector3, yawRef?: number): void {
    _mid.copy(pA).add(pB).multiplyScalar(0.5);
    group.position.copy(_mid);
    _dir.copy(pB).sub(pA);
    const len = _dir.length();
    if (len > 1e-5) {
      _dir.divideScalar(len);
      group.quaternion.setFromUnitVectors(_up, _dir);
      if (yawRef !== undefined) {
        // Keep torso/pelvis facing forward rather than spinning freely around Y
        group.rotateY(yawRef);
      }
    }
  }

  public sync(ragdoll: RagdollPhysics, gait: GaitController, showIkDebug: boolean, alpha = 1, frameDt = 0): void {
    const a = ragdoll.updateAnchors(gait.pelvisTwist, gait.shoulderTwist, gait.pelvicList);
    const t = THREE.MathUtils.clamp(alpha, 0, 1);
    for (let i = 0; i < ragdoll.allNodes.length; i++) {
      const n = ragdoll.allNodes[i];
      this.renderPoints[i].lerpVectors(n.renderPrevPos, n.pos, t);
    }
    const [pelvis, chest, head, lKnee, lFoot, rKnee, rFoot, lElbow, lHand, rElbow, rHand] = this.renderPoints;
    // Translate attachment anchors by the interpolated parent displacement.
    const lHip = _renderAnchors[0].copy(a.lHip).sub(ragdoll.pelvis.pos).add(pelvis);
    const rHip = _renderAnchors[1].copy(a.rHip).sub(ragdoll.pelvis.pos).add(pelvis);
    const lShoulder = _renderAnchors[2].copy(a.lShoulder).sub(ragdoll.chest.pos).add(chest);
    const rShoulder = _renderAnchors[3].copy(a.rShoulder).sub(ragdoll.chest.pos).add(chest);

    const p = ragdoll.anthropometry;
    const h = p.footSoleOffset / 0.08;
    this.spineMesh.scale.set(h, p.spineLen / 0.40, h);
    this.pelvisMesh.scale.setScalar(h);
    this.neckMesh.scale.set(h, p.neckLen / 0.30, h);
    this.headGroup.scale.setScalar(h);
    this.lThigh.scale.set(h, 1, h);
    this.rThigh.scale.copy(this.lThigh.scale);
    this.lShin.scale.set(h, 1, h);
    this.rShin.scale.copy(this.lShin.scale);
    this.lUpperArm.scale.set(h, 1, h);
    this.rUpperArm.scale.copy(this.lUpperArm.scale);
    this.lForearm.scale.set(h, 1, h);
    this.rForearm.scale.copy(this.lForearm.scale);
    // Spine, pelvis & neck (orthonormal basis prevents horizontal torso roll/twist)
    const pelvisYaw = ragdoll.facingYaw + gait.pelvisTwist;
    const spineYaw = ragdoll.facingYaw + gait.shoulderTwist * 0.5;
    _fallY.subVectors(chest, pelvis);
    if (_fallY.lengthSq() > 1e-6) {
      _fallY.normalize();
      _fallX.set(Math.cos(spineYaw), 0, -Math.sin(spineYaw));
      _fallX.addScaledVector(_fallY, -_fallX.dot(_fallY));
      if (_fallX.lengthSq() > 1e-6) {
        _fallX.normalize();
        _fallZ.crossVectors(_fallX, _fallY).normalize();
        _fallBasis.makeBasis(_fallX, _fallY, _fallZ);
        this.spineMesh.position.copy(pelvis).add(chest).multiplyScalar(0.5);
        this.spineMesh.quaternion.setFromRotationMatrix(_fallBasis);
      } else {
        this.orientBetween(this.spineMesh, pelvis, chest, spineYaw);
      }
      this.pelvisMesh.position.copy(pelvis);
      _fallX.set(Math.cos(pelvisYaw), 0, -Math.sin(pelvisYaw));
      _fallX.addScaledVector(_fallY, -_fallX.dot(_fallY));
      if (_fallX.lengthSq() > 1e-6) {
        _fallX.normalize();
        _fallZ.crossVectors(_fallX, _fallY).normalize();
        _fallBasis.makeBasis(_fallX, _fallY, _fallZ);
        this.pelvisMesh.quaternion.setFromRotationMatrix(_fallBasis);
        if (Math.abs(gait.pelvicList) > 1e-5) {
          this.pelvisMesh.rotateZ(gait.pelvicList * 1.4);
        }
      } else {
        this.pelvisMesh.rotation.set(0, pelvisYaw, gait.pelvicList * 1.4);
      }
    } else {
      this.orientBetween(this.spineMesh, pelvis, chest, spineYaw);
      this.pelvisMesh.position.copy(pelvis);
      this.pelvisMesh.rotation.set(0, pelvisYaw, gait.pelvicList * 1.4);
    }

    this.orientBetween(this.neckMesh, chest, head);

    // Head gaze stabilization
    this.headGroup.position.copy(head);
    _lookTarget.copy(head).add(a.fwd);
    this.headGroup.lookAt(_lookTarget);
    const dt = THREE.MathUtils.clamp(frameDt, 0, 0.05);
    const ladderState = gait.frameOutput.locomotionState;
    const lookingUpLadder = gait.ladder.phase === 'climbing' && ladderState === 'ladder_climb';
    const lookingDownLadder = ladderState === 'ladder_descend' || ladderState === 'ladder_slide';
    const gazeLadder = lookingUpLadder || lookingDownLadder ? gait.ladder.ladder : null;
    if (!ragdoll.ragdollMode) {
      const speed = Math.hypot(ragdoll.pelvis.vel.x, ragdoll.pelvis.vel.z);
      const desiredYaw = speed > 0.25 ? Math.atan2(ragdoll.pelvis.vel.x, ragdoll.pelvis.vel.z) : ragdoll.facingYaw;
      const relative = Math.atan2(Math.sin(desiredYaw - ragdoll.facingYaw), Math.cos(desiredYaw - ragdoll.facingYaw));
      // Ignore horizontal tracking corrections/sway while looking up the ladder.
      const targetYaw = gazeLadder ? Math.atan2(gazeLadder.climbFwd.x, gazeLadder.climbFwd.z)
        : ragdoll.facingYaw + THREE.MathUtils.clamp(relative, -0.65, 0.65);
      const targetPitch = gazeLadder ? (lookingDownLadder ? -0.40 : 0.40) : gait.ladder.active
        ? (gait.frameOutput.locomotionState === 'ladder_descend' ||
           gait.frameOutput.locomotionState === 'ladder_mount_top' ||
           gait.frameOutput.locomotionState === 'ladder_slide'
            ? -0.24
            : gait.frameOutput.locomotionState === 'ladder_top_out'
              ? 0.06
              : 0.24)
        : gait.wallClimb.active
          ? (gait.wallClimb.targetPelvisVel.y < -0.1 ? -0.15 : 0.24)
          : THREE.MathUtils.clamp(ragdoll.pelvis.vel.y * 0.025, -0.22, 0.22);
      if (!this.gazeInitialized || dt === 0) { this.gazeYaw = targetYaw; this.gazePitch = targetPitch; }
      this.gazeInitialized = true;
      const blend = 1 - Math.exp(-12 * dt);
      this.gazeYaw += Math.atan2(Math.sin(targetYaw - this.gazeYaw), Math.cos(targetYaw - this.gazeYaw)) * blend;
      this.gazePitch += (targetPitch - this.gazePitch) * blend;
      this.headGroup.rotation.set(-this.gazePitch, this.gazeYaw, 0, 'YXZ');
    } else { this.gazeInitialized = false; }
    if (!ragdoll.ragdollMode && dt > 0) {
      const lateral = ragdoll.pelvis.vel.dot(a.right);
      const target = gazeLadder ? 0
        : THREE.MathUtils.clamp(-lateral * 0.035 - gait.pelvicList * 0.5, -0.12, 0.12);
      // Exact critically damped spring update, stable across render frame rates.
      const omega = 12, decay = Math.exp(-omega * dt);
      const error = this.secondaryRoll - target;
      const j = this.secondaryVelocity + omega * error;
      this.secondaryRoll = target + (error + j * dt) * decay;
      this.secondaryVelocity = (this.secondaryVelocity - omega * j * dt) * decay;
      this.headGroup.rotateZ(this.secondaryRoll);
    } else { this.secondaryRoll = 0; this.secondaryVelocity = 0; }

    // Crouch takes precedence over horizon-stabilized gaze; crawling pitches head smoothly forward.
    const crawlBlend = gait.frameOutput.crawlBlend ?? 0;
    if (!ragdoll.ragdollMode) {
      const crouchPitch =
        THREE.MathUtils.clamp(gait.crouchPhase, 0, 1) *
        (gait.frameOutput.locomotionState === 'duck_under' ? 0.36 : 0.16);
      if (crawlBlend > 0.05) {
        const headPitch = THREE.MathUtils.lerp(crouchPitch, gait.frameOutput.headPitch ?? 0, crawlBlend);
        this.headGroup.rotateX(headPitch);
      } else if (gait.crouchPhase > 0.005) {
        this.headGroup.rotateX(crouchPitch);
      }
    }

    if (ragdoll.ragdollMode || gait.frameOutput.locomotionState === 'roll') {
      // Render torso/head in the physical roll/ragdoll frame.
      _fallY.subVectors(chest, pelvis).normalize();
      if (_fallY.lengthSq() > 0.5) {
        _fallX.copy(a.right).addScaledVector(_fallY, -a.right.dot(_fallY)).normalize();
        if (_fallX.lengthSq() > 0.5) {
          _fallZ.crossVectors(_fallX, _fallY).normalize();
          _fallBasis.makeBasis(_fallX, _fallY, _fallZ);
          this.pelvisMesh.quaternion.setFromRotationMatrix(_fallBasis);
          this.spineMesh.quaternion.copy(this.pelvisMesh.quaternion);
        }
      }
      // Head follows the actual neck axis instead of retaining standing horizon gaze.
      _fallY.subVectors(head, chest).normalize();
      _fallX.copy(a.right).addScaledVector(_fallY, -a.right.dot(_fallY)).normalize();
      if (_fallY.lengthSq() > 0.5 && _fallX.lengthSq() > 0.5) {
        _fallZ.crossVectors(_fallX, _fallY).normalize();
        _fallBasis.makeBasis(_fallX, _fallY, _fallZ);
        this.headGroup.quaternion.setFromRotationMatrix(_fallBasis);
      }
    }

    // Fit capsules to the interpolated joint endpoints, not rest-pose bone lengths.
    fitLimbCapsule(this.lThigh, lHip, lKnee, 0.496, 0.025 * h, 0.025 * h);
    fitLimbCapsule(this.lShin, lKnee, lFoot, 0.464, 0, p.footSoleOffset);
    fitLimbCapsule(this.rThigh, rHip, rKnee, 0.496, 0.025 * h, 0.025 * h);
    fitLimbCapsule(this.rShin, rKnee, rFoot, 0.464, 0, p.footSoleOffset);
    fitLimbCapsule(this.lUpperArm, lShoulder, lElbow, 0.356, 0.02 * h, 0.02 * h);
    fitLimbCapsule(this.lForearm, lElbow, lHand, 0.316, 0, 0.06 * h);
    fitLimbCapsule(this.rUpperArm, rShoulder, rElbow, 0.356, 0.02 * h, 0.02 * h);
    fitLimbCapsule(this.rForearm, rElbow, rHand, 0.316, 0, 0.06 * h);

    // Ground Contact Shadow Disc (shifts forward under horizontal torso while crawling)
    const heightAboveFloor = Math.max(0, pelvis.y - ragdoll.groundY - 0.85);
    const shadowScale = Math.max(0.45, 1.0 - heightAboveFloor * 0.25) * (1 + 0.25 * crawlBlend);
    const shadowX = THREE.MathUtils.lerp(pelvis.x, chest.x, 0.45 * crawlBlend);
    const shadowZ = THREE.MathUtils.lerp(pelvis.z, chest.z, 0.45 * crawlBlend);
    this.contactShadow.position.set(shadowX, ragdoll.groundY + 0.016, shadowZ);
    this.contactShadow.scale.setScalar(shadowScale);
    (this.contactShadow.material as THREE.MeshBasicMaterial).opacity = Math.max(0.18, 0.65 - heightAboveFloor * 0.22);

    // Optional IK Debug Markers
    this.debugGroup.visible = showIkDebug;
    if (showIkDebug) {
      this.lFootMarker.position.copy(gait.left.targetPos);
      this.rFootMarker.position.copy(gait.right.targetPos);
      this.lKneeMarker.position.copy(gait.left.kneeTarget);
      this.rKneeMarker.position.copy(gait.right.kneeTarget);
      this.lHandMarker.position.copy(gait.frameOutput.lHandTarget);
      this.rHandMarker.position.copy(gait.frameOutput.rHandTarget);
    }
  }

  public dispose(): void {
    for (const g of this.geometries) g.dispose();
    for (const m of this.materials) m.dispose();
    for (const t of this.textures) t.dispose();
  }
}
