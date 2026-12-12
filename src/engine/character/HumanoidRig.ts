import type { SimulationParams } from '../types';
import * as THREE from 'three';
import type { FootGaitState, GaitController } from './GaitController';
import type { RagdollPhysics } from './RagdollPhysics';

const _dir = new THREE.Vector3();
const _mid = new THREE.Vector3();
const _up = new THREE.Vector3(0, 1, 0);
const _lookTarget = new THREE.Vector3();
const _footEuler = new THREE.Euler(0, 0, 0, 'YXZ');
const _footPos = new THREE.Vector3();
const _footPivot = new THREE.Vector3();
const _footRotatedPivot = new THREE.Vector3();
const _footBaseQuat = new THREE.Quaternion();
const _handDir = new THREE.Vector3();
const _palmY = new THREE.Vector3();
const _palmZ = new THREE.Vector3();
const _palmX = new THREE.Vector3();
const _palmBasis = new THREE.Matrix4();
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

  private lFootGroup: THREE.Group;
  private rFootGroup: THREE.Group;
  private lHandGroup: THREE.Group;
  private rHandGroup: THREE.Group;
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
    const matBoot = new THREE.MeshStandardMaterial({
      color: 0x0f172a,
      roughness: 0.78,
      metalness: 0.06,
    });
    const matSole = new THREE.MeshStandardMaterial({
      color: 0x334155,
      roughness: 0.90,
      metalness: 0.02,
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
    this.materials.push(matShell, matArmorDark, matLimb, matJoint, matBoot, matSole, matVisor, matHead);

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

    // 4. Articulated Boots & Hands
    this.lFootGroup = this.buildBootAssembly(matBoot, matSole, matJoint);
    this.rFootGroup = this.buildBootAssembly(matBoot, matSole, matJoint);
    this.lHandGroup = this.buildHandAssembly(matArmorDark, matJoint);
    this.rHandGroup = this.buildHandAssembly(matArmorDark, matJoint);

    // 5. Ground Contact Shadow Disc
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

    // 6. Optional IK Debug Markers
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

  private buildTorsoAssembly(
    matShell: THREE.Material,
    matDark: THREE.Material,
    matJoint: THREE.Material
  ): THREE.Group {
    const g = new THREE.Group();

    const core = new THREE.Mesh(this.trackGeo(new THREE.CylinderGeometry(0.155, 0.125, 0.34, 14)), matShell);
    core.castShadow = true;
    core.receiveShadow = true;
    g.add(core);

    const chestPlate = new THREE.Mesh(this.trackGeo(new THREE.BoxGeometry(0.26, 0.19, 0.19)), matShell);
    chestPlate.position.set(0, 0.055, 0.015);
    chestPlate.castShadow = true;
    g.add(chestPlate);

    const spinePod = new THREE.Mesh(this.trackGeo(new THREE.BoxGeometry(0.12, 0.24, 0.08)), matDark);
    spinePod.position.set(0, 0.02, -0.105);
    spinePod.castShadow = true;
    g.add(spinePod);

    const shoulderBar = new THREE.Mesh(this.trackGeo(new THREE.CylinderGeometry(0.055, 0.055, 0.43, 12)), matJoint);
    shoulderBar.rotation.z = Math.PI * 0.5;
    shoulderBar.position.set(0, 0.13, 0);
    shoulderBar.castShadow = true;
    g.add(shoulderBar);

    this.rootGroup.add(g);
    return g;
  }

  private buildPelvisAssembly(matDark: THREE.Material, matJoint: THREE.Material): THREE.Group {
    const g = new THREE.Group();
    const belt = new THREE.Mesh(this.trackGeo(new THREE.CylinderGeometry(0.135, 0.125, 0.11, 14)), matDark);
    belt.castShadow = true;
    g.add(belt);

    const hipAxle = new THREE.Mesh(this.trackGeo(new THREE.CylinderGeometry(0.048, 0.048, 0.27, 10)), matJoint);
    hipAxle.rotation.z = Math.PI * 0.5;
    hipAxle.castShadow = true;
    g.add(hipAxle);

    this.rootGroup.add(g);
    return g;
  }

  private buildHeadAssembly(
    matHead: THREE.Material,
    matDark: THREE.Material,
    matVisor: THREE.Material,
    matJoint: THREE.Material
  ): THREE.Group {
    const g = new THREE.Group();

    const dome = new THREE.Mesh(this.trackGeo(new THREE.SphereGeometry(0.145, 18, 14)), matHead);
    dome.scale.set(0.95, 1.04, 1.05);
    dome.castShadow = true;
    g.add(dome);

    const visor = new THREE.Mesh(this.trackGeo(new THREE.BoxGeometry(0.185, 0.068, 0.09)), matVisor);
    visor.position.set(0, 0.015, 0.108);
    g.add(visor);

    const jaw = new THREE.Mesh(this.trackGeo(new THREE.BoxGeometry(0.15, 0.055, 0.12)), matDark);
    jaw.position.set(0, -0.075, 0.05);
    g.add(jaw);

    const earGeo = this.trackGeo(new THREE.CylinderGeometry(0.036, 0.036, 0.03, 10));
    earGeo.rotateZ(Math.PI * 0.5);
    const lEar = new THREE.Mesh(earGeo, matJoint);
    lEar.position.set(-0.142, 0.01, 0);
    const rEar = new THREE.Mesh(earGeo, matJoint);
    rEar.position.set(0.142, 0.01, 0);
    g.add(lEar, rEar);

    this.rootGroup.add(g);
    return g;
  }

  private buildCapsulePart(
    r: number,
    len: number,
    matMain: THREE.Material,
    matCap: THREE.Material,
    castShadow = true
  ): THREE.Group {
    const g = new THREE.Group();
    const cyl = new THREE.Mesh(this.trackGeo(new THREE.CylinderGeometry(r, r, len, 12)), matMain);
    cyl.castShadow = castShadow;
    g.add(cyl);

    const sphGeo = this.trackGeo(new THREE.SphereGeometry(r, 12, 8));
    const top = new THREE.Mesh(sphGeo, matCap);
    top.position.y = len * 0.5;
    const bot = new THREE.Mesh(sphGeo, matCap);
    bot.position.y = -len * 0.5;
    g.add(top, bot);

    this.rootGroup.add(g);
    return g;
  }

  private buildLimbSegment(
    rTop: number,
    rBot: number,
    len: number,
    matMain: THREE.Material,
    matJoint: THREE.Material,
    matTrim: THREE.Material
  ): THREE.Group {
    const g = new THREE.Group();

    const shaft = new THREE.Mesh(this.trackGeo(new THREE.CylinderGeometry(rTop, rBot, len, 12)), matMain);
    shaft.castShadow = true;
    shaft.receiveShadow = true;
    g.add(shaft);

    const topCap = new THREE.Mesh(this.trackGeo(new THREE.SphereGeometry(rTop * 0.96, 12, 8)), matJoint);
    topCap.position.y = len * 0.5;
    topCap.castShadow = true;
    g.add(topCap);

    const collar = new THREE.Mesh(this.trackGeo(new THREE.CylinderGeometry(rBot * 1.06, rBot * 1.06, 0.055, 12)), matTrim);
    collar.position.y = -len * 0.36;
    g.add(collar);

    const botCap = new THREE.Mesh(this.trackGeo(new THREE.SphereGeometry(rBot * 0.96, 12, 8)), matJoint);
    botCap.position.y = -len * 0.5;
    botCap.castShadow = true;
    g.add(botCap);

    this.rootGroup.add(g);
    return g;
  }

  private buildBootAssembly(
    matBoot: THREE.Material,
    matSole: THREE.Material,
    matTrim: THREE.Material
  ): THREE.Group {
    const g = new THREE.Group();

    const sole = new THREE.Mesh(this.trackGeo(new THREE.BoxGeometry(0.115, 0.032, 0.23)), matSole);
    sole.position.set(0, -0.062, 0.035);
    sole.castShadow = true;
    sole.receiveShadow = true;
    g.add(sole);

    const upper = new THREE.Mesh(this.trackGeo(new THREE.BoxGeometry(0.105, 0.062, 0.195)), matBoot);
    upper.position.set(0, -0.024, 0.03);
    upper.castShadow = true;
    g.add(upper);

    const cuff = new THREE.Mesh(this.trackGeo(new THREE.CylinderGeometry(0.055, 0.058, 0.06, 10)), matTrim);
    cuff.position.set(0, 0.015, -0.01);
    g.add(cuff);

    this.rootGroup.add(g);
    return g;
  }

  private buildHandAssembly(matPalm: THREE.Material, matTrim: THREE.Material): THREE.Group {
    const g = new THREE.Group();
    const palm = new THREE.Mesh(this.trackGeo(new THREE.BoxGeometry(0.078, 0.036, 0.105)), matPalm);
    palm.castShadow = true;
    g.add(palm);

    const knuckle = new THREE.Mesh(this.trackGeo(new THREE.BoxGeometry(0.072, 0.024, 0.032)), matTrim);
    knuckle.position.set(0, 0.008, 0.038);
    g.add(knuckle);

    this.rootGroup.add(g);
    return g;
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

  public sync(ragdoll: RagdollPhysics, gait: GaitController, showIkDebug: boolean, alpha = 1, params?: SimulationParams, frameDt = 0): void {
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
    this.lThigh.scale.set(h, p.thighLen / 0.43, h);
    this.rThigh.scale.copy(this.lThigh.scale);
    this.lShin.scale.set(h, p.shinLen / 0.43, h);
    this.rShin.scale.copy(this.lShin.scale);
    this.lUpperArm.scale.set(h, p.upperArmLen / 0.28, h);
    this.rUpperArm.scale.copy(this.lUpperArm.scale);
    this.lForearm.scale.set(h, p.forearmLen / 0.26, h);
    this.rForearm.scale.copy(this.lForearm.scale);
    this.lFootGroup.scale.setScalar(h);
    this.rFootGroup.scale.setScalar(h);
    this.lHandGroup.scale.setScalar(h);
    this.rHandGroup.scale.setScalar(h);

    // Spine, pelvis & neck
    this.orientBetween(this.spineMesh, pelvis, chest, ragdoll.facingYaw + gait.shoulderTwist * 0.5);
    this.pelvisMesh.position.copy(pelvis);
    this.pelvisMesh.rotation.set(0, ragdoll.facingYaw + gait.pelvisTwist, gait.pelvicList * 1.4);

    this.orientBetween(this.neckMesh, chest, head);

    // Head gaze stabilization
    this.headGroup.position.copy(head);
    _lookTarget.copy(head).add(a.fwd);
    this.headGroup.lookAt(_lookTarget);
    const dt = THREE.MathUtils.clamp(frameDt, 0, 0.05);
    if (params?.proceduralLookAt && !ragdoll.ragdollMode) {
      const speed = Math.hypot(ragdoll.pelvis.vel.x, ragdoll.pelvis.vel.z);
      const desiredYaw = speed > 0.25 ? Math.atan2(ragdoll.pelvis.vel.x, ragdoll.pelvis.vel.z) : ragdoll.facingYaw;
      const relative = Math.atan2(Math.sin(desiredYaw - ragdoll.facingYaw), Math.cos(desiredYaw - ragdoll.facingYaw));
      const targetYaw = ragdoll.facingYaw + THREE.MathUtils.clamp(relative, -0.65, 0.65);
      const targetPitch = THREE.MathUtils.clamp(ragdoll.pelvis.vel.y * 0.025, -0.22, 0.22);
      if (!this.gazeInitialized || dt === 0) { this.gazeYaw = targetYaw; this.gazePitch = targetPitch; }
      this.gazeInitialized = true;
      const blend = 1 - Math.exp(-12 * dt);
      this.gazeYaw += Math.atan2(Math.sin(targetYaw - this.gazeYaw), Math.cos(targetYaw - this.gazeYaw)) * blend;
      this.gazePitch += (targetPitch - this.gazePitch) * blend;
      this.headGroup.rotation.set(-this.gazePitch, this.gazeYaw, 0, 'YXZ');
    } else { this.gazeInitialized = false; }
    if (params?.secondaryMotion && !ragdoll.ragdollMode && dt > 0) {
      const lateral = ragdoll.pelvis.vel.dot(a.right);
      const target = THREE.MathUtils.clamp(-lateral * 0.035 - gait.pelvicList * 0.5, -0.12, 0.12);
      // Exact critically damped spring update, stable across render frame rates.
      const omega = 12, decay = Math.exp(-omega * dt);
      const error = this.secondaryRoll - target;
      const j = this.secondaryVelocity + omega * error;
      this.secondaryRoll = target + (error + j * dt) * decay;
      this.secondaryVelocity = (this.secondaryVelocity - omega * j * dt) * decay;
      this.headGroup.rotateZ(this.secondaryRoll);
    } else { this.secondaryRoll = 0; this.secondaryVelocity = 0; }

    // Crouch takes precedence over horizon-stabilized gaze.
    if (gait.crouchDepth > 0.005 && !ragdoll.ragdollMode) {
      const bend = THREE.MathUtils.clamp(gait.crouchDepth / 0.6, 0, 1);
      this.headGroup.rotateX(bend * 0.65);
    }

    if (ragdoll.ragdollMode) {
      // Render the fallen torso in the same body frame used by physics.
      _fallY.subVectors(chest, pelvis).normalize();
      if (_fallY.lengthSq() > 0.5) {
        _fallX.copy(a.right).addScaledVector(_fallY, -a.right.dot(_fallY)).normalize();
        if (_fallX.lengthSq() > 0.5) {
          _fallZ.crossVectors(_fallX, _fallY).normalize();
          _fallBasis.makeBasis(_fallX, _fallY, _fallZ);
          this.pelvisMesh.quaternion.setFromRotationMatrix(_fallBasis);
          this.spineMesh.quaternion.copy(this.pelvisMesh.quaternion);
          // Head follows the actual neck axis instead of retaining standing gaze.
          _fallY.subVectors(head, chest).normalize();
          _fallX.copy(a.right).addScaledVector(_fallY, -a.right.dot(_fallY)).normalize();
          if (_fallY.lengthSq() > 0.5 && _fallX.lengthSq() > 0.5) {
            _fallZ.crossVectors(_fallX, _fallY).normalize();
            _fallBasis.makeBasis(_fallX, _fallY, _fallZ);
            this.headGroup.quaternion.setFromRotationMatrix(_fallBasis);
          }
        }
      }
    }

    // Legs (notice orientBetween aligns local +Y from pA to pB, so knee->hip keeps top collar at hip)
    this.orientBetween(this.lThigh, lKnee, lHip);
    this.orientBetween(this.lShin, lFoot, lKnee);
    this.orientBetween(this.rThigh, rKnee, rHip);
    this.orientBetween(this.rShin, rFoot, rKnee);

    // Arms
    this.orientBetween(this.lUpperArm, lElbow, lShoulder);
    this.orientBetween(this.lForearm, lHand, lElbow);
    this.orientBetween(this.rUpperArm, rElbow, rShoulder);
    this.orientBetween(this.rForearm, rHand, rElbow);

    // Hands: orient palm flat onto wall/ledge surface when bracing or climbing, else align with forearm
    const out = gait.frameOutput;
    this.orientHand(
      this.lHandGroup,
      lElbow,
      lHand,
      out.lHandContactActive ? out.lHandPalmNormal : null,
      a.fwd
    );
    this.orientHand(
      this.rHandGroup,
      rElbow,
      rHand,
      out.rHandContactActive ? out.rHandPalmNormal : null,
      a.fwd
    );

    // Keep the heel/toe contact fixed while the boot rolls around it.
    this.orientFoot(this.lFootGroup, lFoot, gait.left, ragdoll.facingYaw, ragdoll.grounded && !ragdoll.ragdollMode && !gait.mantle.active);
    this.orientFoot(this.rFootGroup, rFoot, gait.right, ragdoll.facingYaw, ragdoll.grounded && !ragdoll.ragdollMode && !gait.mantle.active);

    if (ragdoll.ragdollMode) {
      // Boots follow the shin in passive ragdoll, not the last gait pose.
      _fallY.subVectors(lKnee, lFoot).normalize();
      this.lFootGroup.quaternion.setFromUnitVectors(_up, _fallY);
      _fallY.subVectors(rKnee, rFoot).normalize();
      this.rFootGroup.quaternion.setFromUnitVectors(_up, _fallY);
    }

    // Ground Contact Shadow Disc
    const heightAboveFloor = Math.max(0, pelvis.y - ragdoll.groundY - 0.85);
    const shadowScale = Math.max(0.45, 1.0 - heightAboveFloor * 0.25);
    this.contactShadow.position.set(pelvis.x, ragdoll.groundY + 0.016, pelvis.z);
    this.contactShadow.scale.setScalar(shadowScale);
    (this.contactShadow.material as THREE.MeshBasicMaterial).opacity = Math.max(0.18, 0.65 - heightAboveFloor * 0.22);

    // Optional IK Debug Markers
    this.debugGroup.visible = showIkDebug;
    if (showIkDebug) {
      _footPos.copy(gait.left.targetPos);
      this.lFootMarker.position.copy(_footPos);
      this.rFootMarker.position.copy(gait.right.targetPos);
      this.lKneeMarker.position.copy(gait.left.kneeTarget);
      this.rKneeMarker.position.copy(gait.right.kneeTarget);
      this.lHandMarker.position.copy(out.lHandTarget);
      this.rHandMarker.position.copy(out.rHandTarget);
    }
  }

  private orientFoot(group: THREE.Group, pos: THREE.Vector3, foot: FootGaitState, bodyYaw: number, grounded: boolean): void {
    const yaw = foot.yawInitialized ? foot.yaw : bodyYaw;
    group.position.copy(pos);
    _footEuler.set(-foot.pitch, yaw, foot.roll, 'YXZ');
    group.quaternion.setFromEuler(_footEuler);
    if (!grounded || foot.isSwing || !foot.locked || Math.abs(foot.pivotPitch) < 1e-5) return;
    // Boot sole spans local Z [-0.08, 0.15], bottom Y = -0.078.
    _footPivot.set(0, -0.078, foot.pivotPitch > 0 ? -0.08 : 0.15).multiplyScalar(group.scale.x);
    _footEuler.set(-(foot.pitch - foot.pivotPitch), yaw, foot.roll, 'YXZ');
    _footBaseQuat.setFromEuler(_footEuler);
    _footRotatedPivot.copy(_footPivot).applyQuaternion(group.quaternion);
    _footPivot.applyQuaternion(_footBaseQuat);
    group.position.add(_footPivot).sub(_footRotatedPivot);
  }

  private orientHand(
    handGroup: THREE.Group,
    elbowPos: THREE.Vector3,
    handPos: THREE.Vector3,
    contactNormal: THREE.Vector3 | null,
    bodyFwd: THREE.Vector3
  ): void {
    handGroup.position.copy(handPos);
    if (contactNormal && contactNormal.lengthSq() > 0.1) {
      // Align palm's local +Y normal directly with surface normal (pressing palm flat onto wall or ledge)
      _palmY.copy(contactNormal).normalize();
      // Preserve finger direction in the contact plane instead of choosing arbitrary twist.
      _palmZ.subVectors(handPos, elbowPos);
      _palmZ.addScaledVector(_palmY, -_palmZ.dot(_palmY));
      if (_palmZ.lengthSq() < 1e-8) {
        _palmZ.copy(bodyFwd).addScaledVector(_palmY, -bodyFwd.dot(_palmY));
      }
      if (_palmZ.lengthSq() < 1e-8) {
        _palmZ.set(Math.abs(_palmY.x) < 0.9 ? 1 : 0, Math.abs(_palmY.x) < 0.9 ? 0 : 1, 0);
        _palmZ.addScaledVector(_palmY, -_palmZ.dot(_palmY));
      }
      _palmZ.normalize();
      _palmX.crossVectors(_palmY, _palmZ).normalize();
      _palmZ.crossVectors(_palmX, _palmY);
      _palmBasis.makeBasis(_palmX, _palmY, _palmZ);
      handGroup.quaternion.setFromRotationMatrix(_palmBasis);
    } else {
      _handDir.copy(handPos).sub(elbowPos);
      if (_handDir.lengthSq() > 1e-5) {
        _handDir.normalize();
        _lookTarget.copy(handPos).add(_handDir);
        handGroup.lookAt(_lookTarget);
      } else {
        _lookTarget.copy(handPos).add(bodyFwd);
        handGroup.lookAt(_lookTarget);
      }
    }
  }

  public dispose(): void {
    for (const g of this.geometries) g.dispose();
    for (const m of this.materials) m.dispose();
    for (const t of this.textures) t.dispose();
  }
}
