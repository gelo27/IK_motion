import { canAdvanceLandingRoll } from './character/TraversalMechanics';
import { shouldReleaseLoad } from './character/BalancePrediction';
import { createAnthropometry } from './character/BiomechanicsConfig';
import * as THREE from 'three';
import { RoomEnvironment } from 'three/addons/environments/RoomEnvironment.js';
import { ProceduralAudio } from './audio/ProceduralAudio';
import { GaitController, classifyLandingImpact, evaluateLandingCurve } from './character/GaitController';
import { HumanoidRig } from './character/HumanoidRig';
import { GroundDrive, groundDriveYaw } from './character/GroundDrive';
import { RagdollPhysics } from './character/RagdollPhysics';
import { ReactiveImpactController } from './character/ReactiveImpact';
import { RopeLocomotion } from './character/RopeLocomotion';
import { dampValue, wrapAngle } from './math/spring';
import type {
  CarryLoadState,
  HudTelemetry,
  InputState,
  QualityPreset,
  RaycastHit,
  SimulationParams,
  TeleportId,
} from './types';
import { ARENA_TELEPORTS, ArenaBuilder, type DynamicCrate } from './world/ArenaBuilder';
import { CollisionWorld } from './world/CollisionWorld';
import { stepLadders } from './world/LadderBuilder';

const _camFwd = new THREE.Vector3();
const _camRight = new THREE.Vector3();
const _moveDir = new THREE.Vector3();
const _desiredCamPos = new THREE.Vector3();
const _camRayDir = new THREE.Vector3();
const _camHit: RaycastHit = {
  dist: 0,
  point: new THREE.Vector3(),
  normal: new THREE.Vector3(),
  collider: null as never,
};
const _v1 = new THREE.Vector3();
const _v2 = new THREE.Vector3();
const _armDir = new THREE.Vector3();
const _tangent = new THREE.Vector3();
const _closest = new THREE.Vector3();
const _swingDir = new THREE.Vector3();
const _launchVel = new THREE.Vector3();
const _carryAxisY = new THREE.Vector3(0, 1, 0);
const _crateBeforeResolve = new THREE.Vector3();
const _boxLocal = new THREE.Vector3();
const _boxClamped = new THREE.Vector3();
const _boxNormal = new THREE.Vector3();
const _invCrateQuat = new THREE.Quaternion();
const _dropRayOrig = new THREE.Vector3();
const _dropRayDir = new THREE.Vector3(0, -1, 0);
const _dropRayHit: RaycastHit = {
  dist: 0,
  point: new THREE.Vector3(),
  normal: new THREE.Vector3(),
  collider: null as never,
};
const _wallRayHit: RaycastHit = {
  dist: 0,
  point: new THREE.Vector3(),
  normal: new THREE.Vector3(),
  collider: null as never,
};

function detectSoftwareWebGL(): boolean {
  try {
    const canvas = document.createElement('canvas');
    const gl = canvas.getContext('webgl2') || canvas.getContext('webgl');
    if (!gl) return true;
    const ext = gl.getExtension('WEBGL_debug_renderer_info');
    const param = ext ? ext.UNMASKED_RENDERER_WEBGL : gl.RENDERER;
    const gpu = String(gl.getParameter(param));
    gl.getExtension('WEBGL_lose_context')?.loseContext();
    return /SwiftShader|llvmpipe|softpipe|Software|Basic Render/i.test(gpu);
  } catch {
    return false;
  }
}

export function useMobileQuality(preset: QualityPreset, mobileDevice: boolean): boolean {
  return preset === 'mobile' || (preset === 'auto' && mobileDevice);
}

function detectMobileDevice(): boolean {
  return (
    window.matchMedia?.('(pointer: coarse)').matches ||
    /Android|iPhone|iPad|iPod/i.test(navigator.userAgent)
  );
}

export class SimulationEngine {
  public readonly isSoftwareGl: boolean;
  public readonly isMobileDevice: boolean;

  private container: HTMLElement;
  private renderer: THREE.WebGLRenderer;
  private scene: THREE.Scene;
  private camera: THREE.PerspectiveCamera;
  private dirLight: THREE.DirectionalLight;
  private envMap: THREE.Texture;

  private world = new CollisionWorld();
  private arena: ArenaBuilder;
  private ragdoll = new RagdollPhysics();
  private gait = new GaitController();
  private readonly groundDrive = new GroundDrive();
  private reactiveImpact = new ReactiveImpactController();
  private ropeLoco = new RopeLocomotion();
  private rig: HumanoidRig;
  private audio = new ProceduralAudio();

  public params: SimulationParams;
  public input: InputState = {
    moveX: 0,
    moveZ: 0,
    sprint: false,
    jumpQueued: false,
  };

  private camYaw = 0.35;
  private camPitch = 0.36;
  private camDist = 5.8;
  private smoothCamTarget = new THREE.Vector3(0, 1.24, 0);
  private smoothCamPos = new THREE.Vector3(2, 3, 5.8);
  private smoothCamFloorY = 0.02;
  private camShakeTrauma = 0;

  private frameId = 0;
  private timerId = 0;
  private disposed = false;
  private lastTimeMs = performance.now();
  private accumulator = 0;
  private elapsedSimTime = 0;
  private rollExitTime = 0;

  private fpsAccum = 0;
  private fpsFrames = 0;
  private currentFps = 60;
  private lastTelemetryTime = 0;
  private latestSlopeDeg = 0;
  private latestState: HudTelemetry['state'] = 'idle';
  private carriedCrate: DynamicCrate | null = null;
  private nearbyCrate: DynamicCrate | null = null;
  private pullCrate: DynamicCrate | null = null;
  private pendingHeavyLiftCrate: DynamicCrate | null = null;
  private readonly carryLoad: CarryLoadState = {
    active: false,
    massKg: 0,
    half: 0.2,
    loadRatio: 0,
    worldPos: new THREE.Vector3(),
  };

  private onTelemetry?: (data: HudTelemetry) => void;

  // Input tracking
  private keys: Record<string, boolean> = {};
  private chars: Record<string, boolean> = {};
  private activeCodeChars = new Map<string, string>();
  private activePointers = new Map<number, { x: number; y: number }>();
  private lastPinchDist = 0;

  constructor(
    container: HTMLElement,
    initialParams: SimulationParams,
    onTelemetry?: (data: HudTelemetry) => void
  ) {
    this.container = container;
    this.params = { stumbleEnabled: false, ...initialParams };
    this.onTelemetry = onTelemetry;

    this.isSoftwareGl = detectSoftwareWebGL();
    this.isMobileDevice = detectMobileDevice();

    this.scene = new THREE.Scene();
    this.scene.background = new THREE.Color(0x090f1c);
    this.scene.fog = new THREE.FogExp2(0x090f1c, 0.017);

    const w = Math.max(1, container.clientWidth);
    const h = Math.max(1, container.clientHeight);
    this.camera = new THREE.PerspectiveCamera(54, w / h, 0.1, 140);

    this.renderer = new THREE.WebGLRenderer({
      antialias: !this.isSoftwareGl && this.params.quality !== 'mobile',
      powerPreference: 'high-performance',
    });
    this.renderer.setSize(w, h);
    this.renderer.outputColorSpace = THREE.SRGBColorSpace;
    this.renderer.toneMapping = THREE.ACESFilmicToneMapping;
    this.renderer.toneMappingExposure = 1.08;
    this.renderer.shadowMap.type = THREE.PCFSoftShadowMap;
    container.appendChild(this.renderer.domElement);

    // Studio IBL environment map
    const pmrem = new THREE.PMREMGenerator(this.renderer);
    this.envMap = pmrem.fromScene(new RoomEnvironment(), 0.04).texture;
    this.scene.environment = this.envMap;
    pmrem.dispose();

    // 3-point warm/cool lighting
    const hemiLight = new THREE.HemisphereLight(0xbbe6fd, 0x162032, 0.72);
    this.scene.add(hemiLight);

    this.dirLight = new THREE.DirectionalLight(0xfff7ed, 1.15);
    this.dirLight.position.set(14, 24, 16);
    this.dirLight.shadow.camera.near = 2;
    this.dirLight.shadow.camera.far = 64;
    const d = 16;
    this.dirLight.shadow.camera.left = -d;
    this.dirLight.shadow.camera.right = d;
    this.dirLight.shadow.camera.top = d;
    this.dirLight.shadow.camera.bottom = -d;
    this.dirLight.shadow.bias = -0.0005;
    this.dirLight.shadow.normalBias = 0.02;
    this.scene.add(this.dirLight);
    this.scene.add(this.dirLight.target);

    const rimLight = new THREE.DirectionalLight(0x38bdf8, 0.38);
    rimLight.position.set(-12, 9, -15);
    this.scene.add(rimLight);

    const maxAniso = this.isSoftwareGl ? 1 : Math.min(8, this.renderer.capabilities.getMaxAnisotropy());
    this.arena = new ArenaBuilder(this.scene, this.world, maxAniso);
    this.rig = new HumanoidRig(this.scene);

    this.applyQualityPreset(this.params.quality);
    this.resetAtTeleport('center');

    if (!this.isSoftwareGl) {
      this.renderer.compile(this.scene, this.camera);
    }

    this.bindEvents();
    this.startLoop();
  }

  public applyQualityPreset(preset: QualityPreset): void {
    this.params.quality = preset;
    if (this.isSoftwareGl) {
      this.renderer.setPixelRatio(1);
      this.renderer.shadowMap.enabled = false;
      this.dirLight.castShadow = false;
      return;
    }

    const useMobile = useMobileQuality(preset, this.isMobileDevice);
    if (useMobile) {
      this.renderer.setPixelRatio(Math.min(window.devicePixelRatio || 1, 1.5));
      this.renderer.shadowMap.enabled = true;
      this.dirLight.castShadow = true;
      this.dirLight.shadow.mapSize.set(1024, 1024);
    } else {
      this.renderer.setPixelRatio(Math.min(window.devicePixelRatio || 1, 2));
      this.renderer.shadowMap.enabled = true;
      this.dirLight.castShadow = true;
      this.dirLight.shadow.mapSize.set(2048, 2048);
    }
    this.dirLight.shadow.map?.dispose();
    this.dirLight.shadow.map = null;
  }

  public updateParams(next: Partial<SimulationParams>): void {
    const prevQuality = this.params.quality;
    Object.assign(this.params, next);
    if (next.characterHeight !== undefined || next.legRatio !== undefined || next.armRatio !== undefined) {
      const p = createAnthropometry(this.params.characterHeight, this.params.legRatio, this.params.armRatio);
      const x = this.ragdoll.pelvis.pos.x, z = this.ragdoll.pelvis.pos.z;
      const y = this.ragdoll.groundY, yaw = this.ragdoll.facingYaw;
      this.ragdoll.anthropometry = p;
      this.gait.anthropometry = p;
      this.ragdoll.resetAt(x, y, z, yaw);
      this.gait.resetAt(this.ragdoll.lFoot.pos, this.ragdoll.rFoot.pos, this.ragdoll.lKnee.pos, this.ragdoll.rKnee.pos);
      this.accumulator = 0;
      this.rig.sync(this.ragdoll, this.gait, this.params.showIkDebug);
    }
    this.audio.enabled = this.params.soundEnabled;
    this.arena.sweeperGroup.visible = this.params.sweeperEnabled;
    if (next.quality && next.quality !== prevQuality) {
      this.applyQualityPreset(next.quality);
    }
  }

  public setJoystickInput(x: number, y: number, sprintFromRim: boolean): void {
    this.input.moveX = x;
    this.input.moveZ = y;
    this.input.sprint = sprintFromRim || !!(this.keys['ShiftLeft'] || this.keys['ShiftRight']);
  }

  public triggerJump(): void {
    this.audio.unlock();
    if (this.gait.crawl.crouchRequested) {
      this.gait.setCrouchActive(false);
      this.pushTelemetry(true);
      return;
    }
    this.input.jumpQueued = true;
  }

  public toggleCrouch(): boolean {
    this.audio.unlock();
    const next = this.gait.toggleCrouch();
    this.pushTelemetry(true);
    return next;
  }

  public toggleRagdoll(): boolean {
    this.audio.unlock();
    if (this.ragdoll.ragdollMode) {
      // A manual stand request is queued until the body settles on usable ground.
      this.ragdoll.autoRecoverEligible = true;
      this.ragdoll.beginRecovery(this.world);
    } else {
      if (this.carriedCrate) this.dropCarriedCrate(true);
      this.ragdoll.ragdollMode = true;
      this.ragdoll.autoRecoverEligible = false;
      this.ragdoll.autoRecoverTimer = 0;
      this.ragdoll.registerImpact(4);
      const horizSpeedSq = this.ragdoll.pelvis.vel.x ** 2 + this.ragdoll.pelvis.vel.z ** 2;
      if (horizSpeedSq < 0.8) {
        const fwd = this.ragdoll.anchors.fwd;
        const right = this.ragdoll.anchors.right;
        this.ragdoll.chest.vel.addScaledVector(fwd, 1.4).addScaledVector(right, 0.65);
        this.ragdoll.head.vel.addScaledVector(fwd, 1.8).addScaledVector(right, 0.9);
      }
    }
    this.pushTelemetry(true);
    return this.ragdoll.ragdollMode;
  }

  private syncCarryLoadState(): void {
    if (this.carriedCrate) {
      this.carryLoad.active = true;
      this.carryLoad.massKg = this.carriedCrate.massKg;
      this.carryLoad.half = this.carriedCrate.half;
      this.carryLoad.loadRatio = this.carriedCrate.massKg / 30;
      this.carryLoad.worldPos.copy(this.carriedCrate.pos);
    } else {
      this.carryLoad.active = false;
      this.carryLoad.massKg = 0;
      this.carryLoad.loadRatio = 0;
    }
  }

  private getCrateSurfaceHoriz(
    cr: DynamicCrate,
    px: number,
    pz: number,
    outNormal: THREE.Vector3
  ): number {
    _invCrateQuat.copy(cr.quat).invert();
    _boxLocal.set(px - cr.pos.x, 0, pz - cr.pos.z).applyQuaternion(_invCrateQuat);
    const cx = THREE.MathUtils.clamp(_boxLocal.x, -cr.half, cr.half);
    const cz = THREE.MathUtils.clamp(_boxLocal.z, -cr.half, cr.half);
    const dx = _boxLocal.x - cx;
    const dz = _boxLocal.z - cz;
    const dist = Math.hypot(dx, dz);
    if (dist > 1e-4) {
      outNormal.set(dx / dist, 0, dz / dist).applyQuaternion(cr.quat).setY(0);
      if (outNormal.lengthSq() > 1e-5) outNormal.normalize();
      else outNormal.set(0, 0, 1);
      return dist;
    }
    // Inside footprint: choose outward face normal closest to center vector
    if (Math.abs(_boxLocal.x) >= Math.abs(_boxLocal.z)) {
      outNormal.set(_boxLocal.x >= 0 ? 1 : -1, 0, 0).applyQuaternion(cr.quat);
    } else {
      outNormal.set(0, 0, _boxLocal.z >= 0 ? 1 : -1).applyQuaternion(cr.quat);
    }
    outNormal.y = 0;
    if (outNormal.lengthSq() > 1e-5) outNormal.normalize();
    else outNormal.set(0, 0, 1);
    return 0;
  }

  private resolveSphereAgainstBox(
    pos: THREE.Vector3,
    vel: THREE.Vector3 | null,
    r: number,
    cr: DynamicCrate,
    mNode: number,
    mCrate: number
  ): boolean {
    _invCrateQuat.copy(cr.quat).invert();
    _boxLocal.copy(pos).sub(cr.pos).applyQuaternion(_invCrateQuat);
    const h = cr.half;
    _boxClamped.set(
      THREE.MathUtils.clamp(_boxLocal.x, -h, h),
      THREE.MathUtils.clamp(_boxLocal.y, -h, h),
      THREE.MathUtils.clamp(_boxLocal.z, -h, h)
    );
    _v1.copy(_boxLocal).sub(_boxClamped);
    let distSq = _v1.lengthSq();
    if (distSq >= r * r) return false;

    let pen = 0;
    if (distSq > 1e-7) {
      const dist = Math.sqrt(distSq);
      pen = r - dist;
      _v1.divideScalar(dist);
    } else {
      const px = h - Math.abs(_boxLocal.x);
      const py = h - Math.abs(_boxLocal.y);
      const pz = h - Math.abs(_boxLocal.z);
      if (px <= py && px <= pz) {
        _v1.set(_boxLocal.x >= 0 ? 1 : -1, 0, 0);
        pen = px + r;
      } else if (py <= pz) {
        _v1.set(0, _boxLocal.y >= 0 ? 1 : -1, 0);
        pen = py + r;
      } else {
        _v1.set(0, 0, _boxLocal.z >= 0 ? 1 : -1);
        pen = pz + r;
      }
    }

    _v1.applyQuaternion(cr.quat).normalize();
    const wChar = mCrate / (mNode + mCrate);
    const wCrate = 1 - wChar;
    pos.addScaledVector(_v1, pen * wChar);
    cr.pos.addScaledVector(_v1, -pen * wCrate);
    if (vel) {
      const relV = _v2.copy(vel).sub(cr.vel).dot(_v1);
      if (relV < 0) {
        vel.addScaledVector(_v1, -relV * wChar * 0.65);
        cr.vel.addScaledVector(_v1, relV * wCrate * 0.85);
      }
    }
    return true;
  }

  private findNearestReachableCrate(allowPushPullOnly = true): DynamicCrate | null {
    const p = this.ragdoll.pelvis.pos;
    const fwd = this.ragdoll.anchors.fwd;
    let best: DynamicCrate | null = null;
    let bestScore = Infinity;
    for (const cr of this.arena.crates) {
      if (cr === this.carriedCrate) continue;
      if (!allowPushPullOnly && (cr.pushPullOnly || cr.half > 0.35)) continue;
      const surfDist = this.getCrateSurfaceHoriz(cr, p.x, p.z, _boxNormal);
      const dy = Math.abs(cr.pos.y - p.y);
      if (surfDist > 0.92 || dy > cr.half + 0.78) continue;
      const dx = cr.pos.x - p.x;
      const dz = cr.pos.z - p.z;
      const horiz = Math.hypot(dx, dz);
      const frontDot = horiz > 0.05 ? (dx * fwd.x + dz * fwd.z) / horiz : 1;
      const score = surfDist - frontDot * 0.25;
      if (score < bestScore) {
        bestScore = score;
        best = cr;
      }
    }
    return best;
  }

  private dropCarriedCrate(toss = false): void {
    if (!this.carriedCrate) return;
    const cr = this.carriedCrate;
    this.carriedCrate = null;
    this.syncCarryLoadState();

    if (toss) {
      cr.vel.copy(this.ragdoll.pelvis.vel);
      cr.vel.x += (Math.random() - 0.5) * 1.4;
      cr.vel.z += (Math.random() - 0.5) * 1.4;
      cr.vel.y += 0.8;
    } else {
      const fwd = this.ragdoll.anchors.fwd;
      const placeDist = 0.52 + cr.half * 1.15;
      const placeX = this.ragdoll.pelvis.pos.x + fwd.x * placeDist;
      const placeZ = this.ragdoll.pelvis.pos.z + fwd.z * placeDist;
      cr.collider.enabled = false;
      _dropRayOrig.set(placeX, Math.max(this.ragdoll.chest.pos.y + 0.45, cr.pos.y + 0.3), placeZ);
      const hit = this.world.raycast(_dropRayOrig, _dropRayDir, 2.8, _dropRayHit);
      if (hit && hit.normal.y > 0.72 && hit.point.y <= this.ragdoll.chest.pos.y + 0.25) {
        cr.pos.set(placeX, hit.point.y + cr.half + 0.015, placeZ);
        cr.vel.set(0, -0.15, 0);
      } else {
        cr.vel.copy(this.ragdoll.pelvis.vel);
        cr.vel.x += fwd.x * 0.65;
        cr.vel.z += fwd.z * 0.65;
        cr.vel.y -= 0.4;
      }
      this.world.updateOBBTransform(cr.collider, cr.pos, cr.quat);
      cr.collider.enabled = true;
      cr.mesh.position.copy(cr.pos);
    }
    this.audio.playCrateDrop(cr.massKg);
    this.pushTelemetry(true);
  }

  public isSitting(): boolean {
    return this.gait.sit.phase === 'seated' || this.gait.sit.phase === 'sitting_down';
  }

  public canSit(): boolean {
    return (
      this.isSitting() ||
      (this.gait.seatProbe.found &&
        !this.ragdoll.ragdollMode &&
        this.ragdoll.grounded &&
        !this.carriedCrate &&
        !this.pullCrate &&
        !this.gait.heavyLift.active)
    );
  }

  public isPulling(): boolean {
    return !!this.pullCrate;
  }

  public toggleSit(): boolean {
    this.audio.unlock();
    if (this.carriedCrate) this.dropCarriedCrate(false);
    if (this.pullCrate) {
      this.pullCrate = null;
      this.gait.setPushPullState('none');
    }
    if (
      this.ragdoll.ragdollMode ||
      !this.ragdoll.grounded ||
      this.ropeLoco.active ||
      this.gait.ladder.active ||
      this.gait.mantle.active ||
      this.gait.wallClimb.active ||
      this.gait.crawl.isCrawling ||
      this.gait.narrowPassage.active ||
      this.ragdoll.getUpBlend <= 0.9
    ) {
      return false;
    }
    const sitting = this.gait.toggleSit(
      this.world,
      this.ragdoll.pelvis.pos,
      this.ragdoll.anchors.fwd,
      this.ragdoll.anchors.right,
      this.ragdoll.groundY
    );
    this.pushTelemetry(true);
    return sitting;
  }

  public togglePullCrate(): boolean {
    this.audio.unlock();
    if (this.pullCrate) {
      this.pullCrate = null;
      this.gait.setPushPullState('none');
      this.pushTelemetry(true);
      return false;
    }
    if (this.carriedCrate) {
      this.dropCarriedCrate(false);
    }
    if (
      this.ragdoll.ragdollMode ||
      !this.ragdoll.grounded ||
      this.ropeLoco.active ||
      this.gait.ladder.active ||
      this.gait.mantle.active ||
      this.gait.wallClimb.active ||
      this.gait.crawl.isCrawling ||
      this.gait.narrowPassage.active ||
      this.gait.sit.phase !== 'none' ||
      this.ragdoll.getUpBlend <= 0.9
    ) {
      return false;
    }
    const crate = this.findNearestReachableCrate();
    if (!crate) return false;
    this.pullCrate = crate;
    this.nearbyCrate = null;
    this.audio.playCratePickup(Math.min(10, crate.massKg));
    this.pushTelemetry(true);
    return true;
  }

  public toggleCarryCrate(): boolean {
    this.audio.unlock();
    if (this.pullCrate) {
      this.pullCrate = null;
      this.gait.setPushPullState('none');
    }
    if (this.pendingHeavyLiftCrate && this.gait.heavyLift.active) {
      this.pendingHeavyLiftCrate = null;
      this.gait.heavyLift.active = false;
      this.pushTelemetry(true);
      return false;
    }
    if (this.carriedCrate) {
      this.dropCarriedCrate(false);
      return false;
    }
    if (
      this.ragdoll.ragdollMode ||
      !this.ragdoll.grounded ||
      this.ropeLoco.active ||
      this.gait.ladder.active ||
      this.gait.mantle.active ||
      this.gait.wallClimb.active ||
      this.gait.crawl.isCrawling ||
      this.gait.narrowPassage.active ||
      this.gait.sit.phase !== 'none' ||
      this.ragdoll.getUpBlend <= 0.9
    ) {
      return false;
    }
    if (this.gait.stumbleRecovery.active || this.ragdoll.hitStun > 0.1) return false;
    const crate = this.findNearestReachableCrate(false);
    if (!crate) return false;
    if (crate.massKg >= 16) {
      this.pendingHeavyLiftCrate = crate;
      this.gait.startHeavyLift(crate.pos, crate.massKg, crate.half, this.ragdoll.pelvis.pos);
      this.pushTelemetry(true);
      return true;
    }
    this.carriedCrate = crate;
    this.nearbyCrate = null;
    this.syncCarryLoadState();
    this.audio.playCratePickup(crate.massKg);
    this.pushTelemetry(true);
    return true;
  }

  public throwBall(): void {
    this.audio.unlock();
    const target = this.ragdoll.pelvis.pos.clone().add(new THREE.Vector3(0, 0.35, 0));
    this.arena.spawnBall(target, this.camYaw);
  }

  public resetProps(): void {
    this.carriedCrate = null;
    this.nearbyCrate = null;
    this.pullCrate = null;
    this.pendingHeavyLiftCrate = null;
    this.gait.setPushPullState('none');
    this.syncCarryLoadState();
    this.arena.spawnCrates();
    this.arena.clearBalls();
    this.pushTelemetry(true);
  }

  public resetAtTeleport(id: TeleportId): void {
    const tp = ARENA_TELEPORTS[id] ?? ARENA_TELEPORTS.center;
    this.rollExitTime = 0;
    this.carriedCrate = null;
    this.nearbyCrate = null;
    this.pullCrate = null;
    this.pendingHeavyLiftCrate = null;
    this.gait.setPushPullState('none');
    this.reactiveImpact.reset();
    this.syncCarryLoadState();
    this.ropeLoco.reset();
    this.arena.rope.reset();
    this.gait.ladder.reset();
    for (const lad of this.arena.ladders) {
      lad.swayPitch = 0;
      lad.swayPitchVel = 0;
      lad.swayRoll = 0;
      lad.swayRollVel = 0;
      lad.bowOffset = 0;
      lad.targetBowOffset = 0;
    }
    stepLadders(this.arena.ladders, 0);
    this.ragdoll.resetAt(tp.x, tp.y, tp.z, tp.yaw);
    this.groundDrive.reset();
    this.gait.resetAt(
      this.ragdoll.lFoot.pos,
      this.ragdoll.rFoot.pos,
      this.ragdoll.lKnee.pos,
      this.ragdoll.rKnee.pos
    );
    this.smoothCamFloorY = tp.y;
    this.smoothCamTarget.set(tp.x, tp.y + 1.24, tp.z);
    this.camYaw =
      id === 'center'
        ? 0.55
        : id === 'rope'
          ? wrapAngle(tp.yaw + Math.PI + 0.08)
          : id === 'ladder'
            ? wrapAngle(tp.yaw + Math.PI + 0.14)
            : id === 'ceiling'
              ? wrapAngle(tp.yaw + Math.PI + 0.04)
              : wrapAngle(tp.yaw + Math.PI + 0.35);
    const cosP = Math.cos(this.camPitch);
    this.smoothCamPos.set(
      this.smoothCamTarget.x + Math.sin(this.camYaw) * cosP * this.camDist,
      Math.max(0.35, this.smoothCamTarget.y + Math.sin(this.camPitch) * this.camDist),
      this.smoothCamTarget.z + Math.cos(this.camYaw) * cosP * this.camDist
    );
    this.rig.sync(this.ragdoll, this.gait, this.params.showIkDebug);
    this.pushTelemetry(true);
  }

  private handleResize = (): void => {
    if (this.disposed) return;
    const w = Math.max(1, this.container.clientWidth);
    const h = Math.max(1, this.container.clientHeight);
    this.camera.aspect = w / h;
    this.camera.updateProjectionMatrix();
    this.renderer.setSize(w, h);
  };

  private isTextEditingTarget(target: EventTarget | null): boolean {
    if (!(target instanceof HTMLElement)) return false;
    const tag = target.tagName;
    if (tag === 'TEXTAREA' || tag === 'SELECT' || target.isContentEditable) return true;
    if (tag === 'INPUT') {
      const type = (target as HTMLInputElement).type;
      return type !== 'range' && type !== 'checkbox' && type !== 'radio' && type !== 'button';
    }
    return false;
  }

  private handleKeyDown = (e: KeyboardEvent): void => {
    if (this.isTextEditingTarget(e.target)) return;
    if (e.ctrlKey || e.metaKey || e.altKey) return;

    const keyLower = e.key ? e.key.toLowerCase() : '';
    if (e.code) {
      this.keys[e.code] = true;
      if (keyLower) this.activeCodeChars.set(e.code, keyLower);
    }
    if (keyLower) this.chars[keyLower] = true;

    if (
      e.code === 'Space' ||
      e.code === 'ArrowUp' ||
      e.code === 'ArrowDown' ||
      e.code === 'ArrowLeft' ||
      e.code === 'ArrowRight' ||
      keyLower === ' '
    ) {
      e.preventDefault();
    }

    if (e.repeat) return;
    if (e.code === 'Space' || keyLower === ' ') {
      this.triggerJump();
    } else if (e.code === 'KeyC' || keyLower === 'c' || keyLower === 'с') {
      this.toggleCrouch();
    } else if (e.code === 'KeyR' || keyLower === 'r' || keyLower === 'к') {
      this.toggleRagdoll();
    } else if (e.code === 'KeyF' || keyLower === 'f' || keyLower === 'а') {
      this.throwBall();
    } else if (e.code === 'KeyE' || keyLower === 'e' || keyLower === 'у') {
      this.toggleCarryCrate();
    } else if (e.code === 'KeyV' || keyLower === 'v' || keyLower === 'м') {
      this.toggleSit();
    } else if (e.code === 'KeyG' || keyLower === 'g' || keyLower === 'п') {
      this.togglePullCrate();
    }
  };

  private handleKeyUp = (e: KeyboardEvent): void => {
    const keyLower = e.key ? e.key.toLowerCase() : '';
    if (e.code) {
      this.keys[e.code] = false;
      const prevChar = this.activeCodeChars.get(e.code);
      if (prevChar) {
        this.chars[prevChar] = false;
        this.activeCodeChars.delete(e.code);
      }
    }
    if (keyLower) this.chars[keyLower] = false;
  };

  private handlePointerDown = (e: PointerEvent): void => {
    if (this.activePointers.size >= 2 || (e.pointerType === 'mouse' && e.button !== 0)) return;
    e.preventDefault();
    this.audio.unlock();
    if (document.activeElement instanceof HTMLElement && document.activeElement !== this.renderer.domElement) {
      document.activeElement.blur();
    }
    window.focus();
    this.renderer.domElement.focus({ preventScroll: true });
    this.renderer.domElement.setPointerCapture(e.pointerId);
    this.activePointers.set(e.pointerId, { x: e.clientX, y: e.clientY });
    if (this.activePointers.size === 2) {
      const pts = Array.from(this.activePointers.values());
      this.lastPinchDist = Math.hypot(pts[0].x - pts[1].x, pts[0].y - pts[1].y);
    }
  };

  private handlePointerMove = (e: PointerEvent): void => {
    const prev = this.activePointers.get(e.pointerId);
    if (!prev) return;
    if (e.cancelable) e.preventDefault();

    if (this.activePointers.size === 1) {
      const dx = e.clientX - prev.x;
      const dy = e.clientY - prev.y;
      this.camYaw -= dx * 0.0068;
      this.camPitch = THREE.MathUtils.clamp(this.camPitch + dy * 0.0058, 0.08, 1.32);
    } else if (this.activePointers.size === 2) {
      this.activePointers.set(e.pointerId, { x: e.clientX, y: e.clientY });
      const pts = Array.from(this.activePointers.values());
      const dist = Math.hypot(pts[0].x - pts[1].x, pts[0].y - pts[1].y);
      if (this.lastPinchDist > 0) {
        const delta = this.lastPinchDist - dist;
        this.camDist = THREE.MathUtils.clamp(this.camDist + delta * 0.015, 2.8, 13.5);
      }
      this.lastPinchDist = dist;
      return;
    }

    prev.x = e.clientX;
    prev.y = e.clientY;
  };

  private handlePointerUp = (e: PointerEvent): void => {
    this.activePointers.delete(e.pointerId);
    if (this.activePointers.size < 2) {
      this.lastPinchDist = 0;
    }
  };

  private clearInput = (): void => {
    this.activePointers.clear();
    this.lastPinchDist = 0;
    this.input.moveX = 0;
    this.input.moveZ = 0;
    this.input.sprint = false;
    this.input.jumpQueued = false;
    for (const key of Object.keys(this.keys)) this.keys[key] = false;
    for (const ch of Object.keys(this.chars)) this.chars[ch] = false;
    this.activeCodeChars.clear();
  };

  private handleVisibility = (): void => { if (document.hidden) this.clearInput(); };

  private handleWheel = (e: WheelEvent): void => {
    e.preventDefault();
    this.camDist = THREE.MathUtils.clamp(this.camDist + e.deltaY * 0.004, 2.8, 13.5);
  };

  private handleContextLost = (e: Event): void => {
    e.preventDefault();
  };

  private bindEvents(): void {
    window.addEventListener('resize', this.handleResize);
    window.addEventListener('keydown', this.handleKeyDown, { capture: true });
    window.addEventListener('keyup', this.handleKeyUp, { capture: true });

    const canvas = this.renderer.domElement;
    canvas.tabIndex = 0;
    canvas.style.outline = 'none';
    canvas.style.touchAction = 'none';
    canvas.addEventListener('pointerdown', this.handlePointerDown);
    canvas.addEventListener('lostpointercapture', this.handlePointerUp);
    window.addEventListener('blur', this.clearInput);
    document.addEventListener('visibilitychange', this.handleVisibility);
    window.addEventListener('pointermove', this.handlePointerMove);
    window.addEventListener('pointerup', this.handlePointerUp);
    window.addEventListener('pointercancel', this.handlePointerUp);
    canvas.addEventListener('wheel', this.handleWheel, { passive: false });
    canvas.addEventListener('webglcontextlost', this.handleContextLost);
  }

  private startLoop(): void {
    const tick = () => {
      if (this.disposed) return;

      const now = performance.now();
      const rawDt = (now - this.lastTimeMs) / 1000;
      this.lastTimeMs = now;
      const frameDt = Math.min(0.05, Math.max(0.001, rawDt));

      // Measure real elapsed wall time, not the capped physics timestep.
      this.fpsAccum += Math.max(0, rawDt);
      this.fpsFrames += 1;
      if (this.fpsAccum >= 0.4) {
        this.currentFps = Math.round(this.fpsFrames / this.fpsAccum);
        this.fpsAccum = 0;
        this.fpsFrames = 0;
      }

      // Fixed-timestep physics accumulator (120Hz physics stability on 60Hz/120Hz/mobile)
      const fixedDt = 1 / 120;
      this.accumulator = Math.min(this.accumulator + frameDt, fixedDt * 6);
      while (this.accumulator >= fixedDt) {
        this.ragdoll.captureRenderPose();
        this.stepPhysics(fixedDt, now);
        this.accumulator -= fixedDt;
      }

      this.rig.sync(this.ragdoll, this.gait, this.params.showIkDebug, this.accumulator / fixedDt, frameDt);
      this.arena.ropeMesh.sync();
      this.updateCamera(frameDt);
      this.updateShadowFrustum();

      this.renderer.render(this.scene, this.camera);

      if (now - this.lastTelemetryTime >= 110) {
        this.pushTelemetry(false);
        this.lastTelemetryTime = now;
      }

      if (this.isSoftwareGl) {
        this.afterDraw(tick);
      } else {
        this.frameId = requestAnimationFrame(tick);
      }
    };

    if (this.isSoftwareGl) {
      this.timerId = window.setTimeout(tick, 16);
    } else {
      this.frameId = requestAnimationFrame(tick);
    }
  }

  private afterDraw(cb: () => void): void {
    const gl = this.renderer.getContext() as WebGL2RenderingContext;
    if (!gl.fenceSync) {
      this.timerId = window.setTimeout(cb, 80);
      return;
    }
    const sync = gl.fenceSync(gl.SYNC_GPU_COMMANDS_COMPLETE, 0);
    gl.flush();
    const poll = () => {
      if (this.disposed) {
        if (sync) gl.deleteSync(sync);
        return;
      }
      const state = sync ? gl.getSyncParameter(sync, gl.SYNC_STATUS) : gl.SIGNALED;
      if (state === gl.UNSIGNALED) {
        this.timerId = window.setTimeout(poll, 5);
      } else {
        if (sync) gl.deleteSync(sync);
        this.timerId = window.setTimeout(cb, 80);
      }
    };
    this.timerId = window.setTimeout(poll, 5);
  }

  private stepPhysics(dt: number, nowMs: number): void {
    this.elapsedSimTime += dt;

    // Combine keyboard + joystick input
    let inX = this.input.moveX;
    let inZ = this.input.moveZ;
    if (this.keys['KeyW'] || this.keys['ArrowUp'] || this.chars['w'] || this.chars['ц'] || this.chars['arrowup']) inZ -= 1;
    if (this.keys['KeyS'] || this.keys['ArrowDown'] || this.chars['s'] || this.chars['і'] || this.chars['ы'] || this.chars['arrowdown']) inZ += 1;
    if (this.keys['KeyA'] || this.keys['ArrowLeft'] || this.chars['a'] || this.chars['ф'] || this.chars['arrowleft']) inX -= 1;
    if (this.keys['KeyD'] || this.keys['ArrowRight'] || this.chars['d'] || this.chars['в'] || this.chars['arrowright']) inX += 1;

    const inLen = Math.hypot(inX, inZ);
    if (inLen > 1) {
      inX /= inLen;
      inZ /= inLen;
    }

    _camFwd.set(-Math.sin(this.camYaw), 0, -Math.cos(this.camYaw));
    _camRight.set(Math.cos(this.camYaw), 0, -Math.sin(this.camYaw));
    _moveDir.set(0, 0, 0).addScaledVector(_camRight, inX).addScaledVector(_camFwd, -inZ);

    const moveMag = Math.min(1, _moveDir.length());
    if (moveMag > 0.05) {
      _moveDir.divideScalar(_moveDir.length());
    } else {
      _moveDir.set(0, 0, 0);
    }

    if (this.gait.heavyLiftCompleted && this.pendingHeavyLiftCrate) {
      this.carriedCrate = this.pendingHeavyLiftCrate;
      this.pendingHeavyLiftCrate = null;
      this.gait.heavyLiftCompleted = false;
      this.nearbyCrate = null;
      this.audio.playCratePickup(this.carriedCrate.massKg);
      this.pushTelemetry(true);
    } else if (this.pendingHeavyLiftCrate && !this.gait.heavyLift.active) {
      this.pendingHeavyLiftCrate = null;
    }

    if (this.carriedCrate && shouldReleaseLoad(
      this.ragdoll.ragdollMode, this.ragdoll.hitStun,
      this.gait.stumbleRecovery.active ? this.gait.stumbleRecovery.severity : 0,
      this.gait.stumbleRecovery.active ? this.gait.stumbleRecovery.consecutiveUnsupportedSteps : 0,
      this.ragdoll.pelvis.vel.dot(this.ragdoll.anchors.right), this.carriedCrate.massKg / 30
    )) {
      this.dropCarriedCrate(true);
    }
    this.syncCarryLoadState();
    this.nearbyCrate = this.carriedCrate || this.pullCrate ? null : this.findNearestReachableCrate();

    if (
      this.pullCrate &&
      (this.ragdoll.ragdollMode ||
        !this.ragdoll.grounded ||
        this.carriedCrate ||
        this.ropeLoco.active ||
        this.gait.ladder.active ||
        this.gait.mantle.active ||
        this.gait.wallClimb.active ||
        this.gait.crawl.isCrawling ||
        this.gait.sit.phase !== 'none')
    ) {
      this.pullCrate = null;
    }

    const isSprinting = !this.carriedCrate && !this.pullCrate && (this.input.sprint || !!(this.keys['ShiftLeft'] || this.keys['ShiftRight'] || this.chars['shift']));
    let targetSpeed = this.params.walkSpeed * (isSprinting ? (this.params.runStyle === 'dynamic' ? 2.35 : 1.55) : 1.0) * moveMag;
    if (this.carriedCrate) {
      targetSpeed *= 1 / (1 + 0.42 * this.carryLoad.loadRatio);
    }

    let isPushingCrate = false;
    if (this.pullCrate) {
      targetSpeed *= 1 / (1 + 0.45 * (this.pullCrate.massKg / 20));
      this.getCrateSurfaceHoriz(this.pullCrate, this.ragdoll.pelvis.pos.x, this.ragdoll.pelvis.pos.z, _boxNormal);
      this.gait.setPushPullState('pull', this.pullCrate.pos, this.pullCrate.half, this.pullCrate.massKg, _boxNormal);
    } else if (
      this.nearbyCrate &&
      !this.carriedCrate &&
      this.ragdoll.grounded &&
      !this.ragdoll.ragdollMode &&
      moveMag > 0.1 &&
      !this.gait.crawl.isCrawling &&
      this.gait.sit.phase === 'none'
    ) {
      const surfDist = this.getCrateSurfaceHoriz(
        this.nearbyCrate,
        this.ragdoll.pelvis.pos.x,
        this.ragdoll.pelvis.pos.z,
        _boxNormal
      );
      const dx = this.nearbyCrate.pos.x - this.ragdoll.pelvis.pos.x;
      const dz = this.nearbyCrate.pos.z - this.ragdoll.pelvis.pos.z;
      const hDist = Math.hypot(dx, dz);
      const dotMoveCenter = hDist > 0.02 ? (dx * _moveDir.x + dz * _moveDir.z) / hDist : 0;
      const dotIntoFace = -(_moveDir.x * _boxNormal.x + _moveDir.z * _boxNormal.z);
      if (surfDist < 0.72 && (dotIntoFace > 0.35 || dotMoveCenter > 0.45)) {
        isPushingCrate = true;
        this.gait.setPushPullState('push', this.nearbyCrate.pos, this.nearbyCrate.half, this.nearbyCrate.massKg, _boxNormal);
        targetSpeed *= 1 / (1 + 0.32 * (this.nearbyCrate.massKg / 20));
      } else {
        this.gait.setPushPullState('none');
      }
    } else {
      this.gait.setPushPullState('none');
    }

    if (this.ragdoll.hitStun > 0) {
      this.ragdoll.hitStun = Math.max(0, this.ragdoll.hitStun - dt);
    }
    this.reactiveImpact.step(dt);

    // Enable crate colliders for walkable/climbable support unless actively carried, pulled, or pushed at ground level
    const minFootY = Math.min(this.ragdoll.lFoot.pos.y, this.ragdoll.rFoot.pos.y);
    for (const cr of this.arena.crates) {
      const beingCarriedOrPulled =
        cr === this.carriedCrate || cr === this.pullCrate || cr === this.pendingHeavyLiftCrate;
      const beingPushedAtGround =
        cr === this.nearbyCrate &&
        isPushingCrate &&
        this.ragdoll.grounded &&
        minFootY < cr.pos.y + cr.half - 0.14;
      cr.collider.enabled = !beingCarriedOrPulled && !beingPushedAtGround;
    }

    const anchors = this.ragdoll.updateAnchors(
      this.gait.pelvisTwist,
      this.gait.shoulderTwist,
      this.gait.pelvicList
    );

    const terrainProbe = this.gait.probeTerrain(
      this.world,
      this.ragdoll.pelvis.pos,
      _moveDir,
      moveMag > 0.08
    );

    if (this.ropeLoco.cooldown > 0) {
      this.ropeLoco.cooldown = Math.max(0, this.ropeLoco.cooldown - dt);
    }

    if (!this.ropeLoco.active && !this.carriedCrate) {
      if (
        this.ropeLoco.tryEngage(
          this.arena.rope,
          this.ragdoll.pelvis.pos,
          this.ragdoll.pelvis.vel,
          this.ragdoll.chest.pos,
          this.ragdoll.lHand.pos,
          this.ragdoll.rHand.pos,
          this.ragdoll.grounded,
          this.ragdoll.ragdollMode,
          this.ragdoll.getUpBlend,
          _moveDir,
          moveMag,
          this.ragdoll.facingYaw
        )
      ) {
        this.gait.wallClimb.active = false;
        this.gait.mantle.active = false;
        this.ragdoll.grounded = false;
        this.ragdoll.airFlailIntensity = 0;
        this.ragdoll.isJumpAirborne = false;
        this.ragdoll.slipOffTimer = 0;
        this.ragdoll.landingTier = 0;
        this.ragdoll.landingTimer = 0;
        this.ragdoll.landingDuration = 0;
        this.ragdoll.landingSquash = 0;
        this.ragdoll.minVelY = 0;
        this.audio.playRopeGrab();
      }
    }

    if (this.ropeLoco.active) {
      if (this.ragdoll.ragdollMode || this.ragdoll.hitStun > 0.25) {
        this.ropeLoco.dismountToGround(this.arena.rope);
      } else if (this.input.jumpQueued) {
        this.input.jumpQueued = false;
        this.ropeLoco.jumpOff(this.arena.rope, _moveDir, moveMag, _launchVel, dt);
        this.ragdoll.jumpTimer = 0.28;
        this.ragdoll.isJumpAirborne = true;
        this.ragdoll.stumbleTimer = 0;
        this.ragdoll.slipOffTimer = 0;
        this.ragdoll.airTime = 0;
        this.ragdoll.airFlailIntensity = 0;
        this.ragdoll.slipDir.set(0, 0, 0);
        this.ragdoll.grounded = false;
        this.ragdoll.minVelY = Math.min(0, _launchVel.y);
        this.ragdoll.landingTier = 0;
        this.ragdoll.landingTimer = 0;
        this.ragdoll.landingDuration = 0;
        this.ragdoll.landingSquash = 0;
        for (const n of this.ragdoll.allNodes) {
          n.vel.copy(_launchVel);
        }
        this.gait.left.isSwing = false;
        this.gait.right.isSwing = false;
        this.audio.playJump();
        this.audio.playRopeGrab();
      } else {
        const vertClimb = isSprinting ? 0 : -inZ;
        _swingDir.set(0, 0, 0).addScaledVector(_camRight, inX);
        if (isSprinting) {
          _swingDir.addScaledVector(_camFwd, -inZ);
        }
        const swingMag = Math.min(1, _swingDir.length());
        if (swingMag > 0.05) {
          _swingDir.divideScalar(_swingDir.length());
        } else {
          _swingDir.set(0, 0, 0);
        }

        const ropeRes = this.ropeLoco.update(
          dt,
          this.arena.rope,
          this.world,
          this.ragdoll.anthropometry,
          this.ragdoll.pelvis.vel,
          vertClimb,
          _swingDir,
          swingMag,
          this.params.gravity,
          this.elapsedSimTime
        );

        if (ropeRes.dismounted) {
          this.ragdoll.grounded = true;
          this.ragdoll.airTime = 0;
          this.ragdoll.airFlailIntensity = 0;
          this.ragdoll.minVelY = 0;
          this.gait.resetAt(
            this.ragdoll.lFoot.pos,
            this.ragdoll.rFoot.pos,
            this.ragdoll.lKnee.pos,
            this.ragdoll.rKnee.pos
          );
        } else {
          if (ropeRes.climbStrokeSound) {
            this.audio.playRopeStroke();
          } else if (ropeRes.slideBrakeSound) {
            this.audio.playRopeSlide();
          }
          this.ragdoll.groundY = Math.max(0, terrainProbe.centerY);
          this.latestSlopeDeg = 0;
          this.ragdoll.grounded = false;
          this.ragdoll.airTime = 0;
          this.ragdoll.airFlailIntensity = 0;
          this.ragdoll.minVelY = 0;
          this.ragdoll.isJumpAirborne = false;

          const diffYaw = wrapAngle(this.ropeLoco.pose.targetYaw - this.ragdoll.facingYaw);
          const deltaYaw = THREE.MathUtils.clamp(diffYaw * Math.min(1, dt * 12), -8 * dt, 8 * dt);
          this.ragdoll.facingYaw = wrapAngle(this.ragdoll.facingYaw + deltaYaw);
          this.ragdoll.pivotLimbsAroundPelvis(deltaYaw, null, null);

          const ropeOut = this.gait.applyRopePose(this.ropeLoco.pose, terrainProbe, dt);
          this.latestState = ropeOut.locomotionState;

          this.ragdoll.applyActiveLocomotionForces(
            dt,
            this.params.gravity,
            this.params.stiffness,
            0,
            0,
            ropeOut,
            this.gait.left.targetPos,
            this.gait.left.footVel,
            this.gait.left.kneeTarget,
            this.gait.left.kneeVel,
            this.gait.right.targetPos,
            this.gait.right.footVel,
            this.gait.right.kneeTarget,
            this.gait.right.kneeVel,
            false,
            false
          );

          this.ragdoll.integrateAndSolve(
            dt,
            this.params.gravity,
            this.world,
            this.gait.pelvisTwist,
            this.gait.shoulderTwist,
            this.gait.pelvicList,
            nowMs,
            (intensity) => this.audio.playImpact(intensity),
            true,
            true
          );

          this.stepDynamicProps(dt, nowMs);
          return;
        }
      }
    }

    this.gait.ladder.tickCooldowns(dt);
    if (
      !this.ropeLoco.active &&
      !this.carriedCrate &&
      !this.gait.mantle.active &&
      !this.gait.wallClimb.active &&
      !this.gait.ladder.active
    ) {
      if (
        this.gait.ladder.tryEngage(
          this.arena.ladders,
          this.ragdoll.pelvis.pos,
          this.ragdoll.pelvis.vel,
          terrainProbe.centerY,
          this.ragdoll.grounded,
          this.ragdoll.ragdollMode,
          this.ragdoll.getUpBlend,
          !!this.carriedCrate,
          this.gait.crawl.isCrawling,
          _moveDir,
          moveMag,
          this.ragdoll.facingYaw,
          this.ragdoll.anthropometry,
          this.ragdoll.lFoot.pos,
          this.ragdoll.rFoot.pos
        )
      ) {
        this.gait.wallClimb.active = false;
        this.gait.mantle.active = false;
        this.gait.narrowPassage.reset();
        this.ragdoll.grounded = false;
        this.ragdoll.airFlailIntensity = 0;
        this.ragdoll.isJumpAirborne = false;
        this.ragdoll.slipOffTimer = 0;
        this.ragdoll.landingTier = 0;
        this.ragdoll.landingTimer = 0;
        this.ragdoll.landingDuration = 0;
        this.ragdoll.landingSquash = 0;
        this.ragdoll.minVelY = 0;
        if (this.gait.ladder.ladder) {
          this.audio.playLadderRung(this.gait.ladder.ladder.kind, 0.45);
        }
      }
    }

    if (this.gait.ladder.active) {
      if (this.ragdoll.ragdollMode || this.ragdoll.hitStun > 0.25) {
        this.gait.ladder.cancel(0.55);
      } else if (this.input.jumpQueued) {
        this.input.jumpQueued = false;
        if (this.gait.ladder.phase === 'climbing') {
          this.gait.ladder.jumpOff(_launchVel);
          this.ragdoll.jumpTimer = 0.28;
          this.ragdoll.isJumpAirborne = true;
          this.ragdoll.stumbleTimer = 0;
          this.ragdoll.slipOffTimer = 0;
          this.ragdoll.airTime = 0;
          this.ragdoll.airFlailIntensity = 0;
          this.ragdoll.slipDir.set(0, 0, 0);
          this.ragdoll.grounded = false;
          this.ragdoll.minVelY = Math.min(0, _launchVel.y);
          this.ragdoll.landingTier = 0;
          this.ragdoll.landingTimer = 0;
          this.ragdoll.landingDuration = 0;
          this.ragdoll.landingSquash = 0;
          for (const n of this.ragdoll.allNodes) {
            n.vel.copy(_launchVel);
          }
          this.gait.left.isSwing = false;
          this.gait.right.isSwing = false;
          this.audio.playJump();
        }
      }

      if (this.gait.ladder.active) {
        const activeLadKind = this.gait.ladder.ladder?.kind ?? 'vertical_steel';
        const ladderRes = this.gait.ladder.update(
          dt,
          this.ragdoll.anthropometry,
          this.ragdoll.pelvis.pos,
          -inZ,
          inX,
          isSprinting
        );

        const ladPose = this.gait.ladder.pose;
        if (ladPose.rungEventKind) {
          this.audio.playLadderRung(ladPose.rungEventKind, ladPose.rungEventStrength);
        }
        if (ladPose.slideEvent) {
          this.audio.playLadderSlide(activeLadKind);
        }

        if (ladderRes.dismountedBottom || ladderRes.completedTopOut) {
          this.ragdoll.grounded = true;
          this.ragdoll.airTime = 0;
          this.ragdoll.airFlailIntensity = 0;
          this.ragdoll.minVelY = 0;
          this.ragdoll.isJumpAirborne = false;
          this.ragdoll.facingYaw = this.gait.ladder.currentYaw;
          this.ragdoll.lFoot.pos.copy(this.gait.ladder.pose.lFootTarget);
          this.ragdoll.rFoot.pos.copy(this.gait.ladder.pose.rFootTarget);
          this.ragdoll.lKnee.pos.copy(this.gait.ladder.pose.lKneeTarget);
          this.ragdoll.rKnee.pos.copy(this.gait.ladder.pose.rKneeTarget);
          this.gait.resetAt(
            this.ragdoll.lFoot.pos,
            this.ragdoll.rFoot.pos,
            this.ragdoll.lKnee.pos,
            this.ragdoll.rKnee.pos
          );
        } else {
          this.ragdoll.groundY = Math.max(0, terrainProbe.centerY);
          this.latestSlopeDeg = 0;
          this.ragdoll.grounded = false;
          this.ragdoll.airTime = 0;
          this.ragdoll.airFlailIntensity = 0;
          this.ragdoll.minVelY = 0;
          this.ragdoll.isJumpAirborne = false;

          const diffYaw = wrapAngle(ladPose.targetYaw - this.ragdoll.facingYaw);
          const deltaYaw = THREE.MathUtils.clamp(diffYaw * Math.min(1, dt * 14), -10 * dt, 10 * dt);
          this.ragdoll.facingYaw = wrapAngle(this.ragdoll.facingYaw + deltaYaw);
          this.ragdoll.pivotLimbsAroundPelvis(deltaYaw, null, null);

          const ladderOut = this.gait.applyLadderPose(ladPose, terrainProbe, dt);
          this.latestState = ladderOut.locomotionState;

          this.ragdoll.applyActiveLocomotionForces(
            dt,
            this.params.gravity,
            this.params.stiffness,
            0,
            0,
            ladderOut,
            this.gait.left.targetPos,
            this.gait.left.footVel,
            this.gait.left.kneeTarget,
            this.gait.left.kneeVel,
            this.gait.right.targetPos,
            this.gait.right.footVel,
            this.gait.right.kneeTarget,
            this.gait.right.kneeVel,
            false,
            false
          );

          this.ragdoll.integrateAndSolve(
            dt,
            this.params.gravity,
            this.world,
            this.gait.pelvisTwist,
            this.gait.shoulderTwist,
            this.gait.pelvicList,
            nowMs,
            (intensity) => this.audio.playImpact(intensity),
            true,
            true
          );

          this.stepDynamicProps(dt, nowMs);
          return;
        }
      }
    }

    const passage = this.gait.narrowPassage;
    const characterScale = this.ragdoll.anthropometry.footSoleOffset / 0.08;
    if (this.ragdoll.grounded && !this.ragdoll.ragdollMode && !this.gait.mantle.active && !this.gait.wallClimb.active && this.ragdoll.getUpBlend > 0.9) {
      passage.update(this.world,this.ragdoll.pelvis.pos,_moveDir,anchors.fwd,characterScale,dt,!!this.carriedCrate);
      if (passage.active && !this.carriedCrate) {
        const along = _moveDir.dot(passage.tangent);
        _moveDir.copy(passage.tangent).multiplyScalar(along < 0 ? -1 : 1);
        targetSpeed = Math.min(targetSpeed,0.85*characterScale*moveMag)*Math.abs(along);
        // Turn first, so shoulders never enter the gap in forward-walk orientation.
        const alignment = -anchors.fwd.dot(passage.normal);
        targetSpeed *= THREE.MathUtils.smoothstep(alignment,0.55,0.95);
      } else if (passage.blocked) targetSpeed = 0;
    } else passage.reset();

    // Biomechanical speed pacing on stairs and steep slopes so footfalls stay synced to treads
    if (terrainProbe.isStairAscent || terrainProbe.isStairDescent) {
      const stairCap = isSprinting ? 2.55 : 2.05;
      targetSpeed = Math.min(targetSpeed, stairCap * moveMag);
    } else if (terrainProbe.isSlope && terrainProbe.slopeGrade > 0.10) {
      targetSpeed *= 0.86;
    }

    if (moveMag <= 0.08) targetSpeed = 0;

    const pivotEligible =
      this.ragdoll.grounded &&
      !this.ragdoll.ragdollMode &&
      !this.carriedCrate &&
      !this.pullCrate &&
      !isPushingCrate &&
      !this.gait.heavyLift.active &&
      !this.gait.mantle.active &&
      !this.gait.wallClimb.active &&
      !this.gait.vault.active &&
      !this.gait.roll.active &&
      !this.gait.ledgeHang.active &&
      this.gait.sit.phase === 'none' &&
      !this.gait.crawl.isCrawling &&
      this.gait.crouchPhase < 0.2 &&
      this.gait.duckBlend < 0.2 &&
      !passage.active &&
      !terrainProbe.isStairAscent &&
      !terrainProbe.isStairDescent &&
      this.ragdoll.landingTier === 0 &&
      this.ragdoll.hitStun <= 0.1 &&
      this.ragdoll.stumbleTimer <= 0.06 &&
      !this.gait.stumbleRecovery.active &&
      this.ragdoll.getUpBlend > 0.9;

    this.gait.momentumPivot.tryTrigger(
      this.ragdoll.pelvis.vel.x,
      this.ragdoll.pelvis.vel.z,
      _moveDir.x,
      _moveDir.z,
      moveMag,
      this.ragdoll.facingYaw,
      pivotEligible,
      characterScale
    );
    const pivotFrame = this.gait.momentumPivot.step(
      dt,
      targetSpeed,
      _moveDir.x,
      _moveDir.z,
      moveMag,
      pivotEligible
    );

    const driveScale = this.groundDrive.update(dt, moveMag,
      Math.hypot(this.ragdoll.pelvis.vel.x, this.ragdoll.pelvis.vel.z),
      pivotEligible && !terrainProbe.isSlope);

    let turnRate = 0;
    if (!this.ragdoll.ragdollMode) {
      const hasTraversalYaw =
        this.gait.mantle.active ||
        this.gait.wallClimb.active ||
        this.gait.vault.active ||
        this.gait.roll.active ||
        this.gait.ledgeHang.active ||
        this.gait.sit.phase !== 'none' ||
        this.gait.heavyLift.active;
      if (hasTraversalYaw) {
        const targetYaw = this.gait.mantle.active
          ? this.gait.mantle.targetYaw
          : this.gait.wallClimb.active
            ? this.gait.wallClimb.targetYaw
            : this.gait.vault.active
              ? this.gait.vault.targetYaw
              : this.gait.roll.active
                ? this.gait.roll.targetYaw
                : this.gait.ledgeHang.active
                  ? this.gait.ledgeHang.targetYaw
                  : this.gait.sit.phase !== 'none'
                    ? this.gait.sit.targetYaw
                    : this.gait.heavyLift.targetYaw;
        const diff = wrapAngle(targetYaw - this.ragdoll.facingYaw);
        const deltaYaw = THREE.MathUtils.clamp(diff * Math.min(1, dt * 12), -8 * dt, 8 * dt);
        this.ragdoll.facingYaw = wrapAngle(this.ragdoll.facingYaw + deltaYaw);
        this.ragdoll.pivotLimbsAroundPelvis(deltaYaw, null, null);
      } else if (pivotFrame.active) {
        const diff = wrapAngle(pivotFrame.targetYaw - this.ragdoll.facingYaw);
        const deltaYaw = THREE.MathUtils.clamp(diff, -13 * dt, 13 * dt);
        this.ragdoll.facingYaw = wrapAngle(this.ragdoll.facingYaw + deltaYaw);
        turnRate = deltaYaw / Math.max(1e-4, dt);
        this.ragdoll.pivotLimbsAroundPelvis(deltaYaw, null, null);
      } else if (this.pullCrate) {
        const targetYaw = Math.atan2(
          this.pullCrate.pos.x - this.ragdoll.pelvis.pos.x,
          this.pullCrate.pos.z - this.ragdoll.pelvis.pos.z
        );
        const diff = wrapAngle(targetYaw - this.ragdoll.facingYaw);
        const deltaYaw = THREE.MathUtils.clamp(diff * Math.min(1, dt * 10), -6 * dt, 6 * dt);
        this.ragdoll.facingYaw = wrapAngle(this.ragdoll.facingYaw + deltaYaw);
        turnRate = deltaYaw / dt;
        this.ragdoll.pivotLimbsAroundPelvis(deltaYaw, null, null);
      } else if (moveMag > 0.08 || passage.active) {
        const targetYaw = passage.active ? Math.atan2(-passage.normal.x,-passage.normal.z) : Math.atan2(_moveDir.x, _moveDir.z);
        const diff = wrapAngle(targetYaw - this.ragdoll.facingYaw);
        const maxStep = 5.8 * dt;
        const deltaYaw = THREE.MathUtils.clamp(diff * Math.min(1, dt * 8.5), -maxStep, maxStep);
        this.ragdoll.facingYaw = wrapAngle(this.ragdoll.facingYaw + deltaYaw);
        turnRate = deltaYaw / dt;

        this.ragdoll.pivotLimbsAroundPelvis(
          deltaYaw,
          this.gait.left.isSwing ? this.gait.left.swingStartPos : null,
          this.gait.right.isSwing ? this.gait.right.swingStartPos : null
        );
      }
    }

    if (passage.active) this.ragdoll.updateAnchors(this.gait.pelvisTwist,this.gait.shoulderTwist,this.gait.pelvicList);
    this.ragdoll.groundY = Math.max(0, terrainProbe.centerY);
    this.latestSlopeDeg = Math.round(terrainProbe.slopeDegrees);
    if (this.ragdoll.jumpTimer > 0) this.ragdoll.jumpTimer = Math.max(0, this.ragdoll.jumpTimer - dt);
    if (this.ragdoll.slipOffTimer > 0) this.ragdoll.slipOffTimer = Math.max(0, this.ragdoll.slipOffTimer - dt);
    if (this.ragdoll.stumbleTimer > 0) this.ragdoll.stumbleTimer = Math.max(0, this.ragdoll.stumbleTimer - dt);

    this.ragdoll.wasGrounded = this.ragdoll.grounded;
    const distToGround = this.ragdoll.pelvis.pos.y - terrainProbe.centerY;
    let groundThreshold = terrainProbe.slopeGrade < -0.06 || terrainProbe.isStairDescent ? 1.32 : 1.15;
    if (this.ragdoll.airFlailIntensity > 0.25) {
      groundThreshold = Math.min(groundThreshold, 0.98);
    }
    const clearingSlipLedge =
      this.ragdoll.slipOffTimer > 0 && Math.abs(terrainProbe.centerY - this.ragdoll.slipStartGroundY) < 0.25;
    this.ragdoll.grounded =
      !this.ragdoll.ragdollMode &&
      (this.gait.mantle.active ||
        this.gait.wallClimb.active ||
        this.gait.vault.active ||
        this.gait.roll.active ||
        this.gait.ledgeHang.active ||
        this.gait.sit.phase !== 'none' ||
        this.gait.heavyLift.active ||
        (this.ragdoll.jumpTimer <= 0 &&
          !clearingSlipLedge &&
          ((terrainProbe.centerY > -9 && distToGround < groundThreshold) ||
            this.gait.hasRaisedStepSupport(this.world, this.ragdoll.lFoot.pos, this.ragdoll.rFoot.pos))));

    if (!this.ragdoll.grounded && !this.ragdoll.ragdollMode) {
      this.ragdoll.minVelY = Math.min(this.ragdoll.minVelY, this.ragdoll.pelvis.vel.y);
      this.ragdoll.airTime += dt;
      const highFall =
        (!this.ragdoll.isJumpAirborne && this.ragdoll.airTime > 0.14 && this.ragdoll.pelvis.vel.y < -2.8) ||
        (this.ragdoll.airTime > 0.42 && this.ragdoll.pelvis.vel.y < -9.8);
      if (this.ragdoll.hitStun > 0.15 || highFall) {
        this.ragdoll.airFlailIntensity = Math.min(1.0, this.ragdoll.airFlailIntensity + dt * 5.0);
      }
    }

    // Height-tiered fall resolution (gravity=18):
    // 1) Low/Medium (<2.85m, impact <10.2 m/s): stand/absorb with Euphoria stumble recovery
    // 2) Larger drops (2.9-5.3m, 10.2 <= impact < 14.0, or fast forward drops): landing roll dissipating impact energy
    // 3) Very large drops (5.4m+, impact >= 14.0 / effective >= 15.2, or inverted crash): natural GTA ragdoll
    if (this.ragdoll.grounded && !this.ragdoll.wasGrounded && !this.gait.mantle.active && !this.gait.wallClimb.active && !this.gait.roll.active) {
      const impactSpeed = Math.max(0, -this.ragdoll.minVelY);
      const preImpactFlail = this.ragdoll.airFlailIntensity;
      const horizImpact = Math.hypot(this.ragdoll.pelvis.vel.x, this.ragdoll.pelvis.vel.z);
      const torsoUpright = THREE.MathUtils.clamp(
        (this.ragdoll.chest.pos.y - this.ragdoll.pelvis.pos.y) / Math.max(0.15, this.ragdoll.anthropometry.spineLen),
        -1,
        1
      );
      const bodyTiltPenalty = (1 - Math.max(0, torsoUpright)) * 4.5;
      const carryImpactBonus = this.carriedCrate ? this.carryLoad.loadRatio * 0.65 : 0;
      const effectiveImpact = impactSpeed + preImpactFlail * 1.1 + bodyTiltPenalty + carryImpactBonus;

      const veryHighDrop = effectiveImpact >= 15.2 || impactSpeed >= 14.0;
      const extremeCrashTilt = torsoUpright < 0.48 && impactSpeed >= 6.0;
      const extremeKnockbackSlam =
        this.ragdoll.hitStun > 0.30 && (impactSpeed >= 9.0 || (horizImpact >= 4.5 && torsoUpright < 0.75));
      const triggerImpactRagdoll = veryHighDrop || extremeCrashTilt || extremeKnockbackSlam;

      const triggerRoll =
        !triggerImpactRagdoll &&
        this.gait.roll.cooldown <= 0 &&
        !this.carriedCrate &&
        !this.pullCrate &&
        torsoUpright >= 0.45 &&
        (impactSpeed >= 10.2 || (impactSpeed >= 8.2 && horizImpact >= 2.2));

      if (triggerImpactRagdoll) {
        this.ragdoll.registerImpact(effectiveImpact);
        this.ragdoll.ragdollMode = true;
        this.ragdoll.grounded = false;
        this.ragdoll.autoRecoverEligible = true;
        this.ragdoll.autoRecoverTimer = 0;
        this.ragdoll.landingTier = 0;
        this.ragdoll.landingTimer = 0;
        this.ragdoll.landingDuration = 0;
        this.ragdoll.landingSquash = 0;

        let tx = this.ragdoll.pelvis.vel.x;
        let tz = this.ragdoll.pelvis.vel.z;
        const tLen = Math.hypot(tx, tz);
        if (tLen > 0.15) {
          tx /= tLen;
          tz /= tLen;
        } else if (this.ragdoll.slipDir.lengthSq() > 0.1) {
          tx = this.ragdoll.slipDir.x;
          tz = this.ragdoll.slipDir.z;
        } else {
          tx = anchors.fwd.x;
          tz = anchors.fwd.z;
        }
        const tumbleAmp = Math.min(2.6, 0.9 + impactSpeed * 0.16);
        this.ragdoll.chest.vel.x += tx * tumbleAmp;
        this.ragdoll.chest.vel.z += tz * tumbleAmp;
        this.ragdoll.head.vel.x += tx * tumbleAmp * 1.15;
        this.ragdoll.head.vel.z += tz * tumbleAmp * 1.15;

        this.camShakeTrauma = Math.max(this.camShakeTrauma, Math.min(0.42, 0.16 + impactSpeed * 0.025));
        this.audio.playImpact(Math.min(2.2, Math.max(0.75, impactSpeed * 0.25)));
      } else if (triggerRoll) {
        if (horizImpact > 0.45) {
          _v1.set(this.ragdoll.pelvis.vel.x / horizImpact, 0, this.ragdoll.pelvis.vel.z / horizImpact);
        } else if (moveMag > 0.1) {
          _v1.copy(_moveDir);
        } else {
          _v1.copy(anchors.fwd);
        }
        const floorRef = terrainProbe.centerY > -9 ? terrainProbe.centerY : this.ragdoll.groundY;
        this.rollExitTime = 0;
        this.gait.startRoll(this.ragdoll.pelvis.pos, _v1, floorRef, impactSpeed, horizImpact);
        this.ragdoll.landingTier = 0;
        this.ragdoll.landingTimer = 0;
        this.ragdoll.landingDuration = 0;
        this.ragdoll.landingSquash = 0;
        this.ragdoll.stumbleTimer = 0;
        this.ragdoll.landingBalanceTimer = 0;
        this.camShakeTrauma = Math.max(this.camShakeTrauma, 0.14);
        this.audio.playImpact(0.85);
      } else {
        let profile = classifyLandingImpact(impactSpeed);
        if (preImpactFlail > 0.35 && profile.tier < 2) {
          profile = classifyLandingImpact(4.6);
        }
        if (this.params.stumbleEnabled && (preImpactFlail > 0.35 || horizImpact > 1.5 || impactSpeed >= 3.2)) {
          this.ragdoll.stumbleTimer = Math.max(
            this.ragdoll.stumbleTimer,
            preImpactFlail > 0.45 || horizImpact > 1.8 ? 0.62 : 0.38
          );
        }
        if (profile.tier > 0) {
          this.ragdoll.landingTier = profile.tier;
          this.ragdoll.landingTimer = 0;
          this.ragdoll.landingDuration = profile.duration;
          this.ragdoll.landingImpactVel = impactSpeed;
          this.ragdoll.landingSquash = Math.max(this.ragdoll.landingSquash, profile.squash);

          const footDiff = this.ragdoll.rFoot.pos.y - this.ragdoll.lFoot.pos.y;
          if (Math.abs(footDiff) > 0.035) {
            this.ragdoll.landingSide = footDiff > 0 ? -1 : 1;
          } else {
            const lFwd = _v1.copy(this.ragdoll.lFoot.pos).sub(this.ragdoll.pelvis.pos).dot(anchors.fwd);
            const rFwd = _v2.copy(this.ragdoll.rFoot.pos).sub(this.ragdoll.pelvis.pos).dot(anchors.fwd);
            this.ragdoll.landingSide = Math.abs(lFwd - rFwd) > 0.04 ? (lFwd > rFwd ? -1 : 1) : 0;
          }
          this.ragdoll.landingBalanceTimer = profile.tier === 1 ? 0.20 : profile.tier === 2 ? 0.42 : 0.65;

          const vertKeep = profile.tier === 3 ? 0.36 : profile.tier === 2 ? 0.45 : 0.55;
          this.ragdoll.pelvis.vel.y *= vertKeep;
          const torsoDrop = profile.tier === 3 ? 0.24 : profile.tier === 2 ? 0.26 : 0.20;
          this.ragdoll.chest.vel.y = this.ragdoll.pelvis.vel.y - impactSpeed * torsoDrop;
          this.ragdoll.head.vel.y = this.ragdoll.pelvis.vel.y - impactSpeed * (torsoDrop + 0.04);
          this.ragdoll.lHand.vel.y -= impactSpeed * 0.16;
          this.ragdoll.rHand.vel.y -= impactSpeed * 0.16;

          if (this.ragdoll.landingSide !== 0) {
            this.ragdoll.chest.vel.addScaledVector(anchors.right, this.ragdoll.landingSide * impactSpeed * 0.12);
          }
          if (profile.tier === 2) {
            this.camShakeTrauma = Math.max(this.camShakeTrauma, 0.12);
          } else if (profile.tier === 3) {
            this.camShakeTrauma = Math.max(this.camShakeTrauma, Math.min(0.32, impactSpeed * 0.036));
            if (this.params.stumbleEnabled && impactSpeed >= 9.0) {
              this.ragdoll.stumbleTimer = Math.max(this.ragdoll.stumbleTimer, 0.42);
            }
          }
          this.audio.playImpact(Math.min(2.2, impactSpeed * 0.25));
          this.gait.left.plantedPos.copy(this.ragdoll.lFoot.pos);
          this.gait.right.plantedPos.copy(this.ragdoll.rFoot.pos);
        }
      }

      this.ragdoll.minVelY = 0;
      this.ragdoll.airTime = 0;
      this.ragdoll.airFlailIntensity = 0;
      this.ragdoll.isJumpAirborne = false;
      this.ragdoll.slipOffTimer = 0;
    } else if (this.ragdoll.grounded) {
      this.ragdoll.airTime = 0;
      this.ragdoll.airFlailIntensity = 0;
      this.ragdoll.isJumpAirborne = false;
    }

    let landingProgress = 0;
    let landingSpeedScale = 1.0;
    if (this.ragdoll.landingTier > 0 && this.ragdoll.landingDuration > 0) {
      this.ragdoll.landingTimer += dt;
      landingProgress = Math.min(1, this.ragdoll.landingTimer / this.ragdoll.landingDuration);
      const prof = classifyLandingImpact(this.ragdoll.landingImpactVel);
      landingSpeedScale = THREE.MathUtils.lerp(prof.speedScale, 1.0, Math.min(1, landingProgress * 1.15));
      if (this.ragdoll.landingTimer >= this.ragdoll.landingDuration) {
        this.ragdoll.landingTier = 0;
        this.ragdoll.landingTimer = 0;
        this.ragdoll.landingDuration = 0;
        this.ragdoll.landingSquash = 0;
        landingProgress = 0;
      }
    } else {
      this.ragdoll.landingSquash *= Math.max(0, 1 - 7.5 * dt);
    }

    if (this.ragdoll.landingBalanceTimer > 0) {
      this.ragdoll.landingBalanceTimer = Math.max(0, this.ragdoll.landingBalanceTimer - dt);
    } else {
      this.ragdoll.landingSide = 0;
    }

    // Jump trigger (supports climbing wall jump, wall_slide kick-off, ledge_hang release, and sit stand-up)
    if (this.input.jumpQueued && !this.ragdoll.ragdollMode && this.gait.wallClimb.active) {
      const pushX = this.gait.wallClimb.wallNormal.x;
      const pushZ = this.gait.wallClimb.wallNormal.z;
      this.gait.cancelWallClimb(0.45);
      this.ragdoll.jumpTimer = 0.26;
      this.ragdoll.isJumpAirborne = true;
      this.ragdoll.stumbleTimer = 0;
      this.ragdoll.slipOffTimer = 0;
      this.ragdoll.airTime = 0;
      this.ragdoll.airFlailIntensity = 0;
      this.ragdoll.slipDir.set(0, 0, 0);
      this.ragdoll.grounded = false;
      this.ragdoll.minVelY = 0;
      this.ragdoll.landingTier = 0;
      this.ragdoll.landingTimer = 0;
      this.ragdoll.landingDuration = 0;
      this.ragdoll.landingSquash = 0;
      for (const n of this.ragdoll.allNodes) {
        n.vel.x = pushX * 3.0;
        n.vel.z = pushZ * 3.0;
        n.vel.y = 6.2;
      }
      this.audio.playJump();
    } else if (this.input.jumpQueued && !this.ragdoll.ragdollMode && this.gait.wallSlideActive) {
      const pushX = this.gait.wallSlideNormal.x;
      const pushZ = this.gait.wallSlideNormal.z;
      this.gait.wallSlideActive = false;
      this.ragdoll.jumpTimer = 0.26;
      this.ragdoll.isJumpAirborne = true;
      this.ragdoll.stumbleTimer = 0;
      this.ragdoll.airTime = 0;
      this.ragdoll.airFlailIntensity = 0;
      this.ragdoll.grounded = false;
      this.ragdoll.minVelY = 0;
      for (const n of this.ragdoll.allNodes) {
        n.vel.x = pushX * 4.2;
        n.vel.z = pushZ * 4.2;
        n.vel.y = 7.6;
      }
      this.audio.playJump();
    } else if (this.input.jumpQueued && !this.ragdoll.ragdollMode && this.gait.ledgeHang.active) {
      const pushX = this.gait.ledgeHang.wallNormal.x;
      const pushZ = this.gait.ledgeHang.wallNormal.z;
      this.gait.releaseLedgeHang(0.48);
      this.ragdoll.jumpTimer = 0.24;
      this.ragdoll.isJumpAirborne = true;
      this.ragdoll.grounded = false;
      this.ragdoll.airTime = 0;
      this.ragdoll.minVelY = 0;
      for (const n of this.ragdoll.allNodes) {
        n.vel.x = pushX * 2.4;
        n.vel.z = pushZ * 2.4;
        n.vel.y = 6.5;
      }
      this.audio.playJump();
    } else if (this.input.jumpQueued && !this.ragdoll.ragdollMode && (this.gait.sit.phase === 'seated' || this.gait.sit.phase === 'sitting_down')) {
      this.toggleSit();
    } else if (
      this.input.jumpQueued &&
      !this.ragdoll.ragdollMode &&
      this.ragdoll.grounded &&
      !this.gait.mantle.active &&
      !this.gait.vault.active &&
      !this.gait.heavyLift.active &&
      this.gait.crouchDepth < 0.08 &&
      !this.gait.crawl.isCrawling &&
      !passage.active &&
      !(this.carriedCrate && this.carriedCrate.massKg >= 24)
    ) {
      const carryJumpScale = this.carriedCrate ? 14.1 / (14.1 + (this.carriedCrate.massKg / 5) * 1.35) : 1.0;
      const jumpVel = 9.3 * carryJumpScale;
      this.ragdoll.jumpTimer = 0.26;
      this.ragdoll.isJumpAirborne = true;
      this.ragdoll.stumbleTimer = 0;
      this.ragdoll.slipOffTimer = 0;
      this.ragdoll.airTime = 0;
      this.ragdoll.airFlailIntensity = 0;
      this.ragdoll.slipDir.set(0, 0, 0);
      this.ragdoll.grounded = false;
      this.ragdoll.minVelY = 0;
      this.ragdoll.landingTier = 0;
      this.ragdoll.landingTimer = 0;
      this.ragdoll.landingDuration = 0;
      this.ragdoll.landingSquash = 0;
      for (const n of this.ragdoll.allNodes) {
        n.vel.y = Math.max(n.vel.y, jumpVel);
      }
      if (!this.carriedCrate) {
        this.ragdoll.lHand.vel.y += 1.8;
        this.ragdoll.rHand.vel.y += 1.8;
      }
      this.gait.left.isSwing = false;
      this.gait.right.isSwing = false;
      this.audio.playJump();
    }
    this.input.jumpQueued = false;

    let climbLat = inX;
    if (this.gait.wallClimb.active) {
      const wn = this.gait.wallClimb.wallNormal;
      _v2.set(-wn.z, 0, wn.x);
      const vLen = _v2.length();
      if (vLen > 1e-4) _v2.divideScalar(vLen);
      const rightAlign = _camRight.dot(_v2);
      climbLat = inX * (rightAlign >= 0 ? 1 : -1);
    }

    if (!this.ragdoll.grounded || this.ragdoll.ragdollMode) this.rollExitTime = 0;
    const wasRolling = this.gait.roll.active;
    const gaitOut = this.gait.update(
      dt,
      this.world,
      this.params,
      this.ragdoll.pelvis.pos,
      this.ragdoll.pelvis.vel,
      anchors.lHip,
      anchors.rHip,
      anchors.lShoulder,
      anchors.rShoulder,
      anchors.fwd,
      anchors.right,
      _moveDir,
      moveMag,
      turnRate,
      this.ragdoll.grounded,
      this.ragdoll.hitStun,
      this.ragdoll.landingSquash,
      this.ragdoll.landingSide,
      this.ragdoll.landingBalanceTimer,
      this.ragdoll.ragdollMode,
      this.ragdoll.getUpBlend,
      this.elapsedSimTime,
      this.ragdoll.landingTier,
      landingProgress,
      this.ragdoll.airTime,
      this.ragdoll.airFlailIntensity,
      this.ragdoll.slipDir,
      this.ragdoll.stumbleTimer,
      -inZ,
      climbLat,
      this.carryLoad,
      this.ragdoll.lFoot.pos,
      this.ragdoll.rFoot.pos
    );

    if (
      gaitOut.stumbleShouldCollapse &&
      !this.ragdoll.ragdollMode &&
      !gaitOut.mantleActive &&
      !gaitOut.climbActive &&
      !gaitOut.traversalOverrideActive
    ) {
      const hSpd = Math.hypot(this.ragdoll.pelvis.vel.x, this.ragdoll.pelvis.vel.z);
      if (this.carriedCrate) this.dropCarriedCrate(true);
      this.ragdoll.ragdollMode = true;
      this.ragdoll.grounded = false;
      this.ragdoll.autoRecoverEligible = true;
      this.ragdoll.autoRecoverTimer = 0;
      this.ragdoll.registerImpact(hSpd + 3.0);
      this.camShakeTrauma = Math.min(0.42, this.camShakeTrauma + 0.12);
    }

    if (this.gait.jumpLedgeLaunchRequested && !this.ragdoll.ragdollMode && this.ragdoll.grounded) {
      this.ragdoll.jumpTimer = 0.28;
      this.ragdoll.isJumpAirborne = true;
      this.ragdoll.grounded = false;
      this.ragdoll.minVelY = 0;
      for (const n of this.ragdoll.allNodes) {
        n.vel.y = Math.max(n.vel.y, 7.2);
        n.vel.x += _moveDir.x * 2.2;
        n.vel.z += _moveDir.z * 2.2;
      }
      this.gait.left.isSwing = false;
      this.gait.right.isSwing = false;
      this.audio.playJump();
    }

    // Off-edge loss-of-support triggers active airborne slip & Euphoria balance-flail (NEVER mid-air ragdoll!)
    if (
      !this.ragdoll.ragdollMode &&
      !gaitOut.mantleActive &&
      !gaitOut.climbActive &&
      !gaitOut.traversalOverrideActive &&
      gaitOut.edgeInstability >= 1.0 &&
      this.ragdoll.slipOffTimer <= 0 &&
      this.ragdoll.airFlailIntensity < 0.85
    ) {
      this.ragdoll.slipOffTimer = 0.28;
      this.ragdoll.slipStartGroundY = this.ragdoll.groundY;
      this.ragdoll.grounded = false;
      this.ragdoll.isJumpAirborne = false;
      this.ragdoll.airTime = 0;
      this.ragdoll.minVelY = Math.min(0, this.ragdoll.pelvis.vel.y);
      this.ragdoll.airFlailIntensity = 1.0;
      this.ragdoll.slipDir.copy(gaitOut.unsupportedFallDir);
      this.ragdoll.landingTier = 0;
      this.ragdoll.landingTimer = 0;
      this.ragdoll.landingDuration = 0;
      this.ragdoll.landingSquash = 0;

      const fx = gaitOut.unsupportedFallDir.x;
      const fz = gaitOut.unsupportedFallDir.z;
      this.ragdoll.pelvis.vel.x += fx * 2.05;
      this.ragdoll.pelvis.vel.z += fz * 2.05;
      this.ragdoll.pelvis.vel.y -= 1.15;
      this.ragdoll.chest.vel.x += fx * 2.25;
      this.ragdoll.chest.vel.z += fz * 2.25;
      this.ragdoll.head.vel.x += fx * 2.35;
      this.ragdoll.head.vel.z += fz * 2.35;
      this.camShakeTrauma = Math.max(this.camShakeTrauma, 0.08);
      this.audio.playStep(0.95, 'wood');
      this.latestState = 'airborne';
    } else {
      this.latestState = gaitOut.locomotionState;
    }

    // Recovery remains in physical ragdoll until the staged rise completes.
    if (this.ragdoll.ragdollMode && this.ragdoll.autoRecoverEligible && this.ragdoll.recoveryPhase === 0) {
      const settled = this.ragdoll.pelvis.vel.lengthSq() < 0.70 && this.ragdoll.chest.vel.lengthSq() < 1.2;
      this.ragdoll.autoRecoverTimer = settled ? this.ragdoll.autoRecoverTimer + dt : 0;
      if (this.ragdoll.autoRecoverTimer >= 0.65) this.ragdoll.beginRecovery(this.world);
    }
    if (this.ragdoll.recoveryPhase > 0) this.latestState = 'getup';

    for (const ev of gaitOut.stepEvents) {
      this.audio.playStep(ev.strength, ev.surfaceType);
    }

    if (!this.ragdoll.ragdollMode) {
      // Slow before overhead contact; stop at openings below supported prone range.
      const crouchSpeed = this.gait.ceilingBlocked ? 0 : 1 - Math.min(0.65, this.gait.crouchDepth * 1.1);
      targetSpeed *= crouchSpeed;

      // Biomechanical crawl speed cap (hands-and-knees vs belly commando crawl)
      const cb = this.gait.crawl.crawlBlend;
      if (cb > 0.05) {
        const proneW = this.gait.crawl.proneBlend / Math.max(1e-4, cb);
        const kneelCap = (isSprinting ? 1.85 : 1.35) * characterScale * moveMag;
        const proneCap = (isSprinting ? 1.15 : 0.85) * characterScale * moveMag;
        const crawlCap = THREE.MathUtils.lerp(kneelCap, proneCap, proneW);
        targetSpeed = THREE.MathUtils.lerp(targetSpeed, Math.min(targetSpeed, crawlCap), cb);
      }

      // Pause/slow forward surge briefly while head/chest drops beneath an upcoming low lintel when crouched
      if (this.gait.crawl.crouchRequested || this.gait.crawl.isCrawling) {
        const aheadClear = this.gait.aheadClearance;
        if (Number.isFinite(aheadClear) && aheadClear < 1.56 * characterScale && moveMag > 0.05) {
          const floorRef = Math.max(-5, terrainProbe.centerY);
          const bodyTop = Math.max(this.ragdoll.head.pos.y + this.ragdoll.head.r, this.ragdoll.chest.pos.y + this.ragdoll.chest.r);
          if (bodyTop > floorRef + aheadClear - 0.02) {
            targetSpeed *= 0.14;
          }
        }
      }

      if (!passage.active && !gaitOut.mantleActive && !gaitOut.climbActive && !gaitOut.traversalOverrideActive && !this.gait.crawl.isCrawling && this.ragdoll.grounded) {
        const obstacle = this.gait.obstacles.action;
        if (gaitOut.stepApproachBlocked) {
          // Do not let legacy foot placement climb the gap the adaptive
          // traversal policy refused. A run-up or normal jump is still possible.
          targetSpeed = 0;
        } else if (
          obstacle === 'blocked' &&
          gaitOut.stepUpSpeedCap === undefined &&
          !terrainProbe.isStairAscent &&
          terrainProbe.aheadNormalY > 0.985 &&
          !(this.gait.adaptiveProbe.found && this.gait.adaptiveProbe.decision.reachable)
        ) {
          targetSpeed = 0;
        } else if (obstacle === 'step-over') {
          targetSpeed = Math.min(targetSpeed, 1.55 * characterScale * moveMag);
        } else if (obstacle === 'step-up') {
          targetSpeed = Math.min(targetSpeed, 1.8 * characterScale * moveMag);
        }
      }
      if (gaitOut.stepUpSpeedCap !== undefined) targetSpeed = Math.min(targetSpeed, gaitOut.stepUpSpeedCap);
      const pushPulse = 1.0 + 0.055 * Math.cos(this.gait.cycle * Math.PI * 4) * this.gait.strideWeight;
      const poweredGround = pivotEligible && !terrainProbe.isSlope && moveMag > 0.08;
      const driveYaw = poweredGround
        ? groundDriveYaw(this.ragdoll.facingYaw, Math.atan2(_moveDir.x, _moveDir.z)) : 0;
      const driveX = poweredGround ? Math.sin(driveYaw) : _moveDir.x;
      const driveZ = poweredGround ? Math.cos(driveYaw) : _moveDir.z;
      let desiredVx = pivotFrame.active
        ? pivotFrame.desiredVx
        : driveX * targetSpeed * pushPulse * landingSpeedScale * driveScale;
      let desiredVz = pivotFrame.active
        ? pivotFrame.desiredVz
        : driveZ * targetSpeed * pushPulse * landingSpeedScale * driveScale;

      if (gaitOut.traversalOverrideActive) {
        desiredVx = 0;
        desiredVz = 0;
      } else if (this.rollExitTime > 0) {
        const roll = this.gait.roll;
        const deliberatelyTurning = moveMag > 0.08 && _moveDir.dot(roll.dir) < 0.8;
        if (!this.ragdoll.grounded || this.ragdoll.hitStun > 0.05 || deliberatelyTurning || pivotFrame.active ||
            !canAdvanceLandingRoll(this.world, this.ragdoll.pelvis.pos, roll.dir,
              terrainProbe.centerY, 0.16 * characterScale, characterScale, true)) {
          this.rollExitTime = 0;
        } else {
          this.rollExitTime = Math.max(0, this.rollExitTime - dt);
          const carrySpeed = roll.exitSpeed * THREE.MathUtils.smoothstep(this.rollExitTime, 0, 0.27);
          const alreadyForward = desiredVx * roll.dir.x + desiredVz * roll.dir.z;
          const extraForward = Math.max(0, carrySpeed - alreadyForward);
          desiredVx += roll.dir.x * extraForward;
          desiredVz += roll.dir.z * extraForward;
        }
      }

      if (this.gait.wallSlideActive && !this.ragdoll.ragdollMode) {
        for (const n of this.ragdoll.allNodes) {
          if (n.vel.y < -2.1) n.vel.y = -2.1;
        }
        const intoWall = this.ragdoll.pelvis.vel.x * this.gait.wallSlideNormal.x + this.ragdoll.pelvis.vel.z * this.gait.wallSlideNormal.z;
        if (intoWall > 0.2) {
          this.ragdoll.pelvis.vel.addScaledVector(this.gait.wallSlideNormal, -intoWall * 0.5);
        }
      }

      if (passage.active) {
        const centerSpeed = THREE.MathUtils.clamp(passage.centerError*5,-0.35,0.35);
        desiredVx += passage.normal.x*centerSpeed;
        desiredVz += passage.normal.z*centerSpeed;
      }
      // Biomechanical hand wall push-off: cancel into-wall crush at arm's reach and push back cleanly if compressed
      const settlingBlockedRoll = this.gait.roll.cooldown > 0 && this.gait.roll.exitSpeed === 0 && moveMag <= 0.08;
      if (!settlingBlockedRoll && !gaitOut.mantleActive && !gaitOut.climbActive && !gaitOut.traversalOverrideActive && gaitOut.wallPushStrength > 0.02 && !this.pullCrate && gaitOut.locomotionState !== 'push') {
        const pushNx = gaitOut.wallPushDir.x;
        const pushNz = gaitOut.wallPushDir.z;
        const intoWall = desiredVx * pushNx + desiredVz * pushNz;
        if (intoWall < 0) {
          const braceWeight = Math.min(1, gaitOut.wallPushStrength * 4.5);
          desiredVx -= pushNx * intoWall * braceWeight;
          desiredVz -= pushNz * intoWall * braceWeight;
        }
        const pushExcess = Math.max(0, gaitOut.wallPushStrength - 0.34) / 0.66;
        const pushSpeed = pushExcess * 1.25;
        desiredVx += pushNx * pushSpeed;
        desiredVz += pushNz * pushSpeed;
      }

      // Euphoria hand-brace arrest: when stumbling into a wall/crate, reaching hand cushions inward chest velocity
      if (gaitOut.braceArrestStrength && gaitOut.braceArrestStrength > 0.08 && gaitOut.braceArrestNormal) {
        const bn = gaitOut.braceArrestNormal;
        const intoWallChest = this.ragdoll.chest.vel.x * bn.x + this.ragdoll.chest.vel.z * bn.z;
        if (intoWallChest < -0.15) {
          const damp = Math.min(1, gaitOut.braceArrestStrength * 11 * dt);
          this.ragdoll.chest.vel.addScaledVector(bn, -intoWallChest * damp * 0.72);
          this.ragdoll.pelvis.vel.addScaledVector(bn, -intoWallChest * damp * 0.38);
        }
      }

      if (!passage.active) {
        this.ragdoll.applyBodyIK(dt, gaitOut, this.gait.left.targetPos, this.gait.right.targetPos,
          this.gait.left.locked && !this.gait.left.isSwing && this.gait.left.isSupported,
          this.gait.right.locked && !this.gait.right.isSwing && this.gait.right.isSupported,
          useMobileQuality(this.params.quality, this.isMobileDevice) ? 2 : 4);
      }

      // Apply reactive upper-body impact deflection without overriding climbing/sitting/crawl
      const reactiveAllowed =
        !gaitOut.mantleActive &&
        !gaitOut.climbActive &&
        !gaitOut.ladderActive &&
        !gaitOut.ropeActive &&
        !gaitOut.traversalOverrideActive &&
        !passage.active &&
        this.gait.sit.phase === 'none' &&
        this.gait.crawl.crawlBlend < 0.2;
      if (reactiveAllowed) {
        gaitOut.chestOffset.add(this.reactiveImpact.chestOffset);
        gaitOut.headOffset.add(this.reactiveImpact.headOffset);
      }
      const effectiveShoulderTwist = reactiveAllowed
        ? THREE.MathUtils.clamp(this.gait.shoulderTwist + this.reactiveImpact.twistAngle, -0.85, 0.85)
        : this.gait.shoulderTwist;

      this.ragdoll.applyActiveLocomotionForces(
        dt,
        this.params.gravity,
        this.params.stiffness,
        desiredVx,
        desiredVz,
        gaitOut,
        this.gait.left.targetPos,
        this.gait.left.footVel,
        this.gait.left.kneeTarget,
        this.gait.left.kneeVel,
        this.gait.right.targetPos,
        this.gait.right.footVel,
        this.gait.right.kneeTarget,
        this.gait.right.kneeVel,
        this.gait.left.locked && !this.gait.left.isSwing && this.gait.left.isSupported && this.gait.left.supportGroundY > -9,
        this.gait.right.locked && !this.gait.right.isSwing && this.gait.right.isSupported && this.gait.right.supportGroundY > -9,
        this.carryLoad
      );

      const preChestVx = this.ragdoll.chest.vel.x;
      const preChestVz = this.ragdoll.chest.vel.z;
      const preChestSpeed = Math.hypot(preChestVx, preChestVz);

      const wasRecovering = this.ragdoll.recoveryPhase > 0;
      this.ragdoll.integrateAndSolve(
        dt,
        this.params.gravity,
        this.world,
        this.gait.pelvisTwist,
        effectiveShoulderTwist,
        this.gait.pelvicList,
        nowMs,
        (intensity) => this.audio.playImpact(intensity),
        this.gait.left.isSwing || gaitOut.mantleActive || gaitOut.climbActive || !!gaitOut.traversalFreeFeet,
        this.gait.right.isSwing || gaitOut.mantleActive || gaitOut.climbActive || !!gaitOut.traversalFreeFeet
      );

      // Running shoulder/chest bump against walls & obstacles -> reactive torso recoil + stabilization step
      if (
        reactiveAllowed &&
        this.ragdoll.grounded &&
        !this.pullCrate &&
        gaitOut.locomotionState !== 'push' &&
        preChestSpeed > 2.25 &&
        this.reactiveImpact.wallBumpCooldown <= 0
      ) {
        _v1.set(preChestVx / preChestSpeed, 0, preChestVz / preChestSpeed);
        const wallHit = this.world.raycast(
          this.ragdoll.chest.pos,
          _v1,
          this.ragdoll.chest.r + 0.18,
          _wallRayHit
        );
        if (wallHit && wallHit.normal.y < 0.35 && wallHit.collider.dynamicCrateId === undefined) {
          const intoSpeed = -(preChestVx * wallHit.normal.x + preChestVz * wallHit.normal.z);
          if (intoSpeed > 1.95) {
            const sideDot = -(wallHit.normal.x * anchors.right.x + wallHit.normal.z * anchors.right.z);
            this.reactiveImpact.applyImpact(wallHit.normal.x, 0.14, wallHit.normal.z, intoSpeed * 1.15, sideDot, false);
            this.reactiveImpact.wallBumpCooldown = 0.50;
            this.ragdoll.registerLimbImpact('torso', intoSpeed * 1.2);
            this.ragdoll.registerLimbImpact(sideDot >= 0 ? 'rArm' : 'lArm', intoSpeed * 1.35);
            this.gait.limbReflexes.triggerHitReflex(sideDot >= 0 ? 'rArm' : 'lArm', sideDot, intoSpeed * 1.25);
            this.ragdoll.pelvis.vel.addScaledVector(wallHit.normal, 1.25);
            this.ragdoll.chest.vel.addScaledVector(wallHit.normal, 1.65);
            if (this.params.stumbleEnabled) {
              this.ragdoll.stumbleTimer = Math.max(this.ragdoll.stumbleTimer, 0.44);
              this.gait.stumbleRecovery.trigger(
                wallHit.normal.x,
                wallHit.normal.z,
                THREE.MathUtils.clamp(intoSpeed / 5.5, 0.42, 0.90),
                this.ragdoll.pelvis.pos,
                this.ragdoll.lFoot.pos,
                this.ragdoll.rFoot.pos,
                this.world,
                this.params.gravity,
                this.ragdoll.pelvis.vel,
                anchors.right,
                characterScale
              );
            }
            this.camShakeTrauma = Math.min(0.35, this.camShakeTrauma + 0.06);
            this.audio.playImpact(0.45);
          }
        }
      }

      if (wasRecovering && !this.ragdoll.ragdollMode) {
        this.ragdoll.grounded = true;
        this.ragdoll.airTime = 0;
        this.ragdoll.airFlailIntensity = 0;
        this.ragdoll.slipOffTimer = 0;
        this.ragdoll.isJumpAirborne = false;
        this.ragdoll.stumbleTimer = 0;
        this.gait.resetAt(this.ragdoll.lFoot.pos, this.ragdoll.rFoot.pos, this.ragdoll.lKnee.pos, this.ragdoll.rKnee.pos);
      } else if (wasRolling && !this.gait.roll.active && gaitOut.locomotionState === 'roll' && !this.ragdoll.ragdollMode) {
        this.finishLandingRoll();
      }
      this.stepDynamicProps(dt, nowMs);
      return;
    }

    const wasRecovering = this.ragdoll.recoveryPhase > 0;
    this.ragdoll.integrateAndSolve(
      dt,
      this.params.gravity,
      this.world,
      this.gait.pelvisTwist,
      this.gait.shoulderTwist,
      this.gait.pelvicList,
      nowMs,
      (intensity) => this.audio.playImpact(intensity),
      this.gait.left.isSwing || gaitOut.mantleActive || gaitOut.climbActive || !!gaitOut.traversalFreeFeet,
      this.gait.right.isSwing || gaitOut.mantleActive || gaitOut.climbActive || !!gaitOut.traversalFreeFeet
    );

    if (wasRecovering && !this.ragdoll.ragdollMode) {
      this.ragdoll.grounded = true;
      this.ragdoll.airTime = 0;
      this.ragdoll.airFlailIntensity = 0;
      this.ragdoll.slipOffTimer = 0;
      this.ragdoll.isJumpAirborne = false;
      this.ragdoll.stumbleTimer = 0;
      this.gait.resetAt(this.ragdoll.lFoot.pos, this.ragdoll.rFoot.pos, this.ragdoll.lKnee.pos, this.ragdoll.rKnee.pos);
    } else if (wasRolling && !this.gait.roll.active && gaitOut.locomotionState === 'roll' && !this.ragdoll.ragdollMode) {
      this.finishLandingRoll();
    }
    this.stepDynamicProps(dt, nowMs);
  }

  private finishLandingRoll(): void {
    const roll = this.gait.roll;
    this.ragdoll.grounded = true;
    this.ragdoll.minVelY = 0;
    this.ragdoll.airTime = 0;
    this.ragdoll.airFlailIntensity = 0;
    this.rollExitTime = roll.exitSpeed > 0 ? 0.27 : 0;
    for (const node of this.ragdoll.allNodes) {
      node.vel.set(roll.dir.x * roll.exitSpeed, 0, roll.dir.z * roll.exitSpeed);
    }
    this.gait.left.plantedPos.copy(roll.lFootSpot);
    this.gait.right.plantedPos.copy(roll.rFootSpot);
  }

  private stepDynamicProps(dt: number, nowMs: number): void {
    stepLadders(this.arena.ladders, dt);

    // Free Verlet rope simulation & collisions when not ridden
    if (!this.ropeLoco.active) {
      this.arena.rope.step(dt, this.params.gravity, this.world);
      // Light collision from character body when brushing past or leaping off
      if (this.ragdoll.ragdollMode || this.ropeLoco.cooldown > 0) {
        this.arena.rope.resolveExternalSphere(this.ragdoll.pelvis.pos, this.ragdoll.pelvis.vel, this.ragdoll.pelvis.r, 3.0, dt);
        this.arena.rope.resolveExternalSphere(this.ragdoll.chest.pos, this.ragdoll.chest.vel, this.ragdoll.chest.r, 2.8, dt);
      }
    }
    for (const b of this.arena.balls) {
      this.arena.rope.resolveExternalSphere(b.pos, b.vel, b.r, 1.5, dt);
    }

    // Sweeper obstacle
    if (this.params.sweeperEnabled) {
      this.arena.sweeperAngle += dt * 2.25;
      this.arena.sweeperGroup.rotation.y = this.arena.sweeperAngle;
      _armDir.set(Math.cos(this.arena.sweeperAngle), 0, -Math.sin(this.arena.sweeperAngle));
      const armCenter = this.arena.sweeperGroup.position;
      const rightAxis = this.ragdoll.anchors.right;

      for (const n of this.ragdoll.allNodes) {
        _v1.copy(n.pos).sub(armCenter);
        const proj = THREE.MathUtils.clamp(_v1.dot(_armDir), -2.7, 2.7);
        _closest.copy(armCenter).addScaledVector(_armDir, proj);
        _v2.copy(n.pos).sub(_closest);
        const d = _v2.length();
        const minD = n.r + 0.12;
        if (d < minD && d > 1e-5) {
          _v2.divideScalar(d);
          n.pos.addScaledVector(_v2, minD - d);
          _tangent.set(-_armDir.z, 0, _armDir.x).multiplyScalar(proj * 2.2);
          n.vel.addScaledVector(_v2, 4.4).addScaledVector(_tangent, 0.85);
          const impactSpeed = Math.hypot(4.4, proj * 2.2 * 0.85);
          const isUpperNode =
            n === this.ragdoll.chest ||
            n === this.ragdoll.head ||
            n === this.ragdoll.lElbow ||
            n === this.ragdoll.rElbow;
          if (isUpperNode || n === this.ragdoll.pelvis) {
            const sideDot = _v1.copy(n.pos).sub(this.ragdoll.chest.pos).dot(rightAxis) / 0.25;
            this.reactiveImpact.applyImpact(_v2.x, 0.12, _v2.z, impactSpeed, sideDot, n === this.ragdoll.head);
          }
          if (this.params.stumbleEnabled) this.ragdoll.stumbleTimer = Math.max(this.ragdoll.stumbleTimer, 0.56);
          if (this.params.stumbleEnabled && this.ragdoll.grounded && !this.ragdoll.ragdollMode) {
            this.gait.stumbleRecovery.trigger(
              _v2.x + _tangent.x * 0.18,
              _v2.z + _tangent.z * 0.18,
              THREE.MathUtils.clamp(impactSpeed / 7.5, 0.55, 1.0),
              this.ragdoll.pelvis.pos,
              this.ragdoll.lFoot.pos,
              this.ragdoll.rFoot.pos,
              this.world,
              this.params.gravity,
              this.ragdoll.pelvis.vel,
              rightAxis,
              this.ragdoll.anthropometry.footSoleOffset / 0.08
            );
          }
          if (n === this.ragdoll.head || impactSpeed > 6.2 || !this.ragdoll.grounded) {
            this.ragdoll.hitStun = Math.max(this.ragdoll.hitStun, 0.45);
          } else {
            this.ragdoll.hitStun = Math.max(this.ragdoll.hitStun, 0.14);
          }
          const hitRegion = this.ragdoll.registerLimbImpact(n, impactSpeed);
          const hitSideDot = _v1.copy(n.pos).sub(this.ragdoll.chest.pos).dot(rightAxis) / 0.25;
          this.gait.limbReflexes.triggerHitReflex(hitRegion, hitSideDot, impactSpeed);
          this.ragdoll.registerImpact(impactSpeed, n === this.ragdoll.head);
          this.camShakeTrauma = Math.min(0.45, this.camShakeTrauma + 0.18);
          if (nowMs - this.ragdoll.lastImpactTime > 140) {
            this.audio.playImpact(1.25);
            this.ragdoll.lastImpactTime = nowMs;
          }
        }
      }
    }

    // Crates (carried crate follows hands; pulled crate tethers cleanly in front; free crates sync colliders & support standing/stacking)
    for (let i = 0; i < this.arena.crates.length; i++) {
      const cr = this.arena.crates[i];
      if (cr === this.carriedCrate) {
        cr.collider.enabled = false;
        cr.pos.lerp(this.gait.carryHoldPos, Math.min(1, 24 * dt));
        _crateBeforeResolve.copy(cr.pos);
        if (this.world.resolveSphere(cr.pos, null, cr.half, 0.04, 0.85)) {
          _v1.copy(cr.pos).sub(_crateBeforeResolve);
          this.ragdoll.pelvis.pos.addScaledVector(_v1, 0.65);
          this.ragdoll.chest.pos.addScaledVector(_v1, 0.65);
        }
        cr.vel.copy(this.ragdoll.pelvis.vel);
        cr.quat.setFromAxisAngle(_carryAxisY, this.ragdoll.facingYaw);
        cr.mesh.position.copy(cr.pos);
        cr.mesh.quaternion.copy(cr.quat);
        this.world.updateOBBTransform(cr.collider, cr.pos, cr.quat);
        continue;
      }

      if (cr === this.pendingHeavyLiftCrate && this.gait.heavyLift.active) {
        cr.collider.enabled = false;
        cr.pos.lerp(this.gait.carryHoldPos, Math.min(1, 18 * dt));
        cr.vel.set(0, 0, 0);
        cr.quat.setFromAxisAngle(_carryAxisY, this.ragdoll.facingYaw);
        cr.mesh.position.copy(cr.pos);
        cr.mesh.quaternion.copy(cr.quat);
        this.world.updateOBBTransform(cr.collider, cr.pos, cr.quat);
        continue;
      }

      if (cr === this.pullCrate) {
        cr.collider.enabled = false;
        const charScale = this.ragdoll.anthropometry.footSoleOffset / 0.08;
        const holdDist = 0.42 * charScale + cr.half * 1.05;
        const fwd = this.ragdoll.anchors.fwd;
        const goalX = this.ragdoll.pelvis.pos.x + fwd.x * holdDist;
        const goalZ = this.ragdoll.pelvis.pos.z + fwd.z * holdDist;
        cr.vel.x = (goalX - cr.pos.x) * 14;
        cr.vel.z = (goalZ - cr.pos.z) * 14;
        cr.vel.y -= this.params.gravity * dt;
        cr.pos.addScaledVector(cr.vel, dt);
        this.world.resolveSphere(cr.pos, cr.vel, cr.half, 0.14, 0.84);
        cr.quat.setFromAxisAngle(_carryAxisY, this.ragdoll.facingYaw);
        cr.mesh.position.copy(cr.pos);
        cr.mesh.quaternion.copy(cr.quat);
        this.world.updateOBBTransform(cr.collider, cr.pos, cr.quat);
        continue;
      }

      if (this.latestState === 'push' && cr === this.nearbyCrate) {
        this.getCrateSurfaceHoriz(cr, this.ragdoll.pelvis.pos.x, this.ragdoll.pelvis.pos.z, _boxNormal);
        const pushGain = Math.max(0.24, 1.4 - cr.massKg * 0.020);
        cr.vel.x -= _boxNormal.x * pushGain * 6.8 * dt;
        cr.vel.z -= _boxNormal.z * pushGain * 6.8 * dt;
      }

      cr.vel.y -= this.params.gravity * dt;
      const crateDrag = Math.max(0, 1 - (1.2 + cr.massKg * 0.04) * dt);
      cr.vel.x *= crateDrag;
      cr.vel.z *= crateDrag;
      cr.pos.addScaledVector(cr.vel, dt);

      // Disable own collider while resolving against static world and other resting crates
      cr.collider.enabled = false;
      this.world.resolveSphere(cr.pos, cr.vel, cr.half, 0.08, 0.80);

      const mCrate = cr.massKg / 5;
      const skipHandPushback =
        (this.latestState === 'push' && cr === this.nearbyCrate) || cr === this.pullCrate;
      const crateTopY = cr.pos.y + cr.half;
      for (const n of this.ragdoll.allNodes) {
        if (skipHandPushback && (n === this.ragdoll.lHand || n === this.ragdoll.rHand)) continue;
        // Let feet stand cleanly on top of a crate without sliding it out or shoving it through the floor
        if ((n === this.ragdoll.lFoot || n === this.ragdoll.rFoot) && n.pos.y >= crateTopY - 0.04) {
          continue;
        }
        this.resolveSphereAgainstBox(n.pos, n.vel, n.r, cr, n.mass, mCrate);
      }
      cr.mesh.position.copy(cr.pos);
      cr.mesh.quaternion.copy(cr.quat);
      this.world.updateOBBTransform(cr.collider, cr.pos, cr.quat);
      cr.collider.enabled = true;
    }

    // Crate-vs-crate AABB separation with stacking static-friction damping
    for (let i = 0; i < this.arena.crates.length; i++) {
      const a = this.arena.crates[i];
      for (let j = i + 1; j < this.arena.crates.length; j++) {
        const b = this.arena.crates[j];
        if (a === this.carriedCrate || b === this.carriedCrate) continue;
        const dx = b.pos.x - a.pos.x;
        const dy = b.pos.y - a.pos.y;
        const dz = b.pos.z - a.pos.z;
        const sumHalf = a.half + b.half;
        const ox = sumHalf - Math.abs(dx);
        const oy = sumHalf - Math.abs(dy);
        const oz = sumHalf - Math.abs(dz);
        if (ox > 0 && oy > 0 && oz > 0) {
          const wA = b.massKg / (a.massKg + b.massKg);
          const wB = 1 - wA;
          if (ox <= oy && ox <= oz) {
            const sx = dx >= 0 ? 1 : -1;
            a.pos.x -= sx * ox * wA;
            b.pos.x += sx * ox * wB;
            const relV = (b.vel.x - a.vel.x) * sx;
            if (relV < 0) {
              a.vel.x += sx * relV * wA;
              b.vel.x -= sx * relV * wB;
            }
          } else if (oz <= oy) {
            const sz = dz >= 0 ? 1 : -1;
            a.pos.z -= sz * oz * wA;
            b.pos.z += sz * oz * wB;
            const relV = (b.vel.z - a.vel.z) * sz;
            if (relV < 0) {
              a.vel.z += sz * relV * wA;
              b.vel.z -= sz * relV * wB;
            }
          } else {
            const sy = dy >= 0 ? 1 : -1;
            a.pos.y -= sy * oy * wA;
            b.pos.y += sy * oy * wB;
            const relV = (b.vel.y - a.vel.y) * sy;
            if (relV < 0) {
              a.vel.y += sy * relV * wA;
              b.vel.y -= sy * relV * wB;
            }
            // Horizontal friction when one crate sits squarely on top of another
            const topCrate = sy > 0 ? b : a;
            const botCrate = sy > 0 ? a : b;
            const damp = Math.max(0, 1 - 14 * dt);
            topCrate.vel.x = botCrate.vel.x + (topCrate.vel.x - botCrate.vel.x) * damp;
            topCrate.vel.z = botCrate.vel.z + (topCrate.vel.z - botCrate.vel.z) * damp;
          }
          a.mesh.position.copy(a.pos);
          b.mesh.position.copy(b.pos);
          this.world.updateOBBTransform(a.collider, a.pos, a.quat);
          this.world.updateOBBTransform(b.collider, b.pos, b.quat);
        }
      }
    }

    // Thrown balls (collides with world, crates, feet kicks, and upper-body reactive impacts)
    const charFwd = this.ragdoll.anchors.fwd;
    const charRight = this.ragdoll.anchors.right;
    for (let i = this.arena.balls.length - 1; i >= 0; i--) {
      const b = this.arena.balls[i];
      b.life -= dt;
      if (b.life <= 0) {
        this.scene.remove(b.mesh);
        this.arena.balls.splice(i, 1);
        continue;
      }
      b.vel.y -= this.params.gravity * dt;
      b.pos.addScaledVector(b.vel, dt);

      if (this.world.resolveSphere(b.pos, b.vel, b.r, 0.55, 0.92) && b.vel.lengthSq() > 9) {
        this.audio.playImpact(0.55);
      }

      // Ball vs free crates (impulse + crate knockback)
      for (const cr of this.arena.crates) {
        if (cr === this.carriedCrate) continue;
        const preSpeed = b.vel.length();
        if (this.resolveSphereAgainstBox(b.pos, b.vel, b.r, cr, 0.45, cr.massKg / 5)) {
          if (preSpeed > 2.2) {
            this.audio.playImpact(Math.min(1.2, preSpeed * 0.14));
          }
          cr.mesh.position.copy(cr.pos);
          this.world.updateOBBTransform(cr.collider, cr.pos, cr.quat);
        }
      }

      // Ball vs character nodes
      for (const n of this.ragdoll.allNodes) {
        _v1.copy(n.pos).sub(b.pos);
        const dist = _v1.length();
        const minD = n.r + b.r;
        if (dist < minD && dist > 1e-5) {
          _v1.divideScalar(dist);
          const pen = minD - dist;
          const isFootOrShin =
            n === this.ragdoll.lFoot ||
            n === this.ragdoll.rFoot ||
            n === this.ragdoll.lKnee ||
            n === this.ragdoll.rKnee;

          if (isFootOrShin && !this.ragdoll.ragdollMode) {
            // Foot / shin kick & dribble without tripping the character
            b.pos.addScaledVector(_v1, -pen);
            const charSpeed = Math.hypot(this.ragdoll.pelvis.vel.x, this.ragdoll.pelvis.vel.z);
            const footSpeed = Math.hypot(n.vel.x, n.vel.z);
            const kickPower = Math.max(2.6, footSpeed * 1.15 + charSpeed * 0.95);
            const kickDirX = Math.abs(n.vel.x) + Math.abs(n.vel.z) > 0.35 ? n.vel.x : charFwd.x;
            const kickDirZ = Math.abs(n.vel.x) + Math.abs(n.vel.z) > 0.35 ? n.vel.z : charFwd.z;
            const kdLen = Math.hypot(kickDirX, kickDirZ);
            const kx = kdLen > 1e-4 ? kickDirX / kdLen : -_v1.x;
            const kz = kdLen > 1e-4 ? kickDirZ / kdLen : -_v1.z;
            b.vel.x = kx * kickPower - _v1.x * 1.4;
            b.vel.z = kz * kickPower - _v1.z * 1.4;
            b.vel.y = Math.max(b.vel.y, 1.5 + kickPower * 0.32);
            this.audio.playStep(Math.min(1.0, kickPower * 0.18), 'wood');
            continue;
          }

          // Use the same mass split for separation and impulse. The ball
          // rebounds instead of injecting its full speed into several joints.
          const ballMass = 0.45;
          const nodeShare = ballMass / (ballMass + n.mass);
          n.pos.addScaledVector(_v1, pen * nodeShare);
          b.pos.addScaledVector(_v1, -pen * (1 - nodeShare));
          const relV = _v2.copy(b.vel).sub(n.vel).dot(_v1);
          if (relV > 0) {
            const normalDelta = relV * 1.42;
            n.vel.addScaledVector(_v1, normalDelta * nodeShare);
            if (relV > 1.4) {
              const sideDot = _v2.copy(n.pos).sub(this.ragdoll.chest.pos).dot(charRight) / 0.25;
              this.reactiveImpact.applyImpact(
                _v1.x,
                _v1.y,
                _v1.z,
                relV,
                sideDot,
                n === this.ragdoll.head
              );
              if (this.params.stumbleEnabled) {
                this.ragdoll.stumbleTimer = Math.max(
                  this.ragdoll.stumbleTimer,
                  THREE.MathUtils.clamp(relV * 0.06, 0.34, 0.68)
                );
              }
              if (this.params.stumbleEnabled && this.ragdoll.grounded && !this.ragdoll.ragdollMode) {
                this.gait.stumbleRecovery.trigger(
                  _v1.x,
                  _v1.z,
                  THREE.MathUtils.clamp(relV / 8.0, 0.38, 0.98),
                  this.ragdoll.pelvis.pos,
                  this.ragdoll.lFoot.pos,
                  this.ragdoll.rFoot.pos,
                  this.world,
                  this.params.gravity,
                  this.ragdoll.pelvis.vel,
                  charRight,
                  this.ragdoll.anthropometry.footSoleOffset / 0.08
                );
              }
              if (relV > 1.8) {
                const hitRegion = this.ragdoll.registerLimbImpact(n, relV);
                const sideDot = _v2.copy(n.pos).sub(this.ragdoll.chest.pos).dot(charRight) / 0.25;
                this.gait.limbReflexes.triggerHitReflex(hitRegion, sideDot, relV);
                if (relV > 2.0) {
                  this.ragdoll.registerImpact(relV, n === this.ragdoll.head);
                  if (relV > 8.5 || n === this.ragdoll.head) {
                    this.ragdoll.hitStun = Math.max(this.ragdoll.hitStun, Math.min(0.75, relV * 0.065));
                  }
                  this.camShakeTrauma = Math.min(0.45, this.camShakeTrauma + relV * 0.022);
                }
              }
            }
            b.vel.addScaledVector(_v1, -normalDelta * (1 - nodeShare));
            this.audio.playImpact(Math.min(2.0, relV * 0.25));
          }
        }
      }
      b.mesh.position.copy(b.pos);
    }
  }

  private updateCamera(dt: number): void {
    const p = this.ragdoll.pelvis.pos;
    this.smoothCamTarget.x = dampValue(this.smoothCamTarget.x, p.x, 8, dt);
    this.smoothCamTarget.z = dampValue(this.smoothCamTarget.z, p.z, 8, dt);

    if (this.ragdoll.grounded && !this.gait.mantle.active && !this.gait.wallClimb.active && !this.gait.ladder.active && !this.ropeLoco.active && !this.ragdoll.ragdollMode) {
      // Decouple camera vertical follow from walk/run stride oscillation to eliminate camera jitter
      this.smoothCamFloorY = dampValue(this.smoothCamFloorY, this.ragdoll.groundY, 5.5, dt);
      let landCamDip = 0;
      if (this.ragdoll.landingTier >= 2 && this.ragdoll.landingDuration > 0) {
        const prog = Math.min(1, this.ragdoll.landingTimer / this.ragdoll.landingDuration);
        landCamDip = evaluateLandingCurve(this.ragdoll.landingTier, prog) * this.ragdoll.landingSquash * 0.28;
      }
      const stanceCamDrop =
        this.gait.crouchDepth * 0.40 +
        this.gait.crawl.kneelBlend * 0.35 +
        this.gait.crawl.proneBlend * 0.62;
      this.smoothCamTarget.y = dampValue(
        this.smoothCamTarget.y,
        this.smoothCamFloorY + 1.24 - stanceCamDrop - landCamDip,
        6.5,
        dt
      );
    } else {
      this.smoothCamFloorY = dampValue(this.smoothCamFloorY, Math.max(0, p.y - 0.90), 8, dt);
      this.smoothCamTarget.y = dampValue(this.smoothCamTarget.y, p.y + 0.35, 8, dt);
    }

    const cosP = Math.cos(this.camPitch);
    _desiredCamPos.set(
      this.smoothCamTarget.x + Math.sin(this.camYaw) * cosP * this.camDist,
      Math.max(0.35, this.smoothCamTarget.y + Math.sin(this.camPitch) * this.camDist),
      this.smoothCamTarget.z + Math.cos(this.camYaw) * cosP * this.camDist
    );

    // Wall/obstacle pull-in raycast so camera never clips inside stairs/ramps
    _camRayDir.copy(_desiredCamPos).sub(this.smoothCamTarget);
    const desiredLen = _camRayDir.length();
    if (desiredLen > 0.2) {
      _camRayDir.divideScalar(desiredLen);
      const hit = this.world.raycast(this.smoothCamTarget, _camRayDir, desiredLen, _camHit);
      if (hit && hit.dist < desiredLen && hit.dist > 0.6) {
        _desiredCamPos.copy(this.smoothCamTarget).addScaledVector(_camRayDir, Math.max(0.75, hit.dist - 0.28));
      }
    }

    this.smoothCamPos.x = dampValue(this.smoothCamPos.x, _desiredCamPos.x, 12, dt);
    this.smoothCamPos.y = dampValue(this.smoothCamPos.y, _desiredCamPos.y, 12, dt);
    this.smoothCamPos.z = dampValue(this.smoothCamPos.z, _desiredCamPos.z, 12, dt);

    this.camera.position.copy(this.smoothCamPos);
    this.camera.lookAt(this.smoothCamTarget);

    if (this.camShakeTrauma > 0.001) {
      const shake = this.camShakeTrauma * this.camShakeTrauma;
      this.camera.rotation.z += (Math.random() - 0.5) * 0.03 * shake;
      this.camera.rotation.x += (Math.random() - 0.5) * 0.02 * shake;
      this.camShakeTrauma = Math.max(0, this.camShakeTrauma - dt * 1.8);
    }
  }

  private updateShadowFrustum(): void {
    const p = this.ragdoll.pelvis.pos;
    this.dirLight.position.set(p.x + 14, p.y + 24, p.z + 16);
    this.dirLight.target.position.copy(p);
  }

  private pushTelemetry(force: boolean): void {
    if (!this.onTelemetry && !force) return;
    const speed = Math.hypot(this.ragdoll.pelvis.vel.x, this.ragdoll.pelvis.vel.z);
    const adaptiveProbe = this.gait.adaptiveProbe;
    this.onTelemetry?.({
      state: this.latestState,
      speed,
      groundHeight: this.ragdoll.groundY,
      slopeDegrees: this.latestSlopeDeg,
      fps: this.currentFps,
      ragdollActive: this.ragdoll.ragdollMode,
      sweeperEnabled: this.params.sweeperEnabled,
      crouchActive: this.gait.crawl.crouchRequested,
      carriedMassKg: this.carriedCrate?.massKg,
      pullingMassKg: this.pullCrate?.massKg,
      nearbyCrateMassKg: this.nearbyCrate?.massKg,
      nearbyCrateCanCarry: this.nearbyCrate
        ? !this.nearbyCrate.pushPullOnly && this.nearbyCrate.half <= 0.35
        : undefined,
      jumpBlocked: !!(this.carriedCrate && this.carriedCrate.massKg >= 24),
      canSit: this.canSit(),
      isSitting: this.isSitting(),
      ledgeHangActive: this.gait.ledgeHang.active,
      adaptiveInfo: adaptiveProbe.found
        ? {
            landmarkLabel: adaptiveProbe.decision.landmarkLabel,
            actionLabel: adaptiveProbe.decision.actionLabel,
            obstacleHeight: adaptiveProbe.decision.obstacleHeight,
            obstacleDepth: adaptiveProbe.decision.obstacleDepth,
            hasLandingSpace: adaptiveProbe.decision.hasLandingSpace,
            reachable: adaptiveProbe.decision.reachable,
          }
        : undefined,
    });
  }

  public dispose(): void {
    this.disposed = true;
    cancelAnimationFrame(this.frameId);
    clearTimeout(this.timerId);

    window.removeEventListener('resize', this.handleResize);
    window.removeEventListener('keydown', this.handleKeyDown, { capture: true });
    window.removeEventListener('keyup', this.handleKeyUp, { capture: true });
    window.removeEventListener('pointermove', this.handlePointerMove);
    window.removeEventListener('pointerup', this.handlePointerUp);
    window.removeEventListener('pointercancel', this.handlePointerUp);

    const canvas = this.renderer.domElement;
    canvas.removeEventListener('pointerdown', this.handlePointerDown);
    canvas.removeEventListener('lostpointercapture', this.handlePointerUp);
    window.removeEventListener('blur', this.clearInput);
    document.removeEventListener('visibilitychange', this.handleVisibility);
    canvas.removeEventListener('wheel', this.handleWheel);
    canvas.removeEventListener('webglcontextlost', this.handleContextLost);

    this.rig.dispose();
    this.arena.dispose();
    this.audio.dispose();
    this.envMap.dispose();
    this.renderer.dispose();

    if (canvas.parentElement === this.container) {
      this.container.removeChild(canvas);
    }
  }
}
