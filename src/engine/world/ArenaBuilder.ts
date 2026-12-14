import * as THREE from 'three';
import type { OBBCollider, TeleportId } from '../types';
import type { CollisionWorld } from './CollisionWorld';
import { VerletRope } from './VerletRope';
import { RopeMesh } from './RopeMesh';

export interface DynamicCrate {
  pos: THREE.Vector3;
  vel: THREE.Vector3;
  half: number;
  mesh: THREE.Mesh;
}

export interface DynamicBall {
  pos: THREE.Vector3;
  vel: THREE.Vector3;
  r: number;
  life: number;
  mesh: THREE.Mesh;
}

export interface ArenaTeleport {
  x: number;
  y: number;
  z: number;
  yaw: number;
}

export const ARENA_TELEPORTS: Record<TeleportId, ArenaTeleport> = {
  center: { x: 0, y: 0.02, z: 0, yaw: 0 },
  stairs: { x: 0, y: 0.02, z: -1.8, yaw: Math.PI },
  downstairs: { x: 0, y: 1.82, z: -10.3, yaw: 0 },
  steep: { x: 6.4, y: 0.02, z: -1.8, yaw: Math.PI },
  ramp: { x: -6.4, y: 0.02, z: -0.6, yaw: Math.PI },
  wave: { x: -6.4, y: 0.02, z: 3.4, yaw: 0 },
  bumps: { x: -0.8, y: 0.02, z: 2.2, yaw: 0 },
  beam: { x: 7.4, y: 0.72, z: 3.4, yaw: 0 },
  parkour: { x: 11.5, y: 0.02, z: -2.0, yaw: 0 },
  climb: { x: 0, y: 0.02, z: 12.2, yaw: 0 },
  rope: { x: 13.5, y: 0.02, z: -6.2, yaw: Math.PI },
  squeeze: { x: 12, y: 0.02, z: 10.0, yaw: 0 },
  ceiling: { x: -12, y: 0.02, z: 2.0, yaw: 0 },
};

function createGridTexture(maxAnisotropy: number): THREE.CanvasTexture {
  const size = 512;
  const canvas = document.createElement('canvas');
  canvas.width = size;
  canvas.height = size;
  const ctx = canvas.getContext('2d')!;

  ctx.fillStyle = '#121b2b';
  ctx.fillRect(0, 0, size, size);

  // Subtle concrete grain
  ctx.fillStyle = 'rgba(255, 255, 255, 0.015)';
  for (let i = 0; i < 650; i++) {
    const x = (i * 73) % size;
    const y = (i * 139) % size;
    ctx.fillRect(x, y, 2, 2);
  }

  // Minor grid lines
  ctx.strokeStyle = 'rgba(56, 189, 248, 0.075)';
  ctx.lineWidth = 1;
  const step = size / 4;
  for (let i = 0; i <= 4; i++) {
    const p = i * step;
    ctx.beginPath();
    ctx.moveTo(p, 0);
    ctx.lineTo(p, size);
    ctx.stroke();

    ctx.beginPath();
    ctx.moveTo(0, p);
    ctx.lineTo(size, p);
    ctx.stroke();
  }

  // Major 2m tile border
  ctx.strokeStyle = 'rgba(148, 163, 184, 0.18)';
  ctx.lineWidth = 2;
  ctx.strokeRect(1, 1, size - 2, size - 2);

  const tex = new THREE.CanvasTexture(canvas);
  tex.colorSpace = THREE.SRGBColorSpace;
  tex.wrapS = THREE.RepeatWrapping;
  tex.wrapT = THREE.RepeatWrapping;
  tex.repeat.set(35, 35);
  tex.anisotropy = maxAnisotropy;
  return tex;
}

function createWoodRoughnessTexture(): THREE.CanvasTexture {
  const canvas = document.createElement('canvas');
  canvas.width = 256;
  canvas.height = 256;
  const ctx = canvas.getContext('2d')!;
  ctx.fillStyle = '#9a9a9a';
  ctx.fillRect(0, 0, 256, 256);
  for (let y = 0; y < 256; y += 3) {
    const shade = 120 + Math.round(Math.sin(y * 0.27) * 28);
    ctx.fillStyle = `rgb(${shade},${shade},${shade})`;
    ctx.fillRect(0, y, 256, 2);
  }
  const tex = new THREE.CanvasTexture(canvas);
  tex.wrapS = THREE.RepeatWrapping;
  tex.wrapT = THREE.RepeatWrapping;
  return tex;
}

export class ArenaBuilder {
  public crates: DynamicCrate[] = [];
  public balls: DynamicBall[] = [];
  public sweeperGroup: THREE.Group;
  public sweeperAngle = 0;
  public rope: VerletRope;
  public ropeMesh: RopeMesh;

  private scene: THREE.Scene;
  private world: CollisionWorld;
  private geometries: THREE.BufferGeometry[] = [];
  private materials: THREE.Material[] = [];
  private textures: THREE.Texture[] = [];

  private crateGeo: THREE.BoxGeometry;
  private crateMats: THREE.MeshStandardMaterial[];
  private ballGeo: THREE.SphereGeometry;
  private ballMat: THREE.MeshStandardMaterial;

  constructor(scene: THREE.Scene, world: CollisionWorld, maxAnisotropy: number) {
    this.scene = scene;
    this.world = world;

    const floorTex = createGridTexture(maxAnisotropy);
    const woodBump = createWoodRoughnessTexture();
    this.textures.push(floorTex, woodBump);

    const floorMat = new THREE.MeshStandardMaterial({
      color: 0xffffff,
      map: floorTex,
      roughness: 0.85,
      metalness: 0.08,
    });
    const stairMatA = new THREE.MeshStandardMaterial({ color: 0x2a3b55, roughness: 0.72, metalness: 0.10 });
    const stairMatB = new THREE.MeshStandardMaterial({ color: 0x334866, roughness: 0.68, metalness: 0.12 });
    const stairEdgeMat = new THREE.MeshStandardMaterial({ color: 0x38bdf8, roughness: 0.40, metalness: 0.25 });
    const steepMatA = new THREE.MeshStandardMaterial({ color: 0x475569, roughness: 0.74, metalness: 0.10 });
    const steepMatB = new THREE.MeshStandardMaterial({ color: 0x3b485b, roughness: 0.78, metalness: 0.08 });
    const rampMat = new THREE.MeshStandardMaterial({ color: 0x0f766e, roughness: 0.62, metalness: 0.12 });
    const waveMat = new THREE.MeshStandardMaterial({ color: 0x0369a1, roughness: 0.58, metalness: 0.14 });
    const stoneMatA = new THREE.MeshStandardMaterial({ color: 0x4f46e5, roughness: 0.66, metalness: 0.10 });
    const stoneMatB = new THREE.MeshStandardMaterial({ color: 0x6366f1, roughness: 0.60, metalness: 0.12 });
    const woodMat = new THREE.MeshStandardMaterial({
      color: 0xb45309,
      roughness: 0.70,
      metalness: 0.04,
      bumpMap: woodBump,
      bumpScale: 0.015,
    });
    const beamMat = new THREE.MeshStandardMaterial({
      color: 0xd97706,
      roughness: 0.64,
      metalness: 0.06,
      bumpMap: woodBump,
      bumpScale: 0.015,
    });

    this.materials.push(
      floorMat,
      stairMatA,
      stairMatB,
      stairEdgeMat,
      steepMatA,
      steepMatB,
      rampMat,
      waveMat,
      stoneMatA,
      stoneMatB,
      woodMat,
      beamMat
    );

    // Main expansive ground plane (extended horizon to prevent floating island void)
    this.addObstacle(0, -0.5, 0, 140, 1.0, 140, floorMat, 0, 0, 0, 'floor', 0.88, false);

    // 1. Gentle Stairs + High Platform (airtight connection, zero gap!)
    const stairCount = 10;
    const stepW = 4.2;
    const stepH = 0.18;
    const stepD = 0.58;
    for (let i = 0; i < stairCount; i++) {
      const h = (i + 1) * stepH;
      const z = -3.8 - i * stepD;
      this.addObstacle(0, h * 0.5, z, stepW, h, stepD, i % 2 === 0 ? stairMatA : stairMatB, 0, 0, 0, 'stairs', 0.92);
      const stripGeo = new THREE.BoxGeometry(stepW, 0.016, 0.04);
      this.geometries.push(stripGeo);
      const strip = new THREE.Mesh(stripGeo, stairEdgeMat);
      strip.position.set(0, h + 0.004, z + stepD * 0.5 - 0.02);
      this.scene.add(strip);
    }
    const topH = stairCount * stepH;
    const lastStepBackZ = -3.8 - (stairCount - 1) * stepD - stepD * 0.5;
    const topPlatDepth = 3.2;
    const topZ = lastStepBackZ - topPlatDepth * 0.5 + 0.02;
    this.addObstacle(0, topH * 0.5, topZ, stepW, topH, topPlatDepth, stairMatA, 0, 0, 0, 'stairs', 0.92);

    // 2. Steep Stairs (x = 6.4) — airtight connection
    const steepCount = 8;
    const steepH = 0.27;
    const steepD = 0.48;
    for (let i = 0; i < steepCount; i++) {
      const h = (i + 1) * steepH;
      const z = -3.8 - i * steepD;
      this.addObstacle(6.4, h * 0.5, z, 3.2, h, steepD, i % 2 === 0 ? steepMatA : steepMatB, 0, 0, 0, 'stairs', 0.94);
    }
    const steepTopH = steepCount * steepH;
    const steepBackZ = -3.8 - (steepCount - 1) * steepD - steepD * 0.5;
    const steepPlatDepth = 2.6;
    this.addObstacle(6.4, steepTopH * 0.5, steepBackZ - steepPlatDepth * 0.5 + 0.02, 3.2, steepTopH, steepPlatDepth, steepMatA, 0, 0, 0, 'stairs', 0.92);

    // 3. Smooth Dual Ramp (x = -6.4) — flush 15.5° climb -> flat deck -> 15.5° descent
    this.addObstacle(-6.4, 0.74, -5.8, 3.4, 0.30, 7.2, rampMat, 0.27, 0, 0, 'ramp', 0.92);
    this.addObstacle(-6.4, 0.92, -10.5, 3.4, 1.84, 2.8, rampMat, 0, 0, 0, 'ramp', 0.92);
    this.addObstacle(-6.4, 0.74, -15.2, 3.4, 0.30, 7.2, rampMat, -0.27, 0, 0, 'ramp', 0.92);

    // 4. Undulating Wave Slope Course (x = -6.4, z > 4.0)
    const waveSegments = [
      { cz: 5.8, cy: 0.34, len: 3.4, rx: -0.22 },
      { cz: 8.8, cy: 0.72, len: 2.6, rx: 0.0 },
      { cz: 11.8, cy: 0.38, len: 3.4, rx: 0.24 },
      { cz: 14.8, cy: 0.22, len: 3.0, rx: -0.16 },
      { cz: 17.6, cy: 0.22, len: 3.0, rx: 0.16 },
    ];
    waveSegments.forEach((seg) => {
      this.addObstacle(-6.4, seg.cy, seg.cz, 3.4, 0.28, seg.len, waveMat, seg.rx, 0, 0, 'ramp', 0.90);
    });

    // 5. Stepping Stones / Bumps (center-south)
    const bumps: Array<[number, number, number, number, number, number]> = [
      [-1.0, 0.10, 4.3, 2.2, 0.20, 1.0],
      [-3.2, 0.16, 5.2, 1.8, 0.32, 1.8],
      [-1.2, 0.23, 6.4, 1.7, 0.46, 1.7],
      [1.0, 0.19, 7.6, 1.8, 0.38, 1.8],
      [3.0, 0.28, 6.0, 1.6, 0.56, 1.6],
      [4.5, 0.17, 4.7, 1.8, 0.34, 1.8],
      [1.4, 0.12, 9.4, 2.1, 0.24, 1.5],
    ];
    bumps.forEach((b, idx) => {
      this.addObstacle(b[0], b[1], b[2], b[3], b[4], b[5], idx % 2 === 0 ? stoneMatA : stoneMatB, 0, 0, 0, 'stone', 0.9);
    });

    // 6. Balance Beam with entry/exit ramps (x = 7.4)
    this.addObstacle(7.4, 0.35, 3.4, 1.8, 0.70, 1.8, woodMat, 0, 0, 0, 'wood', 0.92);
    this.addObstacle(7.4, 0.62, 7.5, 0.58, 0.22, 6.6, beamMat, 0, 0, 0, 'wood', 0.92);
    this.addObstacle(7.4, 0.35, 11.6, 1.8, 0.70, 1.8, woodMat, 0, 0, 0, 'wood', 0.92);

    // 6b. Hand-Climb Ledge Platforms & Tall Wall-Brace Test Zone (x = 11.5)
    const wallMat = new THREE.MeshStandardMaterial({ color: 0x334155, roughness: 0.76, metalness: 0.14 });
    this.materials.push(wallMat);
    // Knee-high (0.56m) -> Waist-high (1.06m) -> Chest-high (1.56m) step-up ledges (+0.50m each -> hand climb!)
    this.addObstacle(11.5, 0.28, 0.5, 2.8, 0.56, 2.2, stoneMatA, 0, 0, 0, 'stone', 0.92);
    this.addObstacle(11.5, 0.53, 2.8, 2.8, 1.06, 2.4, stoneMatB, 0, 0, 0, 'stone', 0.92);
    this.addObstacle(11.5, 0.78, 5.3, 2.8, 1.56, 2.6, woodMat, 0, 0, 0, 'wood', 0.92);
    // Tall 2.5m wall adjacent to parkour lane for hand-bracing & push-off
    this.addObstacle(14.0, 1.25, 2.0, 0.7, 2.5, 10.0, wallMat, 0, 0, 0, 'stone', 0.88);

    // Progressive overhead clearance test: walk along +Z, from crouch (1.72..1.30m) down into kneel crawl (1.02..0.84m) and prone belly crawl (0.62..0.48m).
    const clearances = [1.72, 1.52, 1.30, 1.02, 0.84, 0.62, 0.48];
    for (let i = 0; i < clearances.length; i++) {
      const clearance = clearances[i];
      const z = 4.4 + i * 2.2;
      this.addObstacle(-12, clearance + 0.12, z, 2.6, 0.24, 2.2, woodMat, 0, 0, 0, 'wood', 0.9);
      this.addObstacle(-13.2, clearance * 0.5, z, 0.20, clearance, 0.25, wallMat);
      this.addObstacle(-10.8, clearance * 0.5, z, 0.20, clearance, 0.25, wallMat);
    }

    // Narrow gap test: two facing walls, 0.66 m clear width, open at both ends.
    this.addObstacle(11.47, 1.1, 14.0, 0.40, 2.2, 5.0, wallMat, 0, 0, 0, 'stone', 0.9);
    this.addObstacle(12.53, 1.1, 14.0, 0.40, 2.2, 5.0, wallMat, 0, 0, 0, 'stone', 0.9);

    // 6c. Vertical Climbing Wall (3.0m tall) with top platform & visual grip holds (x = 0, z = 15.0)
    const climbWallMat = new THREE.MeshStandardMaterial({ color: 0x1e293b, roughness: 0.78, metalness: 0.12 });
    const climbHoldA = new THREE.MeshStandardMaterial({ color: 0x38bdf8, roughness: 0.42, metalness: 0.18 });
    const climbHoldB = new THREE.MeshStandardMaterial({ color: 0xf59e0b, roughness: 0.44, metalness: 0.16 });
    this.materials.push(climbWallMat, climbHoldA, climbHoldB);

    this.addObstacle(0, 1.5, 15.0, 3.6, 3.0, 2.6, climbWallMat, 0, 0, 0, 'stone', 0.94);
    // Accent top ledge lip visual strip (non-colliding so top mantle surface stays clean)
    const lipGeo = new THREE.BoxGeometry(3.62, 0.06, 0.10);
    this.geometries.push(lipGeo);
    const lipMesh = new THREE.Mesh(lipGeo, climbHoldA);
    lipMesh.position.set(0, 2.98, 13.72);
    this.scene.add(lipMesh);

    // Visual climbing holds across the front face (z = 13.70, strictly decorative meshes)
    const holdGeo = new THREE.BoxGeometry(0.18, 0.07, 0.03);
    this.geometries.push(holdGeo);
    for (let row = 0; row < 6; row++) {
      const hy = 0.48 + row * 0.42;
      for (let col = -1; col <= 1; col++) {
        const hx = col * 0.72 + (row % 2 === 0 ? -0.16 : 0.16);
        const hold = new THREE.Mesh(holdGeo, (row + col) % 2 === 0 ? climbHoldA : climbHoldB);
        hold.position.set(hx, hy, 13.69);
        hold.castShadow = true;
        this.scene.add(hold);
      }
    }

    // 7. Landmark Tall Pylons in outer perimeter for depth perception & outdoor vista framing
    const pylonMat = new THREE.MeshStandardMaterial({ color: 0x1e293b, roughness: 0.75, metalness: 0.25 });
    const pylonAccent = new THREE.MeshStandardMaterial({ color: 0x0284c7, roughness: 0.35, metalness: 0.45 });
    this.materials.push(pylonMat, pylonAccent);
    const pylonCoords: Array<[number, number]> = [
      [-16, -18],
      [16, -18],
      [-18, 18],
      [18, 18],
    ];
    pylonCoords.forEach(([px, pz]) => {
      this.addObstacle(px, 2.4, pz, 1.2, 4.8, 1.2, pylonMat, 0, 0, 0, 'stone', 0.8);
      const capGeo = new THREE.BoxGeometry(1.3, 0.16, 1.3);
      this.geometries.push(capGeo);
      const cap = new THREE.Mesh(capGeo, pylonAccent);
      cap.position.set(px, 4.88, pz);
      this.scene.add(cap);
    });

    // 8. Dynamic Crates & Ball Setup
    this.crateGeo = new THREE.BoxGeometry(0.7, 0.7, 0.7);
    this.geometries.push(this.crateGeo);
    this.crateMats = [
      new THREE.MeshStandardMaterial({ color: 0xb45309, roughness: 0.62, metalness: 0.05 }),
      new THREE.MeshStandardMaterial({ color: 0xf59e0b, roughness: 0.55, metalness: 0.08 }),
    ];
    this.materials.push(...this.crateMats);

    this.ballGeo = new THREE.SphereGeometry(0.26, 18, 14);
    this.geometries.push(this.ballGeo);
    this.ballMat = new THREE.MeshStandardMaterial({ color: 0xf43f5e, roughness: 0.35, metalness: 0.2 });
    this.materials.push(this.ballMat);

    this.spawnCrates();

    // 9. Sweeper Obstacle
    this.sweeperGroup = new THREE.Group();
    this.sweeperGroup.position.set(0, 0.48, 0.8);
    const pillarMat = new THREE.MeshStandardMaterial({ color: 0x475569, metalness: 0.5, roughness: 0.4 });
    const armMat = new THREE.MeshStandardMaterial({
      color: 0xef4444,
      roughness: 0.38,
      metalness: 0.25,
    });
    this.materials.push(pillarMat, armMat);

    const pillar = new THREE.Mesh(this.trackGeo(new THREE.CylinderGeometry(0.25, 0.30, 1.0, 16)), pillarMat);
    pillar.castShadow = true;
    this.sweeperGroup.add(pillar);

    const arm = new THREE.Mesh(this.trackGeo(new THREE.CylinderGeometry(0.11, 0.11, 5.6, 12)), armMat);
    arm.rotation.z = Math.PI * 0.5;
    arm.position.y = 0.05;
    arm.castShadow = true;
    this.sweeperGroup.add(arm);

    this.sweeperGroup.visible = false;
    this.scene.add(this.sweeperGroup);

    // 10. Verlet Rope Gantry & Elevated Swing-Target Deck (x = 13.5, z = -9.0)
    const gantrySteelMat = new THREE.MeshStandardMaterial({ color: 0x334155, roughness: 0.56, metalness: 0.48 });
    const gantryFlangeMat = new THREE.MeshStandardMaterial({ color: 0x64748b, roughness: 0.34, metalness: 0.68 });
    const gantryFootingMat = new THREE.MeshStandardMaterial({ color: 0x1e293b, roughness: 0.88, metalness: 0.06 });
    const pulleyMat = new THREE.MeshStandardMaterial({ color: 0xf59e0b, roughness: 0.28, metalness: 0.72 });
    this.materials.push(gantrySteelMat, gantryFlangeMat, gantryFootingMat, pulleyMat);

    // Concrete footings & steel columns (wide 6.5m swing corridor between x=10.1 and x=16.9)
    for (const side of [-1, 1] as const) {
      const px = 13.5 + side * 3.4;
      this.addObstacle(px, 0.18, -9.0, 0.76, 0.36, 0.92, gantryFootingMat, 0, 0, 0, 'stone', 0.9);
      this.addObstacle(px, 2.85, -9.0, 0.28, 5.4, 0.28, gantrySteelMat, 0, 0, 0, 'stone', 0.85);
      // Angled corner gusset brace (decorative structural steel)
      const brace = new THREE.Mesh(this.trackGeo(new THREE.BoxGeometry(0.16, 1.35, 0.16)), gantryFlangeMat);
      brace.position.set(px - side * 0.45, 5.05, -9.0);
      brace.rotation.z = side * Math.PI * 0.25;
      brace.castShadow = true;
      this.scene.add(brace);
    }

    // Overhead crossbeam & top flange
    this.addObstacle(13.5, 5.64, -9.0, 7.4, 0.28, 0.34, gantrySteelMat, 0, 0, 0, 'stone', 0.85);
    const beamCap = new THREE.Mesh(this.trackGeo(new THREE.BoxGeometry(7.5, 0.06, 0.42)), gantryFlangeMat);
    beamCap.position.set(13.5, 5.81, -9.0);
    beamCap.castShadow = true;
    this.scene.add(beamCap);

    // Central anodized pulley shackle & pin at rope anchor (13.5, 5.42, -9.0)
    const shackleMount = new THREE.Mesh(this.trackGeo(new THREE.BoxGeometry(0.24, 0.16, 0.28)), gantryFlangeMat);
    shackleMount.position.set(13.5, 5.46, -9.0);
    shackleMount.castShadow = true;
    const pulleyWheel = new THREE.Mesh(this.trackGeo(new THREE.CylinderGeometry(0.11, 0.11, 0.08, 16)), pulleyMat);
    pulleyWheel.rotation.z = Math.PI * 0.5;
    pulleyWheel.position.set(13.5, 5.38, -9.0);
    pulleyWheel.castShadow = true;
    this.scene.add(shackleMount, pulleyWheel);

    // Elevated Swing-Landing / Launch Deck at z = -13.1 (top y = 1.44m, lip at z = -11.7) with rear access ramp
    this.addObstacle(13.5, 0.72, -13.1, 3.4, 1.44, 2.8, woodMat, 0, 0, 0, 'wood', 0.92);
    const deckLip = new THREE.Mesh(this.trackGeo(new THREE.BoxGeometry(3.42, 0.05, 0.09)), climbHoldB);
    deckLip.position.set(13.5, 1.445, -11.73);
    this.scene.add(deckLip);
    // Gentle rear ramp from floor up to deck (z = -14.5..-19.3) so character can climb back up to leap onto rope
    this.addObstacle(13.5, 0.60, -16.8, 2.8, 0.24, 5.0, rampMat, 0.27, 0, 0, 'ramp', 0.92);

    // Ground launch pad marker directly in front of rope spawn (visual cue)
    const padMarker = new THREE.Mesh(this.trackGeo(new THREE.BoxGeometry(1.6, 0.02, 1.6)), stairEdgeMat);
    padMarker.position.set(13.5, 0.012, -6.2);
    padMarker.receiveShadow = true;
    this.scene.add(padMarker);

    // Verlet Rope instance & braided procedural mesh
    this.rope = new VerletRope(new THREE.Vector3(13.5, 5.38, -9.0), 4.92, 27, 0.036);
    this.ropeMesh = new RopeMesh(this.scene, this.rope, maxAnisotropy);
  }

  private trackGeo<T extends THREE.BufferGeometry>(g: T): T {
    this.geometries.push(g);
    return g;
  }

  private addObstacle(
    cx: number,
    cy: number,
    cz: number,
    sx: number,
    sy: number,
    sz: number,
    material: THREE.Material,
    rx = 0,
    ry = 0,
    rz = 0,
    surfaceType: OBBCollider['surfaceType'] = 'floor',
    friction = 0.88,
    castShadow = true
  ): OBBCollider {
    const geo = new THREE.BoxGeometry(sx, sy, sz);
    this.geometries.push(geo);

    const mesh = new THREE.Mesh(geo, material);
    mesh.position.set(cx, cy, cz);
    mesh.rotation.set(rx, ry, rz);
    mesh.castShadow = castShadow;
    mesh.receiveShadow = true;
    this.scene.add(mesh);

    return this.world.addOBB(cx, cy, cz, sx, sy, sz, rx, ry, rz, surfaceType, friction, mesh);
  }

  public spawnCrates(): void {
    for (const c of this.crates) {
      this.scene.remove(c.mesh);
    }
    this.crates.length = 0;

    const positions: Array<[number, number, number]> = [
      [-2.1, 0.4, 2.1],
      [2.5, 0.4, 1.8],
      [0.4, 0.4, 2.9],
      [2.5, 1.15, 1.8],
    ];
    positions.forEach(([x, y, z], i) => {
      const mesh = new THREE.Mesh(this.crateGeo, this.crateMats[i === 3 ? 1 : 0]);
      mesh.castShadow = true;
      mesh.receiveShadow = true;
      mesh.position.set(x, y, z);
      this.scene.add(mesh);
      this.crates.push({
        pos: new THREE.Vector3(x, y, z),
        vel: new THREE.Vector3(),
        half: 0.35,
        mesh,
      });
    });
  }

  public clearBalls(): void {
    for (const b of this.balls) {
      this.scene.remove(b.mesh);
    }
    this.balls.length = 0;
  }

  public spawnBall(target: THREE.Vector3, camYaw: number): void {
    const r = 0.26;
    const mesh = new THREE.Mesh(this.ballGeo, this.ballMat);
    mesh.castShadow = true;

    const angle = camYaw + (Math.random() - 0.5) * 0.65;
    const spawnPos = target
      .clone()
      .add(new THREE.Vector3(Math.sin(angle) * 5.2, 1.55, Math.cos(angle) * 5.2));
    const dir = target.clone().sub(spawnPos).normalize();
    dir.y += 0.14;
    dir.normalize();

    mesh.position.copy(spawnPos);
    this.scene.add(mesh);

    this.balls.push({
      pos: spawnPos,
      vel: dir.multiplyScalar(15.5),
      r,
      life: 10,
      mesh,
    });

    if (this.balls.length > 10) {
      const old = this.balls.shift();
      if (old) this.scene.remove(old.mesh);
    }
  }

  public dispose(): void {
    this.ropeMesh.dispose();
    for (const g of this.geometries) g.dispose();
    for (const m of this.materials) m.dispose();
    for (const t of this.textures) t.dispose();
  }
}
