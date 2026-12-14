import type * as THREE from 'three';

export type CharacterLocomotionState =
  | 'idle'
  | 'walk'
  | 'run'
  | 'ascend'
  | 'descend'
  | 'slope'
  | 'squeeze'
  | 'crawl_knees'
  | 'crawl_prone'
  | 'climb'
  | 'rope_climb'
  | 'rope_descend'
  | 'rope_swing'
  | 'airborne'
  | 'ragdoll'
  | 'getup';

export type QualityPreset = 'auto' | 'high' | 'mobile';

export type TeleportId =
  | 'center'
  | 'stairs'
  | 'steep'
  | 'ramp'
  | 'downstairs'
  | 'wave'
  | 'bumps'
  | 'beam'
  | 'parkour'
  | 'climb'
  | 'rope'
  | 'ceiling'
  | 'squeeze';

export interface SimulationParams {
  characterHeight?: number;
  legRatio?: number;
  armRatio?: number;
  walkSpeed: number;
  stepHeight: number;
  stiffness: number;
  gravity: number;
  ikFootLock: boolean;
  showIkDebug: boolean;
  quality: QualityPreset;
  soundEnabled: boolean;
  sweeperEnabled: boolean;
  advancedBodyIK?: boolean;
  dynamicWeightTransfer?: boolean;
  recoverySteps?: boolean;
  proceduralLookAt?: boolean;
  secondaryMotion?: boolean;
  animationLod?: boolean;
}

export interface HudTelemetry {
  state: CharacterLocomotionState;
  speed: number;
  groundHeight: number;
  slopeDegrees: number;
  fps: number;
  ragdollActive: boolean;
  sweeperEnabled: boolean;
  manualStance?: 'auto' | 'kneel_crawl' | 'prone_crawl';
}

export interface OBBCollider {
  id: number;
  pos: THREE.Vector3;
  half: THREE.Vector3;
  quat: THREE.Quaternion;
  invQuat: THREE.Quaternion;
  aabbMin: THREE.Vector3;
  aabbMax: THREE.Vector3;
  friction: number;
  surfaceType: 'floor' | 'stairs' | 'ramp' | 'wood' | 'stone';
  mesh?: THREE.Mesh;
}

export interface RaycastHit {
  dist: number;
  point: THREE.Vector3;
  normal: THREE.Vector3;
  collider: OBBCollider;
}

export interface InputState {
  moveX: number; // -1..1 screen/camera right
  moveZ: number; // -1..1 screen/camera forward (-1 = W)
  sprint: boolean;
  jumpQueued: boolean;
}
