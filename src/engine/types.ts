import type * as THREE from 'three';

export type CharacterLocomotionState =
  | 'idle'
  | 'start_move'
  | 'stop'
  | 'hard_stop'
  | 'turn_in_place'
  | 'pivot_turn'
  | 'walk'
  | 'run'
  | 'crouch'
  | 'duck_under'
  | 'step_over'
  | 'vault'
  | 'ledge_hang'
  | 'ledge_shimmy'
  | 'ledge_drop'
  | 'ledge_catch'
  | 'wall_slide'
  | 'beam_balance'
  | 'push'
  | 'pull'
  | 'heavy_lift'
  | 'wall_lean'
  | 'sit'
  | 'stand_up'
  | 'ascend'
  | 'descend'
  | 'slope'
  | 'slope_slide'
  | 'squeeze'
  | 'crawl_knees'
  | 'crawl_prone'
  | 'climb'
  | 'ladder_climb'
  | 'ladder_descend'
  | 'ladder_slide'
  | 'ladder_top_out'
  | 'ladder_mount_top'
  | 'rope_climb'
  | 'rope_descend'
  | 'rope_swing'
  | 'airborne'
  | 'stumble'
  | 'roll'
  | 'ragdoll'
  | 'getup';

export type QualityPreset = 'auto' | 'high' | 'mobile';
export type RunStyle = 'athletic' | 'dynamic';

export type TeleportId =
  | 'center'
  | 'adaptive'
  | 'stairs'
  | 'steep'
  | 'ramp'
  | 'downstairs'
  | 'wave'
  | 'bumps'
  | 'beam'
  | 'parkour'
  | 'climb'
  | 'ladder'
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
  runStyle?: RunStyle;
  dynamicRunLean?: number;
  advancedBodyIK?: boolean;
  dynamicWeightTransfer?: boolean;
  recoverySteps?: boolean;
  proceduralLookAt?: boolean;
  secondaryMotion?: boolean;
  animationLod?: boolean;
}

export interface CarryLoadState {
  active: boolean;
  massKg: number;
  half: number;
  loadRatio: number;
  worldPos: THREE.Vector3;
}

export interface AdaptiveTelemetry {
  landmarkLabel: string;
  actionLabel: string;
  obstacleHeight: number;
  obstacleDepth: number;
  hasLandingSpace: boolean;
  reachable: boolean;
}

export interface HudTelemetry {
  state: CharacterLocomotionState;
  speed: number;
  groundHeight: number;
  slopeDegrees: number;
  fps: number;
  ragdollActive: boolean;
  sweeperEnabled: boolean;
  crouchActive?: boolean;
  carriedMassKg?: number;
  nearbyCrateMassKg?: number;
  nearbyCrateCanCarry?: boolean;
  pullingMassKg?: number;
  canSit?: boolean;
  isSitting?: boolean;
  ledgeHangActive?: boolean;
  adaptiveInfo?: AdaptiveTelemetry | null;
  jumpBlocked?: boolean;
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
  enabled?: boolean;
  dynamicCrateId?: number;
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
