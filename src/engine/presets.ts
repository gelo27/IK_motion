import type { QualityPreset, RunStyle, SimulationParams } from './types';

export const PARAMS_STORAGE_KEY = 'biomech_ik_sim_params_v1';

export type BiomechPresetId = 'standard' | 'sprinter' | 'heavy' | 'compact' | 'low_g';

export interface BiomechPreset {
  id: BiomechPresetId;
  label: string;
  description: string;
  patch: Partial<SimulationParams>;
}

export const BIOMECH_PRESETS: BiomechPreset[] = [
  {
    id: 'standard',
    label: 'Стандарт',
    description: 'Збалансована хода та спортивний біг',
    patch: {
      characterHeight: 1.8,
      legRatio: 1,
      armRatio: 1,
      walkSpeed: 3.4,
      stepHeight: 0.22,
      stiffness: 1.0,
      gravity: 18.0,
      runStyle: 'athletic',
      dynamicRunLean: 47,
    },
  },
  {
    id: 'sprinter',
    label: 'Спринтер',
    description: 'Довгі ноги, високий темп і нахил корпусу',
    patch: {
      characterHeight: 1.88,
      legRatio: 1.12,
      armRatio: 1.02,
      walkSpeed: 4.5,
      stepHeight: 0.26,
      stiffness: 1.15,
      gravity: 18.0,
      runStyle: 'dynamic',
      dynamicRunLean: 52,
    },
  },
  {
    id: 'heavy',
    label: 'Важковаговик',
    description: 'Високий зріст і жорстка стабілізація',
    patch: {
      characterHeight: 2.02,
      legRatio: 0.94,
      armRatio: 1.08,
      walkSpeed: 2.8,
      stepHeight: 0.20,
      stiffness: 1.35,
      gravity: 20.5,
      runStyle: 'athletic',
      dynamicRunLean: 36,
    },
  },
  {
    id: 'compact',
    label: 'Компактний',
    description: 'Маневрені пропорції 1.48 м',
    patch: {
      characterHeight: 1.48,
      legRatio: 0.98,
      armRatio: 0.96,
      walkSpeed: 3.1,
      stepHeight: 0.20,
      stiffness: 1.05,
      gravity: 18.0,
      runStyle: 'athletic',
      dynamicRunLean: 44,
    },
  },
  {
    id: 'low_g',
    label: 'Низька гравітація',
    description: 'Пружні стрибки та м’яка посадка',
    patch: {
      characterHeight: 1.8,
      legRatio: 1,
      armRatio: 1,
      walkSpeed: 3.4,
      stepHeight: 0.28,
      stiffness: 0.85,
      gravity: 7.5,
      runStyle: 'athletic',
      dynamicRunLean: 40,
    },
  },
];

function clampNum(val: unknown, min: number, max: number, fallback: number): number {
  if (typeof val !== 'number' || !Number.isFinite(val)) return fallback;
  return Math.max(min, Math.min(max, val));
}

function asBool(val: unknown, fallback: boolean): boolean {
  return typeof val === 'boolean' ? val : fallback;
}

export function sanitizeSimulationParams(raw: unknown, fallback: SimulationParams): SimulationParams {
  if (!raw || typeof raw !== 'object') return { ...fallback };
  const obj = raw as Record<string, unknown>;

  const quality: QualityPreset =
    obj.quality === 'auto' || obj.quality === 'high' || obj.quality === 'mobile'
      ? obj.quality
      : fallback.quality;

  const runStyle: RunStyle =
    obj.runStyle === 'athletic' || obj.runStyle === 'dynamic'
      ? obj.runStyle
      : (fallback.runStyle ?? 'athletic');

  return {
    ...fallback,
    characterHeight: clampNum(obj.characterHeight, 1.4, 2.2, fallback.characterHeight ?? 1.8),
    legRatio: clampNum(obj.legRatio, 0.8, 1.2, fallback.legRatio ?? 1),
    armRatio: clampNum(obj.armRatio, 0.75, 1.25, fallback.armRatio ?? 1),
    walkSpeed: clampNum(obj.walkSpeed, 1.5, 6.5, fallback.walkSpeed),
    stepHeight: clampNum(obj.stepHeight, 0.12, 0.50, fallback.stepHeight),
    stiffness: clampNum(obj.stiffness, 0.25, 1.50, fallback.stiffness),
    gravity: clampNum(obj.gravity, 6, 28, fallback.gravity),
    ikFootLock: asBool(obj.ikFootLock, fallback.ikFootLock),
    showIkDebug: asBool(obj.showIkDebug, fallback.showIkDebug),
    quality,
    soundEnabled: asBool(obj.soundEnabled, fallback.soundEnabled),
    sweeperEnabled: asBool(obj.sweeperEnabled, fallback.sweeperEnabled),
    runStyle,
    dynamicRunLean: clampNum(obj.dynamicRunLean, 0, 65, fallback.dynamicRunLean ?? 47),
    advancedBodyIK: asBool(obj.advancedBodyIK, !!fallback.advancedBodyIK),
    dynamicWeightTransfer: asBool(obj.dynamicWeightTransfer, !!fallback.dynamicWeightTransfer),
    recoverySteps: asBool(obj.recoverySteps, !!fallback.recoverySteps),
    proceduralLookAt: asBool(obj.proceduralLookAt, !!fallback.proceduralLookAt),
    secondaryMotion: asBool(obj.secondaryMotion, !!fallback.secondaryMotion),
    animationLod: asBool(obj.animationLod, !!fallback.animationLod),
  };
}

export function loadSavedParams(fallback: SimulationParams): SimulationParams {
  try {
    if (typeof window === 'undefined' || !window.localStorage) return { ...fallback };
    const text = window.localStorage.getItem(PARAMS_STORAGE_KEY);
    if (!text) return { ...fallback };
    return sanitizeSimulationParams(JSON.parse(text), fallback);
  } catch {
    return { ...fallback };
  }
}

export function saveParams(params: SimulationParams): void {
  try {
    if (typeof window === 'undefined' || !window.localStorage) return;
    window.localStorage.setItem(PARAMS_STORAGE_KEY, JSON.stringify(params));
  } catch {
    // Ignore storage quota or private-mode errors
  }
}

export function matchesPreset(params: SimulationParams, preset: BiomechPreset): boolean {
  const keys = Object.keys(preset.patch) as Array<keyof SimulationParams>;
  return keys.every((k) => {
    const a = params[k];
    const b = preset.patch[k];
    if (typeof a === 'number' && typeof b === 'number') {
      return Math.abs(a - b) < 0.015;
    }
    return a === b;
  });
}
