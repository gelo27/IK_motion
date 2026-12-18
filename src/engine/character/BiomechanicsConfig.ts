export interface AnthropometryConfig {
  thighLen: number;
  shinLen: number;
  upperArmLen: number;
  forearmLen: number;
  spineLen: number;
  neckLen: number;
  hipHalfWidth: number;
  shoulderHalfWidth: number;
  footSoleOffset: number;
  standingPelvisHeight: number;
}

export const DEFAULT_ANTHROPOMETRY: AnthropometryConfig = {
  thighLen: 0.43,
  shinLen: 0.43,
  upperArmLen: 0.28,
  forearmLen: 0.26,
  spineLen: 0.40,
  neckLen: 0.30,
  hipHalfWidth: 0.135,
  shoulderHalfWidth: 0.215,
  footSoleOffset: 0.08,
  standingPelvisHeight: 0.932,
};

export interface TerrainProbeResult {
  centerY: number;
  aheadY: number;
  rearY: number;
  centerNormalY: number;
  aheadNormalY: number;
  slopeGrade: number; // positive = uphill, negative = downhill
  slopeDegrees: number;
  isStairAscent: boolean;
  isStairDescent: boolean;
  isSlope: boolean;
  supportY: number;
}

/** Per-character dimensions. Height is total standing height, not just torso scale. */
export function createAnthropometry(height = 1.8, legRatio = 1, armRatio = 1): AnthropometryConfig {
  const h = Math.max(1.4, Math.min(2.2, Number.isFinite(height) ? height : 1.8)) / 1.8;
  const l = Math.max(0.8, Math.min(1.2, Number.isFinite(legRatio) ? legRatio : 1));
  const a = Math.max(0.75, Math.min(1.25, Number.isFinite(armRatio) ? armRatio : 1));
  const legScale = h * l;
  // Compensate leg length by torso length to keep overall height independent.
  const torsoScale = h * (1 - 0.86 * (l - 1) / 0.70);
  return {
    thighLen: 0.43 * legScale, shinLen: 0.43 * legScale,
    upperArmLen: 0.28 * h * a, forearmLen: 0.26 * h * a,
    spineLen: 0.40 * torsoScale, neckLen: 0.30 * torsoScale,
    hipHalfWidth: 0.135 * h, shoulderHalfWidth: 0.215 * h,
    footSoleOffset: 0.08 * h,
    standingPelvisHeight: (0.072 + 0.86 * l) * h,
  };
}

export interface BodyLandmarks {
  ankleHeight: number;
  midShinHeight: number;
  kneeHeight: number;
  midThighHeight: number;
  pelvisHeight: number;
  chestHeight: number;
  headHeight: number;
  legReach: number;
  armReach: number;
  standingGrabReach: number;
  jumpGrabReach: number;
}

export function getBodyLandmarks(p: AnthropometryConfig): BodyLandmarks {
  const scale = p.footSoleOffset / 0.08;
  const ankleHeight = p.footSoleOffset * 1.25;
  const kneeHeight = p.footSoleOffset + p.shinLen;
  const midShinHeight = p.footSoleOffset + p.shinLen * 0.50;
  const pelvisHeight = p.standingPelvisHeight;
  const midThighHeight = kneeHeight + (pelvisHeight - kneeHeight) * 0.52;
  const chestHeight = pelvisHeight + p.spineLen * 0.82;
  const headHeight = pelvisHeight + p.spineLen + p.neckLen + 0.16 * scale;
  const legReach = p.thighLen + p.shinLen;
  const armReach = p.upperArmLen + p.forearmLen;
  const standingGrabReach = pelvisHeight + p.spineLen + armReach * 0.96;
  const jumpGrabReach = standingGrabReach + 0.68 * scale;
  return {
    ankleHeight,
    midShinHeight,
    kneeHeight,
    midThighHeight,
    pelvisHeight,
    chestHeight,
    headHeight,
    legReach,
    armReach,
    standingGrabReach,
    jumpGrabReach,
  };
}
