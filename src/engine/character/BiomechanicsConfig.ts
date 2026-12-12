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
