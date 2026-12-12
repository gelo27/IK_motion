import test from 'node:test';
import assert from 'node:assert/strict';
import { classifyLandingImpact, classifyTerrainProbe, evaluateLandingCurve } from './GaitController';

test('classifyTerrainProbe detects stair ascent vs stair descent vs smooth ramp', () => {
  // Stair ascent: flat center at 0.20, flat ahead at 0.38
  const ascent = classifyTerrainProbe(0.20, 0.38, 0.02, 1.0, 1.0, 0.36);
  assert.equal(ascent.isStairAscent, true);
  assert.equal(ascent.isSlope, false);
  assert.ok(ascent.slopeGrade > 0.4);
  assert.ok(ascent.supportY > 0.20 && ascent.supportY < 0.38);

  // Stair descent: flat center at 0.40, flat ahead at 0.20
  const descent = classifyTerrainProbe(0.40, 0.20, 0.60, 1.0, 1.0, 0.36);
  assert.equal(descent.isStairDescent, true);
  assert.equal(descent.isStairAscent, false);
  assert.ok(descent.slopeGrade < -0.4);
  assert.ok(descent.supportY < 0.40 && descent.supportY > 0.20);

  // Smooth ramp: tilted normal.y = 0.94
  const ramp = classifyTerrainProbe(0.50, 0.62, 0.38, 0.94, 0.94, 0.36);
  assert.equal(ramp.isSlope, true);
  assert.equal(ramp.isStairAscent, false);
  assert.equal(ramp.isStairDescent, false);
  // Smooth ramp must NOT pre-lift supportY above centerY (prevents floating)
  assert.equal(ramp.supportY, 0.50);
});

test('classifyLandingImpact separates light, medium, and heavy drops with distinct durations and squashes', () => {
  const step = classifyLandingImpact(1.1);
  assert.equal(step.tier, 0);

  const light = classifyLandingImpact(3.16);
  assert.equal(light.tier, 1);
  assert.ok(light.squash >= 0.09 && light.squash < 0.18);
  assert.ok(light.duration < 0.35);

  const medium = classifyLandingImpact(5.05);
  assert.equal(medium.tier, 2);
  assert.ok(medium.squash >= 0.24 && medium.squash < 0.35);
  assert.ok(medium.duration > light.duration && medium.duration < 0.65);

  const heavy = classifyLandingImpact(6.85);
  assert.equal(heavy.tier, 3);
  assert.ok(heavy.squash >= 0.44 && heavy.squash <= 0.52);
  assert.ok(heavy.duration > medium.duration);
  assert.ok(heavy.speedScale < medium.speedScale);

  // Peak absorption curves peak near ~0.2..0.3 and return to 0 at progress 1.0
  assert.ok(evaluateLandingCurve(3, 0.22) > 0.90);
  assert.equal(evaluateLandingCurve(3, 1.0), 0);
});
