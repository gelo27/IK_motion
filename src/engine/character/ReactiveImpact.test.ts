import assert from 'node:assert/strict';
import test from 'node:test';
import { ReactiveImpactController } from './ReactiveImpact';
import { BIOMECH_PRESETS, matchesPreset, sanitizeSimulationParams } from '../presets';
import type { SimulationParams } from '../types';

test('ReactiveImpactController deflects torso and twist away from strike and recovers smoothly', () => {
  const ctrl = new ReactiveImpactController();
  ctrl.applyImpact(0, 0, 1, 6.5, 0.8, false);

  for (let i = 0; i < 6; i++) {
    ctrl.step(1 / 60);
  }
  assert.ok(ctrl.chestOffset.z > 0.01, 'chest should deflect along impact direction');
  assert.ok(ctrl.headOffset.z > 0.01, 'head should deflect along impact direction');
  assert.ok(ctrl.twistAngle > 0.02, 'right-side impact should twist shoulders');

  for (let i = 0; i < 120; i++) {
    ctrl.step(1 / 60);
  }
  assert.ok(ctrl.chestOffset.length() < 0.01, 'chest recoil should settle back to neutral');
  assert.ok(ctrl.headOffset.length() < 0.01, 'head recoil should settle back to neutral');
  assert.ok(Math.abs(ctrl.twistAngle) < 0.01, 'shoulder twist should settle back to neutral');
});

test('ReactiveImpactController clamps extreme impacts to safe anatomical bounds', () => {
  const ctrl = new ReactiveImpactController();
  ctrl.applyImpact(1, 0, 0, 50, -1, true);
  for (let i = 0; i < 15; i++) {
    ctrl.step(1 / 60);
  }
  assert.ok(ctrl.chestOffset.length() <= 0.2401);
  assert.ok(ctrl.headOffset.length() <= 0.1901);
  assert.ok(Math.abs(ctrl.twistAngle) <= 0.6501);
});

test('sanitizeSimulationParams clamps invalid ranges and matchesPreset identifies active preset', () => {
  const base: SimulationParams = {
    characterHeight: 1.8,
    legRatio: 1,
    armRatio: 1,
    walkSpeed: 3.4,
    stepHeight: 0.22,
    stiffness: 1.0,
    gravity: 18.0,
    ikFootLock: true,
    showIkDebug: false,
    quality: 'auto',
    soundEnabled: true,
    sweeperEnabled: false,
    runStyle: 'athletic',
    dynamicRunLean: 47,
  };

  const sanitized = sanitizeSimulationParams(
    {
      characterHeight: 9.9,
      gravity: -5,
      runStyle: 'bogus',
      quality: 'unknown',
      walkSpeed: Number.NaN,
    },
    base
  );

  assert.equal(sanitized.characterHeight, 2.2);
  assert.equal(sanitized.gravity, 6);
  assert.equal(sanitized.runStyle, 'athletic');
  assert.equal(sanitized.quality, 'auto');
  assert.equal(sanitized.walkSpeed, 3.4);

  const sprinter = BIOMECH_PRESETS.find((p) => p.id === 'sprinter')!;
  const merged = { ...base, ...sprinter.patch };
  assert.equal(matchesPreset(merged, sprinter), true);
  assert.equal(matchesPreset(base, sprinter), false);
});
