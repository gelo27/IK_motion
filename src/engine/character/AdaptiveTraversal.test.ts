import test from 'node:test';
import assert from 'node:assert/strict';
import * as THREE from 'three';
import { CollisionWorld } from '../world/CollisionWorld';
import { createAnthropometry, DEFAULT_ANTHROPOMETRY, getBodyLandmarks } from './BiomechanicsConfig';
import {
  createEmptyAdaptiveProbe,
  evaluateAdaptiveObstacle,
  maxUnassistedStepHeight,
  minAutomaticMantleHeight,
  probeAdaptiveObstacle,
} from './AdaptiveTraversal';

test('evaluateAdaptiveObstacle maps all 8 anatomical landmark tiers cleanly', () => {
  const p = DEFAULT_ANTHROPOMETRY;
  const lm = getBodyLandmarks(p);

  const ankle = evaluateAdaptiveObstacle({
    obstacleHeight: lm.ankleHeight * 0.85,
    obstacleDepth: 0.7,
    obstacleWidth: 2.0,
    approachSpeed: 2.0,
    hasLandingSpace: true,
    hasTopSpace: true,
    headroomClear: true,
    anthropometry: p,
  });
  assert.equal(ankle.tier, 'ankle');
  assert.equal(ankle.action, 'regular_step');

  const midShin = evaluateAdaptiveObstacle({
    obstacleHeight: lm.midShinHeight * 0.92,
    obstacleDepth: 0.75,
    obstacleWidth: 2.0,
    approachSpeed: 2.0,
    hasLandingSpace: true,
    hasTopSpace: true,
    headroomClear: true,
    anthropometry: p,
  });
  assert.equal(midShin.tier, 'mid_shin');
  assert.equal(midShin.action, 'high_step');

  const knee = evaluateAdaptiveObstacle({
    obstacleHeight: lm.kneeHeight * 0.94,
    obstacleDepth: 0.22,
    obstacleWidth: 2.0,
    approachSpeed: 2.0,
    hasLandingSpace: true,
    hasTopSpace: false,
    headroomClear: true,
    anthropometry: p,
  });
  assert.equal(knee.tier, 'knee');
  assert.equal(knee.action, 'step_over');

  const midThigh = evaluateAdaptiveObstacle({
    obstacleHeight: lm.midThighHeight * 0.94,
    obstacleDepth: 1.2,
    obstacleWidth: 2.0,
    approachSpeed: 1.8,
    hasLandingSpace: true,
    hasTopSpace: true,
    headroomClear: true,
    anthropometry: p,
  });
  assert.equal(midThigh.tier, 'mid_thigh');
  assert.equal(midThigh.action, 'two_hand_mantle');

  const pelvisVault = evaluateAdaptiveObstacle({
    obstacleHeight: lm.pelvisHeight * 0.95,
    obstacleDepth: 0.24,
    obstacleWidth: 2.0,
    approachSpeed: 2.4,
    hasLandingSpace: true,
    hasTopSpace: false,
    headroomClear: true,
    anthropometry: p,
  });
  assert.equal(pelvisVault.tier, 'pelvis');
  assert.equal(pelvisVault.action, 'vault');

  const pelvisSlowClimb = evaluateAdaptiveObstacle({
    obstacleHeight: lm.pelvisHeight * 0.95,
    obstacleDepth: 1.2,
    obstacleWidth: 2.0,
    approachSpeed: 0.8,
    hasLandingSpace: true,
    hasTopSpace: true,
    headroomClear: true,
    anthropometry: p,
  });
  assert.equal(pelvisSlowClimb.tier, 'pelvis');
  assert.equal(pelvisSlowClimb.action, 'one_hand_climb');

  const chest = evaluateAdaptiveObstacle({
    obstacleHeight: lm.chestHeight * 0.94,
    obstacleDepth: 1.4,
    obstacleWidth: 2.0,
    approachSpeed: 1.5,
    hasLandingSpace: true,
    hasTopSpace: true,
    headroomClear: true,
    anthropometry: p,
  });
  assert.equal(chest.tier, 'chest');
  assert.equal(chest.action, 'two_hand_mantle');

  const head = evaluateAdaptiveObstacle({
    obstacleHeight: lm.headHeight * 0.96,
    obstacleDepth: 1.1,
    obstacleWidth: 2.0,
    approachSpeed: 2.8,
    hasLandingSpace: true,
    hasTopSpace: true,
    headroomClear: true,
    anthropometry: p,
  });
  assert.equal(head.tier, 'head');
  assert.equal(head.action, 'jump_ledge_catch');
  assert.equal(head.reachable, true);

  const unreachable = evaluateAdaptiveObstacle({
    obstacleHeight: lm.jumpGrabReach + 1.2,
    obstacleDepth: 1.0,
    obstacleWidth: 2.0,
    approachSpeed: 2.0,
    hasLandingSpace: false,
    hasTopSpace: false,
    headroomClear: true,
    anthropometry: p,
  });
  assert.equal(unreachable.tier, 'above_head');
  assert.equal(unreachable.reachable, false);
  assert.equal(unreachable.action, 'blocked');
});

test('Adaptive obstacle solver scales thresholds with character height & limb proportions', () => {
  const shortChar = createAnthropometry(1.45, 0.85, 0.85);
  const tallLongLimb = createAnthropometry(2.15, 1.15, 1.20);

  // Same physical 0.84m waist rail is chest-high for short character, mid-thigh-high for tall character
  const shortDecision = evaluateAdaptiveObstacle({
    obstacleHeight: 0.84,
    obstacleDepth: 1.1,
    obstacleWidth: 2.0,
    approachSpeed: 1.5,
    hasLandingSpace: true,
    hasTopSpace: true,
    headroomClear: true,
    anthropometry: shortChar,
  });
  const tallDecision = evaluateAdaptiveObstacle({
    obstacleHeight: 0.84,
    obstacleDepth: 1.1,
    obstacleWidth: 2.0,
    approachSpeed: 1.5,
    hasLandingSpace: true,
    hasTopSpace: true,
    headroomClear: true,
    anthropometry: tallLongLimb,
  });

  assert.equal(shortDecision.tier, 'chest');
  assert.equal(shortDecision.action, 'two_hand_mantle');
  assert.equal(tallDecision.tier, 'mid_thigh');
  assert.equal(tallDecision.action, 'blocked');

  // Landing space missing blocks thin vault
  const noLanding = evaluateAdaptiveObstacle({
    obstacleHeight: 0.92,
    obstacleDepth: 0.20,
    obstacleWidth: 2.0,
    approachSpeed: 2.6,
    hasLandingSpace: false,
    hasTopSpace: false,
    headroomClear: true,
    anthropometry: DEFAULT_ANTHROPOMETRY,
  });
  assert.equal(noLanding.reachable, false);
  assert.equal(noLanding.action, 'blocked');
});

test('probeAdaptiveObstacle detects thin waist rail and deep chest ledge in CollisionWorld', () => {
  const world = new CollisionWorld();
  world.addOBB(0, -0.5, 0, 40, 1.0, 40, 0, 0, 0, 'floor', 0.9);
  // Thin 0.86m vault rail at z = 0.65 (cleanly within pelvis tier for 1.80m character)
  world.addOBB(0, 0.43, 0.65, 2.6, 0.86, 0.22, 0, 0, 0, 'wood', 0.9);

  const probe = createEmptyAdaptiveProbe(DEFAULT_ANTHROPOMETRY);
  probeAdaptiveObstacle(
    world,
    new THREE.Vector3(0, 0.92, 0),
    new THREE.Vector3(0, 0, 1),
    0,
    2.5,
    DEFAULT_ANTHROPOMETRY,
    probe
  );

  assert.equal(probe.found, true);
  assert.equal(probe.decision.tier, 'pelvis');
  assert.equal(probe.decision.action, 'vault');
  assert.equal(probe.decision.hasLandingSpace, true);
});

test('Walking, running and mantling have different proportional height thresholds', () => {
  const short = createAnthropometry(1.45, 0.85);
  const standard = DEFAULT_ANTHROPOMETRY;
  const tall = createAnthropometry(2.15, 1.15);
  assert.ok(maxUnassistedStepHeight(short) < maxUnassistedStepHeight(standard));
  assert.ok(maxUnassistedStepHeight(standard) < maxUnassistedStepHeight(tall));
  for (const anthropometry of [short, standard, tall]) {
    const max = maxUnassistedStepHeight(anthropometry);
    const evalHeight = (obstacleHeight: number, approachSpeed = 1) => evaluateAdaptiveObstacle({
      obstacleHeight, obstacleDepth: 1.2, obstacleWidth: 2, approachSpeed,
      hasLandingSpace: true, hasTopSpace: true, headroomClear: true, anthropometry,
    }).action;
    assert.match(evalHeight(max - 0.01), /^(high_step|weight_transfer_step_up)$/);
    assert.equal(evalHeight(max + 0.015), 'blocked');
    assert.equal(evalHeight(max + 0.015, 4), 'running_step_up');
    assert.equal(evalHeight(minAutomaticMantleHeight(anthropometry) + 0.01), 'two_hand_mantle');
  }
});
