import test from 'node:test';
import assert from 'node:assert/strict';
import { sanitizeSimulationParams } from '../presets';
import { useMobileQuality } from '../SimulationEngine';
import { RagdollPhysics } from './RagdollPhysics';
import { CollisionWorld } from '../world/CollisionWorld';

test('legacy switches are ignored without losing ordinary controls', () => {
  const defaults = {
    walkSpeed: 3.4, stepHeight: 0.22, stiffness: 1, gravity: 18, ikFootLock: true,
    showIkDebug: false, quality: 'auto' as const, soundEnabled: true, sweeperEnabled: false,
  };
  const old = {
    advancedBodyIK: false, dynamicWeightTransfer: false, recoverySteps: false,
    proceduralLookAt: false, secondaryMotion: false, animationLod: false,
  };
  const restored = sanitizeSimulationParams({...old, walkSpeed: 4, soundEnabled: false}, defaults);
  for (const key of Object.keys(old)) assert.ok(!(key in restored));
  assert.equal(restored.walkSpeed, 4);
  assert.equal(restored.soundEnabled, false);
});

test('animation and graphics share automatic mobile selection and explicit overrides', () => {
  assert.equal(useMobileQuality('auto', true), true);
  assert.equal(useMobileQuality('auto', false), false);
  assert.equal(useMobileQuality('mobile', false), true);
  assert.equal(useMobileQuality('high', true), false);
});

test('active contact projection corrects crossed knees and a folded neck after world contacts', () => {
  const body = new RagdollPhysics();
  const world = new CollisionWorld();
  body.resetAt(0, 0.02, 0, 0);
  body.updateAnchors(0, 0, 0);
  body.lKnee.pos.set(-0.093, 0.636, 0.396);
  body.rKnee.pos.set(-0.096, 0.302, -0.100);
  body.pelvis.pos.set(0, 0.31, 0);
  body.chest.pos.set(-0.048, 0.16, -0.364);
  body.head.pos.set(-0.136, 0.359, -0.448);
  world.addOBB(0, -0.5, 0, 10, 1, 10, 0, 0, 0, 'floor', 0.9);
  body['resolveActiveContacts'](world);
  assert.ok(body.rKnee.pos.x - body.lKnee.pos.x > 0.06);
  const neck = body.head.pos.clone().sub(body.chest.pos).normalize();
  const spine = body.chest.pos.clone().sub(body.pelvis.pos).normalize();
  assert.ok(neck.dot(spine) >= 0.33);
  assert.ok(body.chest.pos.y >= body.chest.r - 1e-5);
});
