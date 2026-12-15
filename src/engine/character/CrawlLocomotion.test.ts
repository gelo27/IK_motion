import test from 'node:test';
import assert from 'node:assert/strict';
import * as THREE from 'three';
import { DEFAULT_ANTHROPOMETRY } from './BiomechanicsConfig';
import { CrawlLocomotion, classifyCeilingStance } from './CrawlLocomotion';
import { CollisionWorld } from '../world/CollisionWorld';

test('classifyCeilingStance maps clearance intervals strictly gated by C crouch state', () => {
  const p = DEFAULT_ANTHROPOMETRY;

  // Without C crouch active, character never auto-crouches or auto-crawls
  assert.equal(classifyCeilingStance(Infinity, p, false).stance, 'stand');
  assert.equal(classifyCeilingStance(1.52, p, false).stance, 'stand');
  assert.equal(classifyCeilingStance(1.02, p, false).stance, 'stand');
  assert.equal(classifyCeilingStance(0.62, p, false).stance, 'stand');
  assert.equal(classifyCeilingStance(0.48, p, false).stance, 'stand');

  // With C crouch active: crouch in open air, kneel crawl under <1.22m, prone crawl under <0.78m
  assert.equal(classifyCeilingStance(Infinity, p, true).stance, 'crouch');
  assert.equal(classifyCeilingStance(1.52, p, true).stance, 'crouch');
  assert.equal(classifyCeilingStance(1.30, p, true).stance, 'crouch');
  assert.equal(classifyCeilingStance(1.02, p, true).stance, 'kneel_crawl');
  assert.equal(classifyCeilingStance(0.84, p, true).stance, 'kneel_crawl');
  assert.equal(classifyCeilingStance(0.62, p, true).stance, 'prone_crawl');
  assert.equal(classifyCeilingStance(0.48, p, true).stance, 'prone_crawl');

  const tiny = classifyCeilingStance(0.32, p, true);
  assert.equal(tiny.stance, 'prone_crawl');
  assert.equal(tiny.blocked, true);
});

test('CrawlLocomotion computePose respects overhead ceiling headroom and contralateral gait', () => {
  const world = new CollisionWorld();
  world.addOBB(0, -0.5, 0, 40, 1.0, 40);

  const crawl = new CrawlLocomotion();
  const fwd = new THREE.Vector3(0, 0, 1);
  const right = new THREE.Vector3(1, 0, 0);
  const pelvis = new THREE.Vector3(0, 0.45, 0);

  // Kneel crawl under 0.84m ceiling
  for (let i = 0; i < 60; i++) crawl.updateBlends('kneel_crawl', 1 / 60);
  const kneelPose = crawl.computePose(1 / 60, world, DEFAULT_ANTHROPOMETRY, pelvis, fwd, right, 0, 0.84, 1.2, 1.0, 1.0);
  const kneelChestY = kneelPose.pelvisY + kneelPose.chestOffset.y;
  const kneelHeadY = kneelChestY + kneelPose.headOffset.y;

  assert.ok(kneelChestY + 0.16 < 0.84, `Kneel chest top ${(kneelChestY + 0.16).toFixed(3)} must clear 0.84m`);
  assert.ok(kneelHeadY + 0.15 < 0.84, `Kneel head top ${(kneelHeadY + 0.15).toFixed(3)} must clear 0.84m`);
  assert.ok(kneelPose.lFootTarget.y >= 0.13 && kneelPose.rFootTarget.y >= 0.13);

  // Prone belly crawl under 0.48m ceiling
  for (let i = 0; i < 80; i++) crawl.updateBlends('prone_crawl', 1 / 60);
  pelvis.y = 0.16;
  const pronePose = crawl.computePose(1 / 60, world, DEFAULT_ANTHROPOMETRY, pelvis, fwd, right, 0, 0.48, 0.8, 1.0, 2.0);
  const proneChestY = pronePose.pelvisY + pronePose.chestOffset.y;
  const proneHeadY = proneChestY + pronePose.headOffset.y;

  assert.ok(pronePose.pelvisY + 0.14 < 0.48, `Prone pelvis top ${(pronePose.pelvisY + 0.14).toFixed(3)} must clear 0.48m`);
  assert.ok(proneChestY + 0.16 < 0.48, `Prone chest top ${(proneChestY + 0.16).toFixed(3)} must clear 0.48m`);
  assert.ok(proneHeadY + 0.15 < 0.48, `Prone head top ${(proneHeadY + 0.15).toFixed(3)} must clear 0.48m`);
  // Frog-leg knees bend outward from torso centerline rather than poking high toward ceiling
  assert.ok(pronePose.lKneeTarget.y + 0.085 < 0.44);
  assert.ok(Math.abs(pronePose.lKneeTarget.x) > DEFAULT_ANTHROPOMETRY.hipHalfWidth);
});

test('classifyCeilingStance disables crawling and blocks low ceilings while carrying a cube', () => {
  const p = DEFAULT_ANTHROPOMETRY;

  // Standing / open crouch remains allowed while carrying
  assert.equal(classifyCeilingStance(Infinity, p, false, true).stance, 'stand');
  assert.equal(classifyCeilingStance(1.52, p, true, true).stance, 'crouch');
  assert.equal(classifyCeilingStance(1.30, p, true, true).blocked, false);

  // Ceilings that normally require kneel_crawl or prone_crawl remain blocked from crawling when carrying
  const kneelHeight = classifyCeilingStance(1.02, p, true, true);
  assert.equal(kneelHeight.stance, 'crouch');
  assert.equal(kneelHeight.blocked, true);

  const proneHeight = classifyCeilingStance(0.62, p, true, true);
  assert.equal(proneHeight.stance, 'crouch');
  assert.equal(proneHeight.blocked, true);
});

