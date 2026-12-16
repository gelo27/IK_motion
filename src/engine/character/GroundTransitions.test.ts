import test from 'node:test';
import assert from 'node:assert/strict';
import { Vector3 } from 'three';
import { CollisionWorld } from '../world/CollisionWorld';
import { GaitController } from './GaitController';
import { GroundTransitions } from './GroundTransitions';
import { RagdollPhysics } from './RagdollPhysics';

const dt = 1 / 120;

test('start transfers weight opposite the free leg before acceleration and ignores stick noise', () => {
  const tr = new GroundTransitions();
  tr.update(dt, true, 0.06, 0, 0, false, -1);
  assert.equal(tr.state, null);
  tr.update(dt, true, 1, 0, 0, false, -1);
  assert.equal(tr.state, 'start_move');
  assert.ok(tr.shift > 0);
  assert.equal(tr.speedScale, 0);
  for (let i = 0; i < 30; i++) tr.update(dt, true, 1, 0, 0, false, -1);
  assert.equal(tr.speedScale, 1);
  assert.equal(tr.state, null);
});

test('held turn enters start, renewed input interrupts braking, loss of support cancels the action', () => {
  const tr = new GroundTransitions();
  let yaw = 0;
  for (let i = 0; i < 58; i++) {
    tr.update(dt, true, 1, Math.PI / 2 - yaw, 0, false, 1);
    yaw += tr.yawDelta;
  }
  assert.equal(tr.state, 'start_move');
  tr.update(dt, true, 0, 0, 5, true, -1);
  assert.equal(tr.state, 'hard_stop');
  tr.update(dt, true, 1, 0, 3, false, -1);
  assert.equal(tr.state, null);
  tr.update(dt, true, 0, 0, 2, false, -1);
  assert.equal(tr.state, 'stop');
  tr.update(dt, false, 0, 0, 2, false, -1);
  assert.equal(tr.state, null);
  assert.equal(tr.speedScale, 1);
});

for (const angle of [-Math.PI, Math.PI / 2, Math.PI]) {
  test('tapped turn plants alternating feet on flat ground, angle ' + angle, () => {
    const world = new CollisionWorld();
    world.addOBB(0, -0.5, 0, 40, 1, 40, 0, 0, 0, 'floor', 0.9);
    const body = new RagdollPhysics();
    const gait = new GaitController();
    body.resetAt(0, 0, 0, 0);
    gait.resetAt(body.lFoot.pos, body.rFoot.pos, body.lKnee.pos, body.rKnee.pos);
    const params = {walkSpeed:3.4, stepHeight:0.22, stiffness:1, gravity:18, ikFootLock:true,
      showIkDebug:false, quality:'auto' as const, soundEnabled:false, sweeperEnabled:false};
    const contacts: number[] = [];
    const tr = gait.transition;
    for (let i = 0; i < 120; i++) {
      tr.update(dt, true, i === 0 ? 1 : 0, angle, 0, false, 1);
      body.facingYaw += tr.yawDelta;
      const a = body.updateAnchors(gait.pelvisTwist, gait.shoulderTwist, gait.pelvicList);
      const out = gait.update(dt, world, params, body.pelvis.pos, body.pelvis.vel,
        a.lHip, a.rHip, a.lShoulder, a.rShoulder, a.fwd, a.right, new Vector3(), 0,
        tr.yawDelta / dt, true, 0, 0, 0, 0, false, 1, i * dt);
      if (tr.state) assert.equal(out.locomotionState, 'turn_in_place');
      assert.ok(!(gait.left.isSwing && gait.right.isSwing));
      for (const ev of out.stepEvents) contacts.push(ev.side);
    }
    assert.ok(Math.abs(body.facingYaw - angle) < 1e-6);
    assert.equal(contacts.length, Math.ceil(Math.abs(angle) / (Math.PI / 3)) + 1);
    for (let i = 1; i < contacts.length; i++) assert.equal(contacts[i], -contacts[i - 1]);
    for (const foot of [gait.left, gait.right]) {
      assert.ok(Math.cos(foot.yaw - angle) > Math.cos(0.10));
    }
    assert.ok(gait.left.locked && gait.right.locked);
  });
}

for (const running of [false, true]) {
  test('braking completes the leading step and collects the opposite foot, running=' + running, () => {
    const tr = new GroundTransitions();
    tr.update(dt, true, 1, 0, 2, false, -1);
    const steps = new Set<number>();
    let peak = 0;
    for (let i = 0; i < 65; i++) {
      tr.update(dt, true, 0, 0, running ? 5 : 2, running, -1);
      if (i === 0) assert.equal(tr.state, running ? 'hard_stop' : 'stop');
      if (tr.swingSide) steps.add(tr.swingSide);
      peak = Math.max(peak, tr.brake);
    }
    assert.deepEqual([...steps], [-1, 1]);
    assert.equal(peak, 1);
    assert.equal(tr.state, null);
    assert.equal(tr.brake, 0);
  });
}
