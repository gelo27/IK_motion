import { LADDER_RUNG_LEG_PROFILE } from './LegPoseSolver';
import test from 'node:test';
import assert from 'node:assert/strict';
import * as THREE from 'three';
import {
  createLadderDef,
  getLadderWorldPoint,
  injectLadderImpulse,
  stepLadders,
  type LadderDef,
} from '../world/LadderBuilder';
import { CollisionWorld } from '../world/CollisionWorld';
import { createAnthropometry, DEFAULT_ANTHROPOMETRY } from './BiomechanicsConfig';
import { GaitController, classifyTerrainProbe } from './GaitController';
import { LadderLocomotion } from './LadderLocomotion';
import { RagdollPhysics } from './RagdollPhysics';

function makeArenaLadders(): LadderDef[] {
  return [
    createLadderDef({
      id: 'vertical_steel',
      kind: 'vertical_steel',
      bottomCenter: new THREE.Vector3(-13.6, 0.02, -5.8),
      topCenter: new THREE.Vector3(-13.6, 3.2, -5.8),
      outHoriz: new THREE.Vector3(0, 0, 1),
      width: 0.52,
      rungSpacing: 0.3,
      topDeckY: 3.2,
      bottomFloorY: 0.02,
      topExtensionHeight: 0.85,
    }),
    createLadderDef({
      id: 'angled_aluminum',
      kind: 'angled_aluminum',
      bottomCenter: new THREE.Vector3(-18.0, 0.02, -5.12),
      topCenter: new THREE.Vector3(-18.0, 2.4, -5.98),
      outHoriz: new THREE.Vector3(0, 0, 1),
      width: 0.5,
      rungSpacing: 0.28,
      topDeckY: 2.4,
      bottomFloorY: 0.02,
    }),
    createLadderDef({
      id: 'steep_ship',
      kind: 'steep_ship',
      bottomCenter: new THREE.Vector3(-21.6, 0.02, -4.88),
      topCenter: new THREE.Vector3(-21.6, 2.0, -5.98),
      outHoriz: new THREE.Vector3(0, 0, 1),
      width: 0.62,
      rungSpacing: 0.29,
      topDeckY: 2.0,
      bottomFloorY: 0.02,
      hasSideHandrails: true,
      handrailOutOffset: 0.62,
    }),
    createLadderDef({
      id: 'rope_ladder',
      kind: 'rope_ladder',
      bottomCenter: new THREE.Vector3(-26.45, 0.22, -5.66),
      topCenter: new THREE.Vector3(-26.45, 2.95, -5.66),
      outHoriz: new THREE.Vector3(0, 0, 1),
      width: 0.48,
      rungSpacing: 0.32,
      topDeckY: 2.95,
      bottomFloorY: 0.02,
      isFlexible: true,
    }),
  ];
}

test('createLadderDef builds 4 distinct ladders with valid right-handed coordinate frames', () => {
  const ladders = makeArenaLadders();
  assert.equal(ladders.length, 4);

  const [vert, angled, ship, rope] = ladders;
  assert.ok(vert.tiltRad < 0.02);
  assert.ok(vert.topExtensionHeight > 0.8);
  assert.ok(angled.tiltRad > 0.25 && angled.tiltRad < 0.45);
  assert.ok(ship.tiltRad > 0.4 && ship.hasSideHandrails && ship.handrailOutOffset > 0.5);
  assert.equal(rope.isFlexible, true);

  for (const lad of ladders) {
    assert.ok(lad.rungPositions.length >= 6);
    // Ensure quaternion has unit length and finite world points
    assert.ok(Math.abs(lad.baseQuat.length() - 1) < 1e-4);
    const pMid = getLadderWorldPoint(lad, lad.length * 0.5, 0.2, 0.05, new THREE.Vector3());
    assert.ok(Number.isFinite(pMid.x) && Number.isFinite(pMid.y) && Number.isFinite(pMid.z));
  }
});

test('Bottom climb progresses up rungs and completes ladder_top_out cleanly onto deck across all ladder types', () => {
  const ladders = makeArenaLadders();
  const dt = 1 / 120;

  for (const lad of ladders) {
    const loco = new LadderLocomotion();
    const startPelvis = lad.bottomCenter.clone().addScaledVector(lad.outHoriz, 0.45);
    startPelvis.y = lad.bottomFloorY + DEFAULT_ANTHROPOMETRY.standingPelvisHeight;
    const lFoot = startPelvis.clone().setY(lad.bottomFloorY + DEFAULT_ANTHROPOMETRY.footSoleOffset);
    const rFoot = lFoot.clone();

    const engaged = loco.tryEngage(
      [lad],
      startPelvis,
      new THREE.Vector3(0, 0, -1),
      lad.bottomFloorY,
      true,
      false,
      1.0,
      false,
      false,
      lad.climbFwd,
      1.0,
      Math.PI,
      DEFAULT_ANTHROPOMETRY,
      lFoot,
      rFoot
    );
    assert.equal(engaged, true, `Should engage ${lad.id} from bottom`);
    assert.equal(loco.phase, 'climbing');

    // On steep_ship, hands should reach outer side handrails, farther out along outNormal than vertical_steel
    loco.update(dt, DEFAULT_ANTHROPOMETRY, startPelvis, 1.0, 0);
    if (lad.kind === 'steep_ship') {
      assert.ok(Math.abs(loco.pose.lHandTarget.x - lad.bottomCenter.x) > lad.width * 0.45);
    }

    let sawTopOut = false;
    let completedTopOut = false;
    const curPelvis = loco.pose.targetPelvisPos.clone();
    const legReach = DEFAULT_ANTHROPOMETRY.thighLen + DEFAULT_ANTHROPOMETRY.shinLen;

    for (let step = 0; step < 650; step++) {
      const res = loco.update(dt, DEFAULT_ANTHROPOMETRY, curPelvis, 1.0, 0);
      curPelvis.copy(loco.pose.targetPelvisPos);
      const curState: string = loco.pose.locomotionState;
      if (curState === 'ladder_climb') {
        // Knees must point forward toward the ladder without backward locking or spider-like sideways splay
        const lHipOut = -DEFAULT_ANTHROPOMETRY.hipHalfWidth;
        const rHipOut = DEFAULT_ANTHROPOMETRY.hipHalfWidth;
        const lKneeOut = (loco.pose.lKneeTarget.x - curPelvis.x) * lad.climbRight.x +
          (loco.pose.lKneeTarget.z - curPelvis.z) * lad.climbRight.z - lHipOut;
        const rKneeOut = (loco.pose.rKneeTarget.x - curPelvis.x) * lad.climbRight.x +
          (loco.pose.rKneeTarget.z - curPelvis.z) * lad.climbRight.z - rHipOut;
        const lKneeFwd = (loco.pose.lKneeTarget.x - curPelvis.x) * lad.climbFwd.x +
          (loco.pose.lKneeTarget.z - curPelvis.z) * lad.climbFwd.z;
        const rKneeFwd = (loco.pose.rKneeTarget.x - curPelvis.x) * lad.climbFwd.x +
          (loco.pose.rKneeTarget.z - curPelvis.z) * lad.climbFwd.z;
        const lKneeBendFwd = (loco.pose.lKneeTarget.x - (curPelvis.x + loco.pose.lFootTarget.x) * 0.5) * lad.climbFwd.x +
          (loco.pose.lKneeTarget.z - (curPelvis.z + loco.pose.lFootTarget.z) * 0.5) * lad.climbFwd.z;
        const rKneeBendFwd = (loco.pose.rKneeTarget.x - (curPelvis.x + loco.pose.rFootTarget.x) * 0.5) * lad.climbFwd.x +
          (loco.pose.rKneeTarget.z - (curPelvis.z + loco.pose.rFootTarget.z) * 0.5) * lad.climbFwd.z;
        assert.ok(lKneeBendFwd > 0.02 && rKneeBendFwd > 0.02, `${lad.id} knees should bend anatomically forward (step=${step}, l=${lKneeBendFwd.toFixed(3)}, r=${rKneeBendFwd.toFixed(3)})`);
        const minKneeFwd = -0.02 - lad.tiltRad * 0.14;
        assert.ok(lKneeFwd >= minKneeFwd && rKneeFwd >= minKneeFwd, `${lad.id} knees should not drag behind pelvis (step=${step}, l=${lKneeFwd.toFixed(3)}, r=${rKneeFwd.toFixed(3)})`);
        assert.ok(
          Math.abs(lKneeOut) < 0.12 && Math.abs(rKneeOut) < 0.12,
          `${lad.id} knees must not splay sideways like a spider (lOut=${lKneeOut.toFixed(3)}, rOut=${rKneeOut.toFixed(3)})`
        );

        // Feet must not fold up unrealistically close into pelvis
        const lDrop = curPelvis.y - loco.pose.lFootTarget.y;
        const rDrop = curPelvis.y - loco.pose.rFootTarget.y;
        assert.ok(
          lDrop >= legReach * 0.36 && rDrop >= legReach * 0.36,
          `${lad.id} foot folded too tightly into pelvis at step ${step} (lDrop=${lDrop.toFixed(3)}, rDrop=${rDrop.toFixed(3)})`
        );
      }
      if (curState === 'ladder_top_out') {
        sawTopOut = true;
      }
      if (res.completedTopOut) {
        completedTopOut = true;
        break;
      }
    }

    assert.equal(sawTopOut, true, `${lad.id} should enter ladder_top_out at top`);
    assert.equal(completedTopOut, true, `${lad.id} should finish ladder_top_out cleanly`);
    assert.equal(loco.active, false);
    // Feet & pelvis end on top deck behind the edge (z < -6.00)
    assert.ok(loco.pose.targetPelvisPos.y > lad.topDeckY + 0.7);
    assert.ok(loco.pose.lFootTarget.z < -6.0, `${lad.id} left foot should land on top deck (got z=${loco.pose.lFootTarget.z})`);
    assert.ok(loco.pose.rFootTarget.z < -6.0, `${lad.id} right foot should land on top deck (got z=${loco.pose.rFootTarget.z})`);
  }
});

test('Top-entry mount (ladder_mount_top) turns 180 deg, mounts upper rungs, climbs down, and dismounts at bottom', () => {
  const ladders = makeArenaLadders();
  const dt = 1 / 120;

  for (const lad of ladders) {
    const loco = new LadderLocomotion();
    // Stand on top platform behind edge facing +Z (outHoriz, yaw = 0) walking toward ladder drop
    const startPelvis = lad.topCenter.clone().addScaledVector(lad.climbFwd, 0.55);
    startPelvis.y = lad.topDeckY + DEFAULT_ANTHROPOMETRY.standingPelvisHeight;
    const lFoot = startPelvis.clone().setY(lad.topDeckY + DEFAULT_ANTHROPOMETRY.footSoleOffset);
    const rFoot = lFoot.clone();

    const engaged = loco.tryEngage(
      [lad],
      startPelvis,
      new THREE.Vector3(0, 0, 1.2),
      lad.topDeckY,
      true,
      false,
      1.0,
      false,
      false,
      lad.outHoriz,
      1.0,
      0, // facing +Z away from platform toward drop
      DEFAULT_ANTHROPOMETRY,
      lFoot,
      rFoot
    );
    assert.equal(engaged, true, `Should engage top-mount on ${lad.id}`);
    assert.equal(loco.phase, 'mount_top');
    assert.equal(loco.pose.locomotionState, 'ladder_mount_top');

    const curPelvis = startPelvis.clone();
    let transitionedToClimbing = false;
    let sawDescendState = false;
    let dismountedBottom = false;

    for (let step = 0; step < 900; step++) {
      // Once mount_top completes and enters climbing, hold down (-1) to descend
      const curPhase: string = loco.phase;
      const vertCmd = curPhase === 'mount_top' ? 0 : -1.0;
      const res = loco.update(dt, DEFAULT_ANTHROPOMETRY, curPelvis, vertCmd, 0);
      curPelvis.copy(loco.pose.targetPelvisPos);

      assert.ok(
        Number.isFinite(loco.pose.lHandTarget.y) && Number.isFinite(loco.pose.rFootTarget.y),
        `Pose targets must remain finite on ${lad.id}`
      );

      const nextPhase: string = loco.phase;
      const nextState: string = loco.pose.locomotionState;
      if (nextPhase === 'climbing') {
        transitionedToClimbing = true;
      }
      if (nextState === 'ladder_descend') {
        sawDescendState = true;
      }
      if (res.dismountedBottom) {
        dismountedBottom = true;
        break;
      }
    }

    assert.equal(transitionedToClimbing, true, `${lad.id} mount_top should hand off into climbing`);
    assert.equal(sawDescendState, true, `${lad.id} should enter ladder_descend state`);
    assert.equal(dismountedBottom, true, `${lad.id} should dismount cleanly at bottom`);
    assert.ok(Math.abs(Math.sin(loco.currentYaw - Math.atan2(lad.climbFwd.x, lad.climbFwd.z))) < 0.05);
    assert.ok(Math.abs(loco.pose.lFootTarget.y - (lad.bottomFloorY + DEFAULT_ANTHROPOMETRY.footSoleOffset)) < 0.05);
  }
});

test('Eligible straight-rail ladders support fast outer-rail sliding (ladder_slide) with mid-ladder recovery', () => {
  const [vert, angled, ship, rope] = makeArenaLadders();
  const dt = 1 / 120;

  // 1. Eligible ladders slide fast with hands & boots aligned along outer vertical rails
  for (const lad of [vert, angled]) {
    assert.equal(lad.supportsRailSlide, true);
    const loco = new LadderLocomotion();
    const midS = lad.length * 0.78;
    const midPelvis = getLadderWorldPoint(lad, midS, 0, 0.40, new THREE.Vector3());
    const footPos = midPelvis.clone().add(new THREE.Vector3(0, -0.7, 0));

    const engaged = loco.tryEngage(
      [lad],
      midPelvis,
      new THREE.Vector3(),
      lad.bottomFloorY,
      false,
      false,
      1.0,
      false,
      false,
      lad.climbFwd,
      1.0,
      Math.atan2(lad.climbFwd.x, lad.climbFwd.z),
      DEFAULT_ANTHROPOMETRY,
      footPos,
      footPos
    );
    assert.equal(engaged, true, `Should engage ${lad.id} mid-ladder`);

    const curPelvis = loco.pose.targetPelvisPos.clone();
    let slideFrames = 0;
    let sawSlideEvent = false;
    let dismounted = false;

    for (let step = 0; step < 120; step++) {
      const res = loco.update(dt, DEFAULT_ANTHROPOMETRY, curPelvis, -1.0, 0, true);
      curPelvis.copy(loco.pose.targetPelvisPos);
      if (res.dismountedBottom) {
        dismounted = true;
        break;
      }
      assert.equal(loco.phase, 'sliding');
      assert.equal(loco.pose.locomotionState, 'ladder_slide');
      slideFrames++;
      if (loco.pose.slideEvent) sawSlideEvent = true;

      // Both hands and both boots brace against outer side rails
      assert.ok(
        Math.abs(loco.pose.lHandTarget.x - lad.bottomCenter.x) > lad.width * 0.45 &&
        Math.abs(loco.pose.rHandTarget.x - lad.bottomCenter.x) > lad.width * 0.45,
        `${lad.id} hands should grip outer vertical rails during slide`
      );
      assert.ok(
        Math.abs(loco.pose.lFootTarget.x - lad.bottomCenter.x) > lad.width * 0.46 &&
        Math.abs(loco.pose.rFootTarget.x - lad.bottomCenter.x) > lad.width * 0.46,
        `${lad.id} boots should clamp onto outer vertical rails during slide (step=${step})`
      );
      assert.ok(loco.pose.lFootRoll > 0.15 && loco.pose.rFootRoll < -0.15);
    }

    assert.ok(slideFrames >= 30, `${lad.id} should slide for multiple frames`);
    assert.equal(sawSlideEvent, true, `${lad.id} should emit rail friction audio event`);
    assert.equal(dismounted, true, `${lad.id} fast rail slide should reach bottom within 1 second`);

    // Mid-ladder catch: releasing Sprint transitions cleanly back onto rungs
    const catchLoco = new LadderLocomotion();
    catchLoco.tryEngage(
      [lad],
      midPelvis,
      new THREE.Vector3(),
      lad.bottomFloorY,
      false,
      false,
      1.0,
      false,
      false,
      lad.climbFwd,
      1.0,
      Math.atan2(lad.climbFwd.x, lad.climbFwd.z),
      DEFAULT_ANTHROPOMETRY,
      footPos,
      footPos
    );
    const catchPelvis = catchLoco.pose.targetPelvisPos.clone();
    for (let s = 0; s < 35; s++) {
      const res = catchLoco.update(dt, DEFAULT_ANTHROPOMETRY, catchPelvis, -1.0, 0, true);
      catchPelvis.copy(catchLoco.pose.targetPelvisPos);
      assert.equal(res.dismountedBottom, false);
    }
    assert.equal(catchLoco.phase, 'sliding');

    catchLoco.update(dt, DEFAULT_ANTHROPOMETRY, catchPelvis, -1.0, 0, false);
    assert.equal(catchLoco.phase, 'climbing');
    assert.equal(catchLoco.pose.locomotionState, 'ladder_descend');
    assert.equal(catchLoco.pose.lFootRoll, 0);
    assert.equal(catchLoco.pose.rFootRoll, 0);
  }

  // 2. Ineligible ladders (steep_ship with handrails, rope_ladder) never enter ladder_slide
  for (const lad of [ship, rope]) {
    assert.equal(lad.supportsRailSlide, false);
    const loco = new LadderLocomotion();
    const midPelvis = getLadderWorldPoint(lad, lad.length * 0.72, 0, 0.42, new THREE.Vector3());
    const footPos = midPelvis.clone().add(new THREE.Vector3(0, -0.7, 0));
    loco.tryEngage(
      [lad],
      midPelvis,
      new THREE.Vector3(),
      lad.bottomFloorY,
      false,
      false,
      1.0,
      false,
      false,
      lad.climbFwd,
      1.0,
      Math.atan2(lad.climbFwd.x, lad.climbFwd.z),
      DEFAULT_ANTHROPOMETRY,
      footPos,
      footPos
    );
    const res = loco.update(dt, DEFAULT_ANTHROPOMETRY, midPelvis, -1.0, 0, true);
    assert.equal(res.dismountedBottom, false);
    assert.equal(loco.phase, 'climbing');
    assert.equal(loco.pose.locomotionState, 'ladder_descend');
  }
});

test('Rope ladder responds dynamically to impulses and jumpOff launches character away cleanly', () => {
  const [, , , rope] = makeArenaLadders();
  const loco = new LadderLocomotion();
  const dt = 1 / 120;

  const pBefore = getLadderWorldPoint(rope, rope.length * 0.4, 0, 0, new THREE.Vector3());
  injectLadderImpulse(rope, -0.8, 0.35, -0.08);
  for (let i = 0; i < 20; i++) {
    stepLadders([rope], dt);
  }
  const pSwayed = getLadderWorldPoint(rope, rope.length * 0.4, 0, 0, new THREE.Vector3());
  assert.ok(pSwayed.distanceTo(pBefore) > 0.05, 'Flexible rope ladder rungs should displace under sway impulse');

  const startPelvis = rope.bottomCenter.clone().addScaledVector(rope.outHoriz, 0.45);
  startPelvis.y = rope.bottomFloorY + DEFAULT_ANTHROPOMETRY.standingPelvisHeight;
  const engaged = loco.tryEngage(
    [rope],
    startPelvis,
    new THREE.Vector3(),
    rope.bottomFloorY,
    false,
    false,
    1.0,
    false,
    false,
    rope.climbFwd,
    1.0,
    Math.PI,
    DEFAULT_ANTHROPOMETRY,
    startPelvis,
    startPelvis
  );
  assert.equal(engaged, true);

  const launchVel = new THREE.Vector3();
  loco.jumpOff(launchVel);
  assert.equal(loco.active, false);
  assert.ok(launchVel.dot(rope.outHoriz) > 2.0, 'jumpOff should push character outward away from ladder');
  assert.ok(launchVel.y > 4.5, 'jumpOff should provide upward impulse');
});

test('GaitController + RagdollPhysics integrate ladder climbing frame cleanly without NaN or collapse', () => {
  const world = new CollisionWorld();
  world.addOBB(0, -0.5, 0, 60, 1.0, 60, 0, 0, 0, 'floor', 0.9);
  const [vert] = makeArenaLadders();

  const ragdoll = new RagdollPhysics();
  const gait = new GaitController();
  const dt = 1 / 120;

  const startX = vert.bottomCenter.x;
  const startZ = vert.bottomCenter.z + 0.45;
  ragdoll.resetAt(startX, 0.02, startZ, Math.PI);
  gait.resetAt(ragdoll.lFoot.pos, ragdoll.rFoot.pos, ragdoll.lKnee.pos, ragdoll.rKnee.pos);

  const engaged = gait.ladder.tryEngage(
    [vert],
    ragdoll.pelvis.pos,
    ragdoll.pelvis.vel,
    0.02,
    true,
    false,
    1.0,
    false,
    false,
    vert.climbFwd,
    1.0,
    Math.PI,
    ragdoll.anthropometry,
    ragdoll.lFoot.pos,
    ragdoll.rFoot.pos
  );
  assert.equal(engaged, true);

  const terrain = classifyTerrainProbe(0.02, 0.02, 0.02, 1, 1);
  const initialPelvisY = ragdoll.pelvis.pos.y;

  for (let i = 0; i < 120; i++) {
    gait.ladder.update(dt, ragdoll.anthropometry, ragdoll.pelvis.pos, 1.0, 0);
    const out = gait.applyLadderPose(gait.ladder.pose, terrain, dt);
    assert.equal(out.ladderActive, true);
    assert.equal(out.locomotionState, 'ladder_climb');
    assert.equal(out.legContactIntent?.profile, LADDER_RUNG_LEG_PROFILE);
    assert.equal(out.legContactIntent.leftPlanted, gait.ladder.activeLimb !== 3);
    assert.equal(out.legContactIntent.rightPlanted, gait.ladder.activeLimb !== 1);

    ragdoll.applyActiveLocomotionForces(
      dt,
      18.0,
      1.0,
      0,
      0,
      out,
      gait.left.targetPos,
      gait.left.footVel,
      gait.left.kneeTarget,
      gait.left.kneeVel,
      gait.right.targetPos,
      gait.right.footVel,
      gait.right.kneeTarget,
      gait.right.kneeVel,
      false,
      false
    );
    ragdoll.integrateAndSolve(dt, 18.0, world, gait.pelvisTwist, gait.shoulderTwist, gait.pelvicList, i * 8, undefined, true, true);

    const a = ragdoll.updateAnchors(gait.pelvisTwist, gait.shoulderTwist, gait.pelvicList);
    const kneeSplayL = Math.abs(
      (ragdoll.lKnee.pos.x - a.lHip.x) * a.right.x + (ragdoll.lKnee.pos.z - a.lHip.z) * a.right.z
    );
    const kneeSplayR = Math.abs(
      (ragdoll.rKnee.pos.x - a.rHip.x) * a.right.x + (ragdoll.rKnee.pos.z - a.rHip.z) * a.right.z
    );
    assert.ok(kneeSplayL < 0.12 && kneeSplayR < 0.12, `Simulated knees should not bow sideways (L=${kneeSplayL.toFixed(3)}, R=${kneeSplayR.toFixed(3)})`);
  }

  assert.ok(Number.isFinite(ragdoll.pelvis.pos.y));
  assert.ok(ragdoll.pelvis.pos.y > initialPelvisY + 0.45, 'Physical pelvis should ascend ladder smoothly');
});

test('Long ladders keep both feet stepping through the entire ascent instead of dragging them behind the pelvis', () => {
  const p = DEFAULT_ANTHROPOMETRY;
  for (const height of [5.8, 12, 20]) {
    const lad = createLadderDef({
      id: 'long_test', kind: 'vertical_steel',
      bottomCenter: new THREE.Vector3(0, 0.02, 0),
      topCenter: new THREE.Vector3(0, height, 0),
      outHoriz: new THREE.Vector3(0, 0, 1),
      width: 0.52, rungSpacing: 0.30, topDeckY: height,
      bottomFloorY: 0.02, topExtensionHeight: 0.85,
    });
    const loco = new LadderLocomotion();
    const pelvis = new THREE.Vector3(0, 0.02 + p.standingPelvisHeight, 0.45);
    const foot = pelvis.clone().setY(0.02 + p.footSoleOffset);
    assert.ok(loco.tryEngage([lad], pelvis, new THREE.Vector3(0, 0, -1), 0.02,
      true, false, 1, false, false, lad.climbFwd, 1, Math.PI, p, foot, foot));
    let completed = false;
    const steps = [0, 0];
    for (let frame = 0; frame < 6000; frame++) {
      const result = loco.update(1 / 120, p, pelvis, 1, 0);
      pelvis.copy(loco.pose.targetPelvisPos);
      if (loco.phase === 'climbing') {
        for (const [j, limb, target] of [[0, 1, loco.pose.rFootTarget], [1, 3, loco.pose.lFootTarget]] as const) {
          if (loco.activeLimb === limb) continue;
          const goal = loco['limbPlantedPos'][limb];
          assert.ok(target.distanceTo(goal) < 0.10, `${height}m foot ${j} lost reachable rung at ${frame}`);
        }
        if (loco.pose.rungEventStrength === 0.65) steps[loco.lastLimb === 1 ? 0 : 1]++;
      }
      if (result.completedTopOut) { completed = true; break; }
    }
    assert.ok(completed, `${height}m ladder must complete`);
    assert.ok(steps.every(n => n >= Math.floor(height / 0.60) - 2), `Both feet must advance throughout the climb: ${steps}`);
  }
});

test('Rail sliding and returning to rung descent maintain anatomically ordered physical limbs', () => {
  const world = new CollisionWorld();
  world.addOBB(0, -0.5, 0, 60, 1, 60, 0, 0, 0, 'floor', 0.9);
  for (const lad of makeArenaLadders().filter(l => l.supportsRailSlide)) {
    const ragdoll = new RagdollPhysics();
    const gait = new GaitController();
    const p = ragdoll.anthropometry;
    const pos = getLadderWorldPoint(lad, lad.length * 0.85, 0, 0.40, new THREE.Vector3());
    const yaw = Math.atan2(lad.climbFwd.x, lad.climbFwd.z);
    ragdoll.resetAt(pos.x, pos.y - p.standingPelvisHeight, pos.z, yaw);
    gait.resetAt(ragdoll.lFoot.pos, ragdoll.rFoot.pos, ragdoll.lKnee.pos, ragdoll.rKnee.pos);
    ragdoll.grounded = false;
    assert.ok(gait.ladder.tryEngage([lad], ragdoll.pelvis.pos, ragdoll.pelvis.vel, lad.bottomFloorY,
      false, false, 1, false, false, lad.climbFwd, 1, yaw, p, ragdoll.lFoot.pos, ragdoll.rFoot.pos));
    const terrain = classifyTerrainProbe(0.02, 0.02, 0.02, 1, 1);
    let slide = false, caught = false;
    for (let i = 0; i < 140; i++) {
      const dt = 1 / 120;
      gait.ladder.update(dt, p, ragdoll.pelvis.pos, i < 8 ? 0 : -1, 0, i >= 8 && i < 35);
      if (!gait.ladder.active) break;
      const out = gait.applyLadderPose(gait.ladder.pose, terrain, dt);
      if (out.locomotionState === 'ladder_slide') slide = true;
      if (slide && out.locomotionState === 'ladder_descend') caught = true;
      ragdoll.applyActiveLocomotionForces(dt, 18, 1, 0, 0, out, gait.left.targetPos, gait.left.footVel,
        gait.left.kneeTarget, gait.left.kneeVel, gait.right.targetPos, gait.right.footVel,
        gait.right.kneeTarget, gait.right.kneeVel, false, false);
      ragdoll.integrateAndSolve(dt, 18, world, gait.pelvisTwist, gait.shoulderTwist, gait.pelvicList, i * 8, undefined, true, true);
      for (const [left, right] of [[ragdoll.lHand, ragdoll.rHand], [ragdoll.lElbow, ragdoll.rElbow],
        [ragdoll.lFoot, ragdoll.rFoot], [ragdoll.lKnee, ragdoll.rKnee]]) {
        assert.ok(right.pos.clone().sub(left.pos).dot(lad.climbRight) > 0, `${lad.id} limb ordering at frame ${i}`);
      }
    }
    assert.ok(slide && caught, `${lad.id} must slide and catch the rungs`);
  }
});

test('Normal ascent follows each rung, Shift speeds up within reach, and descent keeps existing stride', () => {
  const climb = (height: number, spacing: number, direction: -1 | 1, legRatio = 1, sprint = false) => {
    const p = createAnthropometry(height, legRatio);
    const ladder = createLadderDef({
      id: 'stride_test', kind: 'vertical_steel',
      bottomCenter: new THREE.Vector3(0, 0, 0), topCenter: new THREE.Vector3(0, 6, 0),
      outHoriz: new THREE.Vector3(0, 0, 1), width: 0.52, rungSpacing: spacing,
      bottomFloorY: 0, topDeckY: 6, topExtensionHeight: 0.85,
    });
    const topMount = direction < 0;
    const loco = new LadderLocomotion();
    const pelvis = topMount
      ? ladder.topCenter.clone().addScaledVector(ladder.climbFwd, 0.55)
      : new THREE.Vector3(0, 0, 0.45);
    const floor = topMount ? ladder.topDeckY : 0;
    pelvis.y = floor + p.standingPelvisHeight;
    const foot = pelvis.clone().setY(floor + p.footSoleOffset);
    const approach = topMount ? ladder.outHoriz : ladder.climbFwd;
    assert.ok(loco.tryEngage([ladder], pelvis, approach.clone(), floor, true, false,
      1, false, false, approach, 1, topMount ? 0 : Math.PI, p, foot, foot));
    let completed = false, longest = 0, footMoves = 0, maxLockedError = 0, completedAt = 0;
    const previous = loco['limbRungIdx'].slice();
    for (let i = 0; i < 2400; i++) {
      const wasClimbing = loco.phase === 'climbing';
      const result = loco.update(1 / 120, p, pelvis, loco.phase === 'mount_top' ? 0 : direction, 0, sprint);
      pelvis.copy(loco.pose.targetPelvisPos);
      if (wasClimbing && loco.phase === 'climbing') {
        for (const index of [1, 3] as const) {
          const now = loco['limbRungIdx'][index];
          const change = (now - previous[index]) * direction;
          if (change > 0) {
            assert.ok(change <= 2, 'can skip at most one rung');
            longest = Math.max(longest, change);
            footMoves++;
          }
          if (loco.activeLimb !== index && loco.progressS > 1.5 && loco.progressS < 4.5) {
            const target = index === 1 ? loco.pose.rFootTarget : loco.pose.lFootTarget;
            maxLockedError = Math.max(maxLockedError, target.distanceTo(loco['limbPlantedPos'][index]));
          }
        }
      }
      for (let limb = 0; limb < 4; limb++) previous[limb] = loco['limbRungIdx'][limb];
      if (result.completedTopOut || result.dismountedBottom) { completed = true; completedAt = i; break; }
    }
    assert.ok(completed && footMoves > 5, `height=${height}, spacing=${spacing}, direction=${direction}`);
    return { longest, maxLockedError, completedAt };
  };
  for (const dir of [1, -1] as const) {
    const short = climb(1.4, 0.30, dir);
    const tall = climb(2.2, 0.30, dir);
    const wide = climb(2.2, 0.42, dir);
    const shortLegs = climb(2.2, 0.34, dir, 0.8);
    assert.equal(short.longest, 1);
    assert.equal(tall.longest, dir > 0 ? 1 : 2);
    assert.equal(wide.longest, 1);
    assert.equal(shortLegs.longest, 1);
    if (dir > 0) {
      const shortFast = climb(1.4, 0.30, dir, 1, true);
      const tallFast = climb(2.2, 0.30, dir, 1, true);
      const wideFast = climb(2.2, 0.42, dir, 1, true);
      assert.equal(shortFast.longest, 1);
      assert.equal(tallFast.longest, 2);
      assert.equal(wideFast.longest, 1);
      assert.ok(shortFast.completedAt < short.completedAt);
      assert.ok(tallFast.completedAt < tall.completedAt * 0.85);
    }
    assert.ok([short, tall, wide, shortLegs].every(s => s.maxLockedError < 0.12),
      JSON.stringify({dir,short,tall,wide,shortLegs}));
  }
});

test('Ascent shifts onto the opposite support and flexes only the swinging ankle', () => {
  const [lad] = makeArenaLadders();
  const p = DEFAULT_ANTHROPOMETRY;
  const loco = new LadderLocomotion();
  const pelvis = lad.bottomCenter.clone().addScaledVector(lad.outHoriz, 0.45);
  pelvis.y = lad.bottomFloorY + p.standingPelvisHeight;
  const foot = pelvis.clone().setY(lad.bottomFloorY + p.footSoleOffset);
  assert.ok(loco.tryEngage([lad], pelvis, lad.climbFwd.clone(), lad.bottomFloorY,
    true, false, 1, false, false, lad.climbFwd, 1, Math.PI, p, foot, foot));
  let leftLoaded = false, rightLoaded = false, swingAnkles = 0;
  for (let i = 0; i < 550 && loco.phase === 'climbing'; i++) {
    const oldProgress = loco.progressS;
    const { completedTopOut } = loco.update(1 / 120, p, pelvis, 1, 0);
    pelvis.copy(loco.pose.targetPelvisPos);
    if (completedTopOut || loco.phase !== 'climbing') break;
    assert.ok(loco.progressS >= oldProgress);
    const { lFootPitchOffset, rFootPitchOffset, weightShift } = loco.pose;
    if (loco.activeLimb === 1 && loco.swingT > 0.55 && weightShift < -0.005) leftLoaded = true;
    if (loco.activeLimb === 3 && loco.swingT > 0.55 && weightShift > 0.005) rightLoaded = true;
    if (lFootPitchOffset < -0.02 || rFootPitchOffset < -0.02) {
      assert.ok(lFootPitchOffset === 0 || rFootPitchOffset === 0);
      swingAnkles++;
    }
  }
  assert.ok(leftLoaded && rightLoaded && swingAnkles > 10);
});
