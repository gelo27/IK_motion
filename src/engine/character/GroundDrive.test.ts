import assert from 'node:assert/strict';
import test from 'node:test';
import { GroundDrive, groundDriveYaw } from './GroundDrive';

test('settled starts transfer weight briefly before full speed, but moving re-press is not delayed', () => {
  const drive = new GroundDrive();
  const dt = 1 / 120;
  for (let i = 0; i < 12; i++) drive.update(dt, 0, 0, true);
  const first = drive.update(dt, 1, 0, true);
  assert.ok(first > 0 && first < 0.15);
  for (let i = 0; i < 13; i++) drive.update(dt, 1, 0.8, true);
  assert.ok(drive.update(dt, 1, 1.2, true) > 0.8);
  for (let i = 0; i < 12; i++) drive.update(dt, 1, 2.2, true);
  drive.update(dt, 0, 1.3, true);
  assert.equal(drive.update(dt, 1, 1.3, true), 1);
});

test('non-pivot ground drive cannot point straight sideways or snap past a yaw wrap', () => {
  assert.ok(groundDriveYaw(0, Math.PI / 2) < 0.30);
  const yaw = 3.12;
  assert.ok(groundDriveYaw(yaw, -3.12) > yaw);
  assert.equal(groundDriveYaw(0.3, 0.4), 0.4);
});
