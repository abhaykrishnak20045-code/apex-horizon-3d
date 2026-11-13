import test from 'node:test';
import assert from 'node:assert/strict';
import {
  CAMERA_DEFAULTS,
  applyCameraOrbitDrag,
  applyCameraZoom,
  createInitialCameraRigState,
  resetCameraBehindCar,
  stepCameraRig,
} from './cameraRig';

test('third-person camera starts behind (+Z) and slightly above (+Y) the car', () => {
  const cam = createInitialCameraRigState(0, 0.54, 0);
  assert.ok(cam.posZ > 3.5, 'Camera should be behind car (+Z)');
  assert.ok(cam.posY > 1.5, 'Camera should be above car (+Y)');
  assert.ok(Math.abs(cam.posX) < 0.01, 'Camera should be centered behind car');
  assert.ok(cam.lookY > 0.54, 'Camera looks toward car body');
});

test('camera orbit clamps pitch above ground and zoom within bounds', () => {
  const cam = createInitialCameraRigState(0, 0.54, 0);
  applyCameraOrbitDrag(cam, 120, -10000);
  assert.equal(cam.orbitPitch, CAMERA_DEFAULTS.minPitch);

  applyCameraOrbitDrag(cam, 0, 10000);
  assert.equal(cam.orbitPitch, CAMERA_DEFAULTS.maxPitch);

  applyCameraZoom(cam, -5000);
  assert.equal(cam.distance, CAMERA_DEFAULTS.minDistance);

  applyCameraZoom(cam, 5000);
  assert.equal(cam.distance, CAMERA_DEFAULTS.maxDistance);
});

test('camera smoothly follows car and auto-returns behind car after release', () => {
  const cam = createInitialCameraRigState(0, 0.54, 0);
  applyCameraOrbitDrag(cam, 200, 30);
  assert.notEqual(cam.orbitYaw, 0);

  // Step past return delay
  for (let i = 0; i < 120; i++) {
    stepCameraRig(cam, 0, 0.54, -20, 0.05);
  }

  assert.ok(Math.abs(cam.orbitYaw) < 0.05, 'Camera yaw should damp back toward behind-car angle');
  assert.ok(cam.posZ < -10, 'Camera should follow car forward to z = -20');
  assert.ok(cam.lookZ < -18, 'Look target should track car z = -20');

  resetCameraBehindCar(cam);
  assert.equal(cam.orbitYaw, 0);
  assert.equal(cam.distance, CAMERA_DEFAULTS.baseDistance);
});
