import test from 'node:test';
import assert from 'node:assert/strict';
import RAPIER from '@dimforge/rapier3d-compat';
import { CAR_CONFIG, SUSPENSION_CONFIG } from '../worldConfig';
import {
  DEFAULT_SUSPENSION_PARAMS,
  SuspensionParams,
  WheelRayHit,
  computeAntiRollForces,
  computeSpringAndDamperForce,
  createDefaultFourWheels,
  solveSuspensionForces,
  updateWheelFromRayHit,
} from './suspension';

test('suspension settles to stable equilibrium under 1380 kg vehicle weight', () => {
  const wheels = createDefaultFourWheels();
  const params = DEFAULT_SUSPENSION_PARAMS;
  const mass = CAR_CONFIG.massKg;
  const gravity = 9.81;
  const dt = 1 / 120;

  // Simulate 1-DOF vertical body drop from spawnY = 0.62 onto level road at y = 0
  let bodyY = CAR_CONFIG.spawnY;
  let bodyVelY = 0;

  for (let step = 0; step < 600; step++) {
    const hits: [WheelRayHit, WheelRayHit, WheelRayHit, WheelRayHit] = [
      {
        distance: bodyY + wheels[0].hardpointLocal.y,
        point: { x: wheels[0].hardpointLocal.x, y: 0, z: wheels[0].hardpointLocal.z },
        normal: { x: 0, y: 1, z: 0 },
      },
      {
        distance: bodyY + wheels[1].hardpointLocal.y,
        point: { x: wheels[1].hardpointLocal.x, y: 0, z: wheels[1].hardpointLocal.z },
        normal: { x: 0, y: 1, z: 0 },
      },
      {
        distance: bodyY + wheels[2].hardpointLocal.y,
        point: { x: wheels[2].hardpointLocal.x, y: 0, z: wheels[2].hardpointLocal.z },
        normal: { x: 0, y: 1, z: 0 },
      },
      {
        distance: bodyY + wheels[3].hardpointLocal.y,
        point: { x: wheels[3].hardpointLocal.x, y: 0, z: wheels[3].hardpointLocal.z },
        normal: { x: 0, y: 1, z: 0 },
      },
    ];

    solveSuspensionForces(wheels, hits, dt, params);

    const totalUpward = wheels.reduce((sum, w) => sum + w.totalForce, 0);
    const accelY = (totalUpward - mass * gravity) / mass;
    bodyVelY += accelY * dt;
    bodyY += bodyVelY * dt;
  }

  assert.ok(
    Math.abs(bodyY - CAR_CONFIG.restingBodyY) < 0.002,
    `Expected equilibrium bodyY ≈ ${CAR_CONFIG.restingBodyY}, got ${bodyY}`,
  );
  assert.ok(Math.abs(bodyVelY) < 0.005, `Expected settled velocity ≈ 0, got ${bodyVelY}`);
  for (const w of wheels) {
    assert.equal(w.grounded, true);
    assert.ok(Math.abs(w.compression - 0.09) < 0.002);
    assert.ok(Math.abs(w.hubLocalY - CAR_CONFIG.wheelYOffset) < 0.002);
  }
});

test('equal left and right compression on a level road produces zero anti-roll force', () => {
  const wheels = createDefaultFourWheels();
  const levelHitDist = CAR_CONFIG.restingBodyY + DEFAULT_SUSPENSION_PARAMS.anchorLocalY;
  const hits: [WheelRayHit, WheelRayHit, WheelRayHit, WheelRayHit] = [
    { distance: levelHitDist, point: { x: -0.87, y: 0, z: -1.32 }, normal: { x: 0, y: 1, z: 0 } },
    { distance: levelHitDist, point: { x: 0.87, y: 0, z: -1.32 }, normal: { x: 0, y: 1, z: 0 } },
    { distance: levelHitDist, point: { x: -0.87, y: 0, z: 1.32 }, normal: { x: 0, y: 1, z: 0 } },
    { distance: levelHitDist, point: { x: 0.87, y: 0, z: 1.32 }, normal: { x: 0, y: 1, z: 0 } },
  ];

  solveSuspensionForces(wheels, hits, 1 / 120);

  assert.equal(wheels[0].compression, wheels[1].compression);
  assert.equal(wheels[2].compression, wheels[3].compression);
  assert.equal(wheels[0].antiRollForce, 0);
  assert.equal(wheels[1].antiRollForce, 0);
  assert.equal(wheels[2].antiRollForce, 0);
  assert.equal(wheels[3].antiRollForce, 0);
});

test('individual wheels compress independently when one wheel encounters a raised surface', () => {
  const wheels = createDefaultFourWheels();
  const levelDist = 0.7; // 0.09 m compression
  const bumpDist = 0.64; // 0.15 m compression on FL only

  const hits: [WheelRayHit, WheelRayHit, WheelRayHit, WheelRayHit] = [
    { distance: bumpDist, point: { x: -0.87, y: 0.06, z: -1.32 }, normal: { x: 0, y: 1, z: 0 } },
    { distance: levelDist, point: { x: 0.87, y: 0, z: -1.32 }, normal: { x: 0, y: 1, z: 0 } },
    { distance: levelDist, point: { x: -0.87, y: 0, z: 1.32 }, normal: { x: 0, y: 1, z: 0 } },
    { distance: levelDist, point: { x: 0.87, y: 0, z: 1.32 }, normal: { x: 0, y: 1, z: 0 } },
  ];

  solveSuspensionForces(wheels, hits, 1 / 120);

  assert.ok(wheels[0].compression > wheels[1].compression);
  assert.ok(Math.abs(wheels[0].compression - 0.15) < 1e-6);
  assert.ok(Math.abs(wheels[1].compression - 0.09) < 1e-6);
  assert.ok(wheels[0].hubLocalY > wheels[1].hubLocalY);
  // Rear axle remains undisturbed at level compression
  assert.ok(Math.abs(wheels[2].compression - 0.09) < 1e-6);
  assert.ok(Math.abs(wheels[3].compression - 0.09) < 1e-6);
});

test('spring force acts upward (positive) when compressed and zero at zero compression', () => {
  const zero = computeSpringAndDamperForce(0, 0, 0, DEFAULT_SUSPENSION_PARAMS);
  assert.equal(zero.springForce, 0);

  const compressed = computeSpringAndDamperForce(0.1, 0.1, 0, DEFAULT_SUSPENSION_PARAMS);
  assert.ok(compressed.springForce > 0);
  assert.equal(compressed.springForce, DEFAULT_SUSPENSION_PARAMS.springStiffness * 0.1);
});

test('damper force opposes suspension velocity with separate bump and rebound rates', () => {
  // Compressing (velocity > 0) produces positive force opposing upward closure
  const bump = computeSpringAndDamperForce(0.1, 0.1, 0.5, DEFAULT_SUSPENSION_PARAMS);
  assert.ok(bump.damperForce > 0);
  assert.equal(bump.damperForce, DEFAULT_SUSPENSION_PARAMS.bumpDamping * 0.5);

  // Extending / rebounding (velocity < 0) produces negative force opposing downward extension
  const rebound = computeSpringAndDamperForce(0.1, 0.1, -0.5, DEFAULT_SUSPENSION_PARAMS);
  assert.ok(rebound.damperForce < 0);
  assert.equal(rebound.damperForce, DEFAULT_SUSPENSION_PARAMS.reboundDamping * -0.5);

  // Rebound damping is stiffer than bump damping
  assert.ok(Math.abs(rebound.damperForce) > Math.abs(bump.damperForce));
});

test('suspension clamps compression within [0, maxTravel] and never pulls downward', () => {
  const wheels = createDefaultFourWheels();
  const params = DEFAULT_SUSPENSION_PARAMS;

  // Extremely close hit (beyond full bump travel)
  updateWheelFromRayHit(
    wheels[0],
    { distance: 0.4, point: { x: -0.87, y: 0, z: -1.32 }, normal: { x: 0, y: 1, z: 0 } },
    1 / 120,
    params,
  );
  assert.equal(wheels[0].compression, params.maxTravel);
  assert.ok(wheels[0].bumpStopForce > 0);

  // Rapid rebound with tiny compression should clamp totalForce >= 0 (no downward suction)
  const hits: [WheelRayHit, WheelRayHit, WheelRayHit, WheelRayHit] = [
    { distance: 0.785, point: { x: -0.87, y: 0, z: -1.32 }, normal: { x: 0, y: 1, z: 0 } },
    { distance: 0.785, point: { x: 0.87, y: 0, z: -1.32 }, normal: { x: 0, y: 1, z: 0 } },
    { distance: 0.785, point: { x: -0.87, y: 0, z: 1.32 }, normal: { x: 0, y: 1, z: 0 } },
    { distance: 0.785, point: { x: 0.87, y: 0, z: 1.32 }, normal: { x: 0, y: 1, z: 0 } },
  ];
  solveSuspensionForces(wheels, hits, 1 / 120, params);
  assert.ok(wheels[0].damperForce < 0);
  assert.ok(wheels[0].totalForce >= 0);
});

test('airborne wheel resets compression to zero, extends to restLength, and outputs zero force', () => {
  const wheels = createDefaultFourWheels();
  const params = DEFAULT_SUSPENSION_PARAMS;

  // First ground the wheel
  solveSuspensionForces(
    wheels,
    [
      { distance: 0.7, point: { x: -0.87, y: 0, z: -1.32 }, normal: { x: 0, y: 1, z: 0 } },
      { distance: 0.7, point: { x: 0.87, y: 0, z: -1.32 }, normal: { x: 0, y: 1, z: 0 } },
      { distance: 0.7, point: { x: -0.87, y: 0, z: 1.32 }, normal: { x: 0, y: 1, z: 0 } },
      { distance: 0.7, point: { x: 0.87, y: 0, z: 1.32 }, normal: { x: 0, y: 1, z: 0 } },
    ],
    1 / 120,
    params,
  );
  assert.equal(wheels[0].grounded, true);

  // Now lift FL beyond ray reach (null hit) and FR past maxRayLength
  solveSuspensionForces(
    wheels,
    [
      null,
      {
        distance: params.restLength + params.wheelRadius + 0.1,
        point: { x: 0.87, y: 0, z: -1.32 },
        normal: { x: 0, y: 1, z: 0 },
      },
      null,
      null,
    ],
    1 / 120,
    params,
  );

  for (const w of wheels) {
    assert.equal(w.grounded, false);
    assert.equal(w.compression, 0);
    assert.equal(w.extension, params.restLength);
    assert.equal(w.totalForce, 0);
    assert.ok(Math.abs(w.hubLocalY - (params.anchorLocalY - params.restLength)) < 1e-9);
  }
});

function computeRollTorqueZAndNetVerticalForce(
  rollAngleZ: number,
  params: SuspensionParams,
): {
  totalVerticalForce: number;
  rollTorqueZ: number;
  arbVerticalSum: number;
  arbRollTorqueZ: number;
  wheels: ReturnType<typeof createDefaultFourWheels>;
} {
  const wheels = createDefaultFourWheels(params);
  const c = Math.cos(rollAngleZ);
  const s = Math.sin(rollAngleZ);
  const bodyY = CAR_CONFIG.restingBodyY;

  // Center of mass in world space for the tilted body
  const comWorldX =
    SUSPENSION_CONFIG.centerOfMassLocal.x * c - SUSPENSION_CONFIG.centerOfMassLocal.y * s;
  const comWorldY =
    bodyY +
    SUSPENSION_CONFIG.centerOfMassLocal.x * s +
    SUSPENSION_CONFIG.centerOfMassLocal.y * c;

  const hits = wheels.map((w) => {
    const hp = w.hardpointLocal;
    const ox = hp.x * c - hp.y * s;
    const oy = bodyY + hp.x * s + hp.y * c;
    // Chassis downward ray direction rotated by rollAngleZ around +Z: (sin(theta), -cos(theta), 0)
    const dirX = s;
    const dirY = -c;
    // Ray intersection with flat road y = 0: oy + dirY * d = 0 => d = oy / cos(rollAngleZ)
    const d = oy / c;
    return {
      distance: d,
      point: { x: ox + dirX * d, y: 0, z: hp.z },
      normal: { x: 0, y: 1, z: 0 },
    };
  }) as [WheelRayHit, WheelRayHit, WheelRayHit, WheelRayHit];

  // Solve twice at static pose so prevCompression === compression (zero damper impulse)
  solveSuspensionForces(wheels, hits, 1 / 120, params);
  solveSuspensionForces(wheels, hits, 1 / 120, params);

  let totalVerticalForce = 0;
  let rollTorqueZ = 0;
  let arbVerticalSum = 0;
  let arbRollTorqueZ = 0;

  for (const w of wheels) {
    const rx = w.hitPoint.x - comWorldX;
    const ry = w.hitPoint.y - comWorldY;
    const fy = w.hitNormal.y * w.totalForce;
    const fx = w.hitNormal.x * w.totalForce;

    totalVerticalForce += fy;
    // Right-handed cross product z-component: (r x F)_z = rx * Fy - ry * Fx
    rollTorqueZ += rx * fy - ry * fx;

    arbVerticalSum += w.antiRollForce;
    arbRollTorqueZ += rx * w.antiRollForce;
  }

  return { totalVerticalForce, rollTorqueZ, arbVerticalSum, arbRollTorqueZ, wheels };
}

async function stepRapierRollResponse(
  rollAngleZ: number,
  params: SuspensionParams,
): Promise<{ angvelZ: number; linvelY: number; flTotal: number; frTotal: number }> {
  await RAPIER.init();
  const world = new RAPIER.World({ x: 0, y: -9.81, z: 0 });
  world.timestep = 1 / 120;

  const roadBody = world.createRigidBody(RAPIER.RigidBodyDesc.fixed().setTranslation(0, -0.5, 0));
  world.createCollider(RAPIER.ColliderDesc.cuboid(50, 0.5, 450), roadBody);

  const quatZ = Math.sin(rollAngleZ / 2);
  const quatW = Math.cos(rollAngleZ / 2);
  const carBody = world.createRigidBody(
    RAPIER.RigidBodyDesc.dynamic()
      .setTranslation(0, CAR_CONFIG.restingBodyY, 0)
      .setRotation({ x: 0, y: 0, z: quatZ, w: quatW })
      .setLinearDamping(0.02)
      .setAngularDamping(0.15),
  );
  world.createCollider(
    RAPIER.ColliderDesc.cuboid(0.86, 0.24, 2.08)
      .setTranslation(0, 0.05, 0)
      .setMassProperties(
        CAR_CONFIG.massKg,
        {
          x: SUSPENSION_CONFIG.centerOfMassLocal.x,
          y: SUSPENSION_CONFIG.centerOfMassLocal.y - 0.05,
          z: SUSPENSION_CONFIG.centerOfMassLocal.z,
        },
        SUSPENSION_CONFIG.principalInertia,
        { x: 0, y: 0, z: 0, w: 1 },
      ),
    carBody,
  );
  const actualLocalCom = carBody.localCom();
  assert.ok(Math.abs(actualLocalCom.x - SUSPENSION_CONFIG.centerOfMassLocal.x) < 1e-6);
  assert.ok(Math.abs(actualLocalCom.y - SUSPENSION_CONFIG.centerOfMassLocal.y) < 1e-6);
  assert.ok(Math.abs(actualLocalCom.z - SUSPENSION_CONFIG.centerOfMassLocal.z) < 1e-6);

  // Build Rapier query pipeline, then restore exact tilted static pose
  world.step();
  carBody.resetForces(false);
  carBody.resetTorques(false);
  carBody.setTranslation({ x: 0, y: CAR_CONFIG.restingBodyY, z: 0 }, true);
  carBody.setRotation({ x: 0, y: 0, z: quatZ, w: quatW }, true);
  carBody.setLinvel({ x: 0, y: 0, z: 0 }, true);
  carBody.setAngvel({ x: 0, y: 0, z: 0 }, true);

  const c = Math.cos(rollAngleZ);
  const s = Math.sin(rollAngleZ);
  const wheels = createDefaultFourWheels(params);
  const hits: [WheelRayHit | null, WheelRayHit | null, WheelRayHit | null, WheelRayHit | null] = [
    null,
    null,
    null,
    null,
  ];

  for (let i = 0; i < 4; i++) {
    const hp = wheels[i].hardpointLocal;
    const ox = hp.x * c - hp.y * s;
    const oy = CAR_CONFIG.restingBodyY + hp.x * s + hp.y * c;
    const ray = new RAPIER.Ray({ x: ox, y: oy, z: hp.z }, { x: s, y: -c, z: 0 });
    const hit = world.castRayAndGetNormal(ray, 0.79, true, undefined, undefined, undefined, carBody);
    if (hit) {
      hits[i] = {
        distance: hit.timeOfImpact,
        point: {
          x: ox + ray.dir.x * hit.timeOfImpact,
          y: oy + ray.dir.y * hit.timeOfImpact,
          z: hp.z,
        },
        normal: hit.normal,
      };
    }
  }

  solveSuspensionForces(wheels, hits, 1 / 120, params);
  solveSuspensionForces(wheels, hits, 1 / 120, params);

  for (const w of wheels) {
    if (!w.grounded || w.totalForce <= 0) continue;
    carBody.addForceAtPoint(
      {
        x: w.hitNormal.x * w.totalForce,
        y: w.hitNormal.y * w.totalForce,
        z: w.hitNormal.z * w.totalForce,
      },
      w.hitPoint,
      true,
    );
  }

  world.step();
  const av = carBody.angvel();
  const lv = carBody.linvel();
  const result = {
    angvelZ: av.z,
    linvelY: lv.y,
    flTotal: wheels[0].totalForce,
    frTotal: wheels[1].totalForce,
  };
  world.free();
  return result;
}

test('anti-roll bar produces restoring roll moments in 3D coordinates and preserves net vertical force', () => {
  const noArbParams: SuspensionParams = {
    ...DEFAULT_SUSPENSION_PARAMS,
    frontAntiRollStiffness: 0,
    rearAntiRollStiffness: 0,
  };

  // 1. Left roll (+Z rotation dips -X left wheels down): left compression > right compression
  const leftRoll = 0.05;
  const leftWithArb = computeRollTorqueZAndNetVerticalForce(leftRoll, DEFAULT_SUSPENSION_PARAMS);
  const leftWithoutArb = computeRollTorqueZAndNetVerticalForce(leftRoll, noArbParams);

  assert.ok(leftWithArb.wheels[0].compression > leftWithArb.wheels[1].compression);
  assert.ok(leftWithArb.wheels[0].antiRollForce > 0);
  assert.ok(leftWithArb.wheels[1].antiRollForce < 0);
  assert.ok(
    leftWithArb.arbRollTorqueZ < 0,
    'Left-side compression must produce negative Z torque to lift -X left side back up',
  );
  assert.ok(
    leftWithArb.rollTorqueZ < leftWithoutArb.rollTorqueZ && leftWithoutArb.rollTorqueZ < 0,
    'ARB must add restoring roll torque resisting left roll, not reinforce it',
  );
  assert.ok(Math.abs(leftWithArb.arbVerticalSum) < 1e-9, 'ARB sum must be zero');
  assert.ok(
    Math.abs(leftWithArb.totalVerticalForce - leftWithoutArb.totalVerticalForce) < 1e-9,
    'ARB must preserve zero net vertical force when all wheels are grounded',
  );

  // 2. Right roll (-Z rotation dips +X right wheels down): right compression > left compression
  const rightRoll = -0.05;
  const rightWithArb = computeRollTorqueZAndNetVerticalForce(rightRoll, DEFAULT_SUSPENSION_PARAMS);
  const rightWithoutArb = computeRollTorqueZAndNetVerticalForce(rightRoll, noArbParams);

  assert.ok(rightWithArb.wheels[1].compression > rightWithArb.wheels[0].compression);
  assert.ok(rightWithArb.wheels[0].antiRollForce < 0);
  assert.ok(rightWithArb.wheels[1].antiRollForce > 0);
  assert.ok(
    rightWithArb.arbRollTorqueZ > 0,
    'Right-side compression must produce positive Z torque to lift +X right side back up',
  );
  assert.ok(
    rightWithArb.rollTorqueZ > rightWithoutArb.rollTorqueZ && rightWithoutArb.rollTorqueZ > 0,
    'ARB must add restoring roll torque resisting right roll, not reinforce it',
  );
  assert.ok(Math.abs(rightWithArb.arbVerticalSum) < 1e-9);
  assert.ok(
    Math.abs(rightWithArb.totalVerticalForce - rightWithoutArb.totalVerticalForce) < 1e-9,
  );
  assert.ok(
    Math.abs(leftWithArb.arbRollTorqueZ + rightWithArb.arbRollTorqueZ) < 1e-9,
    'Symmetric left/right roll should produce equal and opposite ARB roll moments',
  );

  // 3. Equal compression (level chassis): zero ARB force and zero roll torque
  const level = computeRollTorqueZAndNetVerticalForce(0, DEFAULT_SUSPENSION_PARAMS);
  assert.equal(level.arbVerticalSum, 0);
  assert.equal(level.arbRollTorqueZ, 0);
  assert.ok(Math.abs(level.rollTorqueZ) < 1e-9);

  // Front ARB stiffness > Rear ARB stiffness check
  const [fl, fr, rl, rr] = createDefaultFourWheels();
  fl.grounded = fr.grounded = rl.grounded = rr.grounded = true;
  fl.compression = rl.compression = 0.15;
  fr.compression = rr.compression = 0.05;
  const frontArb = computeAntiRollForces(fl, fr, DEFAULT_SUSPENSION_PARAMS.frontAntiRollStiffness);
  const rearArb = computeAntiRollForces(rl, rr, DEFAULT_SUSPENSION_PARAMS.rearAntiRollStiffness);
  assert.ok(frontArb.leftForce > rearArb.leftForce, 'Front ARB is stiffer than rear ARB');
});

test('Rapier rigid body receives restoring angular velocity from anti-roll bar without altering net heave', async () => {
  const noArbParams: SuspensionParams = {
    ...DEFAULT_SUSPENSION_PARAMS,
    frontAntiRollStiffness: 0,
    rearAntiRollStiffness: 0,
  };

  // Left-rolled (+Z) chassis must accelerate with negative angvel.z (restoring toward level)
  const leftArb = await stepRapierRollResponse(0.05, DEFAULT_SUSPENSION_PARAMS);
  const leftNoArb = await stepRapierRollResponse(0.05, noArbParams);
  assert.ok(leftArb.angvelZ < 0, `Expected restoring angvel.z < 0, got ${leftArb.angvelZ}`);
  assert.ok(
    leftArb.angvelZ < leftNoArb.angvelZ,
    `Expected ARB to strengthen left-roll restoration (${leftArb.angvelZ} < ${leftNoArb.angvelZ})`,
  );
  assert.ok(
    Math.abs(leftArb.linvelY - leftNoArb.linvelY) < 1e-5,
    `Expected ARB to preserve net vertical velocity (${leftArb.linvelY} vs ${leftNoArb.linvelY})`,
  );

  // Right-rolled (-Z) chassis must accelerate with positive angvel.z (restoring toward level)
  const rightArb = await stepRapierRollResponse(-0.05, DEFAULT_SUSPENSION_PARAMS);
  const rightNoArb = await stepRapierRollResponse(-0.05, noArbParams);
  assert.ok(rightArb.angvelZ > 0, `Expected restoring angvel.z > 0, got ${rightArb.angvelZ}`);
  assert.ok(
    rightArb.angvelZ > rightNoArb.angvelZ,
    `Expected ARB to strengthen right-roll restoration (${rightArb.angvelZ} > ${rightNoArb.angvelZ})`,
  );
  assert.ok(Math.abs(rightArb.linvelY - rightNoArb.linvelY) < 1e-5);
});
