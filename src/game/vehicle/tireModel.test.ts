import test from 'node:test';
import assert from 'node:assert/strict';
import RAPIER from '@dimforge/rapier3d-compat';
import * as THREE from 'three';
import { FIXED_TIMESTEP, createPhysicsSimulation } from '../physics';
import { CAR_CONFIG, SUSPENSION_CONFIG, TIRE_CONFIG } from '../worldConfig';
import {
  DEFAULT_SUSPENSION_PARAMS,
  WheelRayHit,
  createDefaultFourWheels,
  solveSuspensionForces,
} from './suspension';
import {
  DEFAULT_TIRE_PARAMS,
  TireParams,
  applyFrictionEllipseLimit,
  computeEffectiveFriction,
  computeSlipAngle,
  computeSlipRatio,
  computeWheelContactBasis,
  createDefaultFourTires,
  createTireState,
  solveWheelTireForces,
} from './tireModel';

const STATIC_LOAD_N = TIRE_CONFIG.referenceLoadN;
const DEFAULT_FORWARD = { x: 0, y: 0, z: -1 };
const DEFAULT_RIGHT = { x: 1, y: 0, z: 0 };

test('zero-slip behavior produces zero longitudinal and lateral forces at rest and during free rolling', () => {
  const rest = createTireState('FL');
  solveWheelTireForces(rest, {
    grounded: true,
    normalLoad: STATIC_LOAD_N,
    angularVelocity: 0,
    contactVelocity: { x: 0, y: 0, z: 0 },
    wheelForward: DEFAULT_FORWARD,
    wheelRight: DEFAULT_RIGHT,
  });

  assert.equal(rest.grounded, true);
  assert.equal(rest.slipRatio, 0);
  assert.equal(rest.slipAngle, 0);
  assert.equal(rest.longitudinalForce, 0);
  assert.equal(rest.lateralForce, 0);
  assert.equal(rest.gripUtilization, 0);
  assert.deepEqual(rest.forceWorld, { x: 0, y: 0, z: 0 });

  // Pure rolling: v_long = 20 m/s forward (-Z), omega = 20 / R, v_lat = 0
  const rollingSpeed = 20;
  const rollingOmega = rollingSpeed / DEFAULT_TIRE_PARAMS.wheelRadius;
  const rolling = createTireState('FR');
  solveWheelTireForces(rolling, {
    grounded: true,
    normalLoad: STATIC_LOAD_N,
    angularVelocity: rollingOmega,
    contactVelocity: { x: 0, y: 0, z: -rollingSpeed },
    wheelForward: DEFAULT_FORWARD,
    wheelRight: DEFAULT_RIGHT,
  });

  assert.ok(Math.abs(rolling.slipRatio) < 1e-12);
  assert.equal(rolling.slipAngle, 0);
  assert.ok(Math.abs(rolling.longitudinalForce) < 1e-9);
  assert.equal(rolling.lateralForce, 0);
});

test('positive and negative longitudinal slip generate driving (+forward) and braking (-forward) forces', () => {
  const groundSpeed = 15;
  const freeOmega = groundSpeed / DEFAULT_TIRE_PARAMS.wheelRadius;

  const accel = createTireState('RL');
  solveWheelTireForces(accel, {
    grounded: true,
    normalLoad: STATIC_LOAD_N,
    angularVelocity: freeOmega * 1.12, // +12% wheelspin
    contactVelocity: { x: 0, y: 0, z: -groundSpeed },
    wheelForward: DEFAULT_FORWARD,
    wheelRight: DEFAULT_RIGHT,
  });

  const brake = createTireState('RL');
  solveWheelTireForces(brake, {
    grounded: true,
    normalLoad: STATIC_LOAD_N,
    angularVelocity: freeOmega * 0.88, // -12% braking slip
    contactVelocity: { x: 0, y: 0, z: -groundSpeed },
    wheelForward: DEFAULT_FORWARD,
    wheelRight: DEFAULT_RIGHT,
  });

  assert.ok(accel.slipRatio > 0);
  assert.ok(accel.longitudinalForce > 0);
  assert.ok(accel.forceWorld.z < 0, 'Forward driving force must point along -Z');

  assert.ok(brake.slipRatio < 0);
  assert.ok(brake.longitudinalForce < 0);
  assert.ok(brake.forceWorld.z > 0, 'Braking force must point along +Z opposing forward travel');

  // Symmetric slip magnitudes yield equal and opposite longitudinal force magnitudes
  assert.ok(Math.abs(accel.longitudinalForce + brake.longitudinalForce) < 1e-6);
});

test('positive and negative slip angles oppose lateral sliding in forward and reverse travel', () => {
  const forwardSpeed = 18;
  const omega = forwardSpeed / DEFAULT_TIRE_PARAMS.wheelRadius;

  const slideRight = createTireState('FL');
  solveWheelTireForces(slideRight, {
    grounded: true,
    normalLoad: STATIC_LOAD_N,
    angularVelocity: omega,
    contactVelocity: { x: 2.5, y: 0, z: -forwardSpeed }, // Sliding right (+X)
    wheelForward: DEFAULT_FORWARD,
    wheelRight: DEFAULT_RIGHT,
  });

  const slideLeft = createTireState('FL');
  solveWheelTireForces(slideLeft, {
    grounded: true,
    normalLoad: STATIC_LOAD_N,
    angularVelocity: omega,
    contactVelocity: { x: -2.5, y: 0, z: -forwardSpeed }, // Sliding left (-X)
    wheelForward: DEFAULT_FORWARD,
    wheelRight: DEFAULT_RIGHT,
  });

  assert.ok(slideRight.slipAngle > 0);
  assert.ok(slideRight.lateralForce < 0, 'Sliding right (+X) must produce leftward (-X) tire force');
  assert.ok(slideRight.forceWorld.x < 0);

  assert.ok(slideLeft.slipAngle < 0);
  assert.ok(slideLeft.lateralForce > 0, 'Sliding left (-X) must produce rightward (+X) tire force');
  assert.ok(slideLeft.forceWorld.x > 0);
  assert.ok(Math.abs(slideRight.lateralForce + slideLeft.lateralForce) < 1e-6);

  // Reverse motion (-v_long) must still oppose lateral sliding (+X -> -X force)
  const reverseSlideRight = createTireState('RL');
  solveWheelTireForces(reverseSlideRight, {
    grounded: true,
    normalLoad: STATIC_LOAD_N,
    angularVelocity: -10 / DEFAULT_TIRE_PARAMS.wheelRadius,
    contactVelocity: { x: 2.0, y: 0, z: 10 }, // Reversing along +Z while sliding right (+X)
    wheelForward: DEFAULT_FORWARD,
    wheelRight: DEFAULT_RIGHT,
  });
  assert.ok(reverseSlideRight.slipAngle > 0);
  assert.ok(reverseSlideRight.slipAngle < Math.PI / 2);
  assert.ok(reverseSlideRight.lateralForce < 0);
  assert.ok(reverseSlideRight.forceWorld.x < 0);
});

test('steered wheel contact basis directs lateral force perpendicular to steered heading', () => {
  const forward = { x: 0, y: 0, z: -1 };
  const right = { x: 1, y: 0, z: 0 };
  const steerLeft = 0.25; // +0.25 rad left turn around +Y
  computeWheelContactBasis(
    { x: 0, y: 0, z: 0, w: 1 },
    steerLeft,
    { x: 0, y: 1, z: 0 },
    forward,
    right,
  );

  // Wheel forward points left-forward (-X, -Z); rightward vector points right-forward (+X, -Z)
  assert.ok(forward.x < 0 && forward.z < 0);
  assert.ok(right.x > 0 && right.z < 0);
  assert.ok(Math.abs(forward.x * right.x + forward.y * right.y + forward.z * right.z) < 1e-9);

  // Chassis moving straight along -Z while front wheel is steered left:
  // velocity has positive projection onto steered wheelRight -> positive slip angle -> negative lateralForce
  const tire = createTireState('FL');
  const speed = 15;
  const vLong = speed * Math.cos(steerLeft);
  solveWheelTireForces(tire, {
    grounded: true,
    normalLoad: STATIC_LOAD_N,
    angularVelocity: vLong / DEFAULT_TIRE_PARAMS.wheelRadius,
    contactVelocity: { x: 0, y: 0, z: -speed },
    wheelForward: forward,
    wheelRight: right,
  });

  assert.ok(tire.lateralSpeed > 0);
  assert.ok(tire.slipAngle > 0);
  assert.ok(tire.lateralForce < 0, 'Steered left wheel must pull nose left (-wheelRight)');
  assert.ok(tire.forceWorld.x < 0, 'World lateral cornering force must pull left (-X)');
});

test('low-speed regularization avoids division instability and remains finite near v = 0', () => {
  for (const vLong of [0, 1e-6, -1e-6, 0.05, -0.05]) {
    const kappaZeroOmega = computeSlipRatio(0, vLong, DEFAULT_TIRE_PARAMS);
    const kappaLaunch = computeSlipRatio(5.0, vLong, DEFAULT_TIRE_PARAMS);
    const alpha = computeSlipAngle(vLong, 0.02, DEFAULT_TIRE_PARAMS);

    assert.ok(Number.isFinite(kappaZeroOmega));
    assert.ok(Number.isFinite(kappaLaunch));
    assert.ok(Number.isFinite(alpha));
    assert.ok(Math.abs(kappaZeroOmega) < 0.05);
    assert.ok(kappaLaunch > 0);
    assert.ok(alpha > 0 && alpha < 0.02);
  }
});

test('combined longitudinal and lateral forces respect the friction-ellipse and friction-circle limits', () => {
  const circleParams: TireParams = {
    ...DEFAULT_TIRE_PARAMS,
    peakLongitudinalFriction: 1.05,
    peakLateralFriction: 1.05,
  };

  // Equal mu_x == mu_y -> exact friction circle sqrt(Fx^2 + Fy^2) <= mu_eff * Fz
  const tire = createTireState('FR');
  for (const omegaFactor of [0, 0.5, 0.85, 1.0, 1.15, 2.0]) {
    for (const vLat of [-12, -4, -1, 0, 1, 4, 12]) {
      const vLong = 18;
      solveWheelTireForces(
        tire,
        {
          grounded: true,
          normalLoad: STATIC_LOAD_N,
          angularVelocity: (vLong / circleParams.wheelRadius) * omegaFactor,
          contactVelocity: { x: vLat, y: 0, z: -vLong },
          wheelForward: DEFAULT_FORWARD,
          wheelRight: DEFAULT_RIGHT,
        },
        circleParams,
      );

      const muEff = computeEffectiveFriction(1.05, STATIC_LOAD_N, 1.0, circleParams);
      const circleLimit = muEff * STATIC_LOAD_N;
      const combinedMag = Math.hypot(tire.longitudinalForce, tire.lateralForce);
      assert.ok(
        combinedMag <= circleLimit + 1e-6,
        `Combined force ${combinedMag} exceeded friction circle ${circleLimit}`,
      );
      assert.ok(tire.gripUtilization <= 1 + 1e-9);
    }
  }

  // Elliptical limit check with unequal capacities
  const limited = applyFrictionEllipseLimit(3800, -3600, 4000, 3500);
  const ellipseNorm = Math.hypot(limited.longitudinalForce / 4000, limited.lateralForce / 3500);
  assert.ok(Math.abs(ellipseNorm - 1) < 1e-9);
  assert.equal(limited.gripUtilization, 1);
  // Proportions preserved while pulling onto ellipse boundary
  assert.ok(limited.longitudinalForce > 0 && limited.longitudinalForce < 3800);
  assert.ok(limited.lateralForce < 0 && limited.lateralForce > -3600);
});

test('progressive grip builds smoothly to peak and tapers gently during high-slip sliding', () => {
  const longForces: number[] = [];
  const tire = createTireState('RL');
  const vLong = 20;

  // Sweep slip ratio from 0% up to 120%
  const slipTargets = [0, 0.02, 0.05, 0.08, 0.14, 0.25, 0.5, 0.9, 1.2];
  for (const s of slipTargets) {
    const wheelSpeed = vLong + s * Math.hypot(vLong, DEFAULT_TIRE_PARAMS.minLongitudinalSpeedForSlip);
    solveWheelTireForces(tire, {
      grounded: true,
      normalLoad: STATIC_LOAD_N,
      angularVelocity: wheelSpeed / DEFAULT_TIRE_PARAMS.wheelRadius,
      contactVelocity: { x: 0, y: 0, z: -vLong },
      wheelForward: DEFAULT_FORWARD,
      wheelRight: DEFAULT_RIGHT,
    });
    longForces.push(tire.longitudinalForce);
  }

  // Monotonically rises up to peak around 14% slip
  assert.equal(longForces[0], 0);
  assert.ok(longForces[1] < longForces[2]);
  assert.ok(longForces[2] < longForces[3]);
  assert.ok(longForces[3] < longForces[4]);

  const peakLong = Math.max(...longForces);
  const tailLong = longForces[longForces.length - 1];
  // Progressive post-peak drop: sliding grip stays smoothly between 60% and 92% of peak (no sudden cliff)
  assert.ok(tailLong < peakLong, 'Past peak slip, force should progressively decrease');
  assert.ok(tailLong > peakLong * 0.6, 'Sliding force should remain smooth, not collapse to zero');

  // Lateral progressive curve check from 0 deg to 45 deg
  const latMags: number[] = [];
  const latDegs = [0, 2, 5, 10, 20, 35, 45];
  for (const deg of latDegs) {
    const rad = (deg * Math.PI) / 180;
    const vLat = Math.tan(rad) * Math.hypot(vLong, DEFAULT_TIRE_PARAMS.minSpeedForSlipAngle);
    solveWheelTireForces(tire, {
      grounded: true,
      normalLoad: STATIC_LOAD_N,
      angularVelocity: vLong / DEFAULT_TIRE_PARAMS.wheelRadius,
      contactVelocity: { x: vLat, y: 0, z: -vLong },
      wheelForward: DEFAULT_FORWARD,
      wheelRight: DEFAULT_RIGHT,
    });
    latMags.push(Math.abs(tire.lateralForce));
  }
  assert.equal(latMags[0], 0);
  assert.ok(latMags[1] < latMags[2]);
  assert.ok(latMags[2] < latMags[3]);
  const peakLat = Math.max(...latMags);
  const tailLat = latMags[latMags.length - 1];
  assert.ok(tailLat < peakLat);
  assert.ok(tailLat > peakLat * 0.65);
});

test('airborne or unloaded wheels produce zero tire contact forces', () => {
  const tire = createTireState('FL');

  // Airborne wheel even with non-zero wheel spin and ground velocity
  solveWheelTireForces(tire, {
    grounded: false,
    normalLoad: STATIC_LOAD_N,
    angularVelocity: 50,
    contactVelocity: { x: 8, y: 0, z: -20 },
    wheelForward: DEFAULT_FORWARD,
    wheelRight: DEFAULT_RIGHT,
  });

  assert.equal(tire.grounded, false);
  assert.equal(tire.longitudinalForce, 0);
  assert.equal(tire.lateralForce, 0);
  assert.deepEqual(tire.forceWorld, { x: 0, y: 0, z: 0 });

  // Grounded flag true but normalLoad == 0 produces zero forces
  solveWheelTireForces(tire, {
    grounded: true,
    normalLoad: 0,
    angularVelocity: 50,
    contactVelocity: { x: 8, y: 0, z: -20 },
    wheelForward: DEFAULT_FORWARD,
    wheelRight: DEFAULT_RIGHT,
  });
  assert.equal(tire.longitudinalForce, 0);
  assert.equal(tire.lateralForce, 0);
});

test('left and right tires exhibit exact force symmetry under identical and mirrored inputs', () => {
  const [fl, fr] = createDefaultFourTires();
  const baseVelocity = { x: 2.0, y: 0, z: -16.0 };

  solveWheelTireForces(fl, {
    grounded: true,
    normalLoad: STATIC_LOAD_N,
    angularVelocity: 52,
    contactVelocity: baseVelocity,
    wheelForward: DEFAULT_FORWARD,
    wheelRight: DEFAULT_RIGHT,
  });
  solveWheelTireForces(fr, {
    grounded: true,
    normalLoad: STATIC_LOAD_N,
    angularVelocity: 52,
    contactVelocity: baseVelocity,
    wheelForward: DEFAULT_FORWARD,
    wheelRight: DEFAULT_RIGHT,
  });

  assert.equal(fl.longitudinalForce, fr.longitudinalForce);
  assert.equal(fl.lateralForce, fr.lateralForce);
  assert.deepEqual(fl.forceWorld, fr.forceWorld);

  // Mirrored lateral slip velocity produces equal magnitude and opposite lateral force sign
  solveWheelTireForces(fr, {
    grounded: true,
    normalLoad: STATIC_LOAD_N,
    angularVelocity: 52,
    contactVelocity: { x: -baseVelocity.x, y: 0, z: baseVelocity.z },
    wheelForward: DEFAULT_FORWARD,
    wheelRight: DEFAULT_RIGHT,
  });
  assert.equal(fl.longitudinalForce, fr.longitudinalForce);
  assert.equal(fl.lateralForce, -fr.lateralForce);
  assert.equal(fl.forceWorld.x, -fr.forceWorld.x);
  assert.equal(fl.forceWorld.z, fr.forceWorld.z);
});

test('Rapier integration settles at rest with zero drift, zeroes airborne tires, and opposes lateral velocity cleanly', async () => {
  const sim = await createPhysicsSimulation();
  try {
    // 1. Settle from spawn height onto flat road
    for (let i = 0; i < 240; i++) {
      sim.step(FIXED_TIMESTEP);
    }
    const settledPos = sim.getCarTransform().position;
    const settledTires = sim.getTireStates();
    assert.ok(Math.abs(settledPos.x) < 1e-4);
    assert.ok(Math.abs(settledPos.z) < 1e-4);
    for (const t of settledTires) {
      assert.equal(t.grounded, true);
      assert.ok(Math.abs(t.forceWorld.x) < 1e-2);
      assert.ok(Math.abs(t.forceWorld.z) < 1e-2);
    }

    // 2. Apply lateral slide velocity (+4 m/s along +X) -> tires must generate -X restoring force and damp slide
    sim.carBody.setLinvel({ x: 4.0, y: 0, z: 0 }, true);
    sim.step(FIXED_TIMESTEP);
    for (const t of sim.getTireStates()) {
      assert.equal(t.grounded, true);
      assert.ok(t.lateralForce < 0, 'Tires must oppose +X lateral motion');
      assert.ok(t.forceWorld.x < 0);
    }
    for (let i = 0; i < 180; i++) {
      sim.step(FIXED_TIMESTEP);
    }
    const dampedVel = sim.carBody.linvel();
    assert.ok(Math.abs(dampedVel.x) < 0.05, `Expected lateral slide to damp cleanly, got vx=${dampedVel.x}`);
    assert.ok(Number.isFinite(dampedVel.x) && Number.isFinite(dampedVel.y) && Number.isFinite(dampedVel.z));

    // 3. Drop test from mid-air: airborne tires must produce zero forces
    sim.resetCarDrop(1.55);
    sim.step(FIXED_TIMESTEP);
    sim.step(FIXED_TIMESTEP);
    for (const t of sim.getTireStates()) {
      assert.equal(t.grounded, false);
      assert.equal(t.longitudinalForce, 0);
      assert.equal(t.lateralForce, 0);
      assert.deepEqual(t.forceWorld, { x: 0, y: 0, z: 0 });
    }
  } finally {
    sim.dispose();
  }
});

test('contact basis handles rotated chassis quaternions, steering angles, and sloped road normals', () => {
  const cases = [
    // 90 deg yaw left (+PI/2 around Y), zero steer, flat road: car forward becomes -X, right becomes -Z
    {
      euler: new THREE.Euler(0, Math.PI / 2, 0, 'YXZ'),
      steer: 0,
      normal: new THREE.Vector3(0, 1, 0),
      expectedForwardSign: { x: -1, z: 0 },
      expectedRightSign: { x: 0, z: -1 },
    },
    // 90 deg yaw right (-PI/2 around Y), +0.3 rad left steer, flat road
    {
      euler: new THREE.Euler(0, -Math.PI / 2, 0, 'YXZ'),
      steer: 0.3,
      normal: new THREE.Vector3(0, 1, 0),
    },
    // Pitched & rolled chassis on uphill + cross-banked sloped normal
    {
      euler: new THREE.Euler(0.12, 0.75, -0.09, 'YXZ'),
      steer: -0.28,
      normal: new THREE.Vector3(0.18, 0.94, 0.28).normalize(),
    },
    // Steep uphill road slope along -Z with chassis facing straight ahead
    {
      euler: new THREE.Euler(0.22, 0, 0, 'YXZ'),
      steer: 0,
      normal: new THREE.Vector3(0, Math.cos(0.22), Math.sin(0.22)).normalize(),
    },
  ];

  for (const c of cases) {
    const q = new THREE.Quaternion().setFromEuler(c.euler);
    const outForward = { x: 0, y: 0, z: 0 };
    const outRight = { x: 0, y: 0, z: 0 };

    computeWheelContactBasis(
      { x: q.x, y: q.y, z: q.z, w: q.w },
      c.steer,
      { x: c.normal.x, y: c.normal.y, z: c.normal.z },
      outForward,
      outRight,
    );

    const fVec = new THREE.Vector3(outForward.x, outForward.y, outForward.z);
    const rVec = new THREE.Vector3(outRight.x, outRight.y, outRight.z);

    // Unit length and perpendicular to contact normal & each other
    assert.ok(Math.abs(fVec.length() - 1) < 1e-6);
    assert.ok(Math.abs(rVec.length() - 1) < 1e-6);
    assert.ok(Math.abs(fVec.dot(c.normal)) < 1e-6, 'wheelForward must lie in contact tangent plane');
    assert.ok(Math.abs(rVec.dot(c.normal)) < 1e-6, 'wheelRight must lie in contact tangent plane');
    assert.ok(Math.abs(fVec.dot(rVec)) < 1e-6, 'wheelForward and wheelRight must be orthogonal');

    // Right-handed check: wheelForward x contactNormal == wheelRight
    const cross = new THREE.Vector3().crossVectors(fVec, c.normal);
    assert.ok(cross.distanceTo(rVec) < 1e-6, 'wheelRight must equal wheelForward x contactNormal');

    // Cross-check world forward projection against Three.js quaternion math
    const refForward = new THREE.Vector3(-Math.sin(c.steer), 0, -Math.cos(c.steer))
      .applyQuaternion(q)
      .addScaledVector(c.normal, -new THREE.Vector3(-Math.sin(c.steer), 0, -Math.cos(c.steer)).applyQuaternion(q).dot(c.normal))
      .normalize();
    assert.ok(fVec.distanceTo(refForward) < 1e-6);

    if (c.expectedForwardSign) {
      assert.ok(Math.abs(outForward.x - c.expectedForwardSign.x) < 1e-6);
      assert.ok(Math.abs(outForward.z - c.expectedForwardSign.z) < 1e-6);
    }
    if (c.expectedRightSign) {
      assert.ok(Math.abs(outRight.x - c.expectedRightSign.x) < 1e-6);
      assert.ok(Math.abs(outRight.z - c.expectedRightSign.z) < 1e-6);
    }
  }
});

test('120 Hz Rapier simulation remains stable at very low speed and through zero-velocity crossing with locked wheels', async () => {
  await RAPIER.init();
  const world = new RAPIER.World({ x: 0, y: -9.81, z: 0 });
  world.timestep = FIXED_TIMESTEP;

  try {
    const road = world.createRigidBody(RAPIER.RigidBodyDesc.fixed().setTranslation(0, -0.5, 0));
    world.createCollider(RAPIER.ColliderDesc.cuboid(50, 0.5, 450), road);

    const carBody = world.createRigidBody(
      RAPIER.RigidBodyDesc.dynamic()
        .setTranslation(0, CAR_CONFIG.restingBodyY, 0)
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

    const wheels = createDefaultFourWheels(DEFAULT_SUSPENSION_PARAMS);
    const tires = createDefaultFourTires();
    const maxRayLength = DEFAULT_SUSPENSION_PARAMS.restLength + DEFAULT_SUSPENSION_PARAMS.wheelRadius;
    const forward = { x: 0, y: 0, z: -1 };
    const right = { x: 1, y: 0, z: 0 };

    const stepLocked = () => {
      carBody.resetForces(false);
      carBody.resetTorques(false);
      const pos = carBody.translation();
      const rot = carBody.rotation();
      const q = new THREE.Quaternion(rot.x, rot.y, rot.z, rot.w);
      const down = new THREE.Vector3(0, -1, 0).applyQuaternion(q).normalize();

      const hits = wheels.map((w) => {
        const hp = new THREE.Vector3(w.hardpointLocal.x, w.hardpointLocal.y, w.hardpointLocal.z)
          .applyQuaternion(q)
          .add(new THREE.Vector3(pos.x, pos.y, pos.z));
        const ray = new RAPIER.Ray({ x: hp.x, y: hp.y, z: hp.z }, { x: down.x, y: down.y, z: down.z });
        const hit = world.castRayAndGetNormal(ray, maxRayLength, true, undefined, undefined, undefined, carBody);
        if (!hit) return null;
        return {
          distance: hit.timeOfImpact,
          point: {
            x: hp.x + down.x * hit.timeOfImpact,
            y: hp.y + down.y * hit.timeOfImpact,
            z: hp.z + down.z * hit.timeOfImpact,
          },
          normal: hit.normal,
        };
      }) as [WheelRayHit | null, WheelRayHit | null, WheelRayHit | null, WheelRayHit | null];

      solveSuspensionForces(wheels, hits, FIXED_TIMESTEP, DEFAULT_SUSPENSION_PARAMS);

      for (let i = 0; i < 4; i++) {
        const w = wheels[i];
        if (!w.grounded || w.totalForce <= 0) continue;
        carBody.addForceAtPoint(
          { x: w.hitNormal.x * w.totalForce, y: w.hitNormal.y * w.totalForce, z: w.hitNormal.z * w.totalForce },
          w.hitPoint,
          true,
        );
        const velAtPt = carBody.velocityAtPoint(w.hitPoint);
        computeWheelContactBasis(rot, 0, w.hitNormal, forward, right);
        solveWheelTireForces(tires[i], {
          grounded: true,
          normalLoad: w.totalForce,
          angularVelocity: 0,
          contactVelocity: velAtPt,
          wheelForward: forward,
          wheelRight: right,
          surfaceFriction: 1.0,
        });
        carBody.addForceAtPoint(tires[i].forceWorld, w.hitPoint, true);
      }

      world.step();
    };

    for (let i = 0; i < 240; i++) {
      stepLocked();
    }

    // 1. Very low forward velocity (-0.35 m/s along -Z) must damp cleanly without tire force chatter
    carBody.setLinvel({ x: 0, y: 0, z: -0.35 }, true);
    let maxSpeedSeen = 0;
    let prevFz = 0;
    let fzSignFlips = 0;
    let prevFzSign = 0;
    for (let i = 0; i < 120; i++) {
      stepLocked();
      const vz = carBody.linvel().z;
      assert.ok(Number.isFinite(vz));
      maxSpeedSeen = Math.max(maxSpeedSeen, Math.abs(vz));
      // Allow <= 0.025 m/s sprung-body pitch rebound while contact patch stays pinned
      assert.ok(vz <= 0.025, `Unexpected positive overshoot during low-speed stop: vz=${vz}`);

      const fz = tires[0].forceWorld.z;
      if (i > 5 && Math.abs(fz) > 10) {
        assert.ok(Math.abs(fz - prevFz) < 400, `Unexpected force chatter at step ${i}: ${prevFz} -> ${fz}`);
      }
      const fzSign = Math.abs(fz) < 5 ? 0 : Math.sign(fz);
      if (fzSign !== 0 && prevFzSign !== 0 && fzSign !== prevFzSign) {
        fzSignFlips++;
      }
      if (fzSign !== 0) prevFzSign = fzSign;
      prevFz = fz;

      for (const t of tires) {
        assert.ok(Math.abs(t.forceWorld.z) <= t.maxLongitudinalGrip + 1e-6);
      }
    }
    assert.ok(maxSpeedSeen <= 0.35 + 1e-4);
    assert.ok(fzSignFlips <= 1, `Expected at most one gentle pitch-rebound sign change, got ${fzSignFlips}`);
    assert.ok(Math.abs(carBody.linvel().z) < 0.01);
    assert.ok(Math.abs(tires[0].forceWorld.z) < 50);

    // 2. Drive velocity smoothly through zero using a temporary backward impulse, then verify clean settle
    carBody.setLinvel({ x: 0, y: 0, z: -0.25 }, true);
    let crossedZero = false;

    for (let i = 0; i < 40; i++) {
      if (i < 15) {
        carBody.applyImpulse({ x: 0, y: 0, z: 160 }, true);
      }
      stepLocked();
      const vz = carBody.linvel().z;
      assert.ok(Number.isFinite(vz));
      if (vz > 0.2) crossedZero = true;

      for (const t of tires) {
        assert.ok(Number.isFinite(t.forceWorld.z));
        assert.ok(Math.abs(t.forceWorld.z) <= t.maxLongitudinalGrip + 1e-6);
      }
    }

    assert.equal(crossedZero, true, 'Chassis should smoothly cross from negative Z velocity to positive Z velocity');

    // Let settle after impulse stops
    for (let i = 0; i < 120; i++) {
      stepLocked();
    }
    assert.ok(Math.abs(carBody.linvel().z) < 0.01);
    assert.ok(Math.abs(tires[0].forceWorld.z) < 50);
  } finally {
    world.free();
  }
});

test('load sensitivity lowers effective friction at higher vertical loads and respects scale clamps', () => {
  const refLoad = DEFAULT_TIRE_PARAMS.referenceLoadN;
  const baseMu = DEFAULT_TIRE_PARAMS.peakLateralFriction;

  const muAtRef = computeEffectiveFriction(baseMu, refLoad, 1.0, DEFAULT_TIRE_PARAMS);
  const muAtDouble = computeEffectiveFriction(baseMu, refLoad * 2, 1.0, DEFAULT_TIRE_PARAMS);
  const muAtExtremeHigh = computeEffectiveFriction(baseMu, refLoad * 20, 1.0, DEFAULT_TIRE_PARAMS);
  const muAtVeryLight = computeEffectiveFriction(baseMu, refLoad * 0.05, 1.0, DEFAULT_TIRE_PARAMS);

  assert.ok(Math.abs(muAtRef - baseMu) < 1e-12);
  assert.ok(muAtDouble < muAtRef, 'Higher normal load must reduce effective friction coefficient');
  assert.ok(
    Math.abs(muAtDouble - baseMu * (1 - DEFAULT_TIRE_PARAMS.loadSensitivity)) < 1e-9,
  );

  // Clamp bounds: minLoadScale (0.78) engages at high load; default loadSensitivity=0.08 yields 1.076 at 5% load
  assert.ok(
    Math.abs(muAtExtremeHigh - baseMu * DEFAULT_TIRE_PARAMS.minLoadScale) < 1e-9,
  );
  assert.ok(
    Math.abs(muAtVeryLight - baseMu * (1 + DEFAULT_TIRE_PARAMS.loadSensitivity * 0.95)) < 1e-9,
  );
  assert.ok(muAtVeryLight <= baseMu * DEFAULT_TIRE_PARAMS.maxLoadScale + 1e-9);

  // Verify maxLoadScale (1.12) actively clamps when higher loadSensitivity exceeds the upper bound
  const highSensParams: TireParams = { ...DEFAULT_TIRE_PARAMS, loadSensitivity: 0.25 };
  const muClampedHigh = computeEffectiveFriction(baseMu, refLoad * 0.05, 1.0, highSensParams);
  assert.ok(
    Math.abs(muClampedHigh - baseMu * DEFAULT_TIRE_PARAMS.maxLoadScale) < 1e-9,
  );

  // Verify solveWheelTireForces peak capacities reflect load sensitivity (non-linear scaling < 2x)
  const tireAtRef = createTireState('FL');
  const tireAtDouble = createTireState('FL');
  solveWheelTireForces(tireAtRef, {
    grounded: true,
    normalLoad: refLoad,
    angularVelocity: 50,
    contactVelocity: { x: 2.5, y: 0, z: -15 },
    wheelForward: DEFAULT_FORWARD,
    wheelRight: DEFAULT_RIGHT,
  });
  solveWheelTireForces(tireAtDouble, {
    grounded: true,
    normalLoad: refLoad * 2,
    angularVelocity: 50,
    contactVelocity: { x: 2.5, y: 0, z: -15 },
    wheelForward: DEFAULT_FORWARD,
    wheelRight: DEFAULT_RIGHT,
  });

  assert.ok(tireAtDouble.maxLateralGrip > tireAtRef.maxLateralGrip);
  assert.ok(tireAtDouble.maxLateralGrip < tireAtRef.maxLateralGrip * 2);
});

test('surface friction scales tire grip and forces proportionally and zeroes at 0', () => {
  const fullGrip = createTireState('FR');
  const halfGrip = createTireState('FR');
  const zeroGrip = createTireState('FR');

  const baseInput = {
    grounded: true,
    normalLoad: STATIC_LOAD_N,
    angularVelocity: 60,
    contactVelocity: { x: 2.0, y: 0, z: -18 },
    wheelForward: DEFAULT_FORWARD,
    wheelRight: DEFAULT_RIGHT,
  };

  solveWheelTireForces(fullGrip, { ...baseInput, surfaceFriction: 1.0 });
  solveWheelTireForces(halfGrip, { ...baseInput, surfaceFriction: 0.5 });
  solveWheelTireForces(zeroGrip, { ...baseInput, surfaceFriction: 0 });

  assert.ok(Math.abs(halfGrip.maxLongitudinalGrip - fullGrip.maxLongitudinalGrip * 0.5) < 1e-9);
  assert.ok(Math.abs(halfGrip.maxLateralGrip - fullGrip.maxLateralGrip * 0.5) < 1e-9);
  assert.ok(Math.abs(halfGrip.longitudinalForce - fullGrip.longitudinalForce * 0.5) < 1e-9);
  assert.ok(Math.abs(halfGrip.lateralForce - fullGrip.lateralForce * 0.5) < 1e-9);
  assert.ok(Math.abs(halfGrip.forceWorld.x - fullGrip.forceWorld.x * 0.5) < 1e-9);
  assert.ok(Math.abs(halfGrip.forceWorld.z - fullGrip.forceWorld.z * 0.5) < 1e-9);

  assert.equal(zeroGrip.maxLongitudinalGrip, 0);
  assert.equal(zeroGrip.maxLateralGrip, 0);
  assert.equal(zeroGrip.longitudinalForce, 0);
  assert.equal(zeroGrip.lateralForce, 0);
  assert.deepEqual(zeroGrip.forceWorld, { x: 0, y: 0, z: 0 });
});

test('controlled synthetic wheel angular velocity produces longitudinal braking deceleration in Rapier', async () => {
  await RAPIER.init();

  async function simulateSyntheticForwardRun(slipFactor: number): Promise<{
    endSpeed: number;
    firstLongForce: number;
    firstForceZ: number;
    pitchRotX: number;
    frontLoad: number;
    rearLoad: number;
  }> {
    const world = new RAPIER.World({ x: 0, y: -9.81, z: 0 });
    world.timestep = FIXED_TIMESTEP;

    const road = world.createRigidBody(RAPIER.RigidBodyDesc.fixed().setTranslation(0, -0.5, 0));
    world.createCollider(RAPIER.ColliderDesc.cuboid(50, 0.5, 450), road);

    const carBody = world.createRigidBody(
      RAPIER.RigidBodyDesc.dynamic()
        .setTranslation(0, CAR_CONFIG.restingBodyY, 0)
        .setLinearDamping(0)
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

    const wheels = createDefaultFourWheels(DEFAULT_SUSPENSION_PARAMS);
    const tires = createDefaultFourTires();
    const maxRayLength = DEFAULT_SUSPENSION_PARAMS.restLength + DEFAULT_SUSPENSION_PARAMS.wheelRadius;
    const forward = { x: 0, y: 0, z: -1 };
    const right = { x: 1, y: 0, z: 0 };

    // Initialize query pipeline and settle at rest
    for (let s = 0; s < 60; s++) {
      world.step();
    }
    carBody.setTranslation({ x: 0, y: CAR_CONFIG.restingBodyY, z: 0 }, true);
    carBody.setRotation({ x: 0, y: 0, z: 0, w: 1 }, true);
    carBody.setLinvel({ x: 0, y: 0, z: -20.0 }, true);
    carBody.setAngvel({ x: 0, y: 0, z: 0 }, true);

    let firstLongForce = 0;
    let firstForceZ = 0;

    for (let step = 0; step < 60; step++) {
      carBody.resetForces(false);
      carBody.resetTorques(false);

      const pos = carBody.translation();
      const rot = carBody.rotation();
      const q = new THREE.Quaternion(rot.x, rot.y, rot.z, rot.w);
      const down = new THREE.Vector3(0, -1, 0).applyQuaternion(q).normalize();

      const hits = wheels.map((w) => {
        const hp = new THREE.Vector3(w.hardpointLocal.x, w.hardpointLocal.y, w.hardpointLocal.z)
          .applyQuaternion(q)
          .add(new THREE.Vector3(pos.x, pos.y, pos.z));
        const ray = new RAPIER.Ray(
          { x: hp.x, y: hp.y, z: hp.z },
          { x: down.x, y: down.y, z: down.z },
        );
        const hit = world.castRayAndGetNormal(ray, maxRayLength, true, undefined, undefined, undefined, carBody);
        if (!hit) return null;
        return {
          distance: hit.timeOfImpact,
          point: {
            x: hp.x + down.x * hit.timeOfImpact,
            y: hp.y + down.y * hit.timeOfImpact,
            z: hp.z + down.z * hit.timeOfImpact,
          },
          normal: hit.normal,
        };
      }) as [WheelRayHit | null, WheelRayHit | null, WheelRayHit | null, WheelRayHit | null];

      solveSuspensionForces(wheels, hits, FIXED_TIMESTEP, DEFAULT_SUSPENSION_PARAMS);

      for (let i = 0; i < 4; i++) {
        const w = wheels[i];
        if (!w.grounded || w.totalForce <= 0) continue;

        carBody.addForceAtPoint(
          { x: w.hitNormal.x * w.totalForce, y: w.hitNormal.y * w.totalForce, z: w.hitNormal.z * w.totalForce },
          w.hitPoint,
          true,
        );

        const velAtPt = carBody.velocityAtPoint(w.hitPoint);
        computeWheelContactBasis(rot, 0, w.hitNormal, forward, right);
        const vLong = velAtPt.x * forward.x + velAtPt.y * forward.y + velAtPt.z * forward.z;
        // Synthetic wheel angular velocity: slipFactor=1.0 is pure free-rolling, 0.88 is -12% ABS braking
        const syntheticOmega = (vLong * slipFactor) / DEFAULT_TIRE_PARAMS.wheelRadius;

        solveWheelTireForces(tires[i], {
          grounded: true,
          normalLoad: w.totalForce,
          angularVelocity: syntheticOmega,
          contactVelocity: velAtPt,
          wheelForward: forward,
          wheelRight: right,
          surfaceFriction: 1.0,
        });

        carBody.addForceAtPoint(tires[i].forceWorld, w.hitPoint, true);
      }

      if (step === 0) {
        firstLongForce = tires[0].longitudinalForce;
        firstForceZ = tires[0].forceWorld.z;
      }

      world.step();
    }

    const result = {
      endSpeed: -carBody.linvel().z,
      firstLongForce,
      firstForceZ,
      pitchRotX: carBody.rotation().x,
      frontLoad: tires[0].normalLoad,
      rearLoad: tires[2].normalLoad,
    };
    world.free();
    return result;
  }

  // Free-rolling baseline (1.00 * vLong / R): chassis maintains ~20 m/s with negligible deceleration
  const freeRoll = await simulateSyntheticForwardRun(1.0);
  assert.ok(Math.abs(freeRoll.firstLongForce) < 1e-6);
  assert.ok(freeRoll.endSpeed > 19.99, `Free-rolling baseline should coast cleanly, got ${freeRoll.endSpeed}`);

  // Controlled synthetic braking (0.88 * vLong / R, i.e. -12% slip ratio, NOT locked omega=0)
  const braking = await simulateSyntheticForwardRun(0.88);
  assert.ok(braking.firstLongForce < -2500, `Expected strong negative longitudinal braking force, got ${braking.firstLongForce}`);
  assert.ok(braking.firstForceZ > 2500, 'Braking force in world space must act along +Z opposing -Z forward travel');
  assert.ok(
    braking.endSpeed < 15.5,
    `Expected chassis to decelerate significantly over 0.5 s of braking, got ${braking.endSpeed} m/s`,
  );
  assert.ok(braking.pitchRotX < 0, 'Braking below CoM must induce forward nose-dive pitch');
  assert.ok(braking.frontLoad > braking.rearLoad, 'Braking pitch must transfer load onto the front axle');
});
