import test from 'node:test';
import assert from 'node:assert/strict';
import RAPIER from '@dimforge/rapier3d-compat';
import * as THREE from 'three';
import {
  FIXED_TIMESTEP,
  computeContactDirectionalInverseMass,
  createPhysicsSimulation,
} from '../physics';
import { CAR_CONFIG, SUSPENSION_CONFIG, TIRE_CONFIG, WHEEL_DYNAMICS_CONFIG } from '../worldConfig';
import {
  DEFAULT_SUSPENSION_PARAMS,
  WheelRayHit,
  createDefaultFourWheels,
  solveSuspensionForces,
} from './suspension';
import {
  DEFAULT_TIRE_PARAMS,
  TireContactInput,
  computeWheelContactBasis,
  createDefaultFourTires,
  createTireState,
  solveWheelTireForces,
} from './tireModel';
import {
  DEFAULT_WHEEL_ROTATION_PARAMS,
  computeTireReactionTorque,
  createDefaultFourWheelRotations,
  createWheelRotationState,
  initializeWheelOnGroundContact,
  resetWheelRotationState,
  solveCoupledWheelSubstep,
  stepWheelRotation,
} from './wheelDynamics';

const STATIC_LOAD_N = TIRE_CONFIG.referenceLoadN;
const DEFAULT_FORWARD = { x: 0, y: 0, z: -1 };
const DEFAULT_RIGHT = { x: 1, y: 0, z: 0 };

function computeTotalLinearAndWheelMomentum(
  massKg: number,
  forwardSpeed: number,
  rotations: ReturnType<typeof createDefaultFourWheelRotations>,
): number {
  let total = massKg * forwardSpeed;
  for (const r of rotations) {
    total += (r.rotationalInertia * r.angularVelocity) / r.wheelRadius;
  }
  return total;
}

function computeTotalMechanicalEnergy(
  massKg: number,
  linVel: { x: number; y: number; z: number },
  angVel: { x: number; y: number; z: number },
  rotations: ReturnType<typeof createDefaultFourWheelRotations>,
): number {
  const vSq = linVel.x * linVel.x + linVel.y * linVel.y + linVel.z * linVel.z;
  const transKe = 0.5 * massKg * vSq;
  const rotBodyKe =
    0.5 *
    (SUSPENSION_CONFIG.principalInertia.x * angVel.x * angVel.x +
      SUSPENSION_CONFIG.principalInertia.y * angVel.y * angVel.y +
      SUSPENSION_CONFIG.principalInertia.z * angVel.z * angVel.z);
  let wheelKe = 0;
  for (const r of rotations) {
    wheelKe += 0.5 * r.rotationalInertia * r.angularVelocity * r.angularVelocity;
  }
  return transKe + rotBodyKe + wheelKe;
}

test('grounded wheel converges smoothly to free-rolling speed (v_long / R) from mismatched spin', () => {
  const wheelRadius = WHEEL_DYNAMICS_CONFIG.wheelRadius;
  assert.equal(wheelRadius, 0.34);
  assert.equal(WHEEL_DYNAMICS_CONFIG.rotationalInertia, 1.5);

  const forwardSpeed = 14.0;
  const expectedFreeOmega = forwardSpeed / wheelRadius;

  // Case A: Wheel starts stationary (omega = 0) while rolling forward at 14 m/s
  const spinUpTire = createTireState('FL');
  const spinUpRot = createWheelRotationState('FL');
  spinUpRot.initialized = true;
  spinUpRot.angularVelocity = 0;

  for (let step = 0; step < 60; step++) {
    solveWheelTireForces(spinUpTire, {
      grounded: true,
      normalLoad: STATIC_LOAD_N,
      angularVelocity: spinUpRot.angularVelocity,
      contactVelocity: { x: 0, y: 0, z: -forwardSpeed },
      wheelForward: DEFAULT_FORWARD,
      wheelRight: DEFAULT_RIGHT,
      surfaceFriction: 1.0,
    });

    stepWheelRotation(
      spinUpRot,
      {
        grounded: true,
        longitudinalSpeed: forwardSpeed,
        longitudinalForce: spinUpTire.longitudinalForce,
        maxLongitudinalGrip: spinUpTire.maxLongitudinalGrip,
        driveTorque: 0,
        brakeTorque: 0,
      },
      FIXED_TIMESTEP,
    );
  }

  assert.ok(
    Math.abs(spinUpRot.angularVelocity - expectedFreeOmega) < 1e-3,
    `Expected convergence to ${expectedFreeOmega} rad/s, got ${spinUpRot.angularVelocity}`,
  );
  assert.ok(Math.abs(spinUpRot.angularAcceleration) < 0.05);

  // Case B: Wheel starts overspeeding (2x free rolling) and slows down cleanly via tire reaction torque
  const spinDownTire = createTireState('FR');
  const spinDownRot = createWheelRotationState('FR');
  spinDownRot.initialized = true;
  spinDownRot.angularVelocity = expectedFreeOmega * 2.0;

  for (let step = 0; step < 60; step++) {
    solveWheelTireForces(spinDownTire, {
      grounded: true,
      normalLoad: STATIC_LOAD_N,
      angularVelocity: spinDownRot.angularVelocity,
      contactVelocity: { x: 0, y: 0, z: -forwardSpeed },
      wheelForward: DEFAULT_FORWARD,
      wheelRight: DEFAULT_RIGHT,
      surfaceFriction: 1.0,
    });

    stepWheelRotation(
      spinDownRot,
      {
        grounded: true,
        longitudinalSpeed: forwardSpeed,
        longitudinalForce: spinDownTire.longitudinalForce,
        maxLongitudinalGrip: spinDownTire.maxLongitudinalGrip,
        driveTorque: 0,
        brakeTorque: 0,
      },
      FIXED_TIMESTEP,
    );
  }

  assert.ok(Math.abs(spinDownRot.angularVelocity - expectedFreeOmega) < 1e-3);
});

test('coupled solver matches Magic Formula longitudinal force and action-reaction impulse under nonzero drive torque', () => {
  const R = DEFAULT_WHEEL_ROTATION_PARAMS.wheelRadius;
  assert.equal(computeTireReactionTorque(1000, R), -1000 * R);
  assert.equal(computeTireReactionTorque(-2500, R), 2500 * R);
  assert.equal(computeTireReactionTorque(0, R), 0);

  // Regression check for the audit case: driveTorque = 2000 N·m at mid-slip (~0.045)
  // Must NOT overestimate tire force above the Magic Formula and must satisfy exact impulse balance.
  const tire = createTireState('RL');
  const rot = createWheelRotationState('RL');
  const tireInput: TireContactInput = {
    grounded: true,
    normalLoad: STATIC_LOAD_N,
    angularVelocity: 0,
    contactVelocity: { x: 0, y: 0, z: -15 },
    wheelForward: DEFAULT_FORWARD,
    wheelRight: DEFAULT_RIGHT,
    surfaceFriction: 1.0,
  };
  const v1Scratch = { x: 0, y: 0, z: 0 };
  const subDt = FIXED_TIMESTEP / 8;
  const invContactMass = 1 / 298;
  let vLong = 15.0;
  rot.initialized = true;
  rot.angularVelocity = vLong / R + 2.0;

  for (let s = 0; s < 8; s++) {
    const omegaBefore = rot.angularVelocity;
    const vContact = { x: 0, y: 0, z: -vLong };
    solveCoupledWheelSubstep(
      rot,
      tire,
      tireInput,
      v1Scratch,
      {
        normalLoad: STATIC_LOAD_N,
        contactVelocity: vContact,
        wheelForward: DEFAULT_FORWARD,
        wheelRight: DEFAULT_RIGHT,
        invContactMass,
        driveTorque: 2000,
        brakeTorque: 0,
        surfaceFriction: 1.0,
      },
      subDt,
    );

    const fx = tire.longitudinalForce;
    assert.ok(Math.abs(fx) <= tire.maxLongitudinalGrip + 1e-6);

    // Exact action-reaction identity: I_w * (omega_1 - omega_0) / subDt === -fx * R + driveTorque
    const dOmega = rot.angularVelocity - omegaBefore;
    const lhs = (rot.rotationalInertia * dOmega) / subDt;
    const rhs = -fx * R + rot.externalTorque;
    assert.ok(
      Math.abs(lhs - rhs) < 0.02,
      `Impulse mismatch during nonzero drive torque: lhs=${lhs}, rhs=${rhs}`,
    );

    // Verify converged force matches direct Magic Formula evaluation at post-step state
    vLong += fx * invContactMass * subDt;
    const verifyTire = createTireState('RL');
    solveWheelTireForces(verifyTire, {
      grounded: true,
      normalLoad: STATIC_LOAD_N,
      angularVelocity: rot.angularVelocity,
      contactVelocity: { x: 0, y: 0, z: -vLong },
      wheelForward: DEFAULT_FORWARD,
      wheelRight: DEFAULT_RIGHT,
      surfaceFriction: 1.0,
    });
    assert.ok(
      Math.abs(fx - verifyTire.longitudinalForce) < 0.01,
      `Tire force mismatch: coupled=${fx} vs MF=${verifyTire.longitudinalForce}`,
    );
  }
});

test('contact directional inverse effective mass distinguishes 1-wheel, 2-wheel, 4-wheel, and rotated chassis', () => {
  const invM = 1 / CAR_CONFIG.massKg;
  const invI = {
    x: 1 / SUSPENSION_CONFIG.principalInertia.x,
    y: 1 / SUSPENSION_CONFIG.principalInertia.y,
    z: 1 / SUSPENSION_CONFIG.principalInertia.z,
  };
  const qIdentity = new THREE.Quaternion();
  const leverFL = {
    x: -CAR_CONFIG.trackHalfWidth,
    y: -(CAR_CONFIG.restingBodyY + SUSPENSION_CONFIG.centerOfMassLocal.y),
    z: CAR_CONFIG.frontAxleZ,
  };
  const gFL = computeContactDirectionalInverseMass(
    invM,
    invI,
    qIdentity,
    leverFL,
    DEFAULT_FORWARD,
  );
  // Single wheel along -Z induces translation + pitch (r_y) + yaw (r_x):
  // 1/1380 + (-0.44)^2 / 1695 + (-0.87)^2 / 2010
  const expectedSingleG =
    invM + (leverFL.y * leverFL.y) * invI.x + (leverFL.x * leverFL.x) * invI.y;
  assert.ok(Math.abs(gFL - expectedSingleG) < 1e-12);

  // Under a 90-degree yaw rotation, world lever and forward rotate together -> invariant scalar inverse mass
  const qYaw90 = new THREE.Quaternion().setFromAxisAngle(new THREE.Vector3(0, 1, 0), Math.PI / 2);
  const rotatedLever = new THREE.Vector3(leverFL.x, leverFL.y, leverFL.z).applyQuaternion(qYaw90);
  const rotatedFwd = new THREE.Vector3(0, 0, -1).applyQuaternion(qYaw90);
  const gRotated = computeContactDirectionalInverseMass(
    invM,
    invI,
    qYaw90,
    rotatedLever,
    rotatedFwd,
  );
  assert.ok(Math.abs(gRotated - gFL) < 1e-12);
});

test('all four wheels maintain independent rotational states and reset cleanly', () => {
  const wheels = createDefaultFourWheelRotations();
  assert.equal(wheels.length, 4);
  assert.deepEqual(
    wheels.map((w) => w.id),
    ['FL', 'FR', 'RL', 'RR'],
  );

  initializeWheelOnGroundContact(wheels[0], 10);
  initializeWheelOnGroundContact(wheels[1], 18);
  initializeWheelOnGroundContact(wheels[2], 0);
  initializeWheelOnGroundContact(wheels[3], -6);

  stepWheelRotation(
    wheels[0],
    {
      grounded: false,
      longitudinalSpeed: 0,
      longitudinalForce: 0,
      maxLongitudinalGrip: 0,
      driveTorque: 0,
      brakeTorque: 0,
    },
    FIXED_TIMESTEP,
  );
  stepWheelRotation(
    wheels[1],
    {
      grounded: true,
      longitudinalSpeed: 18,
      longitudinalForce: 0,
      maxLongitudinalGrip: 3500,
      driveTorque: 400,
      brakeTorque: 0,
    },
    FIXED_TIMESTEP,
  );
  stepWheelRotation(
    wheels[2],
    {
      grounded: true,
      longitudinalSpeed: 0,
      longitudinalForce: 0,
      maxLongitudinalGrip: 3500,
      driveTorque: 0,
      brakeTorque: 0,
    },
    FIXED_TIMESTEP,
  );
  stepWheelRotation(
    wheels[3],
    {
      grounded: false,
      longitudinalSpeed: 0,
      longitudinalForce: 0,
      maxLongitudinalGrip: 0,
      driveTorque: 0,
      brakeTorque: 300,
    },
    FIXED_TIMESTEP,
  );

  assert.ok(Math.abs(wheels[0].angularVelocity - 10 / 0.34) < 1e-12);
  assert.ok(wheels[1].angularVelocity > 18 / 0.34);
  assert.equal(wheels[2].angularVelocity, 0);
  assert.ok(wheels[3].angularVelocity > -6 / 0.34 && wheels[3].angularVelocity < 0);

  resetWheelRotationState(wheels[1]);
  assert.equal(wheels[1].angularVelocity, 0);
  assert.equal(wheels[1].initialized, false);
  assert.notEqual(wheels[0].angularVelocity, 0);
});

test('airborne wheels preserve angularVelocity, generate zero tire forces, and survive repeated air-ground transitions', async () => {
  const sim = await createPhysicsSimulation();
  try {
    for (let i = 0; i < 240; i++) {
      sim.step(FIXED_TIMESTEP);
    }

    // Spin up all four wheels at -18 m/s
    sim.carBody.setLinvel({ x: 0, y: 0, z: -18 }, true);
    for (let i = 0; i < 30; i++) {
      sim.step(FIXED_TIMESTEP);
    }

    const groundOmegas1 = sim.getWheelRotations().map((r) => r.angularVelocity);
    const groundSpinAngles1 = sim.getWheelRotations().map((r) => r.spinAngle);
    for (let i = 0; i < 4; i++) {
      assert.ok(groundOmegas1[i] > 45);
    }

    // Transition 1: ground -> air
    sim.carBody.setTranslation({ x: 0, y: 3.5, z: -10 }, true);
    sim.carBody.setLinvel({ x: 0, y: 4.0, z: -18 }, true);
    for (let step = 0; step < 30; step++) {
      sim.step(FIXED_TIMESTEP);
      for (let i = 0; i < 4; i++) {
        assert.equal(sim.getWheelStates()[i].grounded, false);
        assert.equal(sim.getTireStates()[i].longitudinalForce, 0);
        assert.equal(sim.getTireStates()[i].lateralForce, 0);
        assert.equal(sim.getWheelRotations()[i].tireReactionTorque, 0);
      }
    }
    const airOmegas = sim.getWheelRotations().map((r) => r.angularVelocity);
    const airSpinAngles = sim.getWheelRotations().map((r) => r.spinAngle);
    for (let i = 0; i < 4; i++) {
      assert.ok(Math.abs(airOmegas[i] - groundOmegas1[i]) < 1e-9);
      assert.ok(airSpinAngles[i] < groundSpinAngles1[i] - 5.0);
      assert.equal(sim.getWheelStates()[i].spinAngle, sim.getWheelRotations()[i].spinAngle);
    }

    // Transition 2: air -> ground (wheels stay initialized, interact physically on re-contact) -> air -> ground
    sim.carBody.setTranslation({ x: 0, y: 1.1, z: -15 }, true);
    sim.carBody.setLinvel({ x: 0, y: -1.5, z: -17 }, true);
    for (let step = 0; step < 90; step++) {
      sim.step(FIXED_TIMESTEP);
    }
    assert.ok(sim.getWheelStates().every((w) => w.grounded));
    const vz2 = -sim.carBody.linvel().z;
    for (const r of sim.getWheelRotations()) {
      assert.ok(Math.abs(r.angularVelocity * r.wheelRadius - vz2) < 0.15);
    }
  } finally {
    sim.dispose();
  }
});

test('first ground contact initializes wheel angular velocity cleanly without landing braking impulse', async () => {
  const state = createWheelRotationState('FL');
  assert.equal(state.initialized, false);
  assert.equal(initializeWheelOnGroundContact(state, 20), true);
  assert.equal(state.initialized, true);
  assert.ok(Math.abs(state.angularVelocity - 20 / 0.34) < 1e-12);
  state.angularVelocity = 12;
  assert.equal(initializeWheelOnGroundContact(state, 20), false);
  assert.equal(state.angularVelocity, 12);

  const sim = await createPhysicsSimulation();
  try {
    sim.resetCarDrop(0.85);
    sim.carBody.setLinvel({ x: 0, y: 0, z: -20 }, true);

    let firstTouchdownStep = -1;
    let maxLandingLongForce = 0;

    for (let step = 0; step < 90; step++) {
      sim.step(FIXED_TIMESTEP);
      const anyGrounded = sim.getWheelStates().some((w) => w.grounded);
      if (anyGrounded && firstTouchdownStep === -1) {
        firstTouchdownStep = step;
        for (const t of sim.getTireStates()) {
          maxLandingLongForce = Math.max(maxLandingLongForce, Math.abs(t.longitudinalForce));
        }
      }
      if (!anyGrounded) {
        for (const r of sim.getWheelRotations()) {
          assert.equal(r.initialized, false);
          assert.equal(r.angularVelocity, 0);
        }
      }
    }

    assert.ok(firstTouchdownStep >= 5);
    assert.ok(
      maxLandingLongForce < 50,
      `Expected no touchdown braking spike on first ground contact, got ${maxLandingLongForce} N`,
    );

    const endForwardSpeed = -sim.carBody.linvel().z;
    assert.ok(endForwardSpeed > 19.65);
    for (const r of sim.getWheelRotations()) {
      assert.equal(r.initialized, true);
      assert.ok(Math.abs(r.angularVelocity * r.wheelRadius - endForwardSpeed) < 0.25);
    }
  } finally {
    sim.dispose();
  }
});

test('quantitative momentum and energy conservation during 4-wheel free-rolling spin-up in Rapier', async () => {
  const sim = await createPhysicsSimulation();
  try {
    for (let i = 0; i < 240; i++) {
      sim.step(FIXED_TIMESTEP);
    }

    const vStart = 15.0;
    sim.carBody.setLinvel({ x: 0, y: 0, z: -vStart }, true);

    const p0 = computeTotalLinearAndWheelMomentum(
      CAR_CONFIG.massKg,
      vStart,
      sim.getWheelRotations() as ReturnType<typeof createDefaultFourWheelRotations>,
    );
    const ke0 = computeTotalMechanicalEnergy(
      CAR_CONFIG.massKg,
      sim.carBody.linvel(),
      sim.carBody.angvel(),
      sim.getWheelRotations() as ReturnType<typeof createDefaultFourWheelRotations>,
    );

    let dampMomentumLoss = 0;
    for (let step = 0; step < 15; step++) {
      const pChassisBefore = CAR_CONFIG.massKg * -sim.carBody.linvel().z;
      sim.step(FIXED_TIMESTEP);
      // Rapier linearDamping=0.02 removes ~ 0.02 * pChassis * dt each step
      dampMomentumLoss += 0.02 * pChassisBefore * FIXED_TIMESTEP;

      const keNow = computeTotalMechanicalEnergy(
        CAR_CONFIG.massKg,
        sim.carBody.linvel(),
        sim.carBody.angvel(),
        sim.getWheelRotations() as ReturnType<typeof createDefaultFourWheelRotations>,
      );
      assert.ok(keNow <= ke0 + 1e-3, `Artificial energy gain detected at step ${step}: ${keNow} > ${ke0}`);
    }

    const pEnd = computeTotalLinearAndWheelMomentum(
      CAR_CONFIG.massKg,
      -sim.carBody.linvel().z,
      sim.getWheelRotations() as ReturnType<typeof createDefaultFourWheelRotations>,
    );
    const expectedPEnd = p0 - dampMomentumLoss;
    // Allow small tolerance (< 1.5 kg·m/s out of 20,700 = 0.007%) for linearDamping integration order
    assert.ok(
      Math.abs(pEnd - expectedPEnd) < 1.5,
      `Momentum conservation drift: pEnd=${pEnd}, expected=${expectedPEnd}`,
    );

    // Wheels should now match chassis free-rolling speed closely
    const vEnd = -sim.carBody.linvel().z;
    for (const r of sim.getWheelRotations()) {
      assert.ok(Math.abs(r.angularVelocity * r.wheelRadius - vEnd) < 0.05);
    }
  } finally {
    sim.dispose();
  }
});

test('single-wheel grounded contact uses exact 1-wheel effective mass and conserves momentum without double-counting', async () => {
  await RAPIER.init();
  const world = new RAPIER.World({ x: 0, y: -9.81, z: 0 });
  world.timestep = FIXED_TIMESTEP;

  try {
    // Raised curb collider ONLY under FL (x in [-2.5, -0.4], top at y = 0.0) so FR/RL/RR stay airborne
    const curb = world.createRigidBody(RAPIER.RigidBodyDesc.fixed().setTranslation(-1.1, -0.5, -1.32));
    world.createCollider(RAPIER.ColliderDesc.cuboid(0.7, 0.5, 1.0), curb);

    const carBody = world.createRigidBody(
      RAPIER.RigidBodyDesc.dynamic()
        .setTranslation(0, CAR_CONFIG.restingBodyY, 0)
        .setLinearDamping(0)
        .setAngularDamping(0),
    );
    carBody.setGravityScale(0, true); // Isolate horizontal tire-wheel momentum exchange cleanly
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

    const wheels = createDefaultFourWheels(DEFAULT_SUSPENSION_PARAMS);
    const tires = createDefaultFourTires();
    const rots = createDefaultFourWheelRotations(DEFAULT_WHEEL_ROTATION_PARAMS);
    rots[0].initialized = true; // Force FL to start at omega = 0 while chassis moves at -12 m/s

    const invM = 1 / CAR_CONFIG.massKg;
    const invI = {
      x: 1 / SUSPENSION_CONFIG.principalInertia.x,
      y: 1 / SUSPENSION_CONFIG.principalInertia.y,
      z: 1 / SUSPENSION_CONFIG.principalInertia.z,
    };
    const tireInput: TireContactInput = {
      grounded: true,
      normalLoad: STATIC_LOAD_N,
      angularVelocity: 0,
      contactVelocity: { x: 0, y: 0, z: 0 },
      wheelForward: DEFAULT_FORWARD,
      wheelRight: DEFAULT_RIGHT,
      surfaceFriction: 1.0,
    };
    const v1Scratch = { x: 0, y: 0, z: 0 };
    const maxRayLength = DEFAULT_SUSPENSION_PARAMS.restLength + DEFAULT_SUSPENSION_PARAMS.wheelRadius;

    // Step world once at zero velocity to populate Rapier's raycast BVH query pipeline
    world.step();
    carBody.setTranslation({ x: 0, y: CAR_CONFIG.restingBodyY, z: 0 }, true);
    carBody.setRotation({ x: 0, y: 0, z: 0, w: 1 }, true);
    carBody.setLinvel({ x: 0, y: 0, z: -12 }, true);
    carBody.setAngvel({ x: 0, y: 0, z: 0 }, true);
    const p0 = CAR_CONFIG.massKg * 12;
    const ke0 = 0.5 * CAR_CONFIG.massKg * 144;

    // Step 1 frame of 1-wheel FL contact
    const pos = carBody.translation();
    const rot = carBody.rotation();
    const q = new THREE.Quaternion(rot.x, rot.y, rot.z, rot.w);
    const down = new THREE.Vector3(0, -1, 0).applyQuaternion(q);
    const hits = wheels.map((w) => {
      const hp = new THREE.Vector3(w.hardpointLocal.x, w.hardpointLocal.y, w.hardpointLocal.z)
        .applyQuaternion(q)
        .add(new THREE.Vector3(pos.x, pos.y, pos.z));
      const hit = world.castRayAndGetNormal(
        new RAPIER.Ray(hp, down),
        maxRayLength,
        true,
        undefined,
        undefined,
        undefined,
        carBody,
      );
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

    assert.ok(hits[0] !== null, 'FL must contact the curb');
    assert.equal(hits[1], null);
    assert.equal(hits[2], null);
    assert.equal(hits[3], null);

    solveSuspensionForces(wheels, hits, FIXED_TIMESTEP, DEFAULT_SUSPENSION_PARAMS);
    const fl = wheels[0];
    const comWorld = carBody.worldCom();
    const lever = {
      x: fl.hitPoint.x - comWorld.x,
      y: fl.hitPoint.y - comWorld.y,
      z: fl.hitPoint.z - comWorld.z,
    };
    const gFL = computeContactDirectionalInverseMass(invM, invI, q, lever, DEFAULT_FORWARD);
    // Exact 1-wheel effective mass (~796 kg with yaw+pitch lever arm)
    assert.ok(1 / gFL > 700 && 1 / gFL < 900);

    let fxSum = 0;
    const subDt = FIXED_TIMESTEP / 8;
    const vTrack = { ...carBody.linvel() };
    const wTrack = { ...carBody.angvel() };

    for (let s = 0; s < 8; s++) {
      const vc = {
        x: vTrack.x + (wTrack.y * lever.z - wTrack.z * lever.y),
        y: vTrack.y + (wTrack.z * lever.x - wTrack.x * lever.z),
        z: vTrack.z + (wTrack.x * lever.y - wTrack.y * lever.x),
      };
      solveCoupledWheelSubstep(
        rots[0],
        tires[0],
        tireInput,
        v1Scratch,
        {
          normalLoad: fl.totalForce,
          contactVelocity: vc,
          wheelForward: DEFAULT_FORWARD,
          wheelRight: DEFAULT_RIGHT,
          invContactMass: gFL,
          driveTorque: 0,
          brakeTorque: 0,
        },
        subDt,
      );
      fxSum += tires[0].longitudinalForce;
      const jz = -tires[0].longitudinalForce * subDt;
      vTrack.z += jz * invM;
      wTrack.x += lever.y * jz * invI.x;
      wTrack.y += -lever.x * jz * invI.y;
    }

    const avgFx = fxSum / 8;
    carBody.addForceAtPoint({ x: 0, y: 0, z: -avgFx }, fl.hitPoint, true);
    world.step();

    const pEnd =
      CAR_CONFIG.massKg * -carBody.linvel().z +
      (rots[0].rotationalInertia * rots[0].angularVelocity) / rots[0].wheelRadius;
    assert.ok(
      Math.abs(pEnd - p0) < 0.05,
      `1-wheel momentum must be conserved exactly: p0=${p0}, pEnd=${pEnd}`,
    );
    assert.equal(rots[1].angularVelocity, 0);
    assert.equal(rots[2].angularVelocity, 0);
    assert.equal(rots[3].angularVelocity, 0);

    const keEnd = computeTotalMechanicalEnergy(
      CAR_CONFIG.massKg,
      carBody.linvel(),
      carBody.angvel(),
      rots,
    );
    assert.ok(keEnd <= ke0 + 1e-6);
  } finally {
    world.free();
  }
});

test('createPhysicsSimulation() integration with controlled driveTorque and brakeTorque conserves impulse balance', async () => {
  const sim = await createPhysicsSimulation();
  try {
    for (let i = 0; i < 240; i++) {
      sim.step(FIXED_TIMESTEP);
    }

    // Roll forward at 10 m/s and spin up wheels cleanly
    sim.carBody.setLinvel({ x: 0, y: 0, z: -10 }, true);
    for (let i = 0; i < 10; i++) {
      sim.step(FIXED_TIMESTEP);
    }

    // 1. Controlled RWD drive torque: 900 N·m on RL and RR inside createPhysicsSimulation()
    const pDriveStart = computeTotalLinearAndWheelMomentum(
      CAR_CONFIG.massKg,
      -sim.carBody.linvel().z,
      sim.getWheelRotations() as ReturnType<typeof createDefaultFourWheelRotations>,
    );
    sim.setWheelTorques([
      { driveTorque: 0, brakeTorque: 0 },
      { driveTorque: 0, brakeTorque: 0 },
      { driveTorque: 900, brakeTorque: 0 },
      { driveTorque: 900, brakeTorque: 0 },
    ]);

    let driveImpulseTotal = 0;
    let dampLossDrive = 0;
    for (let step = 0; step < 60; step++) {
      const pChassis = CAR_CONFIG.massKg * -sim.carBody.linvel().z;
      sim.step(FIXED_TIMESTEP);
      dampLossDrive += 0.02 * pChassis * FIXED_TIMESTEP;

      for (let i = 0; i < 4; i++) {
        const r = sim.getWheelRotations()[i];
        const t = sim.getTireStates()[i];
        // Rotational equation I_w * alpha === tau_tire + tau_ext must hold on every wheel
        const rotResidual = Math.abs(
          r.rotationalInertia * r.angularAcceleration - (r.tireReactionTorque + r.externalTorque),
        );
        assert.ok(rotResidual < 1e-2, `Drive rotational residual too large on wheel ${i}: ${rotResidual}`);
        assert.ok(Math.abs(t.longitudinalForce) <= t.maxLongitudinalGrip + 1e-6);
        driveImpulseTotal += (r.externalTorque / r.wheelRadius) * FIXED_TIMESTEP;
      }
    }

    const vAfterDrive = -sim.carBody.linvel().z;
    assert.ok(vAfterDrive > 11.2, `Expected RWD drive acceleration > 11.2 m/s, got ${vAfterDrive}`);
    assert.ok(sim.getWheelRotations()[2].angularVelocity > sim.getWheelRotations()[0].angularVelocity);
    assert.ok(sim.getTireStates()[2].longitudinalForce > 2200);

    const pDriveEnd = computeTotalLinearAndWheelMomentum(
      CAR_CONFIG.massKg,
      vAfterDrive,
      sim.getWheelRotations() as ReturnType<typeof createDefaultFourWheelRotations>,
    );
    const expectedPDriveEnd = pDriveStart + driveImpulseTotal - dampLossDrive;
    assert.ok(
      Math.abs(pDriveEnd - expectedPDriveEnd) < 15.0,
      `Drive momentum mismatch: actual=${pDriveEnd}, expected=${expectedPDriveEnd}`,
    );

    // 2. Controlled 4-wheel braking torque: 1200 N·m per wheel inside createPhysicsSimulation()
    const pBrakeStart = pDriveEnd;
    const keBrakeStart = computeTotalMechanicalEnergy(
      CAR_CONFIG.massKg,
      sim.carBody.linvel(),
      sim.carBody.angvel(),
      sim.getWheelRotations() as ReturnType<typeof createDefaultFourWheelRotations>,
    );
    sim.setWheelTorques([
      { driveTorque: 0, brakeTorque: 1200 },
      { driveTorque: 0, brakeTorque: 1200 },
      { driveTorque: 0, brakeTorque: 1200 },
      { driveTorque: 0, brakeTorque: 1200 },
    ]);

    let brakeImpulseTotal = 0;
    let dampLossBrake = 0;
    for (let step = 0; step < 60; step++) {
      const pChassis = CAR_CONFIG.massKg * -sim.carBody.linvel().z;
      sim.step(FIXED_TIMESTEP);
      dampLossBrake += 0.02 * pChassis * FIXED_TIMESTEP;

      for (let i = 0; i < 4; i++) {
        const r = sim.getWheelRotations()[i];
        const t = sim.getTireStates()[i];
        const rotResidual = Math.abs(
          r.rotationalInertia * r.angularAcceleration - (r.tireReactionTorque + r.externalTorque),
        );
        assert.ok(rotResidual < 1e-2, `Brake rotational residual too large on wheel ${i}: ${rotResidual}`);
        assert.ok(r.angularVelocity >= 0, 'Passive brakes must not reverse wheel spin past zero');
        assert.ok(t.longitudinalForce <= 1.0, 'Braking force must oppose forward travel');
        brakeImpulseTotal += (r.externalTorque / r.wheelRadius) * FIXED_TIMESTEP;
      }
    }

    const vAfterBrake = -sim.carBody.linvel().z;
    assert.ok(vAfterBrake < 8.0, `Expected strong braking deceleration < 8.0 m/s, got ${vAfterBrake}`);
    const keBrakeEnd = computeTotalMechanicalEnergy(
      CAR_CONFIG.massKg,
      sim.carBody.linvel(),
      sim.carBody.angvel(),
      sim.getWheelRotations() as ReturnType<typeof createDefaultFourWheelRotations>,
    );
    assert.ok(keBrakeEnd < keBrakeStart * 0.5);

    const pBrakeEnd = computeTotalLinearAndWheelMomentum(
      CAR_CONFIG.massKg,
      vAfterBrake,
      sim.getWheelRotations() as ReturnType<typeof createDefaultFourWheelRotations>,
    );
    const expectedPBrakeEnd = pBrakeStart + brakeImpulseTotal - dampLossBrake;
    assert.ok(
      Math.abs(pBrakeEnd - expectedPBrakeEnd) < 15.0,
      `Brake momentum mismatch: actual=${pBrakeEnd}, expected=${expectedPBrakeEnd}`,
    );

    // Clear torques and verify resetCarDrop clears them too
    sim.resetCarDrop();
    for (const r of sim.getWheelRotations()) {
      assert.equal(r.angularVelocity, 0);
      assert.equal(r.spinAngle, 0);
      assert.equal(r.externalTorque, 0);
      assert.equal(r.initialized, false);
    }
  } finally {
    sim.dispose();
  }
});

test('tire telemetry fields represent the same simulation interval and match world forces consistently', async () => {
  const sim = await createPhysicsSimulation();
  try {
    for (let i = 0; i < 240; i++) {
      sim.step(FIXED_TIMESTEP);
    }

    // Trigger rapid spin-up transient at -0.35 m/s so substep 0 vs substep 7 differ significantly
    sim.carBody.setLinvel({ x: 0, y: 0, z: -0.35 }, true);
    const basisFwd = { x: 0, y: 0, z: -1 };
    const basisRight = { x: 1, y: 0, z: 0 };

    for (let step = 0; step < 5; step++) {
      const { rotation: rotPreStep } = sim.getCarTransform();
      sim.step(FIXED_TIMESTEP);
      for (let i = 0; i < 4; i++) {
        const w = sim.getWheelStates()[i];
        const t = sim.getTireStates()[i];
        const r = sim.getWheelRotations()[i];
        computeWheelContactBasis(rotPreStep, w.steerAngle, w.hitNormal, basisFwd, basisRight);

        const expectedFxW = basisFwd.x * t.longitudinalForce + basisRight.x * t.lateralForce;
        const expectedFyW = basisFwd.y * t.longitudinalForce + basisRight.y * t.lateralForce;
        const expectedFzW = basisFwd.z * t.longitudinalForce + basisRight.z * t.lateralForce;

        assert.ok(Math.abs(t.forceWorld.x - expectedFxW) < 1e-6);
        assert.ok(Math.abs(t.forceWorld.y - expectedFyW) < 1e-6);
        assert.ok(Math.abs(t.forceWorld.z - expectedFzW) < 1e-6);

        const expectedUtil = Math.hypot(
          t.longitudinalForce / t.maxLongitudinalGrip,
          t.lateralForce / t.maxLateralGrip,
        );
        assert.ok(Math.abs(t.gripUtilization - expectedUtil) < 1e-9);
        assert.ok(t.gripUtilization <= 1 + 1e-9);

        // Consistency of interval averages: sign of averaged slipRatio matches rim - longitudinal speed
        const rimMinusGround = t.wheelRimSpeed - t.longitudinalSpeed;
        if (Math.abs(rimMinusGround) > 1e-4) {
          assert.equal(Math.sign(t.slipRatio), Math.sign(rimMinusGround));
        }

        // Consistency between tire reaction torque and reported longitudinalForce
        assert.ok(Math.abs(r.tireReactionTorque + t.longitudinalForce * r.wheelRadius) < 1e-9);
        assert.ok(
          Math.abs(r.rotationalInertia * r.angularAcceleration - (r.tireReactionTorque + r.externalTorque)) < 1e-3,
        );
      }
    }
  } finally {
    sim.dispose();
  }
});

test('120 Hz wheel rotational dynamics remain stable at very low speed, through zero crossing, and across render rates', async () => {
  for (const speed of [0, 0.05, 0.2, 0.5]) {
    const tire = createTireState('FL');
    const rot = createWheelRotationState('FL');
    rot.initialized = true;
    rot.angularVelocity = 0;

    for (let step = 0; step < 120; step++) {
      solveWheelTireForces(tire, {
        grounded: true,
        normalLoad: STATIC_LOAD_N,
        angularVelocity: rot.angularVelocity,
        contactVelocity: { x: 0, y: 0, z: -speed },
        wheelForward: DEFAULT_FORWARD,
        wheelRight: DEFAULT_RIGHT,
        surfaceFriction: 1.0,
      });

      stepWheelRotation(
        rot,
        {
          grounded: true,
          longitudinalSpeed: speed,
          longitudinalForce: tire.longitudinalForce,
          maxLongitudinalGrip: tire.maxLongitudinalGrip,
          driveTorque: 0,
          brakeTorque: 0,
        },
        FIXED_TIMESTEP,
      );

      assert.ok(Number.isFinite(rot.angularVelocity));
      assert.ok(Number.isFinite(rot.angularAcceleration));
      assert.ok(Number.isFinite(rot.spinAngle));
    }
    assert.ok(Math.abs(rot.angularVelocity * rot.wheelRadius - speed) < 1e-4);
  }

  // Full 120 Hz Rapier low-speed momentum-conserving coast & zero-crossing test
  const sim = await createPhysicsSimulation();
  try {
    for (let i = 0; i < 240; i++) {
      sim.step(FIXED_TIMESTEP);
    }

    sim.carBody.setLinvel({ x: 0, y: 0, z: -0.35 }, true);
    // Exact momentum prediction: 1380 / (1380 + 4 * (1.5 / 0.34^2)) * 0.35 = 0.3373 m/s (with tiny damping)
    for (let i = 0; i < 60; i++) {
      sim.step(FIXED_TIMESTEP);
      if (i >= 2) {
        for (const t of sim.getTireStates()) {
          assert.ok(Math.abs(t.forceWorld.z) < 5, `Unexpected chatter at step ${i}: ${t.forceWorld.z}`);
        }
      }
    }
    const coastSpeed = -sim.carBody.linvel().z;
    const expectedMomentumSpeed =
      (CAR_CONFIG.massKg / (CAR_CONFIG.massKg + 4 * (1.5 / 0.34 ** 2))) * 0.35 * Math.exp(-0.02 * 0.5);
    assert.ok(
      Math.abs(coastSpeed - expectedMomentumSpeed) < 0.005,
      `Expected exact momentum coast speed ${expectedMomentumSpeed}, got ${coastSpeed}`,
    );

    let crossedZero = false;
    for (let i = 0; i < 60; i++) {
      if (i < 10) {
        sim.carBody.applyImpulse({ x: 0, y: 0, z: 120 }, true);
      }
      sim.step(FIXED_TIMESTEP);
      const vz = sim.carBody.linvel().z;
      assert.ok(Number.isFinite(vz));
      if (vz > 0.3) crossedZero = true;
    }
    assert.equal(crossedZero, true);
    for (const r of sim.getWheelRotations()) {
      assert.ok(r.angularVelocity < -0.5);
      assert.ok(Number.isFinite(r.spinAngle));
    }
  } finally {
    sim.dispose();
  }

  // Frame-rate invariance check across 120 Hz, 60 Hz, and 30 Hz render cadences (1.0 s total)
  const runAtCadence = async (dt: number, steps: number) => {
    const s = await createPhysicsSimulation();
    try {
      s.resetCarDrop(0.85);
      s.carBody.setLinvel({ x: 0, y: 0, z: -15 }, true);
      for (let i = 0; i < steps; i++) s.step(dt);
      return {
        z: s.carBody.translation().z,
        omega0: s.getWheelRotations()[0].angularVelocity,
        spin0: s.getWheelRotations()[0].spinAngle,
      };
    } finally {
      s.dispose();
    }
  };

  const r120 = await runAtCadence(1 / 120, 120);
  const r60 = await runAtCadence(1 / 60, 60);
  const r30 = await runAtCadence(1 / 30, 30);
  assert.equal(r60.z, r120.z);
  assert.equal(r30.z, r120.z);
  assert.equal(r60.omega0, r120.omega0);
  assert.equal(r30.omega0, r120.omega0);
  assert.equal(r60.spin0, r120.spin0);
  assert.equal(r30.spin0, r120.spin0);
});

test('forward and reverse travel produce opposite angular velocity and consistent visual spinAngle', async () => {
  const sim = await createPhysicsSimulation();
  try {
    for (let i = 0; i < 240; i++) {
      sim.step(FIXED_TIMESTEP);
    }

    sim.carBody.setLinvel({ x: 0, y: 0, z: -15 }, true);
    const spinForwardStart = sim.getWheelRotations().map((r) => r.spinAngle);
    for (let i = 0; i < 60; i++) {
      sim.step(FIXED_TIMESTEP);
    }
    for (let i = 0; i < 4; i++) {
      const r = sim.getWheelRotations()[i];
      const w = sim.getWheelStates()[i];
      assert.ok(r.angularVelocity > 40);
      assert.ok(r.spinAngle < spinForwardStart[i] - 18);
      assert.equal(w.spinAngle, r.spinAngle);
    }

    sim.carBody.setLinvel({ x: 0, y: 0, z: 12 }, true);
    for (let i = 0; i < 10; i++) {
      sim.step(FIXED_TIMESTEP);
    }
    const spinReverseStart = sim.getWheelRotations().map((r) => r.spinAngle);
    for (let i = 0; i < 60; i++) {
      sim.step(FIXED_TIMESTEP);
    }
    for (let i = 0; i < 4; i++) {
      const r = sim.getWheelRotations()[i];
      const w = sim.getWheelStates()[i];
      assert.ok(r.angularVelocity < -30);
      assert.ok(r.spinAngle > spinReverseStart[i] + 15);
      assert.equal(w.spinAngle, r.spinAngle);
    }
  } finally {
    sim.dispose();
  }
});

test('Rapier CoM matches intended -0.10 m and agrees with custom G_ii, 3D rotation, braking pitch, and momentum conservation', async () => {
  const sim = await createPhysicsSimulation();
  try {
    // 1. Assert Rapier localCom equals intended SUSPENSION_CONFIG.centerOfMassLocal (-0.10 m)
    const localCom = sim.carBody.localCom();
    assert.ok(Math.abs(localCom.x - SUSPENSION_CONFIG.centerOfMassLocal.x) < 1e-6);
    assert.ok(
      Math.abs(localCom.y - SUSPENSION_CONFIG.centerOfMassLocal.y) < 1e-6,
      `Expected Rapier localCom.y = ${SUSPENSION_CONFIG.centerOfMassLocal.y}, got ${localCom.y}`,
    );
    assert.ok(Math.abs(localCom.z - SUSPENSION_CONFIG.centerOfMassLocal.z) < 1e-6);

    // 2. Compare computeContactDirectionalInverseMass against Rapier applyImpulseAtPoint in a rotated 3D chassis pose
    sim.carBody.setLinearDamping(0);
    sim.carBody.setAngularDamping(0);
    sim.carBody.setGravityScale(0, true);

    const invM = 1 / CAR_CONFIG.massKg;
    const invI = {
      x: 1 / SUSPENSION_CONFIG.principalInertia.x,
      y: 1 / SUSPENSION_CONFIG.principalInertia.y,
      z: 1 / SUSPENSION_CONFIG.principalInertia.z,
    };

    const qRot = new THREE.Quaternion().setFromEuler(new THREE.Euler(0.25, -0.7, 0.18, 'YXZ'));
    sim.carBody.setTranslation({ x: 1.5, y: 2.0, z: -3.0 }, true);
    sim.carBody.setRotation({ x: qRot.x, y: qRot.y, z: qRot.z, w: qRot.w }, true);
    sim.carBody.setLinvel({ x: 0, y: 0, z: 0 }, true);
    sim.carBody.setAngvel({ x: 0, y: 0, z: 0 }, true);

    const posRot = sim.carBody.translation();
    const comRot = sim.carBody.worldCom();
    const expectedWorldCom = new THREE.Vector3(
      SUSPENSION_CONFIG.centerOfMassLocal.x,
      SUSPENSION_CONFIG.centerOfMassLocal.y,
      SUSPENSION_CONFIG.centerOfMassLocal.z,
    )
      .applyQuaternion(qRot)
      .add(new THREE.Vector3(posRot.x, posRot.y, posRot.z));
    assert.ok(Math.abs(comRot.x - expectedWorldCom.x) < 1e-5);
    assert.ok(Math.abs(comRot.y - expectedWorldCom.y) < 1e-5);
    assert.ok(Math.abs(comRot.z - expectedWorldCom.z) < 1e-5);

    const leverRot = new THREE.Vector3(-0.87, -0.44, -1.32).applyQuaternion(qRot);
    const hitPtRot = {
      x: comRot.x + leverRot.x,
      y: comRot.y + leverRot.y,
      z: comRot.z + leverRot.z,
    };
    const dirWorld = new THREE.Vector3(0.3, -0.2, -0.9).normalize();
    const gPredRot = computeContactDirectionalInverseMass(invM, invI, qRot, leverRot, dirWorld);

    const impulseMag = 1000 * FIXED_TIMESTEP;
    sim.carBody.applyImpulseAtPoint(
      {
        x: dirWorld.x * impulseMag,
        y: dirWorld.y * impulseMag,
        z: dirWorld.z * impulseMag,
      },
      hitPtRot,
      true,
    );
    const vImp = sim.carBody.linvel();
    const wImp = sim.carBody.angvel();
    const vContact = {
      x: vImp.x + (wImp.y * leverRot.z - wImp.z * leverRot.y),
      y: vImp.y + (wImp.z * leverRot.x - wImp.x * leverRot.z),
      z: vImp.z + (wImp.x * leverRot.y - wImp.y * leverRot.x),
    };
    const gRapierRot =
      (vContact.x * dirWorld.x + vContact.y * dirWorld.y + vContact.z * dirWorld.z) / impulseMag;
    assert.ok(
      Math.abs(gPredRot - gRapierRot) / gRapierRot < 1e-6,
      `3D rotated G_ii mismatch: pred=${gPredRot}, rapier=${gRapierRot}`,
    );

    // 3. Test braking pitch response against Rapier around carBody.worldCom()
    sim.carBody.setGravityScale(1, true);
    sim.resetCarDrop();
    for (let i = 0; i < 240; i++) {
      sim.step(FIXED_TIMESTEP);
    }
    sim.carBody.setLinearDamping(0);
    sim.carBody.setAngularDamping(0);
    sim.carBody.setLinvel({ x: 0, y: 0, z: -20 }, true);
    for (let i = 0; i < 10; i++) {
      sim.step(FIXED_TIMESTEP);
    }

    sim.setWheelTorques([
      { driveTorque: 0, brakeTorque: 1200 },
      { driveTorque: 0, brakeTorque: 1200 },
      { driveTorque: 0, brakeTorque: 1200 },
      { driveTorque: 0, brakeTorque: 1200 },
    ]);
    const wBefore = sim.carBody.angvel();
    const comBeforeBrake = sim.carBody.worldCom();
    sim.step(FIXED_TIMESTEP);
    const wAfter = sim.carBody.angvel();

    let netPitchTorqueX = 0;
    for (let i = 0; i < 4; i++) {
      const w = sim.getWheelStates()[i];
      const t = sim.getTireStates()[i];
      const rx = w.hitPoint.x - comBeforeBrake.x;
      const ry = w.hitPoint.y - comBeforeBrake.y;
      const rz = w.hitPoint.z - comBeforeBrake.z;
      const fxW = w.hitNormal.x * w.totalForce + t.forceWorld.x;
      const fyW = w.hitNormal.y * w.totalForce + t.forceWorld.y;
      const fzW = w.hitNormal.z * w.totalForce + t.forceWorld.z;
      netPitchTorqueX += ry * fzW - rz * fyW;
      void rx;
      void fxW;
    }
    const expectedDwX = (netPitchTorqueX / SUSPENSION_CONFIG.principalInertia.x) * FIXED_TIMESTEP;
    const actualDwX = wAfter.x - wBefore.x;
    assert.ok(
      Math.abs(actualDwX - expectedDwX) < 5e-5,
      `Braking pitch response mismatch: actualDwX=${actualDwX}, expectedDwX=${expectedDwX}`,
    );

    // 4. Verify zero-damping linear & yaw angular momentum conservation remain intact
    const pDriveStart = computeTotalLinearAndWheelMomentum(
      CAR_CONFIG.massKg,
      -sim.carBody.linvel().z,
      sim.getWheelRotations() as ReturnType<typeof createDefaultFourWheelRotations>,
    );
    sim.setWheelTorques([
      { driveTorque: 0, brakeTorque: 0 },
      { driveTorque: 0, brakeTorque: 0 },
      { driveTorque: 900, brakeTorque: 0 },
      { driveTorque: 900, brakeTorque: 0 },
    ]);
    let extDriveJ = 0;
    for (let k = 0; k < 40; k++) {
      sim.step(FIXED_TIMESTEP);
      for (const r of sim.getWheelRotations()) {
        extDriveJ += (r.externalTorque / r.wheelRadius) * FIXED_TIMESTEP;
      }
    }
    const pDriveEnd = computeTotalLinearAndWheelMomentum(
      CAR_CONFIG.massKg,
      -sim.carBody.linvel().z,
      sim.getWheelRotations() as ReturnType<typeof createDefaultFourWheelRotations>,
    );
    assert.ok(
      Math.abs(pDriveEnd - (pDriveStart + extDriveJ)) < 0.05,
      `Zero-damping linear momentum drift: ${pDriveEnd - (pDriveStart + extDriveJ)}`,
    );

    // Asymmetric RR drive torque: verify yaw angular momentum change matches r x F_tire around worldCom()
    sim.setWheelTorques([
      { driveTorque: 0, brakeTorque: 0 },
      { driveTorque: 0, brakeTorque: 0 },
      { driveTorque: 0, brakeTorque: 0 },
      { driveTorque: 900, brakeTorque: 0 },
    ]);
    let expectedYawAngMom = sim.carBody.angvel().y * SUSPENSION_CONFIG.principalInertia.y;
    for (let k = 0; k < 20; k++) {
      const comYaw = sim.carBody.worldCom();
      sim.step(FIXED_TIMESTEP);
      for (let i = 0; i < 4; i++) {
        const w = sim.getWheelStates()[i];
        const t = sim.getTireStates()[i];
        const rx = w.hitPoint.x - comYaw.x;
        const rz = w.hitPoint.z - comYaw.z;
        expectedYawAngMom += (rz * t.forceWorld.x - rx * t.forceWorld.z) * FIXED_TIMESTEP;
      }
    }
    const actualYawAngMom = sim.carBody.angvel().y * SUSPENSION_CONFIG.principalInertia.y;
    assert.ok(
      Math.abs(actualYawAngMom - expectedYawAngMom) < 2.0,
      `Yaw angular momentum mismatch: actual=${actualYawAngMom}, expected=${expectedYawAngMom}`,
    );
  } finally {
    sim.dispose();
  }
});
