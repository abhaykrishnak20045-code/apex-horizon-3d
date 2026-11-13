import RAPIER from '@dimforge/rapier3d-compat';
import * as THREE from 'three';
import {
  DEFAULT_SUSPENSION_PARAMS,
  WheelRayHit,
  WheelState,
  createDefaultFourWheels,
  resetWheelStates,
  solveSuspensionForces,
} from './vehicle/suspension';
import {
  DEFAULT_TIRE_PARAMS,
  TireContactInput,
  TireState,
  computeWheelContactBasis,
  createDefaultFourTires,
  resetTireState,
  solveWheelTireForces,
} from './vehicle/tireModel';
import {
  DEFAULT_WHEEL_ROTATION_PARAMS,
  CoupledWheelSubstepInput,
  WheelRotationState,
  WheelTorqueInput,
  computeTireReactionTorque,
  createDefaultFourWheelRotations,
  initializeWheelOnGroundContact,
  resetWheelRotationState,
  solveCoupledWheelSubstep,
  stepWheelRotation,
} from './vehicle/wheelDynamics';
import { CAR_CONFIG, ROAD_CONFIG, SUSPENSION_CONFIG } from './worldConfig';

export interface WheelAxleTorqueInput {
  /** Drive torque applied around wheel axle (+ = forward acceleration, N·m) */
  driveTorque: number;
  /** Passive brake friction torque magnitude (>= 0, opposes spin, N·m) */
  brakeTorque: number;
}

export interface PhysicsSimulation {
  world: RAPIER.World;
  carBody: RAPIER.RigidBody;
  step: (dt: number) => void;
  resetCarDrop: (height?: number) => void;
  getCarTransform: () => {
    position: { x: number; y: number; z: number };
    rotation: { x: number; y: number; z: number; w: number };
  };
  getWheelStates: () => readonly WheelState[];
  getTireStates: () => readonly TireState[];
  getWheelRotations: () => readonly WheelRotationState[];
  setWheelTorques: (torques: readonly WheelAxleTorqueInput[]) => void;
  getChassisMass: () => number;
  dispose: () => void;
}

export const FIXED_TIMESTEP = 1 / 120;
const MAX_SUBSTEPS = 8;
const WHEEL_MICRO_SUBSTEPS = 8;
const WHEEL_MICRO_DT = FIXED_TIMESTEP / WHEEL_MICRO_SUBSTEPS;
const INV_WHEEL_MICRO_SUBSTEPS = 1 / WHEEL_MICRO_SUBSTEPS;

const _carPos = new THREE.Vector3();
const _carQuat = new THREE.Quaternion();
const _invCarQuat = new THREE.Quaternion();
const _comWorld = new THREE.Vector3();
const _downDir = new THREE.Vector3();
const _rayOrigin = new THREE.Vector3();
const _simLinVel = new THREE.Vector3();
const _simAngVel = new THREE.Vector3();
const _tauWorld = new THREE.Vector3();
const _tauLocal = new THREE.Vector3();
const _dAngVelWorld = new THREE.Vector3();
const _contactVel = { x: 0, y: 0, z: 0 };
const _v1Scratch = { x: 0, y: 0, z: 0 };

function cleanZero(n: number): number {
  return n === 0 ? 0 : n;
}

/**
 * Computes the exact 3D rigid-body directional inverse effective mass (1/kg) at a contact
 * point along unit direction `dirWorld`:
 *   G_ii = 1/M + (r x d)^T * I_world^{-1} * (r x d)
 */
export function computeContactDirectionalInverseMass(
  invMass: number,
  invPrincipalInertia: { x: number; y: number; z: number },
  chassisQuat: THREE.Quaternion,
  leverArmWorld: { x: number; y: number; z: number },
  dirWorld: { x: number; y: number; z: number },
): number {
  const rx = leverArmWorld.x;
  const ry = leverArmWorld.y;
  const rz = leverArmWorld.z;
  const dx = dirWorld.x;
  const dy = dirWorld.y;
  const dz = dirWorld.z;

  // r x d in world space
  _tauWorld.set(ry * dz - rz * dy, rz * dx - rx * dz, rx * dy - ry * dx);
  _invCarQuat.copy(chassisQuat).invert();
  _tauLocal.copy(_tauWorld).applyQuaternion(_invCarQuat);

  const angTerm =
    _tauLocal.x * _tauLocal.x * invPrincipalInertia.x +
    _tauLocal.y * _tauLocal.y * invPrincipalInertia.y +
    _tauLocal.z * _tauLocal.z * invPrincipalInertia.z;

  return invMass + angTerm;
}

export async function createPhysicsSimulation(): Promise<PhysicsSimulation> {
  await RAPIER.init();

  const world = new RAPIER.World({ x: 0, y: -9.81, z: 0 });
  world.timestep = FIXED_TIMESTEP;

  // Static road collider: top surface aligns exactly with y = 0.0
  const roadBodyDesc = RAPIER.RigidBodyDesc.fixed().setTranslation(
    0,
    -ROAD_CONFIG.colliderThickness / 2,
    0,
  );
  const roadBody = world.createRigidBody(roadBodyDesc);
  const roadColliderDesc = RAPIER.ColliderDesc.cuboid(
    ROAD_CONFIG.halfWidth + 45,
    ROAD_CONFIG.colliderThickness / 2,
    ROAD_CONFIG.halfLength,
  )
    .setFriction(0.95)
    .setRestitution(0.05);
  world.createCollider(roadColliderDesc, roadBody);

  // Dynamic chassis rigid body: 1380 kg, low GT CoM, low artificial angular damping
  const carBodyDesc = RAPIER.RigidBodyDesc.dynamic()
    .setTranslation(0, CAR_CONFIG.spawnY, 0)
    .setLinearDamping(0.02)
    .setAngularDamping(0.15);
  const carBody = world.createRigidBody(carBodyDesc);

  // Chassis collision box raised cleanly above max suspension bump travel so it never scrapes road.
  // Rapier interprets ColliderDesc.setMassProperties's centerOfMass in collider-local space,
  // so subtract the collider translation to place rigid-body localCom at SUSPENSION_CONFIG.centerOfMassLocal.
  const chassisColliderTranslation = { x: 0, y: 0.05, z: 0 };
  const chassisColliderCom = {
    x: SUSPENSION_CONFIG.centerOfMassLocal.x - chassisColliderTranslation.x,
    y: SUSPENSION_CONFIG.centerOfMassLocal.y - chassisColliderTranslation.y,
    z: SUSPENSION_CONFIG.centerOfMassLocal.z - chassisColliderTranslation.z,
  };
  const chassisColliderDesc = RAPIER.ColliderDesc.cuboid(0.86, 0.24, 2.08)
    .setTranslation(
      chassisColliderTranslation.x,
      chassisColliderTranslation.y,
      chassisColliderTranslation.z,
    )
    .setMassProperties(
      CAR_CONFIG.massKg,
      chassisColliderCom,
      SUSPENSION_CONFIG.principalInertia,
      { x: 0, y: 0, z: 0, w: 1 },
    )
    .setFriction(0.4)
    .setRestitution(0.04);
  world.createCollider(chassisColliderDesc, carBody);

  const invPrincipalInertia = {
    x: 1 / SUSPENSION_CONFIG.principalInertia.x,
    y: 1 / SUSPENSION_CONFIG.principalInertia.y,
    z: 1 / SUSPENSION_CONFIG.principalInertia.z,
  };

  const wheels = createDefaultFourWheels(DEFAULT_SUSPENSION_PARAMS);
  const tires = createDefaultFourTires();
  const wheelRotations = createDefaultFourWheelRotations(DEFAULT_WHEEL_ROTATION_PARAMS);
  const wheelTorques: [
    WheelAxleTorqueInput,
    WheelAxleTorqueInput,
    WheelAxleTorqueInput,
    WheelAxleTorqueInput,
  ] = [
    { driveTorque: 0, brakeTorque: 0 },
    { driveTorque: 0, brakeTorque: 0 },
    { driveTorque: 0, brakeTorque: 0 },
    { driveTorque: 0, brakeTorque: 0 },
  ];

  const maxRayLength =
    DEFAULT_SUSPENSION_PARAMS.restLength + DEFAULT_SUSPENSION_PARAMS.wheelRadius;
  const ray = new RAPIER.Ray({ x: 0, y: 0, z: 0 }, { x: 0, y: -1, z: 0 });

  const rayHitScratch: [WheelRayHit, WheelRayHit, WheelRayHit, WheelRayHit] = [
    { distance: 0, point: { x: 0, y: 0, z: 0 }, normal: { x: 0, y: 1, z: 0 } },
    { distance: 0, point: { x: 0, y: 0, z: 0 }, normal: { x: 0, y: 1, z: 0 } },
    { distance: 0, point: { x: 0, y: 0, z: 0 }, normal: { x: 0, y: 1, z: 0 } },
    { distance: 0, point: { x: 0, y: 0, z: 0 }, normal: { x: 0, y: 1, z: 0 } },
  ];
  const rayHits: [WheelRayHit | null, WheelRayHit | null, WheelRayHit | null, WheelRayHit | null] =
    [null, null, null, null];

  const wheelForwardScratch = [
    { x: 0, y: 0, z: -1 },
    { x: 0, y: 0, z: -1 },
    { x: 0, y: 0, z: -1 },
    { x: 0, y: 0, z: -1 },
  ];
  const wheelRightScratch = [
    { x: 1, y: 0, z: 0 },
    { x: 1, y: 0, z: 0 },
    { x: 1, y: 0, z: 0 },
    { x: 1, y: 0, z: 0 },
  ];
  const wheelLeverArms = [
    { x: 0, y: 0, z: 0 },
    { x: 0, y: 0, z: 0 },
    { x: 0, y: 0, z: 0 },
    { x: 0, y: 0, z: 0 },
  ];
  const wheelInvContactMass = [0, 0, 0, 0];
  const wheelOmegaStart = [0, 0, 0, 0];
  const wheelGroundedFlags = [false, false, false, false];

  const fxSum = [0, 0, 0, 0];
  const fySum = [0, 0, 0, 0];
  const pureFxSum = [0, 0, 0, 0];
  const pureFySum = [0, 0, 0, 0];
  const vLongSum = [0, 0, 0, 0];
  const vLatSum = [0, 0, 0, 0];
  const rimSpeedSum = [0, 0, 0, 0];
  const slipRatioSum = [0, 0, 0, 0];
  const slipAngleSum = [0, 0, 0, 0];
  const extTorqueSum = [0, 0, 0, 0];

  const tireInputScratch: TireContactInput = {
    grounded: false,
    normalLoad: 0,
    angularVelocity: 0,
    contactVelocity: _contactVel,
    wheelForward: wheelForwardScratch[0],
    wheelRight: wheelRightScratch[0],
    surfaceFriction: 1.0,
  };

  const wheelTorqueInputScratch: WheelTorqueInput = {
    grounded: false,
    longitudinalSpeed: 0,
    longitudinalForce: 0,
    maxLongitudinalGrip: 0,
    driveTorque: 0,
    brakeTorque: 0,
  };

  const coupledInputScratch: CoupledWheelSubstepInput = {
    normalLoad: 0,
    contactVelocity: _contactVel,
    wheelForward: wheelForwardScratch[0],
    wheelRight: wheelRightScratch[0],
    invContactMass: 0,
    driveTorque: 0,
    brakeTorque: 0,
    surfaceFriction: 1.0,
  };

  const stepVehicleForces = () => {
    // Clear persistent Rapier forces/torques from the previous substep
    carBody.resetForces(false);
    carBody.resetTorques(false);

    const pos = carBody.translation();
    const rot = carBody.rotation();
    _carPos.set(pos.x, pos.y, pos.z);
    _carQuat.set(rot.x, rot.y, rot.z, rot.w);
    _invCarQuat.copy(_carQuat).invert();

    const chassisMass = carBody.mass();
    const invMass = chassisMass > 0 ? 1 / chassisMass : 0;
    const comWorld = carBody.worldCom();
    _comWorld.set(comWorld.x, comWorld.y, comWorld.z);

    _downDir.set(0, -1, 0).applyQuaternion(_carQuat).normalize();
    ray.dir.x = _downDir.x;
    ray.dir.y = _downDir.y;
    ray.dir.z = _downDir.z;

    for (let i = 0; i < 4; i++) {
      const hp = wheels[i].hardpointLocal;
      _rayOrigin.set(hp.x, hp.y, hp.z).applyQuaternion(_carQuat).add(_carPos);

      ray.origin.x = _rayOrigin.x;
      ray.origin.y = _rayOrigin.y;
      ray.origin.z = _rayOrigin.z;

      const hit = world.castRayAndGetNormal(
        ray,
        maxRayLength,
        true,
        undefined,
        undefined,
        undefined,
        carBody,
      );

      if (hit && hit.timeOfImpact <= maxRayLength) {
        const scratch = rayHitScratch[i];
        scratch.distance = hit.timeOfImpact;
        scratch.point.x = _rayOrigin.x + _downDir.x * hit.timeOfImpact;
        scratch.point.y = _rayOrigin.y + _downDir.y * hit.timeOfImpact;
        scratch.point.z = _rayOrigin.z + _downDir.z * hit.timeOfImpact;
        scratch.normal.x = hit.normal.x;
        scratch.normal.y = hit.normal.y;
        scratch.normal.z = hit.normal.z;
        rayHits[i] = scratch;
      } else {
        rayHits[i] = null;
      }
    }

    // 1. Solve Stage 2A suspension & anti-roll bar normal loads
    solveSuspensionForces(wheels, rayHits, FIXED_TIMESTEP, DEFAULT_SUSPENSION_PARAMS);

    const linVelNow = carBody.linvel();
    const angVelNow = carBody.angvel();
    _simLinVel.set(linVelNow.x, linVelNow.y, linVelNow.z);
    _simAngVel.set(angVelNow.x, angVelNow.y, angVelNow.z);

    // 2. Apply normal forces, handle airborne wheels, and prepare grounded wheels
    let anyGrounded = false;
    for (let i = 0; i < 4; i++) {
      const w = wheels[i];
      const tireState = tires[i];
      const rotState = wheelRotations[i];
      const torqueCmd = wheelTorques[i];

      if (!w.grounded || w.totalForce <= 0) {
        wheelGroundedFlags[i] = false;
        resetTireState(tireState);
        wheelTorqueInputScratch.grounded = false;
        wheelTorqueInputScratch.longitudinalSpeed = 0;
        wheelTorqueInputScratch.longitudinalForce = 0;
        wheelTorqueInputScratch.maxLongitudinalGrip = 0;
        wheelTorqueInputScratch.driveTorque = torqueCmd.driveTorque;
        wheelTorqueInputScratch.brakeTorque = torqueCmd.brakeTorque;
        stepWheelRotation(
          rotState,
          wheelTorqueInputScratch,
          FIXED_TIMESTEP,
          DEFAULT_WHEEL_ROTATION_PARAMS,
        );
        w.spinAngle = rotState.spinAngle;
        continue;
      }

      anyGrounded = true;
      wheelGroundedFlags[i] = true;

      carBody.addForceAtPoint(
        {
          x: w.hitNormal.x * w.totalForce,
          y: w.hitNormal.y * w.totalForce,
          z: w.hitNormal.z * w.totalForce,
        },
        w.hitPoint,
        true,
      );

      const fBasis = wheelForwardScratch[i];
      const rBasis = wheelRightScratch[i];
      computeWheelContactBasis(rot, w.steerAngle, w.hitNormal, fBasis, rBasis);

      const lever = wheelLeverArms[i];
      lever.x = w.hitPoint.x - _comWorld.x;
      lever.y = w.hitPoint.y - _comWorld.y;
      lever.z = w.hitPoint.z - _comWorld.z;

      wheelInvContactMass[i] = computeContactDirectionalInverseMass(
        invMass,
        invPrincipalInertia,
        _carQuat,
        lever,
        fBasis,
      );

      if (!rotState.initialized) {
        const vx = _simLinVel.x + (_simAngVel.y * lever.z - _simAngVel.z * lever.y);
        const vy = _simLinVel.y + (_simAngVel.z * lever.x - _simAngVel.x * lever.z);
        const vz = _simLinVel.z + (_simAngVel.x * lever.y - _simAngVel.y * lever.x);
        const initVLong = vx * fBasis.x + vy * fBasis.y + vz * fBasis.z;
        initializeWheelOnGroundContact(rotState, initVLong);
      }

      wheelOmegaStart[i] = rotState.angularVelocity;
      fxSum[i] = 0;
      fySum[i] = 0;
      pureFxSum[i] = 0;
      pureFySum[i] = 0;
      vLongSum[i] = 0;
      vLatSum[i] = 0;
      rimSpeedSum[i] = 0;
      slipRatioSum[i] = 0;
      slipAngleSum[i] = 0;
      extTorqueSum[i] = 0;
    }

    if (!anyGrounded) {
      return;
    }

    // 3. Coupled symmetric Gauss-Seidel micro-substeps across all grounded wheels
    for (let s = 0; s < WHEEL_MICRO_SUBSTEPS; s++) {
      const forwardOrder = (s & 1) === 0;
      for (let stepIdx = 0; stepIdx < 4; stepIdx++) {
        const i = forwardOrder ? stepIdx : 3 - stepIdx;
        if (!wheelGroundedFlags[i]) continue;

        const w = wheels[i];
        const tireState = tires[i];
        const rotState = wheelRotations[i];
        const torqueCmd = wheelTorques[i];
        const fBasis = wheelForwardScratch[i];
        const rBasis = wheelRightScratch[i];
        const lever = wheelLeverArms[i];

        _contactVel.x = _simLinVel.x + (_simAngVel.y * lever.z - _simAngVel.z * lever.y);
        _contactVel.y = _simLinVel.y + (_simAngVel.z * lever.x - _simAngVel.x * lever.z);
        _contactVel.z = _simLinVel.z + (_simAngVel.x * lever.y - _simAngVel.y * lever.x);

        coupledInputScratch.normalLoad = w.totalForce;
        coupledInputScratch.contactVelocity = _contactVel;
        coupledInputScratch.wheelForward = fBasis;
        coupledInputScratch.wheelRight = rBasis;
        coupledInputScratch.invContactMass = wheelInvContactMass[i];
        coupledInputScratch.driveTorque = torqueCmd.driveTorque;
        coupledInputScratch.brakeTorque = torqueCmd.brakeTorque;
        coupledInputScratch.surfaceFriction = 1.0;

        solveCoupledWheelSubstep(
          rotState,
          tireState,
          tireInputScratch,
          _v1Scratch,
          coupledInputScratch,
          WHEEL_MICRO_DT,
          DEFAULT_TIRE_PARAMS,
        );

        const fx = tireState.longitudinalForce;
        const fy = tireState.lateralForce;

        fxSum[i] += fx;
        fySum[i] += fy;
        pureFxSum[i] += tireState.pureLongitudinalForce;
        pureFySum[i] += tireState.pureLateralForce;
        vLongSum[i] += tireState.longitudinalSpeed;
        vLatSum[i] += tireState.lateralSpeed;
        rimSpeedSum[i] += tireState.wheelRimSpeed;
        slipRatioSum[i] += tireState.slipRatio;
        slipAngleSum[i] += tireState.slipAngle;
        extTorqueSum[i] += rotState.externalTorque;

        // Apply equal-and-opposite micro-impulse to shared rigid-body velocity state
        const jx = (fBasis.x * fx + rBasis.x * fy) * WHEEL_MICRO_DT;
        const jy = (fBasis.y * fx + rBasis.y * fy) * WHEEL_MICRO_DT;
        const jz = (fBasis.z * fx + rBasis.z * fy) * WHEEL_MICRO_DT;

        _simLinVel.x += jx * invMass;
        _simLinVel.y += jy * invMass;
        _simLinVel.z += jz * invMass;

        _tauWorld.set(
          lever.y * jz - lever.z * jy,
          lever.z * jx - lever.x * jz,
          lever.x * jy - lever.y * jx,
        );
        _tauLocal.copy(_tauWorld).applyQuaternion(_invCarQuat);
        _tauLocal.x *= invPrincipalInertia.x;
        _tauLocal.y *= invPrincipalInertia.y;
        _tauLocal.z *= invPrincipalInertia.z;
        _dAngVelWorld.copy(_tauLocal).applyQuaternion(_carQuat);
        _simAngVel.add(_dAngVelWorld);
      }
    }

    // 4. Commit interval-consistent tire telemetry & rotational states, apply net tire forces
    for (let i = 0; i < 4; i++) {
      if (!wheelGroundedFlags[i]) continue;

      const w = wheels[i];
      const tireState = tires[i];
      const rotState = wheelRotations[i];
      const fBasis = wheelForwardScratch[i];
      const rBasis = wheelRightScratch[i];

      const netFx = cleanZero(fxSum[i] * INV_WHEEL_MICRO_SUBSTEPS);
      const netFy = cleanZero(fySum[i] * INV_WHEEL_MICRO_SUBSTEPS);

      tireState.longitudinalSpeed = cleanZero(vLongSum[i] * INV_WHEEL_MICRO_SUBSTEPS);
      tireState.lateralSpeed = cleanZero(vLatSum[i] * INV_WHEEL_MICRO_SUBSTEPS);
      tireState.wheelRimSpeed = cleanZero(rimSpeedSum[i] * INV_WHEEL_MICRO_SUBSTEPS);
      tireState.slipRatio = cleanZero(slipRatioSum[i] * INV_WHEEL_MICRO_SUBSTEPS);
      tireState.slipAngle = cleanZero(slipAngleSum[i] * INV_WHEEL_MICRO_SUBSTEPS);
      tireState.pureLongitudinalForce = cleanZero(pureFxSum[i] * INV_WHEEL_MICRO_SUBSTEPS);
      tireState.pureLateralForce = cleanZero(pureFySum[i] * INV_WHEEL_MICRO_SUBSTEPS);
      tireState.longitudinalForce = netFx;
      tireState.lateralForce = netFy;
      tireState.gripUtilization =
        tireState.maxLongitudinalGrip > 0 && tireState.maxLateralGrip > 0
          ? Math.hypot(netFx / tireState.maxLongitudinalGrip, netFy / tireState.maxLateralGrip)
          : 0;

      tireState.forceWorld.x = cleanZero(fBasis.x * netFx + rBasis.x * netFy);
      tireState.forceWorld.y = cleanZero(fBasis.y * netFx + rBasis.y * netFy);
      tireState.forceWorld.z = cleanZero(fBasis.z * netFx + rBasis.z * netFy);

      rotState.angularAcceleration = cleanZero(
        (rotState.angularVelocity - wheelOmegaStart[i]) / FIXED_TIMESTEP,
      );
      rotState.tireReactionTorque = computeTireReactionTorque(netFx, rotState.wheelRadius);
      rotState.externalTorque = cleanZero(extTorqueSum[i] * INV_WHEEL_MICRO_SUBSTEPS);

      if (
        tireState.forceWorld.x !== 0 ||
        tireState.forceWorld.y !== 0 ||
        tireState.forceWorld.z !== 0
      ) {
        carBody.addForceAtPoint(tireState.forceWorld, w.hitPoint, true);
      }

      w.spinAngle = rotState.spinAngle;
    }
  };

  let accumulator = 0;

  const step = (rawDt: number) => {
    const clampedDt = Math.min(rawDt, 0.05);
    accumulator += clampedDt;
    let substeps = 0;
    while (accumulator >= FIXED_TIMESTEP && substeps < MAX_SUBSTEPS) {
      stepVehicleForces();
      world.step();
      accumulator -= FIXED_TIMESTEP;
      substeps++;
    }
  };

  const resetCarDrop = (height: number = CAR_CONFIG.dropTestY) => {
    carBody.resetForces(true);
    carBody.resetTorques(true);
    carBody.setTranslation({ x: 0, y: height, z: 0 }, true);
    carBody.setRotation({ x: 0, y: 0, z: 0, w: 1 }, true);
    carBody.setLinvel({ x: 0, y: 0, z: 0 }, true);
    carBody.setAngvel({ x: 0, y: 0, z: 0 }, true);
    resetWheelStates(wheels, DEFAULT_SUSPENSION_PARAMS);
    for (let i = 0; i < 4; i++) {
      resetTireState(tires[i]);
      resetWheelRotationState(wheelRotations[i], DEFAULT_WHEEL_ROTATION_PARAMS);
      wheelTorques[i].driveTorque = 0;
      wheelTorques[i].brakeTorque = 0;
    }
  };

  const setWheelTorques = (torques: readonly WheelAxleTorqueInput[]) => {
    for (let i = 0; i < 4; i++) {
      const t = torques[i];
      if (t) {
        wheelTorques[i].driveTorque = t.driveTorque;
        wheelTorques[i].brakeTorque = Math.max(0, t.brakeTorque);
      } else {
        wheelTorques[i].driveTorque = 0;
        wheelTorques[i].brakeTorque = 0;
      }
    }
  };

  const getCarTransform = () => ({
    position: carBody.translation(),
    rotation: carBody.rotation(),
  });

  const getWheelStates = (): readonly WheelState[] => wheels;
  const getTireStates = (): readonly TireState[] => tires;
  const getWheelRotations = (): readonly WheelRotationState[] => wheelRotations;
  const getChassisMass = (): number => carBody.mass();

  return {
    world,
    carBody,
    step,
    resetCarDrop,
    getCarTransform,
    getWheelStates,
    getTireStates,
    getWheelRotations,
    setWheelTorques,
    getChassisMass,
    dispose: () => {
      world.free();
    },
  };
}
