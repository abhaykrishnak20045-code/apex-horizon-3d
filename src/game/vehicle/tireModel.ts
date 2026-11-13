import { TIRE_CONFIG } from '../worldConfig';
import { clamp, Vec3, WheelId } from './suspension';

export interface Quat {
  x: number;
  y: number;
  z: number;
  w: number;
}

export interface TireParams {
  /** Effective rolling radius of the tire (m) */
  wheelRadius: number;
  /** Base peak longitudinal friction coefficient on dry asphalt (dimensionless) */
  peakLongitudinalFriction: number;
  /** Base peak lateral friction coefficient on dry asphalt (dimensionless) */
  peakLateralFriction: number;
  /** Reference static vertical load per corner for load sensitivity (N) */
  referenceLoadN: number;
  /** Fractional friction drop per 1x referenceLoadN increase (dimensionless) */
  loadSensitivity: number;
  /** Minimum load-sensitivity friction multiplier (dimensionless) */
  minLoadScale: number;
  /** Maximum load-sensitivity friction multiplier (dimensionless) */
  maxLoadScale: number;
  /** Pacejka Magic Formula longitudinal stiffness factor B_x (dimensionless) */
  longitudinalStiffnessB: number;
  /** Pacejka Magic Formula longitudinal shape factor C_x (dimensionless) */
  longitudinalShapeC: number;
  /** Pacejka Magic Formula longitudinal curvature factor E_x (dimensionless) */
  longitudinalCurvatureE: number;
  /** Pacejka Magic Formula lateral stiffness factor B_y (1/rad) */
  lateralStiffnessB: number;
  /** Pacejka Magic Formula lateral shape factor C_y (dimensionless) */
  lateralShapeC: number;
  /** Pacejka Magic Formula lateral curvature factor E_y (dimensionless) */
  lateralCurvatureE: number;
  /** Regularization floor for slip ratio denominator at near-zero ground speed (m/s) */
  minLongitudinalSpeedForSlip: number;
  /** Regularization floor for slip angle denominator at near-zero ground speed (m/s) */
  minSpeedForSlipAngle: number;
  /** Minimum normal load threshold to compute tire forces (N) */
  minNormalLoadN: number;
}

export interface TireContactInput {
  /** Whether the wheel's suspension ray currently contacts a surface */
  grounded: boolean;
  /** Normal load F_z pressing the tire onto the surface (N, >= 0) */
  normalLoad: number;
  /** Wheel spin angular velocity around axle (rad/s, positive = forward rolling) */
  angularVelocity: number;
  /** Chassis velocity at the tire contact point in world space (m/s) */
  contactVelocity: Vec3;
  /** Unit forward direction of the steered wheel on the contact plane */
  wheelForward: Vec3;
  /** Unit rightward lateral direction of the steered wheel on the contact plane */
  wheelRight: Vec3;
  /** Optional surface grip scale (1.0 = dry asphalt) */
  surfaceFriction?: number;
}

export interface TireState {
  readonly id: WheelId;
  grounded: boolean;
  /** Normal load carried by this tire (N) */
  normalLoad: number;
  /** Wheel longitudinal speed component along wheelForward (m/s) */
  longitudinalSpeed: number;
  /** Wheel lateral speed component along wheelRight (m/s) */
  lateralSpeed: number;
  /** Wheel rim tangential speed = angularVelocity * wheelRadius (m/s) */
  wheelRimSpeed: number;
  /** Longitudinal slip ratio kappa (dimensionless, + = driving, - = braking) */
  slipRatio: number;
  /** Lateral slip angle alpha (rad, + = sliding toward wheelRight) */
  slipAngle: number;
  /** Peak available longitudinal grip after load sensitivity & surface scaling (N) */
  maxLongitudinalGrip: number;
  /** Peak available lateral grip after load sensitivity & surface scaling (N) */
  maxLateralGrip: number;
  /** Unconstrained pure longitudinal Magic Formula force (N) */
  pureLongitudinalForce: number;
  /** Unconstrained pure lateral Magic Formula force (N) */
  pureLateralForce: number;
  /** Combined ellipse-limited longitudinal force along wheelForward (N) */
  longitudinalForce: number;
  /** Combined ellipse-limited lateral force along wheelRight (N) */
  lateralForce: number;
  /** Combined friction ellipse utilization ratio (<= 1 after limiting) */
  gripUtilization: number;
  /** Final 3D tire force vector in world space to apply at contact point (N) */
  forceWorld: Vec3;
}

export const DEFAULT_TIRE_PARAMS: TireParams = {
  wheelRadius: TIRE_CONFIG.wheelRadius,
  peakLongitudinalFriction: TIRE_CONFIG.peakLongitudinalFriction,
  peakLateralFriction: TIRE_CONFIG.peakLateralFriction,
  referenceLoadN: TIRE_CONFIG.referenceLoadN,
  loadSensitivity: TIRE_CONFIG.loadSensitivity,
  minLoadScale: TIRE_CONFIG.minLoadScale,
  maxLoadScale: TIRE_CONFIG.maxLoadScale,
  longitudinalStiffnessB: TIRE_CONFIG.longitudinalStiffnessB,
  longitudinalShapeC: TIRE_CONFIG.longitudinalShapeC,
  longitudinalCurvatureE: TIRE_CONFIG.longitudinalCurvatureE,
  lateralStiffnessB: TIRE_CONFIG.lateralStiffnessB,
  lateralShapeC: TIRE_CONFIG.lateralShapeC,
  lateralCurvatureE: TIRE_CONFIG.lateralCurvatureE,
  minLongitudinalSpeedForSlip: TIRE_CONFIG.minLongitudinalSpeedForSlip,
  minSpeedForSlipAngle: TIRE_CONFIG.minSpeedForSlipAngle,
  minNormalLoadN: TIRE_CONFIG.minNormalLoadN,
};

function cleanZero(n: number): number {
  return n === 0 ? 0 : n;
}

export function createTireState(id: WheelId): TireState {
  return {
    id,
    grounded: false,
    normalLoad: 0,
    longitudinalSpeed: 0,
    lateralSpeed: 0,
    wheelRimSpeed: 0,
    slipRatio: 0,
    slipAngle: 0,
    maxLongitudinalGrip: 0,
    maxLateralGrip: 0,
    pureLongitudinalForce: 0,
    pureLateralForce: 0,
    longitudinalForce: 0,
    lateralForce: 0,
    gripUtilization: 0,
    forceWorld: { x: 0, y: 0, z: 0 },
  };
}

export function createDefaultFourTires(): [TireState, TireState, TireState, TireState] {
  return [
    createTireState('FL'),
    createTireState('FR'),
    createTireState('RL'),
    createTireState('RR'),
  ];
}

export function resetTireState(tire: TireState): void {
  tire.grounded = false;
  tire.normalLoad = 0;
  tire.longitudinalSpeed = 0;
  tire.lateralSpeed = 0;
  tire.wheelRimSpeed = 0;
  tire.slipRatio = 0;
  tire.slipAngle = 0;
  tire.maxLongitudinalGrip = 0;
  tire.maxLateralGrip = 0;
  tire.pureLongitudinalForce = 0;
  tire.pureLateralForce = 0;
  tire.longitudinalForce = 0;
  tire.lateralForce = 0;
  tire.gripUtilization = 0;
  tire.forceWorld.x = 0;
  tire.forceWorld.y = 0;
  tire.forceWorld.z = 0;
}

/**
 * Computes orthonormal wheel forward and right unit vectors projected onto the road
 * tangent plane defined by contactNormal. Chassis local axes: +X right, +Y up, -Z forward.
 * Positive steerAngle rotates around +Y (turning left toward -X).
 */
export function computeWheelContactBasis(
  chassisRotation: Quat,
  steerAngle: number,
  contactNormal: Vec3,
  outForward: Vec3,
  outRight: Vec3,
): void {
  // Local steered wheel forward: R_y(steerAngle) * (0, 0, -1) = (-sin(delta), 0, -cos(delta))
  const lx = -Math.sin(steerAngle);
  const lz = -Math.cos(steerAngle);

  // Rotate local forward into world space via unit quaternion
  const qx = chassisRotation.x;
  const qy = chassisRotation.y;
  const qz = chassisRotation.z;
  const qw = chassisRotation.w;

  const tx = 2 * (qy * lz);
  const ty = 2 * (qz * lx - qx * lz);
  const tz = 2 * (-qy * lx);

  let fx = lx + qw * tx + (qy * tz - qz * ty);
  let fy = qw * ty + (qz * tx - qx * tz);
  let fz = lz + qw * tz + (qx * ty - qy * tx);

  // Normalize contact normal defensively
  const nLen = Math.hypot(contactNormal.x, contactNormal.y, contactNormal.z) || 1;
  const nx = contactNormal.x / nLen;
  const ny = contactNormal.y / nLen;
  const nz = contactNormal.z / nLen;

  // Project wheel forward onto tangent plane perpendicular to contactNormal
  const fDotN = fx * nx + fy * ny + fz * nz;
  fx -= nx * fDotN;
  fy -= ny * fDotN;
  fz -= nz * fDotN;

  const fLen = Math.hypot(fx, fy, fz);
  if (fLen > 1e-6) {
    outForward.x = fx / fLen;
    outForward.y = fy / fLen;
    outForward.z = fz / fLen;
  } else {
    outForward.x = 0;
    outForward.y = 0;
    outForward.z = -1;
  }

  // Rightward unit vector on tangent plane: forward x normal
  // Check at identity: (0, 0, -1) x (0, 1, 0) = (+1, 0, 0)
  let rx = outForward.y * nz - outForward.z * ny;
  let ry = outForward.z * nx - outForward.x * nz;
  let rz = outForward.x * ny - outForward.y * nx;
  const rLen = Math.hypot(rx, ry, rz) || 1;
  outRight.x = rx / rLen;
  outRight.y = ry / rLen;
  outRight.z = rz / rLen;
}

/**
 * Computes load-sensitive effective friction coefficient mu(F_z).
 * Higher vertical loads slightly reduce peak mu, preserving realistic load-transfer loss.
 */
export function computeEffectiveFriction(
  basePeakFriction: number,
  normalLoad: number,
  surfaceFriction: number,
  params: TireParams = DEFAULT_TIRE_PARAMS,
): number {
  const safeRef = Math.max(1, params.referenceLoadN);
  const loadRatio = (normalLoad - safeRef) / safeRef;
  const loadScale = clamp(
    1 - params.loadSensitivity * loadRatio,
    params.minLoadScale,
    params.maxLoadScale,
  );
  return Math.max(0, basePeakFriction * loadScale * surfaceFriction);
}

/**
 * Computes regularized longitudinal slip ratio kappa = (omega * R - v_long) / hypot(v_long, v_min).
 * Positive when wheel surface speed exceeds ground speed (accelerating forward).
 * Smoothly avoids division-by-zero and discrete 120 Hz low-speed chatter near v_long = 0.
 */
export function computeSlipRatio(
  wheelAngularVelocity: number,
  longitudinalSpeed: number,
  params: TireParams = DEFAULT_TIRE_PARAMS,
): number {
  const wheelRimSpeed = wheelAngularVelocity * params.wheelRadius;
  const slipSpeed = wheelRimSpeed - longitudinalSpeed;
  if (slipSpeed === 0) return 0;
  const denom = Math.hypot(longitudinalSpeed, params.minLongitudinalSpeedForSlip);
  return cleanZero(slipSpeed / denom);
}

/**
 * Computes regularized lateral slip angle alpha = atan2(v_lat, hypot(v_long, v_min)).
 * Positive when the tire slides toward +wheelRight, returning (-pi/2, +pi/2) cleanly
 * for both forward and reverse motion without sign flip at v_long < 0.
 */
export function computeSlipAngle(
  longitudinalSpeed: number,
  lateralSpeed: number,
  params: TireParams = DEFAULT_TIRE_PARAMS,
): number {
  if (lateralSpeed === 0) return 0;
  const denom = Math.hypot(longitudinalSpeed, params.minSpeedForSlipAngle);
  return cleanZero(Math.atan2(lateralSpeed, denom));
}

/**
 * Evaluates the simplified Pacejka Magic Formula normalized shape:
 *   y(s) = sin(C * atan(B * s - E * (B * s - atan(B * s))))
 * Peak magnitude approaches 1.0 and smoothly declines past peak into sliding friction.
 */
export function computeMagicFormula(
  slip: number,
  stiffnessB: number,
  shapeC: number,
  curvatureE: number,
): number {
  if (slip === 0) return 0;
  const bs = stiffnessB * slip;
  const phi = bs - curvatureE * (bs - Math.atan(bs));
  return cleanZero(Math.sin(shapeC * Math.atan(phi)));
}

/**
 * Applies a friction-ellipse (or friction-circle when maxX == maxY) constraint:
 *   (Fx / maxX)^2 + (Fy / maxY)^2 <= 1
 */
export function applyFrictionEllipseLimit(
  pureLongitudinalForce: number,
  pureLateralForce: number,
  maxLongitudinalGrip: number,
  maxLateralGrip: number,
): { longitudinalForce: number; lateralForce: number; gripUtilization: number } {
  if (maxLongitudinalGrip <= 0 || maxLateralGrip <= 0) {
    return { longitudinalForce: 0, lateralForce: 0, gripUtilization: 0 };
  }

  const nx = pureLongitudinalForce / maxLongitudinalGrip;
  const ny = pureLateralForce / maxLateralGrip;
  const utilization = Math.hypot(nx, ny);

  if (utilization <= 1) {
    return {
      longitudinalForce: cleanZero(pureLongitudinalForce),
      lateralForce: cleanZero(pureLateralForce),
      gripUtilization: utilization,
    };
  }

  const scale = 1 / utilization;
  return {
    longitudinalForce: cleanZero(pureLongitudinalForce * scale),
    lateralForce: cleanZero(pureLateralForce * scale),
    gripUtilization: 1,
  };
}

/**
 * Solves progressive longitudinal and lateral tire forces for one wheel and writes the
 * resulting 3D world contact force vector into `outState`.
 */
export function solveWheelTireForces(
  outState: TireState,
  input: TireContactInput,
  params: TireParams = DEFAULT_TIRE_PARAMS,
): TireState {
  if (!input.grounded || input.normalLoad < params.minNormalLoadN) {
    resetTireState(outState);
    return outState;
  }

  const surfaceFriction = input.surfaceFriction ?? 1.0;
  if (surfaceFriction <= 0) {
    resetTireState(outState);
    return outState;
  }

  const v = input.contactVelocity;
  const f = input.wheelForward;
  const r = input.wheelRight;

  const longitudinalSpeed = cleanZero(v.x * f.x + v.y * f.y + v.z * f.z);
  const lateralSpeed = cleanZero(v.x * r.x + v.y * r.y + v.z * r.z);
  const wheelRimSpeed = cleanZero(input.angularVelocity * params.wheelRadius);

  const slipRatio = computeSlipRatio(input.angularVelocity, longitudinalSpeed, params);
  const slipAngle = computeSlipAngle(longitudinalSpeed, lateralSpeed, params);

  const muX = computeEffectiveFriction(
    params.peakLongitudinalFriction,
    input.normalLoad,
    surfaceFriction,
    params,
  );
  const muY = computeEffectiveFriction(
    params.peakLateralFriction,
    input.normalLoad,
    surfaceFriction,
    params,
  );

  const maxLongitudinalGrip = muX * input.normalLoad;
  const maxLateralGrip = muY * input.normalLoad;

  const pureLongitudinalForce = cleanZero(
    maxLongitudinalGrip *
      computeMagicFormula(
        slipRatio,
        params.longitudinalStiffnessB,
        params.longitudinalShapeC,
        params.longitudinalCurvatureE,
      ),
  );

  // Lateral force opposes +slipAngle (+lateralSpeed along wheelRight)
  const pureLateralForce = cleanZero(
    -maxLateralGrip *
      computeMagicFormula(
        slipAngle,
        params.lateralStiffnessB,
        params.lateralShapeC,
        params.lateralCurvatureE,
      ),
  );

  const limited = applyFrictionEllipseLimit(
    pureLongitudinalForce,
    pureLateralForce,
    maxLongitudinalGrip,
    maxLateralGrip,
  );

  outState.grounded = true;
  outState.normalLoad = input.normalLoad;
  outState.longitudinalSpeed = longitudinalSpeed;
  outState.lateralSpeed = lateralSpeed;
  outState.wheelRimSpeed = wheelRimSpeed;
  outState.slipRatio = slipRatio;
  outState.slipAngle = slipAngle;
  outState.maxLongitudinalGrip = maxLongitudinalGrip;
  outState.maxLateralGrip = maxLateralGrip;
  outState.pureLongitudinalForce = pureLongitudinalForce;
  outState.pureLateralForce = pureLateralForce;
  outState.longitudinalForce = limited.longitudinalForce;
  outState.lateralForce = limited.lateralForce;
  outState.gripUtilization = limited.gripUtilization;

  outState.forceWorld.x = cleanZero(
    f.x * limited.longitudinalForce + r.x * limited.lateralForce,
  );
  outState.forceWorld.y = cleanZero(
    f.y * limited.longitudinalForce + r.y * limited.lateralForce,
  );
  outState.forceWorld.z = cleanZero(
    f.z * limited.longitudinalForce + r.z * limited.lateralForce,
  );

  return outState;
}
