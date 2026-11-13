import { CAR_CONFIG, SUSPENSION_CONFIG } from '../worldConfig';

export type WheelId = 'FL' | 'FR' | 'RL' | 'RR';
export type AxleId = 'front' | 'rear';

export interface Vec3 {
  x: number;
  y: number;
  z: number;
}

export interface SuspensionParams {
  anchorLocalY: number;
  restLength: number;
  maxTravel: number;
  wheelRadius: number;
  springStiffness: number;
  bumpDamping: number;
  reboundDamping: number;
  bumpStopStiffness: number;
  frontAntiRollStiffness: number;
  rearAntiRollStiffness: number;
  maxForce: number;
}

export interface WheelState {
  readonly id: WheelId;
  readonly axle: AxleId;
  readonly side: 'left' | 'right';
  readonly hardpointLocal: Vec3;
  grounded: boolean;
  /** Current suspension compression in meters, clamped to [0, maxTravel] */
  compression: number;
  /** Previous substep compression in meters */
  prevCompression: number;
  /** Unclamped raw compression (can exceed maxTravel on hard bottom-out) */
  rawCompression: number;
  /** Current extension length from hardpoint to wheel hub (restLength - compression) */
  extension: number;
  /** Suspension compression velocity (m/s, positive = compressing) */
  suspensionVelocity: number;
  /** Distance from hardpoint ray origin to road hit (m), or maxRayLength if airborne */
  hitDistance: number;
  hitPoint: Vec3;
  hitNormal: Vec3;
  /** Individual force components (N) */
  springForce: number;
  damperForce: number;
  bumpStopForce: number;
  antiRollForce: number;
  /** Total upward normal force applied to chassis at this wheel (N, >= 0) */
  totalForce: number;
  /** Local Y position of wheel hub in chassis space for visual sync (m) */
  hubLocalY: number;
  /** Reserved for future steering stage (rad) */
  steerAngle: number;
  /** Reserved for future wheel rolling stage (rad) */
  spinAngle: number;
}

export interface WheelRayHit {
  distance: number;
  point: Vec3;
  normal: Vec3;
}

export const DEFAULT_SUSPENSION_PARAMS: SuspensionParams = {
  anchorLocalY: SUSPENSION_CONFIG.anchorLocalY,
  restLength: SUSPENSION_CONFIG.restLength,
  maxTravel: SUSPENSION_CONFIG.maxTravel,
  wheelRadius: CAR_CONFIG.wheelRadius,
  springStiffness: SUSPENSION_CONFIG.springStiffness,
  bumpDamping: SUSPENSION_CONFIG.bumpDamping,
  reboundDamping: SUSPENSION_CONFIG.reboundDamping,
  bumpStopStiffness: SUSPENSION_CONFIG.bumpStopStiffness,
  frontAntiRollStiffness: SUSPENSION_CONFIG.frontAntiRollStiffness,
  rearAntiRollStiffness: SUSPENSION_CONFIG.rearAntiRollStiffness,
  maxForce: SUSPENSION_CONFIG.maxForce,
};

export function clamp(value: number, min: number, max: number): number {
  return Math.max(min, Math.min(max, value));
}

export function createWheelState(
  id: WheelId,
  axle: AxleId,
  side: 'left' | 'right',
  hardpointLocal: Vec3,
  params: SuspensionParams = DEFAULT_SUSPENSION_PARAMS,
): WheelState {
  return {
    id,
    axle,
    side,
    hardpointLocal: { ...hardpointLocal },
    grounded: false,
    compression: 0,
    prevCompression: 0,
    rawCompression: 0,
    extension: params.restLength,
    suspensionVelocity: 0,
    hitDistance: params.restLength + params.wheelRadius,
    hitPoint: { x: hardpointLocal.x, y: 0, z: hardpointLocal.z },
    hitNormal: { x: 0, y: 1, z: 0 },
    springForce: 0,
    damperForce: 0,
    bumpStopForce: 0,
    antiRollForce: 0,
    totalForce: 0,
    hubLocalY: hardpointLocal.y - params.restLength,
    steerAngle: 0,
    spinAngle: 0,
  };
}

export function createDefaultFourWheels(
  params: SuspensionParams = DEFAULT_SUSPENSION_PARAMS,
): [WheelState, WheelState, WheelState, WheelState] {
  const y = params.anchorLocalY;
  const x = CAR_CONFIG.trackHalfWidth;
  const zFront = CAR_CONFIG.frontAxleZ;
  const zRear = CAR_CONFIG.rearAxleZ;

  return [
    createWheelState('FL', 'front', 'left', { x: -x, y, z: zFront }, params),
    createWheelState('FR', 'front', 'right', { x: x, y, z: zFront }, params),
    createWheelState('RL', 'rear', 'left', { x: -x, y, z: zRear }, params),
    createWheelState('RR', 'rear', 'right', { x: x, y, z: zRear }, params),
  ];
}

export function resetWheelStates(
  wheels: WheelState[],
  params: SuspensionParams = DEFAULT_SUSPENSION_PARAMS,
): void {
  const maxRay = params.restLength + params.wheelRadius;
  for (const w of wheels) {
    w.grounded = false;
    w.compression = 0;
    w.prevCompression = 0;
    w.rawCompression = 0;
    w.extension = params.restLength;
    w.suspensionVelocity = 0;
    w.hitDistance = maxRay;
    w.hitPoint.x = w.hardpointLocal.x;
    w.hitPoint.y = 0;
    w.hitPoint.z = w.hardpointLocal.z;
    w.hitNormal.x = 0;
    w.hitNormal.y = 1;
    w.hitNormal.z = 0;
    w.springForce = 0;
    w.damperForce = 0;
    w.bumpStopForce = 0;
    w.antiRollForce = 0;
    w.totalForce = 0;
    w.hubLocalY = w.hardpointLocal.y - params.restLength;
  }
}

/**
 * Computes Hooke's law spring force + asymmetric bump/rebound damper force + bump-stop.
 */
export function computeSpringAndDamperForce(
  compression: number,
  rawCompression: number,
  suspensionVelocity: number,
  params: SuspensionParams,
): { springForce: number; damperForce: number; bumpStopForce: number } {
  const springForce = params.springStiffness * compression;

  // Positive suspensionVelocity = compressing -> positive upward damping force opposing compression
  // Negative suspensionVelocity = extending -> negative damping force opposing extension
  const dampingCoeff =
    suspensionVelocity >= 0 ? params.bumpDamping : params.reboundDamping;
  const damperForce = dampingCoeff * suspensionVelocity;

  const overTravel = Math.max(0, rawCompression - params.maxTravel);
  const bumpStopForce = overTravel * params.bumpStopStiffness;

  return { springForce, damperForce, bumpStopForce };
}

/**
 * Updates a single wheel's suspension geometry and spring/damper state from a raycast result.
 */
export function updateWheelFromRayHit(
  wheel: WheelState,
  hit: WheelRayHit | null,
  dt: number,
  params: SuspensionParams = DEFAULT_SUSPENSION_PARAMS,
): void {
  const maxRayLength = params.restLength + params.wheelRadius;
  wheel.prevCompression = wheel.compression;

  if (!hit || hit.distance > maxRayLength) {
    wheel.grounded = false;
    wheel.rawCompression = 0;
    wheel.compression = 0;
    wheel.extension = params.restLength;
    wheel.suspensionVelocity = dt > 0 ? (0 - wheel.prevCompression) / dt : 0;
    wheel.hitDistance = maxRayLength;
    wheel.hitNormal.x = 0;
    wheel.hitNormal.y = 1;
    wheel.hitNormal.z = 0;
    wheel.springForce = 0;
    wheel.damperForce = 0;
    wheel.bumpStopForce = 0;
    wheel.antiRollForce = 0;
    wheel.totalForce = 0;
    wheel.hubLocalY = wheel.hardpointLocal.y - params.restLength;
    return;
  }

  wheel.grounded = true;
  wheel.hitDistance = hit.distance;
  wheel.hitPoint.x = hit.point.x;
  wheel.hitPoint.y = hit.point.y;
  wheel.hitPoint.z = hit.point.z;
  wheel.hitNormal.x = hit.normal.x;
  wheel.hitNormal.y = hit.normal.y;
  wheel.hitNormal.z = hit.normal.z;

  const hubDistanceFromAnchor = hit.distance - params.wheelRadius;
  const rawCompression = params.restLength - hubDistanceFromAnchor;
  wheel.rawCompression = rawCompression;
  wheel.compression = clamp(rawCompression, 0, params.maxTravel);
  wheel.extension = params.restLength - wheel.compression;
  wheel.hubLocalY = wheel.hardpointLocal.y - wheel.extension;

  wheel.suspensionVelocity = dt > 0 ? (wheel.compression - wheel.prevCompression) / dt : 0;

  const { springForce, damperForce, bumpStopForce } = computeSpringAndDamperForce(
    wheel.compression,
    wheel.rawCompression,
    wheel.suspensionVelocity,
    params,
  );
  wheel.springForce = springForce;
  wheel.damperForce = damperForce;
  wheel.bumpStopForce = bumpStopForce;
}

/**
 * Computes anti-roll bar coupling forces for a left/right wheel pair on one axle.
 * When left compression > right compression, pushes UP (+) on left and DOWN (-) on right.
 */
export function computeAntiRollForces(
  leftWheel: WheelState,
  rightWheel: WheelState,
  antiRollStiffness: number,
): { leftForce: number; rightForce: number } {
  if (!leftWheel.grounded || !rightWheel.grounded) {
    return { leftForce: 0, rightForce: 0 };
  }
  const travelDiff = leftWheel.compression - rightWheel.compression;
  const force = travelDiff * antiRollStiffness;
  return {
    leftForce: force === 0 ? 0 : force,
    rightForce: force === 0 ? 0 : -force,
  };
}

/**
 * Solves final per-wheel suspension forces including front/rear anti-roll bars and clamping.
 */
export function solveSuspensionForces(
  wheels: [WheelState, WheelState, WheelState, WheelState],
  hits: [WheelRayHit | null, WheelRayHit | null, WheelRayHit | null, WheelRayHit | null],
  dt: number,
  params: SuspensionParams = DEFAULT_SUSPENSION_PARAMS,
): void {
  for (let i = 0; i < 4; i++) {
    updateWheelFromRayHit(wheels[i], hits[i], dt, params);
  }

  const [fl, fr, rl, rr] = wheels;

  const frontArb = computeAntiRollForces(fl, fr, params.frontAntiRollStiffness);
  fl.antiRollForce = frontArb.leftForce;
  fr.antiRollForce = frontArb.rightForce;

  const rearArb = computeAntiRollForces(rl, rr, params.rearAntiRollStiffness);
  rl.antiRollForce = rearArb.leftForce;
  rr.antiRollForce = rearArb.rightForce;

  for (const w of wheels) {
    if (!w.grounded) {
      w.totalForce = 0;
      continue;
    }
    const rawTotal = w.springForce + w.damperForce + w.bumpStopForce + w.antiRollForce;
    w.totalForce = clamp(rawTotal, 0, params.maxForce);
  }
}
