export interface CameraRigState {
  /** Horizontal orbit offset in radians (0 = directly behind the car) */
  orbitYaw: number;
  /** Vertical elevation angle in radians above the horizon */
  orbitPitch: number;
  /** Follow distance from car center */
  distance: number;
  /** Current smoothed world camera position */
  posX: number;
  posY: number;
  posZ: number;
  /** Current smoothed world look-at target */
  lookX: number;
  lookY: number;
  lookZ: number;
  /** Seconds remaining before camera gently auto-recenters behind the car */
  returnDelay: number;
  isDragging: boolean;
}

export const CAMERA_DEFAULTS = {
  baseYaw: 0,
  basePitch: 0.25, // slightly above the car
  baseDistance: 6.8,
  minDistance: 4.2,
  maxDistance: 13.0,
  minPitch: 0.08, // keeps camera well above asphalt surface
  maxPitch: 0.85,
  lookAheadZ: -2.4, // look slightly forward down the road past the car
  lookHeightOffset: 0.72,
  positionFollowLambda: 8.5,
  lookFollowLambda: 11.0,
  autoReturnLambda: 2.2,
  autoReturnWaitSeconds: 2.4,
} as const;

export function damp(current: number, target: number, lambda: number, dt: number): number {
  if (dt <= 0) return current;
  const alpha = 1 - Math.exp(-lambda * dt);
  return current + (target - current) * alpha;
}

export function clamp(value: number, min: number, max: number): number {
  return Math.max(min, Math.min(max, value));
}

export function createInitialCameraRigState(carX = 0, carY = 0.54, carZ = 0): CameraRigState {
  const { posX, posY, posZ, lookX, lookY, lookZ } = computeDesiredCameraTarget(
    carX,
    carY,
    carZ,
    CAMERA_DEFAULTS.baseYaw,
    CAMERA_DEFAULTS.basePitch,
    CAMERA_DEFAULTS.baseDistance,
  );

  return {
    orbitYaw: CAMERA_DEFAULTS.baseYaw,
    orbitPitch: CAMERA_DEFAULTS.basePitch,
    distance: CAMERA_DEFAULTS.baseDistance,
    posX,
    posY,
    posZ,
    lookX,
    lookY,
    lookZ,
    returnDelay: 0,
    isDragging: false,
  };
}

/**
 * Computes desired third-person camera position and look target relative to
 * a car facing -Z. At yaw = 0, camera sits at +Z (behind the car) and +Y (above).
 */
export function computeDesiredCameraTarget(
  carX: number,
  carY: number,
  carZ: number,
  orbitYaw: number,
  orbitPitch: number,
  distance: number,
): {
  posX: number;
  posY: number;
  posZ: number;
  lookX: number;
  lookY: number;
  lookZ: number;
} {
  const clampedPitch = clamp(orbitPitch, CAMERA_DEFAULTS.minPitch, CAMERA_DEFAULTS.maxPitch);
  const clampedDist = clamp(distance, CAMERA_DEFAULTS.minDistance, CAMERA_DEFAULTS.maxDistance);

  const horizDist = Math.cos(clampedPitch) * clampedDist;
  const vertOffset = Math.sin(clampedPitch) * clampedDist + 0.55;

  const posX = carX + Math.sin(orbitYaw) * horizDist;
  const posY = Math.max(0.65, carY + vertOffset);
  const posZ = carZ + Math.cos(orbitYaw) * horizDist;

  // Keep car framed in center-lower view while looking slightly ahead when behind car
  const forwardFactor = Math.cos(orbitYaw);
  const lookX = carX;
  const lookY = carY + CAMERA_DEFAULTS.lookHeightOffset;
  const lookZ = carZ + CAMERA_DEFAULTS.lookAheadZ * Math.max(0, forwardFactor) * 0.45;

  return { posX, posY, posZ, lookX, lookY, lookZ };
}

export function applyCameraOrbitDrag(
  state: CameraRigState,
  deltaX: number,
  deltaY: number,
  sensitivity = 0.006,
): void {
  state.orbitYaw += -deltaX * sensitivity;
  state.orbitPitch = clamp(
    state.orbitPitch + deltaY * sensitivity,
    CAMERA_DEFAULTS.minPitch,
    CAMERA_DEFAULTS.maxPitch,
  );
  state.returnDelay = CAMERA_DEFAULTS.autoReturnWaitSeconds;
}

export function applyCameraZoom(state: CameraRigState, wheelDeltaY: number): void {
  state.distance = clamp(
    state.distance + wheelDeltaY * 0.004,
    CAMERA_DEFAULTS.minDistance,
    CAMERA_DEFAULTS.maxDistance,
  );
}

export function resetCameraBehindCar(state: CameraRigState): void {
  state.orbitYaw = CAMERA_DEFAULTS.baseYaw;
  state.orbitPitch = CAMERA_DEFAULTS.basePitch;
  state.distance = CAMERA_DEFAULTS.baseDistance;
  state.returnDelay = 0;
}

export function stepCameraRig(
  state: CameraRigState,
  carX: number,
  carY: number,
  carZ: number,
  rawDt: number,
): void {
  const dt = clamp(rawDt, 0, 0.05);

  if (!state.isDragging) {
    if (state.returnDelay > 0) {
      state.returnDelay = Math.max(0, state.returnDelay - dt);
    } else {
      // Normalize yaw into [-PI, PI] for shortest path return behind car
      while (state.orbitYaw > Math.PI) state.orbitYaw -= Math.PI * 2;
      while (state.orbitYaw < -Math.PI) state.orbitYaw += Math.PI * 2;
      state.orbitYaw = damp(state.orbitYaw, CAMERA_DEFAULTS.baseYaw, CAMERA_DEFAULTS.autoReturnLambda, dt);
      state.orbitPitch = damp(
        state.orbitPitch,
        CAMERA_DEFAULTS.basePitch,
        CAMERA_DEFAULTS.autoReturnLambda,
        dt,
      );
    }
  }

  const desired = computeDesiredCameraTarget(
    carX,
    carY,
    carZ,
    state.orbitYaw,
    state.orbitPitch,
    state.distance,
  );

  state.posX = damp(state.posX, desired.posX, CAMERA_DEFAULTS.positionFollowLambda, dt);
  state.posY = damp(state.posY, desired.posY, CAMERA_DEFAULTS.positionFollowLambda, dt);
  state.posZ = damp(state.posZ, desired.posZ, CAMERA_DEFAULTS.positionFollowLambda, dt);

  state.lookX = damp(state.lookX, desired.lookX, CAMERA_DEFAULTS.lookFollowLambda, dt);
  state.lookY = damp(state.lookY, desired.lookY, CAMERA_DEFAULTS.lookFollowLambda, dt);
  state.lookZ = damp(state.lookZ, desired.lookZ, CAMERA_DEFAULTS.lookFollowLambda, dt);
}
