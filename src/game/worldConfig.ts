export const ROAD_CONFIG = {
  width: 10.0,
  halfWidth: 5.0,
  shoulderWidth: 0.9,
  length: 900,
  halfLength: 450,
  surfaceY: 0,
  colliderThickness: 1.0,
} as const;

export const CAR_CONFIG = {
  length: 4.36,
  width: 2.0,
  chassisHeight: 0.48,
  wheelRadius: 0.34,
  wheelWidth: 0.26,
  wheelYOffset: -0.2,
  frontAxleZ: -1.32,
  rearAxleZ: 1.32,
  trackHalfWidth: 0.87,
  /** Expected resting Y of the car rigid body center on y=0 road */
  restingBodyY: 0.54,
  /** Initial slight drop height so Rapier gravity settles the car cleanly */
  spawnY: 0.62,
  /** Height used when user triggers a physics drop test */
  dropTestY: 1.55,
  massKg: 1380,
} as const;

export const SUSPENSION_CONFIG = {
  /** Local Y of upper suspension strut hardpoint relative to carBody origin (m) */
  anchorLocalY: 0.16,
  /** Uncompressed suspension length from hardpoint to wheel center (m) */
  restLength: 0.45,
  /** Maximum upward wheel travel from full droop (m) */
  maxTravel: 0.2,
  /** Spring stiffness per corner (N/m), tuned for 0.09 m static sag at 1380 kg */
  springStiffness: 37605,
  /** Compression (bump) shock damping (N·s/m) */
  bumpDamping: 3050,
  /** Extension (rebound) shock damping (N·s/m) */
  reboundDamping: 4680,
  /** Progressive bump-stop stiffness beyond maxTravel (N/m) */
  bumpStopStiffness: 95000,
  /** Front axle anti-roll bar stiffness (N/m) */
  frontAntiRollStiffness: 9500,
  /** Rear axle anti-roll bar stiffness (N/m) */
  rearAntiRollStiffness: 7500,
  /** Maximum clamped vertical force per wheel (N) */
  maxForce: 32000,
  /** Chassis center of mass offset in carBody local space (m) */
  centerOfMassLocal: { x: 0, y: -0.1, z: 0 },
  /** Principal angular inertia tensor for 1380 kg GT chassis (kg·m^2) */
  principalInertia: { x: 1695, y: 2010, z: 480 },
} as const;

export const TIRE_CONFIG = {
  /** Effective rolling tire radius (m) */
  wheelRadius: CAR_CONFIG.wheelRadius,
  /** Peak longitudinal friction coefficient on dry asphalt (dimensionless) */
  peakLongitudinalFriction: 1.08,
  /** Peak lateral friction coefficient on dry asphalt (dimensionless) */
  peakLateralFriction: 1.04,
  /** Reference vertical load per corner at 1380 kg static equilibrium (N) */
  referenceLoadN: (CAR_CONFIG.massKg * 9.81) / 4,
  /** Linear tire load sensitivity factor at referenceLoadN (dimensionless) */
  loadSensitivity: 0.08,
  /** Minimum load-sensitivity friction scale under heavy load (dimensionless) */
  minLoadScale: 0.78,
  /** Maximum load-sensitivity friction scale under light load (dimensionless) */
  maxLoadScale: 1.12,
  /** Magic Formula longitudinal stiffness factor B_x (dimensionless) */
  longitudinalStiffnessB: 13.0,
  /** Magic Formula longitudinal shape factor C_x (controls peak-to-slide dropoff) */
  longitudinalShapeC: 1.48,
  /** Magic Formula longitudinal curvature factor E_x */
  longitudinalCurvatureE: 0.25,
  /** Magic Formula lateral stiffness factor B_y (1/rad) */
  lateralStiffnessB: 11.5,
  /** Magic Formula lateral shape factor C_y (controls peak-to-slide dropoff) */
  lateralShapeC: 1.42,
  /** Magic Formula lateral curvature factor E_y */
  lateralCurvatureE: 0.2,
  /** Low-speed regularization floor for slip ratio denominator (m/s) */
  minLongitudinalSpeedForSlip: 2.2,
  /** Low-speed regularization floor for slip angle denominator (m/s) */
  minSpeedForSlipAngle: 2.0,
  /** Minimum normal load required to generate tire contact forces (N) */
  minNormalLoadN: 1.0,
} as const;

export const WHEEL_DYNAMICS_CONFIG = {
  /** Effective rolling radius of each wheel (m) */
  wheelRadius: CAR_CONFIG.wheelRadius,
  /** Rotational moment of inertia per wheel + tire + brake rotor assembly (kg·m^2) */
  rotationalInertia: 1.5,
} as const;

export const TERRAIN_CONFIG = {
  sizeX: 900,
  sizeZ: 900,
  segmentsX: 96,
  segmentsZ: 96,
  grassBaseY: -0.04,
  flatCorridorHalfWidth: 11.0,
  treeClearanceHalfWidth: 9.2,
  rockClearanceHalfWidth: 8.2,
} as const;

export interface PropPlacement {
  x: number;
  y: number;
  z: number;
  scale: number;
  rotationY: number;
  variant: number;
  tintFactor: number;
}

export interface MountainPeak {
  x: number;
  z: number;
  radius: number;
  height: number;
  rotationY: number;
  sides: number;
}

/** Deterministic PRNG (Mulberry32) so world layout is stable across reloads */
export function createSeededRng(seed: number): () => number {
  let state = seed >>> 0;
  return () => {
    state = (state + 0x6d2b79f5) | 0;
    let t = Math.imul(state ^ (state >>> 15), 1 | state);
    t = (t + Math.imul(t ^ (t >>> 7), 61 | t)) ^ t;
    return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
  };
}

export function isOnRoad(x: number): boolean {
  return Math.abs(x) <= ROAD_CONFIG.halfWidth + ROAD_CONFIG.shoulderWidth;
}

/**
 * Smooth height function for the surrounding grass terrain.
 * Keeps a flat, sunken corridor around the roadbed so grass never Z-fights
 * with asphalt, and rises into gentle low-poly meadows further out.
 */
export function groundHeightAt(x: number, z: number): number {
  const absX = Math.abs(x);
  if (absX <= TERRAIN_CONFIG.flatCorridorHalfWidth) {
    return TERRAIN_CONFIG.grassBaseY;
  }

  const distFromCorridor = absX - TERRAIN_CONFIG.flatCorridorHalfWidth;
  const blend = Math.min(1, distFromCorridor / 24);
  const smoothBlend = blend * blend * (3 - 2 * blend);

  const waveA = Math.sin(x * 0.032 + z * 0.018) * 1.4;
  const waveB = Math.cos(x * 0.019 - z * 0.027) * 1.1;
  const ridgeLift = Math.max(0, (absX - 60) * 0.055);

  return TERRAIN_CONFIG.grassBaseY + smoothBlend * (0.65 + waveA + waveB + ridgeLift);
}

export function generateTreePlacements(seed = 1337, count = 170): PropPlacement[] {
  const rng = createSeededRng(seed);
  const trees: PropPlacement[] = [];

  for (let i = 0; i < count; i++) {
    const side = i % 2 === 0 ? 1 : -1;
    // Cluster some trees near the scenic corridor and spread others across hills
    const nearBand = rng() < 0.55;
    const distX = nearBand
      ? TERRAIN_CONFIG.treeClearanceHalfWidth + rng() * 26
      : TERRAIN_CONFIG.treeClearanceHalfWidth + 24 + rng() * 110;
    const x = side * distX;
    const z = (rng() - 0.5) * 520;
    const y = groundHeightAt(x, z);

    trees.push({
      x,
      y,
      z,
      scale: 0.85 + rng() * 0.3, // ±15% natural scale variation
      rotationY: rng() * Math.PI * 2,
      variant: rng() < 0.68 ? 0 : 1, // 0 = pine, 1 = rounded broadleaf
      tintFactor: rng(),
    });
  }

  return trees;
}

export function generateRockPlacements(seed = 4242, count = 90): PropPlacement[] {
  const rng = createSeededRng(seed);
  const rocks: PropPlacement[] = [];

  for (let i = 0; i < count; i++) {
    const side = i % 2 === 0 ? 1 : -1;
    const x = side * (TERRAIN_CONFIG.rockClearanceHalfWidth + rng() * 80);
    const z = (rng() - 0.5) * 460;
    const y = groundHeightAt(x, z);

    rocks.push({
      x,
      y,
      z,
      scale: 0.55 + rng() * 1.15,
      rotationY: rng() * Math.PI * 2,
      variant: Math.floor(rng() * 3),
      tintFactor: rng(),
    });
  }

  return rocks;
}

export function generateMountainPeaks(seed = 9001): MountainPeak[] {
  const rng = createSeededRng(seed);
  const peaks: MountainPeak[] = [];

  // Flanking mountain ranges on left & right horizons
  for (let i = 0; i < 26; i++) {
    const side = i % 2 === 0 ? 1 : -1;
    const z = -360 + i * 28 + (rng() - 0.5) * 18;
    const x = side * (175 + rng() * 135);
    peaks.push({
      x,
      z,
      radius: 64 + rng() * 52,
      height: 44 + rng() * 48,
      rotationY: rng() * Math.PI * 2,
      sides: 6 + Math.floor(rng() * 3),
    });
  }

  // Distant horizon peaks framing the far end of the straight road (-Z and +Z)
  for (let i = 0; i < 14; i++) {
    const zEnd = i < 9 ? -365 - rng() * 70 : 365 + rng() * 60;
    const spreadX = (rng() - 0.5) * 380;
    // Keep a dramatic mountain pass gap directly centered behind the road vanishing point
    const x = Math.abs(spreadX) < 42 ? (spreadX < 0 ? -48 : 48) : spreadX;
    peaks.push({
      x,
      z: zEnd,
      radius: 68 + rng() * 54,
      height: 52 + rng() * 56,
      rotationY: rng() * Math.PI * 2,
      sides: 6 + Math.floor(rng() * 3),
    });
  }

  return peaks;
}
