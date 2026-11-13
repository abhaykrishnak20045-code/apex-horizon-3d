import * as THREE from 'three';
import { GameMaterialLibrary } from './materials';
import { CAR_CONFIG } from './worldConfig';

export interface WheelVisualRig {
  steerPivot: THREE.Group;
  spinGroup: THREE.Group;
}

export interface CarModelBundle {
  group: THREE.Group;
  contactShadow: THREE.Mesh;
  wheels: WheelVisualRig[];
  dispose: () => void;
}

function createWheel(
  isLeft: boolean,
  materials: GameMaterialLibrary,
  disposables: THREE.BufferGeometry[],
): WheelVisualRig {
  const steerPivot = new THREE.Group();
  const spinGroup = new THREE.Group();
  steerPivot.add(spinGroup);
  const r = CAR_CONFIG.wheelRadius;
  const w = CAR_CONFIG.wheelWidth;

  // Low-poly tire outer barrel
  const tireGeo = new THREE.CylinderGeometry(r, r, w, 18, 1);
  tireGeo.rotateZ(Math.PI / 2);
  disposables.push(tireGeo);
  const tireMesh = new THREE.Mesh(tireGeo, materials.tireRubber);
  tireMesh.castShadow = true;
  tireMesh.receiveShadow = true;
  spinGroup.add(tireMesh);

  // Tire sidewall bevel rings for crisp silhouette
  const sidewallGeo = new THREE.CylinderGeometry(r * 0.72, r * 0.88, w + 0.014, 18, 1);
  sidewallGeo.rotateZ(Math.PI / 2);
  disposables.push(sidewallGeo);
  const sidewallMesh = new THREE.Mesh(sidewallGeo, materials.tireRubber);
  spinGroup.add(sidewallMesh);

  // Recessed metallic alloy dish
  const rimBarrelGeo = new THREE.CylinderGeometry(r * 0.62, r * 0.62, w + 0.02, 16, 1);
  rimBarrelGeo.rotateZ(Math.PI / 2);
  disposables.push(rimBarrelGeo);
  const rimBarrel = new THREE.Mesh(rimBarrelGeo, materials.alloyRim);
  spinGroup.add(rimBarrel);

  // 5-spoke star alloy face on outward side
  const outerSide = isLeft ? -1 : 1;
  const spokeGeo = new THREE.BoxGeometry(0.032, r * 1.1, 0.055);
  disposables.push(spokeGeo);
  for (let i = 0; i < 5; i++) {
    const angle = (i / 5) * Math.PI * 2;
    const spoke = new THREE.Mesh(spokeGeo, materials.alloyRim);
    spoke.position.set(outerSide * (w * 0.5 + 0.008), 0, 0);
    spoke.rotation.x = angle;
    spinGroup.add(spoke);
  }

  // Center lug cap
  const hubGeo = new THREE.CylinderGeometry(r * 0.18, r * 0.2, 0.04, 10);
  hubGeo.rotateZ(Math.PI / 2);
  disposables.push(hubGeo);
  const hub = new THREE.Mesh(hubGeo, materials.carTrim);
  hub.position.x = outerSide * (w * 0.5 + 0.01);
  spinGroup.add(hub);

  // Inner brake disc & non-spinning caliper mounted on steerPivot
  const discGeo = new THREE.CylinderGeometry(r * 0.48, r * 0.48, 0.04, 14);
  discGeo.rotateZ(Math.PI / 2);
  disposables.push(discGeo);
  const disc = new THREE.Mesh(discGeo, materials.brakeDisc);
  disc.position.x = -outerSide * 0.03;
  spinGroup.add(disc);

  const caliperGeo = new THREE.BoxGeometry(0.07, 0.14, 0.09);
  disposables.push(caliperGeo);
  const caliper = new THREE.Mesh(caliperGeo, materials.brakeCaliper);
  caliper.position.set(outerSide * 0.02, r * 0.26, 0.1);
  steerPivot.add(caliper);

  return { steerPivot, spinGroup };
}

/**
 * Builds an original multi-part low-poly GT sports car.
 * Local space: +Y up, -Z forward, centered around physics body origin (y=0),
 * so tire bottoms sit cleanly at y_local = -0.54.
 *
 * NOTE: Shapes are drawn in (u, v) where u = -z (front is +2.18, rear is -2.18)
 * and v = y. Translating ONLY along extrusion Z (-depth/2) before rotateY(PI/2)
 * preserves exact (y, z) world alignment with zero center-shift drift.
 */
export function createSportsCar(materials: GameMaterialLibrary): CarModelBundle {
  const group = new THREE.Group();
  const disposables: THREE.BufferGeometry[] = [];

  // 1. Primary Silhouette: Sculpted low-poly GT side profile extruded across width
  const bodyDepth = 1.48;
  const bodyShape = new THREE.Shape();
  bodyShape.moveTo(-2.1, -0.22); // rear bottom
  bodyShape.lineTo(2.02, -0.24); // front chin bottom
  bodyShape.lineTo(2.16, -0.14); // front splitter nose
  bodyShape.lineTo(2.12, 0.04); // front bumper top
  bodyShape.lineTo(1.38, 0.16); // sloped aerodynamic hood
  bodyShape.lineTo(0.76, 0.24); // cowl base of windshield
  bodyShape.lineTo(0.32, 0.26); // cabin beltline front
  bodyShape.lineTo(-1.26, 0.28); // rear haunch beltline
  bodyShape.lineTo(-2.08, 0.25); // rear decklip
  bodyShape.lineTo(-2.16, 0.04); // rear fascia
  bodyShape.lineTo(-2.1, -0.22);

  const bodyGeo = new THREE.ExtrudeGeometry(bodyShape, {
    depth: bodyDepth,
    bevelEnabled: true,
    bevelThickness: 0.07,
    bevelSize: 0.05,
    bevelSegments: 2,
    steps: 1,
  });
  bodyGeo.translate(0, 0, -bodyDepth / 2);
  bodyGeo.rotateY(Math.PI / 2);
  disposables.push(bodyGeo);

  const mainBody = new THREE.Mesh(bodyGeo, materials.carPaint);
  mainBody.castShadow = true;
  mainBody.receiveShadow = true;
  group.add(mainBody);

  // Subtle Hood Power Dome flush with the front hood slope
  const hoodGeo = new THREE.BoxGeometry(0.86, 0.045, 1.08);
  disposables.push(hoodGeo);
  const hood = new THREE.Mesh(hoodGeo, materials.carPaint);
  hood.position.set(0, 0.175, -1.42);
  hood.rotation.x = -0.145; // slopes DOWN toward -Z front nose
  hood.castShadow = true;
  hood.receiveShadow = true;
  group.add(hood);

  // Sculpted Side Haunch / Fender Flares framing the wheel arches
  const archGeo = new THREE.BoxGeometry(0.16, 0.22, 0.86);
  disposables.push(archGeo);
  for (const ax of [-0.84, 0.84]) {
    for (const az of [CAR_CONFIG.frontAxleZ, CAR_CONFIG.rearAxleZ]) {
      const flare = new THREE.Mesh(archGeo, materials.carPaint);
      flare.position.set(ax, 0.14, az);
      flare.castShadow = true;
      flare.receiveShadow = true;
      group.add(flare);
    }
  }

  // 2. Lower Aero Kit: Front Splitter, Side Skirts, Rear Diffuser
  const splitterGeo = new THREE.BoxGeometry(1.88, 0.05, 0.34);
  disposables.push(splitterGeo);
  const splitter = new THREE.Mesh(splitterGeo, materials.carTrim);
  splitter.position.set(0, -0.25, -2.02);
  splitter.castShadow = true;
  group.add(splitter);

  const skirtGeo = new THREE.BoxGeometry(1.78, 0.065, 1.82);
  disposables.push(skirtGeo);
  const skirts = new THREE.Mesh(skirtGeo, materials.carTrim);
  skirts.position.set(0, -0.23, 0);
  skirts.castShadow = true;
  group.add(skirts);

  const diffuserGeo = new THREE.BoxGeometry(1.48, 0.12, 0.2);
  disposables.push(diffuserGeo);
  const diffuser = new THREE.Mesh(diffuserGeo, materials.carTrim);
  diffuser.position.set(0, -0.2, 2.1);
  diffuser.castShadow = true;
  group.add(diffuser);

  // 3. Secondary Read: Glass Cabin Greenhouse (fastback canopy + flush painted roof spine)
  const cabinDepth = 1.18;
  const cabinShape = new THREE.Shape();
  cabinShape.moveTo(-1.42, 0.22); // rear fastback base embedded into body
  cabinShape.lineTo(0.74, 0.2); // front windshield base embedded into cowl
  cabinShape.lineTo(0.14, 0.65); // windshield top header
  cabinShape.lineTo(-0.62, 0.65); // roofline
  cabinShape.lineTo(-1.42, 0.22); // sloped rear glass

  const cabinGeo = new THREE.ExtrudeGeometry(cabinShape, {
    depth: cabinDepth,
    bevelEnabled: true,
    bevelThickness: 0.06,
    bevelSize: 0.03,
    bevelSegments: 1,
    steps: 1,
  });
  cabinGeo.translate(0, 0, -cabinDepth / 2);
  cabinGeo.rotateY(Math.PI / 2);
  disposables.push(cabinGeo);

  const glassCabin = new THREE.Mesh(cabinGeo, materials.carGlass);
  glassCabin.castShadow = true;
  glassCabin.receiveShadow = true;
  group.add(glassCabin);

  // Flush Painted Roof Panel seated cleanly atop cabin header-to-rear
  const roofCapGeo = new THREE.BoxGeometry(1.18, 0.038, 0.74);
  disposables.push(roofCapGeo);
  const roofCap = new THREE.Mesh(roofCapGeo, materials.carPaint);
  roofCap.position.set(0, 0.675, 0.24);
  roofCap.castShadow = true;
  group.add(roofCap);

  // Interior dark bucket seats visible through tinted windows
  const seatGeo = new THREE.BoxGeometry(0.38, 0.32, 0.28);
  disposables.push(seatGeo);
  for (const sx of [-0.3, 0.3]) {
    const seat = new THREE.Mesh(seatGeo, materials.carTrim);
    seat.position.set(sx, 0.36, 0.24);
    seat.rotation.x = 0.2;
    group.add(seat);
  }

  // 4. Rear GT Wing Spoiler (2 pylons + swept wing blade)
  const pylonGeo = new THREE.BoxGeometry(0.05, 0.2, 0.16);
  disposables.push(pylonGeo);
  for (const px of [-0.46, 0.46]) {
    const pylon = new THREE.Mesh(pylonGeo, materials.carTrim);
    pylon.position.set(px, 0.36, 1.94);
    pylon.rotation.x = 0.18;
    pylon.castShadow = true;
    group.add(pylon);
  }
  const wingGeo = new THREE.BoxGeometry(1.68, 0.04, 0.26);
  disposables.push(wingGeo);
  const wing = new THREE.Mesh(wingGeo, materials.carTrim);
  wing.position.set(0, 0.46, 2.02);
  wing.rotation.x = 0.06;
  wing.castShadow = true;
  group.add(wing);

  // 5. Accent Details: Side Mirrors, Front Grille, Headlights, Dark Rear Bezel + Taillights, Exhausts
  const mirrorGeo = new THREE.BoxGeometry(0.16, 0.075, 0.11);
  disposables.push(mirrorGeo);
  for (const mx of [-0.84, 0.84]) {
    const mirror = new THREE.Mesh(mirrorGeo, materials.carPaint);
    mirror.position.set(mx, 0.31, -0.46);
    mirror.castShadow = true;
    group.add(mirror);
  }

  // Front grille air intake
  const grilleGeo = new THREE.BoxGeometry(1.16, 0.15, 0.08);
  disposables.push(grilleGeo);
  const grille = new THREE.Mesh(grilleGeo, materials.carTrim);
  grille.position.set(0, -0.09, -2.16);
  group.add(grille);

  // Twin recessed angular headlights with dark bezels
  const headlightBezelGeo = new THREE.BoxGeometry(0.4, 0.12, 0.1);
  const headlightGeo = new THREE.BoxGeometry(0.32, 0.08, 0.11);
  disposables.push(headlightBezelGeo, headlightGeo);
  for (const hx of [-0.6, 0.6]) {
    const bezel = new THREE.Mesh(headlightBezelGeo, materials.carTrim);
    bezel.position.set(hx, 0.04, -2.11);
    bezel.rotation.y = hx < 0 ? 0.2 : -0.2;
    bezel.rotation.x = 0.12;
    group.add(bezel);

    const lamp = new THREE.Mesh(headlightGeo, materials.headlight);
    lamp.position.set(hx, 0.042, -2.125);
    lamp.rotation.y = hx < 0 ? 0.2 : -0.2;
    lamp.rotation.x = 0.12;
    group.add(lamp);
  }

  // Matte black rear fascia light panel so glowing ruby LEDs have crisp contrast
  const rearBezelGeo = new THREE.BoxGeometry(1.52, 0.17, 0.08);
  disposables.push(rearBezelGeo);
  const rearBezel = new THREE.Mesh(rearBezelGeo, materials.carTrim);
  rearBezel.position.set(0, 0.1, 2.165);
  group.add(rearBezel);

  // Twin rear LED tail light clusters + center light bar
  const taillightGeo = new THREE.BoxGeometry(0.38, 0.085, 0.06);
  disposables.push(taillightGeo);
  for (const tx of [-0.54, 0.54]) {
    const tail = new THREE.Mesh(taillightGeo, materials.taillight);
    tail.position.set(tx, 0.1, 2.195);
    group.add(tail);
  }
  const tailBarGeo = new THREE.BoxGeometry(0.96, 0.032, 0.05);
  disposables.push(tailBarGeo);
  const tailBar = new THREE.Mesh(tailBarGeo, materials.taillight);
  tailBar.position.set(0, 0.1, 2.195);
  group.add(tailBar);

  // Twin chrome exhaust tips
  const exhaustGeo = new THREE.CylinderGeometry(0.055, 0.055, 0.16, 12);
  exhaustGeo.rotateX(Math.PI / 2);
  disposables.push(exhaustGeo);
  for (const ex of [-0.46, 0.46]) {
    const pipe = new THREE.Mesh(exhaustGeo, materials.chrome);
    pipe.position.set(ex, -0.2, 2.16);
    group.add(pipe);
  }

  // 6. Four Composite Wheels positioned at exact wheelbase & track width
  const wheelPositions: Array<[number, number, number, boolean]> = [
    [-CAR_CONFIG.trackHalfWidth, CAR_CONFIG.wheelYOffset, CAR_CONFIG.frontAxleZ, true],
    [CAR_CONFIG.trackHalfWidth, CAR_CONFIG.wheelYOffset, CAR_CONFIG.frontAxleZ, false],
    [-CAR_CONFIG.trackHalfWidth, CAR_CONFIG.wheelYOffset, CAR_CONFIG.rearAxleZ, true],
    [CAR_CONFIG.trackHalfWidth, CAR_CONFIG.wheelYOffset, CAR_CONFIG.rearAxleZ, false],
  ];

  const wheels: WheelVisualRig[] = [];
  for (const [wx, wy, wz, isLeft] of wheelPositions) {
    const wheel = createWheel(isLeft, materials, disposables);
    wheel.steerPivot.position.set(wx, wy, wz);
    group.add(wheel.steerPivot);
    wheels.push(wheel);
  }

  // 7. Soft radial contact shadow projected directly onto the road under the car
  const shadowPlaneGeo = new THREE.PlaneGeometry(2.75, 5.1);
  shadowPlaneGeo.rotateX(-Math.PI / 2);
  disposables.push(shadowPlaneGeo);
  const contactShadow = new THREE.Mesh(shadowPlaneGeo, materials.contactShadow);
  contactShadow.position.set(0, 0.012, 0);
  contactShadow.renderOrder = 1;

  return {
    group,
    contactShadow,
    wheels,
    dispose: () => {
      disposables.forEach((g) => g.dispose());
    },
  };
}
