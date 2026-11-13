import * as THREE from 'three';
import { RoomEnvironment } from 'three/addons/environments/RoomEnvironment.js';
import { GameMaterialLibrary } from './materials';
import {
  ROAD_CONFIG,
  TERRAIN_CONFIG,
  generateMountainPeaks,
  generateRockPlacements,
  generateTreePlacements,
  groundHeightAt,
} from './worldConfig';

export interface WorldEnvironmentBundle {
  sunLight: THREE.DirectionalLight;
  dispose: () => void;
}

function createSkyDome(disposables: Array<{ dispose: () => void }>): THREE.Mesh {
  const skyGeo = new THREE.SphereGeometry(620, 24, 16);
  const skyMat = new THREE.ShaderMaterial({
    side: THREE.BackSide,
    depthWrite: false,
    uniforms: {
      topColor: { value: new THREE.Color(0x4b93d9) },
      midColor: { value: new THREE.Color(0x9bd0f5) },
      horizonColor: { value: new THREE.Color(0xdcf0fa) },
    },
    vertexShader: `
      varying vec3 vWorldPosition;
      void main() {
        vec4 worldPos = modelMatrix * vec4(position, 1.0);
        vWorldPosition = worldPos.xyz;
        gl_Position = projectionMatrix * viewMatrix * worldPos;
      }
    `,
    fragmentShader: `
      uniform vec3 topColor;
      uniform vec3 midColor;
      uniform vec3 horizonColor;
      varying vec3 vWorldPosition;
      void main() {
        float h = clamp(normalize(vWorldPosition).y, 0.0, 1.0);
        vec3 col = mix(horizonColor, midColor, smoothstep(0.0, 0.24, h));
        col = mix(col, topColor, smoothstep(0.2, 0.85, h));
        gl_FragColor = vec4(col, 1.0);
      }
    `,
  });
  disposables.push(skyGeo, skyMat);
  const skyMesh = new THREE.Mesh(skyGeo, skyMat);
  skyMesh.frustumCulled = false;
  return skyMesh;
}

function createRoadAndShoulders(
  scene: THREE.Scene,
  materials: GameMaterialLibrary,
  disposables: THREE.BufferGeometry[],
): void {
  // Flat straight asphalt road whose top surface sits at y = 0.0
  const roadSlabThickness = 0.1;
  const roadGeo = new THREE.BoxGeometry(
    ROAD_CONFIG.width,
    roadSlabThickness,
    ROAD_CONFIG.length,
  );
  disposables.push(roadGeo);
  const roadMesh = new THREE.Mesh(roadGeo, materials.asphalt);
  roadMesh.position.set(0, -roadSlabThickness / 2, 0);
  roadMesh.receiveShadow = true;
  scene.add(roadMesh);

  // Subtle shoulder curbs flanking both sides of the asphalt
  const shoulderGeo = new THREE.BoxGeometry(
    ROAD_CONFIG.shoulderWidth,
    0.08,
    ROAD_CONFIG.length,
  );
  disposables.push(shoulderGeo);
  for (const side of [-1, 1]) {
    const shoulder = new THREE.Mesh(shoulderGeo, materials.shoulder);
    shoulder.position.set(
      side * (ROAD_CONFIG.halfWidth + ROAD_CONFIG.shoulderWidth / 2),
      -0.06,
      0,
    );
    shoulder.receiveShadow = true;
    scene.add(shoulder);
  }

  // Roadside reflector posts for spatial depth & scale
  const postGeo = new THREE.BoxGeometry(0.1, 0.72, 0.1);
  postGeo.translate(0, 0.36, 0);
  const stripGeo = new THREE.BoxGeometry(0.11, 0.12, 0.11);
  stripGeo.translate(0, 0.6, 0);
  disposables.push(postGeo, stripGeo);

  const postPositions: Array<[number, number]> = [];
  for (let z = -340; z <= 340; z += 40) {
    postPositions.push([-(ROAD_CONFIG.halfWidth + 0.55), z]);
    postPositions.push([ROAD_CONFIG.halfWidth + 0.55, z]);
  }

  const postsMesh = new THREE.InstancedMesh(postGeo, materials.reflectorPost, postPositions.length);
  const stripsMesh = new THREE.InstancedMesh(
    stripGeo,
    materials.reflectorStrip,
    postPositions.length,
  );
  postsMesh.castShadow = true;
  postsMesh.receiveShadow = true;

  const dummy = new THREE.Object3D();
  postPositions.forEach(([px, pz], idx) => {
    dummy.position.set(px, -0.02, pz);
    dummy.rotation.set(0, 0, 0);
    dummy.scale.set(1, 1, 1);
    dummy.updateMatrix();
    postsMesh.setMatrixAt(idx, dummy.matrix);
    stripsMesh.setMatrixAt(idx, dummy.matrix);
  });
  postsMesh.instanceMatrix.needsUpdate = true;
  stripsMesh.instanceMatrix.needsUpdate = true;
  postsMesh.computeBoundingSphere();
  stripsMesh.computeBoundingSphere();
  scene.add(postsMesh, stripsMesh);
}

function createGrassTerrain(
  scene: THREE.Scene,
  materials: GameMaterialLibrary,
  disposables: THREE.BufferGeometry[],
): void {
  const geo = new THREE.PlaneGeometry(
    TERRAIN_CONFIG.sizeX,
    TERRAIN_CONFIG.sizeZ,
    TERRAIN_CONFIG.segmentsX,
    TERRAIN_CONFIG.segmentsZ,
  );
  geo.rotateX(-Math.PI / 2);

  const posAttr = geo.attributes.position;
  const colors = new Float32Array(posAttr.count * 3);
  const colorLow = new THREE.Color(0x5da844);
  const colorMid = new THREE.Color(0x4b943a);
  const colorRidge = new THREE.Color(0x6d9c43);
  const tmpColor = new THREE.Color();

  for (let i = 0; i < posAttr.count; i++) {
    const x = posAttr.getX(i);
    const z = posAttr.getZ(i);
    const y = groundHeightAt(x, z);
    posAttr.setY(i, y);

    const hNorm = THREE.MathUtils.clamp((y + 0.5) / 6.0, 0, 1);
    const patch = (Math.sin(x * 0.045) * Math.cos(z * 0.045) + 1) * 0.5;
    tmpColor.copy(colorLow).lerp(colorMid, patch).lerp(colorRidge, hNorm * 0.65);

    colors[i * 3] = tmpColor.r;
    colors[i * 3 + 1] = tmpColor.g;
    colors[i * 3 + 2] = tmpColor.b;
  }

  geo.setAttribute('color', new THREE.BufferAttribute(colors, 3));
  geo.computeVertexNormals();
  disposables.push(geo);

  const terrainMesh = new THREE.Mesh(geo, materials.grass);
  terrainMesh.receiveShadow = true;
  scene.add(terrainMesh);
}

function createTreesAndRocks(
  scene: THREE.Scene,
  materials: GameMaterialLibrary,
  disposables: THREE.BufferGeometry[],
): void {
  const allTrees = generateTreePlacements();
  const pines = allTrees.filter((t) => t.variant === 0);
  const broadleafs = allTrees.filter((t) => t.variant === 1);

  const dummy = new THREE.Object3D();
  const color = new THREE.Color();

  // --- Pine Trees (3-part composite: trunk + lower cone + upper cone) ---
  if (pines.length > 0) {
    const pineTrunkGeo = new THREE.CylinderGeometry(0.16, 0.24, 1.35, 6);
    pineTrunkGeo.translate(0, 0.675, 0);
    const lowerConeGeo = new THREE.ConeGeometry(1.42, 2.35, 7);
    lowerConeGeo.translate(0, 2.15, 0);
    const upperConeGeo = new THREE.ConeGeometry(1.02, 2.05, 7);
    upperConeGeo.translate(0, 3.45, 0);
    disposables.push(pineTrunkGeo, lowerConeGeo, upperConeGeo);

    const trunkMesh = new THREE.InstancedMesh(pineTrunkGeo, materials.trunk, pines.length);
    const lowerMesh = new THREE.InstancedMesh(lowerConeGeo, materials.pineFoliage, pines.length);
    const upperMesh = new THREE.InstancedMesh(upperConeGeo, materials.pineFoliage, pines.length);

    trunkMesh.castShadow = true;
    trunkMesh.receiveShadow = true;
    lowerMesh.castShadow = true;
    lowerMesh.receiveShadow = true;
    upperMesh.castShadow = true;
    upperMesh.receiveShadow = true;

    const pineA = new THREE.Color(0x2d7a47);
    const pineB = new THREE.Color(0x3a9455);

    pines.forEach((p, idx) => {
      dummy.position.set(p.x, p.y - 0.05, p.z);
      dummy.rotation.set(0, p.rotationY, 0);
      dummy.scale.setScalar(p.scale);
      dummy.updateMatrix();
      trunkMesh.setMatrixAt(idx, dummy.matrix);
      lowerMesh.setMatrixAt(idx, dummy.matrix);
      upperMesh.setMatrixAt(idx, dummy.matrix);

      color.copy(pineA).lerp(pineB, p.tintFactor);
      lowerMesh.setColorAt(idx, color);
      color.offsetHSL(0, 0.02, 0.04);
      upperMesh.setColorAt(idx, color);
    });

    trunkMesh.instanceMatrix.needsUpdate = true;
    lowerMesh.instanceMatrix.needsUpdate = true;
    upperMesh.instanceMatrix.needsUpdate = true;
    if (lowerMesh.instanceColor) lowerMesh.instanceColor.needsUpdate = true;
    if (upperMesh.instanceColor) upperMesh.instanceColor.needsUpdate = true;

    trunkMesh.computeBoundingSphere();
    lowerMesh.computeBoundingSphere();
    upperMesh.computeBoundingSphere();
    scene.add(trunkMesh, lowerMesh, upperMesh);
  }

  // --- Broadleaf Trees (3-part composite: trunk + main crown + secondary crown) ---
  if (broadleafs.length > 0) {
    const oakTrunkGeo = new THREE.CylinderGeometry(0.18, 0.28, 1.6, 6);
    oakTrunkGeo.translate(0, 0.8, 0);
    const crownMainGeo = new THREE.IcosahedronGeometry(1.32, 0);
    crownMainGeo.translate(0, 2.55, 0);
    const crownSideGeo = new THREE.IcosahedronGeometry(0.9, 0);
    crownSideGeo.translate(0.68, 2.25, 0.35);
    disposables.push(oakTrunkGeo, crownMainGeo, crownSideGeo);

    const trunkMesh = new THREE.InstancedMesh(oakTrunkGeo, materials.trunk, broadleafs.length);
    const crownMainMesh = new THREE.InstancedMesh(
      crownMainGeo,
      materials.broadleafFoliage,
      broadleafs.length,
    );
    const crownSideMesh = new THREE.InstancedMesh(
      crownSideGeo,
      materials.broadleafFoliage,
      broadleafs.length,
    );

    trunkMesh.castShadow = true;
    crownMainMesh.castShadow = true;
    crownMainMesh.receiveShadow = true;
    crownSideMesh.castShadow = true;
    crownSideMesh.receiveShadow = true;

    const leafA = new THREE.Color(0x4ea842);
    const leafB = new THREE.Color(0x74b83d);

    broadleafs.forEach((b, idx) => {
      dummy.position.set(b.x, b.y - 0.05, b.z);
      dummy.rotation.set(0, b.rotationY, 0);
      dummy.scale.setScalar(b.scale);
      dummy.updateMatrix();
      trunkMesh.setMatrixAt(idx, dummy.matrix);
      crownMainMesh.setMatrixAt(idx, dummy.matrix);
      crownSideMesh.setMatrixAt(idx, dummy.matrix);

      color.copy(leafA).lerp(leafB, b.tintFactor);
      crownMainMesh.setColorAt(idx, color);
      color.offsetHSL(0.01, 0, 0.03);
      crownSideMesh.setColorAt(idx, color);
    });

    trunkMesh.instanceMatrix.needsUpdate = true;
    crownMainMesh.instanceMatrix.needsUpdate = true;
    crownSideMesh.instanceMatrix.needsUpdate = true;
    if (crownMainMesh.instanceColor) crownMainMesh.instanceColor.needsUpdate = true;
    if (crownSideMesh.instanceColor) crownSideMesh.instanceColor.needsUpdate = true;

    trunkMesh.computeBoundingSphere();
    crownMainMesh.computeBoundingSphere();
    crownSideMesh.computeBoundingSphere();
    scene.add(trunkMesh, crownMainMesh, crownSideMesh);
  }

  // --- Faceted Low-Poly Rocks ---
  const rocks = generateRockPlacements();
  if (rocks.length > 0) {
    const rockGeo = new THREE.DodecahedronGeometry(0.85, 0);
    disposables.push(rockGeo);
    const rocksMesh = new THREE.InstancedMesh(rockGeo, materials.rock, rocks.length);
    rocksMesh.castShadow = true;
    rocksMesh.receiveShadow = true;

    const rockA = new THREE.Color(0x7c848c);
    const rockB = new THREE.Color(0x9ca1a6);

    rocks.forEach((r, idx) => {
      dummy.position.set(r.x, r.y + r.scale * 0.24, r.z);
      dummy.rotation.set(r.variant * 0.4, r.rotationY, r.variant * 0.25);
      dummy.scale.set(r.scale * 1.15, r.scale * 0.68, r.scale);
      dummy.updateMatrix();
      rocksMesh.setMatrixAt(idx, dummy.matrix);

      color.copy(rockA).lerp(rockB, r.tintFactor);
      rocksMesh.setColorAt(idx, color);
    });

    rocksMesh.instanceMatrix.needsUpdate = true;
    if (rocksMesh.instanceColor) rocksMesh.instanceColor.needsUpdate = true;
    rocksMesh.computeBoundingSphere();
    scene.add(rocksMesh);
  }
}

function createDistantMountains(
  scene: THREE.Scene,
  materials: GameMaterialLibrary,
  disposables: THREE.BufferGeometry[],
): void {
  const peaks = generateMountainPeaks();
  const mountainGroup = new THREE.Group();

  const colorBase = new THREE.Color(0x4b775a);
  const colorRock = new THREE.Color(0x758291);
  const colorSnow = new THREE.Color(0xf0f6fc);
  const tmpColor = new THREE.Color();

  for (const peak of peaks) {
    const geo = new THREE.ConeGeometry(peak.radius, peak.height, peak.sides, 3);
    geo.translate(0, peak.height / 2, 0);

    const pos = geo.attributes.position;
    const colors = new Float32Array(pos.count * 3);

    for (let i = 0; i < pos.count; i++) {
      const py = pos.getY(i);
      const px = pos.getX(i);
      const pz = pos.getZ(i);

      // Subtle craggy low-poly ridge asymmetry
      if (py > 2 && py < peak.height - 2) {
        const ridgeOffset = Math.sin(px * 0.14 + pz * 0.11) * 2.6;
        pos.setX(i, px + ridgeOffset);
      }

      const hRatio = py / peak.height;
      if (hRatio > 0.72) {
        tmpColor.copy(colorRock).lerp(colorSnow, (hRatio - 0.72) / 0.18);
      } else if (hRatio > 0.28) {
        tmpColor.copy(colorBase).lerp(colorRock, (hRatio - 0.28) / 0.44);
      } else {
        tmpColor.copy(colorBase);
      }

      colors[i * 3] = tmpColor.r;
      colors[i * 3 + 1] = tmpColor.g;
      colors[i * 3 + 2] = tmpColor.b;
    }

    geo.setAttribute('color', new THREE.BufferAttribute(colors, 3));
    geo.computeVertexNormals();
    disposables.push(geo);

    const mesh = new THREE.Mesh(geo, materials.mountain);
    mesh.position.set(peak.x, groundHeightAt(peak.x, peak.z) - 2.0, peak.z);
    mesh.rotation.y = peak.rotationY;
    mountainGroup.add(mesh);
  }

  scene.add(mountainGroup);
}

export function createWorldEnvironment(
  scene: THREE.Scene,
  renderer: THREE.WebGLRenderer,
  materials: GameMaterialLibrary,
  isSoftwareGl: boolean,
): WorldEnvironmentBundle {
  const disposables: Array<{ dispose: () => void }> = [];
  const geometries: THREE.BufferGeometry[] = [];

  // Horizon fog matching sky horizon tint
  const horizonColor = 0xdcf0fa;
  scene.background = new THREE.Color(horizonColor);
  scene.fog = new THREE.FogExp2(horizonColor, 0.0021);

  // Studio PMREM reflection map so metallic car paint, rims, and glass have crisp reflections
  const pmrem = new THREE.PMREMGenerator(renderer);
  const envTex = pmrem.fromScene(new RoomEnvironment(), 0.04).texture;
  scene.environment = envTex;
  pmrem.dispose();
  disposables.push(envTex);

  // Procedural sky dome
  const skyDome = createSkyDome(disposables);
  scene.add(skyDome);

  // Warm / cool natural daylight rig
  const hemiLight = new THREE.HemisphereLight(0x9bd2ff, 0x4b7d3b, 0.95);
  hemiLight.position.set(0, 50, 0);
  scene.add(hemiLight);

  const sunLight = new THREE.DirectionalLight(0xfff1d2, 2.55);
  sunLight.position.set(34, 52, 28);
  sunLight.castShadow = !isSoftwareGl;
  if (sunLight.castShadow) {
    sunLight.shadow.mapSize.set(2048, 2048);
    const d = 28;
    sunLight.shadow.camera.left = -d;
    sunLight.shadow.camera.right = d;
    sunLight.shadow.camera.top = d;
    sunLight.shadow.camera.bottom = -d;
    sunLight.shadow.camera.near = 1;
    sunLight.shadow.camera.far = 140;
    sunLight.shadow.bias = -0.0005;
    sunLight.shadow.normalBias = 0.02;
  }
  scene.add(sunLight);
  scene.add(sunLight.target);

  // Cool sky rim fill light opposite the sun for 3D sculptural depth
  const rimLight = new THREE.DirectionalLight(0xb2d8ff, 0.55);
  rimLight.position.set(-28, 20, -34);
  scene.add(rimLight);

  // Geometry layers
  createRoadAndShoulders(scene, materials, geometries);
  createGrassTerrain(scene, materials, geometries);
  createTreesAndRocks(scene, materials, geometries);
  createDistantMountains(scene, materials, geometries);

  return {
    sunLight,
    dispose: () => {
      geometries.forEach((g) => g.dispose());
      disposables.forEach((d) => d.dispose());
    },
  };
}
