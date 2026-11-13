import * as THREE from 'three';

export interface GameMaterialLibrary {
  carPaint: THREE.MeshPhysicalMaterial;
  carTrim: THREE.MeshStandardMaterial;
  carGlass: THREE.MeshPhysicalMaterial;
  tireRubber: THREE.MeshStandardMaterial;
  alloyRim: THREE.MeshStandardMaterial;
  brakeDisc: THREE.MeshStandardMaterial;
  brakeCaliper: THREE.MeshStandardMaterial;
  headlight: THREE.MeshStandardMaterial;
  taillight: THREE.MeshStandardMaterial;
  chrome: THREE.MeshStandardMaterial;
  asphalt: THREE.MeshStandardMaterial;
  shoulder: THREE.MeshStandardMaterial;
  grass: THREE.MeshStandardMaterial;
  trunk: THREE.MeshStandardMaterial;
  pineFoliage: THREE.MeshStandardMaterial;
  broadleafFoliage: THREE.MeshStandardMaterial;
  rock: THREE.MeshStandardMaterial;
  mountain: THREE.MeshStandardMaterial;
  reflectorPost: THREE.MeshStandardMaterial;
  reflectorStrip: THREE.MeshStandardMaterial;
  contactShadow: THREE.MeshBasicMaterial;
  textures: THREE.Texture[];
  dispose: () => void;
}

function createAsphaltTexture(maxAnisotropy: number): THREE.CanvasTexture {
  const canvas = document.createElement('canvas');
  canvas.width = 512;
  canvas.height = 512;
  const ctx = canvas.getContext('2d')!;

  // Base dark slate-asphalt
  ctx.fillStyle = '#2d323a';
  ctx.fillRect(0, 0, 512, 512);

  // Subtle aggregate grain
  let seed = 42;
  const rand = () => {
    seed = (seed * 1664525 + 1013904223) >>> 0;
    return seed / 4294967296;
  };
  for (let i = 0; i < 6500; i++) {
    const x = rand() * 512;
    const y = rand() * 512;
    const v = Math.floor(36 + rand() * 28);
    ctx.fillStyle = `rgb(${v},${v + 2},${v + 6})`;
    ctx.fillRect(x, y, 2, 2);
  }

  // Subtle tire wear lanes
  const gradLeft = ctx.createLinearGradient(110, 0, 210, 0);
  gradLeft.addColorStop(0, 'rgba(20, 23, 28, 0)');
  gradLeft.addColorStop(0.5, 'rgba(20, 23, 28, 0.22)');
  gradLeft.addColorStop(1, 'rgba(20, 23, 28, 0)');
  ctx.fillStyle = gradLeft;
  ctx.fillRect(110, 0, 100, 512);

  const gradRight = ctx.createLinearGradient(302, 0, 402, 0);
  gradRight.addColorStop(0, 'rgba(20, 23, 28, 0)');
  gradRight.addColorStop(0.5, 'rgba(20, 23, 28, 0.22)');
  gradRight.addColorStop(1, 'rgba(20, 23, 28, 0)');
  ctx.fillStyle = gradRight;
  ctx.fillRect(302, 0, 100, 512);

  // Solid crisp white edge lines
  ctx.fillStyle = '#e8ecf2';
  ctx.fillRect(18, 0, 10, 512);
  ctx.fillRect(484, 0, 10, 512);

  // Dashed golden-amber center divider
  ctx.fillStyle = '#f4c542';
  ctx.fillRect(251, 32, 10, 180);
  ctx.fillRect(251, 288, 10, 180);

  const tex = new THREE.CanvasTexture(canvas);
  tex.colorSpace = THREE.SRGBColorSpace;
  tex.wrapS = THREE.ClampToEdgeWrapping;
  tex.wrapT = THREE.RepeatWrapping;
  tex.repeat.set(1, 56);
  tex.anisotropy = maxAnisotropy;
  tex.needsUpdate = true;
  return tex;
}

function createGrassTexture(maxAnisotropy: number): THREE.CanvasTexture {
  const canvas = document.createElement('canvas');
  canvas.width = 256;
  canvas.height = 256;
  const ctx = canvas.getContext('2d')!;

  ctx.fillStyle = '#f8faf6';
  ctx.fillRect(0, 0, 256, 256);

  // Subtle organic meadow speckles (multiplied by vertex colors, no square grid)
  let seed = 99;
  const rand = () => {
    seed = (seed * 1664525 + 1013904223) >>> 0;
    return seed / 4294967296;
  };
  for (let i = 0; i < 1400; i++) {
    const x = rand() * 256;
    const y = rand() * 256;
    const r = 1 + rand() * 2.5;
    const shade = Math.floor(234 + rand() * 21);
    ctx.fillStyle = `rgba(${shade},${Math.min(255, shade + 4)},${shade},0.45)`;
    ctx.beginPath();
    ctx.arc(x, y, r, 0, Math.PI * 2);
    ctx.fill();
  }

  const tex = new THREE.CanvasTexture(canvas);
  tex.colorSpace = THREE.SRGBColorSpace;
  tex.wrapS = THREE.RepeatWrapping;
  tex.wrapT = THREE.RepeatWrapping;
  tex.repeat.set(36, 36);
  tex.anisotropy = maxAnisotropy;
  tex.needsUpdate = true;
  return tex;
}

function createContactShadowTexture(): THREE.CanvasTexture {
  const canvas = document.createElement('canvas');
  canvas.width = 256;
  canvas.height = 256;
  const ctx = canvas.getContext('2d')!;

  ctx.clearRect(0, 0, 256, 256);
  const grad = ctx.createRadialGradient(128, 128, 22, 128, 128, 122);
  grad.addColorStop(0, 'rgba(10, 14, 20, 0.72)');
  grad.addColorStop(0.55, 'rgba(10, 14, 20, 0.42)');
  grad.addColorStop(1, 'rgba(10, 14, 20, 0)');
  ctx.fillStyle = grad;
  ctx.fillRect(0, 0, 256, 256);

  const tex = new THREE.CanvasTexture(canvas);
  tex.colorSpace = THREE.SRGBColorSpace;
  tex.needsUpdate = true;
  return tex;
}

export function createMaterialLibrary(
  renderer: THREE.WebGLRenderer,
  isSoftwareGl: boolean,
): GameMaterialLibrary {
  const maxAniso = renderer.capabilities.getMaxAnisotropy();
  const asphaltTex = createAsphaltTexture(maxAniso);
  const grassTex = createGrassTexture(maxAniso);
  const shadowTex = createContactShadowTexture();

  const carPaint = new THREE.MeshPhysicalMaterial({
    color: 0xe6392f,
    metalness: 0.35,
    roughness: 0.22,
    clearcoat: 1.0,
    clearcoatRoughness: 0.08,
    flatShading: true,
  });

  const carTrim = new THREE.MeshStandardMaterial({
    color: 0x1c2026,
    metalness: 0.15,
    roughness: 0.76,
    flatShading: true,
  });

  const carGlass = new THREE.MeshPhysicalMaterial({
    color: 0x142233,
    metalness: 0.1,
    roughness: 0.06,
    clearcoat: 1.0,
    clearcoatRoughness: 0.05,
    transmission: isSoftwareGl ? 0 : 0.35,
    transparent: true,
    opacity: isSoftwareGl ? 0.76 : 0.9,
    flatShading: true,
  });

  const tireRubber = new THREE.MeshStandardMaterial({
    color: 0x1b1d21,
    metalness: 0.04,
    roughness: 0.9,
    flatShading: true,
  });

  const alloyRim = new THREE.MeshStandardMaterial({
    color: 0xd0d6df,
    metalness: 0.88,
    roughness: 0.2,
    flatShading: true,
  });

  const brakeDisc = new THREE.MeshStandardMaterial({
    color: 0x89929e,
    metalness: 0.82,
    roughness: 0.35,
  });

  const brakeCaliper = new THREE.MeshStandardMaterial({
    color: 0xf0a500,
    metalness: 0.3,
    roughness: 0.35,
  });

  const headlight = new THREE.MeshStandardMaterial({
    color: 0xfff8e6,
    emissive: 0xfff0c2,
    emissiveIntensity: 1.4,
    roughness: 0.15,
    metalness: 0.1,
  });

  const taillight = new THREE.MeshStandardMaterial({
    color: 0xff2b38,
    emissive: 0xff1624,
    emissiveIntensity: 1.6,
    roughness: 0.2,
    metalness: 0.1,
  });

  const chrome = new THREE.MeshStandardMaterial({
    color: 0xeaf0f6,
    metalness: 0.94,
    roughness: 0.12,
  });

  const asphalt = new THREE.MeshStandardMaterial({
    color: 0xffffff,
    map: asphaltTex,
    roughness: 0.86,
    metalness: 0.05,
  });

  const shoulder = new THREE.MeshStandardMaterial({
    color: 0x6f757e,
    roughness: 0.92,
    metalness: 0.02,
    flatShading: true,
  });

  const grass = new THREE.MeshStandardMaterial({
    color: 0xffffff,
    map: grassTex,
    vertexColors: true,
    roughness: 0.94,
    metalness: 0.0,
    flatShading: true,
  });

  const trunk = new THREE.MeshStandardMaterial({
    color: 0x6d4b32,
    roughness: 0.92,
    metalness: 0.0,
    flatShading: true,
  });

  const pineFoliage = new THREE.MeshStandardMaterial({
    color: 0xffffff,
    roughness: 0.84,
    metalness: 0.0,
    flatShading: true,
  });

  const broadleafFoliage = new THREE.MeshStandardMaterial({
    color: 0xffffff,
    roughness: 0.82,
    metalness: 0.0,
    flatShading: true,
  });

  const rock = new THREE.MeshStandardMaterial({
    color: 0xffffff,
    roughness: 0.88,
    metalness: 0.04,
    flatShading: true,
  });

  const mountain = new THREE.MeshStandardMaterial({
    color: 0xffffff,
    vertexColors: true,
    roughness: 0.9,
    metalness: 0.02,
    flatShading: true,
  });

  const reflectorPost = new THREE.MeshStandardMaterial({
    color: 0xe6eaf0,
    roughness: 0.65,
    metalness: 0.1,
  });

  const reflectorStrip = new THREE.MeshStandardMaterial({
    color: 0xff8c1a,
    emissive: 0xff6600,
    emissiveIntensity: 0.35,
    roughness: 0.3,
  });

  const contactShadow = new THREE.MeshBasicMaterial({
    map: shadowTex,
    transparent: true,
    opacity: 0.52,
    depthWrite: false,
    polygonOffset: true,
    polygonOffsetFactor: -1,
    polygonOffsetUnits: -1,
  });

  const allMaterials: THREE.Material[] = [
    carPaint,
    carTrim,
    carGlass,
    tireRubber,
    alloyRim,
    brakeDisc,
    brakeCaliper,
    headlight,
    taillight,
    chrome,
    asphalt,
    shoulder,
    grass,
    trunk,
    pineFoliage,
    broadleafFoliage,
    rock,
    mountain,
    reflectorPost,
    reflectorStrip,
    contactShadow,
  ];
  const textures = [asphaltTex, grassTex, shadowTex];

  return {
    carPaint,
    carTrim,
    carGlass,
    tireRubber,
    alloyRim,
    brakeDisc,
    brakeCaliper,
    headlight,
    taillight,
    chrome,
    asphalt,
    shoulder,
    grass,
    trunk,
    pineFoliage,
    broadleafFoliage,
    rock,
    mountain,
    reflectorPost,
    reflectorStrip,
    contactShadow,
    textures,
    dispose: () => {
      allMaterials.forEach((m) => m.dispose());
      textures.forEach((t) => t.dispose());
    },
  };
}
