import * as THREE from 'three';
import { createSportsCar, CarModelBundle } from './carModel';
import {
  CameraRigState,
  applyCameraOrbitDrag,
  applyCameraZoom,
  createInitialCameraRigState,
  resetCameraBehindCar,
  stepCameraRig,
} from './cameraRig';
import { createWorldEnvironment, WorldEnvironmentBundle } from './environment';
import { createMaterialLibrary, GameMaterialLibrary } from './materials';
import { createPhysicsSimulation, PhysicsSimulation } from './physics';
import { CAR_CONFIG } from './worldConfig';

const _lookTarget = new THREE.Vector3();

function detectSoftwareWebGL(): boolean {
  try {
    const canvas = document.createElement('canvas');
    const gl = canvas.getContext('webgl2');
    if (!gl) return true;
    const ext = gl.getExtension('WEBGL_debug_renderer_info');
    const param = ext ? ext.UNMASKED_RENDERER_WEBGL : gl.RENDERER;
    const gpu = String(gl.getParameter(param) ?? '');
    gl.getExtension('WEBGL_lose_context')?.loseContext();
    return /SwiftShader|llvmpipe|softpipe|Software|Basic Render/i.test(gpu);
  } catch {
    return false;
  }
}

export class GameEngine {
  private readonly container: HTMLElement;
  private readonly renderer: THREE.WebGLRenderer;
  private readonly scene: THREE.Scene;
  private readonly camera: THREE.PerspectiveCamera;
  private readonly isSoftwareGl: boolean;
  private readonly materials: GameMaterialLibrary;
  private readonly environment: WorldEnvironmentBundle;
  private readonly car: CarModelBundle;
  private readonly cameraRig: CameraRigState;

  private physics: PhysicsSimulation | null = null;
  private disposed = false;
  private frameId = 0;
  private lastTimeMs = 0;
  private lastHudSyncMs = 0;

  private activePointerId: number | null = null;
  private lastPointerX = 0;
  private lastPointerY = 0;
  private resizeObserver: ResizeObserver | null = null;

  constructor(container: HTMLElement) {
    this.container = container;
    this.isSoftwareGl = detectSoftwareWebGL();

    const width = Math.max(1, container.clientWidth || window.innerWidth);
    const height = Math.max(1, container.clientHeight || window.innerHeight);

    this.renderer = new THREE.WebGLRenderer({
      antialias: !this.isSoftwareGl,
      powerPreference: 'high-performance',
    });
    this.renderer.outputColorSpace = THREE.SRGBColorSpace;
    this.renderer.toneMapping = THREE.ACESFilmicToneMapping;
    this.renderer.toneMappingExposure = 1.08;
    this.renderer.setPixelRatio(this.isSoftwareGl ? 1 : Math.min(window.devicePixelRatio, 2));
    this.renderer.setSize(width, height);
    this.renderer.shadowMap.enabled = !this.isSoftwareGl;
    this.renderer.shadowMap.type = THREE.PCFSoftShadowMap;
    this.renderer.domElement.style.display = 'block';
    this.renderer.domElement.style.width = '100%';
    this.renderer.domElement.style.height = '100%';
    this.renderer.domElement.style.touchAction = 'none';
    this.renderer.domElement.setAttribute('data-testid', 'game-canvas');

    container.appendChild(this.renderer.domElement);

    this.scene = new THREE.Scene();
    this.camera = new THREE.PerspectiveCamera(54, width / height, 0.15, 900);

    this.materials = createMaterialLibrary(this.renderer, this.isSoftwareGl);
    this.environment = createWorldEnvironment(
      this.scene,
      this.renderer,
      this.materials,
      this.isSoftwareGl,
    );

    this.car = createSportsCar(this.materials);
    this.car.group.position.set(0, CAR_CONFIG.spawnY, 0);
    this.scene.add(this.car.group);
    this.scene.add(this.car.contactShadow);

    this.cameraRig = createInitialCameraRigState(0, CAR_CONFIG.spawnY, 0);
    this.applyCameraToThree();

    if (!this.isSoftwareGl) {
      this.renderer.compile(this.scene, this.camera);
    }

    this.bindEvents();
    void this.initPhysicsAndStart();
  }

  private async initPhysicsAndStart(): Promise<void> {
    try {
      const sim = await createPhysicsSimulation();
      if (this.disposed) {
        sim.dispose();
        return;
      }
      this.physics = sim;
      this.container.dataset.physicsReady = 'true';
      this.lastTimeMs = performance.now();
      this.tick(this.lastTimeMs);
    } catch (err) {
      console.error('Failed to initialize Rapier physics:', err);
      this.container.dataset.physicsReady = 'error';
    }
  }

  private applyCameraToThree(): void {
    this.camera.position.set(this.cameraRig.posX, this.cameraRig.posY, this.cameraRig.posZ);
    _lookTarget.set(this.cameraRig.lookX, this.cameraRig.lookY, this.cameraRig.lookZ);
    this.camera.lookAt(_lookTarget);
  }

  private scheduleNextFrame(): void {
    if (this.disposed) return;

    if (this.isSoftwareGl) {
      const gl = this.renderer.getContext() as WebGL2RenderingContext;
      const sync = gl.fenceSync(gl.SYNC_GPU_COMMANDS_COMPLETE, 0);
      gl.flush();
      const poll = () => {
        if (this.disposed) {
          if (sync) gl.deleteSync(sync);
          return;
        }
        const status = sync ? gl.getSyncParameter(sync, gl.SYNC_STATUS) : gl.SIGNALED;
        if (status === gl.UNSIGNALED) {
          this.frameId = window.setTimeout(poll, 5);
        } else {
          if (sync) gl.deleteSync(sync);
          this.frameId = window.setTimeout(() => {
            if (!this.disposed) this.tick(performance.now());
          }, 80);
        }
      };
      this.frameId = window.setTimeout(poll, 5);
    } else {
      this.frameId = window.requestAnimationFrame((now) => this.tick(now));
    }
  }

  private tick(nowMs: number): void {
    if (this.disposed) return;

    const rawDt = Math.max(0.001, (nowMs - this.lastTimeMs) / 1000);
    this.lastTimeMs = nowMs;
    const dt = Math.min(rawDt, 0.05);

    if (this.physics) {
      this.physics.step(dt);
      const { position, rotation } = this.physics.getCarTransform();
      this.car.group.position.set(position.x, position.y, position.z);
      this.car.group.quaternion.set(rotation.x, rotation.y, rotation.z, rotation.w);

      // Sync each visual wheel hub vertically to independent raycast suspension travel
      const wheelStates = this.physics.getWheelStates();
      for (let i = 0; i < this.car.wheels.length; i++) {
        const visualWheel = this.car.wheels[i];
        const state = wheelStates[i];
        if (visualWheel && state) {
          visualWheel.steerPivot.position.y = state.hubLocalY;
          visualWheel.steerPivot.rotation.y = state.steerAngle;
          visualWheel.spinGroup.rotation.x = state.spinAngle;
        }
      }

      // Keep radial contact shadow glued to road surface underneath the car
      const clearance = Math.max(0, position.y - CAR_CONFIG.restingBodyY);
      this.car.contactShadow.position.set(position.x, 0.012, position.z);
      const shadowScale = 1 + clearance * 0.28;
      this.car.contactShadow.scale.set(shadowScale, 1, shadowScale);
      this.materials.contactShadow.opacity = Math.max(0.14, 0.52 - clearance * 0.25);

      // Keep directional shadow frustum centered around the car
      this.environment.sunLight.position.set(position.x + 34, 52, position.z + 28);
      this.environment.sunLight.target.position.set(position.x, 0, position.z);

      stepCameraRig(this.cameraRig, position.x, position.y, position.z, dt);
      this.applyCameraToThree();

      if (nowMs - this.lastHudSyncMs > 125) {
        this.lastHudSyncMs = nowMs;
        this.container.dataset.carY = position.y.toFixed(3);
        this.container.dataset.cameraYaw = this.cameraRig.orbitYaw.toFixed(3);
        this.container.dataset.chassisMass = String(Math.round(this.physics.getChassisMass()));
        this.container.dataset.wheelCompressions = wheelStates
          .map((w) => w.compression.toFixed(3))
          .join(',');
      }
    }

    this.renderer.render(this.scene, this.camera);
    this.scheduleNextFrame();
  }

  private readonly handlePointerDown = (e: PointerEvent): void => {
    if (e.button !== 0 && e.pointerType === 'mouse') return;
    this.activePointerId = e.pointerId;
    this.lastPointerX = e.clientX;
    this.lastPointerY = e.clientY;
    this.cameraRig.isDragging = true;
    this.renderer.domElement.setPointerCapture?.(e.pointerId);
  };

  private readonly handlePointerMove = (e: PointerEvent): void => {
    if (!this.cameraRig.isDragging || this.activePointerId !== e.pointerId) return;
    const dx = e.clientX - this.lastPointerX;
    const dy = e.clientY - this.lastPointerY;
    this.lastPointerX = e.clientX;
    this.lastPointerY = e.clientY;
    applyCameraOrbitDrag(this.cameraRig, dx, dy);
  };

  private readonly handlePointerUp = (e: PointerEvent): void => {
    if (this.activePointerId !== e.pointerId) return;
    this.activePointerId = null;
    this.cameraRig.isDragging = false;
    this.renderer.domElement.releasePointerCapture?.(e.pointerId);
  };

  private readonly handleWheel = (e: WheelEvent): void => {
    e.preventDefault();
    applyCameraZoom(this.cameraRig, e.deltaY);
  };

  private readonly handleKeyDown = (e: KeyboardEvent): void => {
    if (e.code === 'KeyR') {
      this.physics?.resetCarDrop(CAR_CONFIG.dropTestY);
    } else if (e.code === 'KeyC') {
      resetCameraBehindCar(this.cameraRig);
    }
  };

  private readonly handleWindowBlur = (): void => {
    this.activePointerId = null;
    this.cameraRig.isDragging = false;
  };

  private readonly handleResize = (): void => {
    if (this.disposed) return;
    const width = Math.max(1, this.container.clientWidth || window.innerWidth);
    const height = Math.max(1, this.container.clientHeight || window.innerHeight);
    this.camera.aspect = width / height;
    this.camera.updateProjectionMatrix();
    this.renderer.setSize(width, height);
  };

  private bindEvents(): void {
    const canvas = this.renderer.domElement;
    canvas.addEventListener('pointerdown', this.handlePointerDown);
    canvas.addEventListener('pointermove', this.handlePointerMove);
    canvas.addEventListener('pointerup', this.handlePointerUp);
    canvas.addEventListener('pointercancel', this.handlePointerUp);
    canvas.addEventListener('wheel', this.handleWheel, { passive: false });
    window.addEventListener('keydown', this.handleKeyDown);
    window.addEventListener('blur', this.handleWindowBlur);
    window.addEventListener('resize', this.handleResize);

    if (typeof ResizeObserver !== 'undefined') {
      this.resizeObserver = new ResizeObserver(() => this.handleResize());
      this.resizeObserver.observe(this.container);
    }
  }

  public dispose(): void {
    if (this.disposed) return;
    this.disposed = true;

    window.cancelAnimationFrame(this.frameId);
    window.clearTimeout(this.frameId);

    const canvas = this.renderer.domElement;
    canvas.removeEventListener('pointerdown', this.handlePointerDown);
    canvas.removeEventListener('pointermove', this.handlePointerMove);
    canvas.removeEventListener('pointerup', this.handlePointerUp);
    canvas.removeEventListener('pointercancel', this.handlePointerUp);
    canvas.removeEventListener('wheel', this.handleWheel);
    window.removeEventListener('keydown', this.handleKeyDown);
    window.removeEventListener('blur', this.handleWindowBlur);
    window.removeEventListener('resize', this.handleResize);
    this.resizeObserver?.disconnect();

    this.physics?.dispose();
    this.physics = null;

    this.car.dispose();
    this.environment.dispose();
    this.materials.dispose();
    this.renderer.dispose();

    if (canvas.parentElement === this.container) {
      this.container.removeChild(canvas);
    }
  }
}
