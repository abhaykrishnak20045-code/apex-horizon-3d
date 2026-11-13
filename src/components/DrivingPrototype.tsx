import { useEffect, useRef } from 'react';
import { GameEngine } from '../game/GameEngine';

export function DrivingPrototype() {
  const mountRef = useRef<HTMLDivElement>(null);

  useEffect(() => {
    document.body.dataset.state = 'playing';
    const container = mountRef.current;
    if (!container) return;

    const engine = new GameEngine(container);
    return () => {
      engine.dispose();
    };
  }, []);

  return (
    <div className="relative h-screen w-screen overflow-hidden bg-[#dcf0fa] select-none">
      <div
        ref={mountRef}
        data-testid="viewport-mount"
        className="h-full w-full cursor-grab active:cursor-grabbing"
      />
      <div
        aria-hidden="true"
        className="pointer-events-none fixed inset-x-0 bottom-3 flex justify-center px-4"
      >
        <p className="rounded-sm bg-[#0f172a]/70 px-3.5 py-1 text-xs font-medium tracking-wider text-slate-100">
          Drag to Orbit · Scroll to Zoom · R Physics Drop · C Reset Camera
        </p>
      </div>
    </div>
  );
}
