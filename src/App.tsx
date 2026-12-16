import { useCallback, useEffect, useRef, useState } from 'react';
import { ControlDock } from './components/ControlDock';
import { TopHud } from './components/TopHud';
import { VirtualJoystick } from './components/VirtualJoystick';
import { SimulationEngine } from './engine/SimulationEngine';
import type { HudTelemetry, SimulationParams, TeleportId } from './engine/types';

const INITIAL_PARAMS: SimulationParams = {
  walkSpeed: 3.4,
  stepHeight: 0.22,
  stiffness: 1.0,
  gravity: 18.0,
  ikFootLock: true,
  showIkDebug: false,
  quality: 'auto',
  soundEnabled: true,
  sweeperEnabled: false,
  runStyle: 'athletic',
  dynamicRunLean: 47,
};

export default function App() {
  const mountRef = useRef<HTMLDivElement>(null);
  const engineRef = useRef<SimulationEngine | null>(null);

  const [params, setParams] = useState<SimulationParams>(INITIAL_PARAMS);
  const [telemetry, setTelemetry] = useState<HudTelemetry>({
    state: 'idle',
    speed: 0,
    groundHeight: 0,
    slopeDegrees: 0,
    fps: 60,
    ragdollActive: false,
    sweeperEnabled: false,
    crouchActive: false,
    carriedMassKg: undefined,
    nearbyCrateMassKg: undefined,
    jumpBlocked: false,
  });

  useEffect(() => {
    const container = mountRef.current;
    if (!container) return;

    const engine = new SimulationEngine(container, INITIAL_PARAMS, (data) => {
      setTelemetry(data);
    });
    engineRef.current = engine;

    return () => {
      engine.dispose();
      engineRef.current = null;
    };
  }, []);

  const handleUpdateParams = useCallback((next: Partial<SimulationParams>) => {
    setParams((prev) => {
      const merged = { ...prev, ...next };
      engineRef.current?.updateParams(next);
      return merged;
    });
  }, []);

  const handleJoystick = useCallback((x: number, y: number, sprintFromRim: boolean) => {
    engineRef.current?.setJoystickInput(x, y, sprintFromRim);
  }, []);

  const handleTeleport = useCallback((id: TeleportId) => {
    engineRef.current?.resetAtTeleport(id);
  }, []);

  const handleJump = useCallback(() => {
    engineRef.current?.triggerJump();
  }, []);

  const handleToggleCrouch = useCallback(() => {
    engineRef.current?.toggleCrouch();
  }, []);

  const handleToggleCarry = useCallback(() => {
    engineRef.current?.toggleCarryCrate();
  }, []);

  const handleToggleRagdoll = useCallback(() => {
    engineRef.current?.toggleRagdoll();
  }, []);

  const handleThrowBall = useCallback(() => {
    engineRef.current?.throwBall();
  }, []);

  const handleResetProps = useCallback(() => {
    engineRef.current?.resetProps();
  }, []);

  return (
    <main
      data-state={telemetry.state}
      data-stance={telemetry.crouchActive ? 'crouch' : 'auto'}
      data-ragdoll={telemetry.ragdollActive ? 'true' : 'false'}
      data-carry={telemetry.carriedMassKg !== undefined ? String(telemetry.carriedMassKg) : 'none'}
      className="relative w-full h-full overflow-hidden bg-[#090d16]"
    >
      <div
        ref={mountRef}
        data-testid="sim-canvas"
        className="absolute inset-0 w-full h-full"
      />
      <TopHud telemetry={telemetry} />
      <VirtualJoystick onChange={handleJoystick} />
      <ControlDock
        params={params}
        ragdollActive={telemetry.ragdollActive}
        crouchActive={telemetry.crouchActive ?? false}
        carriedMassKg={telemetry.carriedMassKg}
        nearbyCrateMassKg={telemetry.nearbyCrateMassKg}
        jumpBlocked={telemetry.jumpBlocked ?? false}
        onUpdateParams={handleUpdateParams}
        onTeleport={handleTeleport}
        onJump={handleJump}
        onToggleCrouch={handleToggleCrouch}
        onToggleCarry={handleToggleCarry}
        onToggleRagdoll={handleToggleRagdoll}
        onThrowBall={handleThrowBall}
        onResetProps={handleResetProps}
      />
    </main>
  );
}
