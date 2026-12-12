import { useRef, useState } from 'react';

interface VirtualJoystickProps {
  onChange: (x: number, y: number, sprintFromRim: boolean) => void;
}

export function VirtualJoystick({ onChange }: VirtualJoystickProps) {
  const zoneRef = useRef<HTMLDivElement>(null);
  const pointerIdRef = useRef<number | null>(null);
  const [knobOffset, setKnobOffset] = useState({ x: 0, y: 0 });
  const [active, setActive] = useState(false);

  const updateFromClient = (clientX: number, clientY: number) => {
    const el = zoneRef.current;
    if (!el) return;
    const rect = el.getBoundingClientRect();
    const cx = rect.left + rect.width * 0.5;
    const cy = rect.top + rect.height * 0.5;
    const maxR = rect.width * 0.36;

    let dx = clientX - cx;
    let dy = clientY - cy;
    const dist = Math.hypot(dx, dy);
    if (dist > maxR && dist > 1e-4) {
      dx = (dx / dist) * maxR;
      dy = (dy / dist) * maxR;
    }

    const normX = dx / maxR;
    const normY = dy / maxR;
    const mag = Math.hypot(normX, normY);
    const deadzone = 0.12;
    const sprintFromRim = mag > 0.9;

    setKnobOffset({ x: dx, y: dy });
    if (mag < deadzone) {
      onChange(0, 0, false);
    } else {
      onChange(normX, normY, sprintFromRim);
    }
  };

  const resetStick = () => {
    pointerIdRef.current = null;
    setActive(false);
    setKnobOffset({ x: 0, y: 0 });
    onChange(0, 0, false);
  };

  return (
    <div
      ref={zoneRef}
      role="application"
      aria-label="Віртуальний джойстик руху"
      onPointerDown={(e) => {
        e.stopPropagation();
        pointerIdRef.current = e.pointerId;
        setActive(true);
        e.currentTarget.setPointerCapture(e.pointerId);
        updateFromClient(e.clientX, e.clientY);
      }}
      onPointerMove={(e) => {
        if (pointerIdRef.current !== e.pointerId) return;
        updateFromClient(e.clientX, e.clientY);
      }}
      onPointerUp={(e) => {
        if (pointerIdRef.current !== e.pointerId) return;
        resetStick();
      }}
      onPointerCancel={(e) => {
        if (pointerIdRef.current !== e.pointerId) return;
        resetStick();
      }}
      className="fixed bottom-3 left-3 md:bottom-5 md:left-5 z-20 w-22 h-22 md:w-28 md:h-28 rounded-full hud-surface flex items-center justify-center touch-none cursor-pointer shadow-xl"
    >
      <div className="w-10 h-10 md:w-12 md:h-12 rounded-full border border-slate-600/60 pointer-events-none flex items-center justify-center">
        <div
          style={{ transform: `translate(${knobOffset.x}px, ${knobOffset.y}px)` }}
          className={`w-8 h-8 md:w-10 md:h-10 rounded-full border transition-colors ${
            active
              ? 'bg-sky-400 border-sky-200'
              : 'bg-sky-400/80 border-sky-200/70'
          }`}
        />
      </div>
    </div>
  );
}
