import { useEffect, useRef } from 'react';
import type { PointerEvent as ReactPointerEvent } from 'react';

interface VirtualJoystickProps {
  onChange: (x: number, y: number, sprintFromRim: boolean) => void;
}

export function VirtualJoystick({ onChange }: VirtualJoystickProps) {
  const owner = useRef<number | null>(null);
  const origin = useRef({x: 0, y: 0});
  const radius = useRef(44);
  const base = useRef<HTMLDivElement>(null);
  const knob = useRef<HTMLDivElement>(null);
  const sprint = useRef(false);
  const callback = useRef(onChange);
  callback.current = onChange;

  const reset = () => {
    owner.current = null;
    sprint.current = false;
    if (knob.current) knob.current.style.transform = 'translate3d(0,0,0)';
    if (base.current) base.current.style.opacity = '0.65';
    callback.current(0, 0, false);
  };

  useEffect(() => {
    const visibility = () => { if (document.hidden) reset(); };
    window.addEventListener('blur', reset);
    document.addEventListener('visibilitychange', visibility);
    return () => {
      window.removeEventListener('blur', reset);
      document.removeEventListener('visibilitychange', visibility);
      reset();
    };
  }, []);

  const update = (e: ReactPointerEvent<HTMLDivElement>) => {
    const dx = e.clientX - origin.current.x;
    const dy = e.clientY - origin.current.y;
    const distance = Math.hypot(dx, dy);
    const r = radius.current;
    const magnitude = Math.min(1, distance / r);
    const factor = distance > 0 ? Math.min(distance, r) / distance : 0;
    if (knob.current) knob.current.style.transform = `translate3d(${dx * factor}px,${dy * factor}px,0)`;
    // Hysteresis avoids walk/run toggling at the outer rim.
    sprint.current = sprint.current ? magnitude > 0.80 : magnitude > 0.95;
    const strength = Math.max(0, (magnitude - 0.10) / 0.90);
    callback.current(distance > 0 ? dx / distance * strength : 0,
      distance > 0 ? dy / distance * strength : 0, sprint.current);
  };

  return (
    <div role="application" aria-label="Віртуальний джойстик руху"
      className="mobile-stick-zone"
      onPointerDown={e => {
        if (owner.current !== null || (e.pointerType === 'mouse' && e.button !== 0)) return;
        e.preventDefault();
        e.stopPropagation();
        owner.current = e.pointerId;
        e.currentTarget.setPointerCapture(e.pointerId);
        const rect = e.currentTarget.getBoundingClientRect();
        const floating = e.pointerType !== 'mouse';
        origin.current = floating ? {x: e.clientX, y: e.clientY} : {x: rect.left + rect.width/2, y: rect.top + rect.height/2};
        radius.current = Math.min(52, Math.max(36, rect.height * 0.31));
        if (base.current) {
          base.current.style.left = `${origin.current.x - rect.left}px`;
          base.current.style.top = `${origin.current.y - rect.top}px`;
          base.current.style.opacity = '1';
        }
        update(e);
      }}
      onPointerMove={e => { if (owner.current === e.pointerId) { e.preventDefault(); update(e); } }}
      onPointerUp={e => { if (owner.current === e.pointerId) reset(); }}
      onPointerCancel={e => { if (owner.current === e.pointerId) reset(); }}
      onLostPointerCapture={e => { if (owner.current === e.pointerId) reset(); }}>
      <div ref={base} className="mobile-stick-base">
        <div ref={knob} className="mobile-stick-knob"/>
      </div>
    </div>
  );
}
