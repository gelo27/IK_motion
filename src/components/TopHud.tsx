import type { CharacterLocomotionState, HudTelemetry } from '../engine/types';

interface TopHudProps {
  telemetry: HudTelemetry;
}

const STATE_LABELS: Record<CharacterLocomotionState, { label: string; colorClass: string }> = {
  idle: { label: 'Стоїть', colorClass: 'text-emerald-300' },
  start_move: { label: 'Рушає', colorClass: 'text-teal-300' },
  stop: { label: 'Зупиняється', colorClass: 'text-amber-300' },
  hard_stop: { label: 'Різко гальмує', colorClass: 'text-orange-300' },
  turn_in_place: { label: 'Розвертається на місці', colorClass: 'text-cyan-300' },
  walk: { label: 'Йде', colorClass: 'text-sky-300' },
  run: { label: 'Біжить', colorClass: 'text-indigo-300' },
  crouch: { label: 'Нахилився', colorClass: 'text-cyan-300' },
  ascend: { label: 'Підйом по сходах', colorClass: 'text-cyan-300' },
  descend: { label: 'Спуск по сходах', colorClass: 'text-teal-300' },
  slope: { label: 'Схил', colorClass: 'text-amber-300' },
  squeeze: { label: 'Боком між стінами', colorClass: 'text-cyan-300' },
  crawl_knees: { label: 'Повзання на колінах', colorClass: 'text-cyan-300' },
  crawl_prone: { label: 'Повзання на животі', colorClass: 'text-amber-300' },
  climb: { label: 'Залазить', colorClass: 'text-sky-200' },
  ladder_climb: { label: 'Лізе по драбині ↑', colorClass: 'text-amber-300' },
  ladder_descend: { label: 'Злазить по драбині ↓', colorClass: 'text-teal-300' },
  ladder_slide: { label: 'Швидкий спуск по рамі ⇊', colorClass: 'text-sky-300' },
  ladder_top_out: { label: 'Вилазить нагору', colorClass: 'text-sky-200' },
  ladder_mount_top: { label: 'Заходить на драбину ↓', colorClass: 'text-cyan-300' },
  rope_climb: { label: 'Лізе по мотузці', colorClass: 'text-amber-300' },
  rope_descend: { label: 'Спускається по мотузці', colorClass: 'text-teal-300' },
  rope_swing: { label: 'На мотузці', colorClass: 'text-sky-300' },
  airborne: { label: 'У повітрі', colorClass: 'text-amber-300' },
  ragdoll: { label: 'Регдол', colorClass: 'text-rose-300' },
  getup: { label: 'Встає', colorClass: 'text-sky-200' },
};

export function TopHud({ telemetry }: TopHudProps) {
  const stateInfo = STATE_LABELS[telemetry.state];

  return (
    <header className="fixed top-3 left-3 right-3 z-20 pointer-events-none flex justify-start">
      <div className="hud-surface rounded-xl px-3.5 py-2.5 pointer-events-auto max-w-full shadow-lg">
        <div className="flex flex-wrap items-center gap-x-3 gap-y-1">
          <h1 className="text-sm font-semibold tracking-tight text-slate-100 whitespace-nowrap">
            Біомеханіка IK
          </h1>
          <span aria-hidden="true" className="text-slate-600">·</span>
          <span
            data-testid="hud-state"
            className={`text-xs font-semibold whitespace-nowrap ${stateInfo.colorClass}`}
          >
            {stateInfo.label}
          </span>
        </div>

        <div className="mt-1 flex flex-wrap items-center gap-x-2.5 gap-y-0.5 text-[11px] text-slate-400 font-mono-tabular">
          <span>
            Швидкість <strong data-testid="hud-speed" className="text-slate-200 font-medium">{telemetry.speed.toFixed(1)} м/с</strong>
          </span>
          <span aria-hidden="true" className="text-slate-600">·</span>
          <span>
            Висота <strong data-testid="hud-height" className="text-slate-200 font-medium">{Math.max(0, telemetry.groundHeight).toFixed(2)} м</strong>
          </span>
          <span aria-hidden="true" className="text-slate-600">·</span>
          <span>
            Нахил <strong className="text-slate-200 font-medium">{telemetry.slopeDegrees > 0 ? `+${telemetry.slopeDegrees}` : telemetry.slopeDegrees}°</strong>
          </span>
          <span aria-hidden="true" className="hidden sm:inline text-slate-600">·</span>
          <span className="hidden sm:inline">
            FPS <strong className="text-slate-200 font-medium">{telemetry.fps}</strong>
          </span>
        </div>

        {(telemetry.carriedMassKg !== undefined || telemetry.nearbyCrateMassKg !== undefined) && (
          <div
            data-testid="hud-carry"
            className="mt-1 flex flex-wrap items-center gap-x-2 gap-y-0.5 text-[11px] font-medium"
          >
            {telemetry.carriedMassKg !== undefined ? (
              <>
                <span className="text-amber-300">
                  Вантаж <strong className="font-mono-tabular">{telemetry.carriedMassKg} кг</strong>
                </span>
                <span aria-hidden="true" className="text-slate-600">·</span>
                <span className="text-slate-300">
                  Обмежено: біг, лазіння, мотузка, повзання{telemetry.jumpBlocked ? ', стрибок' : ''}
                </span>
              </>
            ) : (
              <span className="text-sky-300">
                Куб <strong className="font-mono-tabular">{telemetry.nearbyCrateMassKg} кг</strong> поруч · <span className="text-slate-300">E — взяти</span>
              </span>
            )}
          </div>
        )}
      </div>
    </header>
  );
}
