import { useState } from 'react';
import {
  ChevronDown,
  ChevronUp,
  RotateCcw,
  SlidersHorizontal,
  Volume2,
  VolumeX,
} from 'lucide-react';
import { BIOMECH_PRESETS, matchesPreset } from '../engine/presets';
import type { QualityPreset, RunStyle, SimulationParams, TeleportId } from '../engine/types';

interface ControlDockProps {
  params: SimulationParams;
  ragdollActive: boolean;
  crouchActive: boolean;
  carriedMassKg?: number;
  pullingMassKg?: number;
  nearbyCrateMassKg?: number;
  nearbyCrateCanCarry?: boolean;
  canSit?: boolean;
  isSitting?: boolean;
  jumpBlocked?: boolean;
  onUpdateParams: (next: Partial<SimulationParams>) => void;
  onTeleport: (id: TeleportId) => void;
  onJump: () => void;
  onToggleCrouch: () => void;
  onToggleCarry: () => void;
  onTogglePull: () => void;
  onToggleSit: () => void;
  onToggleRagdoll: () => void;
  onThrowBall: () => void;
  onResetProps: () => void;
}

const TELEPORT_LIST: Array<{ id: TeleportId; label: string }> = [
  { id: 'stairs', label: 'Сходи ↑' },
  { id: 'downstairs', label: 'Сходи ↓' },
  { id: 'steep', label: 'Круті' },
  { id: 'ramp', label: 'Пандус' },
  { id: 'wave', label: 'Хвилі' },
  { id: 'bumps', label: 'Поріжки' },
  { id: 'parkour', label: 'Паркур' },
  { id: 'adaptive', label: 'Адаптивна смуга' },
  { id: 'climb', label: 'Стіна ↑' },
  { id: 'ladder', label: 'Драбини' },
  { id: 'rope', label: 'Мотузка' },
  { id: 'beam', label: 'Місток' },
  { id: 'squeeze', label: 'Вузький прохід' },
  { id: 'ceiling', label: 'Низька стеля' },
  { id: 'center', label: 'Центр' },
];

export function ControlDock({
  params,
  ragdollActive,
  crouchActive,
  carriedMassKg,
  pullingMassKg,
  nearbyCrateMassKg,
  nearbyCrateCanCarry,
  canSit = false,
  isSitting = false,
  jumpBlocked = false,
  onUpdateParams,
  onTeleport,
  onJump,
  onToggleCrouch,
  onToggleCarry,
  onTogglePull,
  onToggleSit,
  onToggleRagdoll,
  onThrowBall,
  onResetProps,
}: ControlDockProps) {
  const [dockCollapsed, setDockCollapsed] = useState(false);
  const [settingsOpen, setSettingsOpen] = useState(false);
  const [activeTeleport, setActiveTeleport] = useState<TeleportId>('center');

  const handleTeleport = (id: TeleportId) => {
    setActiveTeleport(id);
    onTeleport(id);
  };

  const runStyle: RunStyle = params.runStyle ?? 'athletic';
  const dynamicRunLean = params.dynamicRunLean ?? 47;
  const toggleRunStyle = () => {
    onUpdateParams({ runStyle: runStyle === 'dynamic' ? 'athletic' : 'dynamic' });
  };
  const canCarryNearby = nearbyCrateMassKg !== undefined && (nearbyCrateCanCarry ?? true);
  const canToggleCarry = carriedMassKg !== undefined || canCarryNearby;
  const canTogglePull = pullingMassKg !== undefined || nearbyCrateMassKg !== undefined;
  const carryMobileLabel =
    carriedMassKg !== undefined ? 'Покласти' : canCarryNearby ? 'Взяти' : 'Куб';
  const carryDesktopLabel =
    carriedMassKg !== undefined
      ? `Покласти ${carriedMassKg} кг (E)`
      : canCarryNearby
        ? `Підняти ${nearbyCrateMassKg} кг (E)`
        : 'Підняти (E)';

  return (
    <>
      {/* Touch actions fire on pointer-down, even while another finger owns the joystick. */}
      <div className="mobile-actions fixed z-20 flex flex-col gap-1.5 items-end">
        <div className="flex gap-1.5 items-center">
          <button type="button"
            disabled={!canToggleCarry}
            onPointerDown={e => { if (e.pointerType !== 'mouse' && canToggleCarry) { e.preventDefault(); e.stopPropagation(); onToggleCarry(); } }}
            onClick={e => { if (canToggleCarry && (e.detail === 0 || (e.nativeEvent as PointerEvent).pointerType === 'mouse')) onToggleCarry(); }}
            className={`mobile-action-button hud-surface min-w-14 min-h-11 px-2.5 rounded-xl text-xs font-semibold ${
              carriedMassKg !== undefined
                ? 'text-amber-100 bg-amber-500/30 border-amber-400/50'
                : canCarryNearby
                  ? 'text-amber-200 border-amber-400/40'
                  : 'text-slate-500 opacity-50'
            }`}>
            {carryMobileLabel}
          </button>
          <button type="button"
            aria-pressed={crouchActive}
            onPointerDown={e => { if (e.pointerType !== 'mouse') { e.preventDefault(); e.stopPropagation(); onToggleCrouch(); } }}
            onClick={e => { if (e.detail === 0 || (e.nativeEvent as PointerEvent).pointerType === 'mouse') onToggleCrouch(); }}
            className={`mobile-action-button hud-surface min-w-14 min-h-11 px-2.5 rounded-xl text-xs font-semibold ${crouchActive ? 'text-cyan-100 bg-cyan-500/30 border-cyan-400/50' : 'text-cyan-300'}`}>
            Нахил
          </button>
          <button type="button" aria-label="Стрибок"
            disabled={jumpBlocked}
            onPointerDown={e => { if (e.pointerType !== 'mouse' && !jumpBlocked) { e.preventDefault(); e.stopPropagation(); onJump(); } }}
            onClick={e => { if (!jumpBlocked && (e.detail === 0 || (e.nativeEvent as PointerEvent).pointerType === 'mouse')) onJump(); }}
            className={`mobile-action-button hud-surface w-16 h-16 rounded-full text-sm font-bold text-emerald-300 ${jumpBlocked ? 'opacity-40 cursor-not-allowed' : 'active:scale-95'}`}>
            Стрибок
          </button>
        </div>
        <div className="flex gap-1.5">
          <button type="button"
            disabled={!canTogglePull}
            onPointerDown={e => { if (e.pointerType !== 'mouse' && canTogglePull) { e.preventDefault(); e.stopPropagation(); onTogglePull(); } }}
            onClick={e => { if (canTogglePull && (e.detail === 0 || (e.nativeEvent as PointerEvent).pointerType === 'mouse')) onTogglePull(); }}
            className={`mobile-action-button hud-surface min-w-14 min-h-11 px-2 rounded-xl text-xs font-semibold ${
              pullingMassKg !== undefined ? 'text-sky-100 bg-sky-500/30 border-sky-400/50' : canTogglePull ? 'text-sky-300' : 'text-slate-500 opacity-50'
            }`}>
            {pullingMassKg !== undefined ? 'Відпуст.' : 'Тягнути'}
          </button>
          <button type="button"
            disabled={!canSit}
            onPointerDown={e => { if (e.pointerType !== 'mouse' && canSit) { e.preventDefault(); e.stopPropagation(); onToggleSit(); } }}
            onClick={e => { if (canSit && (e.detail === 0 || (e.nativeEvent as PointerEvent).pointerType === 'mouse')) onToggleSit(); }}
            className={`mobile-action-button hud-surface min-w-14 min-h-11 px-2 rounded-xl text-xs font-semibold ${
              isSitting ? 'text-emerald-100 bg-emerald-500/30 border-emerald-400/50' : canSit ? 'text-emerald-300' : 'text-slate-500 opacity-50'
            }`}>
            {isSitting ? 'Встати' : 'Сісти'}
          </button>
          <button type="button"
            onPointerDown={e => { if (e.pointerType !== 'mouse') { e.preventDefault(); e.stopPropagation(); onThrowBall(); } }}
            onClick={e => { if (e.detail === 0 || (e.nativeEvent as PointerEvent).pointerType === 'mouse') onThrowBall(); }}
            className="mobile-action-button hud-surface min-w-14 min-h-11 px-2 rounded-xl text-xs font-semibold text-amber-300">М&apos;яч</button>
          <button type="button"
            onPointerDown={e => { if (e.pointerType !== 'mouse') { e.preventDefault(); e.stopPropagation(); onToggleRagdoll(); } }}
            onClick={e => { if (e.detail === 0 || (e.nativeEvent as PointerEvent).pointerType === 'mouse') onToggleRagdoll(); }}
            className={`mobile-action-button hud-surface min-w-14 min-h-11 px-2 rounded-xl text-xs font-semibold ${ragdollActive ? 'text-rose-200 bg-rose-500/25' : 'text-rose-300'}`}>
            {ragdollActive ? 'Встати' : 'Регдол'}
          </button>
        </div>
      </div>

      {/* Unified Collapsible Bottom Dock */}
      <div className="fixed bottom-3 md:bottom-5 left-0 right-0 z-30 flex flex-col items-center pointer-events-none px-3">
        {/* Expandable Settings & Teleports Drawer */}
        {settingsOpen && !dockCollapsed && (
          <div className="pointer-events-auto mb-2 w-[min(360px,calc(100vw-24px))] md:w-[560px] hud-surface rounded-xl p-3 md:p-3.5 shadow-2xl thin-scroll max-h-[68vh] overflow-y-auto">
            <div className="flex items-center justify-between pb-2 mb-2.5 border-b border-slate-700/60">
              <span className="text-xs font-semibold text-slate-200">
                Параметри біомеханіки та оптимізації
              </span>
              <button
                type="button"
                onClick={() => setSettingsOpen(false)}
                aria-label="Закрити налаштування"
                className="text-xs text-slate-400 hover:text-slate-100 px-2 py-1 rounded"
              >
                Закрити
              </button>
            </div>

            {/* Mobile Teleports inside drawer as well */}
            <div className="md:hidden mb-2.5 pb-2.5 border-b border-slate-700/60">
              <div className="text-[11px] font-medium text-slate-400 mb-1.5">Тестові зони</div>
              <div className="flex flex-wrap gap-1.5">
                {TELEPORT_LIST.map((tp) => (
                  <button
                    key={tp.id}
                    type="button"
                    onClick={() => handleTeleport(tp.id)}
                    className={`px-2 py-1 rounded-lg text-xs font-medium whitespace-nowrap transition ${
                      activeTeleport === tp.id
                        ? 'bg-sky-500/25 text-sky-200 border border-sky-400/40'
                        : 'bg-slate-800/80 text-slate-300 border border-slate-700/70'
                    }`}
                  >
                    {tp.label}
                  </button>
                ))}
              </div>
            </div>

            <div className="mb-3 pb-3 border-b border-slate-700/60">
              <div className="flex items-center justify-between gap-2 mb-2">
                <span className="text-xs font-semibold text-slate-300">Пресети біомеханіки</span>
                <span className="text-[10px] text-slate-400">Зберігається автоматично</span>
              </div>
              <div className="flex flex-wrap gap-1.5">
                {BIOMECH_PRESETS.map((preset) => {
                  const active = matchesPreset(params, preset);
                  return (
                    <button
                      key={preset.id}
                      type="button"
                      title={preset.description}
                      onClick={() => onUpdateParams(preset.patch)}
                      className={`px-2.5 py-1 rounded-lg border text-xs font-medium transition whitespace-nowrap ${
                        active
                          ? 'bg-sky-500/25 border-sky-400/40 text-sky-200'
                          : 'bg-slate-800/80 border-slate-700 text-slate-300 hover:bg-slate-700/70'
                      }`}
                    >
                      {preset.label}
                    </button>
                  );
                })}
              </div>
            </div>

            <div className="mb-3 pb-3 border-b border-slate-700/60">
              <div className="text-xs font-semibold text-slate-300 mb-2">Пропорції персонажа</div>
              <div className="grid grid-cols-1 md:grid-cols-2 gap-3">
                {([
                  ['characterHeight', 'Зріст', 1.4, 2.2, 0.01, 1.8],
                  ['legRatio', 'Довжина ніг', 0.8, 1.2, 0.01, 1],
                  ['armRatio', 'Довжина рук', 0.75, 1.25, 0.01, 1],
                ] as const).map(([key, label, min, max, step, fallback]) => (
                  <label key={key} className="block text-xs">
                    <div className="flex justify-between mb-1">
                      <span className="text-slate-300">{label}</span>
                      <span className="text-sky-300 font-mono-tabular">{Math.round((params[key] ?? fallback) * 100)}{key === 'characterHeight' ? ' см' : '%'}</span>
                    </div>
                    <input type="range" min={min} max={max} step={step} value={params[key] ?? fallback}
                      onChange={(e) => onUpdateParams({ [key]: Number(e.target.value) })}
                      className="w-full h-1.5 bg-slate-700 rounded-lg cursor-pointer" />
                  </label>
                ))}
                <button type="button" onClick={() => onUpdateParams({characterHeight: 1.8, legRatio: 1, armRatio: 1})}
                  className="text-xs text-slate-300 border border-slate-700 rounded-lg px-2 py-1">Скинути пропорції</button>
              </div>
            </div>

            <div className="grid grid-cols-1 md:grid-cols-2 gap-2.5 md:gap-3 text-xs">
              <label className="block">
                <div className="flex justify-between mb-1">
                  <span className="text-slate-300">Швидкість ходьби</span>
                  <span className="text-sky-300 font-mono-tabular">{params.walkSpeed.toFixed(1)} м/с</span>
                </div>
                <input
                  type="range"
                  min="1.5"
                  max="6.5"
                  step="0.1"
                  value={params.walkSpeed}
                  onChange={(e) => onUpdateParams({ walkSpeed: parseFloat(e.target.value) })}
                  className="w-full h-1.5 bg-slate-700 rounded-lg cursor-pointer"
                />
              </label>

              <label className="block">
                <div className="flex justify-between mb-1">
                  <span className="text-slate-300">Висота кроку</span>
                  <span className="text-sky-300 font-mono-tabular">{params.stepHeight.toFixed(2)} м</span>
                </div>
                <input
                  type="range"
                  min="0.12"
                  max="0.50"
                  step="0.02"
                  value={params.stepHeight}
                  onChange={(e) => onUpdateParams({ stepHeight: parseFloat(e.target.value) })}
                  className="w-full h-1.5 bg-slate-700 rounded-lg cursor-pointer"
                />
              </label>

              <label className="block">
                <div className="flex justify-between mb-1">
                  <span className="text-slate-300">Жорсткість балансу</span>
                  <span className="text-sky-300 font-mono-tabular">{Math.round(params.stiffness * 100)}%</span>
                </div>
                <input
                  type="range"
                  min="0.25"
                  max="1.50"
                  step="0.05"
                  value={params.stiffness}
                  onChange={(e) => onUpdateParams({ stiffness: parseFloat(e.target.value) })}
                  className="w-full h-1.5 bg-slate-700 rounded-lg cursor-pointer"
                />
              </label>

              <label className="block">
                <div className="flex justify-between mb-1">
                  <span className="text-slate-300">Гравітація</span>
                  <span className="text-sky-300 font-mono-tabular">{params.gravity.toFixed(1)} м/с²</span>
                </div>
                <input
                  type="range"
                  min="6"
                  max="28"
                  step="0.5"
                  value={params.gravity}
                  onChange={(e) => onUpdateParams({ gravity: parseFloat(e.target.value) })}
                  className="w-full h-1.5 bg-slate-700 rounded-lg cursor-pointer"
                />
              </label>

              <div className="block md:col-span-2">
                <div className="flex items-center justify-between gap-2 mb-1">
                  <div className="flex items-center gap-1.5 flex-wrap">
                    <label htmlFor="dynamic-run-lean-slider" className="text-slate-300 cursor-pointer">
                      Нахил корпусу (динамічний біг)
                    </label>
                    {runStyle !== 'dynamic' && (
                      <button
                        type="button"
                        onClick={() => onUpdateParams({ runStyle: 'dynamic' })}
                        className="text-[11px] text-indigo-300 hover:text-indigo-200 underline underline-offset-2"
                      >
                        увімкнути режим
                      </button>
                    )}
                  </div>
                  <div className="flex items-center gap-2 shrink-0">
                    {dynamicRunLean !== 47 && (
                      <button
                        type="button"
                        onClick={() => onUpdateParams({ dynamicRunLean: 47 })}
                        className="text-[11px] text-slate-400 hover:text-slate-200"
                      >
                        скинути
                      </button>
                    )}
                    <span className="text-sky-300 font-mono-tabular">{Math.round(dynamicRunLean)}°</span>
                  </div>
                </div>
                <input
                  id="dynamic-run-lean-slider"
                  type="range"
                  min="0"
                  max="65"
                  step="1"
                  value={dynamicRunLean}
                  onChange={(e) => onUpdateParams({ dynamicRunLean: parseFloat(e.target.value) })}
                  className="w-full h-1.5 bg-slate-700 rounded-lg cursor-pointer"
                />
              </div>
            </div>

            <div className="mt-3 pt-3 border-t border-slate-700/60 flex flex-wrap items-center justify-between gap-2 text-xs">
              <div className="flex flex-wrap items-center gap-2">
                <button
                  type="button"
                  onClick={() => onUpdateParams({ ikFootLock: !params.ikFootLock })}
                  className={`px-2.5 py-1.5 rounded-lg border font-medium transition whitespace-nowrap ${
                    params.ikFootLock
                      ? 'bg-sky-500/20 border-sky-400/40 text-sky-200'
                      : 'bg-slate-800/80 border-slate-700 text-slate-300'
                  }`}
                >
                  IK-фіксація: {params.ikFootLock ? 'Увімк' : 'Вимк'}
                </button>
                <button
                  type="button"
                  onClick={() => onUpdateParams({ showIkDebug: !params.showIkDebug })}
                  className={`px-2.5 py-1.5 rounded-lg border font-medium transition whitespace-nowrap ${
                    params.showIkDebug
                      ? 'bg-amber-500/20 border-amber-400/40 text-amber-200'
                      : 'bg-slate-800/80 border-slate-700 text-slate-300'
                  }`}
                >
                  IK-маркери
                </button>
                <button
                  type="button"
                  onClick={() => onUpdateParams({ sweeperEnabled: !params.sweeperEnabled })}
                  className={`px-2.5 py-1.5 rounded-lg border font-medium transition whitespace-nowrap ${
                    params.sweeperEnabled
                      ? 'bg-rose-500/20 border-rose-400/40 text-rose-200'
                      : 'bg-slate-800/80 border-slate-700 text-slate-300'
                  }`}
                >
                  Вертушка: {params.sweeperEnabled ? 'Увімк' : 'Вимк'}
                </button>
                <button
                  type="button"
                  onClick={toggleRunStyle}
                  className={`px-2.5 py-1.5 rounded-lg border font-medium transition whitespace-nowrap ${
                    runStyle === 'dynamic'
                      ? 'bg-indigo-500/25 border-indigo-400/40 text-indigo-200'
                      : 'bg-slate-800/80 border-slate-700 text-slate-300'
                  }`}
                >
                  Біг: {runStyle === 'dynamic' ? 'Динамічний' : 'Спортивний'}
                </button>
              </div>

              <div className="flex items-center gap-1.5">
                <span className="text-slate-400">Графіка:</span>
                {(['auto', 'high', 'mobile'] as QualityPreset[]).map((q) => (
                  <button
                    key={q}
                    type="button"
                    onClick={() => onUpdateParams({ quality: q })}
                    className={`px-2 py-1 rounded-md border text-[11px] font-medium transition whitespace-nowrap ${
                      params.quality === q
                        ? 'bg-sky-500/25 border-sky-400/40 text-sky-200'
                        : 'bg-slate-800 border-slate-700 text-slate-300'
                    }`}
                  >
                    {q === 'auto' ? 'Авто' : q === 'high' ? 'ПК' : 'Смартфон'}
                  </button>
                ))}
              </div>
            </div>

            <div className="mt-3 pt-3 border-t border-slate-700/60">
              <div className="text-xs text-slate-400 mb-2">Експериментальна біомеханіка (вимкнено за замовчуванням)</div>
              <div className="flex flex-wrap gap-2">
                {([
                  ['advancedBodyIK', 'Full Body IK'],
                  ['dynamicWeightTransfer', 'Перенесення ваги'],
                  ['recoverySteps', 'Кроки балансу'],
                  ['proceduralLookAt', 'Погляд'],
                  ['secondaryMotion', 'Інерція рухів'],
                  ['animationLod', 'Animation LOD'],
                ] as const).map(([key, label]) => (
                  <button key={key} type="button" aria-pressed={!!params[key]}
                    onClick={() => onUpdateParams({ [key]: !params[key] })}
                    className={`px-2 py-1.5 rounded-lg border text-xs ${params[key] ? 'bg-sky-500/25 border-sky-400/40 text-sky-200' : 'bg-slate-800 border-slate-700 text-slate-300'}`}>
                    {label}
                  </button>
                ))}
              </div>
            </div>

            <div className="mt-3 pt-2.5 border-t border-slate-700/60 flex flex-wrap items-center justify-between gap-2 text-[11px] text-slate-400">
              <span>WASD / Стрілки — рух · Shift — біг · C — нахилитись · E — підняти куб · G — тягнути · V — сісти/встати · Пробіл — стрибок · R — регдол · F — м&apos;яч</span>
              <div className="flex items-center gap-1.5">
                <button
                  type="button"
                  onClick={() => onUpdateParams({ soundEnabled: !params.soundEnabled })}
                  className="md:hidden inline-flex items-center gap-1 px-2.5 py-1 rounded-lg bg-slate-800 hover:bg-slate-700 text-slate-200 border border-slate-700 transition whitespace-nowrap"
                >
                  {params.soundEnabled ? <Volume2 className="w-3.5 h-3.5" /> : <VolumeX className="w-3.5 h-3.5 text-slate-400" />}
                  {params.soundEnabled ? 'Звук: Увімк' : 'Звук: Вимк'}
                </button>
                <button
                  type="button"
                  onClick={onResetProps}
                  className="inline-flex items-center gap-1 px-2.5 py-1 rounded-lg bg-slate-800 hover:bg-slate-700 text-slate-200 border border-slate-700 transition whitespace-nowrap"
                >
                  <RotateCcw className="w-3.5 h-3.5" />
                  Скинути об&apos;єкти
                </button>
              </div>
            </div>
          </div>
        )}

        {/* Collapse/Expand Handle */}
        <button
          type="button"
          onClick={() => setDockCollapsed((c) => !c)}
          aria-expanded={!dockCollapsed}
          aria-label={dockCollapsed ? 'Показати панель керування' : 'Згорнути панель керування'}
          className="pointer-events-auto hud-surface mb-1 px-3 py-1 rounded-t-lg rounded-b-md text-[11px] font-medium text-slate-300 hover:text-white inline-flex items-center gap-1 whitespace-nowrap"
        >
          {dockCollapsed ? (
            <>
              <ChevronUp className="w-3.5 h-3.5" />
              Панель
            </>
          ) : (
            <>
              <ChevronDown className="w-3.5 h-3.5" />
              Згорнути
            </>
          )}
        </button>

        {/* Main Dock Row */}
        {!dockCollapsed && (
          <div className="pointer-events-auto hud-surface rounded-xl p-1 md:p-1.5 shadow-xl flex items-center gap-1 overflow-x-auto md:overflow-visible md:flex-wrap md:justify-center max-w-[132px] sm:max-w-[calc(100vw-240px)] md:max-w-[calc(100vw-236px)]">
            {/* Desktop Teleport Strip */}
            <div className="hidden md:flex flex-wrap items-center justify-center gap-0.5 pr-1.5 border-r border-slate-700/60">
              {TELEPORT_LIST.map((tp) => (
                <button
                  key={tp.id}
                  type="button"
                  onClick={() => handleTeleport(tp.id)}
                  className={`px-1.5 py-1.5 rounded-lg text-xs font-medium whitespace-nowrap shrink-0 transition ${
                    activeTeleport === tp.id
                      ? 'bg-sky-500/25 text-sky-200 border border-sky-400/40'
                      : 'text-slate-300 hover:bg-slate-800 hover:text-white border border-transparent'
                  }`}
                >
                  {tp.label}
                </button>
              ))}
            </div>

            {/* Desktop Action Buttons */}
            <div className="hidden md:flex items-center gap-1 pr-1.5 border-r border-slate-700/60">
              <button
                type="button"
                disabled={!canToggleCarry}
                aria-pressed={carriedMassKg !== undefined}
                onClick={onToggleCarry}
                title={
                  canToggleCarry
                    ? 'Взяти або покласти куб (E)'
                    : nearbyCrateMassKg !== undefined
                      ? 'Куб до пліч — штовхайте вперед або тягніть (G)'
                      : 'Підійдіть до куба, щоб підняти (E)'
                }
                className={`px-2 py-1.5 rounded-lg border text-xs font-semibold whitespace-nowrap shrink-0 transition ${
                  carriedMassKg !== undefined
                    ? 'bg-amber-500/30 text-amber-100 border-amber-400/50'
                    : canCarryNearby
                      ? 'bg-amber-500/15 hover:bg-amber-500/25 text-amber-200 border-amber-400/40'
                      : 'bg-slate-800/70 text-slate-500 border-slate-700/60 cursor-not-allowed'
                }`}
              >
                {carryDesktopLabel}
              </button>
              <button
                type="button"
                disabled={!canTogglePull}
                aria-pressed={pullingMassKg !== undefined}
                onClick={onTogglePull}
                title={canTogglePull ? 'Тягнути або відпустити куб (G)' : 'Підійдіть до куба, щоб тягнути (G)'}
                className={`px-2 py-1.5 rounded-lg border text-xs font-semibold whitespace-nowrap shrink-0 transition ${
                  pullingMassKg !== undefined
                    ? 'bg-sky-500/30 text-sky-100 border-sky-400/50'
                    : nearbyCrateMassKg !== undefined
                      ? 'bg-sky-500/15 hover:bg-sky-500/25 text-sky-200 border-sky-400/40'
                      : 'bg-slate-800/70 text-slate-500 border-slate-700/60 cursor-not-allowed'
                }`}
              >
                {pullingMassKg !== undefined ? 'Відпустити (G)' : 'Тягнути (G)'}
              </button>
              <button
                type="button"
                disabled={!canSit}
                aria-pressed={isSitting}
                onClick={onToggleSit}
                title={canSit ? 'Сісти або встати (V)' : 'Підійдіть до лави, щоб сісти (V)'}
                className={`px-2 py-1.5 rounded-lg border text-xs font-semibold whitespace-nowrap shrink-0 transition ${
                  isSitting
                    ? 'bg-emerald-500/30 text-emerald-100 border-emerald-400/50'
                    : canSit
                      ? 'bg-emerald-500/15 hover:bg-emerald-500/25 text-emerald-200 border-emerald-400/40'
                      : 'bg-slate-800/70 text-slate-500 border-slate-700/60 cursor-not-allowed'
                }`}
              >
                {isSitting ? 'Встати (V)' : 'Сісти (V)'}
              </button>
              <button
                type="button"
                disabled={jumpBlocked}
                onClick={onJump}
                title={jumpBlocked ? 'Вантаж заважкий для стрибка' : 'Стрибок (Пробіл)'}
                className={`px-2 py-1.5 rounded-lg border text-xs font-semibold whitespace-nowrap shrink-0 transition ${
                  jumpBlocked
                    ? 'bg-slate-800/70 text-slate-500 border-slate-700/60 cursor-not-allowed'
                    : 'bg-emerald-500/15 hover:bg-emerald-500/25 text-emerald-300 border-emerald-400/30'
                }`}
              >
                Стрибок
              </button>
              <button
                type="button"
                aria-pressed={crouchActive}
                onClick={onToggleCrouch}
                className={`px-2 py-1.5 rounded-lg border text-xs font-semibold whitespace-nowrap shrink-0 transition ${
                  crouchActive
                    ? 'bg-cyan-500/30 text-cyan-100 border-cyan-400/50'
                    : 'bg-cyan-500/15 hover:bg-cyan-500/25 text-cyan-300 border-cyan-400/30'
                }`}
              >
                Нахил (C)
              </button>
              <button
                type="button"
                aria-pressed={runStyle === 'dynamic'}
                onClick={toggleRunStyle}
                className={`px-2 py-1.5 rounded-lg border text-xs font-semibold whitespace-nowrap shrink-0 transition ${
                  runStyle === 'dynamic'
                    ? 'bg-indigo-500/30 text-indigo-100 border-indigo-400/50'
                    : 'bg-indigo-500/15 hover:bg-indigo-500/25 text-indigo-300 border-indigo-400/30'
                }`}
              >
                Біг: {runStyle === 'dynamic' ? 'Динамічний' : 'Спортивний'}
              </button>
              <button
                type="button"
                onClick={onToggleRagdoll}
                className={`px-2 py-1.5 rounded-lg border text-xs font-semibold whitespace-nowrap shrink-0 transition ${
                  ragdollActive
                    ? 'bg-rose-500/30 text-rose-100 border-rose-400/50'
                    : 'bg-rose-500/15 hover:bg-rose-500/25 text-rose-300 border-rose-400/30'
                }`}
              >
                {ragdollActive ? 'Встати (R)' : 'Регдол (R)'}
              </button>
              <button
                type="button"
                onClick={onThrowBall}
                className="px-2 py-1.5 rounded-lg bg-amber-500/15 hover:bg-amber-500/25 text-amber-300 border border-amber-400/30 text-xs font-semibold whitespace-nowrap shrink-0 transition"
              >
                М&apos;яч (F)
              </button>
            </div>

            {/* Settings & Sound */}
            <div className="flex items-center gap-1 shrink-0">
              <button
                type="button"
                onClick={() => setSettingsOpen((o) => !o)}
                aria-expanded={settingsOpen}
                className={`inline-flex items-center gap-1.5 px-2 py-1.5 rounded-lg text-xs font-medium whitespace-nowrap shrink-0 transition ${
                  settingsOpen
                    ? 'bg-sky-500/25 text-sky-200 border border-sky-400/40'
                    : 'text-slate-200 hover:bg-slate-800 border border-transparent'
                }`}
              >
                <SlidersHorizontal className="w-3.5 h-3.5" />
                <span className="md:hidden">Меню</span>
                <span className="hidden md:inline">Налаштування</span>
              </button>

              <button
                type="button"
                onClick={() => onUpdateParams({ soundEnabled: !params.soundEnabled })}
                aria-label={params.soundEnabled ? 'Вимкнути звук' : 'Увімкнути звук'}
                className="hidden md:inline-flex p-1.5 rounded-lg text-slate-300 hover:bg-slate-800 hover:text-white transition shrink-0"
              >
                {params.soundEnabled ? <Volume2 className="w-4 h-4" /> : <VolumeX className="w-4 h-4 text-slate-500" />}
              </button>
            </div>
          </div>
        )}
      </div>
    </>
  );
}
