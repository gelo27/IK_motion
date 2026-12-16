import { MathUtils } from 'three';

type Phase = 'start_move' | 'stop' | 'hard_stop' | 'turn_in_place';

/** Short, grounded actions. The same clock drives root motion and foot contacts. */
export class GroundTransitions {
  state: Phase | null = null;
  entered = false;
  yawDelta = 0;
  footYawLead = 0;
  speedScale = 1;
  shift = 0;
  brake = 0;
  step = 0;
  swingSide = 0;
  swingT = 0;
  firstSide = -1;
  private elapsed = 0;
  private pressed = false;
  private turnAngle = 0;
  private count = 0;
  private stepTime = 0;

  reset(pressed = false) {
    this.state = null;
    this.entered = false;
    this.pressed = pressed;
    this.elapsed = this.shift = this.brake = this.swingSide = this.footYawLead = this.yawDelta = 0;
    this.step = this.swingT = 0;
    this.speedScale = 1;
  }

  private begin(state: Phase, side: number, count = 0, stepTime = 0) {
    this.reset(this.pressed);
    this.state = state;
    this.entered = true;
    this.firstSide = side;
    this.count = count;
    this.stepTime = stepTime;
  }

  update(dt: number, allowed: boolean, input: number, angle: number, speed: number,
         running: boolean, leadSide: number) {
    this.entered = false;
    let wasPressed = this.pressed;
    this.pressed = input > (wasPressed ? 0.08 : 0.12);
    if (!allowed) return this.reset(this.pressed);

    if (this.state === 'turn_in_place' && this.elapsed >= this.count * this.stepTime) {
      this.reset(input > 0.12);
      if (!this.pressed) return;
      wasPressed = false;
    } else if (this.state === 'turn_in_place') {
      // Finish a tapped turn, even when the stick has already returned to neutral.
      return this.advanceSteps(dt);
    }

    if (this.pressed && !this.state && !wasPressed && speed < 0.35) {
      if (Math.abs(angle) >= Math.PI / 3) {
        const steps = Math.ceil(Math.abs(angle) / (Math.PI / 3)) + 1;
        this.begin('turn_in_place', Math.sign(angle), steps, 0.145);
        this.turnAngle = angle;
      } else {
        this.begin('start_move', leadSide);
      }
    } else if (!this.pressed && wasPressed) {
      if (speed > 0.28) {
        const hard = running && speed > 2.5;
        this.begin(hard ? 'hard_stop' : 'stop', leadSide, 2, hard ? 0.16 : 0.18);
      } else this.reset();
    } else if (this.pressed && (this.state === 'stop' || this.state === 'hard_stop')) {
      this.reset(true);
    }

    if (this.state === 'start_move') {
      this.elapsed += dt;
      const t = this.elapsed / 0.18;
      this.shift = -this.firstSide * Math.sin(Math.PI * Math.min(1, t));
      this.speedScale = MathUtils.smoothstep(t, 0.25, 0.88);
      if (t >= 1) this.reset(true);
    } else if (this.state) {
      if (this.elapsed >= this.count * this.stepTime) this.reset();
      else this.advanceSteps(dt);
    }
  }

  private advanceSteps(dt: number) {
    const prev = this.elapsed;
    this.elapsed += dt;
    const phase = this.elapsed / this.stepTime;
    this.step = Math.min(this.count - 1, Math.floor(phase));
    const side = this.step % 2 ? -this.firstSide : this.firstSide;
    this.swingT = MathUtils.clamp((phase - this.step) / 0.91, 0, 1);
    this.swingSide = this.swingT < 1 ? side : 0;
    this.shift = -side * Math.sin(Math.PI * this.swingT);
    this.speedScale = 0;
    if (this.state === 'turn_in_place') {
      const duration = (this.count - 1) * this.stepTime + 0.05;
      // Aim the lifted foot toward the heading at touchdown. The last pair
      // share the final heading so neither foot has to swivel after planting.
      const touchdown = this.step >= this.count - 2 ? duration : (this.step + 1) * this.stepTime;
      this.footYawLead = this.turnAngle * (MathUtils.smoothstep(touchdown, 0, duration)
        - MathUtils.smoothstep(this.elapsed, 0, duration));
      this.yawDelta = this.turnAngle * (MathUtils.smoothstep(this.elapsed, 0, duration)
        - MathUtils.smoothstep(prev, 0, duration));
    } else {
      const t = Math.min(1, phase / this.count);
      this.brake = MathUtils.smoothstep(t, 0, 0.24) * (1 - MathUtils.smoothstep(t, 0.32, 1));
    }
  }
}
