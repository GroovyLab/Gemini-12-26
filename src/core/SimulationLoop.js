/**
 * Fixed-timestep simulation loop with clamped delta time and time-scale support.
 * Ensures kinematics and spring solvers behave identically at 60Hz, 120Hz, 144Hz,
 * or during slow-motion inspection and frame-by-frame stepping.
 */
export class SimulationLoop {
  constructor({ fixedDt = 1 / 120, maxFrameDt = 0.05, onStep, onRender }) {
    this.fixedDt = fixedDt;
    this.maxFrameDt = maxFrameDt;
    this.onStep = onStep;
    this.onRender = onRender;

    this.timeScale = 1.0;
    this.paused = false;
    this.elapsedSimTime = 0;

    this._rafId = 0;
    this._lastNow = 0;
    this._accumulator = 0;
    this._running = false;
    this._tickBound = this._tick.bind(this);
  }

  start() {
    if (this._running) return;
    this._running = true;
    this._lastNow = performance.now();
    this._rafId = requestAnimationFrame(this._tickBound);
  }

  stop() {
    this._running = false;
    if (this._rafId) {
      cancelAnimationFrame(this._rafId);
      this._rafId = 0;
    }
  }

  setPaused(paused) {
    this.paused = paused;
  }

  setTimeScale(scale) {
    this.timeScale = Math.max(0.02, Math.min(2.0, scale));
  }

  /**
   * Advances simulation by a single fixed visual step (useful while paused).
   */
  stepSingleFrame(duration = 1 / 60) {
    const steps = Math.max(1, Math.round(duration / this.fixedDt));
    for (let i = 0; i < steps; i++) {
      this.elapsedSimTime += this.fixedDt;
      this.onStep(this.fixedDt, this.elapsedSimTime);
    }
    this.onRender(duration, 1.0);
  }

  _tick(now) {
    if (!this._running) return;
    this._rafId = requestAnimationFrame(this._tickBound);

    const rawDt = Math.min(this.maxFrameDt, Math.max(0, (now - this._lastNow) * 0.001));
    this._lastNow = now;

    if (!this.paused) {
      const scaledDt = rawDt * this.timeScale;
      this._accumulator += scaledDt;

      // Guard against runaway accumulation during long tab stalls
      const maxAccum = this.fixedDt * 12;
      if (this._accumulator > maxAccum) {
        this._accumulator = maxAccum;
      }

      while (this._accumulator >= this.fixedDt) {
        this.elapsedSimTime += this.fixedDt;
        this.onStep(this.fixedDt, this.elapsedSimTime);
        this._accumulator -= this.fixedDt;
      }
    }

    const alpha = this._accumulator / this.fixedDt;
    this.onRender(rawDt, alpha);
  }
}
