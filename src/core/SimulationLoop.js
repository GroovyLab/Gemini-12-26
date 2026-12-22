import * as THREE from 'three';

/**
 * Fixed-timestep simulation loop using THREE.Timer + renderer.setAnimationLoop:
 * - Default fixedDt = 1/60s, maxFrameDt = 1/30s (prevents spiral of death on stalls)
 * - timer.connect(document) automatically skips huge deltas when returning from background tabs
 * - Supports render interpolation alpha = accumulator / fixedDt for silky 120/144Hz output
 */
export class SimulationLoop {
  constructor({ renderer = null, fixedDt = 1 / 60, maxFrameDt = 1 / 30, onStep, onRender }) {
    this.renderer = renderer;
    this.fixedDt = fixedDt;
    this.maxFrameDt = maxFrameDt;
    this.onStep = onStep;
    this.onRender = onRender;

    this.timeScale = 1.0;
    this.paused = false;
    this.elapsedSimTime = 0;

    this.timer = typeof THREE.Timer === 'function' ? new THREE.Timer() : null;
    if (this.timer && typeof document !== 'undefined') {
      this.timer.connect(document);
    }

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
    if (this.timer) this.timer.reset();
    if (this.renderer && typeof this.renderer.setAnimationLoop === 'function') {
      this.renderer.setAnimationLoop(this._tickBound);
    } else {
      this._rafId = requestAnimationFrame(this._tickBound);
    }
  }

  stop() {
    this._running = false;
    if (this.renderer && typeof this.renderer.setAnimationLoop === 'function') {
      this.renderer.setAnimationLoop(null);
    }
    if (this._rafId) {
      cancelAnimationFrame(this._rafId);
      this._rafId = 0;
    }
  }

  dispose() {
    this.stop();
    if (this.timer && typeof this.timer.dispose === 'function') {
      this.timer.dispose();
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

  _tick(timestamp) {
    if (!this._running) return;
    if (!this.renderer || typeof this.renderer.setAnimationLoop !== 'function') {
      this._rafId = requestAnimationFrame(this._tickBound);
    }

    let rawDt;
    if (this.timer) {
      this.timer.update(timestamp);
      rawDt = Math.min(this.maxFrameDt, Math.max(0, this.timer.getDelta()));
    } else {
      const now = timestamp ?? performance.now();
      rawDt = Math.min(this.maxFrameDt, Math.max(0, (now - this._lastNow) * 0.001));
      this._lastNow = now;
    }

    if (!this.paused) {
      const scaledDt = rawDt * this.timeScale;
      this._accumulator += scaledDt;

      // Guard against runaway accumulation during long stalls
      const maxAccum = this.fixedDt * 8;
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
