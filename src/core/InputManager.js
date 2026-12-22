/**
 * Unified input handler for keyboard movement, jump buffering,
 * camera orbit/zoom, and extensible action callbacks.
 */
export class InputManager {
  constructor(domElement) {
    this.domElement = domElement;
    this.keys = new Set();

    // Pointer orbit & zoom deltas (consumed by FollowCamera each frame)
    this.orbitDeltaX = 0;
    this.orbitDeltaY = 0;
    this.zoomDelta = 0;
    this.isDragging = false;
    this._activePointerId = null;
    this._lastPointerX = 0;
    this._lastPointerY = 0;

    // One-shot jump & slide triggers (consumed inside fixed simulation step)
    this._jumpPressed = false;
    this._slidePressed = false;

    // One-shot callbacks for toggle/reset actions
    this._listeners = new Map();

    this._bindEvents();
  }

  on(action, callback) {
    if (!this._listeners.has(action)) {
      this._listeners.set(action, []);
    }
    this._listeners.get(action).push(callback);
  }

  _emit(action) {
    const list = this._listeners.get(action);
    if (!list) return;
    for (const cb of list) cb();
  }

  /**
   * Returns normalized desired movement vector in camera XZ plane:
   * x = right (+1) / left (-1), z = forward (+1) / backward (-1).
   */
  getMoveInput() {
    let x = 0;
    let z = 0;

    if (this.keys.has('KeyD') || this.keys.has('ArrowRight')) x += 1;
    if (this.keys.has('KeyA') || this.keys.has('ArrowLeft')) x -= 1;
    if (this.keys.has('KeyW') || this.keys.has('ArrowUp')) z += 1;
    if (this.keys.has('KeyS') || this.keys.has('ArrowDown')) z -= 1;

    const len = Math.hypot(x, z);
    if (len > 1) {
      x /= len;
      z /= len;
    }

    return { x, z, magnitude: Math.min(1, len) };
  }

  isSprintHeld() {
    return (
      this.keys.has('ShiftLeft') ||
      this.keys.has('ShiftRight') ||
      this.keys.has('KeyE')
    );
  }

  isWalkHeld() {
    return (
      this.keys.has('AltLeft') ||
      this.keys.has('AltRight')
    );
  }

  isJumpHeld() {
    return this.keys.has('Space');
  }

  consumeJumpPressed() {
    const v = this._jumpPressed;
    this._jumpPressed = false;
    return v;
  }

  consumeSlidePressed() {
    const v = this._slidePressed;
    this._slidePressed = false;
    return v;
  }

  consumeCameraDeltas() {
    const deltas = {
      orbitX: this.orbitDeltaX,
      orbitY: this.orbitDeltaY,
      zoom: this.zoomDelta,
    };
    this.orbitDeltaX = 0;
    this.orbitDeltaY = 0;
    this.zoomDelta = 0;
    return deltas;
  }

  _bindEvents() {
    this._onKeyDown = (e) => {
      const tag = e.target?.tagName;
      if (tag === 'INPUT' || tag === 'TEXTAREA' || tag === 'SELECT') return;

      const wasDown = this.keys.has(e.code);
      this.keys.add(e.code);

      if (
        e.code === 'ArrowUp' ||
        e.code === 'ArrowDown' ||
        e.code === 'ArrowLeft' ||
        e.code === 'ArrowRight' ||
        e.code === 'Space'
      ) {
        e.preventDefault();
      }

      if (!wasDown) {
        if (e.code === 'Space') this._jumpPressed = true;
        if (e.code === 'KeyC' || e.code === 'ControlLeft') this._slidePressed = true;
        if (e.code === 'KeyR') this._emit('reset');
        if (e.code === 'KeyP') this._emit('togglePause');
        if (e.code === 'Period') this._emit('stepFrame');
      }
    };

    this._onKeyUp = (e) => {
      this.keys.delete(e.code);
    };

    this._onBlur = () => {
      this.keys.clear();
      this._jumpPressed = false;
      this._slidePressed = false;
      this.isDragging = false;
      this._activePointerId = null;
    };

    this._onPointerDown = (e) => {
      if (e.button !== 0 && e.button !== 2) return;
      this.isDragging = true;
      this._activePointerId = e.pointerId;
      this._lastPointerX = e.clientX;
      this._lastPointerY = e.clientY;
      this.domElement.setPointerCapture?.(e.pointerId);
    };

    this._onPointerMove = (e) => {
      if (!this.isDragging || e.pointerId !== this._activePointerId) return;
      const rawDx = e.clientX - this._lastPointerX;
      const rawDy = e.clientY - this._lastPointerY;
      this._lastPointerX = e.clientX;
      this._lastPointerY = e.clientY;

      const dx = Math.max(-200, Math.min(200, rawDx));
      const dy = Math.max(-200, Math.min(200, rawDy));
      this.orbitDeltaX += dx;
      this.orbitDeltaY += dy;
    };

    this._onPointerUp = (e) => {
      if (e.pointerId === this._activePointerId) {
        this.isDragging = false;
        this._activePointerId = null;
        this.domElement.releasePointerCapture?.(e.pointerId);
      }
    };

    this._onWheel = (e) => {
      e.preventDefault();
      this.zoomDelta += e.deltaY * 0.0012;
    };

    this._onContextMenu = (e) => e.preventDefault();

    window.addEventListener('keydown', this._onKeyDown, { passive: false });
    window.addEventListener('keyup', this._onKeyUp);
    window.addEventListener('blur', this._onBlur);

    this.domElement.addEventListener('pointerdown', this._onPointerDown);
    window.addEventListener('pointermove', this._onPointerMove);
    window.addEventListener('pointerup', this._onPointerUp);
    window.addEventListener('pointercancel', this._onPointerUp);
    this.domElement.addEventListener('wheel', this._onWheel, { passive: false });
    this.domElement.addEventListener('contextmenu', this._onContextMenu);
  }

  dispose() {
    window.removeEventListener('keydown', this._onKeyDown);
    window.removeEventListener('keyup', this._onKeyUp);
    window.removeEventListener('blur', this._onBlur);
    this.domElement.removeEventListener('pointerdown', this._onPointerDown);
    window.removeEventListener('pointermove', this._onPointerMove);
    window.removeEventListener('pointerup', this._onPointerUp);
    window.removeEventListener('pointercancel', this._onPointerUp);
    this.domElement.removeEventListener('wheel', this._onWheel);
    this.domElement.removeEventListener('contextmenu', this._onContextMenu);
  }
}
