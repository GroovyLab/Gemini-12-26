/**
 * Minimal player-only HUD overlay.
 * No settings, sliders, or developer panels — just a quiet,
 * non-intrusive control legend that dims once the player starts moving.
 */
export class DevOverlay {
  constructor(rootEl) {
    this.rootEl = rootEl;
    this._dimmed = false;
    this._render();
  }

  _render() {
    this.rootEl.innerHTML = `
      <div id="player-hints" class="player-hints" aria-label="Controls">
        <span class="hint-item"><span class="kbd">WASD</span> Walk</span>
        <span class="hint-item"><span class="kbd">Shift</span> Run</span>
        <span class="hint-item"><span class="kbd">E</span> Sprint</span>
        <span class="hint-item"><span class="kbd">Drag</span> Camera</span>
        <span class="hint-item"><span class="kbd">Scroll</span> Zoom</span>
      </div>
    `;
    this.hintsEl = this.rootEl.querySelector('#player-hints');
  }

  setActiveMoving(isMoving) {
    if (isMoving && !this._dimmed) {
      this._dimmed = true;
      this.hintsEl.classList.add('is-dimmed');
    }
  }
}
