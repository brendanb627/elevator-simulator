/**
 * elevator-sim.js — a fake (simulated) implementation of the elevator motor
 * controller and door controller APIs.
 *
 * Both classes run a small physics/timing simulation:
 *   - Motor: trapezoidal velocity profile (accelerate, cruise, brake to stop
 *     exactly at the target), controlled stop, emergency stop, latched faults,
 *     maintenance mode, and the full event set.
 *   - Door: constant-speed open/close, reversal, obstruction, faults.
 *
 * Time handling (both classes accept these constructor options):
 *   timeScale  Simulated seconds per real second (default 1). Use e.g. 20 to
 *              make a 10 s trip take 0.5 s of wall-clock time.
 *   tickMs     Real milliseconds between simulation ticks (default 20).
 *   autoTick   If false, no timers are used; advance time yourself with
 *              step(dtSeconds). Handy for deterministic unit tests.
 *
 * Each class also has `sim*` methods for injecting faults/obstructions.
 * These are NOT part of the real API; they exist only for testing.
 */

const EPS_SPEED = 1e-6;
const CREEP_SPEED = 0.02; // m/s, minimum speed while finishing an approach
const FLOOR_TOLERANCE = 0.01; // m, "at a floor" if within this distance

function makeError(code, message) {
  const err = new Error(message ?? code);
  err.code = code;
  return err;
}

/** Drives a step(dt) callback from setInterval using real elapsed time. */
class Ticker {
  constructor(onTick, { tickMs = 20, timeScale = 1, autoTick = true } = {}) {
    this._onTick = onTick;
    this._tickMs = tickMs;
    this._timeScale = timeScale;
    this._auto = autoTick;
    this._handle = null;
    this._last = 0;
  }
  start() {
    if (!this._auto || this._handle) return;
    this._last = performance.now();
    this._handle = setInterval(() => {
      const now = performance.now();
      const dt = ((now - this._last) / 1000) * this._timeScale;
      this._last = now;
      this._onTick(dt);
    }, this._tickMs);
  }
  stop() {
    if (this._handle) clearInterval(this._handle);
    this._handle = null;
  }
  setTimeScale(scale) {
    this._timeScale = scale;
  }
}

// ===========================================================================
// Motor controller
// ===========================================================================

const CONTROLLER_EVENTS = ['stateChanged', 'floorPassed', 'arrived', 'faultRaised', 'emergencyStopped'];
const FAULT_CODES = ['overspeed', 'overcurrent', 'overtemperature', 'encoder_lost', 'brake_failure', 'position_drift'];

/**
 * @typedef {Object} MotorSimOptions
 * @property {number[]} [floors]                  Default [0..5].
 * @property {number} [floorSpacingMeters]        Default 3 (ignored if floorHeightsMeters given).
 * @property {Record<number, number>} [floorHeightsMeters]  Height above lowest floor.
 * @property {number} [initialFloor]              Default: lowest floor.
 * @property {number} [maxSpeedMetersPerSec]      Default 2.5.
 * @property {number} [maxAccelMetersPerSec2]     Default 1.0.
 * @property {number} [maxEmergencyDecelMetersPerSec2]  Default 3.0.
 * @property {number} [maintenanceSpeedMetersPerSec]    Default 0.3.
 * @property {number} [tickMs]
 * @property {number} [timeScale]
 * @property {boolean} [autoTick]
 */

export class SimulatedElevatorMotorController {
  /** @param {MotorSimOptions} [options] */
  constructor(options = {}) {
    const floors = [...(options.floors ?? [0, 1, 2, 3, 4, 5])].sort((a, b) => a - b);
    const spacing = options.floorSpacingMeters ?? 3;
    const heights =
      options.floorHeightsMeters ?? Object.fromEntries(floors.map((f, i) => [f, i * spacing]));

    this._cfg = Object.freeze({
      floors: Object.freeze(floors),
      floorHeightsMeters: Object.freeze({ ...heights }),
      maxSpeedMetersPerSec: options.maxSpeedMetersPerSec ?? 2.5,
      maxAccelMetersPerSec2: options.maxAccelMetersPerSec2 ?? 1.0,
      maxEmergencyDecelMetersPerSec2: options.maxEmergencyDecelMetersPerSec2 ?? 3.0,
    });
    this._maintenanceSpeed = options.maintenanceSpeedMetersPerSec ?? 0.3;
    this._minHeight = Math.min(...floors.map((f) => heights[f]));
    this._maxHeight = Math.max(...floors.map((f) => heights[f]));

    const initial = options.initialFloor ?? floors[0];
    if (!floors.includes(initial)) throw new Error(`initialFloor ${initial} is not a configured floor`);

    this._pos = heights[initial];
    this._speed = 0;
    this._mode = 'normal';
    this._faults = [];
    this._faultConditions = new Set(); // faults whose physical cause persists
    /** @type {'idle'|'moving'|'stopping'|'estop'} */
    this._drive = 'idle';
    this._move = null; // pending goToFloor
    this._targetPos = 0;
    this._moveMaxSpeed = 0;
    this._stopWaiters = [];
    this._listeners = new Map(CONTROLLER_EVENTS.map((e) => [e, new Set()]));
    this._ticker = new Ticker((dt) => this.step(dt), options);
  }

  /** Change simulated seconds per real second while running. */
  setTimeScale(scale) {
    this._ticker.setTimeScale(scale);
  }

  // ---- State ---------------------------------------------------------------

  getState() {
    return Object.freeze({
      motion: this._motion(),
      mode: this._mode,
      currentFloor: this.getCurrentFloor(),
      destinationFloor: this.getDestinationFloor(),
      positionMeters: this._pos,
      speedMetersPerSec: this._speed,
      brakeEngaged: this._drive === 'idle' || this._drive === 'estop',
      activeFaults: Object.freeze(this._faults.map((f) => Object.freeze({ ...f }))),
      timestampMs: Date.now(),
    });
  }

  getMotion() {
    return this._motion();
  }

  getDestinationFloor() {
    return this._move ? this._move.floor : null;
  }

  getCurrentFloor() {
    for (const f of this._cfg.floors) {
      if (Math.abs(this._cfg.floorHeightsMeters[f] - this._pos) <= FLOOR_TOLERANCE) return f;
    }
    return null;
  }

  getConfig() {
    return this._cfg;
  }

  // ---- Control -------------------------------------------------------------

  goToFloor(floor, options = {}) {
    if (!this._cfg.floors.includes(floor)) {
      return Promise.reject(makeError('invalid_floor', `Unknown floor ${floor}`));
    }
    if (this._mode !== 'normal' && this._mode !== 'maintenance') {
      return Promise.reject(makeError('invalid_mode', `goToFloor not accepted in mode '${this._mode}'`));
    }
    if (this._drive !== 'idle' || this._move) {
      return Promise.reject(makeError('already_moving', 'A move is already in progress'));
    }
    const { signal } = options;
    if (signal?.aborted) return Promise.reject(makeError('aborted', 'Aborted before start'));

    const targetPos = this._cfg.floorHeightsMeters[floor];
    if (Math.abs(targetPos - this._pos) <= FLOOR_TOLERANCE / 2) {
      this._pos = targetPos;
      return Promise.resolve();
    }

    let maxSpeed = Math.min(options.maxSpeedMetersPerSec ?? Infinity, this._cfg.maxSpeedMetersPerSec);
    if (this._mode === 'maintenance') maxSpeed = Math.min(maxSpeed, this._maintenanceSpeed);
    maxSpeed = Math.max(maxSpeed, CREEP_SPEED);

    return new Promise((resolve, reject) => {
      const move = { floor, resolve, reject, cleanup: () => {} };
      if (signal) {
        const onAbort = () => {
          if (this._move !== move) return;
          this._settleMove(makeError('aborted', 'goToFloor aborted'));
          this._beginControlledStop();
          this._emitState();
        };
        signal.addEventListener('abort', onAbort, { once: true });
        move.cleanup = () => signal.removeEventListener('abort', onAbort);
      }
      this._move = move;
      this._targetPos = targetPos;
      this._moveMaxSpeed = maxSpeed;
      this._startDrive('moving');
      this._emitState();
    });
  }

  stop() {
    if (this._drive === 'idle') return Promise.resolve();
    if (this._move) this._settleMove(makeError('interrupted', 'Move interrupted by stop()'));
    this._beginControlledStop();
    this._emitState();
    return this._whenStopped();
  }

  emergencyStop() {
    return this._latchEmergencyStop('command');
  }

  resetEmergencyStop() {
    if (this._mode !== 'emergency_stopped') {
      return Promise.reject(makeError('invalid_mode', 'Not in emergency_stopped mode'));
    }
    if (this._faults.length > 0) {
      return Promise.reject(makeError('invalid_mode', 'Faults remain; clearFault() first'));
    }
    if (this._drive !== 'idle') {
      return Promise.reject(makeError('invalid_mode', 'Still decelerating'));
    }
    this._mode = 'normal';
    this._emitState();
    return Promise.resolve();
  }

  clearFault() {
    if (this._faultConditions.size > 0) {
      return Promise.reject(makeError('faulted', 'A fault is still active'));
    }
    if (this._faults.length === 0) return Promise.resolve();
    this._faults = [];
    if (this._mode === 'fault') this._mode = 'normal';
    this._emitState();
    return Promise.resolve();
  }

  setMode(mode) {
    if (mode !== 'normal' && mode !== 'maintenance') {
      return Promise.reject(makeError('invalid_mode', `Cannot set mode '${mode}'`));
    }
    if (this._drive !== 'idle' || this._move) {
      return Promise.reject(makeError('invalid_mode', 'Mode can only change while stopped'));
    }
    if (this._mode === 'emergency_stopped' || this._mode === 'fault') {
      return Promise.reject(makeError('invalid_mode', `Mode '${this._mode}' is latched`));
    }
    this._mode = mode;
    this._emitState();
    return Promise.resolve();
  }

  // ---- Events --------------------------------------------------------------

  on(event, listener) {
    const set = this._listeners.get(event);
    if (!set) throw new Error(`Unknown event '${event}'`);
    set.add(listener);
    return () => set.delete(listener);
  }

  waitForMotion(motion, options = {}) {
    return new Promise((resolve, reject) => {
      if (this._motion() === motion) return resolve(this.getState());
      let timer = null;
      const off = this.on('stateChanged', (s) => {
        if (s.motion !== motion) return;
        off();
        if (timer) clearTimeout(timer);
        resolve(s);
      });
      if (options.timeoutMs != null) {
        timer = setTimeout(() => {
          off();
          reject(makeError('timeout', `Timed out waiting for motion '${motion}'`));
        }, options.timeoutMs);
      }
    });
  }

  // ---- Simulation-only helpers (not part of the real API) -----------------

  /** Raise a latched fault. The motor halts at emergency deceleration. */
  simInjectFault(code, message = `Simulated ${code}`) {
    if (!FAULT_CODES.includes(code)) throw new Error(`Unknown fault code '${code}'`);
    const fault = { code, message, timestampMs: Date.now() };
    this._faults.push(fault);
    this._faultConditions.add(code);
    if (this._move) this._settleMove(makeError('faulted', message));
    this._mode = 'fault';
    if (this._drive !== 'idle') this._drive = 'estop';
    this._emit('faultRaised', { fault: { ...fault } });
    this._emit('emergencyStopped', { reason: 'fault' });
    this._emitState();
  }

  /** The physical cause went away. The fault stays latched until clearFault(). */
  simResolveFault(code) {
    this._faultConditions.delete(code);
  }

  /** Trip the safety chain (e.g. a hoistway door opened). */
  simTripSafetyChain() {
    return this._latchEmergencyStop('safety_chain');
  }

  /** Advance the simulation by dt simulated seconds. Called by the ticker. */
  step(dt) {
    if (this._drive === 'idle' || !(dt > 0)) return;
    const cfg = this._cfg;
    const prevPos = this._pos;
    const v0 = this._speed;
    let v1;
    let newPos;
    let arrived = false;
    let stopped = false;

    if (this._drive === 'moving') {
      const remaining = this._targetPos - this._pos;
      const dir = Math.sign(remaining) || 1;
      const dist = Math.abs(remaining);
      const v = Math.abs(v0);
      const a = cfg.maxAccelMetersPerSec2;
      let vNext;
      if (dist <= (v * v) / (2 * a) + 1e-6) {
        // Braking zone: decelerate so we stop exactly on target.
        const decel = dist > 1e-9 ? (v * v) / (2 * dist) : a;
        vNext = Math.max(v - decel * dt, CREEP_SPEED);
      } else {
        vNext = Math.min(this._moveMaxSpeed, v + a * dt);
      }
      v1 = vNext * dir;
      newPos = prevPos + ((v0 + v1) / 2) * dt;
      if ((newPos - this._targetPos) * dir >= 0) {
        newPos = this._targetPos;
        v1 = 0;
        arrived = true;
      }
    } else {
      const d =
        this._drive === 'stopping' ? cfg.maxAccelMetersPerSec2 : cfg.maxEmergencyDecelMetersPerSec2;
      v1 = Math.sign(v0) * Math.max(0, Math.abs(v0) - d * dt);
      newPos = prevPos + ((v0 + v1) / 2) * dt;
      if (Math.abs(v1) < EPS_SPEED) {
        v1 = 0;
        stopped = true;
      }
    }

    // Physical end stops.
    if (newPos <= this._minHeight || newPos >= this._maxHeight) {
      newPos = Math.min(Math.max(newPos, this._minHeight), this._maxHeight);
      v1 = 0;
      if (!arrived) stopped = true;
    }

    this._pos = newPos;
    this._speed = v1;

    // Floors strictly crossed this tick (the destination is reported via 'arrived').
    for (const f of cfg.floors) {
      const h = cfg.floorHeightsMeters[f];
      if ((prevPos - h) * (newPos - h) < 0) this._emit('floorPassed', { floor: f });
    }

    if (arrived) {
      this._drive = 'idle';
      this._ticker.stop();
      const floor = this._move.floor;
      this._settleMove(null);
      this._emit('arrived', { floor });
    } else if (stopped) {
      this._finishStop();
    }
    this._emitState();
  }

  // ---- Internals -----------------------------------------------------------

  _motion() {
    if (this._speed > EPS_SPEED) return 'moving_up';
    if (this._speed < -EPS_SPEED) return 'moving_down';
    return 'stopped';
  }

  _startDrive(kind) {
    this._drive = kind;
    this._ticker.start();
  }

  _beginControlledStop() {
    if (this._drive === 'moving') this._drive = 'stopping';
    // If a tick-less (autoTick:false) caller has speed 0, finish right away.
    if (this._drive === 'stopping' && Math.abs(this._speed) < EPS_SPEED) this._finishStop();
  }

  _finishStop() {
    this._drive = 'idle';
    this._speed = 0;
    this._ticker.stop();
    const waiters = this._stopWaiters;
    this._stopWaiters = [];
    waiters.forEach((resolve) => resolve());
  }

  _whenStopped() {
    if (this._drive === 'idle') return Promise.resolve();
    return new Promise((resolve) => this._stopWaiters.push(resolve));
  }

  _latchEmergencyStop(reason) {
    const alreadyLatched = this._mode === 'emergency_stopped';
    if (this._move) this._settleMove(makeError('interrupted', 'Move interrupted by emergency stop'));
    if (!alreadyLatched) this._mode = 'emergency_stopped';
    if (this._drive !== 'idle') this._drive = 'estop';
    if (!alreadyLatched) this._emit('emergencyStopped', { reason });
    if (this._drive === 'estop' && Math.abs(this._speed) < EPS_SPEED) this._finishStop();
    this._emitState();
    return this._whenStopped();
  }

  _settleMove(error) {
    const move = this._move;
    if (!move) return;
    this._move = null;
    move.cleanup();
    if (error) move.reject(error);
    else move.resolve();
  }

  _emitState() {
    this._emit('stateChanged', this.getState());
  }

  _emit(event, payload) {
    for (const listener of [...this._listeners.get(event)]) {
      try {
        listener(payload);
      } catch (err) {
        console.error(`[elevator-sim] '${event}' listener threw:`, err);
      }
    }
  }
}

// ===========================================================================
// Door controller
// ===========================================================================

/**
 * @typedef {Object} DoorSimOptions
 * @property {number} [openSeconds]   Time to fully open. Default 2.5.
 * @property {number} [closeSeconds]  Time to fully close. Default 3.
 * @property {number} [tickMs]
 * @property {number} [timeScale]
 * @property {boolean} [autoTick]
 */

export class SimulatedElevatorDoorController {
  /** @param {DoorSimOptions} [options] */
  constructor(options = {}) {
    this._openRate = 100 / (options.openSeconds ?? 2.5); // percent per sim-second
    this._closeRate = 100 / (options.closeSeconds ?? 3);
    /** @type {'closed'|'opening'|'open'|'closing'} */
    this._state = 'closed';
    this._pct = 0;
    this._faulted = false;
    this._obstructionAt = null; // percentOpen at which an obstacle blocks closing
    this._waiters = { open: [], close: [] };
    this._listeners = new Set();
    this._ticker = new Ticker((dt) => this.step(dt), options);
  }

  /** Change simulated seconds per real second while running. */
  setTimeScale(scale) {
    this._ticker.setTimeScale(scale);
  }

  // ---- State queries -------------------------------------------------------

  getState() {
    return this._state;
  }
  getPercentOpen() {
    return this._pct;
  }
  getPercentClosed() {
    return 100 - this._pct;
  }
  getStatus() {
    return Object.freeze({ state: this._state, percentOpen: this._pct });
  }
  isOpen() {
    return this._state === 'open';
  }
  isClosed() {
    return this._state === 'closed';
  }
  isMoving() {
    return this._state === 'opening' || this._state === 'closing';
  }

  // ---- Control -------------------------------------------------------------

  open(options = {}) {
    if (this._faulted) return Promise.reject(makeError('FAULT', 'Door motor fault'));
    if (this._state === 'open') return Promise.resolve();
    if (this._state === 'closing') {
      this._rejectAll('close', makeError('SUPERSEDED', 'close() superseded by open()'));
    }
    if (this._state === 'closed' || this._state === 'closing') {
      this._state = 'opening';
      this._ticker.start();
      this._emitChange();
    }
    return this._wait('open', options.signal);
  }

  close(options = {}) {
    if (this._faulted) return Promise.reject(makeError('FAULT', 'Door motor fault'));
    if (this._state === 'closed') return Promise.resolve();
    if (this._state === 'opening') {
      this._rejectAll('open', makeError('SUPERSEDED', 'open() superseded by close()'));
    }
    if (this._state === 'open' || this._state === 'opening') {
      this._state = 'closing';
      this._ticker.start();
      this._emitChange();
    }
    return this._wait('close', options.signal);
  }

  // ---- Observation ---------------------------------------------------------

  onChange(listener) {
    this._listeners.add(listener);
    return () => this._listeners.delete(listener);
  }

  // ---- Simulation-only helpers (not part of the real API) -----------------

  /**
   * Place an obstacle that blocks the door once it has closed down to
   * `percentOpen`. Pass null to remove it.
   */
  simSetObstruction(percentOpen) {
    if (percentOpen != null && !(percentOpen > 0 && percentOpen < 100)) {
      throw new RangeError('percentOpen must be between 0 and 100 (exclusive), or null');
    }
    this._obstructionAt = percentOpen;
  }

  /** Motor fault: halts the door where it is and rejects pending commands. */
  simInjectFault() {
    this._faulted = true;
    this._ticker.stop();
    const err = () => makeError('FAULT', 'Door motor fault');
    this._rejectAll('open', err());
    this._rejectAll('close', err());
    this._emitChange();
  }

  /** Clears the fault. A door stalled mid-travel resumes by opening. */
  simClearFault() {
    if (!this._faulted) return;
    this._faulted = false;
    if (this._state === 'opening' || this._state === 'closing') {
      this._state = 'opening';
      this._ticker.start();
    }
    this._emitChange();
  }

  /** Advance the simulation by dt simulated seconds. Called by the ticker. */
  step(dt) {
    if (this._faulted || !this.isMoving() || !(dt > 0)) return;

    if (this._state === 'opening') {
      this._pct = Math.min(100, this._pct + this._openRate * dt);
      if (this._pct >= 100) {
        this._state = 'open';
        this._ticker.stop();
        this._resolveAll('open');
      }
    } else {
      this._pct = Math.max(0, this._pct - this._closeRate * dt);
      if (this._obstructionAt != null && this._pct <= this._obstructionAt) {
        // Hit an obstruction: reject close() and reverse to open.
        this._pct = this._obstructionAt;
        this._state = 'opening';
        this._rejectAll('close', makeError('OBSTRUCTED', `Door obstructed at ${this._pct}% open`));
      } else if (this._pct <= 0) {
        this._state = 'closed';
        this._ticker.stop();
        this._resolveAll('close');
      }
    }
    this._emitChange();
  }

  // ---- Internals -----------------------------------------------------------

  _wait(kind, signal) {
    if (signal?.aborted) return Promise.reject(signal.reason ?? new DOMException('Aborted', 'AbortError'));
    return new Promise((resolve, reject) => {
      const entry = { resolve, reject, cleanup: () => {} };
      if (signal) {
        const onAbort = () => {
          // Cancels the wait only; the door keeps moving.
          const list = this._waiters[kind];
          const i = list.indexOf(entry);
          if (i >= 0) list.splice(i, 1);
          reject(signal.reason ?? new DOMException('Aborted', 'AbortError'));
        };
        signal.addEventListener('abort', onAbort, { once: true });
        entry.cleanup = () => signal.removeEventListener('abort', onAbort);
      }
      this._waiters[kind].push(entry);
    });
  }

  _resolveAll(kind) {
    const list = this._waiters[kind].splice(0);
    list.forEach((w) => {
      w.cleanup();
      w.resolve();
    });
  }

  _rejectAll(kind, error) {
    const list = this._waiters[kind].splice(0);
    list.forEach((w) => {
      w.cleanup();
      w.reject(error);
    });
  }

  _emitChange() {
    const status = this.getStatus();
    for (const listener of [...this._listeners]) {
      try {
        listener(status);
      } catch (err) {
        console.error('[elevator-sim] door listener threw:', err);
      }
    }
  }
}

/** Convenience: build a motor + door pair sharing the same time options. */
export function createElevatorSimulation({ motor = {}, door = {}, ...shared } = {}) {
  return {
    motor: new SimulatedElevatorMotorController({ ...shared, ...motor }),
    door: new SimulatedElevatorDoorController({ ...shared, ...door }),
  };
}
