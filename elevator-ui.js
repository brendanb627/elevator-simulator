/**
 * Elevator simulator UI: a dispatch controller plus DOM rendering on top of
 * the simulated motor and door controllers in ./elevator-sim.js.
 * ES modules need http(s), so serve this folder (e.g. `python3 -m http.server`).
 */
import { createElevatorSimulation } from './elevator-sim.js';

const { motor, door } = createElevatorSimulation({ timeScale: 2 });
const cfg = motor.getConfig(), FLOORS = cfg.floors, H = cfg.floorHeightsMeters, TOP = FLOORS[FLOORS.length - 1];
const PX = 18, FH = 54, DWELL = 4;                       // px per metre, floor row height, door dwell (sim seconds)
const label = (f) => (f === 0 ? 'L' : String(f));
const $ = (id) => document.getElementById(id);
const sleep = (ms) => new Promise((r) => setTimeout(r, ms));
let scale = 2;
const sleepSim = (s) => sleep((s * 1000) / scale);

// ---------- log ----------
function log(msg, kind) {
  const li = document.createElement('li');
  li.textContent = new Date().toLocaleTimeString([], { hour12: false }) + '  ' + msg;
  if (kind) li.className = kind;
  $('log').prepend(li);
  while ($('log').children.length > 80) $('log').lastChild.remove();
}

// ---------- dispatch controller (collective control) ----------
const calls = Object.fromEntries(FLOORS.map((f) => [f, { car: false, up: false, down: false }]));
let dir = 'idle', busy = false, hold = false, skip = false, dwellEnd = 0, blocked = false, doorFaultSeen = false;

const pending = () => FLOORS.filter((f) => calls[f].car || calls[f].up || calls[f].down);
const mode = () => motor.getState().mode;
const ok = () => mode() === 'normal';
const here = () => motor.getCurrentFloor();
const clearAll = () => { FLOORS.forEach((f) => (calls[f].car = calls[f].up = calls[f].down = false)); dir = 'idle'; };

function pickTarget() {
  const pend = pending();
  if (!pend.length) return null;
  const cur = here();
  if (cur == null) {                                      // stuck between floors: go to the nearest call
    const pos = motor.getState().positionMeters;
    return pend.sort((a, b) => Math.abs(H[a] - pos) - Math.abs(H[b] - pos))[0];
  }
  if (pend.includes(cur)) return cur;
  const up = pend.filter((f) => f > cur).sort((a, b) => a - b);
  const down = pend.filter((f) => f < cur).sort((a, b) => b - a);
  if (dir === 'idle') dir = !down.length || (up.length && up[0] - cur <= cur - down[0]) ? 'up' : 'down';
  if (dir === 'up' && !up.length) dir = 'down';
  else if (dir === 'down' && !down.length) dir = 'up';
  const list = dir === 'up' ? up : down;
  // Prefer the nearest stop that is a car call or a hall call in our direction; otherwise the far turnaround.
  return list.find((f) => calls[f].car || calls[f][dir]) ?? list[list.length - 1];
}

function clearCalls(f) {
  const c = calls[f], rest = pending().filter((x) => x !== f);
  c.car = false;
  if (dir === 'up') { c.up = false; if (!rest.some((x) => x > f)) c.down = false; }
  else if (dir === 'down') { c.down = false; if (!rest.some((x) => x < f)) c.up = false; }
  else c.up = c.down = false;
}

const doorOp = async (kind) => { try { await door[kind](); return 'ok'; } catch (e) { return e.code || 'ERR'; } };

async function dwell(sec = DWELL) {
  dwellEnd = Date.now() + (sec * 1000) / scale;
  while (ok()) {
    await sleep(40);
    if (skip) { skip = false; break; }
    if (!hold && Date.now() >= dwellEnd) break;
  }
}

async function serviceFloor(f) {
  clearCalls(f);
  skip = false;
  const r = await doorOp('open');
  if (r === 'FAULT') { if (!doorFaultSeen) log('Door motor fault: cannot open', 'bad'); doorFaultSeen = true; await sleep(800); return; }
  doorFaultSeen = false;
  await dwell();
}

async function closeDoors() {
  const r = await doorOp('close');
  if (r === 'ok') { blocked = false; doorFaultSeen = false; return; }
  if (r === 'OBSTRUCTED') {                               // reopen, wait, then try again (nudging)
    blocked = true; log('Doorway obstructed: reopening', 'warn');
    await doorOp('open'); await sleepSim(1.5); return;
  }
  if (r === 'SUPERSEDED') { await doorOp('open'); await dwell(); return; }   // passenger pressed door-open
  if (r === 'FAULT') { if (!doorFaultSeen) log('Door motor fault: cannot close', 'bad'); doorFaultSeen = true; }
  await sleep(800);
}

async function run() {
  if (busy) return;
  busy = true;
  try {
    while (ok()) {
      const t = pickTarget();
      if (t != null && t === here()) { await serviceFloor(t); continue; }
      if (!door.isClosed()) {                             // interlock: never move with the door open
        if (motor.getState().motion !== 'stopped') break;
        await closeDoors(); continue;
      }
      if (t == null) { dir = 'idle'; break; }
      log(`Departing for ${label(t)}`);
      await motor.goToFloor(t);
    }
  } catch (e) {
    log(`Trip ended: ${e.code || e.message}`, 'warn');
  } finally { busy = false; }
}

// ---------- passenger actions ----------
function pressHall(f, d) {
  if (!ok()) return log('Out of service: call ignored', 'warn');
  calls[f][d] = true; run();
}
function pressCar(f) {
  const m = motor.getState();
  if (m.mode === 'maintenance') { motor.goToFloor(f).catch((e) => log(`Inspection move refused: ${e.code}`, 'warn')); return; }
  if (m.mode !== 'normal') return log('Out of service: buttons ignored', 'warn');
  if (f === here() && m.motion === 'stopped' && m.destinationFloor == null) return pressOpen();
  calls[f].car = true; run();
}
function pressOpen() {
  const m = motor.getState();
  if (m.motion !== 'stopped' || m.destinationFloor != null || here() == null) return log('Door open ignored: car is moving', 'warn');
  if (m.mode === 'maintenance') { door.open().catch((e) => log(`Door: ${e.code}`, 'warn')); return; }
  if (m.mode !== 'normal') return;
  const s = door.getState();
  if (s === 'closing') door.open().catch(() => {});       // closeDoors() sees SUPERSEDED and re-dwells
  else if (s === 'closed') calls[here()].car = true;
  else dwellEnd = Date.now() + (DWELL * 1000) / scale;    // restart the dwell timer
  run();
}
function pressClose() {
  if (mode() === 'maintenance' && here() != null) door.close().catch((e) => log(`Door: ${e.code}`, 'warn'));
  else skip = true;
}

// ---------- wire up library events ----------
motor.on('arrived', ({ floor }) => log(`Arrived at ${label(floor)}`));
motor.on('emergencyStopped', ({ reason }) => { log(`EMERGENCY STOP (${reason.replace('_', ' ')})`, 'bad'); clearAll(); });
motor.on('faultRaised', ({ fault }) => log(`FAULT: ${fault.code}`, 'bad'));
motor.on('stateChanged', (s) => {                         // resume after reset / mode change
  if (s.mode === 'normal' && !busy && s.motion === 'stopped' && s.destinationFloor == null && here() != null &&
      (pending().length || !door.isClosed())) run();
});

// ---------- build the DOM ----------
const hoist = $('hoist');
hoist.style.height = H[TOP] * PX + FH + 'px';
FLOORS.forEach((f) => {
  const row = document.createElement('div');
  row.className = 'row'; row.style.bottom = H[f] * PX + 'px'; row.style.height = FH + 'px';
  row.innerHTML = `<b>${label(f)}</b><div class="hall"></div>`;
  const box = row.querySelector('.hall');
  if (f !== TOP) box.insertAdjacentHTML('beforeend', `<button class="btn" data-hall="${f}:up" title="Call up">▲</button>`);
  if (f !== FLOORS[0]) box.insertAdjacentHTML('beforeend', `<button class="btn" data-hall="${f}:down" title="Call down">▼</button>`);
  hoist.appendChild(row);
});
$('car').style.height = FH - 6 + 'px';
[...FLOORS].reverse().forEach((f) => $('keys').insertAdjacentHTML('beforeend', `<button class="btn" data-car="${f}">${label(f)}</button>`));
['overspeed', 'overcurrent', 'overtemperature', 'encoder_lost', 'brake_failure', 'position_drift']
  .forEach((c) => $('faultSel').insertAdjacentHTML('beforeend', `<option>${c}</option>`));

document.addEventListener('click', (e) => {
  const b = e.target.closest('button'); if (!b) return;
  if (b.dataset.hall) { const [f, d] = b.dataset.hall.split(':'); pressHall(+f, d); }
  else if (b.dataset.car) pressCar(+b.dataset.car);
});
$('bOpen').onclick = pressOpen;
$('bClose').onclick = pressClose;
$('bHold').onclick = () => { hold = !hold; log(hold ? 'Door hold on' : 'Door hold released'); };
$('bAlarm').onclick = () => log('ALARM bell rung', 'bad');
$('bStop').onclick = () => motor.emergencyStop();

const setMode = (m) => motor.setMode(m).then(() => log(`Mode: ${m}`))
  .catch((e) => log(`Mode change refused (${e.code}): car must be stopped and not latched`, 'warn'));
$('mNormal').onclick = () => setMode('normal');
$('mMaint').onclick = () => setMode('maintenance');
$('bFault').onclick = () => motor.simInjectFault($('faultSel').value);
$('bResolve').onclick = () => { const f = motor.getState().activeFaults; f.forEach((x) => motor.simResolveFault(x.code)); log(f.length ? 'Fault cause resolved (still latched)' : 'No active faults'); };
$('bClear').onclick = () => motor.clearFault().then(() => log('Faults cleared')).catch((e) => log(`Cannot clear faults: cause still active (${e.code})`, 'warn'));
$('bReset').onclick = () => motor.resetEmergencyStop().then(() => log('E-stop reset')).catch((e) => log(`Cannot reset E-stop (${e.code}): clear faults and wait for the car to stop`, 'warn'));
$('bChain').onclick = () => motor.simTripSafetyChain();
$('cObs').onchange = (e) => {
  door.simSetObstruction(e.target.checked ? 35 : null);
  $('obstacle').style.display = e.target.checked ? 'grid' : 'none';
  if (!e.target.checked) blocked = false;
};
let doorFault = false;
$('bDoorFault').onclick = () => {
  doorFault = !doorFault;
  doorFault ? door.simInjectFault() : door.simClearFault();
  $('bDoorFault').textContent = 'Door motor fault: ' + (doorFault ? 'ON' : 'off');
  log(doorFault ? 'Door motor fault injected' : 'Door motor fault cleared', doorFault ? 'bad' : '');
};
$('speed').onchange = (e) => {                            // takes effect live
  scale = +e.target.value; motor.setTimeScale(scale); door.setTimeScale(scale);
};

// ---------- telemetry table ----------
const rows = [
  ['Mode', (s) => s.mode], ['Motion', (s) => s.motion], ['Floor', (s) => (s.currentFloor == null ? 'between' : label(s.currentFloor))],
  ['Destination', (s) => (s.destinationFloor == null ? '–' : label(s.destinationFloor))],
  ['Position', (s) => s.positionMeters.toFixed(2) + ' m'], ['Speed', (s) => s.speedMetersPerSec.toFixed(2) + ' m/s'],
  ['Brake', (s) => (s.brakeEngaged ? 'engaged' : 'released')],
  ['Faults', (s) => (s.activeFaults.length ? s.activeFaults.map((f) => f.code).join(', ') : 'none')],
  ['Door', (s, d) => `${d.state} ${d.percentOpen.toFixed(0)}%`],
];
rows.forEach(([k]) => $('tel').insertAdjacentHTML('beforeend', `<tr><td>${k}</td><td></td></tr>`));
const cells = [...$('tel').querySelectorAll('td:last-child')];

const text = (el, v) => { if (el.textContent !== v) el.textContent = v; };
const lit = (el, on) => el.classList.toggle('lit', !!on);

function statusText(s, d) {
  if (s.mode === 'fault') return 'Fault: ' + s.activeFaults.map((f) => f.code).join(', ');
  if (s.mode === 'emergency_stopped') return 'Emergency stop: out of service';
  if (s.mode === 'maintenance') return 'Inspection mode';
  if (s.destinationFloor != null) return `Going to ${label(s.destinationFloor)}`;
  if (blocked) return 'Doorway blocked: please clear';
  if (d.state === 'opening') return 'Doors opening';
  if (d.state === 'closing') return 'Doors closing';
  if (d.state === 'open') return hold ? 'Doors held open' : 'Doors open';
  return 'Ready';
}

// ---------- render loop ----------
function render() {
  const s = motor.getState(), d = door.getStatus();
  $('car').style.bottom = s.positionMeters * PX + 3 + 'px';
  $('car').classList.toggle('moving', s.motion !== 'stopped');
  $('doorview').style.setProperty('--o', d.percentOpen / 100);
  const nearest = FLOORS.reduce((b, f) => (Math.abs(H[f] - s.positionMeters) < Math.abs(H[b] - s.positionMeters) ? f : b), FLOORS[0]);
  text($('dFloor'), label(nearest));
  text($('car'), label(nearest));
  const arrow = s.motion === 'moving_up' ? '▲' : s.motion === 'moving_down' ? '▼' : dir !== 'idle' && pending().length ? (dir === 'up' ? '▲' : '▼') : '';
  text($('dArrow'), arrow);
  const land = $('landing');
  land.classList.toggle('wall', s.currentFloor == null);
  text(land, s.currentFloor == null ? '' : s.currentFloor === 0 ? 'LOBBY' : 'Floor ' + label(s.currentFloor));
  text($('status'), statusText(s, d));
  document.querySelectorAll('[data-car]').forEach((b) => lit(b, calls[+b.dataset.car].car));
  document.querySelectorAll('[data-hall]').forEach((b) => { const [f, dd] = b.dataset.hall.split(':'); lit(b, calls[+f][dd]); });
  lit($('bHold'), hold); lit($('bStop'), s.mode === 'emergency_stopped');
  $('mNormal').classList.toggle('on', s.mode === 'normal');
  $('mMaint').classList.toggle('on', s.mode === 'maintenance');
  rows.forEach(([, fn], i) => text(cells[i], fn(s, d)));
  requestAnimationFrame(render);
}
log('Car in service at lobby');
render();
