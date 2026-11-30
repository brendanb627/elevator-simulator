import { createElevatorSimulation } from './elevator-sim.js';

// Run 20x faster than real time so the demo finishes quickly.
const { motor, door } = createElevatorSimulation({ timeScale: 20 });
const sleep = (ms) => new Promise((r) => setTimeout(r, ms));

motor.on('floorPassed', ({ floor }) => console.log(`  passed floor ${floor}`));
motor.on('arrived', ({ floor }) => console.log(`  arrived at floor ${floor}`));
motor.on('emergencyStopped', ({ reason }) => console.log(`  EMERGENCY STOP (${reason})`));
motor.on('faultRaised', ({ fault }) => console.log(`  FAULT ${fault.code}`));

console.log('1) Normal trip: close door, go to floor 3, open door');
await door.close(); // already closed, resolves immediately
await motor.goToFloor(3);
await door.open();
console.log('  door open:', door.isOpen(), '| floor:', motor.getCurrentFloor());

console.log('\n2) Door obstruction while closing');
door.simSetObstruction(40);
try {
  await door.close();
} catch (err) {
  console.log(`  close() rejected with ${err.code}; door now ${door.getState()}`);
}
await door.open(); // finishes the reversal
door.simSetObstruction(null);
await door.close();
console.log('  door closed:', door.isClosed());

console.log('\n3) Emergency stop mid-trip');
const trip = motor.goToFloor(0).catch((err) => console.log(`  goToFloor rejected: ${err.code}`));
await motor.waitForMotion('moving_down');
await sleep(150);
await motor.emergencyStop();
await trip;
const s = motor.getState();
console.log(`  mode=${s.mode} motion=${s.motion} brake=${s.brakeEngaged} pos=${s.positionMeters.toFixed(2)}m`);
await motor.goToFloor(0).catch((err) => console.log(`  goToFloor while latched: ${err.code}`));
await motor.resetEmergencyStop();
console.log('  reset ->', motor.getState().mode);

console.log('\n4) Fault, latch, clear');
const trip2 = motor.goToFloor(5).catch((err) => console.log(`  goToFloor rejected: ${err.code}`));
await motor.waitForMotion('moving_up');
motor.simInjectFault('overtemperature');
await trip2;
await motor.waitForMotion('stopped'); // still braking when the fault rejects the move
await motor.clearFault().catch((err) => console.log(`  clearFault while cause persists: ${err.code}`));
motor.simResolveFault('overtemperature');
await motor.clearFault();
console.log('  cleared ->', motor.getState().mode);

console.log('\n5) Abort with AbortSignal');
const ac = new AbortController();
const trip3 = motor.goToFloor(5, { signal: ac.signal }).catch((err) => console.log(`  goToFloor rejected: ${err.code}`));
await sleep(100);
ac.abort();
await trip3;
await motor.waitForMotion('stopped');
console.log('  stopped at', motor.getState().positionMeters.toFixed(2), 'm');
