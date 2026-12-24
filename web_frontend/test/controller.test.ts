import assert from 'node:assert/strict';
import { afterEach, beforeEach, mock, test } from 'node:test';
import { DroneController } from '../src/lib/drone/controller.ts';
import type {
  ConnectionMode,
  DroneLink,
  LinkEvents,
} from '../src/lib/drone/types.ts';

class FakeDrone implements DroneLink {
  sent: string[] = [];
  closed = false;
  refusesReal = false;
  #topics = new Map<string, (message: unknown) => void>();

  publish(_topic: string, data: string) {
    this.sent.push(data);
  }
  subscribe(topic: string, _type: string, handle: (m: unknown) => void) {
    this.#topics.set(topic, handle);
  }
  async setMock(isMock: boolean) {
    const success = isMock || !this.refusesReal;
    return { success, message: success ? 'ok' : 'No real drone is connected' };
  }
  close() {
    this.closed = true;
  }
  report(topic: string, message: unknown) {
    this.#topics.get(topic)?.(message);
  }
  reportJson(topic: string, value: unknown) {
    this.report(topic, { data: JSON.stringify(value) });
  }
}

let attempts: LinkEvents[];
let simulators: LinkEvents[];
let savedMode: ConnectionMode;
let controller: DroneController;

function connectDrone() {
  const drone = new FakeDrone();
  attempts.at(-1)!.onOpen(drone);
  return drone;
}

const settle = () => new Promise<void>((resolve) => process.nextTick(resolve));

beforeEach(() => {
  mock.timers.enable({ apis: ['setTimeout'] });
  attempts = [];
  simulators = [];
  savedMode = 'mock';
  controller = new DroneController({
    openRos: (events) => attempts.push(events),
    openSimulator: (events) => simulators.push(events),
    loadMode: () => savedMode,
    saveMode: (mode) => (savedMode = mode),
  });
  controller.connect();
});

afterEach(() => mock.timers.reset());

test('shows no telemetry before the drone reports, or after it is gone', () => {
  assert.equal(controller.getState().battery, null);

  const drone = connectDrone();
  drone.report('/navigation/battery_level', { data: 87.4 });
  drone.report('/navigation/current_position', { x: 1, y: 2, z: 3 });
  assert.equal(controller.getState().battery, 87);

  attempts[0].onClose();
  assert.equal(controller.getState().battery, null);
  assert.equal(controller.getState().position, null);
  assert.equal(controller.getState().link, 'retrying');
});

test('retries a lost connection with a growing delay, capped at 30 s', () => {
  connectDrone();
  for (const delay of [1000, 2000, 4000, 8000, 16000, 30000, 30000]) {
    const before = attempts.length;
    attempts.at(-1)!.onClose();
    mock.timers.tick(delay - 1);
    assert.equal(attempts.length, before);
    mock.timers.tick(1);
    assert.equal(attempts.length, before + 1);
  }
});

test('stops retrying once the user disconnects', () => {
  connectDrone();
  attempts[0].onClose();
  controller.disconnect();
  mock.timers.tick(60_000);
  assert.equal(attempts.length, 1);
  assert.equal(controller.getState().link, 'disconnected');
});

test('flies a simulated drone when no ROS server has ever answered', () => {
  attempts[0].onClose();
  assert.equal(simulators.length, 1);
  simulators[0].onOpen(new FakeDrone());
  assert.equal(controller.getState().source, 'browser');
  assert.equal(controller.getState().link, 'connected');
});

test('the drone in the page is never shown as real', async () => {
  savedMode = 'real';
  connectDrone();
  await settle();
  assert.equal(controller.getState().mode, 'real');

  controller.flySimulator();
  simulators[0].onOpen(new FakeDrone());
  assert.equal(controller.getState().mode, 'mock');
});

test('a different drone starts without the old route', () => {
  const drone = connectDrone();
  drone.reportJson('/mission_plan', { mission_type: 'map' });
  drone.report('/navigation/waypoint', { x: 1, y: 2, z: 3 });
  controller.flySimulator();
  simulators[0].onOpen(new FakeDrone());
  const { plan, waypoints, trail } = controller.getState();
  assert.deepEqual(
    { plan, waypoints, trail },
    { plan: null, waypoints: [], trail: [] }
  );
});

test('never swaps a lost ROS drone for a simulated one by itself', () => {
  connectDrone();
  attempts[0].onClose();
  mock.timers.tick(60_000);
  assert.equal(simulators.length, 0);

  controller.flySimulator();
  assert.equal(simulators.length, 1);
});

test('closes a link that opens after the user gave up on it', () => {
  controller.disconnect();
  const drone = connectDrone();
  assert.equal(drone.closed, true);
  assert.equal(controller.getState().link, 'disconnected');
});

test('a command waits for its plan, not for a fixed time', () => {
  const drone = connectDrone();
  controller.sendCommand('Count cars');
  mock.timers.tick(10_000);
  assert.equal(controller.getState().pendingCommand, 'Count cars');

  drone.reportJson('/mission_plan', { mission_type: 'count' });
  assert.equal(controller.getState().pendingCommand, null);
  mock.timers.tick(60_000);
  assert.equal(controller.getState().commandError, null);
});

test('a plan that arrives while the command is being sent counts', () => {
  const drone = connectDrone();
  drone.publish = () => drone.reportJson('/mission_plan', {});
  controller.sendCommand('Count cars');
  assert.equal(controller.getState().pendingCommand, null);
  mock.timers.tick(60_000);
  assert.equal(controller.getState().commandError, null);
});

test('a command without a plan ends in an error', () => {
  connectDrone();
  controller.sendCommand('Count cars');
  mock.timers.tick(30_000);
  assert.equal(controller.getState().pendingCommand, null);
  assert.match(controller.getState().commandError!, /No plan came back/);
});

test('stop goes out while a command is still waiting', () => {
  const drone = connectDrone();
  controller.sendCommand('Count cars');
  controller.emergencyStop();
  assert.deepEqual(drone.sent, ['Count cars', 'EMERGENCY STOP']);
  assert.equal(controller.getState().pendingCommand, null);
});

test('a plan from before the stop does not come back to life', () => {
  const drone = connectDrone();
  const plan = (command: string, sent_at: number) =>
    drone.reportJson('/mission_plan', { command, sent_at });
  controller.sendCommand('Count cars');
  controller.emergencyStop();
  drone.report('/emergency_stop', { data: 2 });
  plan('Count cars', 1);
  assert.equal(controller.getState().plan, null);

  controller.sendCommand('Count cars');
  plan('Count cars', 1);
  assert.equal(controller.getState().plan, null);
  assert.equal(controller.getState().pendingCommand, 'Count cars');
  plan('Count cars', 3);
  assert.equal(controller.getState().plan?.sent_at, 3);
  assert.equal(controller.getState().pendingCommand, null);
});

test("after a stop, another client's new mission is shown", () => {
  const drone = connectDrone();
  controller.emergencyStop();
  drone.report('/emergency_stop', { data: 2 });
  drone.reportJson('/mission_plan', { command: 'Inspect', sent_at: 3 });
  assert.equal(controller.getState().plan?.sent_at, 3);
});

test('a typed stop is the stop, not a mission', () => {
  const drone = connectDrone();
  for (const text of [
    'Emergency stop',
    ' STOP! ',
    'emergency  stop.',
    'stop now',
  ]) {
    controller.sendCommand(text);
  }
  assert.deepEqual(drone.sent, Array(4).fill('EMERGENCY STOP'));
  assert.equal(controller.getState().pendingCommand, null);

  controller.sendCommand('Stop at the gate and count cars');
  assert.equal(drone.sent.at(-1), 'Stop at the gate and count cars');
});

test('a late plan for an older command does not end the wait', () => {
  const drone = connectDrone();
  controller.sendCommand('Count cars');
  mock.timers.tick(30_000);
  controller.sendCommand('Inspect the roof');
  drone.reportJson('/mission_plan', { command: 'Count cars' });
  assert.equal(controller.getState().pendingCommand, 'Inspect the roof');
  drone.reportJson('/mission_plan', { command: 'Inspect the roof' });
  assert.equal(controller.getState().pendingCommand, null);
});

test('a lost command is still reported after the reconnect', () => {
  connectDrone();
  controller.sendCommand('Count cars');
  attempts.at(-1)!.onClose();
  mock.timers.tick(1000);
  connectDrone();
  assert.match(controller.getState().commandError!, /dropped before a plan/);
});

test('answers and events from an older connection are ignored', async () => {
  const drone = connectDrone();
  let answer: (value: { success: boolean; message: string }) => void;
  drone.setMock = () => new Promise((resolve) => (answer = resolve));
  const asked = controller.setMode('real');
  attempts[0].onClose();
  mock.timers.tick(1000);
  const next = connectDrone();
  answer!({ success: true, message: '' });
  await asked;
  assert.equal(controller.getState().mode, 'mock');

  drone.report('/navigation/battery_level', { data: 5 });
  assert.equal(controller.getState().battery, null);
  attempts[0].onClose();
  assert.equal(controller.getState().link, 'connected');
  assert.equal(next.closed, false);
});

test('nothing is recorded as sent without a connection', () => {
  assert.equal(controller.sendCommand('Count cars'), false);
  assert.equal(controller.getState().commands.length, 0);
  assert.match(controller.getState().commandError!, /Not sent/);
});

test('the mode follows the answer of the drone', async () => {
  const drone = connectDrone();
  drone.refusesReal = true;
  await controller.setMode('real');
  assert.equal(controller.getState().mode, 'mock');
  assert.equal(controller.getState().modeNotice, 'No real drone is connected');

  drone.refusesReal = false;
  await controller.setMode('real');
  assert.equal(controller.getState().mode, 'real');
  assert.equal(controller.getState().modeNotice, null);
});

test('a refusal is remembered, a missing answer is not', async () => {
  savedMode = 'real';
  const refusing = new FakeDrone();
  refusing.refusesReal = true;
  attempts[0].onOpen(refusing);
  await settle();
  assert.equal(savedMode, 'mock');

  savedMode = 'real';
  refusing.setMock = () => Promise.reject(new Error('No answer'));
  await controller.setMode('real');
  assert.equal(savedMode, 'real');
  assert.equal(controller.getState().modeNotice, 'No answer');
});

test('a plan after the 30 seconds takes the error away', () => {
  const drone = connectDrone();
  controller.sendCommand('Count cars');
  mock.timers.tick(30_000);
  drone.reportJson('/mission_plan', { command: 'Count cars' });
  assert.equal(controller.getState().commandError, null);
});

test('a typed simulator command does not wait for a plan', () => {
  const drone = connectDrone();
  controller.sendCommand('SIMULATE:BATTERY:100');
  assert.deepEqual(drone.sent, ['SIMULATE:BATTERY:100']);
  assert.equal(controller.getState().pendingCommand, null);
});

test('asks for the saved mode again on every connection', async () => {
  savedMode = 'real';
  connectDrone();
  await settle();
  assert.equal(controller.getState().mode, 'real');
});

test('only a mode change sets the flight mode', () => {
  const drone = connectDrone();
  drone.reportJson('/navigation/status', {
    action: 'mode_changed',
    mode: 'mock',
  });
  assert.equal(controller.getState().flightMode, null);
  drone.reportJson('/navigation/status', {
    action: 'mode_change',
    mode: 'RTL',
  });
  assert.equal(controller.getState().flightMode, 'RTL');
});

test('waypoints keep their number, and a new plan clears the route', () => {
  const drone = connectDrone();
  for (let x = 0; x < 12; x++) {
    drone.report('/navigation/waypoint', { x, y: 0, z: 50 });
  }
  const numbers = controller.getState().waypoints.map((w) => w.number);
  assert.deepEqual(numbers, [3, 4, 5, 6, 7, 8, 9, 10, 11, 12]);

  drone.reportJson('/mission_plan', { mission_type: 'map' });
  assert.deepEqual(controller.getState().waypoints, []);
});

test('the trail grows only while the drone moves', () => {
  const drone = connectDrone();
  for (const x of [0, 0, 0.4, 0.9, 1.1, 2.5]) {
    drone.report('/navigation/current_position', { x, y: 0, z: 0 });
  }
  assert.deepEqual(
    controller.getState().trail.map((at) => at.x),
    [0, 1.1, 2.5]
  );
});

test('survives a message that is not JSON', () => {
  const log = mock.method(console, 'error', () => {});
  const drone = connectDrone();
  drone.report('/mission_plan', { data: 'not json' });
  assert.equal(controller.getState().plan, null);
  log.mock.restore();
});

test('any plain way to ask for a stop lands the drone, a mission still flies', () => {
  const drone = connectDrone();
  const stops = [
    'stop',
    'Stop the drone',
    'Please stop',
    'Land now',
    'Emergency landing',
    'Emergency! Stop!',
    'Abort the mission',
    'Cancel',
    'Return home',
    'Come back',
    'Do not take off',
    'Don\u2019t take off',
    'Stay on the ground',
    'Come back home',
    'Go back to base',
    'Bring the drone back',
    'Stop searching',
    'Stop the patrol',
    'Abort the inspection now',
    'Stop counting the cars',
    'Stop searching for the dog',
    'Cancel my mission',
    'Stop the  current patrol',
    'Stop the roof inspection',
    'Stop looking for the dog',
    'No, stop!',
    'Can you land?',
    'We need to land',
    'Return',
    "Don't fly",
    'Cancel the search',
    'Stop the current mission',
    'Land safely',
  ];
  stops.forEach((sentence) => controller.sendCommand(sentence));
  assert.deepEqual(
    drone.sent,
    stops.map(() => 'EMERGENCY STOP')
  );

  drone.sent = [];
  const missions = [
    'Search the landing area',
    'Find the bus stop',
    'Stop the patrol and count cars',
    'Stop the survey, then inspect the roof',
    'Stop the search. Count cars',
    'Return to the parking lot',
    'Return to the mission',
    'No need to land',
    'Count cars and land',
    "Don't stop searching",
    'Land survey of the farm',
    'Emergency response to GPS coordinates 37.7749, -122.4194',
    'Look for a missing person, then return home',
    'Search the mission',
    'Search here and return home',
    'Search and land',
    'Search this land',
    'Go back and search',
    'Stop and search here',
  ];
  missions.forEach((sentence) => controller.sendCommand(sentence));
  assert.deepEqual(drone.sent, missions);
});

test('the last stop is remembered after a reconnect to the same drone', () => {
  connectDrone().report('/emergency_stop', { data: 2 });
  attempts.at(-1)!.onClose();
  mock.timers.tick(1000);
  const drone = connectDrone();
  drone.reportJson('/mission_plan', { command: 'Count cars', sent_at: 1 });
  assert.equal(controller.getState().plan, null);
});

test('a stop the drone never confirmed does not hide the next mission', () => {
  const drone = connectDrone();
  controller.emergencyStop();
  controller.sendCommand('Count cars');
  drone.reportJson('/mission_plan', { command: 'Count cars', sent_at: 9 });
  assert.equal(controller.getState().plan?.sent_at, 9);
});

test("another client's stop ends the wait for a plan", () => {
  const drone = connectDrone();
  controller.sendCommand('Count cars');
  drone.report('/emergency_stop', { data: 2 });
  assert.equal(controller.getState().pendingCommand, null);
  mock.timers.tick(30_000);
  assert.equal(controller.getState().commandError, null);
});
