import assert from 'node:assert/strict';
import { beforeEach, test } from 'node:test';
import type { MissionPlan, Position } from '../src/lib/drone/types.ts';
import { planFromSentence, TEMPLATES } from '../src/lib/simulator/missions.ts';
import { Simulator } from '../src/lib/simulator/simulator.ts';

let simulator: Simulator;
let position: Position;
let battery: number;
let armed: boolean;
let statuses: Array<{ state: string; message: string }>;
let waypoints: Position[];

beforeEach(() => {
  simulator = new Simulator();
  statuses = [];
  waypoints = [];
  const on = (topic: string, handle: (message: never) => void) =>
    simulator.subscribe(topic, '', handle as (message: unknown) => void);
  on('/navigation/current_position', (at: Position) => (position = at));
  on('/navigation/battery_level', (m: { data: number }) => (battery = m.data));
  on('/navigation/armed', (m: { data: boolean }) => (armed = m.data));
  on('/navigation/waypoint', (at: Position) => waypoints.push(at));
  on('/mission_status', (m: { data: string }) =>
    statuses.push(JSON.parse(m.data))
  );
});

const say = (text: string) => simulator.publish('/web_command', text);

function fly(seconds: number) {
  for (let i = 0; i < seconds * 10; i++) simulator.tick(0.1);
}

test('flies all 20 waypoints of a search, lands and disarms', () => {
  say('Search for a missing person in the park');
  fly(700);
  assert.equal(waypoints.length, 20);
  assert.equal(statuses.at(-1)!.state, 'COMPLETED');
  assert.ok(
    statuses.some((s) => s.message === 'Reached 20 of 20 waypoints, landing')
  );
  assert.equal(armed, false);
  assert.equal(position.z, 0);
});

test('stop lands the drone where it is, and nothing follows', () => {
  say('Inspect the building roof for damage');
  fly(40);
  const sent = waypoints.length;
  const { x, y } = position;
  say('EMERGENCY STOP');
  fly(60);
  assert.equal(statuses.at(-1)!.state, 'ABORTED');
  assert.equal(waypoints.length, sent);
  assert.deepEqual(position, { x, y, z: 0 });
  assert.equal(armed, false);
});

test('a low battery sends it home, and the next mission can start', () => {
  say('Patrol the property perimeter');
  fly(40);
  say('SIMULATE:BATTERY:15');
  fly(90);
  assert.ok(Math.hypot(position.x, position.y) <= 0.5);
  assert.equal(position.z, 0);
  assert.match(
    statuses.at(-1)!.message,
    /^The drone is flying home by itself after \d+ of 5 waypoints$/
  );

  say('Count cars');
  fly(10);
  assert.equal(armed, true);
  assert.ok(battery > 90);
});

test('losing GPS lands it, an obstacle holds it and then gives up', () => {
  say('Search the field');
  fly(40);
  say('SIMULATE:GPS:LOST');
  fly(30);
  assert.equal(position.z, 0);
  assert.equal(statuses.at(-1)!.message, 'The drone is landing by itself');

  say('Search the field');
  fly(40);
  const held = position;
  say('SIMULATE:OBSTACLE:AHEAD');
  fly(20);
  assert.deepEqual(position, held);
  fly(40);
  assert.equal(statuses.at(-1)!.message, 'No progress for 30 s, landing here');
  assert.equal(armed, false);
});

test('GPS loss wins over a mission that was only just sent', () => {
  say('Search the field');
  fly(40);
  say('Count cars');
  say('SIMULATE:GPS:LOST');
  fly(40);
  assert.equal(armed, false);
  assert.equal(position.z, 0);
});

test('a new mission on a low battery lands the drone', () => {
  say('Search the field');
  fly(40);
  say('SIMULATE:BATTERY:23');
  say('Count cars');
  fly(25);
  assert.equal(position.z, 0);
  assert.equal(armed, false);
});

test('GPS loss right after takeoff does not leave a mission running', () => {
  say('Count cars');
  while (!armed) fly(0.1);
  say('SIMULATE:GPS:LOST');
  fly(3);
  assert.equal(armed, false);
  assert.equal(statuses.at(-1)!.state, 'ABORTED');
});

test('a command in flight does not refill the battery', () => {
  say('Search the field');
  fly(40);
  say('SIMULATE:BATTERY:60');
  say('Count cars');
  fly(5);
  assert.ok(battery < 60);
});

test('a typed stop never matches the emergency template', () => {
  say('Emergency stop');
  fly(10);
  assert.equal(armed, false);
  assert.equal(waypoints.length, 0);
});

test('a response to coordinates climbs and hovers at home', () => {
  say('Emergency response to GPS coordinates 37.7749, -122.4194');
  fly(40);
  assert.deepEqual(waypoints, [{ x: 0, y: 0, z: 80 }]);
});

test('a new sentence does not cut the flight home short', () => {
  say('Patrol the property perimeter');
  fly(60);
  say('SIMULATE:BATTERY:15');
  fly(2);
  say('Count cars');
  fly(120);
  assert.ok(Math.hypot(position.x, position.y) <= 0.5);
  assert.equal(armed, false);
});

test('the example sentences match the template they are meant for', () => {
  const template = (text: string) =>
    (planFromSentence(text) as MissionPlan).matched_template;
  assert.equal(
    template('Search for missing person in the park using spiral pattern'),
    'quick_search'
  );
  assert.equal(
    template('Inspect the building roof for damage'),
    'building_inspection'
  );
  assert.equal(template('Count cars in the parking lot'), 'parking_count');
  assert.equal(
    template('Patrol the property perimeter for security'),
    'perimeter_patrol'
  );
  assert.equal(
    template('Emergency response to GPS coordinates 37.7749, -122.4194'),
    'emergency_response'
  );
  assert.equal(
    template('Survey the agricultural field for crop health'),
    'agricultural_survey'
  );
});

test('a named pattern wins, and an unknown sentence becomes a grid search', () => {
  assert.equal(
    planFromSentence('Search the cornfield using zigzag pattern')
      .flight_pattern,
    'zigzag'
  );
  const plan = planFromSentence('Hello drone');
  assert.equal(plan.matched_template, null);
  assert.equal(plan.flight_pattern, 'grid');
  assert.equal(plan.target_description, 'Hello drone');
  assert.equal(plan.parameters.altitude, 20);
  assert.equal(plan.parameters.coverage_area.radius, 50);
});

test('it flies home at its height and comes down there', () => {
  say('Patrol the property perimeter');
  fly(60);
  const height = position.z;
  say('SIMULATE:BATTERY:15');
  while (Math.hypot(position.x, position.y) > 1) {
    fly(0.1);
    assert.equal(position.z, height);
  }
  fly(30);
  assert.equal(position.z, 0);
  assert.equal(armed, false);
});

test('a battery level that is not a number changes nothing', () => {
  say('Count cars');
  fly(10);
  const before = battery;
  for (const typed of [
    'SIMULATE:BATTERY',
    'SIMULATE:BATTERY:',
    'SIMULATE:BATTERY:15%',
    'SIMULATE:BATTERY:abc',
  ]) {
    say(typed);
    fly(0.1);
  }
  assert.ok(battery > before - 1 && battery <= before);
});

test('one battery is enough for every template', () => {
  for (const { name, keywords } of TEMPLATES) {
    const [keyword] = /[a-z0-9]+/i.exec(keywords.source.slice(3))!;
    assert.equal(planFromSentence(keyword).matched_template, name);
    say(keyword);
    fly(900);
    assert.equal(statuses.at(-1)!.state, 'COMPLETED', name);
  }
});

test('the simulator says when a stop was, as command_interface does', () => {
  const seen: number[] = [];
  simulator.subscribe('/emergency_stop', '', (m) =>
    seen.push((m as { data: number }).data)
  );
  simulator.subscribe('/mission_plan', '', (m) =>
    seen.push(JSON.parse((m as { data: string }).data).sent_at)
  );
  for (const text of ['Count cars', 'EMERGENCY STOP', 'Count cars']) say(text);
  assert.deepEqual(seen, [1, 2, 3]);
});
