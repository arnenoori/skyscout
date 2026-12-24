import type { DroneLink, LinkEvents, Position } from '../drone/types.ts';
import { planFromSentence, type SimulatedPlan } from './missions.ts';
import { MockDrone } from './mock-drone.ts';
import { patternWaypoints } from './patterns.ts';

const TICK_MS = 100;
/** Seconds without getting there before the mission is given up. */
const STALL_LIMIT = 30;

type Mission =
  | { state: 'IDLE' }
  | { state: 'PLANNING' | 'ARMING'; plan: SimulatedPlan }
  | { state: 'TAKEOFF' | 'EXECUTING'; waypoints: Position[]; next: number }
  | { state: 'LANDING'; reached: number };

/**
 * A drone inside the browser, for when no ROS server answers. It speaks the
 * same topics as rosbridge and follows mission_planner and navigation_bridge.
 * The differences: sentences are matched by keywords, not a language model, and
 * a landed drone gets a full battery.
 */
export class Simulator implements DroneLink {
  #drone = new MockDrone();
  #mission: Mission = { state: 'IDLE' };
  #listeners = new Map<string, (message: unknown) => void>();
  #reportedMode = this.#drone.mode;
  #untilNextStep = 1;
  #stalledFor = 0;
  /** Tells a stop and a sentence apart by age, as in command_interface. */
  #clock = 0;
  #timer: ReturnType<typeof setInterval> | undefined;

  start() {
    let last = Date.now();
    this.#timer = setInterval(() => {
      const now = Date.now();
      // A tab that slept does not jump ahead.
      this.tick(Math.min((now - last) / 1000, 1));
      last = now;
    }, TICK_MS);
  }

  close() {
    clearInterval(this.#timer);
    this.#listeners.clear();
  }

  subscribe(topic: string, _type: string, onMessage: (m: unknown) => void) {
    this.#listeners.set(topic, onMessage);
  }

  publish(_topic: string, text: string) {
    if (text.startsWith('SIMULATE:')) this.#simulate(text);
    else if (text.trim().toUpperCase() === 'EMERGENCY STOP') this.#stop();
    else this.#accept(text);
  }

  async setMock(mock: boolean) {
    return {
      success: mock,
      message: mock
        ? 'Using the simulated drone'
        : 'There is no real drone here. Connect to a ROS server first.',
    };
  }

  /** Moves simulated time on by up to a second. */
  tick(seconds: number) {
    const drone = this.#drone;
    const reached = drone.update(seconds);

    this.#emit('/navigation/current_position', drone.position);
    this.#emit('/navigation/battery_level', { data: drone.battery });
    this.#emit('/navigation/armed', { data: drone.armed });
    if (drone.mode !== this.#reportedMode) {
      this.#reportedMode = drone.mode;
      this.#emitJson('/navigation/status', {
        action: 'mode_change',
        mode: drone.mode,
      });
      this.#followModeChange();
    }
    if (reached) this.#arrive();

    this.#untilNextStep -= seconds;
    if (this.#untilNextStep <= 0) {
      this.#untilNextStep = 1;
      this.#step();
    }
  }

  #accept(sentence: string) {
    const drone = this.#drone;
    // Nobody can swap a simulated battery, so a landed drone gets a full one.
    if (!drone.armed) drone.battery = 100;

    const plan = planFromSentence(sentence);
    this.#emitJson('/mission_plan', { ...plan, sent_at: ++this.#clock });
    this.#mission = { state: 'PLANNING', plan };
    this.#report('PLANNING', 'Mission accepted, beginning planning');
  }

  #stop() {
    this.#emit('/emergency_stop', { data: ++this.#clock });
    if (this.#drone.armed) {
      this.#abort('Emergency stop, landing now');
      this.#drone.land();
    } else {
      this.#abort('Emergency stop. The drone stays on the ground');
    }
  }

  #simulate(text: string) {
    const [, scenario, value] = text.split(':');
    const drone = this.#drone;
    if (scenario === 'BATTERY') {
      const level = Number(value);
      if (value?.trim() && !Number.isNaN(level)) {
        drone.battery = Math.max(0, Math.min(100, level));
      }
    } else if (scenario === 'GPS' && drone.armed) {
      drone.land();
    } else if (scenario === 'OBSTACLE' && !drone.isComingDown) {
      drone.stopMoving();
    }
    // Wind changes nothing, as in mock_drone.py.
  }

  /** Once a second, like the timer in mission_planner. */
  #step() {
    const mission = this.#mission;
    if (mission.state === 'PLANNING') {
      this.#mission = { ...mission, state: 'ARMING' };
      const { length } = this.#waypointsOf(mission.plan);
      this.#report(
        'ARMING',
        `Mission planned with ${length} waypoints, arming drone`
      );
    } else if (mission.state === 'ARMING') {
      if (!this.#drone.arm()) {
        this.#abort('Could not take off: low battery');
        if (this.#drone.armed && !this.#drone.isComingDown) this.#drone.land();
        return;
      }
      const altitude = mission.plan.parameters.altitude;
      this.#drone.takeOff(altitude);
      this.#stalledFor = 0;
      this.#mission = {
        state: 'TAKEOFF',
        waypoints: this.#waypointsOf(mission.plan),
        next: 0,
      };
      this.#report('TAKEOFF', `Taking off to ${altitude} m`);
    } else if (mission.state === 'TAKEOFF' || mission.state === 'EXECUTING') {
      // Only an obstacle leaves the drone without a target.
      this.#stalledFor = this.#drone.target ? 0 : this.#stalledFor + 1;
      if (this.#stalledFor >= STALL_LIMIT) {
        this.#drone.land();
        this.#abort(`No progress for ${STALL_LIMIT} s, landing here`);
      }
    }
  }

  #arrive() {
    const mission = this.#mission;
    if (mission.state !== 'TAKEOFF' && mission.state !== 'EXECUTING') return;

    const { waypoints, next } = mission;
    const waypoint = waypoints[next];
    if (!waypoint) {
      this.#mission = { state: 'LANDING', reached: waypoints.length };
      this.#report(
        'LANDING',
        `Reached ${waypoints.length} of ${waypoints.length} waypoints, landing`
      );
      this.#drone.land();
      return;
    }

    this.#mission = { state: 'EXECUTING', waypoints, next: next + 1 };
    this.#drone.goTo(waypoint);
    this.#emit('/navigation/waypoint', waypoint);
    this.#report(
      'EXECUTING',
      `Flying to waypoint ${next + 1} of ${waypoints.length}`
    );
  }

  #followModeChange() {
    const mission = this.#mission;
    const { mode } = this.#drone;
    if (mission.state === 'LANDING') {
      if (mode !== 'MANUAL') return;
      const { reached } = mission;
      this.#mission = { state: 'IDLE' };
      this.#report(
        'COMPLETED',
        `Landed. Reached ${reached} of ${reached} waypoints`
      );
    } else if (mission.state !== 'IDLE') {
      if (mode === 'RTL') {
        const flown =
          mission.state === 'EXECUTING'
            ? ` after ${mission.next - 1} of ${mission.waypoints.length} waypoints`
            : '';
        this.#abort(`The drone is flying home by itself${flown}`);
      }
      if (mode === 'LAND') this.#abort('The drone is landing by itself');
      // Just off the ground, it is down again before LAND was ever reported.
      const wasFlying =
        mission.state === 'TAKEOFF' || mission.state === 'EXECUTING';
      if (mode === 'MANUAL' && wasFlying) {
        this.#abort('The drone landed by itself');
      }
    }
  }

  #abort(message: string) {
    this.#mission = { state: 'IDLE' };
    this.#report('ABORTED', message);
  }

  #waypointsOf({ flight_pattern, parameters }: SimulatedPlan) {
    return patternWaypoints(
      flight_pattern,
      parameters.coverage_area.radius,
      parameters.altitude
    );
  }

  #report(state: string, message: string) {
    this.#emitJson('/mission_status', { state, message });
  }

  #emitJson(topic: string, value: unknown) {
    this.#emit(topic, { data: JSON.stringify(value) });
  }

  #emit(topic: string, message: unknown) {
    this.#listeners.get(topic)?.(message);
  }
}

export function openSimulator({ onOpen }: LinkEvents) {
  const simulator = new Simulator();
  onOpen(simulator);
  simulator.start();
}
