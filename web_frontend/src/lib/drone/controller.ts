import { isStopRequest } from './stop-request.ts';
import type {
  ConnectionMode,
  DroneLink,
  DroneState,
  LinkEvents,
  MissionPlan,
  Position,
} from './types.ts';

const MAX_WAYPOINTS = 10;
const MAX_TRAIL_POINTS = 2000;
/** Metres between trail points, so a hovering drone adds none. */
const TRAIL_SPACING = 1;
const PLAN_TIMEOUT_MS = 30_000;
const MAX_RETRY_MS = 30_000;

const NO_CONTACT = {
  battery: null,
  position: null,
  armed: null,
  flightMode: null,
  mission: null,
} satisfies Partial<DroneState>;

export const INITIAL_STATE: DroneState = {
  link: 'connecting',
  source: 'ros',
  mode: 'mock',
  modeNotice: null,
  ...NO_CONTACT,
  plan: null,
  waypoints: [],
  trail: [],
  commands: [],
  pendingCommand: null,
  commandError: null,
};

interface ControllerOptions {
  openRos: (events: LinkEvents) => void;
  openSimulator: (events: LinkEvents) => void;
  loadMode: () => ConnectionMode;
  saveMode: (mode: ConnectionMode) => void;
}

function parseJson(message: unknown): Record<string, unknown> | null {
  try {
    const value: unknown = JSON.parse((message as { data: string }).data);
    return typeof value === 'object'
      ? (value as Record<string, unknown>)
      : null;
  } catch {
    console.error('The drone sent a message that is not JSON:', message);
    return null;
  }
}

/** Holds everything the dashboard shows, and the only way to talk to the drone. */
export class DroneController {
  #state = INITIAL_STATE;
  #listeners = new Set<() => void>();
  #options: ControllerOptions;
  #link: DroneLink | null = null;
  /** Goes up with every connection, so events from an older one are ignored. */
  #session = 0;
  #failedAttempts = 0;
  /**
   * When the last stop was, on the drone's clock. A plan for an older sentence
   * does not count.
   */
  #stoppedAt = -Infinity;
  /** Once a ROS server has answered, its drone is never swapped for another. */
  #hasMetRos = false;
  #retryTimer: ReturnType<typeof setTimeout> | undefined;
  #planTimer: ReturnType<typeof setTimeout> | undefined;

  constructor(options: ControllerOptions) {
    this.#options = options;
  }

  getState = () => this.#state;

  subscribe = (listener: () => void) => {
    this.#listeners.add(listener);
    return () => {
      this.#listeners.delete(listener);
    };
  };

  connect = () => {
    this.#failedAttempts = 0;
    this.#set({ link: 'connecting' });
    this.#open('ros');
  };

  /** Leaves ROS alone and flies the drone inside this page. */
  flySimulator = () => {
    this.#hasMetRos = false;
    this.#open('browser');
  };

  disconnect = () => {
    this.#session += 1;
    this.#dropLink();
    this.#set({ link: 'disconnected' });
  };

  sendCommand = (text: string) => {
    // Nobody who types "stop" wants a mission planned for it.
    if (isStopRequest(text)) return this.emergencyStop();
    // A command for the simulator itself, such as SIMULATE:BATTERY:100.
    if (text.startsWith('SIMULATE:')) return this.#publish(text);

    if (!this.#link) {
      this.#reportNotSent();
      return false;
    }

    // Wait first, then send: the simulator answers before publish returns.
    const { commands } = this.#state;
    this.#set({
      commands: [
        ...commands,
        { id: commands.length + 1, text, sentAt: new Date() },
      ],
      pendingCommand: text,
      commandError: null,
    });
    clearTimeout(this.#planTimer);
    this.#planTimer = setTimeout(() => {
      this.#set({
        pendingCommand: null,
        commandError:
          'No plan came back after 30 seconds. Check that the LLM agent is running, then send it again.',
      });
    }, PLAN_TIMEOUT_MS);
    this.#publish(text);
    return true;
  };

  emergencyStop = () => {
    if (!this.#publish('EMERGENCY STOP')) return false;
    clearTimeout(this.#planTimer);
    this.#set({ pendingCommand: null, commandError: null });
    return true;
  };

  simulate = (scenario: string) => {
    this.#publish(`SIMULATE:${scenario}`);
  };

  setMode = (mode: ConnectionMode): Promise<void> => {
    const session = this.#session;
    if (!this.#link) return Promise.resolve();

    return this.#link.setMock(mode === 'mock').then(
      ({ success, message }) => {
        // The connection may have changed while the drone was answering.
        if (session !== this.#session) return;
        // After a refusal, do not ask for the same thing on every visit.
        this.#options.saveMode(success ? mode : this.#state.mode);
        this.#set(
          success ? { mode, modeNotice: null } : { modeNotice: message }
        );
      },
      (error: Error) => {
        if (session === this.#session) this.#set({ modeNotice: error.message });
      }
    );
  };

  #set(change: Partial<DroneState>) {
    this.#state = { ...this.#state, ...change };
    this.#listeners.forEach((listener) => listener());
  }

  #publish(data: string) {
    if (!this.#link) {
      this.#reportNotSent();
      return false;
    }
    this.#link.publish('/web_command', data);
    return true;
  }

  #reportNotSent() {
    this.#set({
      commandError: 'Not sent: there is no connection to the drone.',
    });
  }

  /** The planner ignores such a plan too, so it must not look active here. */
  #isFromBeforeStop(plan: Record<string, unknown>) {
    const sentAt = typeof plan.sent_at === 'number' ? plan.sent_at : 0;
    return sentAt <= this.#stoppedAt;
  }

  #dropLink() {
    clearTimeout(this.#retryTimer);
    clearTimeout(this.#planTimer);
    this.#link?.close();
    this.#link = null;
    const lostCommand = this.#state.pendingCommand !== null;
    this.#set({
      ...NO_CONTACT,
      pendingCommand: null,
      ...(lostCommand && {
        commandError: 'The connection dropped before a plan came back.',
      }),
    });
  }

  #open(source: DroneState['source']) {
    this.#session += 1;
    this.#dropLink();
    const session = this.#session;

    const openLink =
      source === 'ros' ? this.#options.openRos : this.#options.openSimulator;
    openLink({
      onOpen: (link) => {
        if (session !== this.#session) {
          link.close();
          return;
        }
        this.#link = link;
        this.#failedAttempts = 0;
        if (source === 'ros') this.#hasMetRos = true;
        // Another drone starts with a clean map, and in the page it is always
        // another one.
        const isSameDrone = source === 'ros' && this.#state.source === 'ros';
        if (!isSameDrone) this.#stoppedAt = -Infinity;
        this.#set({
          link: 'connected',
          source,
          ...(!isSameDrone && { plan: null, waypoints: [], trail: [] }),
        });
        this.#listen(link, session);
        // The drone in the page is never real, whatever was flying before.
        if (source === 'browser') this.#set({ mode: 'mock', modeNotice: null });
        else void this.setMode(this.#options.loadMode());
      },
      onClose: () => {
        if (session !== this.#session) return;
        this.#session += 1;
        this.#link = null;
        this.#dropLink();
        if (!this.#hasMetRos) {
          this.#open('browser');
          return;
        }
        this.#set({ link: 'retrying' });
        const delay = Math.min(1000 * 2 ** this.#failedAttempts, MAX_RETRY_MS);
        this.#failedAttempts += 1;
        this.#retryTimer = setTimeout(() => this.#open('ros'), delay);
      },
    });
  }

  #listen(link: DroneLink, session: number) {
    const on = (
      topic: string,
      type: string,
      handle: (message: unknown) => void
    ) =>
      link.subscribe(topic, type, (message) => {
        if (session === this.#session) handle(message);
      });

    on('/navigation/battery_level', 'std_msgs/Float32', (message) => {
      const battery = Math.round((message as { data: number }).data);
      if (battery !== this.#state.battery) this.#set({ battery });
    });

    on('/navigation/armed', 'std_msgs/Bool', (message) => {
      const armed = (message as { data: boolean }).data;
      if (armed !== this.#state.armed) this.#set({ armed });
    });

    on('/navigation/current_position', 'geometry_msgs/Point', (message) => {
      const { x, y, z } = message as Position;
      const position = { x, y, z };
      const { trail } = this.#state;
      const last = trail.at(-1);
      const hasMoved =
        !last || Math.hypot(x - last.x, y - last.y) >= TRAIL_SPACING;
      this.#set({
        position,
        ...(hasMoved && {
          trail: [...trail.slice(1 - MAX_TRAIL_POINTS), position],
        }),
      });
    });

    on('/navigation/status', 'std_msgs/String', (message) => {
      const status = parseJson(message);
      // Other actions carry a `mode` that is not a flight mode.
      if (status?.action === 'mode_change' && typeof status.mode === 'string') {
        this.#set({ flightMode: status.mode });
      }
    });

    on('/navigation/waypoint', 'geometry_msgs/Point', (message) => {
      const { x, y, z } = message as Position;
      const { waypoints } = this.#state;
      const number = (waypoints.at(-1)?.number ?? 0) + 1;
      this.#set({
        waypoints: [...waypoints.slice(1 - MAX_WAYPOINTS), { x, y, z, number }],
      });
    });

    on('/mission_status', 'std_msgs/String', (message) => {
      const status = parseJson(message);
      if (!status) return;
      this.#set({
        mission: {
          state: String(status.state ?? 'UNKNOWN'),
          message: String(status.message ?? ''),
        },
      });
    });

    on('/emergency_stop', 'std_msgs/Float64', (message) => {
      this.#stoppedAt = (message as { data: number }).data;
      // Also when another dashboard stopped it: our plan will not count.
      clearTimeout(this.#planTimer);
      this.#set({ pendingCommand: null, commandError: null });
    });

    on('/mission_plan', 'std_msgs/String', (message) => {
      const plan = parseJson(message);
      if (!plan || this.#isFromBeforeStop(plan)) return;
      // A late plan for an older command does not end the wait for this one.
      const lastCommand = this.#state.commands.at(-1)?.text;
      const isAwaited =
        plan.command === undefined || plan.command === lastCommand;
      if (isAwaited) clearTimeout(this.#planTimer);
      // A new plan starts a new flight: the old route no longer applies.
      this.#set({
        plan: plan as unknown as MissionPlan,
        waypoints: [],
        trail: [],
        ...(isAwaited && { pendingCommand: null, commandError: null }),
      });
    });
  }
}
