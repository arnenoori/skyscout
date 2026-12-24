export interface Position {
  x: number;
  y: number;
  z: number;
}

export interface Waypoint extends Position {
  /** Place in the mission, counted from 1. */
  number: number;
}

export interface MissionPlan {
  mission_type: string;
  target_description: string;
  flight_pattern: string;
  parameters?: {
    altitude: number;
    speed: number;
    coverage_area?: { radius?: number };
  };
  /** When the sentence was sent, on the drone's clock. */
  sent_at?: number;
  /** Set by the simulator in the browser: the template it matched, if any. */
  matched_template?: string | null;
}

export type ConnectionMode = 'mock' | 'real';

/**
 * What the dashboard needs from a drone: rosbridge topics, and the one service
 * that switches between the mock and the real drone.
 */
export interface DroneLink {
  publish(topic: string, data: string): void;
  subscribe(
    topic: string,
    messageType: string,
    onMessage: (message: unknown) => void
  ): void;
  /** Rejects when no answer comes back, which is not the same as a refusal. */
  setMock(mock: boolean): Promise<{ success: boolean; message: string }>;
  close(): void;
}

export interface LinkEvents {
  onOpen(link: DroneLink): void;
  /** Fires when an open link drops, and when a link never opens. */
  onClose(): void;
}

export interface DroneState {
  link: 'connecting' | 'connected' | 'retrying' | 'disconnected';
  /** Where the drone lives: behind a ROS server, or inside this page. */
  source: 'ros' | 'browser';
  mode: ConnectionMode;
  /** Why the drone refused the last mode switch. */
  modeNotice: string | null;
  /** Null until the drone has reported a value on this connection. */
  battery: number | null;
  position: Position | null;
  armed: boolean | null;
  flightMode: string | null;
  mission: { state: string; message: string } | null;
  plan: MissionPlan | null;
  waypoints: Waypoint[];
  trail: Position[];
  commands: Array<{ id: number; text: string; sentAt: Date }>;
  /** The command that is still waiting for a plan. */
  pendingCommand: string | null;
  commandError: string | null;
}
