import type { Position } from '../drone/types.ts';

/** Same limits as navigation_bridge/mock_drone.py, compared in parity.test.ts. */
export const LIMITS = {
  maxAltitude: 120,
  maxDistance: 500,
  minBatteryToArm: 25,
  batteryToFlyHome: 20,
  batteryDrainPerSecond: 0.1,
  climbSpeed: 3,
  horizontalSpeed: 5,
};

type FlightMode = 'MANUAL' | 'GUIDED' | 'LAND' | 'RTL';

const HOME: Position = { x: 0, y: 0, z: 0 };

/** Flies in metres from home. Follows mock_drone.py. */
export class MockDrone {
  position = HOME;
  battery = 100;
  armed = false;
  mode: FlightMode = 'MANUAL';
  target: Position | null = null;

  get isComingDown() {
    return this.mode === 'LAND' || this.mode === 'RTL';
  }

  arm() {
    if (this.battery < LIMITS.minBatteryToArm) return false;
    this.armed = true;
    this.mode = 'GUIDED';
    return true;
  }

  takeOff(altitude: number) {
    this.target = {
      ...this.position,
      z: Math.min(altitude, LIMITS.maxAltitude),
    };
  }

  /** Refuses anything past the fence, or while the drone is coming down. */
  goTo({ x, y, z }: Position) {
    if (!this.armed || this.isComingDown) return false;
    if (Math.hypot(x, y) > LIMITS.maxDistance) return false;
    this.target = { x, y, z: Math.min(z, LIMITS.maxAltitude) };
    return true;
  }

  land() {
    this.target = { ...this.position, z: 0 };
    this.mode = 'LAND';
  }

  /** Home at this height. It comes down once it is there. */
  flyHome() {
    this.target = { ...HOME, z: this.position.z };
    this.mode = 'RTL';
  }

  /** An obstacle ahead: hold here, short of the target. */
  stopMoving() {
    this.target = null;
  }

  /** Moves the drone on. Returns true when it has just reached its target. */
  update(seconds: number) {
    if (this.armed) {
      const drained = LIMITS.batteryDrainPerSecond * seconds;
      this.battery = Math.max(0, this.battery - drained);
      if (this.battery < LIMITS.batteryToFlyHome && !this.isComingDown) {
        this.flyHome();
        // Report the flight home before a landing can follow.
        return false;
      }
    }
    if (!this.target) return false;

    this.position = moveTowards(this.position, this.target, seconds);
    const { x, y, z } = this.position;
    const reached =
      Math.hypot(this.target.x - x, this.target.y - y) <= 0.5 &&
      Math.abs(this.target.z - z) < 0.1;
    if (!reached) return false;

    if (this.mode === 'RTL') {
      this.land();
      return false;
    }
    this.target = null;
    if (this.mode === 'LAND') {
      this.armed = false;
      this.mode = 'MANUAL';
    }
    return true;
  }
}

function moveTowards(from: Position, to: Position, seconds: number): Position {
  const climb = LIMITS.climbSpeed * seconds;
  const z = from.z + Math.max(-climb, Math.min(climb, to.z - from.z));
  const distance = Math.hypot(to.x - from.x, to.y - from.y);
  const share =
    distance === 0
      ? 0
      : Math.min(1, (LIMITS.horizontalSpeed * seconds) / distance);
  return {
    x: from.x + (to.x - from.x) * share,
    y: from.y + (to.y - from.y) * share,
    z,
  };
}
