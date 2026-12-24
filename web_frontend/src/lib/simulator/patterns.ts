import type { Position } from '../drone/types.ts';

/**
 * The flight patterns of ros_ws/src/mission_planner/mission_planner/node.py.
 * test/parity.test.ts compares the two point by point.
 */
const PATTERNS: Record<string, (radius: number, z: number) => Position[]> = {
  grid(radius, z) {
    const spacing = 20;
    const lines = Math.trunc((radius * 2) / spacing);
    return Array.from({ length: lines }, (_, i) => {
      const y = -radius + i * spacing;
      const start = i % 2 === 0 ? -radius : radius;
      return [
        { x: start, y, z },
        { x: -start, y, z },
      ];
    }).flat();
  },

  spiral(radius, z) {
    const points = 20;
    return Array.from({ length: points }, (_, i) => {
      const angle = (i * 2 * Math.PI) / 5;
      const r = (i / points) * radius;
      return { x: r * Math.cos(angle), y: r * Math.sin(angle), z };
    });
  },

  perimeter(radius, z) {
    return [
      { x: -radius, y: -radius, z },
      { x: radius, y: -radius, z },
      { x: radius, y: radius, z },
      { x: -radius, y: radius, z },
      { x: -radius, y: -radius, z },
    ];
  },

  zigzag(radius, z) {
    const spacing = 10;
    const step = 20;
    const lines = Math.trunc((radius * 2) / spacing);
    const perLine = Math.floor((radius * 2) / step) + 1;
    return Array.from({ length: lines }, (_, i) => {
      const y = -radius + i * spacing;
      const direction = i % 2 === 0 ? 1 : -1;
      return Array.from({ length: perLine }, (_, j) => ({
        x: direction * (-radius + j * step),
        y,
        z,
      }));
    }).flat();
  },

  circle: (radius, z) => ring(radius, z, 36),
  polygon: (radius, z) => ring(radius, z, 6),
};

/** Points around home, with the first one repeated to close the loop. */
function ring(radius: number, z: number, sides: number): Position[] {
  return Array.from({ length: sides + 1 }, (_, i) => {
    const angle = (i * 2 * Math.PI) / sides;
    return { x: radius * Math.cos(angle), y: radius * Math.sin(angle), z };
  });
}

export function patternWaypoints(
  pattern: string,
  radius: number,
  altitude: number
): Position[] {
  return PATTERNS[pattern]?.(radius, altitude) ?? [{ x: 0, y: 0, z: altitude }];
}
