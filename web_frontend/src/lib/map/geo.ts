import type { Position } from '../drone/types';

export type LngLat = [longitude: number, latitude: number];

const METRES_PER_DEGREE = 111_000;

/** Turns metres from home into a place on the map. */
export function toLngLat(
  { x, y }: Pick<Position, 'x' | 'y'>,
  [homeLng, homeLat]: LngLat
): LngLat {
  const lngScale = Math.cos((homeLat * Math.PI) / 180);
  return [
    homeLng + x / (METRES_PER_DEGREE * lngScale),
    homeLat + y / METRES_PER_DEGREE,
  ];
}
