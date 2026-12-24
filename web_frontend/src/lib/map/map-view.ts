import maplibregl from 'maplibre-gl';
import 'maplibre-gl/dist/maplibre-gl.css';
import type { DroneState, Position, Waypoint } from '../drone/types';
import { GRID_SPACING, toLngLat, type LngLat } from './geo';

export type MapTheme = 'light' | 'dark';

const HOME: Position = { x: 0, y: 0, z: 0 };
/** Metres around home that fit on screen when there is no mission. */
const DEFAULT_RADIUS = 100;
const CREDITS_HEIGHT = 24;
/** From this width on, the mission panel lies over the map (Tailwind's sm). */
const WIDE = '(min-width: 640px)';
const TILES: Record<MapTheme, string> = {
  light:
    process.env.NEXT_PUBLIC_MAP_TILES_LIGHT ??
    'https://tiles.stadiamaps.com/tiles/alidade_smooth/{z}/{x}/{y}{ratio}.png',
  dark:
    process.env.NEXT_PUBLIC_MAP_TILES_DARK ??
    'https://tiles.stadiamaps.com/tiles/alidade_smooth_dark/{z}/{x}/{y}{ratio}.png',
};
const CREDIT =
  process.env.NEXT_PUBLIC_MAP_CREDIT ??
  '&copy; <a href="https://stadiamaps.com/">Stadia Maps</a> &copy; <a href="https://openmaptiles.org/">OpenMapTiles</a> &copy; <a href="https://www.openstreetmap.org/copyright">OpenStreetMap</a>';
/** A plain grid lies under the tiles and shows wherever they do not load. */
const GRID: Record<MapTheme, { ground: string; line: string }> = {
  light: { ground: '#f2f2f2', line: '#d4d4d4' },
  dark: { ground: '#262626', line: '#404040' },
};
const GRID_REACH = 1000;

const DRONE_ICON = `
  <svg viewBox="0 0 40 40" aria-hidden="true">
    <circle cx="20" cy="20" r="12" fill="currentColor" stroke="white" stroke-width="2" />
    <path d="M20 13.5 25.5 25 20 22.5 14.5 25Z" fill="white" />
  </svg>`;

function mapStyle(
  theme: MapTheme,
  home: LngLat
): maplibregl.StyleSpecification {
  const ratio = window.devicePixelRatio > 1 ? '@2x' : '';
  return {
    version: 8,
    sources: {
      grid: { type: 'geojson', data: gridLines(home) },
      tiles: {
        type: 'raster',
        tiles: [TILES[theme].replace('{ratio}', ratio)],
        tileSize: 256,
        maxzoom: 20,
        attribution: CREDIT,
      },
    },
    layers: [
      {
        id: 'ground',
        type: 'background',
        paint: { 'background-color': GRID[theme].ground },
      },
      {
        id: 'grid',
        type: 'line',
        source: 'grid',
        paint: { 'line-color': GRID[theme].line },
      },
      { id: 'tiles', type: 'raster', source: 'tiles' },
    ],
  };
}

function gridLines(home: LngLat): GeoJSON.Feature {
  const at = (x: number, y: number) => toLngLat({ x, y }, home);
  const steps = (GRID_REACH * 2) / GRID_SPACING + 1;
  const coordinates = Array.from({ length: steps }, (_, i) => {
    const offset = i * GRID_SPACING - GRID_REACH;
    return [
      [at(offset, -GRID_REACH), at(offset, GRID_REACH)],
      [at(-GRID_REACH, offset), at(GRID_REACH, offset)],
    ];
  }).flat();
  return {
    type: 'Feature',
    properties: {},
    geometry: { type: 'MultiLineString', coordinates },
  };
}

function line(coordinates: LngLat[]): GeoJSON.Feature {
  return {
    type: 'Feature',
    properties: {},
    geometry: { type: 'LineString', coordinates },
  };
}

/** Draws the drone, its trail and its waypoints. React never touches these. */
export class MapView {
  #map: maplibregl.Map;
  #drone: maplibregl.Marker;
  #waypointMarkers: maplibregl.Marker[] = [];
  #home: LngLat;
  #shown: DroneState;
  #lastPosition = HOME;

  constructor(
    container: HTMLElement,
    {
      theme,
      home,
      state,
      onTiles,
    }: {
      theme: MapTheme;
      home: LngLat;
      state: DroneState;
      /** Says whether there is a street map, and again if that changes. */
      onTiles: (haveLoaded: boolean) => void;
    }
  ) {
    this.#home = home;
    this.#shown = state;
    this.#map = new maplibregl.Map({
      container,
      style: mapStyle(theme, home),
      center: home,
      zoom: 17,
      attributionControl: { compact: true },
    });
    // On a phone the map credits fill the bottom, and the panel is elsewhere.
    this.#map.addControl(
      new maplibregl.ScaleControl(),
      window.matchMedia(WIDE).matches ? 'bottom-left' : 'top-left'
    );

    const element = document.createElement('div');
    element.className = 'drone-marker';
    element.innerHTML = DRONE_ICON;
    this.#drone = new maplibregl.Marker({ element })
      .setLngLat(home)
      .addTo(this.#map);

    // Also fires after a theme change, which drops everything but the tiles.
    this.#map.on('style.load', () => this.#addTrail());
    this.#watchTiles(onTiles);
    this.#drawAll();
    this.#fitMission(0);
  }

  destroy() {
    this.#map.remove();
  }

  setTheme(theme: MapTheme) {
    this.#map.setStyle(mapStyle(theme, this.#home));
  }

  setHome(home: LngLat) {
    this.#home = home;
    this.#map
      .getSource<maplibregl.GeoJSONSource>('grid')
      ?.setData(gridLines(home));
    this.#drawAll();
    this.#fitMission(0);
  }

  show(state: DroneState) {
    const before = this.#shown;
    this.#shown = state;
    if (state.position !== before.position || state.armed !== before.armed) {
      this.#drawDrone();
    }
    if (state.trail !== before.trail) this.#drawTrail();
    if (state.waypoints !== before.waypoints) this.#drawWaypoints();
    if (state.plan !== before.plan) this.#fitMission(500);
  }

  zoomIn = () => this.#map.zoomIn();
  zoomOut = () => this.#map.zoomOut();
  resetView = () => this.#fitMission(500);
  centreOnDrone = () => {
    this.#map.easeTo({
      center: toLngLat(this.#lastPosition, this.#home),
      bearing: 0,
      pitch: 0,
      zoom: Math.max(this.#map.getZoom(), 17),
      duration: 500,
    });
  };

  /** Failing tiles raise no error for every reason, so look at the result. */
  #watchTiles(onTiles: (haveLoaded: boolean) => void) {
    let haveLoaded: boolean | null = null;
    const report = (value: boolean) => {
      if (value === haveLoaded) return;
      haveLoaded = value;
      onTiles(value);
    };
    this.#map.on('sourcedata', ({ sourceId, tile }) => {
      if (sourceId === 'tiles' && tile?.state === 'loaded') report(true);
    });
    // A tile that fails on the network does not wake the map up by itself.
    this.#map.on('error', () => this.#map.triggerRepaint());
    this.#map.on('idle', () => {
      if (haveLoaded === null) report(false);
    });
  }

  #drawAll() {
    this.#drawDrone();
    this.#drawTrail();
    this.#drawWaypoints();
  }

  #drawDrone() {
    const { position, armed } = this.#shown;
    // Without contact, the drone stays where it was last seen.
    this.#lastPosition = position ?? this.#lastPosition;
    this.#drone.setLngLat(toLngLat(this.#lastPosition, this.#home));
    this.#drone.getElement().dataset.flying = String(armed === true);
  }

  #drawTrail() {
    const source = this.#map.getSource<maplibregl.GeoJSONSource>('trail');
    source?.setData(this.#trailLine());
  }

  #addTrail() {
    this.#map.addSource('trail', { type: 'geojson', data: this.#trailLine() });
    this.#map.addLayer({
      id: 'trail',
      type: 'line',
      source: 'trail',
      layout: { 'line-join': 'round', 'line-cap': 'round' },
      paint: { 'line-color': '#0ea5e9', 'line-width': 3 },
    });
  }

  #trailLine() {
    return line(this.#shown.trail.map((at) => toLngLat(at, this.#home)));
  }

  #drawWaypoints() {
    this.#waypointMarkers.forEach((marker) => marker.remove());
    const { waypoints } = this.#shown;
    this.#waypointMarkers = waypoints.map((waypoint) =>
      this.#waypointMarker(waypoint, waypoint === waypoints.at(-1))
    );
  }

  #waypointMarker(waypoint: Waypoint, isTarget: boolean) {
    const element = document.createElement('div');
    element.className = 'waypoint-marker';
    element.dataset.target = String(isTarget);
    element.textContent = String(waypoint.number);
    return new maplibregl.Marker({ element })
      .setLngLat(toLngLat(waypoint, this.#home))
      .addTo(this.#map);
  }

  /** Shows the whole area of the mission, clear of the panel and the buttons. */
  #fitMission(duration: number) {
    const radius =
      this.#shown.plan?.parameters?.coverage_area?.radius ?? DEFAULT_RADIUS;
    const reach = Math.max(radius, 50) * 1.05;
    const { clientHeight: height } = this.#map.getContainer();
    const isWide = window.matchMedia(WIDE).matches;
    const edge = Math.min(24, height / 8);
    this.#map.fitBounds(
      [
        toLngLat({ x: -reach, y: -reach }, this.#home),
        toLngLat({ x: reach, y: reach }, this.#home),
      ],
      {
        padding: {
          top: edge,
          bottom: edge + CREDITS_HEIGHT,
          left: isWide ? 360 : 12,
          right: isWide ? 80 : 12,
        },
        bearing: 0,
        pitch: 0,
        duration,
      }
    );
  }
}
