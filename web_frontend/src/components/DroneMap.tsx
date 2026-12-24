'use client';

import {
  type RefObject,
  useEffect,
  useRef,
  useState,
  useSyncExternalStore,
} from 'react';
import {
  Home,
  Loader2,
  LocateFixed,
  MapPin,
  Maximize2,
  Minimize2,
  Minus,
  Plus,
} from 'lucide-react';
import { useTheme } from 'next-themes';
import { Button } from '@/components/ui/button';
import type { DroneController } from '@/lib/drone/controller';
import { useDroneController } from '@/lib/drone/drone-context';
import { cn } from '@/lib/utils';
import { GRID_SPACING, type LngLat } from '@/lib/map/geo';
import type { MapTheme, MapView } from '@/lib/map/map-view';

const SAN_FRANCISCO: LngLat = [-122.4194, 37.7749];

function subscribeToFullscreen(onChange: () => void) {
  document.addEventListener('fullscreenchange', onChange);
  return () => document.removeEventListener('fullscreenchange', onChange);
}

/** Loads MapLibre and hands over the map. Returns how to clean up. */
function startMap(
  container: HTMLElement,
  controller: DroneController,
  theme: RefObject<MapTheme>,
  onMap: (map: MapView | 'failed') => void,
  onNotice: (notice: string | null) => void
) {
  let isGone = false;
  let cleanUp = () => {};

  // MapLibre is most of the JavaScript here, so it loads after first paint.
  const showMap = ({ MapView }: typeof import('@/lib/map/map-view')) => {
    if (isGone) return;
    const view = new MapView(container, {
      theme: theme.current,
      home: SAN_FRANCISCO,
      state: controller.getState(),
      onTiles: (haveLoaded) =>
        onNotice(
          haveLoaded
            ? null
            : `No street map here. Each square is ${GRID_SPACING} metres.`
        ),
    });
    const unsubscribe = controller.subscribe(() =>
      view.show(controller.getState())
    );
    cleanUp = () => {
      unsubscribe();
      view.destroy();
    };
    onMap(view);
  };
  import('@/lib/map/map-view').then(showMap).catch(() => onMap('failed'));

  return () => {
    isGone = true;
    cleanUp();
  };
}

export function DroneMap() {
  const container = useRef<HTMLDivElement>(null);
  const controller = useDroneController();
  const { resolvedTheme } = useTheme();
  const theme: MapTheme = resolvedTheme === 'light' ? 'light' : 'dark';
  const shownTheme = useRef(theme);
  const [map, setMap] = useState<MapView | 'failed' | null>(null);
  const view = map === 'failed' ? null : map;
  const [notice, setNotice] = useState<string | null>(null);

  useEffect(
    () =>
      startMap(container.current!, controller, shownTheme, setMap, setNotice),
    [controller]
  );

  useEffect(() => {
    if (theme === shownTheme.current) return;
    shownTheme.current = theme;
    view?.setTheme(theme);
  }, [view, theme]);

  return (
    <>
      <div ref={container} className="size-full" />
      {map === 'failed' && (
        <div
          role="alert"
          className="absolute inset-0 flex flex-col items-center justify-center gap-3 text-sm"
        >
          <p>The map did not load.</p>
          <Button variant="primary" onClick={() => location.reload()}>
            Reload the page
          </Button>
        </div>
      )}
      <p
        role="status"
        className="absolute left-3 right-16 top-10 w-fit text-pretty rounded-sm bg-background px-3 py-1.5 text-sm shadow-md empty:hidden sm:bottom-10 sm:left-1/2 sm:right-auto sm:top-auto sm:-translate-x-1/2"
      >
        {notice}
      </p>
      <MapControls map={view} onNotice={setNotice} />
    </>
  );
}

function MapControls({
  map,
  onNotice,
}: {
  map: MapView | null;
  onNotice: (notice: string | null) => void;
}) {
  const [isLocating, setIsLocating] = useState(false);
  const isFullscreen = useSyncExternalStore(
    subscribeToFullscreen,
    () => document.fullscreenElement !== null,
    () => false
  );
  const canGoFullscreen = useSyncExternalStore(
    subscribeToFullscreen,
    () => document.fullscreenEnabled,
    () => false
  );
  const toggleFullscreen = () => {
    if (isFullscreen) void document.exitFullscreen();
    else void document.documentElement.requestFullscreen();
  };

  const moveHomeHere = () => {
    setIsLocating(true);
    onNotice(null);
    navigator.geolocation.getCurrentPosition(
      ({ coords }) => {
        setIsLocating(false);
        map?.setHome([coords.longitude, coords.latitude]);
      },
      () => {
        setIsLocating(false);
        onNotice('Your browser did not share a location.');
      },
      { timeout: 15_000 }
    );
  };

  return (
    <div className="absolute right-3 top-3 flex flex-col overflow-hidden rounded-lg bg-background shadow-md sm:right-4 sm:top-4">
      <MapButton label="Zoom in" onClick={map?.zoomIn} canPinch>
        <Plus />
      </MapButton>
      <MapButton label="Zoom out" onClick={map?.zoomOut} canPinch>
        <Minus />
      </MapButton>
      <MapButton label="Centre on the drone" onClick={map?.centreOnDrone}>
        <LocateFixed />
      </MapButton>
      <MapButton label="Reset the view" onClick={map?.resetView}>
        <Home />
      </MapButton>
      <MapButton
        label="Move the map to where I am"
        onClick={map && !isLocating ? moveHomeHere : undefined}
      >
        {isLocating ? <Loader2 className="animate-spin" /> : <MapPin />}
      </MapButton>
      {canGoFullscreen && (
        <MapButton
          label={isFullscreen ? 'Exit full screen' : 'Full screen'}
          onClick={toggleFullscreen}
        >
          {isFullscreen ? <Minimize2 /> : <Maximize2 />}
        </MapButton>
      )}
    </div>
  );
}

function MapButton({
  label,
  onClick,
  canPinch = false,
  children,
}: {
  label: string;
  onClick: (() => void) | undefined;
  /** Pinching does the same, so a short touch screen can do without. */
  canPinch?: boolean;
  children: React.ReactNode;
}) {
  return (
    <Button
      variant="ghost"
      aria-label={label}
      title={label}
      onClick={onClick}
      className={cn(
        'w-11 rounded-none px-0 focus-visible:ring-inset focus-visible:ring-offset-0 pointer-fine:w-10',
        canPinch && '[@media(max-height:700px)_and_(pointer:coarse)]:hidden'
      )}
    >
      {children}
    </Button>
  );
}
