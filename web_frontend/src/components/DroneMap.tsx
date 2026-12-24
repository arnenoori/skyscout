'use client';

import { useEffect, useRef, useState, useSyncExternalStore } from 'react';
import {
  Home,
  LocateFixed,
  Maximize2,
  Minimize2,
  Minus,
  Plus,
} from 'lucide-react';
import { useTheme } from 'next-themes';
import { Button } from '@/components/ui/button';
import { useDroneController } from '@/lib/drone/drone-context';
import { cn } from '@/lib/utils';
import type { LngLat } from '@/lib/map/geo';
import type { MapTheme, MapView } from '@/lib/map/map-view';

const SAN_FRANCISCO: LngLat = [-122.4194, 37.7749];

function subscribeToFullscreen(onChange: () => void) {
  document.addEventListener('fullscreenchange', onChange);
  return () => document.removeEventListener('fullscreenchange', onChange);
}

export function DroneMap() {
  const container = useRef<HTMLDivElement>(null);
  const controller = useDroneController();
  const { resolvedTheme } = useTheme();
  const theme: MapTheme = resolvedTheme === 'light' ? 'light' : 'dark';
  const shownTheme = useRef(theme);
  const [map, setMap] = useState<MapView | 'failed' | null>(null);
  const view = map === 'failed' ? null : map;

  useEffect(() => {
    let isGone = false;
    let cleanUp = () => {};

    // MapLibre is most of the JavaScript here, so it loads after first paint.
    const showMap = ({ MapView }: typeof import('@/lib/map/map-view')) => {
      if (isGone) return;
      const view = new MapView(container.current!, {
        theme: shownTheme.current,
        home: SAN_FRANCISCO,
        state: controller.getState(),
      });
      const unsubscribe = controller.subscribe(() =>
        view.show(controller.getState())
      );
      cleanUp = () => {
        unsubscribe();
        view.destroy();
      };
      setMap(view);
      navigator.geolocation?.getCurrentPosition(({ coords }) => {
        if (!isGone) view.setHome([coords.longitude, coords.latitude]);
      });
    };
    import('@/lib/map/map-view').then(showMap).catch(() => setMap('failed'));

    return () => {
      isGone = true;
      cleanUp();
    };
  }, [controller]);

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
      <MapControls map={view} />
    </>
  );
}

function MapControls({ map }: { map: MapView | null }) {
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
