'use client';

import type { ReactNode } from 'react';
import {
  createContext,
  use,
  useEffect,
  useState,
  useSyncExternalStore,
} from 'react';
import { DroneController, INITIAL_STATE } from './controller';
import { openSimulator } from '../simulator/simulator';
import { openRosbridge } from './rosbridge';
import type { DroneState } from './types';

const MODE_KEY = 'skyscout-connection-mode';

const DroneContext = createContext<DroneController | null>(null);

function createController() {
  return new DroneController({
    openRos: openRosbridge,
    openSimulator,
    loadMode: () =>
      localStorage.getItem(MODE_KEY) === 'real' ? 'real' : 'mock',
    saveMode: (mode) => localStorage.setItem(MODE_KEY, mode),
  });
}

export function DroneProvider({ children }: { children: ReactNode }) {
  const [controller] = useState(createController);

  useEffect(() => {
    controller.connect();
    return controller.disconnect;
  }, [controller]);

  return <DroneContext value={controller}>{children}</DroneContext>;
}

export function useDroneController() {
  const controller = use(DroneContext);
  if (!controller) {
    throw new Error('useDroneController must be used within a DroneProvider');
  }
  return controller;
}

/** Re-renders only when the selected value changes. */
export function useDrone<T>(select: (state: DroneState) => T): T {
  const controller = useDroneController();
  return useSyncExternalStore(
    controller.subscribe,
    () => select(controller.getState()),
    () => select(INITIAL_STATE)
  );
}
