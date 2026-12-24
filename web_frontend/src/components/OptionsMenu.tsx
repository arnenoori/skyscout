'use client';

import { useId, useState } from 'react';
import {
  BatteryFull,
  BatteryLow,
  type LucideIcon,
  Octagon,
  SatelliteDish,
  SlidersHorizontal,
  Wind,
} from 'lucide-react';
import { Button } from '@/components/ui/button';
import { Switch } from '@/components/ui/switch';
import { useDrone, useDroneController } from '@/lib/drone/drone-context';

const SCENARIOS: Array<{
  label: string;
  command: string;
  result: string;
  Icon: LucideIcon;
}> = [
  {
    label: 'Low battery',
    command: 'BATTERY:15',
    result: 'Battery set to 15%. A drone in the air flies home.',
    Icon: BatteryLow,
  },
  {
    label: 'GPS loss',
    command: 'GPS:LOST',
    result: 'GPS lost. A drone in the air lands where it is.',
    Icon: SatelliteDish,
  },
  {
    label: 'Strong wind',
    command: 'WIND:STRONG',
    result: 'The simulated drone does not react to wind yet.',
    Icon: Wind,
  },
  {
    label: 'Obstacle',
    command: 'OBSTACLE:AHEAD',
    result: 'Obstacle ahead. The drone holds, then lands after 30 seconds.',
    Icon: Octagon,
  },
  {
    label: 'Full battery',
    command: 'BATTERY:100',
    result: 'Battery set to 100%. The drone can take off again.',
    Icon: BatteryFull,
  },
];

const ROS_LINK = {
  connecting: 'Looking for a ROS server…',
  connected: 'Connected to ROS',
  retrying: 'Lost the ROS server, trying again…',
  disconnected: 'Disconnected from ROS',
};

export function OptionsMenu() {
  const menuId = useId();
  const isSimulated = useDrone((state) => state.mode === 'mock');

  return (
    <>
      <Button
        variant="ghost"
        popoverTarget={menuId}
        title="Options"
        className="px-3.5 sm:px-3"
      >
        <SlidersHorizontal />
        <span className="max-sm:sr-only">Options</span>
      </Button>
      <section
        id={menuId}
        popover="auto"
        aria-label="Options"
        className="inset-auto right-2 top-16 m-0 max-h-[calc(100dvh-13rem)] w-80 max-w-[calc(100vw-1rem)] overflow-y-auto rounded-lg border bg-background p-4 text-sm text-foreground shadow-lg"
      >
        <Connection />
        {isSimulated && <Scenarios />}
      </section>
    </>
  );
}

function Connection() {
  const { connect, disconnect, setMode } = useDroneController();
  const switchId = useId();
  const link = useDrone((state) => state.link);
  const isReal = useDrone((state) => state.mode === 'real');
  const isInPage = useDrone((state) => state.source === 'browser');
  const notice = useDrone((state) => state.modeNotice);
  const isOnRos = link === 'connected' && !isInPage;

  return (
    <section>
      <div className="flex items-center justify-between gap-4">
        <p className="text-pretty">
          {isInPage && link === 'connected'
            ? 'No ROS server answered at localhost:9090'
            : ROS_LINK[link]}
        </p>
        {isOnRos ? (
          <Button onClick={disconnect}>Disconnect</Button>
        ) : (
          <Button onClick={connect} disabled={link === 'connecting'}>
            Connect
          </Button>
        )}
      </div>
      {!isOnRos && link !== 'connecting' && (
        <p className="mt-2 text-pretty text-muted-foreground">
          To start a ROS server:{' '}
          <code className="select-all break-words font-mono text-xs text-foreground">
            ros2 launch rosbridge_server rosbridge_websocket_launch.xml
          </code>
        </p>
      )}
      <div className="mt-3 flex items-center justify-between gap-4">
        <label htmlFor={switchId} className="flex-1 py-3">
          Fly the real drone
        </label>
        <Switch
          id={switchId}
          checked={isReal}
          onCheckedChange={(checked) => void setMode(checked ? 'real' : 'mock')}
          disabled={link !== 'connected'}
        />
      </div>
      <p
        role="status"
        className="text-pretty text-muted-foreground empty:hidden"
      >
        {notice}
      </p>
    </section>
  );
}

function Scenarios() {
  const { simulate } = useDroneController();
  const isConnected = useDrone((state) => state.link === 'connected');
  const [result, setResult] = useState<string | null>(null);

  return (
    <section className="mt-3 border-t pt-3">
      <h2 className="font-medium">Test the drone</h2>
      <div className="mt-2 grid grid-cols-2 gap-2">
        {SCENARIOS.map(({ label, command, result: outcome, Icon }) => (
          <Button
            key={label}
            disabled={!isConnected}
            onClick={() => {
              simulate(command);
              setResult(outcome);
            }}
            className="justify-start px-3 last:odd:col-span-2"
          >
            <Icon />
            {label}
          </Button>
        ))}
      </div>
      <p
        role="status"
        className="mt-2 text-pretty text-muted-foreground empty:hidden"
      >
        {result}
      </p>
    </section>
  );
}
