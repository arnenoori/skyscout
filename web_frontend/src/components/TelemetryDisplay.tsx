'use client';

import React from 'react';
import { Battery, Navigation, Radio, Zap } from 'lucide-react';
import { Card, CardContent, CardHeader, CardTitle } from '@/components/ui/card';
import { Badge } from '@/components/ui/badge';
import { useDrone } from '@/lib/drone/drone-context';

/** Shown until the drone has reported a value. */
const NO_VALUE = '–';

function metres(value: number | undefined) {
  return value === undefined ? NO_VALUE : `${value.toFixed(1)}m`;
}

function getBatteryColor(level: number | null) {
  if (level === null) return 'text-muted-foreground';
  if (level > 60) return 'text-green-500';
  if (level > 30) return 'text-yellow-500';
  return 'text-red-500';
}

export function TelemetryDisplay() {
  const connected = useDrone((state) => state.link === 'connected');
  const connectionMode = useDrone((state) => state.mode);
  const battery = useDrone((state) => state.battery);
  const position = useDrone((state) => state.position);
  const armed = useDrone((state) => state.armed);
  const flightMode = useDrone((state) => state.flightMode);

  return (
    <Card className={connectionMode === 'mock' ? 'border-yellow-500/50' : ''}>
      <CardHeader>
        <CardTitle className="text-lg flex items-center justify-between">
          <span>Telemetry</span>
          {connectionMode === 'mock' && (
            <Badge variant="warning" className="text-xs">
              MOCK
            </Badge>
          )}
        </CardTitle>
      </CardHeader>
      <CardContent className="grid grid-cols-2 gap-4">
        <div className="flex items-center gap-2">
          <Battery className={`h-4 w-4 ${getBatteryColor(battery)}`} />
          <div>
            <p className="text-sm text-muted-foreground">Battery</p>
            <p className="font-semibold">
              {battery === null ? NO_VALUE : `${battery}%`}
            </p>
          </div>
        </div>

        <div className="flex items-center gap-2">
          <Navigation className="h-4 w-4 text-blue-500" />
          <div>
            <p className="text-sm text-muted-foreground">Altitude</p>
            <p className="font-semibold">{metres(position?.z)}</p>
          </div>
        </div>

        <div className="flex items-center gap-2">
          <Radio
            className={`h-4 w-4 ${connected ? 'text-green-500' : 'text-red-500'}`}
          />
          <div>
            <p className="text-sm text-muted-foreground">Status</p>
            <p className="font-semibold">
              {connected ? 'Connected' : 'Disconnected'}
            </p>
          </div>
        </div>

        <div className="flex items-center gap-2">
          <Zap
            className={`h-4 w-4 ${armed ? 'text-red-500' : 'text-gray-400'}`}
          />
          <div>
            <p className="text-sm text-muted-foreground">Mode</p>
            <p className="font-semibold">
              {armed === null
                ? NO_VALUE
                : armed
                  ? (flightMode ?? 'ARMED')
                  : 'DISARMED'}
            </p>
          </div>
        </div>

        <div className="col-span-2 mt-2">
          <p className="text-sm text-muted-foreground">Position</p>
          <p className="font-mono text-sm">
            X: {metres(position?.x)}, Y: {metres(position?.y)}, Z:{' '}
            {metres(position?.z)}
          </p>
        </div>
      </CardContent>
    </Card>
  );
}
