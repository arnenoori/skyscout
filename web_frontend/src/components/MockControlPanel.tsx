'use client';

import React from 'react';
import {
  AlertTriangle,
  Battery,
  BatteryFull,
  Navigation2,
  Wind,
} from 'lucide-react';
import { Card, CardContent, CardHeader, CardTitle } from '@/components/ui/card';
import { Button } from '@/components/ui/button';
import { useDrone, useDroneController } from '@/lib/drone/drone-context';

export function MockControlPanel() {
  const { simulate } = useDroneController();
  const connectionMode = useDrone((state) => state.mode);
  const connected = useDrone((state) => state.link === 'connected');

  if (connectionMode !== 'mock') {
    return null;
  }

  return (
    <Card className="border-yellow-500/50">
      <CardHeader>
        <CardTitle className="text-lg flex items-center gap-2">
          <AlertTriangle className="h-4 w-4 text-yellow-500" />
          Mock Simulation Controls
        </CardTitle>
      </CardHeader>
      <CardContent>
        <div className="grid grid-cols-2 gap-2">
          <Button
            variant="outline"
            size="sm"
            onClick={() => simulate('BATTERY:15')}
            disabled={!connected}
            className="justify-start"
          >
            <Battery className="h-4 w-4 mr-2" />
            Low Battery
          </Button>
          <Button
            variant="outline"
            size="sm"
            onClick={() => simulate('BATTERY:100')}
            disabled={!connected}
            className="justify-start"
          >
            <BatteryFull className="h-4 w-4 mr-2" />
            Full Battery
          </Button>
          <Button
            variant="outline"
            size="sm"
            onClick={() => simulate('GPS:LOST')}
            disabled={!connected}
            className="justify-start"
          >
            <Navigation2 className="h-4 w-4 mr-2" />
            GPS Loss
          </Button>
          <Button
            variant="outline"
            size="sm"
            onClick={() => simulate('WIND:STRONG')}
            disabled={!connected}
            className="justify-start"
          >
            <Wind className="h-4 w-4 mr-2" />
            Strong Wind
          </Button>
          <Button
            variant="outline"
            size="sm"
            onClick={() => simulate('OBSTACLE:AHEAD')}
            disabled={!connected}
            className="justify-start"
          >
            <AlertTriangle className="h-4 w-4 mr-2" />
            Obstacle
          </Button>
        </div>
        <p className="text-xs text-muted-foreground mt-3">
          Simulate various scenarios to test system behavior
        </p>
      </CardContent>
    </Card>
  );
}
