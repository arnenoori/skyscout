'use client';

import React from 'react';
import { Plane, Cpu } from 'lucide-react';
import { Badge } from '@/components/ui/badge';
import { Switch } from '@/components/ui/switch';
import { useDrone, useDroneController } from '@/lib/drone/drone-context';

export function ConnectionModeSelector() {
  const { setMode } = useDroneController();
  const connectionMode = useDrone((state) => state.mode);
  const connected = useDrone((state) => state.link === 'connected');
  const notice = useDrone((state) => state.modeNotice);
  const isMock = connectionMode === 'mock';

  const handleToggle = (checked: boolean) => {
    void setMode(checked ? 'real' : 'mock');
  };

  return (
    <div className="flex flex-wrap items-center gap-x-3 gap-y-1">
      <div className="flex items-center gap-2">
        <Cpu
          className={`h-4 w-4 ${isMock ? 'text-primary' : 'text-muted-foreground'}`}
        />
        <span
          className={`text-sm ${isMock ? 'font-medium' : 'text-muted-foreground'}`}
        >
          Mock
        </span>
      </div>

      <Switch
        checked={!isMock}
        onCheckedChange={handleToggle}
        disabled={!connected}
      />

      <div className="flex items-center gap-2">
        <Plane
          className={`h-4 w-4 ${!isMock ? 'text-primary' : 'text-muted-foreground'}`}
        />
        <span
          className={`text-sm ${!isMock ? 'font-medium' : 'text-muted-foreground'}`}
        >
          Real
        </span>
      </div>

      {isMock && (
        <Badge variant="warning" className="whitespace-nowrap sm:ml-2">
          SIMULATION MODE
        </Badge>
      )}
      <p
        role="status"
        className="basis-full text-xs text-muted-foreground empty:hidden"
      >
        {notice}
      </p>
    </div>
  );
}
