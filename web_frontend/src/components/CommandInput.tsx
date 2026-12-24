'use client';

import React, { useState } from 'react';
import {
  Building2,
  Car,
  Search,
  Send,
  Shield,
  Siren,
  Sprout,
  Square,
} from 'lucide-react';
import { Button } from '@/components/ui/button';
import { Input } from '@/components/ui/input';
import { Card, CardContent } from '@/components/ui/card';
import { useDrone, useDroneController } from '@/lib/drone/drone-context';

const EXAMPLE_COMMANDS = [
  {
    label: 'Search: "Find missing person"',
    command: 'Search for missing person in the park using spiral pattern',
    Icon: Search,
  },
  {
    label: 'Inspect: "Check building roof"',
    command: 'Inspect the building roof for damage',
    Icon: Building2,
  },
  {
    label: 'Count: "Count vehicles"',
    command: 'Count cars in the parking lot',
    Icon: Car,
  },
  {
    label: 'Patrol: "Security check"',
    command: 'Patrol the property perimeter for security',
    Icon: Shield,
  },
  {
    label: 'Emergency: "Rapid response"',
    command: 'Emergency response to GPS coordinates 37.7749, -122.4194',
    Icon: Siren,
  },
  {
    label: 'Survey: "Check crops"',
    command: 'Survey the agricultural field for crop health',
    Icon: Sprout,
  },
];

export function CommandInput() {
  const [command, setCommand] = useState('');
  const { sendCommand, emergencyStop } = useDroneController();
  const connected = useDrone((state) => state.link === 'connected');
  const isWaiting = useDrone((state) => state.pendingCommand !== null);
  const error = useDrone((state) => state.commandError);

  const handleSubmit = (e: React.FormEvent) => {
    e.preventDefault();
    if (!command.trim() || !connected || isWaiting) return;
    if (sendCommand(command.trim())) setCommand('');
  };

  return (
    <Card>
      <CardContent className="p-4">
        <form onSubmit={handleSubmit} className="flex gap-2">
          <Input
            type="text"
            placeholder="Tell the drone what to do... (e.g., 'Find all red cars in the area')"
            value={command}
            onChange={(e) => setCommand(e.target.value)}
            disabled={!connected || isWaiting}
            className="flex-1"
          />
          <Button
            type="submit"
            disabled={!connected || isWaiting || !command.trim()}
            size="icon"
          >
            {isWaiting ? (
              <div className="h-4 w-4 animate-spin rounded-full border-2 border-current border-t-transparent" />
            ) : (
              <Send className="h-4 w-4" />
            )}
          </Button>
          <Button
            type="button"
            variant="destructive"
            size="icon"
            onClick={emergencyStop}
            disabled={!connected}
            title="Emergency Stop"
          >
            <Square className="h-4 w-4" />
          </Button>
        </form>
        <p
          role="status"
          className="mt-2 text-sm text-muted-foreground empty:hidden"
        >
          {error ??
            (isWaiting
              ? 'Waiting for a mission plan…'
              : !connected && 'Connect to a drone to send commands')}
        </p>

        {/* Example Commands */}
        <div className="mt-4 space-y-2">
          <p className="text-sm text-muted-foreground">Example commands:</p>
          <div className="grid grid-cols-2 gap-2">
            {EXAMPLE_COMMANDS.map(
              ({ label, command: exampleCommand, Icon }) => (
                <button
                  key={label}
                  type="button"
                  onClick={() => setCommand(exampleCommand)}
                  className="flex items-center gap-2 rounded p-2 text-left text-xs transition-colors hover:bg-muted"
                  disabled={!connected}
                >
                  <Icon className="h-3.5 w-3.5 shrink-0 text-muted-foreground" />
                  <span>{label}</span>
                </button>
              )
            )}
          </div>
        </div>
      </CardContent>
    </Card>
  );
}
