'use client';

import { Wifi, WifiOff, Loader2 } from 'lucide-react';
import { Button } from '@/components/ui/button';
import { Card, CardContent } from '@/components/ui/card';
import { useDrone, useDroneController } from '@/lib/drone/drone-context';

const LINK_TEXT = {
  connecting: 'Connecting…',
  retrying: 'Connection lost, trying again…',
  disconnected: 'Not connected',
};

export function ConnectionStatus() {
  const { connect, disconnect, flySimulator } = useDroneController();
  const link = useDrone((state) => state.link);
  const isSimulator = useDrone((state) => state.source === 'browser');
  const mode = useDrone((state) => state.mode);
  const connected = link === 'connected';
  const isConnecting = link === 'connecting';
  const flyingSimulator = connected && isSimulator;

  return (
    <Card>
      <CardContent className="p-4">
        <div className="flex items-center justify-between gap-4">
          <div className="flex items-center gap-3">
            {connected ? (
              <Wifi className="h-5 w-5 shrink-0 text-green-500" />
            ) : (
              <WifiOff className="h-5 w-5 shrink-0 text-red-500" />
            )}
            <div>
              <p className="font-medium">
                {flyingSimulator ? 'Simulated drone' : 'ROS connection'}
              </p>
              <p className="text-sm text-muted-foreground">
                {flyingSimulator
                  ? 'No ROS server answered, so this drone flies inside the page.'
                  : connected
                    ? `Connected (${mode} mode)`
                    : LINK_TEXT[link]}
              </p>
            </div>
          </div>

          <div className="flex gap-2">
            {link === 'retrying' && (
              <Button onClick={flySimulator} variant="outline" size="sm">
                Use a simulated drone
              </Button>
            )}
            {connected && !isSimulator ? (
              <Button onClick={disconnect} variant="outline" size="sm">
                Disconnect
              </Button>
            ) : (
              <Button
                onClick={connect}
                disabled={isConnecting}
                variant={flyingSimulator ? 'outline' : 'default'}
                size="sm"
              >
                {isConnecting && <Loader2 className="animate-spin" />}
                {flyingSimulator ? 'Connect to ROS' : 'Connect'}
              </Button>
            )}
          </div>
        </div>

        {!isConnecting && (!connected || isSimulator) && (
          <div className="mt-3 text-xs text-muted-foreground">
            <p>To fly the ROS drone, make sure rosbridge is running:</p>
            <code className="mt-1 block rounded bg-muted p-1">
              ros2 launch rosbridge_server rosbridge_websocket_launch.xml
            </code>
          </div>
        )}
      </CardContent>
    </Card>
  );
}
