'use client';

import React from 'react';
import { Wifi, WifiOff, Loader2 } from 'lucide-react';
import { Button } from '@/components/ui/button';
import { Card, CardContent } from '@/components/ui/card';
import { useDrone, useDroneController } from '@/lib/drone/drone-context';

export function ConnectionStatus() {
  const { connect, disconnect } = useDroneController();
  const link = useDrone((state) => state.link);
  const connectionMode = useDrone((state) => state.mode);
  const connected = link === 'connected';
  const isConnecting = link === 'connecting';

  return (
    <Card>
      <CardContent className="p-4">
        <div className="flex items-center justify-between">
          <div className="flex items-center gap-3">
            {connected ? (
              <Wifi className="h-5 w-5 text-green-500" />
            ) : (
              <WifiOff className="h-5 w-5 text-red-500" />
            )}
            <div>
              <p className="font-medium">ROS Connection</p>
              <p className="text-sm text-muted-foreground">
                {connected
                  ? `Connected (${connectionMode} mode)`
                  : link === 'retrying'
                    ? 'No answer, trying again…'
                    : 'Not connected'}
              </p>
            </div>
          </div>

          {!connected ? (
            <Button onClick={connect} disabled={isConnecting} size="sm">
              {isConnecting ? (
                <>
                  <Loader2 className="h-4 w-4 mr-2 animate-spin" />
                  Connecting…
                </>
              ) : (
                'Connect'
              )}
            </Button>
          ) : (
            <Button onClick={disconnect} variant="outline" size="sm">
              Disconnect
            </Button>
          )}
        </div>

        {!connected && !isConnecting && (
          <div className="mt-3 text-xs text-muted-foreground">
            <p>Make sure rosbridge is running:</p>
            <code className="block mt-1 p-1 bg-muted rounded">
              ros2 launch rosbridge_server rosbridge_websocket_launch.xml
            </code>
          </div>
        )}
      </CardContent>
    </Card>
  );
}
