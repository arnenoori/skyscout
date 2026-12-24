'use client';

import React from 'react';
import { CheckCircle, Circle, AlertCircle, Loader2, Plane } from 'lucide-react';
import { Card, CardContent, CardHeader, CardTitle } from '@/components/ui/card';
import { useDrone } from '@/lib/drone/drone-context';

const StateIcon = ({ state }: { state: string }) => {
  switch (state) {
    case 'IDLE':
      return <Circle className="h-4 w-4 text-gray-400" />;
    case 'PLANNING':
      return <Loader2 className="h-4 w-4 text-blue-500 animate-spin" />;
    case 'EXECUTING':
      return <Plane className="h-4 w-4 text-yellow-500" />;
    case 'COMPLETED':
      return <CheckCircle className="h-4 w-4 text-green-500" />;
    case 'ABORTED':
      return <AlertCircle className="h-4 w-4 text-red-500" />;
    default:
      return <Circle className="h-4 w-4 text-gray-400" />;
  }
};

/** One decimal at most: the plan can hold numbers like 33.333333333333336. */
function formatNumber(value: number) {
  return value.toLocaleString('en-US', { maximumFractionDigits: 1 });
}

export function MissionStatus() {
  const armed = useDrone((state) => state.armed);
  const connected = useDrone((state) => state.link === 'connected');
  const missionPlan = useDrone((state) => state.plan);
  const lastReport = useDrone((state) => state.mission);
  const mission =
    lastReport ??
    (connected
      ? armed
        ? { state: 'UNKNOWN', message: 'In the air, no mission report yet' }
        : { state: 'IDLE', message: 'Waiting for a command' }
      : { state: 'UNKNOWN', message: 'No contact with the drone' });

  return (
    <Card>
      <CardHeader>
        <CardTitle className="text-lg flex items-center gap-2">
          <StateIcon state={mission.state} />
          Mission Status
        </CardTitle>
      </CardHeader>
      <CardContent>
        <div className="space-y-3">
          <div>
            <p className="text-sm text-muted-foreground">State</p>
            <p className="font-semibold">{mission.state}</p>
          </div>

          <div>
            <p className="text-sm text-muted-foreground">Message</p>
            <p className="text-sm">{mission.message}</p>
          </div>

          {missionPlan && (
            <>
              <div>
                <p className="text-sm text-muted-foreground">Mission Type</p>
                <p className="font-semibold capitalize">
                  {missionPlan.mission_type}
                </p>
              </div>

              <div>
                <p className="text-sm text-muted-foreground">Target</p>
                <p className="text-sm [overflow-wrap:anywhere]">
                  {missionPlan.target_description}
                </p>
              </div>

              <div>
                <p className="text-sm text-muted-foreground">Pattern</p>
                <p className="text-sm capitalize">
                  {missionPlan.flight_pattern}
                </p>
              </div>

              {missionPlan.matched_template !== undefined && (
                <p className="text-sm text-muted-foreground">
                  {missionPlan.matched_template
                    ? `Matched to the ${missionPlan.matched_template.replaceAll('_', ' ')} template by keywords.`
                    : 'No template matched, so this is a plain grid search.'}{' '}
                  A ROS server would ask a language model.
                </p>
              )}

              {missionPlan.parameters && (
                <div>
                  <p className="text-sm text-muted-foreground">Parameters</p>
                  <p className="text-sm">
                    Alt: {formatNumber(missionPlan.parameters.altitude)}m,
                    Speed: {formatNumber(missionPlan.parameters.speed)}m/s
                  </p>
                </div>
              )}
            </>
          )}
        </div>
      </CardContent>
    </Card>
  );
}
