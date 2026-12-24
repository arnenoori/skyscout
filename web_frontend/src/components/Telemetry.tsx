'use client';

import { useDrone } from '@/lib/drone/drone-context';
import { cn } from '@/lib/utils';

/** Shown until the drone has reported a value. */
const NO_VALUE = '–';
/** The drone will not take off below this, and flies home soon after. */
const LOW_BATTERY = 25;

const MODES: Record<string, string> = {
  GUIDED: 'Flying',
  RTL: 'Flying home',
  LAND: 'Landing',
};

export function Telemetry() {
  const battery = useDrone((state) => state.battery);
  const position = useDrone((state) => state.position);
  const isLow = battery !== null && battery < LOW_BATTERY;

  return (
    <dl className="mt-3 flex flex-wrap justify-between gap-x-2 max-[359px]:gap-x-1 whitespace-nowrap text-sm tabular-nums max-[359px]:text-xs  sm:px-1">
      <Reading label="Battery" className={cn(isLow && 'text-alert')}>
        {battery === null ? NO_VALUE : `${battery}%`}
        {isLow && <span className="max-sm:sr-only"> low</span>}
      </Reading>
      <Reading
        label={
          <>
            Alt<span className="max-sm:sr-only">itude</span>
          </>
        }
      >
        {position ? `${position.z.toFixed(1)} m` : NO_VALUE}
      </Reading>
      <Reading label="Position" hideLabelOnPhone>
        {position ? `${metres(position.x)}, ${metres(position.y)} m` : NO_VALUE}
      </Reading>
      <FlightMode />
    </dl>
  );
}

function FlightMode() {
  const armed = useDrone((state) => state.armed);
  const flightMode = useDrone((state) => state.flightMode);
  let text = NO_VALUE;
  if (armed === false) text = 'On the ground';
  else if (armed) text = MODES[flightMode ?? ''] ?? flightMode ?? 'Armed';

  return (
    <Reading label="Mode" hideLabelOnPhone>
      {text}
    </Reading>
  );
}

function Reading({
  label,
  hideLabelOnPhone = false,
  className,
  children,
}: {
  label: React.ReactNode;
  hideLabelOnPhone?: boolean;
  className?: string;
  children: React.ReactNode;
}) {
  return (
    <div className={cn('flex gap-1.5', className)}>
      <dt
        className={cn(
          'text-muted-foreground',
          hideLabelOnPhone && 'max-sm:sr-only'
        )}
      >
        {label}
      </dt>
      <dd>{children}</dd>
    </div>
  );
}

/** Whole metres with a real minus sign, and never "-0". */
function metres(value: number) {
  const rounded = Math.round(value);
  return rounded < 0 ? `−${-rounded}` : `${Math.abs(rounded)}`;
}
