'use client';

import { useId, useState } from 'react';
import { ChevronDown } from 'lucide-react';
import { useDrone } from '@/lib/drone/drone-context';
import type { MissionPlan } from '@/lib/drone/types';
import { cn } from '@/lib/utils';

const EXAMPLES = [
  'Search for missing person in the park using spiral pattern',
  'Inspect the building roof for damage',
  'Count cars in the parking lot',
  'Patrol the property perimeter for security',
  'Emergency response to GPS coordinates 37.7749, -122.4194',
  'Survey the agricultural field for crop health',
];

export function MissionPanel({
  onPickExample,
}: {
  onPickExample: (text: string) => void;
}) {
  const bodyId = useId();
  const [isOpen, setIsOpen] = useState(true);
  const plan = useDrone((state) => state.plan);
  const examples = <Examples onPick={onPickExample} />;

  return (
    <section
      aria-label="Mission"
      className="flex max-h-[45%] shrink-0 flex-col border-t bg-background sm:absolute sm:left-4 sm:top-4 sm:max-h-[calc(100%-4rem)] sm:w-80 sm:rounded-lg sm:border-t-0 sm:shadow-md"
    >
      <Announcement />
      <button
        type="button"
        aria-expanded={isOpen}
        aria-controls={bodyId}
        onClick={() => setIsOpen((open) => !open)}
        className="flex min-h-12 shrink-0 items-center justify-between gap-3 rounded-lg px-4 py-2 text-left outline-none focus-visible:ring-2 focus-visible:ring-inset focus-visible:ring-brand"
      >
        <Headline />
        <ChevronDown
          aria-hidden
          className={cn(
            'size-4 shrink-0 text-muted-foreground transition-transform duration-150',
            isOpen && 'rotate-180'
          )}
        />
      </button>

      <div
        id={bodyId}
        hidden={!isOpen}
        className="min-h-0 overflow-y-auto overscroll-contain px-4 pb-3"
      >
        {plan ? (
          <>
            <Plan plan={plan} />
            <SentCommands />
            <Disclosure title="Examples">{examples}</Disclosure>
          </>
        ) : (
          <>
            {examples}
            <SentCommands />
          </>
        )}
      </div>
    </section>
  );
}

function Headline() {
  const link = useDrone((state) => state.link);
  const isWaiting = useDrone((state) => state.pendingCommand !== null);
  const mission = useDrone((state) => state.mission);
  const isFlying = useDrone((state) => state.armed === true);

  let text = mission?.message ?? 'Ready. Try one of these:';
  if (!mission && isFlying) text = 'In the air, no mission report yet';
  if (link === 'connecting') text = 'Looking for a drone…';
  else if (link !== 'connected') text = 'No contact with the drone';
  else if (isWaiting) text = 'Waiting for a plan…';

  return (
    <span className="text-pretty text-sm font-medium tabular-nums">{text}</span>
  );
}

/** Tells a screen reader about each new state, but not about each waypoint. */
function Announcement() {
  const text = useDrone(({ link, mission }) => {
    if (link !== 'connected') return 'No contact with the drone';
    if (mission?.state === 'EXECUTING') return 'Flying the mission';
    return mission?.message ?? '';
  });
  return (
    <p role="status" className="sr-only">
      {text}
    </p>
  );
}

function Plan({ plan }: { plan: MissionPlan }) {
  const state = useDrone(({ mission }) => mission?.state ?? null);
  const { parameters, matched_template: template } = plan;

  return (
    <>
      <dl className="grid grid-cols-[auto_1fr] gap-x-4 gap-y-1 text-sm">
        <Fact label="Mission">{sentenceCase(plan.mission_type)}</Fact>
        <Fact label="Target">{plan.target_description}</Fact>
        <Fact label="Pattern">{sentenceCase(plan.flight_pattern)}</Fact>
        {parameters && (
          <>
            <Fact label="Altitude">{round(parameters.altitude)} m</Fact>
            <Fact label="Speed">{round(parameters.speed)} m/s</Fact>
          </>
        )}
        {state && <Fact label="State">{sentenceCase(state)}</Fact>}
      </dl>
      {template !== undefined && (
        <p className="mt-2 text-pretty text-xs text-muted-foreground">
          {template
            ? `Keywords matched the ${template.replaceAll('_', ' ')} template.`
            : 'No template matched, so this is a plain grid search.'}{' '}
          With ROS, a language model writes the plan.
        </p>
      )}
    </>
  );
}

function Fact({
  label,
  children,
}: {
  label: string;
  children: React.ReactNode;
}) {
  return (
    <>
      <dt className="text-muted-foreground">{label}</dt>
      <dd className="min-w-0 tabular-nums [overflow-wrap:anywhere]">
        {children}
      </dd>
    </>
  );
}

function SentCommands() {
  const commands = useDrone((state) => state.commands);
  if (commands.length === 0) return null;

  return (
    <Disclosure title="Sent commands">
      <ol className="space-y-2 pb-2 text-sm">
        {commands.toReversed().map(({ id, text, sentAt }) => (
          <li key={id} className="flex justify-between gap-3">
            <span className="min-w-0 [overflow-wrap:anywhere]">{text}</span>
            <time
              dateTime={sentAt.toISOString()}
              className="shrink-0 tabular-nums text-muted-foreground"
            >
              {sentAt.toLocaleTimeString([], { timeStyle: 'short' })}
            </time>
          </li>
        ))}
      </ol>
    </Disclosure>
  );
}

function Examples({ onPick }: { onPick: (text: string) => void }) {
  return (
    <ul className="-mx-2">
      {EXAMPLES.map((example) => (
        <li key={example}>
          <button
            type="button"
            onClick={() => onPick(example)}
            className="min-h-11 w-full rounded-sm px-2 py-1.5 text-left text-sm text-muted-foreground outline-none transition-colors duration-150 hover:bg-muted hover:text-foreground focus-visible:ring-2 focus-visible:ring-inset focus-visible:ring-brand pointer-fine:min-h-9"
          >
            {example}
          </button>
        </li>
      ))}
    </ul>
  );
}

function Disclosure({
  title,
  children,
}: {
  title: string;
  children: React.ReactNode;
}) {
  return (
    <details className="group mt-2 border-t pt-1">
      <summary className="flex min-h-11 cursor-pointer items-center justify-between rounded-sm text-sm outline-none focus-visible:ring-2 focus-visible:ring-brand pointer-fine:min-h-9">
        {title}
        <ChevronDown
          aria-hidden
          className="size-4 text-muted-foreground transition-transform duration-150 group-open:rotate-180"
        />
      </summary>
      {children}
    </details>
  );
}

function sentenceCase(text: string) {
  return text.charAt(0).toUpperCase() + text.slice(1).toLowerCase();
}

function round(value: number) {
  return value.toLocaleString('en-US', { maximumFractionDigits: 1 });
}
