'use client';

import { useRef } from 'react';
import { CommandBar } from '@/components/CommandBar';
import { DroneMap } from '@/components/DroneMap';
import { MissionPanel } from '@/components/MissionPanel';
import { OptionsMenu } from '@/components/OptionsMenu';
import { Telemetry } from '@/components/Telemetry';
import { ThemeToggle } from '@/components/ThemeToggle';
import { useDrone } from '@/lib/drone/drone-context';
import { cn } from '@/lib/utils';

export function Dashboard() {
  const commandInput = useRef<HTMLInputElement>(null);
  const isSimulated = useDrone((state) => state.mode === 'mock');

  const fillCommand = (text: string) => {
    const input = commandInput.current;
    if (!input) return;
    input.value = text;
    input.focus();
  };

  return (
    <div className="flex h-dvh flex-col">
      <header className="flex h-14 shrink-0 items-center gap-2 pl-3 pr-1 max-[359px]:gap-1 max-[359px]:pl-2 sm:gap-3 sm:pl-4 sm:pr-2">
        <h1 className="text-lg font-semibold text-brand">SkyScout</h1>
        {isSimulated && (
          <p className="whitespace-nowrap rounded-sm bg-simulation px-1.5 max-[359px]:px-1 py-0.5 sm:px-2 text-xs font-semibold text-simulation-foreground">
            SIMULATION MODE
          </p>
        )}
        <div className="ml-auto flex">
          <ThemeToggle />
          <OptionsMenu />
        </div>
      </header>

      <main
        className={cn(
          'flex min-h-0 flex-1 flex-col border-y sm:relative',
          isSimulated && 'border-2 border-simulation'
        )}
      >
        <div className="relative min-h-0 flex-1 bg-muted">
          <DroneMap />
        </div>
        <MissionPanel onPickExample={fillCommand} />
      </main>

      <footer className="shrink-0 px-3 pb-[max(0.75rem,env(safe-area-inset-bottom))] pt-3 sm:px-4">
        <div className="mx-auto max-w-3xl">
          <CommandBar inputRef={commandInput} />
          <Telemetry />
        </div>
      </footer>
    </div>
  );
}
