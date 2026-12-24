'use client';

import type { FormEvent, RefObject } from 'react';
import { ArrowUp, Loader2, Square } from 'lucide-react';
import { Button } from '@/components/ui/button';
import { useDrone, useDroneController } from '@/lib/drone/drone-context';
import { isStopRequest } from '@/lib/drone/stop-request';

export function CommandBar({
  inputRef,
}: {
  inputRef: RefObject<HTMLInputElement | null>;
}) {
  const { sendCommand, emergencyStop } = useDroneController();
  const isWaiting = useDrone((state) => state.pendingCommand !== null);

  const handleSubmit = (event: FormEvent) => {
    event.preventDefault();
    const input = inputRef.current;
    const text = input?.value.trim();
    if (!input || (isWaiting && !isStopRequest(text ?? ''))) return;
    if (!text) input.focus();
    else if (sendCommand(text)) input.value = '';
  };

  return (
    <>
      <LinkNotice />
      <div className="flex gap-2">
        <form onSubmit={handleSubmit} className="relative min-w-0 flex-1">
          <input
            ref={inputRef}
            type="text"
            aria-label="Command for the drone"
            aria-describedby="command-error"
            placeholder="Tell the drone what to do"
            autoComplete="off"
            enterKeyHint="send"
            className="h-12 w-full rounded-lg bg-muted pl-4 pr-14 text-base outline-none placeholder:text-muted-foreground focus-visible:ring-2 focus-visible:ring-brand"
          />
          <Button
            type="submit"
            variant="primary"
            aria-label={isWaiting ? 'Waiting for a plan' : 'Send'}
            className="absolute right-1 top-1 size-10 px-0 before:absolute before:-inset-1 pointer-fine:h-10"
          >
            {isWaiting ? <Loader2 className="animate-spin" /> : <ArrowUp />}
          </Button>
        </form>
        <Button
          variant="stop"
          onClick={emergencyStop}
          title="Emergency stop: land now"
          aria-label="Emergency stop"
          className="h-12 rounded-lg px-5 pointer-fine:h-12"
        >
          <Square className="fill-current" />
          Stop
        </Button>
      </div>
      <CommandError />
    </>
  );
}

function CommandError() {
  const error = useDrone((state) => state.commandError);
  return (
    <p
      id="command-error"
      role="alert"
      className="mt-2 text-sm text-alert empty:hidden"
    >
      {error}
    </p>
  );
}

/** Speaks up only when there is no drone to talk to. */
function LinkNotice() {
  const { connect, flySimulator } = useDroneController();
  const link = useDrone((state) => state.link);
  if (link !== 'retrying' && link !== 'disconnected') return null;

  return (
    <div className="mb-2 flex flex-wrap items-center gap-x-3 gap-y-1 text-sm">
      <p role="status" className="max-sm:basis-full">
        {link === 'retrying'
          ? 'Lost the drone. Trying to reconnect…'
          : 'Disconnected from the drone.'}
      </p>
      <Button onClick={connect}>Connect now</Button>
      <Button variant="ghost" onClick={flySimulator}>
        Use the simulated drone
      </Button>
    </div>
  );
}
