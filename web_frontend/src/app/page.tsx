import type { Metadata } from 'next';
import { Dashboard } from '@/components/Dashboard';
import { DroneProvider } from '@/lib/drone/drone-context';

export const metadata: Metadata = {
  title: 'SkyScout',
  description: 'Fly a drone by telling it what to do.',
};

export default function Home() {
  return (
    <DroneProvider>
      <Dashboard />
    </DroneProvider>
  );
}
