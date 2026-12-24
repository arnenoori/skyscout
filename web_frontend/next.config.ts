import type { NextConfig } from 'next';

const nextConfig: NextConfig = {
  // Without these two, `next dev` writes an AGENTS.md into the repo.
  agentRules: false,
  experimental: { agentUpgrade: false },
  turbopack: {
    root: process.cwd(),
  },
};

export default nextConfig;
