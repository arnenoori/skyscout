import assert from 'node:assert/strict';
import { execFileSync } from 'node:child_process';
import { test } from 'node:test';
import { TEMPLATES } from '../src/lib/simulator/missions.ts';
import { LIMITS } from '../src/lib/simulator/mock-drone.ts';
import { patternWaypoints } from '../src/lib/simulator/patterns.ts';

interface Reference {
  patterns: Array<{ pattern: string; radius: number; points: number[][] }>;
  templates: Record<
    string,
    {
      mission_type: string;
      target_description: string;
      flight_pattern: string;
      parameters: {
        altitude: number;
        speed: number;
        coverage_area: { radius: number };
      };
    }
  >;
  limits: typeof LIMITS;
}

const python: Reference = JSON.parse(
  execFileSync('python3', [`${import.meta.dirname}/python_reference.py`], {
    encoding: 'utf8',
    maxBuffer: 64 * 1024 * 1024,
    env: { ...process.env, PYTHONDONTWRITEBYTECODE: '1' },
  })
);

test('the browser flies the same patterns as the mission planner', () => {
  assert.equal(python.patterns.length, 30);
  for (const { pattern, radius, points } of python.patterns) {
    const ours = patternWaypoints(pattern, radius, 40);
    assert.equal(ours.length, points.length, `${pattern}, ${radius} m`);
    ours.forEach(({ x, y, z }, i) => {
      const [px, py, pz] = points[i];
      const gap = Math.hypot(x - px, y - py, z - pz);
      assert.ok(gap < 1e-6, `${pattern}, ${radius} m, waypoint ${i + 1}`);
    });
  }
});

test('the browser uses the same templates as the LLM agent', () => {
  const ours = Object.fromEntries(
    TEMPLATES.map(({ name, keywords: _keywords, ...template }) => [
      name,
      template,
    ])
  );
  const theirs = Object.fromEntries(
    Object.entries(python.templates).map(([name, template]) => [
      name,
      {
        type: template.mission_type,
        target: template.target_description,
        pattern: template.flight_pattern,
        altitude: template.parameters.altitude,
        speed: template.parameters.speed,
        radius: template.parameters.coverage_area.radius,
      },
    ])
  );
  assert.deepEqual(ours, theirs);
});

test('the simulated drone has the same limits as mock_drone.py', () => {
  assert.deepEqual(LIMITS, python.limits);
});
