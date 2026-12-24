import type { MissionPlan } from '../drone/types.ts';

export interface SimulatedPlan extends MissionPlan {
  parameters: {
    altitude: number;
    speed: number;
    coverage_area: { radius: number };
  };
}

interface Template {
  name: string;
  /** The keyword that comes first in a sentence decides the template. */
  keywords: RegExp;
  type: string;
  target: string;
  pattern: string;
  altitude: number;
  speed: number;
  radius: number;
}

/**
 * The templates of ros_ws/src/llm_agent/llm_agent/mission_templates.py.
 * test/parity.test.ts compares the numbers.
 */
export const TEMPLATES: Template[] = [
  {
    name: 'quick_search',
    keywords: /\b(search|find|locate|look for|missing|lost)\b/i,
    type: 'search',
    target: 'missing person or object',
    pattern: 'spiral',
    altitude: 50,
    speed: 8,
    radius: 200,
  },
  {
    name: 'building_inspection',
    keywords: /\b(inspect|inspection|examine|roof|circle|orbit)\b/i,
    type: 'inspect',
    target: 'building structure and roof',
    pattern: 'circle',
    altitude: 30,
    speed: 3,
    radius: 50,
  },
  {
    name: 'perimeter_patrol',
    keywords: /\b(patrol|security|guard|watch|monitor|fence)\b/i,
    type: 'patrol',
    target: 'security threats or intrusions',
    pattern: 'perimeter',
    altitude: 40,
    speed: 5,
    radius: 150,
  },
  {
    name: 'delivery_direct',
    keywords: /\b(deliver|delivery|drop|transport)\b/i,
    type: 'delivery',
    target: 'delivery location',
    pattern: 'waypoints',
    altitude: 60,
    speed: 10,
    radius: 10,
  },
  {
    name: 'emergency_response',
    keywords: /\b(emergency|urgent|rapid)\b/i,
    type: 'emergency',
    target: 'emergency scene assessment',
    pattern: 'waypoints',
    altitude: 80,
    speed: 10,
    radius: 50,
  },
  {
    name: 'agricultural_survey',
    keywords: /\b(survey|crops?|agricultural|vineyard|cornfield)\b/i,
    type: 'survey',
    target: 'crop health and field conditions',
    pattern: 'zigzag',
    altitude: 70,
    speed: 6,
    radius: 300,
  },
  {
    name: 'parking_count',
    keywords: /\b(count|how many)\b/i,
    type: 'count',
    target: 'vehicles in parking area',
    pattern: 'grid',
    altitude: 40,
    speed: 4,
    radius: 100,
  },
  {
    name: '3d_mapping',
    keywords: /\b(map|3d|terrain)\b/i,
    type: 'map',
    target: '3D terrain and structure mapping',
    pattern: 'grid',
    altitude: 60,
    speed: 5,
    radius: 150,
  },
];

/** What the LLM agent falls back to when it cannot make a plan. */
const FALLBACK = {
  type: 'search',
  pattern: 'grid',
  altitude: 20,
  speed: 3,
  radius: 50,
};

const NAMED_PATTERN =
  /\b(grid|spiral|perimeter|zigzag|circle|polygon)\s+(pattern|search)\b/i;

/** Stands in for the language model: picks a template by its keywords. */
export function planFromSentence(sentence: string): SimulatedPlan {
  const matches = TEMPLATES.flatMap((template) => {
    const at = sentence.search(template.keywords);
    return at === -1 ? [] : [{ template, at }];
  }).sort((a, b) => a.at - b.at);
  const template = matches[0]?.template;
  const base = template ?? { ...FALLBACK, target: sentence.slice(0, 100) };

  return {
    mission_type: base.type,
    target_description: base.target,
    flight_pattern:
      NAMED_PATTERN.exec(sentence)?.[1].toLowerCase() ?? base.pattern,
    parameters: {
      altitude: base.altitude,
      speed: base.speed,
      coverage_area: { radius: base.radius },
    },
    matched_template: template?.name ?? null,
  };
}
