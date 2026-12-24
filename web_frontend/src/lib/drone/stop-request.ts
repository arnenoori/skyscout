/** Several words that together ask the drone to come down or stay down. */
const PHRASES = new RegExp(
  [
    '(return|fly|go|come)( back)?( to)?( the)?( home| back| base| launch| down)+',
    '(bring|take) (it|the drone)( back)?( to)?( the)?( home| back| base| down)+',
    "(do not|don'?t) take off",
    '(stay|remain) on the ground',
    // Searching is a mission of its own, unless it is what has to stop.
    '(stop|halt|abort|cancel)( the| this)? search(ing)?',
  ]
    .map((phrase) => `\\b(${phrase})\\b`)
    .join('|'),
  'g'
);
const STOP_WORDS = new Set('stop halt abort cancel land landing'.split(' '));
/** Words that change nothing about a request to stop. */
const OTHER_WORDS = new Set(
  'a at and current drone emergency everything flight flying ground here immediately it mission moving now ok on once please right safely that the this'.split(
    ' '
  )
);

/**
 * True when a sentence only asks for a stop, such as "Please land now".
 * Any other word makes it a mission: "Find the bus stop" still flies.
 */
export function isStopRequest(sentence: string) {
  const words = sentence
    .toLowerCase()
    .replaceAll('’', "'")
    .replace(/[^a-z0-9']+/g, ' ')
    .replace(PHRASES, 'stop')
    .trim()
    .split(' ');
  return (
    words.some((word) => STOP_WORDS.has(word)) &&
    words.every((word) => STOP_WORDS.has(word) || OTHER_WORDS.has(word))
  );
}
