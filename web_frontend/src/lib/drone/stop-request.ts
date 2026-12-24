/** Several words that together ask the drone to come down or stay down. */
const PHRASES = new RegExp(
  [
    '(return|fly|go|come)( back)?( to)?( the)?( home| back| base| launch| down)+',
    '(bring|take) (it|the drone)( back)?( to)?( the)?( home| back| base| down)+',
    "(do not|don'?t) (take off|fly)",
    '^return( to me)?$',
    '(stay|remain) (on the ground|down)',
  ]
    .map((phrase) => `\\b(${phrase})\\b`)
    .join('|'),
  'g'
);
/**
 * A mission that has to stop, such as "Stop counting the cars". It runs to the
 * end of the clause, so "Stop the search and count cars" still flies.
 */
const STOPPED_MISSION =
  /\b(stop|halt|abort|cancel|end)( (?!and\b|then\b|but\b)[a-z']+){0,3} (search|patrol|inspect|survey|count|map|deliver|monitor|mission|flight|look|follow|scan|respon)[a-z]*( (?!and\b|then\b|but\b)[a-z0-9']+)*/g;
const STOP_WORDS = new Set('stop halt abort cancel land landing'.split(' '));
/** Words that change nothing about a request to stop. */
const OTHER_WORDS = new Set(
  'a all and at base can could current drone emergency everything flight flying gently ground here i immediately it make me mission moving my no now ok on once please right safely that the there this to us wait we you'.split(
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
    .replace(/\s+/g, ' ')
    .replace(/\b(we|i|you) need to\b/g, '')
    .replace(STOPPED_MISSION, 'stop')
    .replace(/[^a-z0-9']+/g, ' ')
    .replace(PHRASES, 'stop')
    .trim()
    .split(' ');
  return (
    words.some((word) => STOP_WORDS.has(word)) &&
    words.every((word) => STOP_WORDS.has(word) || OTHER_WORDS.has(word))
  );
}
