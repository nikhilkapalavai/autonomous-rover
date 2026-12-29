"""Turns a typed sentence into a list of simple steps the rover can check and run.

    "go to the desk, wait 5 seconds, then come back"
        -> [Step('go', 'desk'), Step('wait', 5.0), Step('go', 'home')]

Nothing here moves the rover. A sentence either becomes steps that are all known
to be possible, or a Problem explaining what was wrong. It never guesses: if two
places could match, it asks. A language model could replace this file later, as
long as it produces the same steps and they go through check() too.
"""

import difflib
import re
from dataclasses import dataclass

HOME = 'home'
LONGEST_WAIT = 600.0
NUMBER_WORDS = {'a': 1, 'an': 1, 'one': 1, 'two': 2, 'three': 3, 'four': 4, 'five': 5, 'six': 6,
                'seven': 7, 'eight': 8, 'nine': 9, 'ten': 10, 'fifteen': 15, 'twenty': 20,
                'thirty': 30, 'sixty': 60}

GO = (r'(?:(?:go|drive|head|move|travel|get|navigate|make your way|'
      r'(?:take|bring|deliver|carry) (?:me|this|it|that))(?: over)?(?: back)? to |visit )')
START = r'(?:the start|the beginning|(?:the |your )?starting (?:point|place)|where you started)'
PATTERNS = [
    ('stop', r'(?:(?:stop|halt|freeze|stay)(?: right)?(?: there| here| now)?|cancel|abort|stand still|'
             r'never ?mind|dont move|stop (?:following|moving)(?: me)?)'),
    ('follow', r'(?:start )?(?:follow|following|come with|walk with|tag along with)(?: me| us| him| her| them| the person| that person)?'),
    ('explore', r'(?:explore|map|(?:have a )?look around|scan)(?: the| this| a)?(?: new)?(?: room| area| place| house)?'),
    ('home', r'(?:(?:come|go|drive|head|get) (?:back|home|back home|back here)|return(?: home| here| to me)?|'
             r'(?:go|come|drive|head|return)(?: back)? to ' + START + r')'),
    ('where', r'(?:where are you|where can you go|what places do you know|list (?:the )?places)'),
    ('wait', r'(?:wait|pause|hold on)(?: there| here)?(?: for)? (?P<amount>\d+(?:\.\d+)?|half an?|[a-z]+) ?(?P<unit>s|secs?|seconds?|m|mins?|minutes?)'),
    ('save', r'(?:save|remember|call|name|mark|this is)(?: this)?(?: place| spot| point| location)?(?: here)?(?: as)? (?:the |my )?(?P<place>[a-z][a-z0-9 ]*)'),
    ('forget', r'(?:forget|delete|remove)(?: the| my)? (?P<place>[a-z][a-z0-9 ]*)'),
    ('go', GO + r'(?:the |my |a )?(?P<place>[a-z][a-z0-9 ]*)'),
]


@dataclass(frozen=True)
class Step:
    action: str
    value: object = None


@dataclass(frozen=True)
class Problem:
    message: str


def clean(text):
    text = re.sub(r"[^a-z0-9.,;' ]", ' ', text.lower()).replace("'", '')
    text = re.sub(r'^(?:hey |ok |okay )?(?:rover|robot|car)\b[, ]*', '', text.strip())
    text = re.sub(r'\b(?:please|can you|could you|would you|i want you to|i need you to|lets|first|now)\b',
                  ' ', text)
    return re.sub(r'\s+', ' ', text).strip(' .,;')


def split_steps(text):
    parts = re.split(r'\s*(?:[,;.](?!\d)\s*(?:and then |then |and )?|\band then\b|\bthen\b|\bafter that\b|'
                     r'\band (?=(?:go|drive|head|move|wait|pause|come|return|stop|follow|save|explore)\b))\s*',
                     text)
    return [part.strip() for part in parts if part.strip()]


def find_place(name, places):
    """Match a spoken name to a known place, allowing small spelling mistakes."""
    name = name.strip()
    if name in places:
        return name
    # "door" can mean "front door". The other way round is not safe: "kitchen at
    # 5 pm" contains "kitchen", but going there right away would be wrong.
    partial = [place for place in places if name in place.split()]
    if len(partial) == 1:
        return partial[0]
    if len(partial) > 1:
        return Problem(f'Did you mean {" or ".join(sorted(partial))}?')
    close = difflib.get_close_matches(name, places, n=2, cutoff=0.75)
    if len(close) == 1:
        return close[0]
    if close:
        return Problem(f'Did you mean {" or ".join(sorted(close))}?')
    known = ', '.join(sorted(places)) or 'none yet'
    return Problem(f'I don\'t know a place called "{name}". Places I know: {known}.')


def understand_one(text, places):
    if text in places:  # just the name of a place
        return Step('go', text)
    for action, pattern in PATTERNS:
        match = re.fullmatch(pattern, text)
        if not match:
            continue
        if action == 'home':
            return Step('go', HOME)
        if action == 'wait':
            amount = match['amount']
            if amount.startswith('half'):
                seconds = 0.5
            else:
                seconds = NUMBER_WORDS.get(amount) if amount.isalpha() else float(amount)
            if seconds is None:
                return Problem(f'I don\'t understand how long "{amount}" is.')
            return Step('wait', float(seconds) * (60 if match['unit'].startswith('m') else 1))
        if action == 'go':
            place = find_place(match['place'], places)
            return place if isinstance(place, Problem) else Step('go', place)
        if action in ('save', 'forget'):
            return Step(action, match['place'].strip())
        return Step(action)
    return Problem(f'I don\'t understand "{text}".')


def check(steps, places):
    """Refuse a plan that can't work, before the rover starts on it."""
    if not steps:
        return Problem('There was nothing to do.')
    places = set(places)
    for number, step in enumerate(steps):
        last = number == len(steps) - 1
        if step.action == 'go' and step.value not in places:
            return Problem(f'I don\'t know a place called "{step.value}".')
        if step.action == 'wait' and not 0 < step.value <= LONGEST_WAIT:
            return Problem(f'I can wait up to {LONGEST_WAIT / 60:.0f} minutes at a time.')
        if step.action == 'save':
            if step.value == HOME and HOME in places:
                return Problem('"home" is where I started, so I can\'t move it.')
            places.add(step.value)
        if step.action == 'forget':
            if step.value == HOME:
                return Problem('I need to remember home.')
            if step.value not in places:
                return Problem(f'I don\'t know a place called "{step.value}".')
            places.discard(step.value)
        if step.action == 'follow' and not last:
            return Problem('I follow until you say stop, so "follow me" has to come last.')
    return steps


def understand(text, places):
    """Turn a sentence into a list of steps, or a Problem."""
    places = set(places) | {HOME}
    steps = []
    for part in split_steps(clean(text)):
        # "go to the printer and the desk": the second place stands by itself.
        parts = re.split(r' and (?:the |my )?', part)
        if len(parts) > 1 and all(other in places for other in parts[1:]):
            steps_before = understand_one(parts[0], places)
            if isinstance(steps_before, Problem):
                return steps_before
            steps += [steps_before, *(Step('go', other) for other in parts[1:])]
            continue
        step = understand_one(re.sub(r'^the ', '', part), places)
        if isinstance(step, Problem):
            return step
        if step.action == 'save':
            places.add(step.value)
        steps.append(step)
    return check(steps, places - {s.value for s in steps if s.action == 'save'} | {HOME})
