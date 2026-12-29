"""Decides whether to do what you said, ask what you meant, or say no.

    1. commands.py tries to understand the sentence exactly. If it can, do it.
    2. Otherwise meaning.py lists every plausible meaning.
       One: do it. Several: ask. None: say so.
    3. If the last thing the rover said was a question, treat what you say next
       as the answer.
"""

import re
from dataclasses import dataclass

from rover_nav.commands import (HOME, Problem, Step, check, clean, find_place, split_steps,
                                understand, understand_one)
from rover_nav.meaning import MeaningModel, is_tricky, tidy

MOST_OPTIONS = 3
YES = {'yes', 'yeah', 'yep', 'yup', 'sure', 'ok', 'okay', 'correct', 'right', 'do it', 'please do'}
NO = {'no', 'nope', 'nah', 'neither', 'none', 'none of them', 'something else', 'never mind'}
ORDER = {'first': 0, '1': 0, 'one': 0, 'former': 0, 'second': 1, '2': 1, 'two': 1, 'third': 2,
         '3': 2, 'three': 2, 'last': -1, 'latter': -1}
CANT = "Sorry, that isn't something I can do."


@dataclass(frozen=True)
class Reply:
    """What to do next: steps to run, or something to say."""

    steps: tuple = ()
    say: str = ''
    asking: bool = False


@dataclass(frozen=True)
class Question:
    options: tuple  # Steps to choose from
    before: tuple  # steps already understood
    after: tuple  # parts of the sentence still to be read


def describe(step):
    if step.action == 'go':
        return 'come back home' if step.value == HOME else f'go to the {step.value}'
    return {'stop': 'stop', 'follow': 'follow you', 'explore': 'explore the room',
            'where': 'tell you where I am'}[step.action]


def as_step(meaning):
    action, place = meaning
    return Step('go', HOME) if action == 'home' else Step(action, place)


class Dialogue:
    def __init__(self, model=None):
        self.model = model or MeaningModel.load()
        self.question = None

    def hear(self, text, places):
        """Take in a sentence and decide how to respond."""
        places = set(places) | {HOME}
        question, self.question = self.question, None
        steps = understand(text, places)
        if question is not None:
            answer = self.read_answer(text, question, places)
            if answer is not None:
                return answer
        if not isinstance(steps, Problem):
            return Reply(steps=tuple(steps))
        parts = split_steps(clean(text))
        if not parts:
            return Reply(say=steps.message)
        return self.work_through(parts, (), places)

    def work_through(self, parts, done, places):
        """Read a sentence part by part, stopping to ask when one isn't clear."""
        steps = list(done)
        for number, part in enumerate(parts):
            step = understand_one(re.sub(r'^the ', '', part), places)
            if isinstance(step, Problem):
                options = self.options_for(part, step, places)
                if isinstance(options, str):
                    return Reply(say=options)
                # A sentence with "not", "if" or "or" can mean the opposite of what its
                # words suggest, so never act on it without asking.
                if len(options) > 1 or is_tricky(part):
                    return self.ask(options, tuple(steps), tuple(parts[number + 1:]))
                step = options[0]
            if step.action == 'save':
                places = places | {step.value}
            steps.append(step)
        saved = {step.value for step in steps if step.action == 'save'}
        checked = check(steps, places - saved | {HOME})
        if isinstance(checked, Problem):
            return Reply(say=checked.message)
        return Reply(steps=tuple(checked))

    def options_for(self, part, problem, places):
        """Plausible steps for an unclear part, or what to say if there are none."""
        if problem.message.startswith('Did you mean'):
            named = [place for place in sorted(places) if place in problem.message]
            return [Step('go', place) for place in named][:MOST_OPTIONS]
        meanings = self.model.plausible(part, places)
        options = [as_step(meaning) for meaning in meanings if meaning[0] != 'other']
        if not options:
            return problem.message if 'know a place' in problem.message else CANT
        if len(meanings) > len(options) and len(options) == 1:
            # Either this or nothing it can do, so check before acting.
            return options * 2
        return options[:MOST_OPTIONS]

    def ask(self, options, before, after):
        options = tuple(dict.fromkeys(options))
        self.question = Question(options, before, after)
        names = [describe(step) for step in options]
        listed = names[0] if len(names) == 1 else f'{", ".join(names[:-1])} or {names[-1]}'
        return Reply(say=f'Do you want me to {listed}?', asking=True)

    def read_answer(self, text, question, places):
        """Match an answer to the question, or None if it's a new command."""
        said = tidy(text)
        said = re.sub(r'^(?:the |go to the |go to )', '', said)
        said = re.sub(r' (?:one|option|please)$', '', said)
        chosen = None
        if said in NO:
            return Reply(say='Okay. What would you like me to do?')
        if said in YES and len(question.options) == 1:
            chosen = question.options[0]
        elif said in YES:
            self.question = question
            names = ' or '.join(describe(step) for step in question.options)
            return Reply(say=f'Which one: {names}?', asking=True)
        elif said in ORDER and ORDER[said] < len(question.options):
            chosen = question.options[ORDER[said]]
        else:
            by_name = {step.value: step for step in question.options if step.action == 'go'}
            place = find_place(said, set(by_name)) if by_name else None
            if isinstance(place, str):
                chosen = by_name[place]
            else:
                same = [step for step in question.options if said in (step.action, describe(step))]
                chosen = same[0] if same else None
        if chosen is None:
            return None
        return self.work_through(question.after, (*question.before, chosen), places)
