"""Scores how well typed commands are understood.

    python3 -m rover_bench.command_check data/commands_test.json

A wrong answer matters more than a question or a refusal: those cost a second try,
but a wrong answer sends the rover to the wrong place. So they are counted separately.
"""

import json
import sys

from rover_nav.dialogue import Dialogue


def judge(case, places):
    reply = Dialogue().hear(case['text'], places)
    if case.get('refuse'):
        return 'right' if not reply.steps else 'did something it should have refused'
    wanted = [(step[0], step[1] if len(step) > 1 else None) for step in case['steps']]
    if reply.asking:
        return 'asked first'
    if not reply.steps:
        return 'refused something it could do'
    given = [(step.action, step.value) for step in reply.steps]
    return 'right' if given == wanted else 'did the wrong thing'


def main():
    with open(sys.argv[1]) as file:
        data = json.load(file)
    results = {}
    for case in data['commands']:
        results.setdefault(judge(case, data['places']), []).append(case['text'])
    count = len(data['commands'])
    for outcome, texts in sorted(results.items(), key=lambda item: item[0] != 'right'):
        print(f'{outcome}: {len(texts)} of {count} ({len(texts) / count:.0%})')
        if outcome != 'right':
            for text in texts:
                print(f'    {text}')


if __name__ == '__main__':
    main()
