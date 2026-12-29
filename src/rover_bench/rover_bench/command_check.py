"""Scores how well typed commands are understood.

    python3 -m rover_bench.command_check data/commands_test.json

A wrong answer matters more than a refusal: refusing costs a second try, but a
wrong answer sends the rover to the wrong place. So they are counted separately.
"""

import json
import sys

from rover_nav.commands import Problem, understand


def judge(case, places):
    answer = understand(case['text'], places)
    refused = isinstance(answer, Problem)
    if case.get('refuse'):
        return 'right' if refused else 'did something it should have refused'
    if refused:
        return 'refused something it could do'
    given = [(step.action, step.value) for step in answer]
    wanted = [(step[0], step[1] if len(step) > 1 else None) for step in case['steps']]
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
