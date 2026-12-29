#!/usr/bin/env python3
"""Trains the model in rover_nav/meaning.py and sets its limit.

    python3 scripts/train_meaning.py

Sentence patterns are split into three groups that share nothing: one to learn
from, one to set the limit, and one to test. Splitting single sentences instead
would be cheating, because "go to the desk" and "go to the sofa" are nearly the same.
"""

import math
import os
import random
import sys

import numpy as np
from scipy.optimize import minimize

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'src', 'rover_nav'))
from rover_nav.meaning import ACTIONS, MeaningModel, features, place_match, softmax, tidy  # noqa: E402

PLACES = '''desk;front door;back door;kitchen;kitchen table;printer;sofa;couch;window;big window;
bookshelf;fridge;bed;bedroom;bathroom;closet;hallway;garage;charging station;charger;office;
meeting room;lab bench;workbench;sink;stove;tv;coffee machine;coffee table;dining table;plant;
stairs;elevator;reception;lounge;balcony;washing machine;trash can;recycling bin;whiteboard;
red chair;blue chair;storage room;mailbox;piano;fireplace;pantry;laundry room;nursery;patio;
server rack;water cooler;filing cabinet;side table;north wall;corner;entrance;exit;toolbox;
dog bed'''.replace('\n', '').split(';')

PATTERNS = {
    'go': '''go to the {p};go to {p};head over to the {p};drive to the {p};i want you to go to the {p};
could you head to the {p};lets go to the {p};move yourself to the {p};get to the {p};
bring this to the {p};take this over to the {p};deliver this to the {p};carry it to the {p};
please visit the {p};swing by the {p};pop over to the {p};pay a visit to the {p};{p};{p} please;
to the {p};next stop the {p};make your way to the {p};navigate to the {p};run to the {p};
id like you at the {p};you should be at the {p};meet me at the {p};wait for me by the {p};
park near the {p};park yourself at the {p};stand next to the {p};find the {p};find your way to the {p};
go check the {p};go see the {p};go stand by the {p};show up at the {p};proceed to the {p};
roll over to the {p};scoot to the {p};travel to the {p};the {p} is where i need you;
i need you at the {p};can you get over to the {p};go up to the {p};drop this off at the {p};
someone at the {p} needs this;hand this to whoever is at the {p};set course for the {p};
off to the {p} you go;go wait at the {p};mind going to the {p};try going to the {p};
your next destination is the {p}''',
    'home': '''come back;go home;return home;come back here;return to me;head home;come home now;
get back here;go back to where you started;return to the start;back to base;return to base;
go back to your starting point;come here;come to me;youre done come back;you can come back now;
time to go home;time to come back;back you come;bring yourself back;turn around and come back;
retreat to the start;head back;lets go home;go back to the beginning;find your way back;
return to your starting place;im done with you go home;come on back''',
    'stop': '''stop;stop now;halt;freeze;stop moving;stop right there;dont move;stay there;stay put;
cancel that;never mind;forget it;abort;hold it;whoa;stand still;quit it;cut it out;stop what youre doing;
thats enough;enough;pause everything;emergency stop;stop stop stop;hold still;hit the brakes;brake;
stop following me;leave me alone;scrap that''',
    'follow': '''follow me;come with me;walk with me;stay with me;stick with me;keep up with me;
tag along;follow along;follow behind me;stay behind me;follow that person;follow the person;
start following me;trail me;be my shadow;keep me company while i walk;come along;come along with me;
follow my lead;follow my steps;after me;stay close to me;keep close to me as i walk;heel;
accompany me;escort me;walk behind me;track me;go where i go;chase me''',
    'explore': '''explore;explore the room;map the room;look around;have a look around;scan the area;
make a map;build a map of this place;learn this room;get to know the room;check out this place;
find out what is here;go exploring;discover the area;survey the room;wander around and map it;
map everything;take a look around;see what is around here;figure out the layout;learn the layout;
scout the area;explore this new place;inspect the whole room;scan everything;start mapping;
create a floor plan;look at every corner;familiarize yourself with the room;do a lap and map it''',
    'where': '''where are you;what is your location;tell me where you are;what places do you know;
list the places;which places can you go to;where can you go;whats your position;are you far away;
how far away are you;what locations are saved;name the places you know;show me your places;
where did you go;report your location''',
    'other': '''make me a sandwich;whats the weather;do the dishes;play some music;tell me a joke;
turn on the lights;what time is it;call my mom;go faster;speed up;slow down;drive into the wall;
crash into something;jump;fly;do a flip;dance;sing a song;open the door;close the window;
pick up the box;clean the floor;vacuum the carpet;feed the cat;water the plants;how are you;
good morning;thank you;good job;you are cute;what is your name;who made you;whats two plus two;
send an email;order pizza;take a photo;record a video;charge yourself;turn off;shut down;restart;
update your software;climb the stairs;swim;push the chair;throw the ball;catch;guard the house;
find my keys;where are my glasses;is it raining;set a timer;wake me up;read the news;i am hungry;
ram the {p};break the {p};paint the {p};clean the {p};pick up the {p};what is a {p};i like the {p};
sell the {p};move the {p};open the {p};how big is the {p};the {p} is broken;is the {p} on fire;
buy a new {p};who is at the {p};photograph the {p};go to the {u};take this to the {u};drive to the {u};
head over to the {u};visit the {u}''',
}


def misspell(word, rng):
    if len(word) < 4:
        return word
    i = rng.randrange(1, len(word) - 1)
    return rng.choice([word[:i] + word[i + 1:], word[:i] + word[i] + word[i:],
                       word[:i] + word[i + 1] + word[i] + word[i + 2:]])


def make_sentence(action, pattern, rng):
    """Fill in a pattern.

    Returns the sentence, the known places, the right meaning, and whether it asks
    to go to an unknown place.
    """
    names = rng.sample(PLACES, rng.randint(3, 8))
    places, absent = names[:-1], names[-1]
    target = rng.choice(places)
    said = target
    if '{p}' in pattern and len(target.split()) > 1 and rng.random() < 0.25:
        said = target.split()[-1]  # people often leave out part of a name
    text = pattern.replace('{p}', said).replace('{u}', absent)
    if rng.random() < 0.15:
        words = text.split()
        i = rng.randrange(len(words))
        words[i] = misspell(words[i], rng)
        text = ' '.join(words)
    if rng.random() < 0.2:
        text = rng.choice(['please ', 'ok ', 'hey rover ', 'can you ', 'now ']) + text
    going_nowhere = '{u}' in pattern  # asks to go somewhere it doesn't know
    return text, places, (action, target if action == 'go' else None), going_nowhere


def make_set(patterns, count, rng):
    """The same number of sentences for every action except 'go' and 'other', which get more."""
    share = {'go': 3, 'other': 3}
    total = sum(share.get(action, 1) for action in ACTIONS)
    rows = []
    for action in ACTIONS:
        for _ in range(round(count * share.get(action, 1) / total)):
            rows.append(make_sentence(action, rng.choice(patterns[action]), rng))
    return rows


def train(rows, strength=2e-4):
    x = np.stack([features(tidy(text), sorted(places)) for text, places, _, _ in rows])
    # Sentences about a place it doesn't know look like "go" to this part. The
    # place part is what turns those down.
    y = np.array([0 if nowhere else ACTIONS.index(meaning[0]) for _, _, meaning, nowhere in rows])
    wanted = np.eye(len(ACTIONS))[y]
    shape = (x.shape[1] + 1, len(ACTIONS))
    padded = np.hstack([x, np.ones((len(x), 1), dtype=x.dtype)])

    def loss(flat):
        weights = flat.reshape(shape)
        chances = softmax(padded @ weights)
        value = -np.mean(np.log((chances * wanted).sum(axis=1) + 1e-12))
        slope = padded.T @ (chances - wanted) / len(x) + 2 * strength * weights
        return value + strength * (weights**2).sum(), slope.ravel()

    best = minimize(loss, np.zeros(shape).ravel(), jac=True, method='L-BFGS-B',
                    options={'maxiter': 300})
    weights = best.x.reshape(shape)

    # Two numbers for matching names: found by trying to predict the right place.
    cases = []
    for text, places, meaning, nowhere in rows:
        going = meaning[0] == 'go'
        if going or nowhere:
            ordered = sorted(places)
            scores = [place_match(tidy(text), place)[0] for place in ordered]
            cases.append((scores, ordered.index(meaning[1]) if going else len(ordered)))

    def place_loss(values):
        sharpness, unknown = values
        return -np.mean([math.log(softmax(np.array([*scores, unknown]) * sharpness)[right] + 1e-9)
                         for scores, right in cases])

    names = minimize(place_loss, [10.0, 0.6], method='Nelder-Mead')
    return MeaningModel(weights[:-1], weights[-1], float(names.x[0]), float(names.x[1]), 0.0)


def set_limit(model, rows, coverage):
    """Split conformal prediction: the limit that keeps the right meaning often enough."""
    chances = sorted(model.probabilities(text, places)[meaning]
                     for text, places, meaning, _ in rows)
    rank = math.floor((len(chances) + 1) * (1 - coverage))
    return chances[rank - 1] if rank >= 1 else 0.0


def score(model, rows, name):
    kept = [(model.plausible(text, places), meaning) for text, places, meaning, _ in rows]
    covered = np.mean([meaning in options for options, meaning in kept])
    alone = [(options[0], meaning) for options, meaning in kept if len(options) == 1]
    asked = np.mean([len(options) > 1 for options, _ in kept])
    wrong = np.mean([option != meaning and option[0] != 'other' for option, meaning in alone] or [0])
    best = [max(model.probabilities(t, p).items(), key=lambda item: item[1])[0]
            for t, p, _, _ in rows]
    always = np.mean([b != m and b[0] != 'other' for b, (_, _, m, _) in zip(best, rows)])
    print(f'{name}: {len(rows)} sentences. Right meaning kept {covered:.1%}. Asks {asked:.0%} of the '
          f'time.\n    Wrong actions: {wrong * len(alone) / len(rows):.1%} of sentences, against '
          f'{always:.1%} if it always took its best guess.')


def main():
    rng = random.Random(0)
    groups = {'learn': {}, 'limit': {}, 'test': {}}
    for action, text in PATTERNS.items():
        patterns = [pattern.strip() for pattern in text.replace('\n', '').split(';')]
        rng.shuffle(patterns)
        a, b = round(0.5 * len(patterns)), round(0.75 * len(patterns))
        groups['learn'][action], groups['limit'][action] = patterns[:a], patterns[a:b]
        groups['test'][action] = patterns[b:]
    sets = {}
    for name, count in (('learn', 6000), ('limit', 2000), ('test', 2000)):
        sets[name] = make_set(groups[name], count, rng)
    model = train(sets['learn'])
    model.limit = set_limit(model, sets['limit'], 0.90)
    print(f'Keep every meaning with a probability of at least {model.limit:.3f}')
    for name in ('learn', 'limit', 'test'):
        score(model, sets[name], name)
    model.save()


if __name__ == '__main__':
    main()
