"""Works out what a sentence probably means, and how sure it is.

commands.py understands exact phrases and never guesses. This handles everything
else. It gives each possible meaning a probability, then keeps every meaning that
is plausible enough:

    one left      ->  do it
    several left  ->  ask which one
    none left, or "something I can't do"  ->  say so

How plausible is "enough" is not picked by hand. It is set with conformal
prediction: on sentences the model never saw, the right meaning has to survive
90% of the time. A less certain model then asks more often instead of making more
mistakes. The idea for robots comes from KnowNo (Ren et al., 2023).

The guarantee only covers sentences like the ones used for setting the limit.
"""

import os
import re
import zlib
from dataclasses import dataclass

import numpy as np

ACTIONS = ('go', 'home', 'stop', 'follow', 'explore', 'where', 'other')
FEATURES = 4096
MODEL_FILE = os.path.join(os.path.dirname(__file__), 'meaning_model.npz')

# The model reads words, not logic, so it must never act alone on these.
TRICKY = re.compile(r"\b(?:dont|do not|not|never|no|except|without|avoid|if|unless|when|until|or|"
                    r'either|instead|before|after|at \d+|tomorrow|later|tonight)\b')


def tidy(text):
    text = re.sub(r"[^a-z0-9' ]", ' ', text.lower()).replace("'", '')
    return re.sub(r'\s+', ' ', text).strip()


def letter_groups(text, size=3):
    padded = f' {text} '
    return {padded[i:i + size] for i in range(max(len(padded) - size + 1, 1))}


def similarity(a, b):
    """0 to 1: how many three-letter groups two pieces of text share."""
    first, second = letter_groups(a), letter_groups(b)
    return 2 * len(first & second) / (len(first) + len(second))


def place_match(text, place):
    """How strongly a sentence seems to mention a place, 0 to 1, and which words did."""
    words = text.split()
    best, found = 0.0, (0, 0)
    for length in range(1, len(place.split()) + 2):
        for start in range(len(words) - length + 1):
            piece = ' '.join(words[start:start + length])
            score = similarity(piece, place)
            if piece in place.split():  # "door" for "front door"
                score = max(score, 0.75)
            if score > best:
                best, found = score, (start, start + length)
    return best, found


def features(text, places):
    """A sentence as numbers: which words, word pairs and letter groups it has."""
    matches = [place_match(text, place) for place in places]
    words = text.split()
    if matches:
        score, (start, end) = max(matches)
        if score > 0.5:  # the name itself doesn't matter, only that there is one
            words = [*words[:start], '<place>', *words[end:]]
    parts = words + [f'{a} {b}' for a, b in zip(['<start>', *words], [*words, '<end>'])]
    parts += [f'#{group}' for word in words if word != '<place>' for group in letter_groups(word)]
    vector = np.zeros(FEATURES, dtype=np.float32)
    for part in parts:
        vector[zlib.crc32(part.encode()) % FEATURES] += 1
    return vector / max(np.linalg.norm(vector), 1e-6)


def softmax(values):
    values = np.asarray(values, dtype=float)
    powers = np.exp(values - values.max(axis=-1, keepdims=True))
    return powers / powers.sum(axis=-1, keepdims=True)


@dataclass
class MeaningModel:
    weights: np.ndarray  # one column per action
    offsets: np.ndarray
    sharpness: float  # how much a better name match counts
    unknown: float  # how good a match has to be to beat "a place I don't know"
    limit: float  # keep meanings at least this probable; set by conformal prediction

    @classmethod
    def load(cls, path=MODEL_FILE):
        with np.load(path) as saved:
            return cls(saved['weights'].astype(np.float32), saved['offsets'],
                       float(saved['sharpness']), float(saved['unknown']), float(saved['limit']))

    def save(self, path=MODEL_FILE):
        np.savez_compressed(path, weights=self.weights.astype(np.float16), offsets=self.offsets,
                            sharpness=self.sharpness, unknown=self.unknown, limit=self.limit)

    def probabilities(self, sentence, places):
        """{(action, place or None): probability}, adding up to 1."""
        text, places = tidy(sentence), sorted(set(places) - {'home'})
        actions = softmax(features(text, places) @ self.weights + self.offsets)
        result = {(action, None): float(p) for action, p in zip(ACTIONS, actions) if action != 'go'}
        matches = [place_match(text, place)[0] for place in places]
        shares = softmax(np.array([*matches, self.unknown]) * self.sharpness)
        for place, share in zip(places, shares):
            result['go', place] = float(actions[0] * share)
        # Being told to go somewhere it doesn't know is something it can't do.
        result['other', None] += float(actions[0] * shares[-1])
        return result

    def plausible(self, sentence, places):
        """The meanings that can't be ruled out, most likely first."""
        chances = self.probabilities(sentence, places)
        kept = [meaning for meaning, chance in chances.items() if chance >= self.limit]
        return sorted(kept, key=lambda meaning: -chances[meaning])


def is_tricky(sentence):
    return bool(TRICKY.search(tidy(sentence)))
