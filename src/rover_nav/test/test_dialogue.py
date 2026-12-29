import numpy as np
import pytest

from rover_nav.commands import Step
from rover_nav.dialogue import Dialogue
from rover_nav.meaning import MeaningModel, similarity

PLACES = ['desk', 'front door', 'back door', 'kitchen', 'printer']
GO_DESK, HOME = Step('go', 'desk'), Step('go', 'home')


@pytest.fixture
def rover():
    return Dialogue()


def test_does_clear_commands_without_asking(rover):
    assert rover.hear('go to the desk, then come back', PLACES).steps == (GO_DESK, HOME)


def test_asks_when_a_name_fits_two_places_then_uses_the_answer(rover):
    reply = rover.hear('go to the door', PLACES)
    assert reply.asking and 'back door' in reply.say and 'front door' in reply.say
    assert rover.hear('the front one', PLACES).steps == (Step('go', 'front door'),)


@pytest.mark.parametrize('answer, place', [
    ('front door', 'front door'), ('the second one', 'front door'), ('first', 'back door')])
def test_understands_different_ways_to_answer(rover, answer, place):
    rover.hear('go to the door', PLACES)
    assert rover.hear(answer, PLACES).steps == (Step('go', place),)


def test_carries_on_with_the_rest_after_an_answer(rover):
    rover.hear('go to the door, wait 5 seconds, then come back', PLACES)
    steps = rover.hear('front door', PLACES).steps
    assert steps == (Step('go', 'front door'), Step('wait', 5.0), HOME)


def test_yes_is_not_enough_when_there_are_two_options(rover):
    rover.hear('go to the door', PLACES)
    assert rover.hear('yes', PLACES).asking
    assert rover.hear('front door', PLACES).steps


def test_a_new_command_replaces_the_question(rover):
    rover.hear('go to the door', PLACES)
    assert rover.hear('stop', PLACES).steps == (Step('stop'),)
    assert rover.question is None


def test_no_cancels(rover):
    rover.hear('go to the door', PLACES)
    reply = rover.hear('no', PLACES)
    assert not reply.steps and not reply.asking


@pytest.mark.parametrize('text', [
    "don't go to the kitchen", 'go to the kitchen or the desk', 'go to the desk if it is free',
    'never go near the printer', 'go to the kitchen at 5 pm', 'before you come home, go to the desk'])
def test_never_acts_on_tricky_sentences_without_asking(rover, text):
    assert not rover.hear(text, PLACES).steps


@pytest.mark.parametrize('text', ['do the dishes', 'whats the weather like', 'ram the desk'])
def test_does_not_act_on_things_it_cannot_do(rover, text):
    assert not rover.hear(text, PLACES).steps


def test_probabilities_add_up_to_one():
    chances = MeaningModel.load().probabilities('go to the desk', PLACES)
    assert sum(chances.values()) == pytest.approx(1)


def test_similar_words_score_higher():
    assert similarity('kitchin', 'kitchen') > similarity('chicken', 'kitchen') > 0
    assert np.isclose(similarity('desk', 'desk'), 1)
