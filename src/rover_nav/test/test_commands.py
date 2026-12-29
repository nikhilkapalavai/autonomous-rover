import pytest

from rover_nav.commands import Problem, Step, understand

PLACES = ['desk', 'front door', 'back door', 'kitchen']


@pytest.mark.parametrize('text, steps', [
    ('go to the desk', [Step('go', 'desk')]),
    ('Rover, please drive over to the kitchen!', [Step('go', 'kitchen')]),
    ('go to teh kichen'.replace('teh', 'the'), [Step('go', 'kitchen')]),
    ('take this to the front door', [Step('go', 'front door')]),
    ('come back', [Step('go', 'home')]),
    ('return', [Step('go', 'home')]),
    ('go to the desk, wait 5 seconds, then come back',
     [Step('go', 'desk'), Step('wait', 5.0), Step('go', 'home')]),
    ('go to the desk and then go to the kitchen', [Step('go', 'desk'), Step('go', 'kitchen')]),
    ('go to the kitchen and wait two minutes', [Step('go', 'kitchen'), Step('wait', 120.0)]),
    ('wait 1.5 minutes', [Step('wait', 90.0)]),
    ('follow me', [Step('follow')]),
    ('deliver this to the desk', [Step('go', 'desk')]),
    ('kitchen', [Step('go', 'kitchen')]),
    ('go to the kitchen and the desk', [Step('go', 'kitchen'), Step('go', 'desk')]),
    ('go back to the start', [Step('go', 'home')]),
    ('wait there for half a minute', [Step('wait', 30.0)]),
    ('stop following me', [Step('stop')]),
    ('STOP', [Step('stop')]),
    ('explore the room', [Step('explore')]),
    ('save this place as the couch', [Step('save', 'couch')]),
    ('remember this as window, then come back, then go to window',
     [Step('save', 'window'), Step('go', 'home'), Step('go', 'window')]),
])
def test_understands(text, steps):
    assert understand(text, PLACES) == steps


@pytest.mark.parametrize('text, expected', [
    ('go to the moon', "don't know a place"),
    ('go to the door', 'Did you mean back door or front door?'),
    ('make me a sandwich', "don't understand"),
    ('go to the desk then do a backflip', "don't understand"),
    ('wait 3 hours', "don't understand"),
    ('wait 45 minutes', 'up to 10 minutes'),
    ('wait banana seconds', 'how long'),
    ('follow me then go to the desk', 'has to come last'),
    ('forget home', 'remember home'),
    ('go to the kitchen at 5 pm', "don't know a place"),
    ('go to the kitchen or the desk', "don't know a place"),
    ('', 'nothing to do'),
])
def test_refuses_instead_of_guessing(text, expected):
    answer = understand(text, PLACES)
    assert isinstance(answer, Problem)
    assert expected in answer.message


def test_a_bad_step_stops_the_whole_plan():
    """The rover must not set off and then find out it can't finish."""
    assert isinstance(understand('go to the desk, then go to narnia', PLACES), Problem)
