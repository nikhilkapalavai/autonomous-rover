from roadcheck.labels import Box
from roadcheck.place import Shot
from roadcheck.street import compare, pick


def test_photos_are_picked_at_random_and_grouped_by_piece_of_road():
    shots = [Shot(f'1/{i:05d}.jpg', '1', '77', 0.0, i * 10.0, 0.0) for i in range(200)]
    chosen = pick(shots, most=60)
    names = [p['name'] for p in chosen]
    assert len(set(names)) == 60 and chosen == pick(shots, most=60)
    assert names != sorted(names)                          # not simply the first stretch of the trip
    north = {s.name: s.north for s in shots}
    for piece in {p['piece'] for p in chosen}:
        together = [north[p['name']] for p in chosen if p['piece'] == piece]
        assert max(together) - min(together) <= 50
    assert len(pick(shots[:5], most=60)) == 5


def test_marks_are_scored_in_pixels_and_clean_photos_are_counted():
    marked = [{'name': 'a', 'piece': 0, 'boxes': [['D40', 0.1, 0.5, 0.2, 0.6]]},
              {'name': 'b', 'piece': 1, 'boxes': []}, {'name': 'c', 'piece': 2, 'boxes': []}]
    found = [(1000, 500, [Box('D40', 100, 250, 200, 300, 0.8)]),
             (1000, 500, [Box('D00', 10, 10, 50, 90, 0.7)]),
             (1000, 500, [Box('D00', 10, 10, 50, 90, 0.2)])]       # below the cut-off
    result = compare(marked, found, 0.5)
    assert result['kinds']['pothole'] == {'found': 1, 'false_alarms': 0, 'missed': 0, 'f1': 1.0}
    assert result['kinds']['crack along the road']['false_alarms'] == 1
    assert (result['clean_photos'], result['clean_photos_with_a_false_alarm']) == (2, 1)
