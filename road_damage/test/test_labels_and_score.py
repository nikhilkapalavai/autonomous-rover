import numpy as np

from roadcheck.labels import Box, block_of, number, read_labels, split_by_block, yolo_lines
from roadcheck.score import best_confidence, count, f1, f1_range, overlap

LABEL = '''<annotation><size><width>640</width><height>640</height></size>
<object><name>D40</name><bndbox><xmin>100</xmin><ymin>300</ymin><xmax>200</xmax><ymax>350</ymax></bndbox></object>
<object><name>D20</name><bndbox><xmin>600.5</xmin><ymin>400</ymin><xmax>700</xmax><ymax>500</ymax></bndbox></object>
<object><name>Repair</name><bndbox><xmin>1</xmin><ymin>1</ymin><xmax>9</xmax><ymax>9</ymax></bndbox></object>
<object><name>D00</name><bndbox><xmin>50</xmin><ymin>60</ymin><xmax>50</xmax><ymax>90</ymax></bndbox></object>
</annotation>'''


def test_labels_keep_four_kinds_and_stay_inside_the_photo():
    width, height, boxes = read_labels(LABEL)
    assert (width, height) == (640, 640)
    assert [b.kind for b in boxes] == ['D40', 'D20']     # other kind and empty box left out
    assert boxes[1].right == 640
    assert yolo_lines(width, height, boxes)[0] == '3 0.234375 0.507812 0.156250 0.078125'


def test_training_and_test_photos_are_never_neighbours():
    names = [f'United_States_{i:06d}.jpg' for i in range(5000)]
    train, test = split_by_block(names)
    assert 0.18 < len(test) / len(names) < 0.22
    a, b = (np.array([number(n) for n in part]) for part in (train, test))
    assert np.abs(a[:, None] - b[None, :]).min() > 3


def test_choosing_photos_come_from_other_blocks_than_training_and_test():
    names = [f'United_States_{i:06d}.jpg' for i in range(5000)]
    rest, test = split_by_block(names)
    train, choose = split_by_block(rest, every=8)
    blocks = [{block_of(n) for n in part} for part in (train, choose, test)]
    assert all(blocks) and not blocks[0] & blocks[1] and not (blocks[0] | blocks[1]) & blocks[2]


def test_overlap():
    a = Box('D40', 0, 0, 10, 10)
    assert overlap(a, a) == 1
    assert overlap(a, Box('D40', 5, 0, 15, 10)) == 1 / 3
    assert overlap(a, Box('D40', 10, 0, 20, 10)) == 0


def test_each_label_is_used_once_and_the_kind_must_match():
    label = [Box('D40', 0, 0, 10, 10), Box('D00', 50, 50, 60, 90)]
    found = [Box('D40', 0, 0, 10, 10, 0.9), Box('D40', 0, 0, 10, 9, 0.8), Box('D10', 50, 50, 60, 90, 0.7)]
    result = count(found, label)
    assert result[3].tolist() == [1, 1, 0]      # the second pothole find is a false alarm
    assert result[0].tolist() == [0, 0, 1]      # the crack was called the wrong kind
    assert result[1].tolist() == [0, 1, 0]


def test_f1():
    assert f1([8, 2, 2]) == 0.8
    assert f1([0, 0, 0]) == 0


def test_the_range_holds_the_score_and_is_wider_when_blocks_differ():
    rng = np.random.default_rng(1)
    blocks = np.repeat(np.arange(20), 30)
    same = np.zeros((600, 4, 3), int)
    same[:, 0, 0] = rng.random(600) < 0.7
    same[:, 0, 2] = 1 - same[:, 0, 0]
    varied = np.zeros_like(same)
    varied[:, 0, 0] = rng.random(600) < np.where(blocks % 2, 0.95, 0.45)
    varied[:, 0, 2] = 1 - varied[:, 0, 0]
    ranges = [f1_range(c, blocks) for c in (same, varied)]
    for counts, (low, high) in zip((same, varied), ranges):
        assert low < f1(counts.sum(axis=(0, 1))) < high
    assert ranges[1][1] - ranges[1][0] > 1.5 * (ranges[0][1] - ranges[0][0])


def test_best_confidence_drops_unsure_false_alarms():
    real = Box('D40', 0, 0, 10, 10)
    photos = [([Box('D40', 0, 0, 10, 10, 0.6), Box('D40', 50, 50, 60, 60, 0.3)], [real])] * 5
    assert 0.3 < best_confidence(photos) <= 0.6
