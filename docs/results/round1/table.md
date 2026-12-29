### Normal rooms

100 rooms, the same ones for every method.

| Method | Reached goal | Likely range | Collisions | Ran out of time | Average time | Path efficiency | Typical closest gap |
| --- | --- | --- | --- | --- | --- | --- | --- |
| Nav2 (MPPI) | 98.0% | 93% to 99% | 1 | 1 | 25.0 s | 0.93 | 33 cm |
| Custom, learned margin | 97.0% | 92% to 99% | 2 | 1 | 22.4 s | 0.90 | 27 cm |

Room-by-room comparison:

| Comparison | Only the first succeeded | Only the second succeeded | Chance of a split this uneven by luck |
| --- | --- | --- | --- |
| Custom, learned margin against Nav2 (MPPI) | 1 | 2 | 100.0% |

### Busy rooms

300 rooms, the same ones for every method.

| Method | Reached goal | Likely range | Collisions | Ran out of time | Average time | Path efficiency | Typical closest gap |
| --- | --- | --- | --- | --- | --- | --- | --- |
| Nav2 (MPPI) | 92.7% | 89% to 95% | 16 | 6 | 25.9 s | 0.92 | 28 cm |
| Custom, no extra margin | 98.7% | 97% to 99% | 3 | 1 | 22.6 s | 0.88 | 22 cm |
| Custom, fixed margin | 99.0% | 97% to 100% | 2 | 1 | 25.6 s | 0.85 | 22 cm |
| Custom, learned margin | 98.0% | 96% to 99% | 5 | 1 | 24.7 s | 0.86 | 22 cm |

Room-by-room comparison:

| Comparison | Only the first succeeded | Only the second succeeded | Chance of a split this uneven by luck |
| --- | --- | --- | --- |
| Custom, learned margin against Nav2 (MPPI) | 19 | 3 | under 0.1% |
| Custom, learned margin against Custom, no extra margin | 4 | 6 | 75.4% |
| Custom, learned margin against Custom, fixed margin | 2 | 5 | 45.3% |
