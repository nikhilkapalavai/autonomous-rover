### Normal rooms

100 rooms, the same ones for every method.

| Method | Reached goal | Likely range | Collisions | Ran out of time | Average time | Path efficiency | Typical closest gap |
| --- | --- | --- | --- | --- | --- | --- | --- |
| Nav2 (MPPI) | 97.0% | 92% to 99% | 0 | 3 | 26.3 s | 0.90 | 32 cm |
| Custom, learned margin | 98.0% | 93% to 99% | 1 | 1 | 22.5 s | 0.86 | 25 cm |

Room-by-room comparison:

| Comparison | Only the first succeeded | Only the second succeeded | Chance of a split this uneven by luck |
| --- | --- | --- | --- |
| Custom, learned margin against Nav2 (MPPI) | 2 | 1 | 100.0% |

### Busy rooms

300 rooms, the same ones for every method.

| Method | Reached goal | Likely range | Collisions | Ran out of time | Average time | Path efficiency | Typical closest gap |
| --- | --- | --- | --- | --- | --- | --- | --- |
| Nav2 (MPPI) | 92.0% | 88% to 95% | 19 | 5 | 26.5 s | 0.91 | 27 cm |
| Custom, no extra margin | 97.0% | 94% to 98% | 6 | 3 | 21.5 s | 0.88 | 21 cm |
| Custom, fixed margin | 99.0% | 97% to 100% | 2 | 1 | 24.2 s | 0.85 | 20 cm |
| Custom, learned margin | 99.3% | 98% to 100% | 2 | 0 | 24.3 s | 0.85 | 21 cm |

Room-by-room comparison:

| Comparison | Only the first succeeded | Only the second succeeded | Chance of a split this uneven by luck |
| --- | --- | --- | --- |
| Custom, learned margin against Nav2 (MPPI) | 23 | 1 | under 0.1% |
| Custom, learned margin against Custom, no extra margin | 8 | 1 | 3.9% |
| Custom, learned margin against Custom, fixed margin | 3 | 2 | 100.0% |
