### Normal rooms

100 rooms, the same ones for every method.

| Method | Reached goal | Likely range | Collisions | Ran out of time | Average time | Path efficiency | Typical closest gap |
| --- | --- | --- | --- | --- | --- | --- | --- |
| Nav2 (MPPI) | 96.0% | 90% to 98% | 0 | 4 | 26.8 s | 0.90 | 31 cm |
| Custom, learned margin | 99.0% | 95% to 100% | 1 | 0 | 23.5 s | 0.86 | 24 cm |

Room-by-room comparison:

| Comparison | Only the first succeeded | Only the second succeeded | Chance of a split this uneven by luck |
| --- | --- | --- | --- |
| Custom, learned margin against Nav2 (MPPI) | 4 | 1 | 37.5% |

### Busy rooms

300 rooms, the same ones for every method.

| Method | Reached goal | Likely range | Collisions | Ran out of time | Average time | Path efficiency | Typical closest gap |
| --- | --- | --- | --- | --- | --- | --- | --- |
| Nav2 (MPPI) | 92.0% | 88% to 95% | 19 | 5 | 26.5 s | 0.91 | 27 cm |
| Custom, no extra margin | 97.7% | 95% to 99% | 5 | 2 | 21.7 s | 0.88 | 21 cm |
| Custom, fixed margin | 99.7% | 98% to 100% | 0 | 1 | 24.3 s | 0.85 | 20 cm |
| Custom, learned margin | 99.3% | 98% to 100% | 2 | 0 | 24.5 s | 0.85 | 20 cm |

Room-by-room comparison:

| Comparison | Only the first succeeded | Only the second succeeded | Chance of a split this uneven by luck |
| --- | --- | --- | --- |
| Custom, learned margin against Nav2 (MPPI) | 23 | 1 | under 0.1% |
| Custom, learned margin against Custom, no extra margin | 7 | 2 | 18.0% |
| Custom, learned margin against Custom, fixed margin | 1 | 2 | 100.0% |
