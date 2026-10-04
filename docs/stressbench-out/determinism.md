
### Determinism (T7 real, LC2)

| h | threads | u hash | painted hash | shell hash | iters |
|---|---|---|---|---|---|
| 0.5 | 1 | e500df3e5d42360e | cdf0d6a183076a83 | d1c024f373e6bacb | 62 |
| 0.5 | 2 | 4e27a65f5b906df9 | 293e0be1598f26a7 | e037c675bf57443c | 81 |
| 0.5 | 8 | 6a469521f31c1655 | fe7ef4f29af5f7a2 | 41bcd990b6c20cb3 | 70 |
| 0.5 | 16 | 6a469521f31c1655 | fe7ef4f29af5f7a2 | 41bcd990b6c20cb3 | 70 |
| 0.5 | 16 | 6a469521f31c1655 | fe7ef4f29af5f7a2 | 41bcd990b6c20cb3 | 70 |

h = 0.5: worst max|Δu|/max|u| = 1.08e-7; worst relative change of the painted peak 2.18e-7, of the shell peak 7.92e-8

**h = 0.5: NOT bit-identical**

| h | threads | u hash | painted hash | shell hash | iters |
|---|---|---|---|---|---|
| 0.25 | 1 | 05a6192015ff8045 | 8978ac547643b8b8 | 381a8686823f18dd | 108 |
| 0.25 | 2 | add24781a55830eb | 9d2529a014f7fbc8 | 62c8edf3f48c8325 | 108 |
| 0.25 | 8 | 231497105b041e56 | ec40adf904598370 | c9ae454fbca205e1 | 108 |
| 0.25 | 16 | bb0b4dc8a03141f2 | b00397386893a174 | 96ecdf49c95f4d6a | 105 |
| 0.25 | 16 | 7064da2d39d41b4f | a63505c2f097b563 | ea4c021f87056a24 | 108 |

h = 0.25: worst max|Δu|/max|u| = 5.29e-8; worst relative change of the painted peak 0.00e0, of the shell peak 0.00e0

**h = 0.25: NOT bit-identical**

| h | threads | u hash | painted hash | shell hash | iters |
|---|---|---|---|---|---|
