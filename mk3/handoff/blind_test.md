# Blind test: can somebody tell our frames from photographs?

**First test, 23 December 2026, 01:20 UTC, town J6: yes, every one.** A fresh reviewer (an AI model that knows nothing of the project, not a person) got 22 pictures of 1280x720 under neutral names: our ten J6 views without robot and people, and twelve views cut from panoramic photographs (Poly Haven, CC0). It was not told the ratio. Right: 22 of 22.

| our view | sure that it is generated | what gave it away |
|---|---|---|
| cafe | 82 % (alone about 70) | row of houses behind the trees flat, chairs identical and spotless |
| bench | 86 % (alone about 75) | wall blocks carry one printed skin of pits; bench metal cloudy all over |
| ramp | 88 % | stone pattern runs round the wall's corner like wallpaper; ramp has one swirl all over, no walking line, no dirt at the wall's foot |
| steps | 93 % | covered cars are smooth shells; two equal leaves side by side |
| wide | 93 % | evenly set props, nobody there, puddles with hard ragged edges, all panes equally dark |
| desk | 94 % | shelves all filled from the left, tote bag like moulded, sun patch without a window's outline |
| lane | 95 % | tablecloths stiff with an arch cut in, pumpkins without scars |
| vase | 97 % | coat a hollow shell, scarf in ruler-straight pleats, desk of clean single props |
| cheese | 97 % | perfect cylinders, blank price cards, no reflection in the pane |
| stall | 98 % | the same plant turned and repeated, petals of paper |

**The five tells, worst first**
1. Soft and living things are stiff shells or flat cards (coat, scarf, tablecloths, car covers, bag, flowers).
2. Copies and too-regular sets (books, pots, jars, chairs, bollards).
3. Wear is a skin laid over everything instead of the trace of water, feet and hands: no streaks below the coping, no damp dark foot, no dirt in the corner, no polished walking line, no stones that show two faces of one block at a corner.
4. A set without life: nothing left lying by accident, no stickers, cable ties, cigarette ends, repairs.
5. Glass, water and light behave like effects: panes all alike, puddles without a damp margin, one brownish grade and one even grain over bright and dark alike.

**To repeat it:** `mk3/demo/blind/get.py <folder>` fetches the panoramas, `mix.py <work folder> <picture folder> <folder with our pictures and nothing else>` (fourteen photographs of the second test; add `first` for the twelve of the first) cuts, shuffles and writes the key OUTSIDE the picture folder; the reviewer opens only the pictures. Always a fresh reviewer. Limits of the test: pictures of one place come in groups, so one that is found out helps to find the others; no person has judged yet.
