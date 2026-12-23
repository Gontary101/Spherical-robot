# The film's recordings, packed

**Historical simulation only.** The 12 archived recordings lack the new force evidence. Use them for reference and drafts.
See [verification](../../handoff/verification.md) before making new recordings. No hardware was tested.

What the shots of the film are drawn from (robot, people and loads at every step, from the physics). They belong into `mk3/demo/rec/`, which git ignores because it changes all the time:

    mkdir -p mk3/demo/rec && for f in mk3/demo/recordings/*.tar.xz; do tar -C mk3/demo/rec -xJf $f; done

State of 23 December 2026, 15:20 UTC: `unfold` (shots home, end), `push`, `ramp`, `stairs`, `getup`, `round_*` (wide, zebra, kerb_low, people, sense, cafe, desk). Renewed when the film is finished.
