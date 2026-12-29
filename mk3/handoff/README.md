# Mk3 technical records

Start with the [engineering handoff](../../HANDOFF.md) for priorities and the [run guide](../README.md) for commands. These records explain why decisions were made. Each result applies to the revision, input table and protocol named in its study. Earlier assembly counts, scores and production plans are historical.

## Working references

| Question | Read first | Supporting studies |
|---|---|---|
| Which assembly and inertias? | [Mechanical baseline](../evidence/mechanics/) | [CAD](../cad/) · [Assembly verification procedure](freeze.md) |
| What loads must each component carry? | [Load basis](load_basis.md) | [Arm contact](../cad/arm_detent.py) · [Snout threads](../cad/SNOUT_THREADS.md) |
| Why the channel and printed rim? | [Deck and rim findings](../evidence/mechanics/#deck-rim-and-folding-interfaces) | [Redesign](redesign.md) · [Cold transfer](cold_rim.md) · [Folding clearance](pre_render.md#folded-front-skate-and-loaded-wheel-clearance) |
| Can it brake with its arms raised? | [Motion evidence](../evidence/motion/#downhill-control-and-braking) | [Free rolling](free_roll.md) · [Attitude](attitude.md) · [Arms clear](arms_clear.md) · [Rolling trial](rolling.md) · [Service brake](../bench/getup_power/BRAKING.md) |
| Can it recover safely? | [Recovery trial](getup.md) | [Arm sweep](recovery_sweep.md) · [Paired inertias](../bench/getup_power/INERTIA.md) |
| What happens on stairs? | [35B replay](../stairs/) | [Historical proof](stairs.md) · [Viability](stair_viability.md) · [Transfer](stair_transfer.md) · [Datum](stair_datum.md) · [Support](stair_support.md) · [Revision 35](../bench/stair_crest/travel/FOLLOWUP.md#revision-35) |
| Can it navigate the campus? | [Mission record](campus_take.md) | [Map and shared sweeps](../slam/SWEEPS.md) · [Drop inspection](inspect_drop.md) · [Actor clearance](actor_clearance.md) · [D41 viewer](../autonomy/tools/route/) |
| How does it keep the selected person? | [Corrected-table comparison](../evidence/motion/#cooperative-following-fails-on-the-corrected-table) | [Visibility](follow_safe.md) · [Association](follow_association.md) · [Confirmation](follow_confirmation.md) · [Clearance](guide_clearance.md) · [Floor](mission_floor.md) |
| When may it report an object? | [Offline study](../recognition/report_study/) | [Recognition measurements](../recognition/) · [Validation proposal](../recognition/report_study/VALIDATION.md) |
| Which files made the film? | [Delivered edition](film_edition.md) | [Production](../demo/film/tools/cinema/) · [Town](../demo/world/scene/) · [Workshop](workshop_check.md) · [Score](soundtrack.md) |

## Earlier work and deferred checks

- [Verification](verification.md), [load paths](load_path.md), [pre-render checks](pre_render.md), [guided integration](integration.md) and [ribbon experiment](ribbon.md) describe distinct intermediate designs. Their results are retained to explain failures and model changes.
- Earlier [body](body.md), [wheel](wheel.md), [control](control.md), [autonomy](autonomy.md) and [research](research.md) notes retain the assumptions behind the studies. Some inputs are only in the [earlier revisions](../README.md#recover-earlier-work).
- [Film planning](film.md), [robot staging](film_robot.md), [world construction](world.md), [nature](nature.md), [visual comparison](blind_test.md) and [surface contacts](touch.md) predate the final delivery record.
- [Electrical](../cad/POWER.md) and [thermal](thermal.md) qualification is on hold. [Compute tools](tools/) are optional for historical work.
