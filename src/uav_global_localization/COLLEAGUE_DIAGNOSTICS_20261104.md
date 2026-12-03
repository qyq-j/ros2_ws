# MB-01A live-query investigation

> Scope: the success below used the colleague's `maps/mb01a_small_20261103_165202` reference,
> not the current `site_mb01a` refined-keyframe export. For the current failure and offline
> ablations, see [site_mb01a diagnosis](DIAGNOSIS_SITE_MB01A_20261104.md).

## Confirmed cause and resolution

Later capture: 23,183 query points. ICP candidate 12 contained 128,236 points.
Candidate-only overlap was .5721. The *same aligned points* evaluated against
the complete saved map had overlap .8947; 7,478 query points were excluded by
candidate crop visibility, not by absence from the reference map. Median
whole-map nearest-neighbor distance was .0943 m. The visibly cyan structure
outside the green seed crop is not evidence of an incorrect coordinate frame.

Fix: retain the crop for BTC retrieval/initial pose; refine and validate against
the deduplicated union of immutable reference submaps (.2 m, 177,720 points).
No query points are added to the map. Existing .10 MSE, .65 overlap and three
independent-window checks remain. Set use_full_reference=false for old behavior.

Paired regression on the exact same capture:
- candidate-only: overlap .572, bounded MSE .0103, rejected;
- full-reference: overlap .896, bounded MSE .0139, accepted as one observation.
Reference self-test passed (translation .000366 m, rotation .00000271 rad,
overlap 1.000); this is not an accuracy test on unseen data.

Online restart reached three consistent windows, overlaps .885/.875/.883 and
MATCH_ACCEPTED at sensor-independent wall-log epoch 1793760775.257. Handoff
remained disabled. This establishes current global-match confirmation, not
continuous tracking health or independent ground-truth accuracy.
Live log: /tmp/btc_full_reference_live.log.

## Earlier experiments (before coverage correction)

Reference: maps/mb01a_small_20261103_165202/btc_official_map (13 crops from
aggregate RGB map, not original scan windows). Source metadata is in
btc_reference_r30/manifest.json. Query: one captured live accumulated window,
21,056 points. No flight commands or localizer handoff were issued.

| Profile | Query triangles | Result |
| --- | ---: | --- |
| upstream config_indoor.yaml | 0 | No descriptors |
| voxel minimum 5 | 457 | Retrieval rejected |
| voxel 1 m, minimum 5, four planes, summary 3 | 4622 | Retrieval rejected |
| existing btc_sim.yaml | 4527 | BTC candidate 1, score .224; ICP MSE .0696, overlap .323, rejected |

Increasing projection planes to 4/6, lowering coarse similarity, or cropping
query range to 20 m did not produce an accepted snapshot. These experimental
relaxations are NOT enabled by default.

The launch default is now the existing btc_sim.yaml. Same parameters generate
both reference and query descriptors. Final MSE .10 and overlap .65 and three
independent-window consistency requirements were not loosened.

Rebuilt adapter passes reference-submap regression: translation error .00614 m,
rotation error .0000847 rad, overlap .963 (experimental sparse profile). This is
a self-map implementation regression, not independent recognition validation.

Live restart produced thousands of query triangles and multiple ICP attempts;
observed overlap .449–.647 in early attempts, all rejected. No success claim.
Remaining hypotheses include cropped aggregate-map visibility mismatch, old
map deformation and incorrect candidate geometry. Distinguish them with real
reference scan windows and independent aligned-cloud inspection; do not force
acceptance by lowering the overlap threshold.

Runtime log: /tmp/btc_live_updated.log. Temporary offline logs:
/tmp/btc_sim_snapshot.log, /tmp/btc_sparse_selftest.log,
/tmp/btc_sparse_querytest.log. Temporary files do not survive WSL cleanup.
