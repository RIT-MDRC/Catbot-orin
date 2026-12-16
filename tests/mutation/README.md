# Ground tracker mutation testing

Run from the Orin repository root with `external/catbot-common` initialized
and the test-only Catbot checkout present at `external/Catbot`:

```sh
uv run --locked --project tests/mutation python tests/mutation/run.py \
  --profile all --output /tmp/ground-mutations
```

The output directory must be new or empty and outside the checkout. The runner
copies source and tests there, passes the unmodified test baseline, then runs
Cosmic Ray against that disposable copy. It checks that Cosmic Ray restores the
source after each completed campaign. Your working tree is never mutated.

The separate locked Python 3.14 environment includes Open3D and does not require
ROS, policy artifacts, Torch, robot access, or a running scenario. Linux needs
`libgl1` and `libegl1`. The **Ground tracker mutation tests** workflow can also be
started manually in GitHub Actions; it uploads the complete campaign artifacts.
Mutation testing is intentionally separate from the required unit and ROS jobs.

| Profile | Production behavior mutated | Tests run |
| --- | --- | --- |
| `tracker` | `GroundFilter` and `GroundTracker` | Ground tracker observations, reset and status |
| `geometry` | Depth-to-world projection, plane selection, isolated estimator | Synthetic depth/clouds and real estimator process recovery |
| `commands` | Bridge Operator cmd override, delivery and worker loop | Bridge adapter tests with ROS boundaries doubled |
| `status` | Orin supervisor `GroundStatus` | Report validation and freshness |

Use `--profile tracker` (or another table entry) for a focused campaign, or
`--baseline-only` to check the selected environment and test commands first.
`all` runs the four profiles sequentially. Native process startup makes geometry
the slowest campaign. ROS adapter mutations are outside this runner's scope;
their Python 3.10 environment remains covered by the separate ROS regressions.

Each campaign retains `manifest.json`, the Cosmic Ray configuration, logs,
`session.sqlite`, and `results.json`. The top-level `summary.json` combines the
profile summaries. Reports record the exact test command, tool/Python versions,
source/test/fixture hashes, selected and generated counts, and each mutant's diff
and test output. Reports can be refreshed from a completed campaign with:

```sh
uv run --locked --project tests/mutation python tests/mutation/run.py \
  --summarize /tmp/ground-mutations
```

The score is `killed / (killed + survived)`. Invalid mutations and timeouts are
reported separately and excluded from that denominator. Selection is restricted
to the listed function bodies and the operator catalogue recorded in the report:
comparisons, boolean logic, arithmetic, numeric literals, and loop control.
Imports, signatures, module configuration and nonsensical float bit shifts are
excluded explicitly; generated-but-unselected mutations are marked skipped.

A survivor is a review prompt, not automatically a bug. Inspect its diff and
observable outcome before adding a test. Some are equivalent, alter only a
numerical tolerance or display precision, or need a different integration
boundary. Keep those visible rather than testing private fields or suppressing
mutations to raise the score. There is no score gate yet; strengthen tests in
later passes against meaningful survivors.
