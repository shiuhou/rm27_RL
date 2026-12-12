# RM27 Agile Flight RL

This workspace contains the ASM2 simulation, control, and evaluation code and the
earlier SimpleFlight research implementation.

The research studies a micro-quadrotor approaching a research contact surface,
performing controlled contact, separating, and recovering stable flight.

- [Research specification](.agents/docs/SPEC.md)
- [Design and simulation commands](.agents/docs/DESIGN.md)
- [Milestones and verification status](.agents/docs/ROADMAP.md)
- [Engineering workflow](AGENTS.md)
- [ASM2 model release and verification](artifacts/asm2_model_release/README.md)
- [Isaac runtime build and GPU checks](.agents/docs/DESIGN.md#34-isaac-runtime-on-the-rtx-4090)

The root repository includes project source, launchers, configurations, tests,
shared documentation and versioned model assets under `assets/asm2/`. Each
experiment also needs its pinned upstream checkouts and the additional inputs
listed in its configuration. Local plans and run records live under `.agents/`.

Current research status and the active experiment boundary are maintained in
the [roadmap's current-status block](.agents/docs/ROADMAP.md#current-status).
Historical R8/R9, C1, the native full-task pilot and the recovery-reward study
retain their recorded No-Go results. A new study has its own identity and budget;
historical commands or closed ledgers do not authorize another experiment.

## Observe saved experiments

The observation tools read saved Native full-task records without importing the
learner, scorer or simulator. Run these commands from the repository root:

```bash
python3 -m tools.observation --help
python3 -m tools.observation check \
  --study-root .agents/runs/n1-r9-normal-entry/full-task-approach-v2
python3 -m tools.observation snapshot \
  --study-root .agents/runs/n1-r9-normal-entry/full-task-approach-v2 \
  --study-root .agents/runs/n1-r9-normal-entry/full-task-recovery-v1
python3 -m tools.observation index
python3 -m tools.observation test --suite tools
```

The source directories stay read-only. Generated snapshots, indexes and sync
state use `.agents/runs/rm27-observer/` by default; `--output` selects another
tool-owned output directory. `index` reports logical file bytes, provenance and
available checkpoints/evaluations/replays; it does not move or delete evidence.
Without `--study-root`, `snapshot` and `sync` select approach-v2 and recovery-v1.
The default index covers `.agents/runs/` and `artifacts/`; repeat `--root` to select
specific evidence directories.

W&B is the main online viewing entry. Its SDK and Report dependencies use a
separate environment:

```bash
python3 -m venv .venv/observation
.venv/observation/bin/python -m pip install -r tools/observation/requirements.txt
.venv/observation/bin/wandb login
.venv/observation/bin/python -m tools.observation sync \
  --study-root .agents/runs/n1-r9-normal-entry/full-task-approach-v2 \
  --study-root .agents/runs/n1-r9-normal-entry/full-task-recovery-v1 --watch
```

The destination is the existing project in `configs/rm27_wandb.json`. Online sync
requires verified access to that project; missing authentication is reported as
BLOCKED. A dedicated Report is created without replacing the existing Workspace.
Omit `--watch` for one synchronization pass; add `--offline` to produce SDK offline
evidence without publishing a Report. Watch mode checks saved updates every
30 seconds and finishes once every selected arm has saved completion and a
closed ledger. It does not start or resume training.
If postprocessing saves the replay after the watch exits, run `sync` once more
to attach the verified HTML to the same report.

If W&B login reports `Invalid API key` followed by an HTML 403, run
`python3 -m tools.observation probe-wandb` from the repository root. This checks
the API without sending a key. `WANDB_API_HTTP_403_HTML` indicates the endpoint
refuses the anonymous probe too. Restore API access from the RM27 host before
retrying `wandb login --cloud --verify`. Then run
`python3 -m tools.observation probe-wandb --project` to check the configured
project using the local credentials.

The report keeps stochastic training, fixed checkpoint development evaluation,
normal entry and late starts separate. Every rate retains its denominator;
incomplete tail episodes remain pending. Reward is an arm-specific diagnostic,
not a cross-formula ranking. Current fixed evaluations are development data,
not independent held-out qualification. Saved HTML replay artifacts can be
downloaded and opened in a browser; the case table identifies available clips.
Missing clips are shown explicitly. See [the observation data contract](.agents/docs/DESIGN.md#121-saved-data-observation).

## Environments and checks

There is no single environment that represents all historical experiments.
Use the environment matching the command and its saved receipt:

| Work | Environment and inputs | Verification entry |
| --- | --- | --- |
| Snapshot, index, check, tool tests | Host Python 3.10+ standard library; saved JSON/JSONL for study views | Commands above; no GPU or simulator |
| W&B sync and Report | `.venv/observation`; pinned tool requirements; configured project access for online mode | `sync`, or `sync --offline` |
| Selected CPU logic tests | Test-specific NumPy/SciPy/Torch dependencies listed by the selector | `test --suite cpu --list`, then select `--python` explicitly if needed |
| Saved-record tests | Matching CPU environment plus the original archives, model assets and receipt hashes | `test --suite archive --list` |
| CUDA tensor tests | Matching Torch/CUDA runtime and an explicit CUDA test selection | `test --suite cuda --list` |
| Native/Isaac experiments | The study-pinned Docker image, overlay, assets, source hashes and authorization | Existing research launcher; consumes its declared experiment budget |

`check` diagnoses missing inputs, optional packages and source identity without
installing packages or repairing the active runtime. The test selector reports
missing fixtures as BLOCKED; a successful tool test does not certify an unrelated
archived or simulator suite. Avoid unrestricted test discovery when the intended
scope is saved-data inspection.

The current native full-task study records Python 3.10.15, NumPy 1.26.4,
Torch 2.5.1+cu124 and MuJoCo 3.12.0 in its study manifest. Its launcher also needs
the pinned image and local MuJoCo overlay. These are distinct from the Isaac
runtime in DESIGN §3.4 and the separate model-release build requirements. A fresh
clone supplies source and documentation, not those local runtimes or archives.

## Choose the appropriate entry

| Entry | Behavior |
| --- | --- |
| `python3 -m tools.observation ...` | Reads saved evidence; only `sync` in online mode writes to W&B |
| Saved `representative-replay.html` | Browser playback of embedded recorded poses; no simulation |
| `run_asm2_flight_viewer.sh` with a compatible saved recording | Isaac GPU/WebRTC rendering; no physics during playback |
| `run_asm2_full_task_recovery.sh` | Starts pinned GPU Docker, including its offline diagnostic modes; `run` consumes the study budget |
| `run_asm2_flight.sh`, contact/collision launchers, `run_visual_replay.sh` | May construct or advance a simulator; the legacy replay launcher includes closed-loop modes |

Use the new tool's local `--help` and `check` for observation setup. Some research
launchers start Docker before the underlying module parses `--help`; they are not
general-purpose read-only diagnostics. Existing launchers and archived scripts
remain in place to preserve their frozen identities.

## Archived shared-handover inputs

The following input identities belong to the shared-handover consumer work.
Their remaining runtime gates are separate from the current local Native
full-task study; latest research priority is recorded in the roadmap.

The shared-handover consumer and its tests require the separately acquired G0
release subset from
[`shiuhou/rm27_drones`](https://github.com/shiuhou/rm27_drones/tree/9ea80518259173c15882ae8a3ab6059eb2643336),
revision `9ea80518259173c15882ae8a3ab6059eb2643336`, at
`upstream/rm27_g0/9ea8051/`, and the original receiver receipt at
`.agents/runs/n1-r9-a/acquisition.json` (SHA-256
`0fd9e74b8b99edd15da1b5986ea4fcfbb498fc1e09962e52ed1203cd90eb1641`).
These inputs are not included in this repository. Provision the pinned inputs
before running `tests/test_asm2_shared_handover.py`; a fresh clone alone is
insufficient. Keep receipt identity checks intact. See
[DESIGN §6.5](.agents/docs/DESIGN.md#65-n1r9-a-shared-scenario-consumer--fixed-handover-protocol)
for the supported offline scope and remaining dependencies.

The later published recorded closure `19846d09ec7d6da2d4e48c790be2b95b59a507be`
is supported through the explicit `--release` option of `rm27_asm2.shared_handover`.
It requires the immutable manager-delivered package at
`upstream/rm27_g0/19846d09ec7d6da2d4e48c790be2b95b59a507be/`, including its pinned
`delivery_manifest.json`. This adds three offline admitted simulated estimates
(six catalogued scenarios total), but no eligible Actor input or native evaluation:
target registration remains missing in that immutable parent. The default consumer still selects the old
release. Separate processes prevent mixing official modules from the two releases.

The separately delivered target-r1 revision `e3274c608956` resolves offline 45D
projection for those three recorded slices. It is locally committed/delivered,
not pushed. `rm27_asm2.handover_shadow` consumes pinned completed projection
receipts for non-actuating Fixed A analysis; it is not a runtime admission adapter.
Three shadow inferences and four new CPU tests pass. Physical branching and CTBR
authority remain blocked; no native evaluation or PPO was run. The historical
receipts and their scope are documented in
[DESIGN §6.5](.agents/docs/DESIGN.md#65-n1r9-a-shared-scenario-consumer--fixed-handover-protocol).

The later branch-evidence workspace snapshot `fab30dd23f37` (uncommitted on
`e3274c608956`) supplies authentic 63D physical boundaries and held-command timing.
`rm27_asm2.branch_boundary` checks saved motor endpoints without stepping a plant.
Three recorded intervals agree to float64 precision; source-model physics replay
now passes bitwise for three 5 ms intervals using the delivered original MJB. Exact process resume, runtime authority and
cross-model qualification remain separate blocked gates. The local CTBR allocator
does not yet reproduce the three recorded source motor commands; offline interface
semantics remains a dependency for that shared-runtime path. This historical
boundary does not describe the budget of a separately authorized local study.

The upstream checkouts are separate Git repositories. Use the following
revisions when restoring this workspace.

| Directory | Revision | Source |
| --- | --- | --- |
| `upstream/SimpleFlight` | `f5ae8fc3689edc7c982e07cbfd587eeeab72f279` | [thu-uav/SimpleFlight](https://github.com/thu-uav/SimpleFlight.git) |
| `upstream/rm27_RL` | `ed4ebc550800baf032348f67af5699b44e7953f2` | [shiuhou/rm27_RL](https://github.com/shiuhou/rm27_RL.git) |
| `upstream/rm27_sim` | `6ec552b4a836c601295b7657c78c4bd3af977600` | [shiuhou/rm27_sim](https://github.com/shiuhou/rm27_sim.git) |
| `upstream/rm_mjcf` | `d9439a97cee80baba9d13a1de9882f2d8095fca5` | [CosmosMount/rm_mjcf](https://github.com/CosmosMount/rm_mjcf.git) |
