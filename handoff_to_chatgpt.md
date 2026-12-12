# RM27 Contact Line Handoff

## Current state — 2026-12-09

Authoritative progress: [.agents/plans/PLAN_CONTACT.md §0](.agents/plans/PLAN_CONTACT.md).

`contact-carryover-20261209` is `COMPLETE_DIAGNOSTIC_PENDING_REVIEW`: 64/64 detailed MuJoCo 3.12.0 rollouts, 10 independent reloads, 0 training transitions, 0 policy updates, no commits/pushes, and no recovery-worktree access. The original numeric reproduction tolerance was preserved; one post-collision Fixed A angular-rate difference (`1.17e-6 rad/s`) remains a recorded numerical FAIL while verdict and first-touch tick match.

| Policy | Historical five starts | Current detailed same five starts | Current frozen train eight |
|---|---:|---:|---:|
| Phase 4 | 3/5 | 4/5 | 0/8 |
| Fixed A | **5/5** | **5/5** | 0/8 |
| R4 best | — | 0/5 | 0/8 |
| Initial collective / zero rates | — | 1/5 | — |

Fixed A preserves the selected dynamic braking/contact skill in the current model. These historical starts already contain active rotation, tangential velocity, and actuator memory; current train recipes are world-horizontal, zero-rate, 0.30–0.50 m belly-distance starts. The evidence identifies the next gap as bridging ordinary entry into the retained terminal skill, not relearning millimetre contact. No new PPO/BC or 27D is authorized by this result.

The authorized minimal legacy package is in `.agents/runs/contact-carryover/legacy_source/`, with byte-identical acquisition receipt. The current three-policy replay is [current-dev-fast-816.mp4](.agents/runs/contact-carryover/current-dev-fast-816.mp4); the Fixed A original/current comparison is [fixed-a-historical-vs-current.mp4](.agents/runs/contact-carryover/fixed-a-historical-vs-current.mp4). All videos use saved states and `mj_forward`; added physics steps are zero. Full machine results, source hashes, reloads, limitations and recommendation are in [results.json](.agents/runs/contact-carryover/results.json) and [transfer_analysis.json](.agents/runs/contact-carryover/transfer_analysis.json). Offline adapter and budget tests: 13/13 PASS.

The preserved numerical FAIL is a reproducibility limitation, not a P0 scorer change or a reason to discard Fixed A. The next decision is a separate bounded study of the entry bridge, with Fixed A retained as the protected reference.

## Historical Round-4 snapshot

- Workspace: `/home/dsa-cli/ceo_pj/RM27_contact_line`
- Branch: `contact_line`
- Date: 2026-12-07
- S4 status: `ROUND_4_COMPLETE_PENDING_REVIEW`
- Formal RL training remains closed after this authorized Round-4 run. No 27D ablation, no additional budget, no commit, and no push.

## Round-4 authorization and configuration

- 22D baseline observation
- 16 spawned proxy workers on 16 CPUs
- Maximum and actual budget: `400,000` proxy transitions
- Proxy: 3,521 manifest entries and 3,522 geoms
- Detailed evaluator: 11,889 geoms
- MuJoCo: 3.12.0
- CTBR rate bound: ±6 rad/s
- Collective thrust range: `[0.2, 2.5] × mg`
- Learning rate: `1.5e-4`
- Initial exploration standard deviation: `0.6`
- Teacher actions: disabled
- Experiment ID: `rm27-contact-s4-r4-22d-20261207`

## Round-4 changes

- Reward shaping uses failed-contact cost `1.5`, timeout cost `5`, and CRASH cost `24`, while retaining continuous squared excess costs.
- Reverse curriculum has six stages. The first five cover 5–15, 15–40, 40–100, 100–250, and 250–500 mm. The final stage uses frozen world-frame approach recipes.
- Distance, normal speed, tangential speed, and attitude difficulty are interpolated continuously between adjacent stages.
- Promotion requires at least 30% SUCCESS in the latest 64 episodes. The next stage is mixed in over the following 64 completed episodes while retaining earlier stages.
- P0 `ContactScorerV2` remains frozen. Scorer configuration SHA-256 is `ca9a43bd1ae7aa2a920b20d1449bc9b15237e345f677a82b1c0f78664b9df507`.

## Training result

- `400,000` transitions
- `391` PPO updates
- `871` completed episodes
- Wall-clock including proxy dev selection: `1144.31 s`
- 5–15 mm: `132/314` SUCCESS (`42.0%`)
- 15–40 mm: `9/557` SUCCESS (`1.6%`)
- 40–100 mm, 100–250 mm, 250–500 mm, and frozen approach: no training samples
- Promotion occurred at transition `20,480` with a `30/64` recent SUCCESS window
- The final 15–40 mm window was `0/64`
- The last 15–40 mm training SUCCESS occurred at transition `101,376`

## Independent detailed evaluation

Best and final checkpoints were independently reloaded twice on the 11,889-geom detailed model. Outcome, reason, metrics, and trajectory digest matched on reload.

| Checkpoint | Frozen test | Train split |
|---|---:|---:|
| Best | 0/16 SUCCESS, 15 MISS, 1 CRASH | 0/8 SUCCESS, 7 MISS, 1 CRASH |
| Final | 0/16 SUCCESS, 15 MISS, 1 CRASH | 0/8 SUCCESS, 5 MISS, 3 CRASH |

Additional fixed diagnostics:

- Best on new terminal-ignition diagnostics: `4/8` SUCCESS
- Final on new terminal-ignition diagnostics: `4/8` SUCCESS
- Best and final each scored `8/8` on the original Round-3 ignition diagnostics. These starts put the aligned airframe 3–7 mm from the board with 0.12–0.18 m/s inward speed. Separate random-action probes on that reset distribution scored `14/16` for each of two seeds. This diagnostic exercises terminal contact under favorable initial conditions. Use the frozen full-approach test for evidence of learned approach, rotation and braking.
- Best on fixed 15–40 mm diagnostics: `0/8`, with all 8 cases reaching designated contact but ending `FIRST_TOUCH_UNLOADED`
- Final on the same fixed 15–40 mm diagnostics: `0/8`, all `NO_DESIGNATED_TOUCH`

The frozen test and train split remain at zero SUCCESS. Round-3 and Round-4 both scored frozen test `0/16` and train `0/8`.

## Reward and test evidence

Same-start discounted returns were measured as follows:

- Slow qualified SUCCESS: `+33.104`
- Marginal failed contact: `-1.233`
- 600-step hover timeout: `-1.478`
- Escape timeout: `-1.504`
- High-speed oblique failed contact: `-17.739`
- CRASH: `-18.292`
- 500-step boundary SUCCESS: `+2.136`

The locked MuJoCo 3.12.0 container passed `48/48` related tests. The additional escape-trajectory reward regression checks also passed.

## Evidence files

- `.agents/runs/s4-r4-22d/replay_15_40mm/results.json`
- `.agents/runs/s4-r4-22d/replay_15_40mm/paired.json`
- `.agents/runs/s4-r4-22d/training.json`
- `.agents/runs/s4-r4-22d/learning_curve.jsonl`
- `.agents/runs/s4-r4-22d/final_results.json`
- `.agents/runs/s4-r4-22d/evaluation_best_1.json`
- `.agents/runs/s4-r4-22d/evaluation_best_2.json`
- `.agents/runs/s4-r4-22d/evaluation_final_1.json`
- `.agents/runs/s4-r4-22d/evaluation_final_2.json`
- `.agents/runs/s4-r4-22d/reward_checks.json`
- `.agents/runs/s4-r4-22d/tests.log`
- `.agents/runs/s4-r4-22d/reward_regression.log`
- `.agents/runs/s4-r4-22d/experiment.json`
- `.agents/runs/s4-r4-22d/checkpoint_best.pt`
- `.agents/runs/s4-r4-22d/checkpoint_final.pt`
- `.agents/plans/PLAN_CONTACT.md`
- `.agents/docs/CONTACT_ROADMAP.md`

## Review handoff

The current evidence does not establish a successful frozen contact policy. The main observed failure is loss of reliable 15–40 mm contact behavior after promotion, followed by no progression to later curriculum stages. Review is required before any further training, scorer change, budget increase, or 27D ablation.

## Fixed-start replay follow-up 2026-12-08

32 deterministic evaluation episodes, zero training transitions. The 16 detailed trajectory digests matched the original evaluation. On both models all eight best trajectories touched the body first and then the rear patch, which remained in geometric contact through the recorded endpoint. Longest loaded streak was 0–1 ticks on detailed and 0–2 on proxy against the frozen 3-tick requirement. The final actor diverged at its first collective command, gained clearance and crossed the board boundary in every case. On both models the full discounted return favored the escaping final actor in four of eight paired starts (08, 09, 13, 14). The other four favored the best actor. These diagnostic cases establish a mixed return ordering. Learning causality remains open.
