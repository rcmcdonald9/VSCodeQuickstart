# Token profile (2026-11-30)

Scope: this session's lead transcript (2026-11-28 01:27 → 2026-11-30 01:27 UTC) and the transcripts of the 99 background engineers launched from it (some started 2026-11-27). Counted from the usage records in the transcripts; re-run with `python <scratchpad>/tokprof/prof.py` and `main.py`.

## Where the tokens went

| | Tokens | Share |
|---|---|---|
| Background engineers (99 agents) | ≈ 5.29 B | 92 % |
| Lead session (943 model calls) | ≈ 0.44 B | 8 % |
| **Total** | **≈ 5.73 B** | |

- **Almost all of it is cached context being re-read.** About 93 % is cache reads, 6 % is cache writes, and output is about 0.3 % (18 M agent + 0.5 M lead). The cost driver is *calls × context size*, not what gets written.
- **The 31 largest engineers** (over 50 M each) account for 3.8 B, 72 % of the agent total. The largest took 150–264 M each over 390–545 calls.

## Why: the four drivers

### 1. Context grows over long engineer runs
- The long engineers' context per call grew from ≈ 115 k over their first 20 calls to 300–830 k over their last 20.
- The median engineer averaged ≈ 307 k per call.
- An engineer that keeps working past ≈ 300 k context pays that much for every later step.

### 2. Large tool outputs
- 16 400 tool results. The median is 469 characters, but the top 1 % (≥ 55 k characters each) make up **55 %** of all tool-result text.
- Large outputs are full logs, whole generated reports and checker dumps. Each one stays in context and is re-read on every later call.

### 3. Polling and re-runs
- **436 `sleep` polling calls,** each re-reading the whole context, about 0.15–0.2 B tokens.
- **Heavy checks run often:** `harness_cad` 128 times, `pinch` 62, `rnd.check` 52, `web_assembly_check` 50, `run_all` 41, `web_export_cad` 39, `stiffness` 16. Many were legitimate. A good share were re-runs after out-of-memory kills or the 2 h background limit on a shared machine running 5–6 engineers at once.

### 4. The lead's overhead turns
The lead's context averages ≈ 480 k per call.

| Turn type | Share of lead tokens | Calls |
|---|---|---|
| Heartbeats | 33 % | 309 |
| Agent reports | 21 % | 194 |
| Owner turns and work | 20 % | 189 |
| Task notifications ("waiting on its own background work", repeated) | 16 % | 135 |
| Stop-hook commits of partial check output | 11 % | 116 |

**About 60 % of the lead's tokens went to heartbeats, notifications and stop-hook churn.** Most heartbeats only snapshotted engineers that already commit their own work.

## What the tokens bought (2026-11-28 → 30)

- The base got a real fastener design. It went 0 → 237 screws, then down to 153 under the owner's D33 rule.
- The base deck and plate passed FEA.
- The fastener audit found structural parts held by nothing: the shoulder modules, torso shells, e-tray and head bracket. All were fixed.
- The hand study found that the gripper could not close. The rack1 gripper was designed and simulated (11/14 tasks).
- Task simulation went from 2/8 to 5/8.
- The CAD harness was routed with 0 crossings.
- The build guide went v3 → v5. Harness-inclusive interferences went 1240 → 279; everything left is in the arm.
- The safety board moved to netlist v5 with the D32 timers.
- The cost study found the one-arm route ($4,748).

Several of these were real design errors, found only because the checks were made stricter.

**Waste worth naming:**
- re-runs caused by the shared machine's memory and time limits;
- stale CAD exports giving false results;
- two engineers re-routing the same lead;
- late mass bookkeeping (arm covers, 1.3 kg of uncounted base parts) causing rework downstream.

## Changes (RND_PLAN §1 "Token discipline")

1. No sleep-polling: background runs plus a completion notice.
2. Small tool outputs: tail/grep; checkers write to files.
3. Short-lived engineers: one goal each, and a hand-off through the progress file at ≈ 300 k context.
4. At most 4 concurrent engineers, to cut out-of-memory kills and time-limit re-runs.
5. Merged-tree checks in a separate worktree, so the main checkout stays clean and the stop-hook churn stops.
6. Heartbeats do only real work, and answer in one line when nothing changed.
7. Mass and structure changes go through params as part of the same task, so knock-on checks don't arrive a wave late.

**Estimated effect:** roughly 30–45 % fewer tokens for the same work. This is an ESTIMATE; the next profile will measure it. The biggest levers are 1–3, all on the engineer side.

**Owner choice:** two heartbeats an hour (:10 and :40). One per hour would halve that overhead, about 5–8 % of the lead's tokens a day, with merges still happening whenever an engineer reports.
