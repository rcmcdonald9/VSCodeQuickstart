"""The judgement part of docs/rnd/pole_adapter.md (written by the engineer; the numbers come from the sim summary S)."""
from __future__ import annotations


def _r(S, k, f="rate"):
    e = S.get(k) or {}
    v = e.get(f)
    return v


def pc(v):
    return "–" if v is None else f"{round(100 * v)} %"


def head(S):
    g = lambda tk, m, p: pc(_r(S, f"hold|{tk}|{m}|{p}"))
    pm = lambda tk, m, p: _r(S, f"hold|{tk}|{m}|{p}", "pitch_p90_med")
    ref = _r(S, "ref|vacuum")
    dock_b = _r(S, "dock|brief|24|compliant")
    dock_t = _r(S, "dock|tag|30|compliant")
    dock_t24 = _r(S, "dock|tag|24|compliant")
    L = []
    w = L.append
    w("## Recommendation: **defer. Do not build the adapter now; drop the stick vacuum as a Pip task in favour of a robot vacuum**\n")
    w("**Pass/fail line: the adapter does NOT make the vacuum, mop and broom tasks feasible on its own.** In simulation it fixes "
      "part of the grip problem (it is the right physics for pushes), but the jaw still has to hold the pull strokes. Arm reach, "
      "base motion and the people-near pauses limit these tasks with any grip, and a $200–300 robot vacuum-mop does the floor "
      "jobs better without Pip.\n")
    w("Deciding evidence:\n")
    w(f"1. **The grip really is a limit** (the owner's diagnosis holds). Plain (a′) friction holds the vacuum in {g('vacuum', 'friction', 'side')} "
      f"of trials (side posture), the in-line mop in {g('mop', 'friction', 'side')} and the broom in {g('broom', 'friction', 'side')}. "
      f"A perfect (welded) grip holds them in {g('vacuum', 'rigid', 'side')} / {g('mop', 'rigid', 'side')} / {g('broom', 'rigid', 'side')}. "
      f"hand_sim's own vacuum case re-run gives {pc(ref)} (28 % reported; push stroke only).")
    w(f"2. **The wrist torque is not the limit once the grip holds.** With the weld the median per-trial p90 wrist pitch is "
      f"{pm('vacuum', 'rigid', 'side')} (vacuum), {pm('mop', 'rigid', 'side')} (mop), {pm('broom', 'rigid', 'side')} (broom) N·m in the side posture, "
      f"and {pm('vacuum', 'rigid', 'under')} / {pm('mop', 'rigid', 'under')} / {pm('broom', 'rigid', 'under')} N·m with the fingers in the "
      "stroke plane: inside the DM-J4310's 3 N·m rating. hand_study's 3.3–3.8 N·m came from the grip slipping and the hand-across "
      "posture; choosing the posture is a $0 planner rule.")
    w(f"3. **The adapter concept recovers only part of the perfect grip:** vacuum {g('vacuum', 'adapter', 'side')} / {g('vacuum', 'adapter', 'under')} "
      f"(side / under), mop in line {g('mop', 'adapter', 'side')} / {g('mop', 'adapter', 'under')}, mop side to side "
      f"{g('mop_lateral', 'adapter', 'side')} / {g('mop_lateral', 'adapter', 'under')}, broom {g('broom', 'adapter', 'side')} / "
      f"{g('broom', 'adapter', 'under')}. A printed passive part is form-closed only toward the palm and along the pole. The closing "
      "axis and the pull-out direction are still held by the 25–30 N jaw, and the mop's pull couple (≈ 70 N on the lower hand) "
      "exceeds that. Closing that gap needs a latch (a sprung catch behind the fixed finger's hook lip), which is more design, a "
      "release motion and another failure mode.")
    w(f"4. **Docking is not free.** With the brief's ± 8 mm / ± 8° the passive features seat {pc(dock_b)} of the time. ± 8 mm of "
      "position is absorbed, but more than ≈ 3° of yaw jams the fixed finger in its slot. With the orientation taken from the AprilTag "
      f"(± 3° yaw, ± 2° tilt) and the arm switched to a compliant mode while the jaw closes, it seats {pc(dock_t24)} (24 mm slot) and "
      f"{pc(dock_t)} (30 mm slot). That is a tag detector, a compliant-control mode and docking data for the learned policy, for "
      "every tool.")
    w("5. **The grip is not the only limit.** W23b's whole-robot run (task_sim.md, F4 and F8) found the vacuum infeasible as designed "
      "(the load box keeps the hands within 0.45 m). With a $0 'floor-supported tool' load box it passes nominally, but only 1/50 "
      "under noise: 21 of 50 failed on reach (the shared lift) and the rest split between coverage (77–85 % vs 85 %) and the vacuum "
      "slipping out of the hands. A perfect grip removes only the last of those. Coverage costs ≈ 86 s per m² of arm-stroked floor "
      "(≈ 20 min for a 15 m² room), and every task pauses while anyone is within 3.5 m.")
    w("6. **A cheaper alternative exists for the floor jobs.** A robot vacuum-mop costs $200–300 (2026 roundups: "
      "[Tom's Guide](https://www.tomsguide.com/best-picks/best-cheap-robot-vacuums), "
      "[Vacuum Wars](https://vacuumwars.com/best-budget-robot-vacuum)), runs unattended and gets under furniture. It costs Pip's BOM "
      "nothing, and no part of Pip has to change.\n")
    return "\n".join(L) + "\n"


def tail(S):
    g = lambda tk, m, p: pc(_r(S, f"hold|{tk}|{m}|{p}"))
    L = []
    w = L.append
    w("## 5. Is it worth doing at all? The alternatives, compared fairly\n")
    w("| Option | Cost | What it fixes | What it does not | Verdict |\n|---|---|---|---|---|")
    w(f"| **Drop the floor-pole tasks from Pip; the household buys a robot vacuum-mop** | $0 to Pip ($200–300 household) | vacuum, mop, sweep, unattended, under furniture | stairs, spot jobs, a task the owner wants Pip to do | **recommended for vacuum / mop / broom** |")
    w(f"| Procedure: push-only strokes, light (head-lifted or unloaded) return, the robot presses down along the pole | $0 (planner) | the pull couple (the 28–71 N across load on the lower hand) and most of the axial load | carpet drag on the return of a vacuum (the head must stay down) | adopt with any pole task |")
    w(f"| Posture: fingers in the stroke plane ('under') | $0 (planner) | wrist pitch → ≈ 0 for in-plane loads (sim: plain friction {g('vacuum', 'friction', 'under')} vacuum, {g('broom', 'friction', 'under')} broom) | side strokes load the closing axis instead; reach of this wrist pose is not checked in task_sim | adopt as the default pole posture |")
    w(f"| Plain (a′) grip with the root V-groove | $0 (already in (a′)) | light tools: duster (≈ 14 N across, < 1 N axial), squeegee light passes | anything with a pull stroke or a side scrub (sim above) | enough for the duster |")
    w(f"| Adapter (this concept) | ≈ $1.6 per adapter, 2 per tool (§6) | pushes, axial and toward-palm loads; vacuum and broom in sim | jaw-limited pull-out and closing axis (mop), yaw docking, fitting by a person | **defer** |")
    w("| Adapter + latch behind the fixed finger's hook lip | ≈ $2 per adapter + design | the mop's pull couple too (in principle; not simulated) | release motion, more docking data, every downside below | only if a pole task is kept |")
    w("| Fixed tool mount on the robot (a mop pad or squeegee on the base front; the base does the strokes) | ≈ $5–10 + base CAD | mopping hard floors with no grip at all | carpet (R4), stairs, adds to the base the owner has to service | not now: a robot mop does the same |")
    w("| Robot-owned tools with the dock block built in (a cheap broom + printed handle bonded on) | ≈ $10 per tool | fitting and losing adapters | still the jaw-limited lock and the reach / base limits | variant of the adapter, same verdict |\n")
    w("## 6. Downsides, plainly\n")
    w("- **A person fits every tool.** Two adapters per two-handed tool, at spacings the robot can reach, strapped tight enough (the "
      "twist check is marginal on Ø16–24 poles). If a person moves an adapter, the robot's grasp points move.")
    w("- **Adapters get lost, clutter the tools and can mark them.** A 96 × 70 × 58 mm block on a broom catches on door frames "
      "and in cupboards. TPU and a strap don't mar, but a wet mop handle will make the strap slip and leave it smelling.")
    w("- **The robot has to find, fetch and park the tools.** That means a known parking spot (a wall clip or hook), tag detection, "
      "and a pick-and-hand-over between two arms to get both hands on. Parking is a new task with its own failure modes: a broom "
      "leaning on a wall falls over when it's bumped.")
    w("- **Docking needs learned-policy data and a compliant control mode.** ± 8° of yaw is not absorbed passively (§4), so the "
      "policy needs the tag pose. Docking, using and releasing are three skills per tool to teleoperate and train.")
    w("- **Software and teleop complexity.** A tool registry (which adapter is on which tool, where), the push-only stroke planner, "
      "the floor-supported load box, and contact detection at the housing stop.")
    w("- **Even with a perfect grip, the floor tasks are marginal.** Arm reach and the shared lift (21/50 reach failures in "
      "task_sim), coverage ≈ 86 s/m², the base not moving with > 2.5 kg in the hands unless nobody is within 9.5 m, and every task "
      "pausing when someone is within 3.5 m. A robot vacuum has none of these.")
    w("- **Household value against effort.** Vacuuming and mopping are the jobs the cheapest household robots already do well. The "
      "pole tasks a robot vacuum cannot do (high dusting, cobwebs, shower squeegee, tub scrubbing) are light-load and rare, and the "
      "plain grip probably covers the light ones.\n")
    w("## 7. What still limits the pole tasks (with any grip)\n")
    w("- **Arm reach and the lift:** the hands must sit 0.45–0.65 m out with the pole at 50–60° (task_sim F4: the load box and the "
      "shared lift). It is the first failure in 21/50 noisy vacuum runs.")
    w("- **Base motion:** a stroke is ≈ 0.15 m of arm travel. Covering a floor means stepping the holonomic base between lanes, and "
      "the supervisor stops the base with > 2.5 kg in the hands when people are near (SW-T7).")
    w("- **Wrist torque:** not the limit with a good grip and a chosen posture (≤ 3 N·m p90 in sim). Single-trial peaks during "
      "slips reach the 7 N·m peak rating, so a slipping grip is also a wrist-overload risk.")
    w("- **Wrist roll:** the sim's roll moments sit under ≈ 1–2 N·m p90. That is near the STS3215's 0.98 N·m rated on side strokes, "
      "and a posture rule has to cover it, as hand_study §5 already notes for off-axis loads.\n")
    w("## 8. Bench test before anything else ($0–3, no robot needed)\n")
    w("1. **Measure the real task forces** (the deciding numbers here are ESTIMATEs: 25 N vacuum, 35 N mop, 15 N broom). Use a "
      "luggage scale on a real stick vacuum, mop and broom handle, on carpet and on hard floor, push and pull, at 50–60°. Pass: "
      "know the pull-stroke force to ± 20 %. If the pulls are under ≈ 15 N, the plain grip plus the push-only procedure may be enough.")
    w("2. **Print one adapter** (≈ 31 g PETG + a TPU liner, ≈ $0.75, plus a strap you already have), strap it on a real broom, a "
      "Swiffer-type pole and a vacuum wand. Pull it along the pole and twist it with a lever and the luggage scale. Pass: ≥ 60 N "
      "axial and ≥ 1.5 N·m twist on each pole without slipping, no marks.")
    w("3. **Finger mock-up:** print two (a′) finger profiles (22 mm wide, root groove as drawn) on a bar clamp set to ≈ 27 N with "
      "the scale. Measure the pull-out force of the ridge, with and without pads in the groove. Pass: ≥ 2 × the measured pull-stroke "
      "force, or the latch is needed.")
    w("4. Only if 1–3 pass and the owner keeps a pole task: dock and stroke on the real (a′) gripper at bench B8 (hand_study §6).\n")
    w("## 9. Owner tasks this would open (if it went ahead)\n")
    w("- **Stick vacuum, mop, broom:** possible in sim with the adapter on push strokes. They stay marginal on reach and coverage, "
      "and a robot vacuum does them better.")
    w("- **High dusting, cobwebs, ceiling corners on an extension pole:** light (≈ 3 N). The plain grip probably suffices, and "
      "Pip's reach plus a pole is the one thing a robot vacuum cannot do. **The best candidate if the owner wants a pole task.**")
    w("- **Shower or window squeegee, tub-and-tile scrubbing:** pull strokes of 15–40 N (ESTIMATE). They need the latch version or "
      "a push-only technique. Not checked here.")
    w("- **Paint-roller extension pole (3/4 in ACME):** same as the mop. Out of the household brief.\n")
    w("## 10. BOM (if built; nothing is bought)\n")
    return "\n".join(L) + "\n"
