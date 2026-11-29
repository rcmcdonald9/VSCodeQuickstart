"""The judgement part of docs/rnd/pole_adapter.md (written by the engineer; the numbers come from the sim summary S)."""
from __future__ import annotations


def _r(S, k, f="rate"):
    return (S.get(k) or {}).get(f)


def pc(v):
    return "–" if v is None else f"{round(100 * v)} %"


def _g(S):
    st = lambda tk, m, p: pc(_r(S, f"hold|{tk}|{m}|{p}"))
    se = lambda tk, m, p: pc(_r(S, f"hold|{tk}|{m}|{p}", "rate_secure"))
    pm = lambda tk, m, p: _r(S, f"hold|{tk}|{m}|{p}", "pitch_p90_med")
    return st, se, pm


def head(S):
    st, se, pm = _g(S)
    ref = _r(S, "ref|vacuum")
    dock_b = _r(S, "dock|brief|24|compliant")
    dock_t = _r(S, "dock|tag|30|compliant")
    dock_t24 = _r(S, "dock|tag|24|compliant")
    L = []
    w = L.append
    w("## Recommendation: **defer.** Don't build the adapter now. Use a robot vacuum for the floor; keep the adapter as a cheap, "
      "bench-proven option if the owner wants Pip to mop or scrub\n")
    w("**Pass/fail line:**")
    w("- **Vacuum: holdable without the adapter in the hand simulation.** The plain (a′) grip held 'under' (fingers in the pole's vertical plane) is enough.")
    w("- **Mop: the hold becomes feasible only with the adapter** (the plain grip drops it).")
    w(f"- **Broom (side then in-line strokes): the hold needs the adapter** (plain grip {se('broom', 'friction', 'side')} / "
      f"{se('broom', 'friction', 'under')} secure, adapter {se('broom', 'adapter', 'side')} / {se('broom', 'adapter', 'under')}).")
    w("- **None of the three is feasible end to end yet.** Arm reach, base motion and the people-near pauses limit them whatever the grip, "
      "and a $200–300 robot vacuum-mop does the floor jobs better without Pip. So the adapter is the right physics for a pole held "
      "in two parallel jaws, but it is not what decides whether these tasks are worth doing.\n")
    w("Deciding evidence (50 noisy trials per cell; 'strict' = hand_sim's < 10 mm and < 5° in both hands, 'secure' = < 10 mm and "
      "< 10°, i.e. not lost and the play bounded):\n")
    w(f"1. **The grip is a real limit for the mop, less so for the vacuum.** Plain (a′) friction, side posture (hand_sim's): vacuum "
      f"{st('vacuum', 'friction', 'side')} strict / {se('vacuum', 'friction', 'side')} secure, mop {se('mop', 'friction', 'side')} secure "
      f"(dropped in {(_r(S, 'hold|mop|friction|side', 'dropped') or 0)} of 50). A perfect (welded) grip holds every case "
      f"({st('vacuum', 'rigid', 'side')}, {st('mop', 'rigid', 'side')}, {st('mop_lateral', 'rigid', 'side')}, {st('broom', 'rigid', 'side')} strict). "
      f"hand_sim's own vacuum case re-run unchanged over 50 trials: {pc(ref)} strict (hand_study.md: 28 % over 25; push stroke "
      "only, the fixed finger preloaded by its 10 mm stand-off). This study's version also drags on the pull stroke.")
    w(f"2. **Posture is a $0 fix the brief's numbers missed: hold the pole 'under'** (the hand turned 90° about the pole, fingers "
      f"in the pole's vertical plane). The plain grip then holds the vacuum securely in {se('vacuum', 'friction', 'under')} of trials, "
      f"and the wrist pitch drops from {pm('vacuum', 'friction', 'side')} to {pm('vacuum', 'friction', 'under')} N·m (median of the "
      "per-trial p90): the in-line push and pull run along the fingers, into the housing or against the groove, instead of across "
      f"the jaw. The side-to-side mop also holds securely under ({se('mop_lateral', 'friction', 'under')}, against "
      f"{se('mop_lateral', 'friction', 'side')} side, where the stroke pulls the pole out of the fingers' mouth). The wrist cost is "
      f"{pm('mop_lateral', 'friction', 'under')} N·m p90, because a side stroke then loads the jaw's closing axis. 'Under' does not save the "
      f"in-line mop ({se('mop', 'friction', 'under')} secure): its 35 N pull couple out-pulls 2μN. Nor does it save the broom "
      f"({se('broom', 'friction', 'under')}).")
    w(f"3. **The adapter rescues the mop's hold:** secure {se('mop', 'adapter', 'side')} (side) / {se('mop', 'adapter', 'under')} (under), "
      f"against {se('mop', 'friction', 'side')} / {se('mop', 'friction', 'under')} with the plain grip. But it holds with ≈ 6–9° of play "
      f"(strict {st('mop', 'adapter', 'side')} / {st('mop', 'adapter', 'under')}). That play is the slot and ridge clearance docking needs, "
      "and the jaw still carries the closing-axis and pull-out loads. Side to side: "
      f"{se('mop_lateral', 'adapter', 'side')} / {se('mop_lateral', 'adapter', 'under')} secure. Broom: {se('broom', 'adapter', 'side')} / "
      f"{se('broom', 'adapter', 'under')} (plain grip {se('broom', 'friction', 'side')} / {se('broom', 'friction', 'under')}).")
    w(f"4. **Wrist torque is a posture question, not a grip one.** With a perfect grip the wrist-pitch p90 is {pm('vacuum', 'rigid', 'side')} / "
      f"{pm('mop', 'rigid', 'side')} / {pm('broom', 'rigid', 'side')} N·m (vacuum / mop / broom, side) and {pm('vacuum', 'rigid', 'under')} / "
      f"{pm('mop', 'rigid', 'under')} / {pm('broom', 'rigid', 'under')} N·m (under), against the DM-J4310's 3 N·m rated. With the adapter, "
      f"the mop in the side posture is over the rating ({pm('mop', 'adapter', 'side')} N·m) and under it in the under posture "
      f"({pm('mop', 'adapter', 'under')} N·m). hand_study's 3.3–3.8 N·m came from the hand-across posture plus slip.")
    w(f"5. **Docking is not free.** With the brief's ± 8 mm / ± 8° the passive features seat {pc(dock_b)} of the time. ± 8 mm of position "
      "is absorbed, but more than ≈ 3° of yaw jams the fixed finger in its slot. With the orientation taken from the AprilTag (± 3° yaw, "
      f"± 2° tilt) it seats {pc(dock_t24)} (24 mm slot) and {pc(dock_t)} (30 mm slot) with the arm compliant while the jaw "
      f"closes, and {pc(_r(S, 'dock|tag|30|stiff'))} with the stiff stand-in. So the tag pose is what matters, not the control mode, and "
      f"the 30 mm slot trades ± 4 mm of axial play for the docking margin (24 mm slot: {pc(_r(S, 'dock|brief|24|compliant'))} → "
      f"30 mm: {pc(_r(S, 'dock|brief|30|compliant'))} with the brief's noise). That means a tag detector and docking data for the learned "
      "policy, for every tool.")
    w("6. **The grip is not the only limit.** W23b's whole-robot run (task_sim.md F4 and F8) found the vacuum infeasible as designed "
      "(the load box keeps the hands within 0.45 m). With a $0 'floor-supported tool' load box it passes nominally, but only 1/50 under "
      "noise: 21 failed on reach (the shared lift), and the rest split between coverage (77–85 % against 85 %) and the vacuum slipping "
      "out of the hands. A better grip removes only the last. Arm-stroked coverage is ≈ 86 s per m² (≈ 20 min for 15 m²), and every task "
      "pauses while anyone is within 3.5 m.")
    w("7. **A cheaper alternative exists for the floor jobs.** A robot vacuum-mop costs $200–300 in the 2026 roundups "
      "([Tom's Guide](https://www.tomsguide.com/best-picks/best-cheap-robot-vacuums), "
      "[Vacuum Wars](https://vacuumwars.com/best-budget-robot-vacuum)). It runs unattended, gets under furniture, adds nothing to Pip's "
      "BOM and needs no change to Pip.\n")
    return "\n".join(L) + "\n"


def tail(S):
    st, se, pm = _g(S)
    L = []
    w = L.append
    w("## 5. Is it worth doing at all? The alternatives, compared fairly\n")
    w("| Option | Cost | What it fixes | What it does not | Verdict |\n|---|---|---|---|---|")
    w("| **Drop the floor-pole tasks from Pip; the household buys a robot vacuum-mop** | $0 to Pip ($200–300 household) | vacuum, mop and sweep, unattended, under furniture | stairs, spot jobs, a task the owner specifically wants Pip to do | **recommended for vacuum / mop / broom** |")
    w(f"| Posture: hold the pole 'under' (fingers in its vertical plane) | $0 (planner rule) | wrist pitch on in-line strokes; the vacuum held securely by the plain grip ({se('vacuum', 'friction', 'under')}) | the in-line mop ({se('mop', 'friction', 'under')} secure with the plain grip); the broom ({se('broom', 'friction', 'side')} / {se('broom', 'friction', 'under')}); the reach of the wrist pose is not checked in task_sim | **adopt as the pole-posture rule** |")
    w("| Procedure: push-only strokes with a light return (head unloaded); press down along the pole on the push | $0 (planner) | the pull couple (28–71 N across on the lower hand, §3) and most of the axial load | a vacuum's carpet drag on the return (the head must stay down) | adopt with any pole task; not simulated (the sim strokes both ways) |")
    w("| Plain (a′) grip with the root V-groove | $0 (already in (a′)) | the vacuum in the under posture; light tools (the duster: ≈ 14 N across, < 1 N axial) | the mop, any pull-heavy or side-scrub task | enough for the vacuum and the duster |")
    w(f"| Adapter (this concept) | ≈ $1.6 per adapter, 2 per tool (§10) | the mop's hold ({se('mop', 'adapter', 'under')} secure under, against {se('mop', 'friction', 'under')}) | 6–9° of play, a jaw-limited pull-out and closing axis, yaw docking, fitting by a person | **defer**: build only if a mop or scrub task is kept |")
    w("| Adapter + latch behind the fixed finger's hook lip | ≈ $2 per adapter + design | pull-out independent of the jaw (in principle; not simulated) | release motion, more docking data, every downside below | only if the bench shows the ridge is not enough |")
    w("| Fixed tool mount on the robot (a mop pad or squeegee on the base front; the base does the strokes) | ≈ $5–10 + base CAD | hard-floor mopping with no grip at all | carpet (R4), stairs, and another part on the base the owner has to service | not now: a robot mop does the same |")
    w("| Robot-owned tools with the dock built in (a cheap mop + a printed handle bonded on) | ≈ $10 per tool | fitting and losing adapters | the same jaw-limited lock and the reach / base limits | variant of the adapter, same verdict |\n")
    w("## 6. Downsides, plainly\n")
    w("- **A person fits every tool.** Two adapters per two-handed tool, at spacings the robot can reach, strapped tight enough (the "
      "twist check is marginal on Ø16–24 poles). If someone moves an adapter, the robot's grasp points move with it.")
    w("- **Adapters get lost, clutter the tools and can mark them.** A 96 × 70 × 58 mm block on a broom catches on door frames "
      "and in cupboards. TPU and a strap don't mar, but on a wet mop handle the strap slips and gets dirty.")
    w("- **The robot has to find, fetch and park the tools.** That needs a known parking spot (a wall clip or hook), tag detection, "
      "and a pick-and-regrasp to get both hands on. Parking is a new task with its own failures: a broom leaning on a wall falls over "
      "when bumped.")
    w("- **Two-hand use needs two adapters, and two docks per use.** Each dock is a chance to jam (§4). The second hand docks onto "
      "a tool that is already held, so it moves.")
    w("- **Docking needs learned-policy data and a good tag pose.** ± 8° of yaw is not absorbed passively (§4), so the policy "
      "needs the tag pose. Docking, use and release are three skills per tool to teleoperate and train.")
    w("- **Software and teleop complexity.** A tool registry (which adapter is on which tool, and where), the push-only stroke "
      "planner, the floor-supported load box, and contact detection at the housing stop.")
    w("- **Even with a perfect grip the floor tasks are marginal.** Arm reach and the shared lift caused 21/50 failures in task_sim. "
      "Coverage is ≈ 86 s/m². The base won't move with > 2.5 kg in the hands unless nobody is within 9.5 m, and every task pauses "
      "when someone is within 3.5 m. A robot vacuum has none of these limits.")
    w("- **Household value against effort.** Vacuuming and mopping are the jobs the cheapest household robots already do well. The "
      "pole jobs a robot vacuum cannot do (high dusting, cobwebs, a shower squeegee, scrubbing a tub) are rare, and the light ones are "
      "probably within the plain grip.\n")
    w("## 7. What still limits the pole tasks (with any grip)\n")
    w("- **Arm reach and the lift:** the hands must sit 0.45–0.65 m out with the pole at 50–60° (task_sim F4: the load box and the "
      "shared lift). It is the first failure in 21/50 noisy vacuum runs.")
    w("- **Base motion:** one stroke is ≈ 0.15 m of arm travel. Covering a floor means stepping the holonomic base between lanes, and "
      "the supervisor stops the base when there are > 2.5 kg in the hands and people are near (SW-T7).")
    w("- **Wrist torque:** with a good grip and the posture matched to the stroke it is not the limit (perfect grip ≤ "
      f"{max(pm(t, 'rigid', p) or 0 for t, p in (('vacuum', 'under'), ('mop', 'under'), ('mop_lateral', 'side'), ('broom', 'side'))):.1f} N·m p90 "
      f"in sim; ≤ {max(pm(t, 'rigid', p) or 0 for t in ('vacuum', 'mop', 'mop_lateral', 'broom') for p in ('side', 'under')):.1f} N·m in "
      f"either posture). With the fingers across the stroke it reaches {pm('mop', 'adapter', 'side')} N·m for the in-line mop even with "
      "the adapter, because the adapter's 6–9° of play lets the pole knock about. "
      "Slips spike single trials toward the 7 N·m peak, so a slipping grip is also a wrist-overload risk.")
    w(f"- **Wrist roll:** the median p90 roll moment is ≤ {max(_r(S, f'hold|{tk}|{m}|{p}', 'roll_p90_med') or 0 for tk in ('vacuum', 'mop', 'mop_lateral', 'broom') for m in ('adapter', 'rigid') for p in ('side', 'under')):.1f} N·m "
      "with a held tool (adapter or weld), and between 0.1 and that depending on tool and posture. Several cells are over the "
      "STS3215's 0.98 N·m rated: the in-line mop side, and the broom and side-to-side mop under, at ≈ 2 N·m. So the roll servo, not "
      "the pitch, is the wrist joint to watch with pole tools. It is a posture and planner rule to add, as hand_study §5 already "
      "flags for off-axis loads.\n")
    w("## 8. Bench test before anything else ($0–3, no robot needed)\n")
    w("1. **Measure the real task forces.** The deciding numbers here (25 N vacuum, 35 N mop, 15 N broom) are ESTIMATEs. Put a "
      "luggage scale on a real stick vacuum, mop and broom handle, on carpet and on hard floor, pushing and pulling at 50–60°. Pass: "
      "the pull-stroke force known to ± 20 %. If the mop's pull is under ≈ 15 N, the plain grip in the under posture with push-only "
      "strokes may be enough, and the adapter is not needed at all.")
    w("2. **Print one adapter** (≈ 31 g PETG + a TPU liner, ≈ $0.75, and a strap you already have). Strap it on a real broom, a "
      "Swiffer-type pole and a vacuum wand, then pull it along the pole and twist it with a lever and the luggage scale. Pass: ≥ 60 N "
      "axial and ≥ 1.5 N·m twist on each pole without slipping, and no marks.")
    w("3. **Finger mock-up:** print two (a′) finger profiles (22 mm wide, root groove as drawn) on a bar clamp set to ≈ 27 N with the "
      "scale. Measure the ridge's pull-out force and the play, with and without pads in the groove. Pass: ≥ 2 × the measured "
      "pull-stroke force and ≤ 5° of play. Otherwise the latch is needed.")
    w("4. Only if 1–3 pass and the owner keeps a pole task: dock and stroke on the real (a′) gripper at bench B8 (hand_study §6).\n")
    w("## 9. Owner tasks this would open (if it went ahead)\n")
    w("- **Mop and scrub (tub, tile, deck):** the hold works only with the adapter (sim). These are the real case for it.")
    w("- **Stick vacuum:** it does not need the adapter (under posture). Reach and coverage remain, and a robot vacuum does it better.")
    w(f"- **Broom:** the hold needs the adapter ({se('broom', 'adapter', 'side')} secure, against {se('broom', 'friction', 'side')} "
      "with the plain grip). A sweep also needs a dustpan pickup, which is a separate dexterous task, and a robot vacuum does the job.")
    w("- **High dusting, cobwebs, ceiling corners on an extension pole:** light (≈ 3 N) and within the plain grip. Pip's reach plus a "
      "pole is the one floor-free job a robot vacuum cannot do. **The best candidate if the owner wants a pole task, and it needs no "
      "adapter.**")
    w("- **Shower or window squeegee:** pull strokes of 15–40 N (ESTIMATE). It needs the adapter or a push-only technique. Not "
      "simulated.\n")
    w("## 10. BOM (if built; nothing is bought)\n")
    return "\n".join(L) + "\n"
