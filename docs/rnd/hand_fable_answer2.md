# End-effector review: keep two fingers, build the parallel jaw, and put the heavy loads on passive geometry

## Recommendation

Yes, a two-finger parallel jaw with thin tips that meet is still the right hand for this robot, paired with a rigid palm hook. No alternative I could find covers more of your task list at your cost and wrist budget, and the multi-finger options are worse on your hardest tasks.

The tasks a parallel jaw struggles with here are force tasks (basket, vacuum, drawer, lever), not dexterity tasks. More fingers do not fix those; a few dollars of printed geometry near the wrist axis does.

I checked prices and current designs by web search. The physics numbers below are my own estimates from your figures unless a source is cited.

## 1. Comparison against the strongest alternatives

| Option | Cost per hand | Mass | Task coverage | Teleop and learning |
|---|---|---|---|---|
| Rack-and-pinion parallel jaw + palm hook (proposed) | about +$25 | about +35 g | All listed tasks, with add-ons for the force tasks | Maps 1:1 to a leader arm; same embodiment as most public data |
| Pivot jaw with cranked fingers | about $3 | about 0 | Cloth and cutlery likely; wet glass and mug unlikely | Same as today |
| Three-finger tips (two against one) on the same 1-DoF jaw, GET-style | under $100 claimed, with tactile; printed fingers alone are a few dollars (my estimate) | small | Better on cylinders; thin-item pinch on a table unproven for your tips | Still one action dimension |
| AmazingHand (8 DoF, 4 fingers) | about $122 kit, under €200 to build | 400 g | Weak grip; no advantage on cloth or loads | Needs VR hand tracking and retargeting; 8 action dimensions |
| RUKA / LEAP / Inspire / ORCA | under $1.3k / about $2k / $3k–10k / $6k+ | about 0.5–0.6 kg | Capable, but beyond your payload | Same teleop burden, more so |
| Powered suction | roughly $30–60 plus pump and tubing (estimate) | 100 g+ | Helps flat, non-porous items only | Extra action and failure mode |
| Swappable tools | changer plus dock | adds wrist mass | No task here needs it | Adds docking stages to every policy |

- **The proposed jaw's numbers check out.** An 18-tooth module-1 pinion has a 9 mm pitch radius. At your 0.57 N·m thermal estimate that gives about 32 N per jaw before friction, and about 113 mm of travel per turn.
- **That force is in the proven range.** ALOHA 2's redesigned gripper produces 27.9 N (up from 12.8 N), and that is the hardware behind much of the published cloth and dish work.
- **You do not need to design it from scratch.** Open-source rack-and-pinion parallel jaws for the SO-100/101 on the same servo family already exist: Robonine (84 mm stroke), PathOn, and Pollen's Pinc'Open (about €25). Fork one and change the tips and stroke.
- **AmazingHand is the only dexterous hand near your budget, and it is the wrong trade.** Its servos are rated 1.89 kg·cm (about 0.19 N·m); I estimate roughly 5 N per fingertip, and I found no published grip-force measurement. At 400 g it would cost you roughly a fifth of your payload.
- **Dexterous hands hurt data collection.** A leader arm cannot drive them, and the public pretraining data and π0-style results are overwhelmingly parallel-jaw. That last point is from my background knowledge; my search did not confirm it.
- **The humanoid makers do not yet show otherwise.** 1X NEO has 22-DoF hands but ships with remote human teleoperation for tasks it cannot do alone, and I could not verify customer deliveries. I did not manage to check Tesla, Figure or Unitree hands, so I make no claim about them.
- **Safety favours the jaw only if you cap it.** At stall torque the rack would deliver about 163 N per jaw, which is a pinch hazard. Limit torque in firmware to about 1 N·m (about 54 N). The hook needs rounded edges to avoid snagging.
- **Repair favours the jaw.** One $20 servo and printed parts, against eight small servos and linkages per hand.

## 2. Where the parallel jaw struggles, and the cheapest fix

- **Basket (9 kg):** No hand solves this; the hook is the right answer. At 67 N and 30 mm offset the wrist-pitch load is about 2 N·m, inside the 3 N·m rating.
  - The real limit is the arm: 67 N per hand is roughly four times your 1–1.5 kg payload at reach.
  - Procedure: hang the arms straight down so the links are in tension, and lift with the mast.
  - If that fails, redefine the task (lighter basket, or rest it on the base).
- **Vacuum (Ø36 handle, 25 N):** Friction alone gives about 2 × 0.6 × 25 = 30 N against a 25 N push, which is too thin a margin.
  - Fix on the object, not the robot: a printed collar or flange on the vacuum handle that the jaw closes behind (about $1, no wrist mass).
  - 25 N at the 0.156 m grasp point is 3.9 N·m, above the wrist-pitch rating. Keep the push in line with the forearm, whatever hand you fit.
- **Drawer bar (30 N):** Friction is marginal for the same reason. Use the hook, or a small lip on the tips so the bar is caged.
- **Door lever:** Push down with the palm and pull with the hook; no grasp is needed. Pressing at the fingertips would put about 3.1 N·m on the wrist.
- **Mug Ø82 and bottle Ø85:** A 100 mm opening leaves only 15–18 mm total clearance, which is tight for a learned policy.
  - Either widen to about 110–115 mm (a full pinion turn already gives 113 mm) or define the grasps as rim, handle and neck (Ø30).
- **Wet glass:** I estimate about 10 N of holding capacity at 25 N grip with wet friction of 0.2, against about 3 N of weight. That is adequate but friction is the uncertain number; bench-test it.
- **Fork or spoon on a table:** Thin chamfered tips that touch the table. The fallback is a procedure: slide the item to the table edge.
- **Single T-shirt layer:** Hard for any hand. This is a tip-and-technique problem (press one tip into the table and pinch), and thin tips that meet are what the published results use.
- **Sock, towel edge, plate rim in a rack, remote, shoe heel:** Fine with the proposed jaw.

## 3. Hybrid or tool change versus a more dexterous hand

A hybrid wins clearly, in this order:

1. **Palm hook** for basket, drawer and lever. It carries load with the servo off and keeps the load line near the wrist axis.
2. **Fixtures on the objects** (vacuum collar). They add no wrist mass and no extra policy stages.
3. **Finger-tip swaps on the same actuator** if cylinders slip: V-pads or two-against-one tips. The GET paper mounts exactly this on a standard parallel jaw. Hello Robot's Stretch 4 documentation lists suction-cup fingertips on its compliant gripper; I saw that only in a search summary, so treat it as a lead for pad design, not a verified fact.

A tool changer or powered suction is not justified. Nothing on your list needs it, and each adds mass, parts and docking steps.

## 4. What to do now, under your cost rule

1. **Print the $3 cranked-finger fix and the palm hook together.** Test cloth, cutlery, wet glass and mug as the first review proposed. I agree with its expectation that glass and mug will fail.
2. **Bench-test before committing to the parallel jaw:**
   - Hold a grip for 30 minutes and log servo temperature, to replace the 0.57 N·m estimate with a measurement.
   - Measure grip force at the tip against commanded current.
   - Measure pull-out force on the wet glass; aim for at least twice its weight.
3. **Build the parallel jaw from an existing open design**, with three changes I would flag:
   - Opening of 110 mm or more.
   - A torque cap. At stall I estimate about 68 MPa tooth stress on an 8 mm-wide printed module-1 tooth, which is above what PETG will take; at 1 N·m it is about 23 MPa.
   - A real linear rail (about $8–12) if printed slides bind. A 30 N grip at an 80 mm finger puts about 2.4 N·m on the slide. ALOHA 2 moved to rails for this reason.
4. **Test the hook path for the basket with the arms hanging and the mast lifting**, before any more hand design.

## What would change my mind

- **Hand kinematics proven to be the limit.** With the parallel jaw and hook fitted, two or more of your priority tasks stay below about 70–80% success over 20 teleoperated trials, and the failures trace to the hand, not to perception, policy or the arm.
- **New tasks that need in-hand motion:** trigger spray bottles, scissors, re-orienting cutlery in the hand. Nothing on the current list does.
- **Cylinder slip that tips cannot fix.** Then try a second STS3215 for independent jaws (about +$25, +60 g) before any dexterous hand.
- **A hand that meets all four of:** $150 or less, 250 g or less, 15 N or more per fingertip, and published imitation-learning results on cloth. I found none today.

If you did move up, expect about $120–200 per hand for AmazingHand plus about 250 g of lost payload and a new VR hand-tracking teleop stack. RUKA is under $1.3k and LEAP about $2k per hand; both are heavier than your wrist can afford.

## Where I am unsure

- Friction coefficients, fingertip force for AmazingHand, tooth stress and the suction cost are my estimates.
- UMI's and π0's use of parallel jaws is from background knowledge; the searches did not return them.
- Prices for LEAP, Inspire, ORCA and Robotiq vary widely between sources.
- I did not open your CAD or simulation files; all geometry comes from your brief.

## Sources

- [ALOHA 2 paper](https://arxiv.org/abs/2405.02292) and [project page](https://aloha-2.github.io)
- [Pollen Robotics AmazingHand announcement](https://huggingface.co/blog/pollen-robotics/amazing-hand), [CNX Software write-up](https://www.cnx-software.com/2025/12/02/amazing-hand-a-8-dof-3d-printable-open-source-robotic-hand-for-prototyping-and-research/), [RobotShop kit listing](https://www.robotshop.com/products/seeedstudio-amazing-hand-right-hand-open-source-robotic-hand-developer-kit)
- [Grasp EveryThing (GET) gripper](https://arxiv.org/abs/2505.09771)
- [Robonine SO-ARM100/101 parallel gripper specs](https://raw.githubusercontent.com/roboninecom/SO-ARM100-101-Parallel-Gripper/main/docs/specifications.md), [Pollen Pinc'Open](https://pollen-robotics.github.io/PincOpen), [PathOn SO-101 symmetric gripper](https://github.1485827954.workers.dev/PathOn-AI/pathon_opensource/blob/main/so101_6dof_symmetric_gripper)
- [Dexterous hand price comparison 2026](https://roboticscenter.ai/learn/dexterous-robot-hand-comparison-2026), [LEAP Hand under $2,000](https://roboticsandautomationnews.com/?p=72989), [RUKA mention](https://itcanthink.substack.com/p/robot-hands-are-getting-better)
- [Hello Robot Stretch 4 compliant gripper docs](https://docs.hello-robot.com/stretch4_compliant_gripper)
- [Physical Intelligence π0.5](https://physicalintelligence.company/blog/pi05)
- [1X NEO launch](https://www.businesswire.com/news/home/20251027434628/en/1X-Launches-NEO-The-Robot-Redefining-Life-at-Home), [NEO delivery and teleoperation report](https://www.notebookcheck.net/1X-NEO-Household-robot-set-to-launch-by-the-end-of-2026-but-with-a-controversial-catch.1295772.0.html)