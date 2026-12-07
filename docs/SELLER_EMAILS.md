# Seller emails: ready to send (Step 0)

Send these from your own email, or paste them into each store's contact form. Fill in your name and delivery country at the end.

- **Email 1** goes to SteadyWin directly or to the reseller you plan to buy the motors from (aifitlab.com, openelab, or Robotics Center).
- **Email 2** goes to Damiao or the DM-J4310 reseller.

Neither email blocks the Step 1a order: the answers are needed before the GIM8108 motors (Step 2) are bought.

---

## Email 1: SteadyWin (GIM6010-8, GIM8108-8, GIM8108-36)

**Status 2026-12-06:** sent to aifitlab (service@aifitlab.com) as a reply in the GIM6010-8 stock thread: written 24 V / SDC104 + SKU confirmation, output bearing type and ratings (GIM6010-8, GIM8108-36) with tilt stiffness, SDC104 max voltage, CAN command timeout. **Reply 2026-12-07 (aifitlab technical team):** (1) ships the **24 V version with the SDC104 (GDS68)** driver (no SKU given); (2) output bearing is a **thin-section deep-groove ball bearing**, max **radial 800 N, axial 200 N** (no tilting moment, no load point); (3) the 24 V version runs on **12–56 V**, so the 6S bus and the 27.5 V clamp are fine; (4) the driver **has a command timeout, parameter `break_timeout`**, and the host must send commands periodically (default, units and flash persistence not given). Consequences: a single deep-groove row means 1a-11 will most likely read "hinged" (keep the D26 6001 support), but the measurement still decides; 1a finds the `break_timeout` register and default. Email 1's remaining open items: the GDZ468 / SDC303 voltage and the GIM8108-36 bearing.

*Trimmed 2026-12-04: the published specs, drawings and CAN manual v2.0 answer the rest (the 24 V GIM8108-8 ships with the GDZ468 driver, 6.6 N·m rated / 18.31 N·m stall, 196 rpm; MIT mode is the default at 1 Mbit/s). Only the three questions below are still open.*

**Subject:** Three technical questions before ordering: GIM6010-8 (SDC104), GIM8108-8 (GDZ468), GIM8108-36 (SDC303) at 24 V

Hello,

I'm building a small robot arm and plan to buy one GIM6010-8 (24 V, SDC104) now, then 2 (later 4) GIM8108-8 and GIM8108-36 units. I have read your manuals and drawings; three things I could not find:

1. **Absolute maximum input voltage** of the SDC104, GDZ468 and SDC303 drivers. Our 24 V bus is 6S Li-ion (25.2 V full); our regen clamp holds the drive end at ≤ 27.5 V during braking. Is that safe for all three?
2. **CAN command timeout.** Does the driver stop or disable the motor when CAN commands stop arriving? If so, what is the default timeout, can it be set over CAN, and is it saved to flash? (The manual v2.0 lists an FOC timeout fault but no command-loss watchdog.)
3. **Output bearing ratings** for the GIM6010-8 and the GIM8108-36: bearing type (deep-groove, angular-contact pair or crossed roller), and the allowable radial load, axial load and tilting moment, static and dynamic, with the point along the output they are referenced to. On the GIM8108-36 our loads at the output flange are about 1,413 N radial in service (3,130 N at a fault) with our own rear support bearing, or a 36.4 N·m tilting moment (137 N·m at a fault) without it. One listing gives 1000 N radial / 250 N axial: please confirm.

Thank you very much.

Best regards,
[Your name]
[Country / delivery address region]

---

## Email 2: Damiao (DM-J4310-2EC V1.1)

**Subject:** DM-J4310-2EC V1.1: output bearing load ratings

Hello,

I plan to use a DM-J4310-2EC V1.1 as a wrist-pitch joint. Could you tell me the output bearing's allowable radial load and allowable tilting moment (static and dynamic), and where along the output they are referenced?

Thank you,
[Your name]
