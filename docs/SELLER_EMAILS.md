# Seller emails: ready to send (Step 0)

Send these from your own email, or paste them into each store's contact form. Fill in your name and delivery country at the end.

- **Email 1** goes to SteadyWin directly or to the reseller you plan to buy the motors from (aifitlab.com, openelab, or Robotics Center).
- **Email 2** goes to Damiao or the DM-J4310 reseller.

The answers to questions 5 and 6 can change which GIM6010 version to order, so send email 1 before buying it.

---

## Email 1: SteadyWin (GIM6010-8, GIM8108-8, GIM8108-36)

**Subject:** Pre-purchase technical questions: GIM6010-8 (SDC104), GIM8108-8 and GIM8108-36 at 24 V

Hello,

I'm building a small robot arm and plan to buy several SteadyWin actuators: one GIM6010-8 now, then 2 (later 4) GIM8108-8 and GIM8108-36 units. Before ordering I'd be grateful for answers to the questions below.

1. **GIM8108-8 at 24 V.** We run a 24 V bus: 6S Li-ion, 25.2 V when full. Our regen clamp switches on at 26.0 V ± 1 % and off at 25.7 V, and the drive end stays ≤ 27.5 V at our regen limit.
   - Please confirm the drive's absolute maximum input voltage.
   - Which driver version of the GIM8108-8 do you ship (SDC104, GDZ468, GDS68?), and is it specified for 24 V?
   - Please give the rated torque, rated speed, no-load speed and continuous current at 24 V. The listings quote 48 V.
   - Price and lead time for 2 units now (4 later).
2. **GIM8108-8 drawing.** Could you send the installation drawing? I need:
   - frame diameter and height;
   - output-flange bolt pattern (hole count, PCD, thread, depth);
   - housing and rear mounting pattern;
   - connector position.
3. **GIM8108-36 (SDC303, 24 V).**
   - Which face is the output?
   - What is the output flange made of, and how deep are the dowel holes?
   - What is the reducer backlash? Listings say 15 arcmin; how is it measured?
   - Where are the frame and connector? We already have the Ø96 × 57 drawing.
4. **GIM8108-36 output bearing.**
   - What is the bearing type (deep-groove, angular-contact pair, crossed-roller?)
   - What are its radial, axial and tilting-moment ratings, static and dynamic, and where along the output are they referenced?

   Our two load cases at the output flange:
   - **With our rear 61806 support bearing:** about 1,413 N radial in service and 3,130 N radial at a fault (a collision or a stall).
   - **Without it:** a tilting moment of 36.4 N·m in service and 137 N·m at a fault.

   One listing gives 1000 N radial / 250 N axial: please confirm, and say which of the two cases the bearing can carry. Price with the SDC303 driver, and lead time.
5. **CAN protocol manual.** Please send it for the SDC104 (GIM6010-8), the SDC303 (GIM8108-36) and the GIM8108-8's driver. I need:
   - the frame formats;
   - whether MIT / impedance mode (position, velocity, kp, kd, torque feed-forward) is the default or has to be selected in the tool, and its float ranges;
   - how to set the node ID and the feedback ID;
   - 1 Mbit/s support;
   - a CAN-command timeout (the drive disables itself when commands stop) and its unit;
   - a torque or current-limit parameter that is saved to flash;
   - encoder zero: is the output angle kept over a power cycle?
   - status and error codes;
   - under- and over-voltage behaviour.

   **Is the protocol the same on all three drivers?**
6. **GIM6010-8.**
   - Please confirm the unit is the 24 V **SDC104** version, not a 48 V listing, and send its installation drawing.
   - Which face carries the housing mounting holes, the rear or the output face?
   - What are the output flange's bolt circle, pilot diameter and thread depth?
   - What is the output bearing (single deep-groove row, angular-contact pair or crossed roller?), and what are its radial and tilting-moment ratings? Our pinion is supported by it and a second bearing.

Thank you very much. I'm happy to send drawings of our load cases if that helps.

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
