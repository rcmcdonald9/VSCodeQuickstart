# First power-up: Damiao DM-J4310-2EC (24 V, V1.2)

Written 2027-01-02 from DAMIAO's V1.2 manual (v1.4) and docs/M1_RIG.md step 1a. Nothing here has been tried on hardware yet. The Damiao goes first because its manual is complete; the GIM6010-8 gets its own guide after this passes.

## You need
- The motor, its power cable, the small 3-wire debug cable, the Power Board and the USB-To-CAN adapter
- The bench supply, multimeter, two table clamps, tape, safety glasses
- A **Windows** computer with DAMIAO's setup tool (V2.0.0.0 or newer). The tool is a Windows .exe; Mac support not found
- The printed forearm F1-1 and 4 × **M3 × 8** screws (never longer: the holes in the motor's back are 4 mm deep)

## Rules
1. **The supply's OUTPUT button is the stop.** Keep a hand near it whenever the motor is enabled.
2. **Hands, hair, sleeves and cables stay away from the motor's front** while it has power. The 1 A limit does not make a stalled motor gentle.
3. **Output OFF before plugging or unplugging anything.**
4. **Never above 28 V** (the motor's maximum). Use 24.0 V.
5. Nothing fixed to the output: no disc, no hand, no hook load.

## A. Supply alone, no motor
1. Output OFF. Set 24.0 V.
2. Output ON. The multimeter should read 23.8 to 24.2 V. Check which lead is +.
3. Set the current limit to 1.0 A the way the supply's manual says. Output OFF.

## B. Mount the motor
1. Slide the motor into the forearm without force. Fit the 4 × M3 × 8 in its back, just snug.
2. Lay the forearm on its large flat side and clamp that side to the table at two places.
3. Put a strip of tape on the silver output as a pointer.

## C. Wire it (output OFF)
1. Supply → Power Board → motor power cable. **+ to +, − to −.** Check with the multimeter at the motor end of the cable *before* plugging in the motor: 24 V, right way round. Output OFF again.
2. USB-To-CAN adapter: CAN to the Power Board (H to H, L to L), 3-wire debug cable to the motor, USB to the computer.
3. **Take a photo and have it checked before the first power-on.**

## D. Power on, no movement
1. Output ON. Expect a **solid red** light (on, but disabled) and about 0.1 to 0.3 A.
2. **Output OFF at once** if it reads 1 A, smells, gets hot or moves.
3. In the tool: switch to English (lower left), choose the serial port, 921600 baud, open it. Output OFF, then ON: the motor prints its details. Save a screenshot.
4. Read the parameters. Change nothing except: control mode **MIT**; **CAN Timeout 2000** (counts of 50 µs = 0.1 s). Write, then read back.

## E. First movement
1. MIT tab: position 0, **velocity 1**, KP 0, **KD 0.5**, torque 0. Turn on "Timed".
2. Press **Enable**: solid green. Press Update, then Send. It should turn slowly, about one turn in 6 seconds.
3. Run 10 seconds. **Stop**, then **Disable**: solid red.
4. Repeat with velocity −1.

Never type a number into the torque box: with nothing attached, even a small torque takes it to full speed (the manual's own warning).

## F. Does it stop by itself?
1. Turning at velocity 1, pull the adapter's **USB plug from the computer**.
2. **Pass:** the motor stops driving within about a second and the light flashes red (communication loss).
3. **Fail:** it keeps turning. Press OUTPUT OFF and stop testing.
4. Output OFF 10 seconds, ON, read the CAN timeout: still 2000?

## Write down
Supply current idle and turning; light colours; tool screenshots; pass or fail for F; anything odd. A short video of E helps.

| Light | Meaning |
|---|---|
| Solid red | Powered, disabled (normal at start) |
| Solid green | Enabled: it can move |
| Flashing red | A fault, shown in the tool |
