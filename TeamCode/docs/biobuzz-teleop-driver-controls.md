# BIOBUZZ TeleOp Controls: DRIVER (Gamepad 1)

**One page. Print this for the driver.** The operator's page is `biobuzz-teleop-operator-controls.md`. The explanation for both (firing sequence, SOLO MODE, tips) is in `biobuzz-teleop-controls.md`. This sheet matches **`TeleOp - RC 2`** (`BiobuzzTeleOp.java`). If the code changes, update this sheet. **Last checked against the code: 2026-12-10.** The controls for every other OpMode (the test Alphas) are in `biobuzz-opmode-controls.md`. **The alliance buttons changed on 2026-11-26 (issue #136): the driver holds X (BLUE) or B (RED) for 1 second, and START no longer touches the alliance. Reprint this page if you have an older copy.**

**How to read the table:** every button has a row, except the two thumbstick presses. A **—** means **nothing is assigned**, so it is free if we need a new control. **HOLD** means the action lasts only while the button is held. The other buttons are **one move per press**: holding does not repeat. Words in *italics* point to a section in `biobuzz-teleop-controls.md` (the notes).

## Gamepad 1: DRIVER

**Your job:** drive and run the **intake**, and **set the alliance**. The **operator fires**. The turret aims itself. **Before START:** pair with **Start + A**, then set and check the **alliance** on the screen (**hold X** = BLUE, **hold B** = RED).

| Button | What it does |
|---|---|
| **Left Stick** | Drive forward / backward and slide (strafe) left / right |
| **Right Stick** | Turn (push right to turn right) |
| **A** | — |
| **B** (HOLD) | **ALLIANCE RED:** hold for 1 second (the red button). **In SOLO MODE** it is the FORCED SHOT instead (same as the operator's B), and does **not** change the alliance |
| **X** (HOLD) | **ALLIANCE BLUE:** hold for 1 second (the blue button). Does nothing in SOLO MODE |
| **Y** (HOLD) | **SOLO MODE only:** lift the shooter gate (same as the operator's Y). Does nothing otherwise |
| **Left Bumper (LB)** | **REVERSE** the intake (push balls out). Beats everything, so it always clears a jam |
| **Right Bumper (RB)** | **INTAKE** (pull balls in). **The intake is the driver's only** |
| **Left Trigger (LT)** (HOLD) | **SLOW MODE** (40% speed) for careful lining up |
| **Right Trigger (RT)** (HOLD) | **Does not fire.** **SOLO MODE only:** fires a volley (same as the operator's RT) |
| **D-pad Up** | **STANDBY ON:** with nobody firing, the wheels idle at 80% of the shot speed while the camera sees the hive, so the volley does not start from 0 RPM. **Starts ON**. The screen shows STANDBY ON / OFF |
| **D-pad Down** | **STANDBY OFF:** the wheels stop when nobody is firing. **Press it if the battery is getting low** (Up turns it back on) |
| **D-pad Left** | **RE-AIM:** "the way the robot faces right now is **away from me**." Press it if the robot was turned or bumped |
| **D-pad Right** | — |
| **Start** | — (only for pairing: Start + A). The alliance starts **BLUE**, or the alliance of the Auto that just ran. **Check the screen** |
| **Back** | Drive **FIELD-CENTRIC / ROBOT-CENTRIC** (same as the operator's). Starts **FIELD-CENTRIC** |
| **Guide** (center logo) | **SOLO MODE** on / off, for a one-person match. Starts **OFF**. Screen says **SOLO MODE ON** |

**Never press the physical MODE button** while driving: it swaps the D-pad and left stick (its LED lights), and the robot will not drive. If the LED is on, press MODE again. **Jam in the shooter wheels:** power off and clear it by hand. They cannot be reversed from the controllers.
