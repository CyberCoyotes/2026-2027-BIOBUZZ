# BIOBUZZ TeleOp Controls: OPERATOR (Gamepad 2)

**One page. Print this for the operator.** The driver's page is `biobuzz-teleop-driver-controls.md`. The explanation for both (firing sequence, SOLO MODE, tips) is in `biobuzz-teleop-controls.md`. This sheet matches **`TeleOp - RC 2`** (`BiobuzzTeleOp.java`). If the code changes, update this sheet. **Last checked against the code: 2026-11-30.** The controls for every other OpMode (the test Alphas) are in `biobuzz-opmode-controls.md`.

**How to read the table:** every button has a row, except the two thumbstick presses. A **—** means **nothing is assigned**, so it is free if we need a new control. **HOLD** means the action lasts only while the button is held. The other buttons are **one move per press**: holding does not repeat. Words in *italics* point to a section in `biobuzz-teleop-controls.md` (the notes).

## Gamepad 2: OPERATOR

**Your job:** **fire** (RT), set the shooter speeds, move the shooter gate, force a shot when the checks are wrong (B), move the **flower picker** (the bumpers), and check the alliance on the screen (the **driver** sets it). **The intake is the driver's.** You do not aim the turret: it tracks the hive by itself. **Every button always does the same thing** (no layers). **Before START:** pair with **Start + B**, then check the **alliance** on the screen.

| Button | What it does |
|---|---|
| **Left Stick** | — |
| **Right Stick** | — |
| **A** (HOLD) | **FLOAT the turret** so you can turn it by hand. Let go and it tracks the hive again |
| **B** (HOLD) | **FORCED SHOT:** wheels on, gate **OPENED**, intake running **right now**, even if the READY checks say "not ready". Let go and the gate closes. Use it when the camera or the READY check is wrong |
| **X** | Gate **CLOSED**. **Between volleys only** |
| **Y** (HOLD) | Gate **LIFTED**, to push the very last ball into the flywheel. Let go: back to OPENED while feeding, CLOSED otherwise |
| **Left Bumper (LB)** | **FLOWER PICKER DOWN** (one move per press) |
| **Right Bumper (RB)** | **FLOWER PICKER UP** (one move per press). If both bumpers are pressed at once, **UP wins** |
| **Left Trigger (LT)** (HOLD) | **WALL SHOT:** dumb shot from up against the wall. Turret straight ahead, fixed wheel speeds (1300 / 2600 RPM), no camera. Gate opens after 1.5 s. Let go and the gate closes |
| **Right Trigger (RT)** (HOLD) | **FIRE a volley.** Waits until ready, then opens the gate and **keeps feeding while you hold**. Let go to end it. No one-volley limit |
| **D-pad Up** | Flywheel target **UP** 100 RPM (range 500 to 1450) |
| **D-pad Down** | Flywheel target **DOWN** 100 RPM |
| **D-pad Left** | Ratio (hood wheel / flywheel) **DOWN** 0.05 (range 1.00 to 3.00) |
| **D-pad Right** | Ratio (hood wheel / flywheel) **UP** 0.05 |
| **Start** | — (only for pairing: Start + B). The **driver** sets the alliance (hold X or B). **Check the screen**: the wrong alliance aims at the other hive |
| **Back** | Drive **FIELD-CENTRIC / ROBOT-CENTRIC** (same as the driver's) |
| **Guide** (center **LOGO**) | Flywheel speed source **TABLE / DIAL**. Starts **TABLE** (the camera) |

**Starts at:** flywheel **1300 RPM**, ratio **2.00** (hood wheel 2600 RPM). **X and Y at once:** CLOSED wins. **During a volley or forced shot** X does nothing. **While LT (wall shot) is held,** B and RT do nothing. **Pairing gamepad 2 while the TeleOp runs** starts a forced shot (the pairing combo holds B): pair before START. (It can no longer flip the alliance: Start is not the alliance button, issue #136.)
