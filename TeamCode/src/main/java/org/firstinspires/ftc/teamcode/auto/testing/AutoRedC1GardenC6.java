package org.firstinspires.ftc.teamcode.auto.testing;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.BiobuzzTeleOp;
import org.firstinspires.ftc.teamcode.subsystems.VisionSubsystem;

/*
 * Red C1 - Garden C6  (the red twin of "Blue D6 - Garden D1", issue #156)
 * RED alliance. Starts on tile C1, touching the AUDIENCE wall, facing up at the hive.
 *   1. Shoots the 4 preloaded POLLEN, faster than "Red C1 - Shoot Park" does, then the flywheel stops.
 *   2. Rotates left and drives along the audience wall, facing left with the left bumper along the
 *      wall, into our GARDEN in the bottom-left corner. It sweeps down the line of POLLEN with the
 *      intake on.
 *   3. As it leaves the garden the flywheel revs up to 1200 RPM. The robot goes up the left side of
 *      the hive to tile C6 (turning left to face down) and shoots again, facing down at the hive.
 *   4. Parks in our loading zone.
 * If it runs out of time after the garden it skips the C6 shot and parks right away.
 *
 * Why there are no new numbers here: BiobuzzAuto writes every spot once, for BLUE, and builds RED by
 * turning the whole plan 180 degrees around the middle of the field (makePose). A 180 degree turn
 * keeps left turns as left turns, so the robot does the same moves as the blue Auto, just on the
 * other side of the field. Blue D6 becomes red C1, the blue garden (top-right) becomes the red garden
 * (bottom-left), blue D1 becomes red C6, and the blue loading zone F2 becomes red A5.
 *
 * It has never run on a robot. It uses the same garden and shot numbers as the blue Auto, which are
 * starting guesses (see the TODOs in BiobuzzAuto.java). Run it in STEP mode first (press A during INIT).
 * All the code is in BiobuzzAuto. This file only picks the alliance, the start spot and the routine.
 */
@Autonomous(name = "Red C1 - Garden C6", group = "Auto - Red", preselectTeleOp = BiobuzzTeleOp.TELEOP_NAME)
public class AutoRedC1GardenC6 extends BiobuzzAuto {
    public AutoRedC1GardenC6() {
        super(VisionSubsystem.Alliance.RED, StartSpot.MAIN, Routine.GARDEN_D1);
    }
}
