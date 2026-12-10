package org.firstinspires.ftc.teamcode.auto.testing;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.BiobuzzTeleOp;
import org.firstinspires.ftc.teamcode.subsystems.VisionSubsystem;

/*
 * Red B6 - Shoot Park (issue #176)
 * RED alliance. Starts on tile B6, ONE TILE TO THE LEFT of Red C6, touching the REAR wall right next to the
 * flower (the flower is on the robot's LEFT this time), facing down at the hive.
 * It is Blue E1 - Shoot Park turned 180 degrees (red is a rotation of blue, not a mirror).
 * It does the same thing as Red C6 - Shoot Park. Our hive cell on this side is DOWN at the start, so the robot WAITS
 * until the camera sees the hive (our partner tips it from their side). Then it shoots the 4 preloaded POLLEN and parks
 * in our loading zone. If the hive has not shown up by GIVE_UP_WAITING_FOR_HIVE_SECONDS (in BiobuzzAuto), it keeps the
 * pollen and parks. The only difference from C6 is the start tile, so the drive to the loading zone is shorter.
 * All the code is in BiobuzzAuto. This file only picks the alliance, the start spot and the routine.
 */
@Autonomous(name = "Red B6 - Shoot Park", group = "Auto - Red", preselectTeleOp = BiobuzzTeleOp.TELEOP_NAME)
public class AutoRedB6ShootPark extends BiobuzzAuto {
    public AutoRedB6ShootPark() {
        super(VisionSubsystem.Alliance.RED, StartSpot.FLOWER_ZONE_SIDE, Routine.SHOOT_PARK);
    }
}
