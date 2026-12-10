package org.firstinspires.ftc.teamcode.auto.testing;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.BiobuzzTeleOp;
import org.firstinspires.ftc.teamcode.subsystems.VisionSubsystem;

/*
 * Blue E1 - Shoot Park (issue #176)
 * BLUE alliance. Starts on tile E1, ONE TILE TO THE RIGHT of Blue D1, touching the AUDIENCE wall right next to the
 * flower (the flower is on the robot's LEFT this time), facing up at the hive.
 * It does the same thing as Blue D1 - Shoot Park. Our hive cell on this side is DOWN at the start, so the robot WAITS
 * until the camera sees the hive (our partner tips it from their side). Then it shoots the 4 preloaded POLLEN and parks
 * in our loading zone. If the hive has not shown up by GIVE_UP_WAITING_FOR_HIVE_SECONDS (in BiobuzzAuto), it keeps the
 * pollen and parks. The only difference from D1 is the start tile, so the drive to the loading zone is shorter.
 * All the code is in BiobuzzAuto. This file only picks the alliance, the start spot and the routine.
 */
@Autonomous(name = "Blue E1 - Shoot Park", group = "Auto - Blue", preselectTeleOp = BiobuzzTeleOp.TELEOP_NAME)
public class AutoBlueE1ShootPark extends BiobuzzAuto {
    public AutoBlueE1ShootPark() {
        super(VisionSubsystem.Alliance.BLUE, StartSpot.FLOWER_ZONE_SIDE, Routine.SHOOT_PARK);
    }
}
