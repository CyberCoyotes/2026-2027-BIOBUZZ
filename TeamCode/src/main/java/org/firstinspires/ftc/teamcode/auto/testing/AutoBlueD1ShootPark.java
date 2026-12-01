package org.firstinspires.ftc.teamcode.auto.testing;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.BiobuzzTeleOp;
import org.firstinspires.ftc.teamcode.subsystems.VisionSubsystem;

/*
 * Blue D1 - Shoot Park
 * BLUE alliance. Starts on tile D1 (straight across from D6), touching the AUDIENCE wall right next to the flower, facing up at the hive.
 * Our hive cell on this side is DOWN at the start, so the robot WAITS until the camera sees the hive
 * (our partner tips it from their side). Then it shoots the 4 preloaded POLLEN and parks in our loading zone.
 * If the hive has not shown up by GIVE_UP_WAITING_FOR_HIVE_SECONDS (in BiobuzzAuto), it keeps the pollen and parks. Issue #146.
 * All the code is in BiobuzzAuto. This file only picks the alliance, the start spot and the routine.
 */
@Autonomous(name = "Blue D1 - Shoot Park", group = "Auto - Blue", preselectTeleOp = BiobuzzTeleOp.TELEOP_NAME)
public class AutoBlueD1ShootPark extends BiobuzzAuto {
    public AutoBlueD1ShootPark() {
        super(VisionSubsystem.Alliance.BLUE, StartSpot.FLOWER, Routine.SHOOT_PARK);
    }
}
