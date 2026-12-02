package org.firstinspires.ftc.teamcode.auto.testing;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.BiobuzzTeleOp;
import org.firstinspires.ftc.teamcode.subsystems.VisionSubsystem;

/*
 * Red C6 - Shoot Park
 * RED alliance. Starts on tile C6 (straight across from C1), touching the REAR wall right next to the flower, facing down at the hive.
 * Our hive cell on this side is DOWN at the start, so the robot WAITS until the camera sees the hive
 * (our partner tips it from their side). Then it shoots the 4 preloaded POLLEN and parks in our loading zone.
 * If the hive has not shown up by GIVE_UP_WAITING_FOR_HIVE_SECONDS (in BiobuzzAuto), it keeps the pollen and parks. Issue #146.
 * All the code is in BiobuzzAuto. This file only picks the alliance, the start spot and the routine.
 */
@Autonomous(name = "Red C6 - Shoot Park", group = "Auto - Red", preselectTeleOp = BiobuzzTeleOp.TELEOP_NAME)
public class AutoRedC6ShootPark extends BiobuzzAuto {
    public AutoRedC6ShootPark() {
        super(VisionSubsystem.Alliance.RED, StartSpot.FLOWER, Routine.SHOOT_PARK);
    }
}
