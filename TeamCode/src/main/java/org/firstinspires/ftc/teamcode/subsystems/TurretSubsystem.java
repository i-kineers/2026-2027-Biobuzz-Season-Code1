package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import com.pedropathing.math.Pose;
import com.pedropathing.utils.Angle;

import org.firstinspires.ftc.robotcore.external.Telemetry;

public class TurretSubsystem {
    CRServo turret;


    public TurretSubsystem(HardwareMap hardwareMap, AimingSubsystem aimingSubsystem) {
        turret = hardwareMap.get(CRServo.class, "turret");
    }
}