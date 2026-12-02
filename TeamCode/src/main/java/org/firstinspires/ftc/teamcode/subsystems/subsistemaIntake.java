package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

public class subsistemaIntake {



    private DcMotor motorIntake;

    private Servo travaDoShooter;

    public subsistemaIntake(HardwareMap hardwareMap) {

        travaDoShooter = hardwareMap.get(Servo.class,"travaDoShooter");

        motorIntake = hardwareMap.get(DcMotor.class, "intake");
        motorIntake.setDirection(DcMotor.Direction.REVERSE);
        motorIntake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

    }





    public void coletar() {
        motorIntake.setPower(1.0);
    }

    public void voltar() {
        motorIntake.setPower(-1.0);
    }


    public void parar() {
        motorIntake.setPower(0);
    }

    public void travaBaixo(){travaDoShooter.setPosition(1);}



    public void travaCima(){travaDoShooter.setPosition(0);}

}