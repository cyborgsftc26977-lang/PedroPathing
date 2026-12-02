package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.subsystems.subsistemaOuttakePID;


@Autonomous(name = "AutoSegundaPosição")
public class AutoLadoOposto extends LinearOpMode {

    private DcMotor motorEsquerdaF;
    private DcMotor motorEsquerdaT;
    private DcMotor motorDireitaF;
    private DcMotor motorDireitaT;
    private Servo travaDoShooter;
    private DcMotor shooterA;
    private DcMotor shooterB;

    private DcMotor intake;

    private subsistemaOuttakePID outtakePID;

    @Override
    public void runOpMode() {

        motorEsquerdaF = hardwareMap.get(DcMotor.class, "motorEsquerdaF");
        motorEsquerdaT = hardwareMap.get(DcMotor.class, "motorEsquerdaT");
        motorDireitaF = hardwareMap.get(DcMotor.class, "motorDireitaF");
        motorDireitaT = hardwareMap.get(DcMotor.class, "motorDireitaT");

        intake = hardwareMap.get(DcMotor.class, "intake");
        travaDoShooter = hardwareMap.get(Servo.class,"travaDoShooter");

        outtakePID = new subsistemaOuttakePID(hardwareMap);
        shooterA = hardwareMap.get(DcMotor.class,"shooterA");
        shooterB = hardwareMap.get(DcMotor.class,"shooterB");

        motorEsquerdaF.setDirection(DcMotor.Direction.FORWARD);
        motorEsquerdaT.setDirection(DcMotor.Direction.REVERSE);

        motorDireitaF.setDirection(DcMotor.Direction.REVERSE);
        motorDireitaT.setDirection(DcMotor.Direction.REVERSE);

        intake.setDirection(DcMotorSimple.Direction.REVERSE);
        shooterB.setDirection(DcMotorSimple.Direction.REVERSE);

        motorEsquerdaF.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        motorEsquerdaT.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        motorDireitaF.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        motorDireitaT.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        waitForStart();

        if (isStopRequested()) return;

        // Liga o shooter
        travaDoShooter.setPosition(0);

        sleep(10000);

        atirar();

        sleep(5000);

        // Dispara primeira peça
        intake.setPower(0.8);

        sleep(200);
        intake.setPower(0);

        sleep(1000);

        // Dispara segunda peça
        intake.setPower(1.0);
        sleep(1000);
        intake.setPower(0);

        sleep(1000);

        parar();



        // Movimentação
        frente(350, 0.8);

        direita(1400, 0.8);


        pararMotores();




    }

    public void tras(long tempo, double forca) {
        motorDireitaF.setPower(-forca);
        motorEsquerdaF.setPower(-forca);
        motorDireitaT.setPower(-forca);
        motorEsquerdaT.setPower(-forca);

        sleep(tempo);

        pararMotores();
    }

    public void frente(long tempo, double forca) {
        motorDireitaF.setPower(forca);
        motorEsquerdaF.setPower(forca);
        motorDireitaT.setPower(forca);
        motorEsquerdaT.setPower(forca);

        sleep(tempo);

        pararMotores();
    }

    public void esquerda(long tempo, double forca) {
        motorDireitaF.setPower(forca);
        motorEsquerdaF.setPower(-forca);
        motorDireitaT.setPower(-forca);
        motorEsquerdaT.setPower(forca);

        sleep(tempo);

        pararMotores();
    }

    public void direita(long tempo, double forca) {
        motorDireitaF.setPower(-forca);
        motorEsquerdaF.setPower(forca);
        motorDireitaT.setPower(forca);
        motorEsquerdaT.setPower(-forca);

        sleep(tempo);

        pararMotores();
    }

    public void girarE(long tempo) {
        motorDireitaF.setPower(1);
        motorDireitaT.setPower(1);

        motorEsquerdaF.setPower(-1);
        motorEsquerdaT.setPower(-1);

        sleep(tempo);

        pararMotores();
    }

    public void girarD(long tempo) {
        motorDireitaF.setPower(-1);
        motorDireitaT.setPower(-1);

        motorEsquerdaF.setPower(1);
        motorEsquerdaT.setPower(1);

        sleep(tempo);

        pararMotores();
    }

    private void pararMotores() {
        motorDireitaF.setPower(0);
        motorEsquerdaF.setPower(0);
        motorDireitaT.setPower(0);
        motorEsquerdaT.setPower(0);
    }

    private void atirar(){
        shooterA.setPower(0.635);
        shooterB.setPower(0.635);

    }

    private void parar(){
        shooterA.setPower(0);
        shooterB.setPower(0);

    }

}


