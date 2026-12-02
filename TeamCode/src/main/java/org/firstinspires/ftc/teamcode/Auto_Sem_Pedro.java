package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.subsystems.subsistemaOuttakePID;

@Autonomous(name = "AutoAtirar")
public class Auto_Sem_Pedro extends LinearOpMode {

    private DcMotor motorEsquerdaF;
    private DcMotor motorEsquerdaT;
    private DcMotor motorDireitaF;
    private DcMotor motorDireitaT;

    private DcMotor intake;
    private Servo travaDoShooter;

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

        motorEsquerdaF.setDirection(DcMotor.Direction.FORWARD);
        motorEsquerdaT.setDirection(DcMotor.Direction.REVERSE);

        motorDireitaF.setDirection(DcMotor.Direction.REVERSE);
        motorDireitaT.setDirection(DcMotor.Direction.REVERSE);

        intake.setDirection(DcMotorSimple.Direction.REVERSE);

        motorEsquerdaF.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        motorEsquerdaT.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        motorDireitaF.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        motorDireitaT.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        waitForStart();

        if (isStopRequested()) return;

        // Liga o shooter

        travaDoShooter.setPosition(0);

        sleep(1000);

        outtakePID.atirar();

        long inicio = System.currentTimeMillis();
        while (opModeIsActive() &&
                System.currentTimeMillis() - inicio < 3000) {
            outtakePID.atualizar();
        }

        // Dispara primeira peça
        intake.setPower(0.7);
        sleep(200);
        intake.setPower(0);

        sleep(1000);

        // Dispara segunda peça
        intake.setPower(0.7);
        sleep(700);
        intake.setPower(0);


        sleep(500);


        // Movimentação
        frente(100, 0.5);
        tras(400, 0.5);
        frente(500, 0.5);
        esquerda(1500, 0.8);

        sleep(500);

        travaDoShooter.setPosition(1);

        sleep(500);

        intake.setPower(1);

        tras(700,0.5);
        frente(500,0.5);
        tras(700,0.5);
        frente(300,0.5);
        tras(500,0.5);
        frente(700,0.5);

        intake.setPower(0);

        direita(2200,0.5);
        tras(800,0.5);


        sleep(1000);

        travaDoShooter.setPosition(0);

        sleep(1000);

        intake.setPower(-1);
        sleep(100);
        intake.setPower(1);

        sleep(3000);

        frente(500, 0.5);
        esquerda(1700, 0.5);
        frente(1700,0.5);
        esquerda(1000,0.5);


        pararMotores();
        outtakePID.parar();


    }

    public void tras(long tempo, double forca) {
        motorDireitaF.setPower(-forca);
        motorEsquerdaF.setPower(-forca);
        motorDireitaT.setPower(-forca);
        motorEsquerdaT.setPower(-forca);
        outtakePID.atualizar();

        sleep(tempo);

        pararMotores();
    }

    public void frente(long tempo, double forca) {
        motorDireitaF.setPower(forca);
        motorEsquerdaF.setPower(forca);
        motorDireitaT.setPower(forca);
        motorEsquerdaT.setPower(forca);
        outtakePID.atualizar();


        sleep(tempo);

        pararMotores();
    }

    public void esquerda(long tempo, double forca) {
        motorDireitaF.setPower(forca);
        motorEsquerdaF.setPower(-forca);
        motorDireitaT.setPower(-forca);
        motorEsquerdaT.setPower(forca);
        outtakePID.atualizar();

        sleep(tempo);

        pararMotores();
    }

    public void direita(long tempo, double forca) {
        motorDireitaF.setPower(-forca);
        motorEsquerdaF.setPower(forca);
        motorDireitaT.setPower(forca);
        motorEsquerdaT.setPower(-forca);
        outtakePID.atualizar();

        sleep(tempo);

        pararMotores();
    }

    public void girarE(long tempo) {
        motorDireitaF.setPower(1);
        motorDireitaT.setPower(1);

        motorEsquerdaF.setPower(-1);
        motorEsquerdaT.setPower(-1);
        outtakePID.atualizar();

        sleep(tempo);

        pararMotores();
    }

    public void girarD(long tempo) {
        motorDireitaF.setPower(-1);
        motorDireitaT.setPower(-1);

        motorEsquerdaF.setPower(1);
        motorEsquerdaT.setPower(1);
        outtakePID.atualizar();

        sleep(tempo);

        pararMotores();
    }

    private void pararMotores() {
        motorDireitaF.setPower(0);
        motorEsquerdaF.setPower(0);
        motorDireitaT.setPower(0);
        motorEsquerdaT.setPower(0);
        outtakePID.atualizar();
    }




    }





