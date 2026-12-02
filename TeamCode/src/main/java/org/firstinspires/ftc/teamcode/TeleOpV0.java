package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.subsystems.subsistemaIntake;
import org.firstinspires.ftc.teamcode.subsystems.subsistemaMovimentacaoTeleOp;
import org.firstinspires.ftc.teamcode.subsystems.subsistemaOuttakePID;


@TeleOp
public class TeleOpV0 extends LinearOpMode {

    private subsistemaIntake intake;
    private subsistemaMovimentacaoTeleOp movimentacao;
    private subsistemaOuttakePID outtake;
    private boolean upAnterior = false;
    private boolean downAnterior = false;


    @Override
    public void runOpMode() {

        movimentacao = new subsistemaMovimentacaoTeleOp(hardwareMap);
        intake = new subsistemaIntake(hardwareMap);
        outtake = new subsistemaOuttakePID(hardwareMap);

        waitForStart();

        while (opModeIsActive()) {


            outtake.atualizar();

            outtake.addTelemetria(telemetry);

            // =========================
            // MOVIMENTAÇÃO FIELD CENTRIC
            // =========================

            double x = gamepad1.left_stick_x;
            double y = gamepad1.left_stick_y;
            double rotacao = gamepad1.right_stick_x;

            movimentacao.movimentar(x, y, rotacao);

            // Zera o heading do IMU
            if (gamepad1.options) {
                movimentacao.zerarHeading();
            }

            // =========================
            // INTAKE
            // =========================

            if (gamepad1.left_bumper) {
                intake.coletar();
            }
            else if (gamepad1.right_bumper) {
                intake.voltar();
            }
            else {
                intake.parar();
            }

            // =========================
            // TRAVA DO SHOOTER
            // =========================

            // D-pad UP: ergue a trava
            if (gamepad1.dpad_up) {

                intake.travaCima();
            }

            // D-pad DOWN: abaixa a trava
            if (gamepad1.dpad_down) {
                intake.travaBaixo();
            }

            // =========================
            // OUTTAKE
            // =========================

            if (gamepad1.right_trigger > 0.5) {
                outtake.atirar();
            }

            if (gamepad1.left_trigger > 0.5) {
                outtake.parar();
            }

            outtake.atualizar();

            // =========================
            // TELEMETRIA
            // =========================

            //telemetry.addData("Heading", movimentacao.getHeading());
            //telemetry.update();
        }
    }
}