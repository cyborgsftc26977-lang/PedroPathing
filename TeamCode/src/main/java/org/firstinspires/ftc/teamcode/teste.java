package org.firstinspires.ftc.teamcode;

import static com.pedropathing.api.Paths.*;
import com.pedropathing.api.Paths;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.subsistemaIntake;
import org.firstinspires.ftc.teamcode.subsystems.subsistemaOuttakePID;

@Autonomous
public class teste extends LinearOpMode {

    private subsistemaOuttakePID outtake;

    private subsistemaIntake intake;

    private Follower follower;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(56, 8, 90);
    private final Pose coletar = poseFactory.of(10.72, 23.9774, 90);
    private final Pose coletarControl1 = poseFactory.of(33.7552, 54.4213, 0);
    private final Pose intake1 = poseFactory.of(10.9598, 9.3967, 90);
    private final Pose volta1 = poseFactory.of(10.7037, 24.0171, 90);
    private final Pose intake2 = poseFactory.of(10.646, 9.2512, 89.7761);
    private final Pose lancar = poseFactory.of(55.6851, 7.9434, 90);
    private final Pose lancarControl1 = poseFactory.of(34.2953, 54.037, 0);

    private Path caminhoColetar;
    private Path caminhoIntake1;
    private Path caminhoVolta1;
    private Path caminhoIntake2;
    private Path caminhoLancar;

    @Override
    public void runOpMode(){

        outtake = new subsistemaOuttakePID(hardwareMap);
        intake = new subsistemaIntake(hardwareMap);

        follower = Constants.create(hardwareMap);

        caminhoColetar = curve(start, coletarControl1, coletar).constant(coletar);

        caminhoIntake1 = line(coletar, intake1).constant(intake1);

        caminhoVolta1 = line(intake1, volta1).constant(volta1);

        caminhoIntake2 = line(volta1, intake2).reverseTangent();

        caminhoLancar = curve(intake2, lancarControl1, lancar).constant(lancar);

        follower.setPose(start);

        waitForStart();

        if (isStopRequested()) return;

        //ligar shooter e atualizar
        outtake.atualizar();
        outtake.atirar();
        outtake.atualizar();
        //esperar 2s para o shooter pegar velocidade
        sleep(2000);
        //levantar trava
        intake.travaCima();
        //lançar
        intake.coletar();
        //esperar 2s para lançar
        sleep(2000);
        //abaixar trava
        intake.travaBaixo();

        // SEGUIR CAMINHO COLETAR
        follower.follow(caminhoColetar);
        while (opModeIsActive() && follower.isBusy()) {
            follower.update();
        }

        // SEGUIR CAMINHO INTAKE 1
        follower.follow(caminhoIntake1);
        while (opModeIsActive() && follower.isBusy()) {
            follower.update();
        }

        // SEGUIR CAMINHO VOLTA 1
        follower.follow(caminhoVolta1);
        while (opModeIsActive() && follower.isBusy()) {
            follower.update();
        }

        // SEGUIR CAMINHO INTAKE 2
        follower.follow(caminhoIntake2);
        while (opModeIsActive() && follower.isBusy()) {
            follower.update();
        }

        //desligar intake
        intake.parar();

        // SEGUIR CAMINHO LANCAR
        follower.follow(caminhoLancar);
        while (opModeIsActive() && follower.isBusy()) {
            follower.update();
        }

    }


}


