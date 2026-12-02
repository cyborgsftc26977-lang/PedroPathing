
package org.firstinspires.ftc.teamcode;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.api.Paths;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.subsistemaIntake;
import org.firstinspires.ftc.teamcode.subsystems.subsistemaOuttakePID;

@Autonomous
public class teste extends LinearOpMode {

    private subsistemaOuttakePID outtake;
    private subsistemaIntake intake;

    private Follower follower;

    private AprilTagProcessor aprilTag;
    private VisionPortal visionPortal;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(56, 8, 90);

    private final Pose coletar = poseFactory.of(10.72, 23.9774, 90);
    private final Pose coletarControl1 = poseFactory.of(33.7552, 54.4213, 0);

    private final Pose intake1 = poseFactory.of(10.9598, 9.3967, 90);
    private final Pose volta1 = poseFactory.of(10.7037, 24.0171, 90);
    private final Pose intake2 = poseFactory.of(10.646, 9.2512, 89.7761);

    private final Pose lancar = poseFactory.of(55.6851, 7.9434, 90);
    private final Pose lancarControl1 = poseFactory.of(34.2953, 54.037, 0);

    private final Pose point2 = poseFactory.of(4.7629, 94.9123, 90);
    private final Pose point2Control1 = poseFactory.of(0.1685, 27.9587, 0);
    private final Pose point2Control2 = poseFactory.of(56.5175, 73.4835, 0);

    private final Pose seguiroutrolado = poseFactory.of(58.8079, 128.638, -90);
    private final Pose seguiroutroladoControl1 = poseFactory.of(72.7308, 34.0923, 0);
    private final Pose seguiroutroladoControl2 = poseFactory.of(73.7449, 98.0276, 0);

    private final Pose estacionar2 = poseFactory.of(12.182, 117.1353, -90);
    private final Pose estacionar2Control1 = poseFactory.of(43.1319, 103.0441, 0);

    private Path caminhoColetar;
    private Path caminhoIntake1;
    private Path caminhoVolta1;
    private Path caminhoIntake2;
    private Path caminhoLancar;

    private Path caminhoPath2;

    private Path caminhoSeguirOutroLado;
    private Path caminhoEstacionar2;

    @Override
    public void runOpMode() {

        outtake = new subsistemaOuttakePID(hardwareMap);
        intake = new subsistemaIntake(hardwareMap);

        follower = Constants.create(hardwareMap);

        aprilTag = AprilTagProcessor.easyCreateWithDefaults();

        visionPortal = VisionPortal.easyCreateWithDefaults(
                hardwareMap.get(WebcamName.class, "Webcam 1"),
                aprilTag
        );

        caminhoColetar = Paths.curve(
                start,
                coletarControl1,
                coletar
        ).constant(coletar);

        caminhoIntake1 = Paths.line(
                coletar,
                intake1
        ).constant(intake1);

        caminhoVolta1 = Paths.line(
                intake1,
                volta1
        ).constant(volta1);

        caminhoIntake2 = Paths.line(
                volta1,
                intake2
        ).reverseTangent();

        caminhoLancar = Paths.curve(
                intake2,
                lancarControl1,
                lancar
        ).constant(lancar);

        caminhoPath2 = Paths.curve(
                lancar,
                point2Control1,
                point2Control2,
                point2
        ).constant(point2);

        caminhoSeguirOutroLado = Paths.curve(
                lancar,
                seguiroutroladoControl1,
                seguiroutroladoControl2,
                seguiroutrolado
        ).linear(lancar, seguiroutrolado);

        caminhoEstacionar2 = Paths.curve(
                seguiroutrolado,
                estacionar2Control1,
                estacionar2
        ).constant(estacionar2);

        follower.setPose(start);

        telemetry.addLine("CYBORGS 26977");
        telemetry.addLine("CAMERA INICIADA");
        telemetry.addLine("AGUARDANDO INICIO");
        telemetry.update();

        waitForStart();

        if (isStopRequested()) {
            visionPortal.close();
            return;
        }

        outtake.atualizar();
        outtake.atirar();

        esperarComShooter(3000);

        if (!opModeIsActive()) return;

        intake.travaCima();
        intake.coletar();

        esperarComShooter(2000);

        if (!opModeIsActive()) return;

        intake.travaBaixo();

        if (!seguirCaminho(caminhoColetar)) return;

        if (!seguirCaminho(caminhoIntake1)) return;

        if (!seguirCaminho(caminhoVolta1)) return;

        if (!seguirCaminho(caminhoIntake2)) return;

        intake.parar();

        if (!seguirCaminho(caminhoLancar)) return;

        telemetry.addLine("PROCURANDO APRILTAG");
        telemetry.update();

        boolean encontrouTag = procurarTag(2000);

        visionPortal.close();

        if (!opModeIsActive()) return;

        if (encontrouTag) {

            telemetry.addLine("APRILTAG ENCONTRADA");
            telemetry.addLine("SEGUINDO ESTACIONAMENTO 1");
            telemetry.update();

            outtake.atualizar();
            outtake.atirar();
            outtake.atualizar();
            sleep(3000);
            intake.coletar();
            sleep(2000);
            intake.parar();

            if (!seguirCaminho(caminhoPath2)) return;

        } else {

            telemetry.addLine("NENHUMA APRILTAG ENCONTRADA");
            telemetry.addLine("SEGUINDO ESTACIONAMENTO 2");
            telemetry.update();

            if (!seguirCaminho(caminhoSeguirOutroLado)) return;

            outtake.atualizar();
            outtake.atirar();
            outtake.atualizar();
            sleep(3000);
            intake.coletar();
            sleep(2000);
            intake.parar();

            if (!seguirCaminho(caminhoEstacionar2)) return;
        }

        telemetry.addLine("AUTONOMO FINALIZADO");
        telemetry.update();
    }

    private boolean seguirCaminho(Path caminho) {

        follower.follow(caminho);

        while (opModeIsActive() && follower.isBusy()) {

            follower.update();
            outtake.atualizar();

        }

        return opModeIsActive();
    }

    private void esperarComShooter(long tempo) {

        long inicio = System.currentTimeMillis();

        while (opModeIsActive() &&
                System.currentTimeMillis() - inicio < tempo) {

            outtake.atualizar();
            idle();

        }
    }

    private boolean procurarTag(long tempoMaximo) {

        long inicio = System.currentTimeMillis();

        while (opModeIsActive() &&
                System.currentTimeMillis() - inicio < tempoMaximo) {

            outtake.atualizar();

            if (!aprilTag.getDetections().isEmpty()) {

                telemetry.addData(
                        "AprilTags encontradas",
                        aprilTag.getDetections().size()
                );

                telemetry.update();

                return true;
            }

            telemetry.addLine("PROCURANDO...");
            telemetry.update();

            sleep(20);
        }

        return false;
    }
}
