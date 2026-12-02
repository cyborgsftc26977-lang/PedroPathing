package org.firstinspires.ftc.teamcode;

import static com.pedropathing.api.Paths.*;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

import org.firstinspires.ftc.teamcode.pedro.Constants;

import org.firstinspires.ftc.teamcode.subsystems.subsistemaOuttakePID;
import org.firstinspires.ftc.teamcode.subsystems.subsistemaIntake;

@Autonomous(name = "Auto Pedro", group = "Autonomous")
public class AutoPedro extends LinearOpMode {

    private Follower follower;

    // ADICIONAR AQUI: declaração dos motores
    private DcMotor intake;
    private DcMotor shooterA;
    private DcMotor shooterB;

    private subsistemaOuttakePID outtakePID;

    private subsistemaIntake intakesub;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(56, 8, 90);

    private final Pose path1 = poseFactory.of(10.1077, 23.2472, 90);
    private final Pose path1Control1 = poseFactory.of(41.1535, 49.1682, 0);

    private final Pose point2 = poseFactory.of(7.8529, 6.7139, 90);
    private final Pose point3 = poseFactory.of(9.3792, 16.6503, 90);
    private final Pose point4 = poseFactory.of(8.7766, 7.1824, 90);

    private final Pose point5 = poseFactory.of(63.5877, 133.7103, -90);
    private final Pose point5Control1 = poseFactory.of(21.7829, 99.0783, 0);

    private final Pose point6 = poseFactory.of(5.5731, 124.6099, -90);
    private final Pose point6Control1 = poseFactory.of(67.6691, 102.8326, 0);

    @Override
    public void runOpMode() {

        follower = Constants.create(hardwareMap);

        // ADICIONAR AQUI: inicialização dos motores
        intake = hardwareMap.get(DcMotor.class, "intake");
        shooterA = hardwareMap.get(DcMotor.class, "shooterA");
        shooterB = hardwareMap.get(DcMotor.class, "shooterB");

        outtakePID = new subsistemaOuttakePID(hardwareMap);
        intakesub = new subsistemaIntake(hardwareMap);

        // ADICIONAR AQUI: configurar direções dos motores
        shooterB.setDirection(DcMotorSimple.Direction.REVERSE);

        // ADICIONAR AQUI: deixar todos os mecanismos desligados
        desligarIntake();
        desligarShooter();

        follower.setPose(start);
        follower.update();

        telemetry.addLine("CYBORGS 26977");
        telemetry.addLine("Autonomo pronto");
        telemetry.update();

        waitForStart();

        if (isStopRequested()) return;

        // ADICIONAR AQUI: ligar intake antes do primeiro caminho
        // ligarIntake();
        outtakePID.atualizar();
        outtakePID.atirar();
        outtakePID.atualizar();
        sleep(2000);
        intakesub.coletar();
        sleep(1000);
        outtakePID.parar();
        executarCaminho(path1());
        executarCaminho(path2());
        executarCaminho(path3());
        executarCaminho(path4());
        intakesub.parar();
        outtakePID.atualizar();
        outtakePID.atirar();
        outtakePID.atualizar();
        executarCaminho(path5());
        intakesub.coletar();
        sleep(2000);
        intakesub.parar();
        outtakePID.parar();
        executarCaminho(path6());

        // ADICIONAR AQUI: desligar mecanismos no final
        desligarMecanismos();
    }

    private void executarCaminho(Path caminho) {

        if (!opModeIsActive()) return;

        follower.follow(caminho);

        while (opModeIsActive() && follower.isBusy()) {

            follower.update();

            // ADICIONAR AQUI: atualizar o controle PIDF do shooter,
            // caso esteja utilizando seu subsistema de velocidade.

            telemetry.addData("X", follower.pose().x());
            telemetry.addData("Y", follower.pose().y());
            telemetry.addData(
                    "Heading",
                    Math.toDegrees(follower.pose().heading())
            );

            telemetry.update();

            idle();
        }
    }

    // ADICIONAR AQUI: métodos de controle do intake

    private void ligarIntake() {
        intake.setPower(1);
    }

    private void desligarIntake() {
        intake.setPower(0);
    }

    // ADICIONAR AQUI: métodos de controle do shooter

    private void ligarShooter() {
        shooterA.setPower(1);
        shooterB.setPower(1);
    }

    private void desligarShooter() {
        shooterA.setPower(0);
        shooterB.setPower(0);
    }

    private void desligarMecanismos() {
        desligarIntake();
        desligarShooter();
    }

    public Path path1() {
        return curve(start, path1Control1, path1)
                .linear(start, path1);
    }

    public Path path2() {
        return line(path1, point2).constant(point2);
    }

    public Path path3() {
        return line(point2, point3).constant(point3);
    }

    public Path path4() {
        return line(point3, point4).constant(point4);
    }

    public Path path5() {
        return curve(point4, point5Control1, point5)
                .constant(point5);
    }

    public Path path6() {
        return curve(point5, point6Control1, point6)
                .constant(point6);
    }
}