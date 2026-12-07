package org.firstinspires.ftc.teamcode;

import static com.pedropathing.api.Paths.*;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.subsistemaIntake;
import org.firstinspires.ftc.teamcode.subsystems.subsistemaOuttakePID;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;

@Autonomous(name = "AutonomoCompleto", group = "Autonomo")
public class AutonomoCompleto extends LinearOpMode {

    // ======================= CONFIGURAÇÃO =======================

    // Nome da câmera no Robot Configuration
    private static final String NOME_CAMERA = "Webcam 1";

    // Tempo máximo procurando a AprilTag no ponto de decisão
    private static final long TEMPO_BUSCA_TAG_MS = 1000;

    // Esperas fixas
    private static final long TEMPO_SHOOTER_MS = 2000;     // shooter pegar velocidade
    private static final long TEMPO_LANCAMENTO_MS = 2000;  // peças saírem do robô

    // true  = lança também em (55,7 ; 7,9) logo antes da decisão da AprilTag (parte 2 do fluxograma)
    // false = pula esse lançamento (no ramo Sim o robô ainda lança depois do path1)
    private static final boolean LANCAR_NO_PONTO_FINAL = true;

    // ===========================================================

    private subsistemaOuttakePID outtake;
    private subsistemaIntake intake;
    private Follower follower;

    private AprilTagProcessor aprilTag;
    private VisionPortal visionPortal;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    // ---------- Poses: percurso principal ----------
    private final Pose start = poseFactory.of(56, 8, 90);
    private final Pose coletar = poseFactory.of(10.72, 23.9774, 90);
    private final Pose coletarControl1 = poseFactory.of(33.7552, 54.4213, 0);
    private final Pose intake1 = poseFactory.of(10.9598, 9.3967, 90);
    private final Pose volta1 = poseFactory.of(10.7037, 24.0171, 90);
    private final Pose intake2 = poseFactory.of(10.646, 9.2512, 89.7761);
    private final Pose lancar = poseFactory.of(55.6851, 7.9434, 90);
    private final Pose lancarControl1 = poseFactory.of(34.2953, 54.037, 0);

    // ---------- Poses: estacionar 1 (AprilTag detectada) ----------
    // path1 termina em "lancar" (mesmo ponto)
    private final Pose estacionar1Destino = poseFactory.of(4.7629, 94.9123, 90);
    private final Pose estacionar1Control1 = poseFactory.of(0.1685, 27.9587, 0);
    private final Pose estacionar1Control2 = poseFactory.of(56.5175, 73.4835, 0);

    // ---------- Poses: estacionar 2 (AprilTag NÃO detectada) ----------
    private final Pose outroLado = poseFactory.of(58.8079, 128.638, -90);
    private final Pose outroLadoControl1 = poseFactory.of(72.7308, 34.0923, 0);
    private final Pose outroLadoControl2 = poseFactory.of(73.7449, 98.0276, 0);
    private final Pose estacionar2Destino = poseFactory.of(12.182, 117.1353, -90);
    private final Pose estacionar2Control1 = poseFactory.of(43.1319, 103.0441, 0);

    // ---------- Caminhos ----------
    private Path caminhoColetar;
    private Path caminhoIntake1;
    private Path caminhoVolta1;
    private Path caminhoIntake2;
    private Path caminhoLancar;

    private Path caminhoEstacionar1A; // path1
    private Path caminhoEstacionar1B; // path2

    private Path caminhoOutroLado;    // seguiroutrolado
    private Path caminhoEstacionar2;  // estacionar2

    @Override
    public void runOpMode() {

        outtake = new subsistemaOuttakePID(hardwareMap);
        intake = new subsistemaIntake(hardwareMap);
        follower = Constants.create(hardwareMap);

        criarCaminhos();
        iniciarCamera();

        follower.setPose(start);

        waitForStart();

        try {
            if (isStopRequested()) return;

            // PARTE 1: ligar shooter e lançar
            lancamentoInicial();

            // PARTE 2: coletar, voltar e ir até o ponto de lançar
            percursoColeta();

            // PARTE 3: decisão da AprilTag
            boolean viuTag = buscarAprilTag();
            telemetry.addData("AprilTag detectada", viuTag);
            telemetry.update();

            if (viuTag) {
                estacionar1();
            } else {
                estacionar2();
            }

        } finally {
            visionPortal.close();
        }
    }

    // ===================== PARTE 1 =====================

    private void lancamentoInicial() {
        // ligar shooter
        outtake.atualizar();
        outtake.atirar();

        // esperar o shooter pegar velocidade
        esperar(TEMPO_SHOOTER_MS);

        // levantar trava, lançar, esperar e abaixar trava
        // (o intake continua ligado para coletar durante o percurso)
        executarLancamento(false);
    }

    // ===================== PARTE 2 =====================

    private void percursoColeta() {
        seguir(caminhoColetar);
        seguir(caminhoIntake1);
        seguir(caminhoVolta1);
        seguir(caminhoIntake2);

        intake.parar();

        seguir(caminhoLancar);

        if (LANCAR_NO_PONTO_FINAL) {
            executarLancamento(true);
        }
    }

    // ===================== PARTE 3 =====================

    // Ramo SIM: AprilTag detectada
    private void estacionar1() {
        seguir(caminhoEstacionar1A);
        executarLancamento(true);
        seguir(caminhoEstacionar1B);
    }

    // Ramo NÃO: AprilTag não detectada
    private void estacionar2() {
        seguir(caminhoOutroLado);
        executarLancamento(true);
        seguir(caminhoEstacionar2);
    }

    // ===================== AUXILIARES =====================

    // Sequência de lançamento: trava cima + intake, espera, trava baixo.
    // pararIntake = true desliga o intake no final.
    private void executarLancamento(boolean pararIntake) {
        intake.travaCima();
        intake.coletar();

        esperar(TEMPO_LANCAMENTO_MS);

        intake.travaBaixo();

        if (pararIntake) {
            intake.parar();
        }
    }

    // Segue um caminho até terminar, mantendo o PID do shooter atualizado
    private void seguir(Path caminho) {
        follower.follow(caminho);
        while (opModeIsActive() && follower.isBusy()) {
            follower.update();
            outtake.atualizar();
        }
    }

    // Espera sem travar o PID do shooter (no lugar do sleep)
    private void esperar(long ms) {
        ElapsedTime timer = new ElapsedTime();
        while (opModeIsActive() && timer.milliseconds() < ms) {
            outtake.atualizar();
        }
    }

    // Procura qualquer AprilTag por até TEMPO_BUSCA_TAG_MS
    private boolean buscarAprilTag() {
        ElapsedTime timer = new ElapsedTime();
        do {
            if (!aprilTag.getDetections().isEmpty()) {
                return true;
            }
            outtake.atualizar();
        } while (opModeIsActive() && timer.milliseconds() < TEMPO_BUSCA_TAG_MS);

        return false;
    }

    private void iniciarCamera() {
        aprilTag = AprilTagProcessor.easyCreateWithDefaults();
        visionPortal = VisionPortal.easyCreateWithDefaults(
                hardwareMap.get(WebcamName.class, NOME_CAMERA), aprilTag);
    }

    private void criarCaminhos() {
        // Parte 2
        caminhoColetar = curve(start, coletarControl1, coletar).constant(coletar);
        caminhoIntake1 = line(coletar, intake1).constant(intake1);
        caminhoVolta1 = line(intake1, volta1).constant(volta1);
        caminhoIntake2 = line(volta1, intake2).reverseTangent();
        caminhoLancar = curve(intake2, lancarControl1, lancar).constant(lancar);

        // Estacionar 1
        caminhoEstacionar1A = line(start, lancar).constant(lancar);
        caminhoEstacionar1B = curve(lancar, estacionar1Control1, estacionar1Control2, estacionar1Destino)
                .constant(estacionar1Destino);

        // Estacionar 2
        caminhoOutroLado = curve(start, outroLadoControl1, outroLadoControl2, outroLado)
                .linear(start, outroLado);
        caminhoEstacionar2 = curve(outroLado, estacionar2Control1, estacionar2Destino)
                .constant(estacionar2Destino);
    }
}