package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.IMU;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

public class subsistemaMovimentacaoTeleOp {

    // ===================== DIREÇÃO DOS MOTORES =====================
    // Mantidas como estavam no seu código. Confira com o OpMode TesteMotoresDrive:
    // com o robô levantado, cada roda deve girar PARA FRENTE com potência positiva.
    public static final DcMotor.Direction DIRECAO_ESQUERDA_F = DcMotor.Direction.FORWARD;
    public static final DcMotor.Direction DIRECAO_ESQUERDA_T = DcMotor.Direction.REVERSE;
    public static final DcMotor.Direction DIRECAO_DIREITA_F = DcMotor.Direction.REVERSE;
    public static final DcMotor.Direction DIRECAO_DIREITA_T = DcMotor.Direction.REVERSE;

    // ===================== AJUSTES =====================
    private static final double VELOCIDADE_NORMAL = 1.0;     // 100% da potência
    private static final double VELOCIDADE_LENTA = 0.4;      // modo precisão
    private static final double COMPENSACAO_STRAFE = 1.1;    // strafe do mecanum é mais fraco que ir pra frente
    private static final double ZONA_MORTA = 0.05;           // ignora drift do joystick

    private final DcMotor motorEsquerdaF;
    private final DcMotor motorEsquerdaT;
    private final DcMotor motorDireitaF;
    private final DcMotor motorDireitaT;

    private final IMU imu;

    private double multiplicador = VELOCIDADE_NORMAL;
    private double headingRad = 0;

    public subsistemaMovimentacaoTeleOp(HardwareMap hardwareMap) {

        motorEsquerdaF = hardwareMap.get(DcMotor.class, "motorEsquerdaF");
        motorEsquerdaT = hardwareMap.get(DcMotor.class, "motorEsquerdaT");
        motorDireitaF = hardwareMap.get(DcMotor.class, "motorDireitaF");
        motorDireitaT = hardwareMap.get(DcMotor.class, "motorDireitaT");

        imu = hardwareMap.get(IMU.class, "imu");

        // Orientação do Control Hub no robô. Se estiver errada, o field centric "troca de direção".
        imu.initialize(
                new IMU.Parameters(
                        new RevHubOrientationOnRobot(
                                RevHubOrientationOnRobot.LogoFacingDirection.FORWARD,
                                RevHubOrientationOnRobot.UsbFacingDirection.RIGHT
                        )
                )
        );
        imu.resetYaw();

        motorEsquerdaF.setDirection(DIRECAO_ESQUERDA_F);
        motorEsquerdaT.setDirection(DIRECAO_ESQUERDA_T);
        motorDireitaF.setDirection(DIRECAO_DIREITA_F);
        motorDireitaT.setDirection(DIRECAO_DIREITA_T);

        // Garante velocidade máxima, mesmo que outro OpMode tenha deixado em RUN_USING_ENCODER
        motorEsquerdaF.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        motorEsquerdaT.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        motorDireitaF.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        motorDireitaT.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        motorEsquerdaF.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        motorEsquerdaT.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        motorDireitaF.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        motorDireitaT.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
    }

    /**
     * Movimentação orientada à arena (field centric).
     * Passe os valores crus do gamepad: left_stick_x, left_stick_y e right_stick_x.
     */
    public void movimentar(double eixoX, double eixoY, double rotacao) {

        double x = zonaMorta(eixoX);
        double y = zonaMorta(-eixoY);
        double giro = zonaMorta(rotacao);

        // Uma única leitura do IMU por ciclo
        headingRad = imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS);

        double cos = Math.cos(-headingRad);
        double sin = Math.sin(-headingRad);

        double rotX = x * cos - y * sin;
        double rotY = x * sin + y * cos;

        rotX *= COMPENSACAO_STRAFE;

        double denominador = Math.max(
                Math.abs(rotY) + Math.abs(rotX) + Math.abs(giro),
                1.0
        );

        double esquerdaFrente = (rotY + rotX + giro) / denominador;
        double esquerdaTras = (rotY - rotX + giro) / denominador;
        double direitaFrente = (rotY - rotX - giro) / denominador;
        double direitaTras = (rotY + rotX - giro) / denominador;

        motorEsquerdaF.setPower(esquerdaFrente * multiplicador);
        motorEsquerdaT.setPower(esquerdaTras * multiplicador);
        motorDireitaF.setPower(direitaFrente * multiplicador);
        motorDireitaT.setPower(direitaTras * multiplicador);
    }

    /** Liga/desliga o modo lento (precisão). */
    public void setModoLento(boolean lento) {
        multiplicador = lento ? VELOCIDADE_LENTA : VELOCIDADE_NORMAL;
    }

    public void zerarHeading() {
        imu.resetYaw();
        headingRad = 0;
    }

    /** Heading em graus (do último ciclo de movimentar). */
    public double getHeading() {
        return Math.toDegrees(headingRad);
    }

    public void parar() {
        motorEsquerdaF.setPower(0);
        motorEsquerdaT.setPower(0);
        motorDireitaF.setPower(0);
        motorDireitaT.setPower(0);
    }

    private double zonaMorta(double valor) {
        return Math.abs(valor) < ZONA_MORTA ? 0.0 : valor;
    }
}