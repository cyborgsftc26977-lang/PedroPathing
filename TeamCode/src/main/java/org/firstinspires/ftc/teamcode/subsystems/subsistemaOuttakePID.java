package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;

public class subsistemaOuttakePID {

    // ===================== CONFIGURACAO =====================

    private static final double TICKS_POR_REV = 28.0;

    // Velocidade maxima medida no seu teste
    private static final double VELOCIDADE_MAX = 2000.0;

    // Velocidade inicial escolhida no Tuner
    private static final double VELOCIDADE_PADRAO = 1150.0;

    // Tolerancia inicial para considerar pronto
    private static final double TOLERANCIA = 40.0;

    // Limite do termo integral
    private static final double LIMITE_INTEGRAL = 0.2;

    // SHOOTER A
    private double kP_A = 0.0070;
    private double kI_A = 0.0050;
    private double kD_A = 0.07;
    private double kF_A = 0.0005154639;

    // SHOOTER B
    private double kP_B = 0.0070;
    private double kI_B = 0.0050;
    private double kD_B = 0.07;
    private double kF_B = 0.0005154639;

    private final Roda rodaA;
    private final Roda rodaB;

    private final ElapsedTime relogio = new ElapsedTime();

    private double velocidadeAlvo = 0;

    public subsistemaOuttakePID(HardwareMap hardwareMap) {

        DcMotorEx shooterA =
                hardwareMap.get(DcMotorEx.class, "shooterA");

        DcMotorEx shooterB =
                hardwareMap.get(DcMotorEx.class, "shooterB");

        // Mesmo sentido utilizado no Tuner
        shooterB.setDirection(DcMotor.Direction.REVERSE);

        for (DcMotorEx m : new DcMotorEx[]{shooterA, shooterB}) {

            m.setZeroPowerBehavior(
                    DcMotor.ZeroPowerBehavior.FLOAT
            );

            m.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);

            m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        }

        rodaA = new Roda(shooterA);
        rodaB = new Roda(shooterB);

        relogio.reset();
    }

    // ===================== CONTROLE =====================

    public void setVelocidade(double ticksPorSegundo) {

        double novoAlvo = Math.max(0, ticksPorSegundo);

        // Reseta a memoria do controlador somente
        // quando o alvo realmente mudar.
        if (Math.abs(novoAlvo - velocidadeAlvo) > 1.0) {

            rodaA.resetarControlador();
            rodaB.resetarControlador();
        }

        velocidadeAlvo = novoAlvo;
    }

    public void setRPM(double rpm) {

        setVelocidade(
                rpm * TICKS_POR_REV / 60.0
        );
    }

    public void atirar() {

        setVelocidade(VELOCIDADE_PADRAO);
    }

    // Potencia entre 0 e 1 da velocidade maxima medida
    public void atirar(double potencia) {

        potencia = clamp(potencia, 0, 1);

        setVelocidade(potencia * VELOCIDADE_MAX);
    }

    public void parar() {

        velocidadeAlvo = 0;

        rodaA.atualizar(0, 0, kP_A, kI_A, kD_A, kF_A);
        rodaB.atualizar(0, 0, kP_B, kI_B, kD_B, kF_B);

        relogio.reset();
    }

    public void atualizar() {

        double dt = Math.min(relogio.seconds(), 0.1);

        relogio.reset();

        rodaA.atualizar(
                velocidadeAlvo,
                dt,
                kP_A, kI_A, kD_A, kF_A
        );

        rodaB.atualizar(
                velocidadeAlvo,
                dt,
                kP_B, kI_B, kD_B, kF_B
        );
    }

    // ===================== AJUSTE PIDF =====================

    // Mantem compatibilidade com o metodo antigo.
    // Aplica os mesmos ganhos nos dois motores.
    public void setPIDF(double p, double i, double d, double f) {

        setPIDFA(p, i, d, f);
        setPIDFB(p, i, d, f);
    }

    public void setPIDFA(double p, double i, double d, double f) {

        kP_A = p;
        kI_A = i;
        kD_A = d;
        kF_A = f;

        rodaA.resetarControlador();
    }

    public void setPIDFB(double p, double i, double d, double f) {

        kP_B = p;
        kI_B = i;
        kD_B = d;
        kF_B = f;

        rodaB.resetarControlador();
    }

    // ===================== LEITURA =====================

    public double getVelocidade() {

        return (rodaA.velocidade + rodaB.velocidade) / 2.0;
    }

    public double getVelocidadeA() {
        return rodaA.velocidade;
    }

    public double getVelocidadeB() {
        return rodaB.velocidade;
    }

    public double getRPM() {

        return getVelocidade() * 60.0 / TICKS_POR_REV;
    }

    public double getRPMA() {

        return rodaA.velocidade * 60.0 / TICKS_POR_REV;
    }

    public double getRPMB() {

        return rodaB.velocidade * 60.0 / TICKS_POR_REV;
    }

    public double getVelocidadeAlvo() {
        return velocidadeAlvo;
    }

    public double getRPMAlvo() {

        return velocidadeAlvo * 60.0 / TICKS_POR_REV;
    }

    public boolean encoderComFalha() {

        return rodaA.encoderComFalha || rodaB.encoderComFalha;
    }

    public boolean prontoParaAtirar() {

        return velocidadeAlvo > 0

                && !encoderComFalha()

                && Math.abs(velocidadeAlvo - rodaA.velocidade)
                <= TOLERANCIA

                && Math.abs(velocidadeAlvo - rodaB.velocidade)
                <= TOLERANCIA;
    }

    // ===================== TELEMETRIA =====================


    public void addTelemetria(Telemetry telemetry) {

        telemetry.addLine("========== OUTTAKE ==========");

        // Velocidade desejada
        telemetry.addData("RPM ALVO", "%.0f", getRPMAlvo());

        // RPM individual
        telemetry.addLine("========== MOTORES ==========");

        telemetry.addData("Shooter A RPM", "%.0f", getRPMA());

        telemetry.addData("Shooter B RPM", "%.0f", getRPMB());

        // Média dos dois motores
        telemetry.addData("RPM MEDIO", "%.0f", getRPM());

        // Velocidade em ticks por segundo
        telemetry.addData("A ticks/s", "%.1f", getVelocidadeA());

        telemetry.addData("B ticks/s", "%.1f", getVelocidadeB());

        // Potência aplicada
        telemetry.addLine("========== POTENCIA ==========");

        telemetry.addData("Potencia A", "%.3f", rodaA.potencia);

        telemetry.addData("Potencia B", "%.3f", rodaB.potencia);

        // Erro de cada motor
        telemetry.addLine("========== ERRO ==========");

        telemetry.addData(
                "Erro A RPM",
                "%.0f",
                getRPMAlvo() - getRPMA()
        );

        telemetry.addData(
                "Erro B RPM",
                "%.0f",
                getRPMAlvo() - getRPMB()
        );

        // Estado do Shooter
        telemetry.addLine("========== STATUS ==========");

        telemetry.addData("Pronto para atirar", prontoParaAtirar());

        telemetry.addData(
                "Encoder A",
                rodaA.encoderComFalha ? "FALHA" : "OK"
        );

        telemetry.addData(
                "Encoder B",
                rodaB.encoderComFalha ? "FALHA" : "OK"
        );

        telemetry.update();
    }


    // ===================== UTILITARIOS =====================

    private static double clamp(
            double valor,
            double min,
            double max
    ) {

        return Math.max(min, Math.min(max, valor));
    }

    // ======================================================
    // CONTROLADOR INDIVIDUAL DE CADA MOTOR
    // ======================================================

    private class Roda {

        final DcMotorEx motor;

        final ElapsedTime semSinal = new ElapsedTime();

        double velocidade = 0;
        double potencia = 0;

        double termoI = 0;

        double velocidadeAnterior = 0;

        boolean encoderComFalha = false;

        Roda(DcMotorEx motor) {

            this.motor = motor;

            velocidadeAnterior = Math.abs(motor.getVelocity());
        }

        void resetarControlador() {

            termoI = 0;

            velocidadeAnterior = Math.abs(motor.getVelocity());
        }

        void atualizar(
                double alvo,
                double dt,
                double kP,
                double kI,
                double kD,
                double kF
        ) {

            velocidade = Math.abs(motor.getVelocity());

            if (alvo <= 0) {

                potencia = 0;
                termoI = 0;

                velocidadeAnterior = velocidade;

                encoderComFalha = false;

                semSinal.reset();

                motor.setPower(0);

                return;
            }

            // ================= DETECCAO DE ENCODER =================

            if (potencia > 0.25 && velocidade < 30) {

                if (semSinal.seconds() > 0.7) {

                    encoderComFalha = true;
                }

            } else {

                semSinal.reset();

                if (velocidade >= 30) {

                    encoderComFalha = false;
                }
            }

            // ================= FEEDFORWARD =================

            double feedforward = kF * alvo;

            // Fallback caso o encoder apresente falha
            if (encoderComFalha) {

                potencia = clamp(feedforward, 0, 1);

                termoI = 0;

                velocidadeAnterior = velocidade;

                motor.setPower(potencia);

                return;
            }

            // ================= ERRO =================

            double erro = alvo - velocidade;

            // ================= DERIVADA DA MEDICAO =================

            double derivada = dt > 0
                    ? -(velocidade - velocidadeAnterior) / dt
                    : 0;

            velocidadeAnterior = velocidade;

            double termoD = kD * derivada;

            // ================= ANTI-WINDUP =================

            double integralCandidato = clamp(
                    termoI + kI * erro * dt,
                    -LIMITE_INTEGRAL,
                    LIMITE_INTEGRAL
            );

            double saidaCandidata =
                    feedforward
                            + kP * erro
                            + integralCandidato
                            + termoD;

            // Integra somente quando a correcao
            // nao estiver piorando uma saturacao.
            if ((saidaCandidata >= 0 && saidaCandidata <= 1)
                    || (saidaCandidata > 1 && erro < 0)
                    || (saidaCandidata < 0 && erro > 0)) {

                termoI = integralCandidato;
            }

            // ================= PIDF FINAL =================

            potencia = clamp(
                    feedforward
                            + kP * erro
                            + termoI
                            + termoD,
                    0,
                    1
            );

            motor.setPower(potencia);

        }
    }
}