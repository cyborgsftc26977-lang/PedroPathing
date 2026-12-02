package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.subsystems.subsistemaIntake;
import org.firstinspires.ftc.teamcode.subsystems.subsistemaMovimentacaoTeleOp;
import org.firstinspires.ftc.teamcode.subsystems.subsistemaOuttakePID;

@Autonomous
public class TesteMaquinaDeEstado extends OpMode{



        subsistemaIntake intake = new subsistemaIntake(hardwareMap);

        enum Estado {

            ESPERE_A,
            ESPERE_B,
            ESPERE_Y,
            FIM

        }

        Estado estado = Estado.ESPERE_A;

        @Override
        public void init(){
            estado = Estado.ESPERE_A;


        }


        @Override
        public void loop(){
            telemetry.addData("Estado Atual", estado);

            switch (estado) {
                case ESPERE_A:
                    telemetry.addLine("Pra sair do 0, aperte A");
                    if (gamepad1.a) {
                        estado = Estado.ESPERE_B;
                    }
                    break;

                case ESPERE_B:
                    telemetry.addLine("Pra sair do 1, aperte B");
                    if (gamepad1.b){
                        estado = Estado.ESPERE_Y;
                    }
                    break;

                case ESPERE_Y:
                    telemetry.addLine("Pra sair do 2, aperte Y");
                    if (gamepad1.y){
                        estado = Estado.FIM;
                    }
                    break;

                default:
                    telemetry.addLine("Maquina de estado terminou");

            }

        }

}
