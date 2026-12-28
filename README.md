# Swerve teste - Federal Force #10466

Swerve com a YAGSL dentro do padrao de codigo da equipe.

WPILib 2027_alpha7 (Systemcore), YAGSL 2026.12.18, YAMS 2026.12.03, Phoenix 6 26.70.0-alpha-2,
AdvantageKit 27.0.0-alpha-7. Abra esta pasta no **WPILib VS Code 2027**.

## Estrutura

    src/main/java/frc/
      robot/            codigo DESTA temporada
        config/         qual robo e este (pasta dos JSON do swerve)
        subsystems/     um pacote por mecanismo
          drive/        tracao swerve
        commands/       so o que coordena mais de um mecanismo
        auto/           rotinas autonomas
        visualization/  o que aparece no AdvantageScope
      lib/              codigo que ATRAVESSA as temporadas
        motors/ math/ util/
    src/main/deploy/swerve/   JSON da YAGSL: IDs, inversoes, offsets, reducoes, PID

| Arquivo de `drive/` | Papel |
| --- | --- |
| `DriveIO.java` | O contrato: o que o hardware informa e o que ele aceita |
| `DriveIOYagsl.java` | Implementacao real. So ela e a `DriveIOSim` conhecem YAGSL e YAMS |
| `DriveIOSim.java` | A mesma implementacao, avancando a fisica simulada da YAGSL |
| `Drive.java` | A logica e os comandos simples |
| `DriveCommands.java` | Comandos compostos: joystick e ajuste de PID |
| `DriveConstants.java` | Os numeros que nao estao nos JSON |

Regras do padrao: o subsistema nunca importa classe de fabricante, toda leitura passa por
`DriveIOInputs`, nada em `lib/` menciona o jogo do ano, tudo em SI com a unidade no nome.

## Controles (Xbox, porta 0)

| Controle | Acao |
| --- | --- |
| Analogico esquerdo / direito | Anda (relativo ao campo) / gira |
| Menu + View | Zera a frente do campo |

Velocidade maxima em `DriveConstants`: 4 m/s e 1 volta/s.

## Como rodar

    ./gradlew build          compila
    ./gradlew simulateJava   roda em simulacao, sem robo
    ./gradlew deploy         envia para o robo

## Antes de dirigir: calibração

Com o robô **suspenso e desabilitado**, abra `NT:/Mechanisms/swerve` no AdvantageScope.

1. Gire o robô no sentido anti-horário: `gyro` deve subir. Senão, `gyroInvert: true`.
2. Role cada roda para frente: `modules/<nome>/drive/measurement/position` deve subir. Senão,
   troque `inverted.drive` do módulo.
3. Gire cada módulo no sentido anti-horário (visto de cima): `modules/<nome>/encoder` deve subir.
   Senão, `absoluteEncoderInverted: true`. O CANcoder é a realimentação do ângulo, então o sentido
   do motor (`inverted.angle`) só se confere habilitado: se o módulo disparar ou oscilar ao mexer
   de leve no analógico, desabilite na hora e troque `inverted.angle`.
4. Alinhe as quatro rodas para frente, com a engrenagem cônica para a esquerda do robô, e anote
   `modules/<nome>/encoder` (graus) com os offsets ainda em 0.
5. Coloque em `absoluteEncoderOffset` o **negativo** dessa leitura e faça o deploy de novo.
   Exemplo: leu 132.4, escreva -132.4.
6. Confira: com as rodas alinhadas, `modules/<nome>/azimuth/mechanism/position` deve ficar perto de 0.

> A documentação da YAGSL manda copiar a leitura sem trocar o sinal, mas a YAMS 2026.12.03 repassa o
> valor direto ao CANcoder, que o soma.

Depois teste com o analógico, ainda suspenso. Só então coloque no chão.
