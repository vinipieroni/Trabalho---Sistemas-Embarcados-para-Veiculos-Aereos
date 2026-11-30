# Trabalho - Sistemas Embarcados para Veículos Aéreos

Grupo: 
Leonardo Miguel do Nascimento Greghi 12550111
Rafael Japaulo Moreira 13678564
Vinicius Saldani Pieroni 11803089

Este repositório é um fork do [repositório base da disciplina](https://github.com/arthurUsp/Trabalho---Sistemas-Embarcados-para-Veiculos-Aereos). O código base é o controlador de voo **YMFC-AL** (Joop Brokking) para um quadricóptero com Arduino Uno (ATmega328P), giroscópio/acelerômetro MPU-6050 e receptor RC PWM.

## 1. Como o sistema funciona (resumo)

São três sketches:

| Sketch | Função |
|---|---|
| `YMFC-AL_setup` | Detecta o MPU-6050, lê os limites de cada canal do rádio, descobre a orientação dos eixos e grava tudo na EEPROM (assinatura `JMB`). |
| `YMFC-AL_esc_calibrate` | Calibra os ESCs e permite testar motores e sensores pelo monitor serial. |
| `YMFC-AL_Flight_controller` | Programa de voo. |

O controlador de voo roda um loop fixo de **4000 µs (250 Hz)**:

1. Converte a leitura do giroscópio em °/s (65,5 LSB por °/s na escala de ±500 °/s) e passa por um filtro passa-baixas simples (70% valor antigo + 30% novo).
2. Estima os ângulos de roll e pitch integrando o giroscópio e corrigindo a deriva com o acelerômetro (filtro complementar 0,9996 / 0,0004).
3. Calcula os setpoints de velocidade angular a partir dos sticks do rádio (com zona morta de ±8 µs) e, no modo auto level, soma a correção de ângulo.
4. Calcula três controladores PID (roll, pitch e yaw).
5. Faz o mixer em X para os 4 motores, compensa a queda de tensão da bateria e limita os pulsos entre 1100 e 2000 µs.
6. Gera os pulsos dos ESCs por software nos pinos 4 a 7 (PORTD). Enquanto os pulsos estão em nível alto (mínimo de 1000 µs), aproveita o tempo para ler o MPU-6050 por I2C.

Os sinais do receptor (pinos 8 a 11) são lidos pela interrupção de mudança de pino `PCINT0`, que mede a largura de cada pulso com `micros()`.

## 2. Mudanças feitas

Todas as mudanças no código estão marcadas com o comentário `[MOD n]`, para facilitar achar no arquivo. Só o controlador de voo foi alterado. Os outros dois sketches só mudaram de pasta.

### MOD 0 – Estrutura de pastas (necessária para compilar)

**Problema:** os três `.ino` estavam na raiz do repositório. A IDE do Arduino trata todos os `.ino` de uma pasta como **um único sketch** e junta os arquivos. Como cada um tem seu próprio `setup()`, `loop()` e `ISR(PCINT0_vect)`, isso dá erro de definição duplicada. Além disso, a IDE exige que a pasta tenha o mesmo nome do `.ino` principal.

**Mudança:** cada sketch foi para uma pasta com o mesmo nome:

```
YMFC-AL_Flight_controller/YMFC-AL_Flight_controller.ino
YMFC-AL_setup/YMFC-AL_setup.ino
YMFC-AL_esc_calibrate/YMFC-AL_esc_calibrate.ino
```

### MOD 1 – Verificação do tipo de giroscópio não parava o programa

**Problema:** o comentário diz que o programa deve parar se o setup foi feito sem o MPU-6050 (tipos 2 e 3 = L3G4200D / L3GD20), mas o código era:

```c
if(eeprom_data[31] == 2 || eeprom_data[31] == 3)delay(10);
```

Isso só espera 10 ms e continua. Como `gyro_signalen()` só lê o sensor quando o tipo é 1, com outro tipo o controlador rodaria com o giroscópio sempre em zero, ou seja, sem nenhuma estabilização.

**Mudança:** trocado por `while(...)`, com o LED aceso, igual à checagem da assinatura `JMB` logo acima.

### MOD 2 – Condição de corrida entre a ISR do receptor e o loop

**Problema:** `receiver_input[]` é escrito na ISR e lido no loop, mas não era `volatile`. Sem `volatile` o compilador pode otimizar e ler um valor antigo. O problema mais sério é que no ATmega328P (8 bits) um `int` tem 16 bits e é lido em duas instruções. Se a interrupção acontecer entre a leitura do byte baixo e a do alto, o valor lido mistura dois pulsos diferentes. Por exemplo, se o pulso passa de 1279 (0x04FF) para 1280 (0x0500), dá para ler 0x0400 = 1024 ou 0x05FF = 1535. Isso aparece como um "pico" aleatório no comando do rádio.

**Mudança:** `receiver_input[]` agora é `volatile`, e a cópia em `convert_receiver_channel()` é feita entre `noInterrupts()` e `interrupts()`. As interrupções ficam desligadas só por alguns ciclos de clock, então o efeito na medida dos pulsos é desprezível. A mesma proteção foi usada para os tempos de 32 bits do failsafe (MOD 4).

### MOD 3 – Validação da largura dos pulsos do receptor

**Problema:** qualquer largura medida pela ISR era aceita. Ruído elétrico (que é comum perto dos motores e ESCs) ou um pulso perdido podem gerar larguras como 50 µs ou 15000 µs, e esse valor ia direto para o controle.

**Mudança:** a função `store_receiver_pulse()`, chamada dentro da ISR, só guarda o pulso se ele estiver entre `RX_PULSE_MIN_US` (800 µs) e `RX_PULSE_MAX_US` (2200 µs). Se o pulso for inválido, o último valor válido é mantido. A função também guarda o instante do último pulso válido de cada canal, que é usado no failsafe.

### MOD 4 – Failsafe de perda de sinal do rádio

**Problema:** no código original, se o rádio desligar, sair do alcance ou um fio do receptor soltar, a ISR para de ser chamada e `receiver_input[]` fica com o **último valor recebido**. O drone continuaria voando com o último comando (por exemplo, inclinado e acelerando), sem nenhum controle. Essa é a falha mais perigosa do código base.

**Mudança:** nova função `check_failsafe()`, chamada no começo de cada loop:

- Se qualquer canal ficar mais de **100 ms** sem pulso válido (cerca de 5 quadros de um rádio a 50 Hz), entra em failsafe e acende o LED.
- Roll, pitch e yaw vão para o centro (1500 µs). Com o auto level ligado, o drone tenta ficar nivelado.
- O throttle é limitado a `FAILSAFE_THROTTLE` (1300 µs) para o drone descer.
- Depois de **3 s** em failsafe os motores são desligados (`start = 0`).
- Se o drone não estiver armado, ele não pode ser armado enquanto não houver sinal.
- Quando o sinal volta, o controle volta para o piloto.

Isso também cobre o caso de ligar o drone sem o receptor conectado: como nenhum pulso chega, o failsafe fica ativo e não é possível armar.

O valor de `FAILSAFE_THROTTLE` depende do peso e dos motores. Ele deve ser ajustado para um pouco abaixo do throttle de hover de cada drone. Sem sensor de altitude não dá para fazer um pouso controlado de verdade, então essa é uma solução de compromisso entre cortar os motores na hora (queda livre) e não fazer nada (o drone foge).

### MOD 5 – Travamento na leitura I2C do MPU-6050

**Problema:** a leitura do sensor terminava com `while(Wire.available() < 14);`. Se a leitura falhar (fio solto, vibração no conector, sensor travado), o programa fica preso nesse `while` para sempre. Além disso, a própria biblioteca `Wire` pode travar se o barramento ficar preso. O detalhe importante é que `gyro_signalen()` roda **com as saídas dos ESCs em nível alto** (para aproveitar o tempo do pulso). Com o travamento, os ESCs recebem um sinal contínuo em vez do pulso de 1000–2000 µs, e o comportamento passa a depender do ESC.

**Mudança:**

- `Wire.setWireTimeout(2000, true)` no `setup()`: a transação I2C é abortada depois de 2 ms e o barramento é resetado. Precisa do Arduino AVR core 1.8.3 ou mais novo.
- O retorno de `Wire.requestFrom()` (que no AVR já é bloqueante e retorna quantos bytes chegaram) é verificado. Se não vierem os 14 bytes, a leitura é descartada, os valores anteriores são mantidos e o LED acende.
- Na verificação do registrador feita na inicialização (`set_gyro_registers()`), o mesmo `while` foi removido. Se o sensor não responder, o programa cai no tratamento de erro que já existia (LED aceso e programa parado), em vez de travar sem aviso.
- Depois de 25 falhas seguidas (cerca de 100 ms) os motores são desligados, porque sem giroscópio não tem como estabilizar.

### MOD 6 – Constantes nomeadas no lugar de números "mágicos"

**Problema:** valores como `4000`, `65.5`, `0.0000611` e `0.000001066` estavam escritos direto no código. Eles dependem um do outro: se alguém mudar a frequência do loop e esquecer de mudar o fator de integração, os ângulos ficam errados. O comentário original também estava errado (dizia `1 / (250Hz / 65.5)`, mas a conta certa é `1 / (250 × 65.5)`).

**Mudança:** criadas as constantes `LOOP_TIME_US`, `LOOP_FREQ_HZ` e `GYRO_LSB_PER_DPS`, e os fatores `GYRO_ANGLE_FACTOR = 1 / (250 × 65,5) = 0,0000611` e `GYRO_ANGLE_FACTOR_RAD = 0,0000611 × π/180 = 0,000001066`, calculados a partir delas. Como são `const`, o compilador calcula o valor na compilação, então o loop não fica mais lento. Os valores são exatamente os mesmos do original.

Também foi trocado `while(PORTD >= 16)` por `while(PORTD & B11110000)`. O resultado é o mesmo, mas fica explícito que só os bits 4 a 7 (ESCs) importam.

### MOD 7 – Termo derivativo sobre a medida (sem "derivative kick")

**Problema:** o termo D era calculado sobre o erro: `Kd × (erro − erro_anterior)`. Como `erro = medida − setpoint`, isso é o mesmo que `Kd × (Δmedida − Δsetpoint)`. Um movimento rápido do stick muda o setpoint de uma vez, e com `Kd = 12` isso gera um pico enorme na saída. Por exemplo, um degrau de 50 °/s no setpoint dá 12 × 50 = 600, que satura o PID em ±400 por um ciclo. Esse é o chamado *derivative kick*.

**Mudança:** o termo D agora usa só a variação da medida: `Kd × (medida − medida_anterior)`. A resposta a perturbações (vento, desbalanceamento) é a mesma, porque ela aparece na medida, mas o degrau do stick não gera mais pico. Ao armar, `pid_last_xxx_input` recebe a medida atual (em vez de 0), para o termo D começar em zero. O yaw tem `Kd = 0`, mas recebeu a mesma mudança por consistência.

## 3. Compilação

Para compilar:

1. Instalar a IDE do Arduino (o Arduino AVR core precisa ser a versão 1.8.3 ou mais nova, por causa do `setWireTimeout`).
2. Abrir `YMFC-AL_Flight_controller/YMFC-AL_Flight_controller.ino`.
3. Selecionar a placa **Arduino Uno** e clicar em **Verificar**.

Resultado da compilação:

```
Arduino IDE 2.3.10, placa Arduino Uno:
Sketch uses 13028 bytes (40%) of program storage space. Maximum is 32256 bytes.
Global variables use 525 bytes (25%) of dynamic memory, leaving 1523 bytes for local variables. Maximum is 2048 bytes.
```

Ordem de uso no drone (sempre **sem hélices** nos testes de bancada):

1. Gravar `YMFC-AL_setup` e seguir as instruções no monitor serial (57600 baud).
2. Gravar `YMFC-AL_esc_calibrate` e calibrar os ESCs.
3. Gravar `YMFC-AL_Flight_controller`.

## 4. Testes

As mudanças foram testadas no PC, compilando o controlador de voo com versões falsas (*mocks*) das bibliotecas do Arduino e simulando as situações. Os testes estão na pasta `testes_pc/` e rodam com (precisa do `g++`, no Linux ou no WSL):

```
sh testes_pc/rodar_testes.sh
```

Resultado:

| Teste | Resultado |
|---|---|
| Pulso de 1500 µs é aceito | OK |
| Glitches de 50 µs e 15000 µs são descartados | OK |
| Com sinal, o failsafe não altera nada | OK |
| 150 ms sem pulso → failsafe ativo, sticks centralizados, throttle limitado a 1300 | OK |
| Continua armado antes de 3 s e desarma depois de 3 s | OK |
| Sem sinal não é possível armar | OK |
| Sinal volta → sai do failsafe | OK |
| 24 falhas I2C seguidas → ainda armado; 25 → desarma | OK |
| Degrau de setpoint não gera pico no termo D | OK |
| `GYRO_ANGLE_FACTOR` = 0,0000611 e `GYRO_ANGLE_FACTOR_RAD` = 0,000001066 (iguais ao original) | OK |

Teste sugerido na bancada (sem hélices): armar, colocar o throttle em ~1500 e desligar o rádio. Os motores devem cair para o valor de failsafe, o LED deve acender e, depois de 3 s, os motores devem parar.

## 5. Impacto no tempo do loop

O loop precisa terminar em menos de 4000 µs (se passar, o LED acende). As mudanças adicionam pouco processamento:

- `check_failsafe()`: 4 comparações de `unsigned long` por loop.
- Validação na ISR: 2 comparações por pulso.
- Seções com interrupções desligadas: alguns ciclos de clock cada.

Esse custo é muito menor que o das operações de ponto flutuante que já existem no loop (`sqrt`, `asin`, `sin`). O único caso que aumenta o tempo é uma falha de I2C, que pode demorar até o timeout de 2 ms. Mas nesse caso o sistema já está em estado de erro.
