# Elevador Inteligente de 4 Andares via Bluetooth (PIC16F1827)

Projeto Final da disciplina **Eletrônica Embarcada (FGA0096)** — Universidade de Brasília (UnB / FCTE).

## Integrantes

| Integrante | Matrícula | Módulo / Responsabilidade |
| :--- | :---: | :--- |
| Luíza Mandali de Figueiredo Marques | `222015177` | Módulo de Controle, Máquina de Estados e Algoritmo SCAN (`controle.c` / `controle.h`) |
| Vitor Teixeira Reis | `222022028` | Módulo de Acionamento (PWM/Dir), Sensores Hall (`S1`–`S4`) e Encoder (`movimentacao.c` / `movimentacao.h`) |
| Gabriel Vitor Alves de Araujo | `202063248` | Comunicação Bluetooth (`HC-06`), ADC (`LM35`), Matriz (`MAX7219`) e Documentação (`comunicacao_interface.c` / `comunicacao_interface.h`) |

---

## Visão Geral do Sistema

Sistema embarcado baseado no microcontrolador **PIC16F1827** (`5 V`) para controle e telemetria de uma maquete de elevador de 4 andares (indexados internamente de `0` a `3`, correspondendo aos sensores `S1` a `S4` da maquete):

* **Acionamento e Proteção:** Ponte H **TB6612FNG** controlada por PWM de 10 bits (`40%` a `50%` de ciclo útil; deslocamento completo de 0 a 3 em ~`9 s` a `40%`) e sinal digital `Dir` (`1` = subindo, `0` = descendo). Conta ainda com proteção física de fim de curso nos sensores inferior (`S1`) e superior (`S4`) atuando sobre a ponte H (`D1`/`D2`/`Q1`) conforme o estado de `Dir`.
* **Sensores de Andar:** 4 sensores magnéticos de efeito Hall **A3144** em coletor aberto (`S1` e `S2` atendidos por interrupção *Interrupt-on-Change* individual sem *Single ISR per interrupt*; `S3` e `S4` atendidos por interrupção dos comparadores analógicos `CMP1`/`CMP2` com referência interna `FVR`).
* **Posição e Velocidade:** Encoder óptico acoplado ao eixo da engrenagem do motor (`215` pulsos no percurso útil de `180 mm`, zerado no sensor inferior `S1`) lido pelo contador `TMR0` (`T0CKI`) para cálculo de altura (`mm`) e velocidade (`mm/s`).
* **Monitoramento Térmico:** Sensor analógico **LM35** (`10 mV/°C`) posicionado sob a ponte H, lido pelo conversor ADC de 10 bits (`AN2`) sem aritmética de ponto flutuante (`(ADC * 39) >> 3`).
* **Indicação Visual:** Matriz de LEDs 8x8 controlada pelo CI **MAX7219** via SPI Modo 0 a `1 MHz`, exibindo o último andar atingido, o sentido de deslocamento (seta para cima/baixo ou barra de repouso) e os andares pendentes no percurso.
* **Comunicação Bluetooth:** Módulo **HC-06** operando via EUSART em `19200 bps` (`8N1`), recebendo solicitações `$OD<CR>` (até 5 chamadas simultâneas otimizadas pelo algoritmo SCAN sem inversão de origem/destino) e transmitindo telemetria periódica `$A,D,M,HHH,VV.V,TTT.T<CR>` a cada `300 ms`.

---

## Hardware Utilizado

* Módulo Bluetooth **HC-06**
* Microcontrolador **PIC16F1827 (`5 V`)**
* **Motor CC** com caixa de redução/engrenagem (`3–6 V`)
* **Ponte H TB6612FNG**
* **Sensores de Efeito Hall A3144** (`S1` a `S4`)
* **Encoder óptico + disco** perfurado
* **Matriz de LEDs 8x8 com MAX7219**
* **Sensor de temperatura LM35**

---

## Pinagem do PIC16F1827

| Pino PIC | Função | Periférico / Firmware | Descrição |
| :--- | :--- | :--- | :--- |
| **RA0** | Entrada | `CMP1` (`C1IN0-`) | Sensor 3º Andar (`S3`) — Interrupção de comparador |
| **RA1** | Entrada | `CMP2` (`C2IN1-`) | Sensor 4º Andar (`S4`) — Interrupção de comparador / Fim de curso superior |
| **RA2** | Entrada | `ADC` (`AN2`) | Sensor de temperatura `LM35` (`0–100 °C`, `10 mV/°C`) |
| **RA3** | Saída | `CCP3 / PWM3` | Sinal PWM de velocidade para a Ponte H `TB6612FNG` |
| **RA4** | Entrada | `T0CKI` (`TMR0`) | Entrada de pulsos do `Encoder` óptico |
| **RA5** | Entrada | `MCLR` | Pino de Reset / `MCLR` |
| **RA6** | Saída | `SDO1` | Dados seriais (`DIN`) para a matriz de LEDs `MAX7219` |
| **RA7** | Saída | GPIO Digital | Sinal `DIR` da Ponte H (`1` = Subindo, `0` = Descendo) |
| **RB0** | Entrada | `IOC` (`IOCBF0`) | Sensor 1º Andar (`S1` / Térreo) — Referência `0 mm` e fim de curso inferior |
| **RB1** | Saída | GPIO Digital (`IO_RB1`) | Chip Select / `LOAD` (`CS`) da matriz de LEDs `MAX7219` |
| **RB2** | Entrada | `EUSART RX` | Recepção serial (`Rx`) vinda do `TX` do módulo Bluetooth `HC-06` |
| **RB3** | Entrada | `IOC` (`IOCBF3`) | Sensor 2º Andar (`S2`) — Interrupção individual por mudança de estado |
| **RB4** | Saída | `SCK1` (SPI Modo 0, `1 MHz`) | Clock serial (`SCK`) para a matriz de LEDs `MAX7219` |
| **RB5** | Saída | `EUSART TX` | Transmissão serial (`Tx`) para o `RX` do módulo Bluetooth `HC-06` |
| **RB6** | Entrada | `ICSPCLK` (`PGC`) | Clock de programação e depuração (`MPLAB Snap`) |
| **RB7** | Entrada/Saída | `ICSPDAT` (`PGD`) | Dados de programação e depuração (`MPLAB Snap`) |

---

## Arquitetura do Firmware (Módulos)

O código-fonte está organizado em módulos funcionais desacoplados sobre a camada de abstração de hardware gerada pelo MCC:

* **Configuração Global e Superloop:** projeto_config.h reúne as constantes do sistema, tipos de dados e a estrutura compartilhada `g_elevador`; main.c executa a inicialização dos periféricos e o superloop cooperativo.
* **Controle e Escalonamento:** controle.h e controle.c implementam a máquina de estados principal e o algoritmo SCAN para atendimento otimizado de até 5 chamadas simultâneas.
* **Acionamento e Sensores:** movimentacao.h e movimentacao.c gerenciam o ciclo útil do PWM (`CCP3`), o sentido de rotação (`Dir`), a contagem de pulsos do encoder via `TMR0` e as rotinas de interrupção dos sensores Hall `S1` a `S4`.
* **Comunicação e Interface:** comunicacao_interface.h e comunicacao_interface.c controlam a fila circular da EUSART (`HC-06`), o parser de comandos, o envio periódico da telemetria, a conversão ADC do `LM35` e a atualização da matriz `MAX7219` via SPI.
* **Drivers de Periféricos (MCC):** O diretório `mcc_generated_files/` contém os drivers de baixo nível configurados no MPLAB Code Configurator (`ADC`, `CMP1`, `CMP2`, `EUSART`, `PWM3`, `SPI1`, `TMR0`, `TMR1`, `TMR2` e `TMR4`).

---

## Protocolo de Comunicação Serial (UART / Bluetooth)

* **Configuração física:** `19200 bps`, 1 bit de início, 8 bits de dados, sem paridade, 1 bit de parada (`8N1`), codificação **ASCII**.
* **Terminador de linha:** Carriage Return (`<CR>` = `0x0D` = `'\r'`).

### Protocolo de Entrada de Dados (`App / PC -> Elevador`)

O sistema processa até **5 solicitações simultâneas**, utilizando o seguinte formato ASCII delimitado por `$` e `<CR>`:

```text
$OD<CR>
