# Elevador Inteligente de 4 Andares via Bluetooth (PIC16F1827)

Projeto Final da disciplina **Eletrônica Embarcada (FGA0096)** — Universidade de Brasília (UnB / FCTE).

* **Documentação Doxygen (HTML):** [`docs/html/index.html`](docs/html/index.html) *(abra localmente no navegador após clonar o repositório)*.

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

* **Configuração Global e Superloop:** `projeto_config.h` reúne as constantes do sistema, tipos de dados e a estrutura compartilhada `g_elevador`; `main.c` executa a inicialização dos periféricos e o superloop cooperativo.
* **Controle e Escalonamento:** `controle.h` e `controle.c` implementam a máquina de estados principal e o algoritmo SCAN para atendimento otimizado de até 5 chamadas simultâneas.
* **Acionamento e Sensores:** `movimentacao.h` e `movimentacao.c` gerenciam o ciclo útil do PWM (`CCP3`), o sentido de rotação (`Dir`), a contagem de pulsos do encoder via `TMR0` e as rotinas de interrupção dos sensores Hall `S1` a `S4`.
* **Comunicação e Interface:** `comunicacao_interface.h` e `comunicacao_interface.c` controlam a fila circular da EUSART (`HC-06`), o parser de comandos, o envio periódico da telemetria, a conversão ADC do `LM35` e a atualização da matriz `MAX7219` via SPI.
* **Drivers de Periféricos (MCC):** O diretório `mcc_generated_files/` contém os drivers de baixo nível configurados no MPLAB Code Configurator (`ADC`, `CMP1`, `CMP2`, `EUSART`, `PWM3`, `SPI1`, `TMR0`, `TMR1`, `TMR2` e `TMR4`).

---

## Protocolo de Comunicação Serial (UART / Bluetooth)

* **Configuração física:** `19200 bps`, 1 bit de início, 8 bits de dados, sem paridade, 1 bit de parada (`8N1`), codificação **ASCII**.
* **Terminador de linha:** Carriage Return (`<CR>` = `0x0D` = `'\r'`).

### Protocolo de Entrada de Dados (`App / PC -> Elevador`)

O sistema processa até **5 solicitações simultâneas**, utilizando o seguinte formato ASCII delimitado por `$` e `<CR>`:

```text
$OD<CR>
```

* `$`: Cabeçalho de início de quadro.
* `O`: Origem da chamada (`0`–`3`).
* `D`: Andar Destino (`0`–`3`).
* `<CR>`: Carriage Return (`0x0D` — fim de linha).

### Protocolo de Saída de Dados (`Elevador -> App / PC`)

O sistema envia pacotes de telemetria via UART a cada **300 ms** com baud rate de **19200 bps**, no seguinte formato CSV:

```text
$A,D,M,HHH,VV.V,TTT.T<CR>
```

* `$`: Cabeçalho de início de quadro.
* `A`: Andar Atual / último andar atingido (`0`–`3`).
* `D`: Andar Destino atual (`0`–`3`).
* `M`: Estado do Motor (`0` = Parado, `1` = Subindo, `2` = Descendo).
* `HHH`: Posição em `mm` (`000`–`180`, ex.: `035`).
* `VV.V`: Velocidade em `mm/s` (`00.0`–`51.1`, ex.: `20.3`).
* `TTT.T`: Temperatura da ponte H em `°C` (`000.0`–`099.9`, ex.: `035.1`).
* `<CR>`: Carriage Return (`0x0D` — fim de linha).

---

## Interface na Matriz de LEDs (MAX7219)

A comunicação ocorre via **SPI Modo 0 a 1 MHz**, com compensação de espelhamento horizontal na transmissão (`8 - col`):

* **Colunas 1 a 4:** Algarismo correspondente ao último andar atingido (`0` a `3`).
* **Colunas 6 a 8 (parte superior, bits `7..5`):** Indicador de estado/sentido do elevador:
  * **Seta para cima (`↑`):** Elevador subindo.
  * **Seta para baixo (`↓`):** Elevador descendo.
  * **Barra horizontal (`-`):** Elevador parado / aguardando embarque ou desembarque.
* **Coluna 8 (parte inferior, bits `3..0`):** Marcadores individuais dos andares pendentes que estão no percurso atual e ainda não foram atendidos.

---

## Máquina de Estados

O sistema opera com base em **5 estados** principais:

1. **`ESTADO_PARADO`:** Aguardando chamadas no andar 0 (posição de repouso) ou retornando ao andar 0 quando não há solicitações pendentes.
2. **`ESTADO_SUBINDO`:** Motor ativo em sentido ascendente (`Dir = 1`, PWM `40%`–`50%`), monitorando sensores Hall acima e posição do encoder.
3. **`ESTADO_DESCENDO`:** Motor ativo em sentido descendente (`Dir = 0`, PWM `40%`–`50%`), monitorando sensores Hall abaixo e posição do encoder.
4. **`ESTADO_ESPERA_PORTA`:** Temporização de **2 segundos** (`2000 ms`) com o motor parado ao atingir um destino para embarque/desembarque de passageiros.
5. **`ESTADO_REVERSAO`:** Tempo de segurança de **0,5 segundos** (`500 ms`) com o motor parado antes de inverter o sentido de rotação (`Dir`), protegendo o motor e as engrenagens.

---

## Fluxograma do Sistema

```mermaid
%%{init: {'theme': 'base', 'flowchart': {'curve': 'basis'}, 'themeVariables': {'primaryColor': '#1e293b', 'primaryTextColor': '#f8fafc', 'primaryBorderColor': '#475569', 'lineColor': '#64748b', 'secondaryColor': '#0f172a', 'tertiaryColor': '#f1f5f9'}}}%%
flowchart TD
    classDef inicio fill:#0f766e,stroke:#14b8a6,stroke-width:2px,color:#ffffff
    classDef comms fill:#1d4ed8,stroke:#60a5fa,stroke-width:2px,color:#ffffff
    classDef decisao fill:#334155,stroke:#94a3b8,stroke-width:1.5px,color:#f8fafc
    classDef estado fill:#7c3aed,stroke:#a78bfa,stroke-width:2px,color:#ffffff
    classDef acao fill:#1e293b,stroke:#38bdf8,stroke-width:1.5px,color:#f8fafc

    A(["Início: MCC, UART 19200 bps, SPI 1 MHz, ADC, CMP1/2, IOC e Timers"]):::inicio --> B["Calibrar referência inicial em S1 (Posição = 0 mm)"]:::inicio
    B --> C{"Chegou quadro OD + CR na UART/BT?"}:::decisao

    subgraph LOOP ["Ciclo de Aquisição e Telemetria"]
        direction TB
        C -->|Sim| D["Validar O e D em 0..3 e inserir na fila SCAN (até 5 solic.)"]:::comms
        C -->|Não| E["Atualizar encoder: posição (mm) e velocidade (mm/s)"]:::acao
        D --> E
        E --> F["Ler ADC 10 bits LM35: temperatura da ponte H"]:::acao
        F --> G{"Completou 300 ms?"}:::decisao
        G -->|Sim| H["Transmitir telemetria A,D,M,HHH,VV.V,TTT.T em ASCII 8N1"]:::comms
        G -->|Não| I["Atualizar matriz MAX7219 via SPI 1 MHz"]:::comms
        H --> I
    end

    I --> J{"Estado atual?"}:::decisao

    subgraph FSM ["Máquina de Estados do Elevador"]
        direction TB
        J -->|ESTADO_PARADO| K{"Há solicitações na fila?"}:::decisao
        K -->|Sim| L["Selecionar destino SCAN e Dir; PWM 40%-50%"]:::estado
        K -->|Não| M{"Posição acima do Andar 0?"}:::decisao
        M -->|Sim| N["Definir Dir = 0 e retornar ao Andar 0"]:::estado
        M -->|Não| O["Manter repouso no Andar 0"]:::acao

        J -->|ESTADO_SUBINDO / DESCENDO| P{"Atingiu destino ou sensor S1..S4?"}:::decisao
        P -->|Sim| Q["Parar motor, atualizar andar e iniciar espera de 2 s"]:::estado

        J -->|ESTADO_ESPERA_PORTA| R{"Passaram 2000 ms?"}:::decisao
        R -->|Sim| S{"Próxima chamada inverte Dir?"}:::decisao
        S -->|Sim| T["Entrar em ESTADO_REVERSAO (pausa 500 ms)"]:::estado

        J -->|ESTADO_REVERSAO| U{"Passaram 500 ms?"}:::decisao
        U -->|Sim| V["Atualizar Dir e retomar movimento"]:::estado
    end

    P -->|Não| C
    R -->|Não| C
    S -->|Não| C
    U -->|Não| C
    L --> C
    N --> C
    O --> C
    Q --> C
    V --> C
```

---

## Estrutura do Repositório

```text
elevador-bluetooth-ee/
├── .gitignore
├── Doxyfile                            # Configuração de geração da documentação HTML (Doxygen)
├── README.md                           # Documentação geral, fluxograma Mermaid e página inicial do Doxygen
├── docs/html/                          # Documentação HTML gerada pelo Doxygen (abrir index.html)
└── elevador_grupo1.X/
    ├── Makefile
    ├── elevador_grupo1.mc3             # Configuração do MPLAB Code Configurator (MCC)
    ├── projeto_config.h                # Definições globais, constantes, tipos e interface compartilhada
    ├── main.c                          # Inicialização do sistema e superloop cooperativo
    ├── controle.h                      # Interface pública da máquina de estados e escalonador SCAN
    ├── controle.c                      # Implementação da máquina de estados e otimização de percurso
    ├── movimentacao.h                  # Interface pública do motor (PWM/Dir), encoder e sensores Hall
    ├── movimentacao.c                  # Controle de PWM, leitura de encoder (TMR0) e ISRs de S1..S4
    ├── comunicacao_interface.h         # Interface pública de UART (HC-06), ADC (LM35) e SPI (MAX7219)
    ├── comunicacao_interface.c         # Fila circular UART, parser $OD\r, telemetria, ADC e matriz LED
    ├── mcc_generated_files/            # Drivers periféricos gerados pelo MCC (ADC, CMP1/2, EUSART, PWM3, SPI1, TMR0/1/2/4)
    └── nbproject/                      # Arquivos de configuração do projeto MPLAB X IDE
```

---

## Como Compilar, Simular e Gerar Documentação

### 1. Compilação e Simulação no MPLAB X IDE
1. Abra o projeto `elevador_grupo1.X` no **MPLAB X IDE** (compilador **XC8**).
2. Configure **Simulator** nas propriedades do projeto e utilize a aba **Stimulus** junto com **Variables / Watches** para validar:
   * **Recepção UART (`$OD\r`):** inserção de bytes na fila circular `rxFila` (`0x24`, `'0'..'3'`, `'0'..'3'`, `0x0D`) e validação de `SERIAL_ProcessarRecepcao()`.
   * **Temperatura (`AN2`):** aplicação de tensão em `mV` no pino `AN2` (`10 mV/°C`) e verificação de `g_elevador.temperaturaDeciC`.
   * **Telemetria (`300 ms`):** ativação de `g_flagTelemetria300ms` e inspeção da saída formatada em `TXREG`.
   * **Sensores e Encoder:** pulsos em `RA4` (`T0CKI`) e bordas nos sensores `S1` (`RB0`), `S2` (`RB3`), `S3` (`RA0`) e `S4` (`RA1`).

### 2. Conexão Bluetooth e Aplicativo Supervisor
1. Pareie o dispositivo **Elevador** (MAC `00:22:09:01:A6:3D`, senha `1234`) no celular ou computador (apenas um cliente conectado por vez).
2. No aplicativo **Serial Bluetooth Terminal** (Android) ou **HTerm** (PC), configure a porta a `19200 bps` (`8N1`) e o terminador de linha (`Newline` / `Send on enter`) como **`CR`**.
3. Opcionalmente, utilize o software supervisor para computador disponível em [`UnB-Embedded-Lab/elevator1x4`](https://github.com/UnB-Embedded-Lab/elevator1x4) para envio de comandos e visualização gráfica em tempo real de posição, velocidade e temperatura.

### 3. Depuração em Bancada com Analisadores Lógicos (Saleae Logic 2)
Ao testar na maquete física com o **MPLAB Snap** e os dois analisadores lógicos conectados, carregue os respectivos *presets* no software **Logic 2**:
* **Analisador de Comunicação** (Série `A448875BC25A7C58`, sinais `Tx, Rx, CS, SCK, SDO`): carregar o preset **`EE_PF_Elevador_Com`**.
* **Analisador de Movimentação** (Série `A12C9BA34F81F038`, sinais `PWM, Dir, Enc, S1, S2, S3, S4`): carregar o preset **`EE_PF_Elevador_Mov`**.

### 4. Geração da Documentação HTML (Doxygen)
Na raiz do repositório (`elevador-bluetooth-ee/`), execute:

```bash
doxygen Doxyfile
```

Os arquivos HTML serão gerados em `docs/html/index.html`.
