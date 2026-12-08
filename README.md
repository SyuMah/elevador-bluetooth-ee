# Elevador Inteligente de 4 Andares via Bluetooth (PIC16F1827)

Projeto Final da disciplina **Eletrônica Embarcada (FGA0096)** — Universidade de Brasília (UnB / FGA).

## Integrantes

| Integrante | Matrícula | Módulo / Responsabilidade |
| :--- | :---: | :--- |
| **Nome do Integrante 1** | `XX/XXXXXXX` | Módulo de Controle, Máquina de Estados e Algoritmo SCAN (`controle.c/.h`) |
| **Nome do Integrante 2** | `XX/XXXXXXX` | Módulo de Acionamento (PWM/Dir), Sensores Hall (`S1`–`S4`) e Encoder (`movimentacao.c/.h`) |
| Gabriel Vitor Alves de Araujo | `202063248` | Comunicação Bluetooth (`HC-06`), ADC (`LM35`), Matriz (`MAX7219`) e Documentação (`comunicacao_interface.c/.h`) |

---

## Pinagem do Hardware (PIC16F1827)

Mapeamento dos pinos do microcontrolador **PIC16F1827** conforme configurado no MCC (`parte_b.mc3` / `pin_manager.h`):

| Pino | Porta | Periférico / Função | Componente Conectado | Descrição |
| :---: | :---: | :--- | :--- | :--- |
| **1** | `RA2` | `AN2` (ADC 10 bits) | Sensor **LM35** | Leitura analógica de temperatura da ponte H ($10\text{ mV}/^\circ\text{C}$) |
| **2** | `RA3` | `C1IN+` / `C2IN+` | Sensores Hall **S3 / S4** | Entrada analógica dos comparadores (`CMP1` / `CMP2`) para andares superiores |
| **3** | `RA4` | Saída Digital (`Dir`) | Ponte H **TB6612FNG** | Sentido de rotação do motor (`1` = subindo, `0` = descendo) |
| **4** | `RA5` | `MCLR` / `VPP` | Circuito de Reset / PICkit | Reset mestre e gravação ICSP |
| **5** | `VSS` | Alimentação | GND | Referência de terra ($0\text{ V}$) |
| **6** | `RB0` | Entrada Digital (`IOC`) | **Encoder Óptico** | Contagem de pulsos de deslocamento ($215\text{ pulsos} / 180\text{ mm}$) |
| **7** | `RB1` | Saída Digital (`CS/LOAD`) | Controlador **MAX7219** | Seleção de chip (*Chip Select* / *Load*) da matriz de LEDs 8x8 |
| **8** | `RB2` | `RX` (`EUSART`) | Módulo Bluetooth **HC-06** | Recepção serial UART (`19200 bps`, 8N1) |
| **9** | `RB3` | `CCP3` (`PWM3`) | Ponte H **TB6612FNG** | Sinal PWM de velocidade do motor ($40\%$ a $50\%$ de ciclo útil) |
| **10** | `RB4` | `SDI1` (`SPI1`) | — | Entrada de dados SPI (não utilizada pelo MAX7219) |
| **11** | `RB5` | `TX` (`EUSART`) | Módulo Bluetooth **HC-06** | Transmissão de telemetria UART (`19200 bps`, 8N1) |
| **12** | `RB6` | `SCK1` (`SPI1`) / `PGC` | Controlador **MAX7219** | Clock do barramento SPI Modo 0 ($1\text{ MHz}$) e ICSP |
| **13** | `RB7` | `SDO1` (`SPI1`) / `PGD` | Controlador **MAX7219** | Envio serial de dados (`DIN`) para a matriz 8x8 e ICSP |
| **14** | `VDD` | Alimentação | $+5\text{ V}$ | Tensão de alimentação do sistema ($V_{\text{DD}} = V_{\text{REF}} = 5{,}0\text{ V}$) |
| **15** | `RA6` | Entrada Digital (`IOC`) | Sensor Hall **S1** (Andar 0) | Fim de curso inferior e referência de calibração ($0\text{ mm}$) |
| **16** | `RA7` | Entrada Digital (`IOC`) | Sensor Hall **S2** (Andar 1) | Detecção de passagem/parada no 1º andar |
| **17** | `RA0` | `C1IN0-` | Divisor / Sensor Hall **S3** | Referência/entrada negativa do comparador `CMP1` (Andar 2) |
| **18** | `RA1` | `C2IN1-` | Divisor / Sensor Hall **S4** | Referência/entrada negativa do comparador `CMP2` (Andar 3 / Topo) |

> **Nota:** Caso algum pino auxiliar de `IOC` ou comparador tenha sido ajustado na montagem física final, confira a correspondência exata em `parte_b.X/mcc_generated_files/pin_manager.h`.

---

## Arquitetura Modular e Responsabilidades

* **`controle.c` / `controle.h`** — Máquina de estados do elevador, fila de solicitações e algoritmo SCAN.
* **`movimentacao.c` / `movimentacao.h`** — Acionamento da ponte H (`PWM3` / `Dir`), leitura do encoder óptico e sensores de efeito Hall (`S1`–`S4` via IOC e comparadores `CMP1`/`CMP2`).
* **`comunicacao_interface.c` / `comunicacao_interface.h`** — Comunicação Bluetooth (`EUSART` / `HC-06`), leitura de temperatura (`ADC` / `LM35` em `AN2`) e controle da matriz de LEDs 8x8 (`SPI1` / `MAX7219`).
* **`projeto_config.h`** — Tipos compartilhados, estrutura global de estado (`g_elevador`), flags de temporização e constantes do projeto.
* **`main.c`** — Inicialização dos periféricos (`SYSTEM_Initialize()`) e superloop cooperativo.

---

## Visão Geral do Sistema

Sistema embarcado baseado no microcontrolador **PIC16F1827** para controle e telemetria de uma maquete de elevador de 4 andares (`0` a `3`):

* **Acionamento:** Ponte H `TB6612FNG` com PWM de 10 bits (`PWM3` + `TMR2`, 40% a 50% de ciclo útil), sinal digital `Dir` (`1` = subindo, `0` = descendo) e proteção de fim de curso em `S1` e `S4`.
* **Sensores de Andar:** 4 sensores de efeito Hall `A3144` (`S1` e `S2` por interrupção IOC individual; `S3` e `S4` por interrupção dos comparadores analógicos `CMP1` e `CMP2` com referência `FVR`).
* **Posição e Velocidade:** Encoder óptico (`215` pulsos no percurso útil de `180 mm`, zerado em `S1`) para cálculo de altura (`mm`) e velocidade (`mm/s`).
* **Temperatura:** Sensor `LM35` ($10\text{ mV}/^\circ\text{C}$) lido via ADC de 10 bits no canal `AN2` (`RA2`) usando aritmética inteira `(ADC * 39) >> 3` para monitorar a ponte H.
* **Indicação Visual:** Matriz de LEDs 8x8 controlada pelo `MAX7219` via `SPI1` (Modo 0 a $1\text{ MHz}$), exibindo o último andar atingido (colunas 1–4), sentido de deslocamento ou repouso (colunas 6–8) e andares pendentes na fila (base da coluna 8), com correção de espelhamento físico (`8 - col`).
* **Comunicação Bluetooth:** Módulo `HC-06` via `EUSART` em `19200 bps` (8N1), protocolo ASCII:
  * **Recepção (`App -> Elevador`):** `$OD\r` (onde `O` e `D` $\in \{0..3\}$ e `O != D`), drenado a cada $1\text{ ms}$ pela ISR do `TMR1` para uma fila circular SPSC de 32 bytes (`rxFila`).
  * **Transmissão (`Elevador -> App`, a cada $300\text{ ms}$):** `$A,D,M,HHH,VV.V,TTT.T\r` (22 bytes formatados sem `stdio`).

---

## Estrutura de Pastas e Arquivos

```text
elevador-bluetooth-ee-parte-b/
├── .gitignore
├── README.md
└── parte_b.X/
    ├── Makefile                    # Regras de compilação geradas pelo MPLAB X
    ├── parte_b.mc3                 # Configuração do MPLAB Code Configurator (MCC)
    ├── main.c                      # Inicialização do sistema e superloop cooperativo
    ├── projeto_config.h            # Estruturas globais (g_elevador), flags e protótipos
    ├── controle.c                  # Máquina de estados, fila de solicitações e algoritmo SCAN
    ├── controle.h                  # Interface pública do módulo de controle
    ├── movimentacao.c              # Controle PWM/Dir, encoder e sensores Hall S1..S4
    ├── movimentacao.h              # Interface pública do módulo de movimentação
    ├── comunicacao_interface.c     # EUSART (HC-06), ADC (LM35) e matriz 8x8 SPI (MAX7219)
    ├── comunicacao_interface.h     # Interface pública do módulo de comunicação e display
    ├── mcc_generated_files/        # Drivers MCC (adc, cmp1, cmp2, eusart, fvr, pwm3, spi1, tmr0/1/2/4)
    └── nbproject/                  # Metadados e configurações do projeto MPLAB X IDE
```


---

## Fluxo de Trabalho no Git

1. **Arquivos compartilhados:** `projeto_config.h`, `main.c` e `mcc_generated_files/` são mantidos sincronizados entre os integrantes.
2. **Branches por módulo:** cada integrante desenvolve na sua branch (`feat/controle-scan`, `feat/motor-sensores`, `feat/comunicacao-display`) editando prioritariamente seu próprio par `.c`/`.h`.
3. **Integração:** validar a compilação limpa no `parte_b.X` antes de abrir *Pull Request* para a `main`.

---

## Fluxograma do Sistema

```mermaid
flowchart TD
    A([Início: SYSTEM_Initialize - EUSART 19200, SPI1 1 MHz, ADC, CMP1/2, IOC e Timers]) --> B[Calibrar referência inicial em S1 / Posição = 0 mm]
    B --> C{Chegou quadro $OD\r na UART/BT?}
    C -- Sim --> D[Validar O e D em 0..3 e inserir na fila SCAN]
    C -- Não --> E[Atualizar encoder: posição mm e velocidade mm/s]
    D --> E
    E --> F[Ler ADC 10 bits LM35 em AN2: temperatura da ponte H]
    F --> G{Completou 300 ms?}
    G -- Sim --> H[Transmitir $A,D,M,HHH,VV.V,TTT.T\r em ASCII 8N1]
    G -- Não --> I[Atualizar matriz MAX7219 via SPI1 1 MHz]
    H --> I
    I --> J{Estado atual?}

    J -- ESTADO_PARADO --> K{Há solicitações na fila?}
    K -- Sim --> L[Selecionar próximo destino SCAN e Dir; aplicar PWM 40%-50%]
    K -- Não --> M{Posição > Andar 0?}
    M -- Sim --> N[Definir Dir=0 e retornar ao Andar 0]
    M -- Não --> O[Manter repouso no Andar 0]

    J -- ESTADO_SUBINDO / DESCENDO --> P{Atingiu destino ou sensor S1..S4?}
    P -- Sim --> Q[Parar motor, atualizar último andar e iniciar espera de 2 s]
    P -- Não --> C

    J -- ESTADO_ESPERA_PORTA --> R{Passaram 2000 ms?}
    R -- Sim --> S{Próxima solicitação exige inverter Dir?}
    S -- Sim --> T[Entrar em ESTADO_REVERSAO pausa 500 ms]
    S -- Não --> C
    R -- Não --> C

    J -- ESTADO_REVERSAO --> U{Passaram 500 ms?}
    U -- Sim --> V[Atualizar Dir e retomar movimento]
    U -- Não --> C

    L --> C
    N --> C
    O --> C
    Q --> C
    V --> C
```
