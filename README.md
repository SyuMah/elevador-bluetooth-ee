# Elevador Inteligente de 4 Andares via Bluetooth (PIC16F1827)

Projeto Final (Parte B) da disciplina **Eletrônica Embarcada (FGA0096)** — Universidade de Brasília (UnB / FGA).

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
* **Temperatura:** Sensor `LM35` (`10 mV/°C`) lido via ADC de 10 bits no canal `AN2` (`RA2`) usando aritmética inteira `(ADC * 39) >> 3` para monitorar a ponte H.
* **Indicação Visual:** Matriz de LEDs 8x8 controlada pelo `MAX7219` via `SPI1` (Modo 0 a `1 MHz`), exibindo o último andar atingido (colunas 1–4), sentido de deslocamento ou repouso (colunas 6–8) e andares pendentes na fila (base da coluna 8), com correção de espelhamento físico (`8 - col`).
* **Comunicação Bluetooth:** Módulo `HC-06` via `EUSART` em `19200 bps` (8N1), protocolo ASCII:
  * **Recepção (`App -> Elevador`):** `$OD\r` (onde `O` e `D` $\in \{0..3\}$ e `O != D`), drenado a cada `1 ms` pela ISR do `TMR1` para uma fila circular SPSC de 32 bytes (`rxFila`).
  * **Transmissão (`Elevador -> App`, a cada `300 ms`):** `$A,D,M,HHH,VV.V,TTT.T\r` (22 bytes formatados sem `stdio`).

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

## Como Abrir, Compilar e Simular (MPLAB X IDE)

1. Abra o **MPLAB X IDE** e selecione **File -> Open Project...**.
2. Navegue até a pasta `elevador-bluetooth-ee-parte-b/parte_b.X` e abra o projeto `parte_b.X`.
3. Para compilar com o **XC8**, execute **Clean and Build Main Project** (`Shift+F11`).
4. Para validar no **Simulator**:
   * **Recepção Serial (`$OD\r`):** injete bytes ASCII (`0x24`, `'0'..'3'`, `'0'..'3'`, `0x0D`) via `RCREG` / `rxFila` para validar a sincronização do parser e o enfileiramento em `CONTROLE_AdicionarSolicitacao()`.
   * **Temperatura (`AN2`):** aplique tensão em milivolts no pino `AN2` na aba **Stimulus** (ex.: `250 mV` $\approx 25{,}0\,^\circ\text{C}$) e acompanhe `g_elevador.temperaturaDeciC` (saturado em `999` / `99,9 °C`).
   * **Telemetria (`300 ms`):** observe o quadro `$A,D,M,HHH,VV.V,TTT.T\r` transmitido pela `EUSART` (`TXREG`).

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

