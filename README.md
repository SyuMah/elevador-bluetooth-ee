# Elevador Inteligente de 4 Andares via Bluetooth (PIC16F1827)

Projeto Final da disciplina **Eletrônica Embarcada (FGA0096)** — Universidade de Brasília (UnB / FGA).

## Integrantes

| Integrante | Matrícula | Módulo / Responsabilidade |
| :--- | :---: | :--- |
| **Nome do Integrante 1** | `XX/XXXXXXX` | Módulo de Controle, Máquina de Estados e Algoritmo SCAN (`controle.c/.h`) |
| **Nome do Integrante 2** | `XX/XXXXXXX` | Módulo de Acionamento (PWM/Dir), Sensores Hall (`S1`–`S4`) e Encoder (`movimentacao.c/.h`) |
| Gabriel Vitor Alves de Araujo | `202063248` | Comunicação Bluetooth (`HC-06`), ADC (`LM35`), Matriz (`MAX7219`) e Documentação (`comunicacao_interface.c/.h`) |


## Hardware Utilizado

* Bluetooth HC-06
* PIC16F1827 ($5\text{ V}$)
* Motor CC com engrenagem
* Ponte H TB6612FNG
* Sensores de Efeito Hall A3144
* Encoder óptico + disco
* Matriz de LEDs 8x8 com MAX7219
* Sensor LM35

## Pinagem do Hardware (PIC16F1827)

Mapeamento exato dos pinos do microcontrolador **PIC16F1827** configurado no projeto (`elevador_grupo1.mc3` / `pin_manager.h`):

| Pino PIC | Função | Descrição | Periférico / Detalhe no Firmware | 
| ----- | ----- | ----- | ----- | 
| **RA0** | Entrada | Sensor 3º Andar (`S3`) | Comparador analógico `CMP1` (`C1IN0-` vs `FVR` $2{,}048\text{ V}$) | 
| **RA1** | Entrada | Sensor 4º Andar (`S4`) | Comparador analógico `CMP2` (`C2IN1-` vs `FVR` $2{,}048\text{ V}$) | 
| **RA2** | Entrada | `ADC` | Canal analógico `AN2` — leitura do sensor `LM35` ($10\text{ mV}/^\circ\text{C}$) | 
| **RA3** | Saída | `PWM` | `CCP3` (`PWM3` + `TMR2`) — controle de velocidade da ponte H `TB6612FNG` | 
| **RA4** | Entrada | `Encoder` | `T0CKI` (`TMR0`) — contagem de pulsos ópticos ($215\text{ pulsos} / 180\text{ mm}$) | 
| **RA5** | Entrada | `MCLR` | Pino de reset mestre (`MCLR`) / gravação ICSP | 
| **RA6** | Saída | `SDO` | `SDO1` remapeado (`APFCON0`) — saída de dados SPI (`DIN`) para o `MAX7219` | 
| **RA7** | Saída | `DIR` | Saída digital de direção da ponte H (`1` = subindo, `0` = descendo) | 
| **RB0** | Entrada | Sensor 1º Andar (`S1`) | Interrupção `IOC` (`IOCBF0`) — térreo ($0\text{ mm}$) e fim de curso inferior | 
| **RB1** | Saída | `CS` | Saída digital `IO_RB1` — *Chip Select / Load* do `MAX7219` | 
| **RB2** | Entrada | `Rx` | `EUSART RX` remapeado (`APFCON0`) — recepção serial do módulo `HC-06` | 
| **RB3** | Entrada | Sensor 2º Andar (`S2`) | Interrupção `IOC` (`IOCBF3`) — detecção do 2º andar | 
| **RB4** | Saída | `SCK` | `SCK1` (`SPI1` Modo 0 a $1\text{ MHz}$) — clock SPI para o `MAX7219` | 
| **RB5** | Saída | `Tx` | `EUSART TX` remapeado (`APFCON0`) — transmissão de telemetria ao `HC-06` | 
| **RB6** | Entrada | `CSPCLK` | Clock de gravação e depuração `ICSPCLK` (`PGC`) | 
| **RB7** | Entrada/Saída | `ICSDAT` | Dados de gravação e depuração `ICSPDAT` (`PGD`) | 

## Protocolo de Entrada de Dados

O sistema processa até 5 solicitações simultâneas, utilizando o seguinte formato ASCII (drenado a cada $1\text{ ms}$ pela ISR do `TMR1` para uma fila circular SPSC de 32 bytes):

```text
$OD<CR>
```

* **`$`**: Cabeçalho (início de quadro).
* **`O`**: Origem do elevador (`0`–`3`).
* **`D`**: Andar Destino (`0`–`3`, com `O != D`).
* **`<CR>`**: *Carriage Return* (`\r`, fim de linha).

## Protocolo de Saída de Dados

O sistema envia pacotes periódicos de telemetria a cada $300\text{ ms}$ via UART (`19200 bps`, `8N1`), no seguinte formato CSV:

```text
$A,D,M,HHH,VV.V,TTT.T<CR>
```

* **`$`**: Cabeçalho (início de quadro).
* **`A`**: Andar Atual (`0`–`3`).
* **`D`**: Andar Destino (`0`–`3`).
* **`M`**: Estado do Motor (`0` = Parado, `1` = Subindo, `2` = Descendo).
* **`HHH`**: Posição em $\text{mm}$ (ex.: `180`).
* **`VV.V`**: Velocidade em $\text{mm/s}$ (ex.: `12.5`).
* **`TTT.T`**: Temperatura em $^\circ\text{C}$ (ex.: `045.0`, saturada em `99.9`).
* **`<CR>`**: *Carriage Return* (`\r`, fim de linha).

## Interface na Matriz de LEDs (MAX7219)

Comunicação via `SPI1` (Modo 0 a $1\text{ MHz}$), com inversão de endereçamento (`8 - col`) para compensar o espelhamento físico da placa:

* **Colunas 1 a 4 (índices `0..3` no firmware / colunas `5..8` físicas após espelhamento):** Algarismo do último andar atingido (`0` a `3`).
* **Colunas 6 a 8 (índices `5..7` no firmware / colunas `1..3` físicas após espelhamento):**
  * **Bits superiores:** Indicador de movimento — seta para cima ($\uparrow$) subindo, seta para baixo ($\downarrow$) descendo, ou traço horizontal (`-`) parado / em espera.
  * **Coluna 8 (bits `3..0`):** Andares pendentes presentes na fila de solicitações (`mascaraParadas`).

## Máquina de Estados

O sistema opera com base em 5 estados:

1. **`ESTADO_PARADO`**: Aguardando chamadas (ou retornando ao térreo / Andar 0 se ocioso).
2. **`ESTADO_SUBINDO`**: Motor ativo (`DIR = 1`), monitorando sensores acima e posição do encoder.
3. **`ESTADO_DESCENDO`**: Motor ativo (`DIR = 0`), monitorando sensores abaixo e posição do encoder.
4. **`ESTADO_ESPERA_PORTA`**: Temporização de $2\text{ s}$ ($2000\text{ ms}$) no andar atingido para embarque/desembarque.
5. **`ESTADO_REVERSAO`**: Tempo de segurança de $0{,}5\text{ s}$ ($500\text{ ms}$) com motor parado antes de inverter o sentido de rotação.

## Arquitetura Modular e Responsabilidades

* **`controle.c` / `controle.h`** — Máquina de estados do elevador, fila de solicitações e algoritmo SCAN.
* **`movimentacao.c` / `movimentacao.h`** — Acionamento da ponte H (`PWM3` / `Dir`), leitura do encoder óptico e sensores de efeito Hall (`S1`–`S4` via IOC e comparadores `CMP1`/`CMP2`).
* **`comunicacao_interface.c` / `comunicacao_interface.h`** — Comunicação Bluetooth (`EUSART` / `HC-06`), leitura de temperatura (`ADC` / `LM35` em `AN2`) e controle da matriz de LEDs 8x8 (`SPI1` / `MAX7219`).
* **`projeto_config.h`** — Tipos compartilhados, estrutura global de estado (`g_elevador`), flags de temporização e constantes do projeto.
* **`main.c`** — Inicialização dos periféricos (`SYSTEM_Initialize()`) e superloop cooperativo.

## Estrutura de Pastas e Arquivos

```text
elevador-bluetooth-ee-parte-b/
├── .gitignore
├── README.md
└── elevador_grupo1.X/
    ├── Makefile                    # Regras de compilação geradas pelo MPLAB X
    ├── elevador_grupo1.mc3                 # Configuração do MPLAB Code Configurator (MCC)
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


## Fluxo de Trabalho no Git

1. **Arquivos compartilhados:** `projeto_config.h`, `main.c` e `mcc_generated_files/` são mantidos sincronizados entre os integrantes.
2. **Branches por módulo:** cada integrante desenvolve na sua branch (`feat/controle-scan`, `feat/motor-sensores`, `feat/comunicacao-display`) editando prioritariamente seu próprio par `.c`/`.h`.
3. **Integração:** validar a compilação limpa no `elevador_grupo1.X` antes de abrir *Pull Request* para a `main`.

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
