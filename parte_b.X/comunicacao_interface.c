/**
 * @file comunicacao_interface.c
 * @brief Implementação da comunicação Bluetooth via EUSART (HC-06), aquisição analógica
 *        de temperatura via ADC (LM35 em RA2/AN2) e controle da matriz de LEDs 8x8 via SPI (MAX7219).
 * @details Decisões de arquitetura e implementação:
 *          - **Desacoplamento da recepção UART:** o hardware EUSART do PIC16F1827 possui
 *            FIFO de recepção de apenas 2 bytes (@c RCREG). Para evitar perda de bytes
 *            (*overrun*) enquanto o loop principal executa SPI ou ADC, a ISR de 1 ms
 *            (TMR1) drena continuamente o @c RCREG para uma fila circular de 32 bytes
 *            (produtor único na ISR, consumidor único no loop principal);
 *          - **Formatação sem stdio:** a montagem do quadro de telemetria dispensa @c printf()
 *            e @c sprintf(), utilizando conversão decimal inteira dedicada para economizar
 *            memória Flash, RAM e níveis da pilha de hardware;
 *          - **Aritmética inteira no ADC:** a conversão do LM35 (10 mV/°C com Vref = 5,0 V)
 *            usa a aproximação racional 39/8 (erro de 0,16%), operando inteiramente em
 *            16 bits sem ponto flutuante;
 *          - **Mapeamento espelhado da matriz:** a transmissão SPI para o MAX7219 inverte
 *            a ordem dos dígitos (<tt>8 - col</tt>) para compensar a orientação física da placa.
 */

#include "comunicacao_interface.h"
#include "projeto_config.h"
#include "mcc_generated_files/mcc.h"
#include "mcc_generated_files/spi1.h"

/* ============================================================================
 * CONSTANTES PRIVADAS E REGISTRADORES DO MAX7219
 * ============================================================================ */

#define MAX7219_REG_NOOP        0x00U   /**< Operação nula (cascateamento). */
#define MAX7219_REG_DECODE_MODE 0x09U   /**< Modo de decodificação (0x00 = matriz sem decodificação BCD). */
#define MAX7219_REG_INTENSITY   0x0AU   /**< Brilho PWM dos LEDs (0x00..0x0F). */
#define MAX7219_REG_SCAN_LIMIT  0x0BU   /**< Número de colunas varridas (0x07 = 8 colunas). */
#define MAX7219_REG_SHUTDOWN    0x0CU   /**< Modo de operação (0x01 = operação normal, 0x00 = shutdown). */
#define MAX7219_REG_DISPLAYTEST 0x0FU   /**< Teste de segmentos (0x00 = desativado). */

/* ============================================================================
 * BUFFERS DE COMUNICACAO E TABELA GRAFICA (FLASH)
 * ============================================================================ */

static char    rxBuffer[6];             /**< Buffer do parser do quadro de comando "$OD\r" (acumula caracteres entre '$' e '\r'). */
static uint8_t rxIndice     = 0U;       /**< Posição de escrita atual em @c rxBuffer. */
static bool    quadroAberto = false;    /**< Indica se o delimitador inicial '$' já foi lido (@c true). */

#define RX_FILA_TAM 32U                 /**< Tamanho da fila circular SPSC de recepção UART (potência de 2). */
static volatile uint8_t rxFila[RX_FILA_TAM]; /**< Fila circular (ring buffer) SPSC para desacoplar a ISR de 1 ms do loop principal. */
static volatile uint8_t rxEntrada = 0U; /**< Índice de inserção na fila circular (produtor único: ISR do TMR1 em SERIAL_Tick1ms()). */
static uint8_t          rxSaida   = 0U; /**< Índice de leitura na fila circular (consumidor único: loop principal em SERIAL_ProcessarRecepcao()). */

/**
 * @brief Mapas de bits (colunas 1 a 4 da matriz) para os algarismos dos andares 0..3.
 * @details Guardados na memória Flash (@c const) para preservar a RAM do PIC16F1827.
 */
static const uint8_t FONTE_ANDAR[4][4] = {
    {0x3EU, 0x41U, 0x41U, 0x3EU},       /* Digito '0' - Andar 0 (Terreo)            */
    {0x00U, 0x21U, 0x7FU, 0x01U},       /* Digito '1' - Andar 1                     */
    {0x43U, 0x85U, 0x89U, 0x71U},       /* Digito '2' - Andar 2                     */
    {0x42U, 0x81U, 0x91U, 0x6EU}        /* Digito '3' - Andar 3 (Topo)              */
};

/* ============================================================================
 * FUNCOES AUXILIARES PRIVADAS (SPI E FORMATACAO SERIAL)
 * ============================================================================ */

/**
 * @brief Transfere 1 byte full-duplex pelo periférico MSSP1 (SPI Modo 0 a 1 MHz).
 * @param dado Byte a ser transmitido pelo barramento SPI.
 * @return Byte recebido simultaneamente durante a troca SPI.
 */
static uint8_t SPI_TransferirByte(uint8_t dado) {
    return SPI1_ExchangeByte(dado);
}

/**
 * @brief Envia um comando de 16 bits (endereço de registrador + dado) ao MAX7219.
 * @details Mantém CS/LOAD (RB1) em nível baixo durante os dois bytes e gera borda de subida
 *          ao final para carregar o registrador de deslocamento interno do controlador.
 * @param reg Endereço do registrador interno do MAX7219.
 * @param dado Valor de 8 bits a ser escrito no registrador.
 */
static void MAX7219_Escrever(uint8_t reg, uint8_t dado) {
    IO_RB1_SetLow();
    (void)SPI_TransferirByte(reg);
    (void)SPI_TransferirByte(dado);
    IO_RB1_SetHigh();
}

/**
 * @brief Converte um inteiro sem sinal em caracteres ASCII com zeros à esquerda e transmite pela EUSART.
 * @details Substitui @c sprintf() para poupar memória Flash, utilizando um buffer local de 5 caracteres.
 * @param valor Valor inteiro sem sinal a ser convertido.
 * @param digitos Quantidade de dígitos decimais a formatar e transmitir (1..5).
 */
static void SERIAL_EscreverNumero(uint16_t valor, uint8_t digitos) {
    char texto[5];
    for (uint8_t i = digitos; i > 0U; i--) {
        texto[i - 1U] = (char)('0' + (valor % 10U));
        valor /= 10U;
    }
    for (uint8_t i = 0U; i < digitos; i++) {
        EUSART_Write((uint8_t)texto[i]);
    }
}

/* ============================================================================
 * API PUBLICA DO MODULO (comunicacao_interface.h)
 * ============================================================================ */

/**
 * @brief Inicializa a interface SPI e configura os registradores do controlador MAX7219.
 * @details Coloca CS (RB1) em repouso alto, habilita o módulo MSSP1, desativa modos de
 *          teste e decodificação BCD, ajusta varredura para 8 colunas com brilho moderado,
 *          sai do modo shutdown, apaga todos os LEDs da matriz e reinicia o parser serial.
 */
void INTERFACE_Inicializar(void) {
    IO_RB1_SetHigh();

    /* Ativa o barramento SPI1 configurado pelo MCC (SSP1CON1bits.SSPEN = 1) */
    (void)SPI1_Open(0);

    MAX7219_Escrever(MAX7219_REG_DISPLAYTEST, 0x00U);   /* Modo normal (sem teste)   */
    MAX7219_Escrever(MAX7219_REG_DECODE_MODE, 0x00U);   /* Sem decodificacao BCD     */
    MAX7219_Escrever(MAX7219_REG_SCAN_LIMIT,  0x07U);   /* Varre todas as 8 colunas  */
    MAX7219_Escrever(MAX7219_REG_INTENSITY,   0x04U);   /* Brilho medio (5/16)       */
    MAX7219_Escrever(MAX7219_REG_SHUTDOWN,    0x01U);   /* Tira o CI de shutdown     */

    /* Limpa a memoria de video (colunas 1 a 8) para iniciar com display apagado */
    for (uint8_t col = 1U; col <= 8U; col++) {
        MAX7219_Escrever(col, 0x00U);
    }

    rxIndice = 0U;
    quadroAberto = false;
}

/**
 * @brief Gancho de 1 ms chamado pela ISR do TMR1 para drenar o hardware da EUSART.
 * @details Transfere imediatamente qualquer byte pendente em @c RCREG para a fila circular,
 *          impedindo erro de overrun (@c OERR) mesmo que o loop principal sofra atrasos.
 */
void SERIAL_Tick1ms(void) {
    while (EUSART_is_rx_ready()) {
        rxFila[rxEntrada] = EUSART_Read();
        rxEntrada = (uint8_t)((rxEntrada + 1U) % RX_FILA_TAM);
    }
}

/**
 * @brief Consome os bytes acumulados na fila circular e interpreta comandos @c "$OD\r".
 * @details Sincroniza no caractere inicial @c '$', armazena origem (@c '0'..'3') e destino
 *          (@c '0'..'3'), e ao receber @c '\r' valida o quadro antes de enfileirar o pedido no
 *          módulo de controle via CONTROLE_AdicionarSolicitacao() (caso origem != destino).
 *          Quadros malformados ou maiores que o buffer são descartados.
 */
void SERIAL_ProcessarRecepcao(void) {
    while (rxSaida != rxEntrada) {
        char c = (char)rxFila[rxSaida];
        rxSaida = (uint8_t)((rxSaida + 1U) % RX_FILA_TAM);

        if (c == '$') {
            /* Inicio de quadro: reinicia estado mesmo se havia quadro incompleto */
            quadroAberto = true;
            rxIndice = 0U;
            rxBuffer[rxIndice++] = c;
        } else if (quadroAberto) {
            if (c == '\r') {
                /* Valida comprimento exato ("$OD") e faixa valida de andares (0..3) */
                if (rxIndice == 3U &&
                    rxBuffer[1] >= '0' && rxBuffer[1] <= '3' &&
                    rxBuffer[2] >= '0' && rxBuffer[2] <= '3') {
                    uint8_t origem  = (uint8_t)(rxBuffer[1] - '0');
                uint8_t destino = (uint8_t)(rxBuffer[2] - '0');
                if (origem != destino) {
                    (void)CONTROLE_AdicionarSolicitacao(origem, destino);
                }
                    }
                    quadroAberto = false;
                    rxIndice = 0U;
            } else if (rxIndice < (sizeof(rxBuffer) - 1U)) {
                rxBuffer[rxIndice++] = c;
            } else {
                /* Estouro de tamanho sem terminador '\r': aborta quadro invalido */
                quadroAberto = false;
                rxIndice = 0U;
            }
        }
    }
}

/**
 * @brief Transmite o quadro periódico de telemetria @c "$A,D,M,HHH,VV.V,TTT.T\r" a cada 300 ms.
 * @details Copia os campos compartilhados de @c g_elevador dentro de uma seção crítica curta
 *          (@c GIE = 0) para garantir coerência temporal entre posição, velocidade e estado,
 *          e envia os campos formatados pela EUSART sem utilizar bibliotecas pesadas.
 */
void SERIAL_EnviarTelemetria(void) {
    if (!g_flagTelemetria300ms) {
        return;
    }
    g_flagTelemetria300ms = false;

    uint8_t  estadoAtualLocal;
    uint8_t  ultimoAndarLocal;
    uint8_t  andarDestinoLocal;
    uint16_t posicaoMmLocal;
    uint16_t velDeciMmSLocal;
    uint16_t tempDeciCLocal;

    /* Fotografia atomica do estado global antes de iniciar a transmissao */
    bool gieAnterior = INTCONbits.GIE;
    INTCONbits.GIE = 0;
    estadoAtualLocal  = (uint8_t)g_elevador.estadoAtual;
    ultimoAndarLocal  = g_elevador.ultimoAndar;
    andarDestinoLocal = g_elevador.andarDestinoAtual;
    posicaoMmLocal    = g_elevador.posicaoMm;
    velDeciMmSLocal   = g_elevador.velocidadeDeciMmS;
    tempDeciCLocal    = g_elevador.temperaturaDeciC;
    INTCONbits.GIE = gieAnterior;

    /* Mapeia o estado interno da maquina de estados para o codigo serial M */
    uint8_t codigoMotor = (uint8_t)MOTOR_PARADO;
    if (estadoAtualLocal == (uint8_t)ESTADO_SUBINDO) {
        codigoMotor = (uint8_t)MOTOR_SUBINDO;
    } else if (estadoAtualLocal == (uint8_t)ESTADO_DESCENDO) {
        codigoMotor = (uint8_t)MOTOR_DESCENDO;
    }

    /* Monta e envia o pacote ASCII "$A,D,M,HHH,VV.V,TTT.T\r" (22 bytes) */
    EUSART_Write('$');
    SERIAL_EscreverNumero(ultimoAndarLocal, 1U);
    EUSART_Write(',');
    SERIAL_EscreverNumero(andarDestinoLocal, 1U);
    EUSART_Write(',');
    SERIAL_EscreverNumero(codigoMotor, 1U);
    EUSART_Write(',');
    SERIAL_EscreverNumero(posicaoMmLocal, 3U);
    EUSART_Write(',');
    SERIAL_EscreverNumero(velDeciMmSLocal / 10U, 2U);
    EUSART_Write('.');
    SERIAL_EscreverNumero(velDeciMmSLocal % 10U, 1U);
    EUSART_Write(',');
    SERIAL_EscreverNumero(tempDeciCLocal / 10U, 3U);
    EUSART_Write('.');
    SERIAL_EscreverNumero(tempDeciCLocal % 10U, 1U);
    EUSART_Write('\r');
}

/**
 * @brief Realiza a conversão analógico-digital do sensor LM35 (canal AN2 / RA2) e atualiza a temperatura.
 * @details Atualiza @c g_elevador.temperaturaDeciC em décimos de grau Celsius (saturado em 999,
 *          equivalente a 99,9 °C, para compatibilidade com o formato @c "TTT.T"). Com Vref = 5,0 V,
 *          ADC de 10 bits (4,883 mV/LSB) e escala do LM35 de 10 mV/°C, cada LSB equivale a 0,4883 °C
 *          (4,883 décimos). A aproximação <tt>(ADC * 39) >> 3</tt> multiplica por 4,875 (erro < 0,2%)
 *          sem estourar 16 bits (<tt>1023 * 39 = 39897</tt>).
 */
void SENSORES_AtualizarTemperatura(void) {
    adc_result_t leituraAdc = ADC_GetConversion(channel_AN2);
    uint16_t tempDecimos = (uint16_t)(((uint16_t)leituraAdc * 39U) >> 3);

    /* Satura em 99,9 C para manter compatibilidade com o formato "TTT.T" */
    if (tempDecimos > 999U) {
        tempDecimos = 999U;
    }

    /* Escrita atomica de 16 bits protegida contra interrupcoes */
    bool gieAnterior = INTCONbits.GIE;
    INTCONbits.GIE = 0;
    g_elevador.temperaturaDeciC = tempDecimos;
    INTCONbits.GIE = gieAnterior;
}

/**
 * @brief Atualiza o mapa de bits da matriz de LEDs 8x8 (MAX7219).
 * @details Lê atomicamente o estado de @c g_elevador e exibe três informações:
 *          - **Colunas 1 a 4 (índices 0..3):** algarismo do último andar detectado (0..3);
 *          - **Colunas 6 a 8 (bits superiores):** seta para cima, seta para baixo ou traço parado;
 *          - **Coluna 8 (bits 3..0):** indicadores individuais dos andares pendentes na fila.
 *
 *          Ao final, transmite as 8 colunas invertendo a indexação (<tt>8 - col</tt>) devido ao
 *          espelhamento físico da matriz na placa.
 */
void MATRIZ_AtualizarDisplay(void) {
    uint8_t colunas[8] = {0U, 0U, 0U, 0U, 0U, 0U, 0U, 0U};

    /* Leitura atomica dos indicadores de estado em g_elevador */
    bool gieAnterior = INTCONbits.GIE;
    INTCONbits.GIE = 0;
    uint8_t estadoAtualLocal = (uint8_t)g_elevador.estadoAtual;
    uint8_t ultimoAndarLocal = g_elevador.ultimoAndar;
    uint8_t mascaraLocal     = g_elevador.mascaraParadas;
    INTCONbits.GIE = gieAnterior;

    uint8_t idxAndar = (ultimoAndarLocal <= 3U) ? ultimoAndarLocal : 0U;

    /* Preenche colunas 1..4 com o bitmap do ultimo andar registrado */
    for (uint8_t i = 0U; i < 4U; i++) {
        colunas[i] = FONTE_ANDAR[idxAndar][i];
    }

    /* Desenha o indicador de sentido de deslocamento nas colunas 6..8 (parte alta) */
    if (estadoAtualLocal == (uint8_t)ESTADO_SUBINDO) {
        colunas[5] |= 0x40U;    /* Asa esquerda da seta para cima  */
        colunas[6] |= 0x80U;    /* Ponta superior da seta          */
        colunas[7] |= 0x40U;    /* Asa direita da seta para cima   */
    } else if (estadoAtualLocal == (uint8_t)ESTADO_DESCENDO) {
        colunas[5] |= 0x40U;    /* Asa esquerda da seta para baixo */
        colunas[6] |= 0x20U;    /* Ponta inferior da seta          */
        colunas[7] |= 0x40U;    /* Asa direita da seta para baixo  */
    } else {
        colunas[5] |= 0x40U;    /* Barra horizontal indicando      */
        colunas[6] |= 0x40U;    /* cabine parada / em espera       */
        colunas[7] |= 0x40U;
    }

    /* Sobrepoe na base da coluna 8 os bits dos andares pendentes (bits 0..3) */
    colunas[7] |= (uint8_t)(mascaraLocal & 0x0FU);

    /* Envia ao MAX7219 corrigindo o espelhamento horizontal (coluna 0 -> digito 8) */
    for (uint8_t col = 0U; col < 8U; col++) {
        MAX7219_Escrever((uint8_t)(8U - col), colunas[col]);
    }
}
