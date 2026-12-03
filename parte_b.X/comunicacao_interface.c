/**
 * @file comunicacao_interface.c
 * @brief Implementação de UART/HC-06, leitura ADC do LM35 (RA2/AN2) e matriz MAX7219 via SPI.
 */

#include "comunicacao_interface.h"
#include "projeto_config.h"
#include "mcc_generated_files/mcc.h"
#include "mcc_generated_files/spi1.h"

/* Registradores principais do controlador MAX7219 */
#define MAX7219_REG_NOOP        0x00U
#define MAX7219_REG_DECODE_MODE 0x09U
#define MAX7219_REG_INTENSITY   0x0AU
#define MAX7219_REG_SCAN_LIMIT  0x0BU
#define MAX7219_REG_SHUTDOWN    0x0CU
#define MAX7219_REG_DISPLAYTEST 0x0FU

/* Buffer para recepção do quadro "$OD<cr>" */
static char rxBuffer[6];
static uint8_t rxIndice = 0U;
static bool quadroAberto = false;

/* Fila de bytes recebidos, esvaziada pela interrupção de 1 ms (o EUSART só guarda 2 bytes) */
#define RX_FILA_TAM 32U
static volatile uint8_t rxFila[RX_FILA_TAM];
static volatile uint8_t rxEntrada = 0U;
static uint8_t rxSaida = 0U;

/* Padrões gráficos nas colunas 1 a 4 para os andares 0, 1, 2 e 3 */
static const uint8_t FONTE_ANDAR[4][4] = {
    {0x3EU, 0x41U, 0x41U, 0x3EU}, /* Andar 0 */
    {0x00U, 0x21U, 0x7FU, 0x01U}, /* Andar 1 */
    {0x43U, 0x85U, 0x89U, 0x71U}, /* Andar 2 */
    {0x42U, 0x81U, 0x91U, 0x6EU}  /* Andar 3 */
};

/* Envia um byte pela interface SPI gerada pelo MCC */
static uint8_t SPI_TransferirByte(uint8_t dado) {
    return SPI1_ExchangeByte(dado);
}

/* Envia um par (registrador, dado) para o MAX7219 com CS ativo em nível baixo */
static void MAX7219_Escrever(uint8_t reg, uint8_t dado) {
    IO_RB1_SetLow();
    (void)SPI_TransferirByte(reg);
    (void)SPI_TransferirByte(dado);
    IO_RB1_SetHigh();
}

/* Envia 'digitos' algarismos decimais de 'valor', com zeros à esquerda */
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

void INTERFACE_Inicializar(void) {
    IO_RB1_SetHigh();

    /* Abre/ativa o MSSP1 (define SSP1CON1bits.SSPEN = 1) */
    (void)SPI1_Open(0);

    MAX7219_Escrever(MAX7219_REG_DISPLAYTEST, 0x00U);
    MAX7219_Escrever(MAX7219_REG_DECODE_MODE, 0x00U);
    MAX7219_Escrever(MAX7219_REG_SCAN_LIMIT,  0x07U);
    MAX7219_Escrever(MAX7219_REG_INTENSITY,   0x04U);
    MAX7219_Escrever(MAX7219_REG_SHUTDOWN,    0x01U);

    for (uint8_t col = 1U; col <= 8U; col++) {
        MAX7219_Escrever(col, 0x00U);
    }

    rxIndice = 0U;
    quadroAberto = false;
}

void SERIAL_Tick1ms(void) {
    while (EUSART_is_rx_ready()) {
        rxFila[rxEntrada] = EUSART_Read();
        rxEntrada = (uint8_t)((rxEntrada + 1U) % RX_FILA_TAM);
    }
}

void SERIAL_ProcessarRecepcao(void) {
    while (rxSaida != rxEntrada) {
        char c = (char)rxFila[rxSaida];
        rxSaida = (uint8_t)((rxSaida + 1U) % RX_FILA_TAM);

        if (c == '$') {
            quadroAberto = true;
            rxIndice = 0U;
            rxBuffer[rxIndice++] = c;
        } else if (quadroAberto) {
            if (c == '\r') {
                /* Formato esperado: '$' + 'O' + 'D' antes de '\r' */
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
                quadroAberto = false;
                rxIndice = 0U;
            }
        }
    }
}

void SERIAL_EnviarTelemetria(void) {
    if (!g_flagTelemetria300ms) {
        return;
    }
    g_flagTelemetria300ms = false;

    uint8_t estadoAtualLocal;
    uint8_t ultimoAndarLocal;
    uint8_t andarDestinoLocal;
    uint16_t posicaoMmLocal;
    uint16_t velDeciMmSLocal;
    uint16_t tempDeciCLocal;

    bool gieAnterior = INTCONbits.GIE;
    INTCONbits.GIE = 0;
    estadoAtualLocal  = (uint8_t)g_elevador.estadoAtual;
    ultimoAndarLocal  = g_elevador.ultimoAndar;
    andarDestinoLocal = g_elevador.andarDestinoAtual;
    posicaoMmLocal    = g_elevador.posicaoMm;
    velDeciMmSLocal   = g_elevador.velocidadeDeciMmS;
    tempDeciCLocal    = g_elevador.temperaturaDeciC;
    INTCONbits.GIE = gieAnterior;

    uint8_t codigoMotor = (uint8_t)MOTOR_PARADO;
    if (estadoAtualLocal == (uint8_t)ESTADO_SUBINDO) {
        codigoMotor = (uint8_t)MOTOR_SUBINDO;
    } else if (estadoAtualLocal == (uint8_t)ESTADO_DESCENDO) {
        codigoMotor = (uint8_t)MOTOR_DESCENDO;
    }

    /* Quadro "$A,D,M,HHH,VV.V,TTT.T\r" montado sem sprintf (economiza memória de programa) */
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

void SENSORES_AtualizarTemperatura(void) {
    /* ADC 10 bits (0..1023), VDD = 5,0 V e LM35 = 10 mV/°C -> décimos de °C */
    /* 5000/1024 ~ 39/8 (erro de 0,2%), conta em 16 bits */
    adc_result_t leituraAdc = ADC_GetConversion(channel_AN2);
    uint16_t tempDecimos = (uint16_t)(((uint16_t)leituraAdc * 39U) >> 3);

    if (tempDecimos > 999U) {
        tempDecimos = 999U;
    }

    bool gieAnterior = INTCONbits.GIE;
    INTCONbits.GIE = 0;
    g_elevador.temperaturaDeciC = tempDecimos;
    INTCONbits.GIE = gieAnterior;
}

void MATRIZ_AtualizarDisplay(void) {
    uint8_t colunas[8] = {0U, 0U, 0U, 0U, 0U, 0U, 0U, 0U};

    bool gieAnterior = INTCONbits.GIE;
    INTCONbits.GIE = 0;
    uint8_t estadoAtualLocal = (uint8_t)g_elevador.estadoAtual;
    uint8_t ultimoAndarLocal = g_elevador.ultimoAndar;
    uint8_t mascaraLocal     = g_elevador.mascaraParadas;
    INTCONbits.GIE = gieAnterior;

    uint8_t idxAndar = (ultimoAndarLocal <= 3U) ? ultimoAndarLocal : 0U;

    /* Colunas 1..4: último andar atingido */
    for (uint8_t i = 0U; i < 4U; i++) {
        colunas[i] = FONTE_ANDAR[idxAndar][i];
    }

    /* Colunas 6..8 (parte superior): sentido ou parado */
    if (estadoAtualLocal == (uint8_t)ESTADO_SUBINDO) {
        colunas[5] |= 0x40U;
        colunas[6] |= 0x80U;
        colunas[7] |= 0x40U;
    } else if (estadoAtualLocal == (uint8_t)ESTADO_DESCENDO) {
        colunas[5] |= 0x40U;
        colunas[6] |= 0x20U;
        colunas[7] |= 0x40U;
    } else {
        colunas[5] |= 0x40U;
        colunas[6] |= 0x40U;
        colunas[7] |= 0x40U;
    }

    /* Coluna 8 (bits 3..0): andares pendentes no percurso */
    colunas[7] |= (uint8_t)(mascaraLocal & 0x0FU);

    /* A matriz está montada espelhada: a coluna 1 do desenho vai no dígito 8 do MAX7219 */
    for (uint8_t col = 0U; col < 8U; col++) {
        MAX7219_Escrever((uint8_t)(8U - col), colunas[col]);
    }
}