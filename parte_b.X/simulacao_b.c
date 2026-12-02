/**
 * @file simulacao_b.c
 * @brief Versões de teste das partes A e C, só para simular a parte B sozinha.
 * @details Sai do projeto na integração. Simula o movimento da caixa a
 *          20 mm/s, gera o aviso dos sensores ao chegar em cada andar,
 *          lê pedidos $OD pela UART e envia um quadro de depuração.
 *          RA3 = motor ligado, RA7 = Dir (para ver no Logic Analyzer).
 */

#include "mcc_generated_files/mcc.h"
#include "projeto_config.h"
#include "controle.h"

#define SIM_MS_POR_MM   50U     // 20 mm/s: 9 s do andar 0 ao 3
#define SIM_MM_ANDAR    60U     // distância entre andares

// Pedidos automáticos: 0 = só pela UART (estímulo), 1 a 4 = roteiros abaixo
#define SIM_ROTEIRO     2

typedef struct {
    uint16_t tempoMs;
    uint8_t origem;
    uint8_t destino;
} PedidoSim_t;

#if SIM_ROTEIRO == 1
static const PedidoSim_t roteiro[] = {{500U, 1U, 3U}};                      // pedido simples
#elif SIM_ROTEIRO == 2
static const PedidoSim_t roteiro[] = {{500U, 1U, 2U}, {11900U, 2U, 3U}};    // pedido acima durante o retorno
#elif SIM_ROTEIRO == 3
static const PedidoSim_t roteiro[] = {{500U, 3U, 1U}, {600U, 0U, 2U}};      // sentidos opostos
#elif SIM_ROTEIRO == 4
static const PedidoSim_t roteiro[] = {{500U, 1U, 3U}, {550U, 2U, 0U}, {600U, 0U, 3U},
                                      {650U, 3U, 2U}, {700U, 2U, 1U}, {750U, 1U, 2U}};  // fila cheia
#endif

static bool motorLigado = false;
static bool motorSubindo = false;
static uint16_t tickAnterior = 0U;
static uint16_t acumuladoMs = 0U;

// Parte A simulada

void HARDWARE_Inicializar(void) {
    ANSELAbits.ANSA3 = 0;           // RA3 e RA7 como saídas digitais
    TRISAbits.TRISA3 = 0;
    TRISAbits.TRISA7 = 0;
    LATAbits.LATA3 = 0;
    LATAbits.LATA7 = 0;
    g_elevador.posicaoMm = 0U;      // caixa começa no andar 0
    g_elevador.ultimoAndar = 0U;
    tickAnterior = CONTROLE_TempoMs();
}

void MOTOR_Acionar(bool subir, uint16_t duty10Bits) {
    (void)duty10Bits;
    motorSubindo = subir;
    motorLigado = true;
    LATAbits.LATA7 = subir ? 1U : 0U;
    LATAbits.LATA3 = 1;
}

void MOTOR_Parar(void) {
    motorLigado = false;
    LATAbits.LATA3 = 0;
}

void SENSORES_NotificarAndarISR(uint8_t andarDetectado) {
    g_elevador.ultimoAndar = andarDetectado;
    g_eventoSensorAndar = true;
}

void SENSORES_AtualizarPosicaoVelocidade(void) {
    uint16_t agora = CONTROLE_TempoMs();
    uint16_t dt = agora - tickAnterior;
    tickAnterior = agora;
    if (!motorLigado) {
        acumuladoMs = 0U;
        g_elevador.velocidadeDeciMmS = 0U;
        return;
    }
    g_elevador.velocidadeDeciMmS = 200U;    // 20,0 mm/s
    acumuladoMs += dt;
    while (acumuladoMs >= SIM_MS_POR_MM) {
        acumuladoMs -= SIM_MS_POR_MM;
        if (motorSubindo && (g_elevador.posicaoMm < PERCURSO_TOTAL_MM)) {
            g_elevador.posicaoMm++;
        } else if (!motorSubindo && (g_elevador.posicaoMm > 0U)) {
            g_elevador.posicaoMm--;
        }
        if ((g_elevador.posicaoMm % SIM_MM_ANDAR) == 0U) {
            SENSORES_NotificarAndarISR(g_elevador.posicaoMm / SIM_MM_ANDAR);
            acumuladoMs = 0U;       // para exatamente no sensor
            break;
        }
    }
}

void SENSORES_AtualizarTemperatura(void) {
    g_elevador.temperaturaDeciC = 351U;     // valor fixo: 35,1 °C
}

// Parte C simulada

static void enviarDigito(uint8_t valor) {
    EUSART_Write((uint8_t)('0' + valor));
}

void INTERFACE_Inicializar(void) {
}

void SERIAL_ProcessarRecepcao(void) {
    static uint8_t etapa = 0U;      // 0 espera $, 1 origem, 2 destino, 3 espera CR
    static uint8_t origem = 0U;
    static uint8_t destino = 0U;
#if SIM_ROTEIRO != 0
    static uint8_t proximo = 0U;
    if ((proximo < (sizeof(roteiro) / sizeof(roteiro[0]))) && (CONTROLE_TempoMs() >= roteiro[proximo].tempoMs)) {
        (void)CONTROLE_AdicionarSolicitacao(roteiro[proximo].origem, roteiro[proximo].destino);
        proximo++;
    }
#endif
    while (EUSART_is_rx_ready()) {
        uint8_t c = EUSART_Read();
        if (c == '$') {
            etapa = 1U;
        } else if (etapa == 1U) {
            origem = (uint8_t)(c - '0');
            etapa = 2U;
        } else if (etapa == 2U) {
            destino = (uint8_t)(c - '0');
            etapa = 3U;
        } else if ((etapa == 3U) && (c == '\r')) {
            (void)CONTROLE_AdicionarSolicitacao(origem, destino);  // faixa validada pela parte B
            etapa = 0U;
        } else {
            etapa = 0U;
        }
    }
}

void SERIAL_EnviarTelemetria(void) {
    // Quadro de depuração: $andar,destino,M,HHH,estado,máscara(andares 3..0),tempo(0,1 s)
    uint8_t m = 0U;
    if (g_elevador.estadoAtual == ESTADO_SUBINDO) {
        m = 3U;
    } else if (g_elevador.estadoAtual == ESTADO_DESCENDO) {
        m = 2U;
    }
    uint8_t pos = g_elevador.posicaoMm;
    uint16_t t = CONTROLE_TempoMs() / 100U;

    EUSART_Write('$');
    enviarDigito(g_elevador.ultimoAndar);
    EUSART_Write(',');
    enviarDigito(g_elevador.andarDestinoAtual);
    EUSART_Write(',');
    enviarDigito(m);
    EUSART_Write(',');
    enviarDigito(pos / 100U);
    enviarDigito((pos / 10U) % 10U);
    enviarDigito(pos % 10U);
    EUSART_Write(',');
    enviarDigito((uint8_t)g_elevador.estadoAtual);
    EUSART_Write(',');
    for (int8_t b = 3; b >= 0; b--) {
        enviarDigito((g_elevador.mascaraParadas >> b) & 1U);
    }
    EUSART_Write(',');
    enviarDigito((uint8_t)(t / 100U));
    enviarDigito((uint8_t)((t / 10U) % 10U));
    EUSART_Write('.');
    enviarDigito((uint8_t)(t % 10U));
    EUSART_Write('\r');
}

void MATRIZ_AtualizarDisplay(void) {
}
