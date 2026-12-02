/**
 * @file controle.c
 * @brief Parte B: máquina de estados, fila de solicitações e base de tempo.
 * @details O elevador segue no mesmo sentido enquanto houver trabalho à frente
 *          e só então inverte (algoritmo SCAN). Cada passageiro só embarca
 *          quando o elevador já vai no sentido da viagem dele.
 */

#include "mcc_generated_files/mcc.h"
#include "projeto_config.h"
#include "controle.h"

#define DESCER   0U     // valores de direcaoAtual
#define SUBIR    1U
#define NENHUM   2U     // sem sentido definido

#define ANDAR_TOPO  (TOTAL_ANDARES - 1U)

static volatile uint16_t tickMs = 0U;   // tempo livre em ms

static uint8_t pos2 = 0U;           // posição em meio-andares: par = no andar, ímpar = entre andares
static bool retornando = false;     // indo ao andar 0 sem solicitações
static bool paradaServico = false;  // última parada foi para embarque ou desembarque
static bool novaSolicitacao = false;
static uint8_t sentidoReversao = SUBIR;

// Base de tempo

void CONTROLE_Tick1ms(void) {
    static uint16_t contTelemetria = 0U;
    tickMs++;
    if (g_contadorEsperaMs > 0U) {
        g_contadorEsperaMs--;
    }
    contTelemetria++;
    if (contTelemetria >= TEMPO_TELEMETRIA_MS) {
        contTelemetria = 0U;
        g_flagTelemetria300ms = true;
    }
}

uint16_t CONTROLE_TempoMs(void) {
    uint16_t t;
    bool gie = INTCONbits.GIE;
    INTCONbits.GIE = 0;             // leitura de 16 bits sem interrupção no meio
    t = tickMs;
    INTCONbits.GIE = gie;
    return t;
}

static void iniciarEspera(uint16_t ms) {
    bool gie = INTCONbits.GIE;
    INTCONbits.GIE = 0;
    g_contadorEsperaMs = ms;
    INTCONbits.GIE = gie;
}

static bool esperaConcluida(void) {
    bool fim;
    bool gie = INTCONbits.GIE;
    INTCONbits.GIE = 0;
    fim = (g_contadorEsperaMs == 0U);
    INTCONbits.GIE = gie;
    return fim;
}

static bool lerEventoAndar(void) {
    bool ev;
    bool gie = INTCONbits.GIE;
    INTCONbits.GIE = 0;             // lê e limpa juntos para não perder evento
    ev = g_eventoSensorAndar;
    g_eventoSensorAndar = false;
    INTCONbits.GIE = gie;
    return ev;
}

// Fila de solicitações (sempre compactada, a mais antiga no índice 0)

static uint8_t sentidoPassageiro(const Solicitacao_t *s) {
    return (s->destino > s->origem) ? SUBIR : DESCER;
}

static uint8_t alvo(const Solicitacao_t *s) {
    return s->embarcado ? s->destino : s->origem;   // destino se já embarcou, senão origem
}

static void removerSolicitacao(uint8_t i) {
    for (; i < (MAX_SOLICITACOES - 1U); i++) {
        g_filaSolicitacoes[i] = g_filaSolicitacoes[i + 1U];
    }
    g_filaSolicitacoes[MAX_SOLICITACOES - 1U].ativa = false;
}

static bool existeSolicitacao(void) {
    return g_filaSolicitacoes[0].ativa;
}

bool CONTROLE_AdicionarSolicitacao(uint8_t origem, uint8_t destino) {
    if ((origem >= TOTAL_ANDARES) || (destino >= TOTAL_ANDARES) || (origem == destino)) {
        return false;               // fora da faixa ou sem deslocamento
    }
    for (uint8_t i = 0U; i < MAX_SOLICITACOES; i++) {
        if (!g_filaSolicitacoes[i].ativa) {
            g_filaSolicitacoes[i].origem = origem;
            g_filaSolicitacoes[i].destino = destino;
            g_filaSolicitacoes[i].embarcado = false;
            g_filaSolicitacoes[i].ativa = true;
            novaSolicitacao = true;
            return true;
        }
    }
    return false;                   // fila cheia
}

// Regras de percurso

static bool aFrente(uint8_t andar, uint8_t sentido) {
    uint8_t a2 = (uint8_t)(andar << 1);
    return (sentido == SUBIR) ? (a2 > pos2) : (a2 < pos2);
}

static bool trabalhoAFrente(uint8_t sentido) {
    for (uint8_t i = 0U; i < MAX_SOLICITACOES; i++) {
        if (g_filaSolicitacoes[i].ativa && aFrente(alvo(&g_filaSolicitacoes[i]), sentido)) {
            return true;
        }
    }
    return false;
}

static bool deveParar(uint8_t andar, uint8_t sentido) {
    if (retornando && (andar == 0U)) {
        return true;                // chegou ao repouso
    }
    if (((sentido == SUBIR) && (andar == ANDAR_TOPO)) || ((sentido == DESCER) && (andar == 0U))) {
        return true;                // fim de curso
    }
    bool alem = trabalhoAFrente(sentido);
    for (uint8_t i = 0U; i < MAX_SOLICITACOES; i++) {
        const Solicitacao_t *s = &g_filaSolicitacoes[i];
        if (!s->ativa) {
            continue;
        }
        if (s->embarcado) {
            if (s->destino == andar) {
                return true;        // desembarque
            }
        } else if (s->origem == andar) {
            if ((sentidoPassageiro(s) == sentido) || !alem) {
                return true;        // embarque no sentido atual ou ponto de virada
            }
        }
    }
    return false;
}

static uint8_t sentidoEmbarcados(void) {
    for (uint8_t i = 0U; i < MAX_SOLICITACOES; i++) {
        if (g_filaSolicitacoes[i].ativa && g_filaSolicitacoes[i].embarcado) {
            return sentidoPassageiro(&g_filaSolicitacoes[i]);  // todos a bordo vão no mesmo sentido
        }
    }
    return NENHUM;
}

static uint8_t escolherSentido(uint8_t andar, uint8_t sentido) {
    uint8_t aBordo = sentidoEmbarcados();
    if (aBordo != NENHUM) {
        return aBordo;              // quem já embarcou define o sentido
    }
    bool esperando[2] = {false, false};     // passageiros neste andar por sentido
    for (uint8_t i = 0U; i < MAX_SOLICITACOES; i++) {
        const Solicitacao_t *s = &g_filaSolicitacoes[i];
        if (s->ativa && !s->embarcado && (s->origem == andar)) {
            esperando[sentidoPassageiro(s)] = true;
        }
    }
    if (trabalhoAFrente(sentido) || esperando[sentido]) {
        return sentido;             // mantém o sentido enquanto houver trabalho
    }
    uint8_t oposto = sentido ^ 1U;
    if (trabalhoAFrente(oposto) || esperando[oposto]) {
        return oposto;
    }
    return NENHUM;
}

// Ações sobre o motor

static void mover(uint8_t sentido) {
    if ((pos2 & 1U) == 0U) {
        pos2 = (sentido == SUBIR) ? (uint8_t)(pos2 + 1U) : (uint8_t)(pos2 - 1U);   // saiu do andar
    }
    g_elevador.direcaoAtual = sentido;
    g_elevador.estadoAtual = (sentido == SUBIR) ? ESTADO_SUBINDO : ESTADO_DESCENDO;
    paradaServico = false;
    MOTOR_Acionar(sentido == SUBIR, PWM_DUTY_PADRAO);
}

static void inverter(uint8_t sentido) {
    MOTOR_Parar();
    sentidoReversao = sentido;
    iniciarEspera(TEMPO_REVERSAO_MS);
    g_elevador.estadoAtual = ESTADO_REVERSAO;
}

static void partir(uint8_t sentido) {
    if ((sentido != g_elevador.direcaoAtual) && !paradaServico) {
        inverter(sentido);          // inversão sem parada de serviço: 500 ms antes
    } else {
        mover(sentido);
    }
}

static void decidirNoAndar(uint8_t sentido) {
    uint8_t andar = g_elevador.ultimoAndar;
    bool servico = false;
    pos2 = (uint8_t)(andar << 1);

    uint8_t i = 0U;
    while (i < MAX_SOLICITACOES) {  // desembarque
        Solicitacao_t *s = &g_filaSolicitacoes[i];
        if (s->ativa && s->embarcado && (s->destino == andar)) {
            removerSolicitacao(i);  // não incrementa: a fila andou
            servico = true;
        } else {
            i++;
        }
    }

    uint8_t novo = escolherSentido(andar, sentido);
    for (i = 0U; i < MAX_SOLICITACOES; i++) {   // embarque no sentido escolhido
        Solicitacao_t *s = &g_filaSolicitacoes[i];
        if (s->ativa && !s->embarcado && (s->origem == andar) && (sentidoPassageiro(s) == novo)) {
            s->embarcado = true;
            servico = true;
        }
    }

    if (servico) {
        paradaServico = true;
        iniciarEspera(TEMPO_ESPERA_PORTA_MS);
        g_elevador.estadoAtual = ESTADO_ESPERA_PORTA;
        return;
    }
    if (novo == NENHUM) {
        if (andar == 0U) {
            retornando = false;
            g_elevador.estadoAtual = ESTADO_PARADO;     // repouso
            return;
        }
        retornando = true;
        novo = DESCER;              // volta ao andar 0
    } else {
        retornando = false;
    }
    partir(novo);
}

static void atualizarIndicadores(void) {
    uint8_t mascara = 0U;
    for (uint8_t i = 0U; i < MAX_SOLICITACOES; i++) {
        const Solicitacao_t *s = &g_filaSolicitacoes[i];
        if (s->ativa) {
            mascara |= (uint8_t)(1U << s->destino);
            if (!s->embarcado) {
                mascara |= (uint8_t)(1U << s->origem);
            }
        }
    }
    g_elevador.mascaraParadas = mascara;
    g_elevador.andarDestinoAtual = existeSolicitacao() ? g_filaSolicitacoes[0].destino : 0U;
}

// Interface pública

void CONTROLE_Inicializar(void) {
    for (uint8_t i = 0U; i < MAX_SOLICITACOES; i++) {
        g_filaSolicitacoes[i].ativa = false;
        g_filaSolicitacoes[i].embarcado = false;
    }
    pos2 = 0U;
    retornando = false;
    paradaServico = false;
    novaSolicitacao = false;
    g_elevador.estadoAtual = ESTADO_PARADO;
    g_elevador.direcaoAtual = DESCER;   // a calibração termina descendo até S1
    g_elevador.ultimoAndar = 0U;
    atualizarIndicadores();
}

void CONTROLE_AtualizarMaquinaEstados(void) {
    bool evento = lerEventoAndar();
    bool nova = novaSolicitacao;
    novaSolicitacao = false;
    uint8_t sentido = g_elevador.direcaoAtual;

    switch (g_elevador.estadoAtual) {
        case ESTADO_PARADO:
            if (existeSolicitacao()) {
                decidirNoAndar(sentido);
            }
            break;

        case ESTADO_SUBINDO:
        case ESTADO_DESCENDO:
            if (evento) {
                uint8_t andar = g_elevador.ultimoAndar;
                pos2 = (uint8_t)(andar << 1);
                if (deveParar(andar, sentido)) {
                    MOTOR_Parar();
                    decidirNoAndar(sentido);
                } else {
                    pos2 = (sentido == SUBIR) ? (uint8_t)(pos2 + 1U) : (uint8_t)(pos2 - 1U);   // passou direto
                }
            } else if (nova) {
                if (retornando && existeSolicitacao()) {
                    retornando = false;     // o retorno ao 0 vira atendimento
                }
                if (!retornando && !trabalhoAFrente(sentido)) {
                    inverter(sentido ^ 1U); // tudo ficou para trás
                }
            }
            break;

        case ESTADO_ESPERA_PORTA:
            if (esperaConcluida()) {
                decidirNoAndar(sentido);
            }
            break;

        case ESTADO_REVERSAO:
            if (esperaConcluida()) {
                paradaServico = true;       // motor já descansou os 500 ms
                if ((pos2 & 1U) == 0U) {
                    decidirNoAndar(sentidoReversao);
                } else {
                    mover(sentidoReversao);
                }
            }
            break;

        default:
            g_elevador.estadoAtual = ESTADO_PARADO;
            break;
    }
    atualizarIndicadores();
}
