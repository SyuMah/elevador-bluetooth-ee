/**
 * @file controle.c
 * @brief Implementação da máquina de estados de controle, escalonamento de chamadas
 *        (algoritmo SCAN) e base de tempo do elevador.
 * @details Decisões de arquitetura e implementação:
 *          - **Algoritmo SCAN (elevador):** a cabine mantém o sentido de deslocamento
 *            enquanto houver embarques ou desembarques à frente, invertendo a direção
 *            somente quando não restar trabalho adiante. Passageiros aguardando na
 *            plataforma só embarcam quando o sentido escolhido coincide com o destino;
 *          - **Coordenadas em meio-andares (@c pos2):** cada andar inteiro equivale a 2
 *            unidades (<tt>pos2 = andar << 1</tt>). Valores pares (0, 2, 4, 6) representam a
 *            cabine alinhada sobre um sensor Hall, enquanto valores ímpares (1, 3, 5)
 *            indicam deslocamento entre andares. Isso permite avaliar com precisão
 *            quais andares estão "à frente" mesmo quando uma chamada chega em trânsito;
 *          - **Fila compactada de solicitações:** @c g_filaSolicitacoes é mantida sempre
 *            contígua a partir do índice 0 (chamada mais antiga primeiro), evitando
 *            fragmentação e simplificando a busca do próximo destino;
 *          - **Temporizações de segurança:** garante janela de espera de porta
 *            (@c TEMPO_ESPERA_PORTA_MS) após embarque/desembarque e tempo morto de
 *            reversão (@c TEMPO_REVERSAO_MS = 500 ms) antes de inverter o sentido do motor;
 *          - **Concorrência segura:** contadores de 16 bits e flags compartilhadas com as
 *            ISRs (timer de 1 ms e sensores Hall) são lidos e alterados com @c GIE = 0.
 */

#include "mcc_generated_files/mcc.h"
#include "projeto_config.h"
#include "controle.h"

/* ============================================================================
 * CONSTANTES PRIVADAS E ESTADO INTERNO DO CONTROLE
 * ============================================================================ */

#define DESCER      0U                  /**< Sentido descendente (@c direcaoAtual = 0). */
#define SUBIR       1U                  /**< Sentido ascendente (@c direcaoAtual = 1). */
#define NENHUM      2U                  /**< Sem sentido definido (fila vazia). */

#define ANDAR_TOPO  (TOTAL_ANDARES - 1U)/**< Índice do último andar (3). */

static volatile uint16_t tickMs = 0U;   /**< Relógio livre de 1 ms (wrap natural de 16 bits). */

static uint8_t pos2 = 0U;               /**< Coordenada em meio-andares: par = alinhado no andar, ímpar = em trânsito. */
static bool retornando = false;         /**< Indica retorno ocioso em andamento ao andar 0 (@c true). */
static bool paradaServico = false;      /**< Indica se a última parada teve embarque ou desembarque (@c true). */
static bool novaSolicitacao = false;    /**< Sinaliza entrada de nova chamada no ciclo atual (@c true). */
static uint8_t sentidoReversao = SUBIR; /**< Sentido alvo armazenado durante o tempo morto de espera de 500 ms. */

/* ============================================================================
 * BASE DE TEMPO E SINCRONIZACAO ATOMICA
 * ============================================================================ */

/**
 * @brief Gancho de 1 ms executado em contexto de ISR.
 * @details Incrementa o relógio livre @c tickMs, decrementa o temporizador geral de espera
 *          (@c g_contadorEsperaMs, usado para porta ou reversão) e dispara a flag periódica
 *          de telemetria (@c g_flagTelemetria300ms) a cada @c TEMPO_TELEMETRIA_MS (300 ms).
 */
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

/**
 * @brief Retorna o tempo decorrido em milissegundos com leitura atômica de 16 bits.
 * @details Desabilita @c GIE brevemente para impedir que a ISR altere @c tickMs entre a leitura
 *          dos bytes baixo e alto.
 * @return Tempo atual decorrido em milissegundos (@c tickMs).
 */
uint16_t CONTROLE_TempoMs(void) {
    uint16_t t;
    bool gie = INTCONbits.GIE;
    INTCONbits.GIE = 0;                 /* Protege leitura multi-byte contra ISR */
    t = tickMs;
    INTCONbits.GIE = gie;
    return t;
}

/**
 * @brief Carrega o temporizador decrescente @c g_contadorEsperaMs de forma atômica.
 * @details Utilizado para contabilizar tempos de porta aberta e espera de reversão.
 * @param ms Duração da espera em milissegundos.
 */
static void iniciarEspera(uint16_t ms) {
    bool gie = INTCONbits.GIE;
    INTCONbits.GIE = 0;
    g_contadorEsperaMs = ms;
    INTCONbits.GIE = gie;
}

/**
 * @brief Verifica de forma atômica se o temporizador @c g_contadorEsperaMs chegou a zero.
 * @return @c true se o tempo de espera foi concluído (@c g_contadorEsperaMs == 0); @c false caso contrário.
 */
static bool esperaConcluida(void) {
    bool fim;
    bool gie = INTCONbits.GIE;
    INTCONbits.GIE = 0;
    fim = (g_contadorEsperaMs == 0U);
    INTCONbits.GIE = gie;
    return fim;
}

/**
 * @brief Lê e limpa atomicamente a flag @c g_eventoSensorAndar levantada pelas ISRs Hall.
 * @details A operação *test-and-clear* com @c GIE = 0 evita perder uma nova detecção de andar
 *          ocorrida exatamente entre a leitura e a limpeza da flag.
 * @return @c true se houve detecção de sensor de andar desde a última leitura; @c false caso contrário.
 */
static bool lerEventoAndar(void) {
    bool ev;
    bool gie = INTCONbits.GIE;
    INTCONbits.GIE = 0;
    ev = g_eventoSensorAndar;
    g_eventoSensorAndar = false;
    INTCONbits.GIE = gie;
    return ev;
}

/* ============================================================================
 * GERENCIAMENTO DA FILA DE SOLICITACOES
 * ============================================================================ */

/**
 * @brief Retorna o sentido desejado pelo passageiro (@c SUBIR ou @c DESCER).
 * @param[in] s Ponteiro para a estrutura @ref Solicitacao_t a ser avaliada.
 * @return @c SUBIR se o destino for maior que a origem; @c DESCER caso contrário.
 */
static uint8_t sentidoPassageiro(const Solicitacao_t *s) {
    return (s->destino > s->origem) ? SUBIR : DESCER;
}

/**
 * @brief Retorna o próximo andar-alvo da solicitação.
 * @param[in] s Ponteiro para a estrutura @ref Solicitacao_t a ser consultada.
 * @return Índice do andar de destino se o passageiro já estiver embarcado, ou o andar de origem caso contrário.
 */
static uint8_t alvo(const Solicitacao_t *s) {
    return s->embarcado ? s->destino : s->origem;
}

/**
 * @brief Remove a solicitação no índice @p i deslocando os elementos seguintes para frente.
 * @details Mantém a fila @c g_filaSolicitacoes sempre compactada (sem lacunas) para que a chamada
 *          mais antiga permaneça no índice 0 e a verificação de fila vazia seja imediata.
 * @param i Índice do elemento a ser removido da fila (0..@c MAX_SOLICITACOES - 1).
 */
static void removerSolicitacao(uint8_t i) {
    for (; i < (MAX_SOLICITACOES - 1U); i++) {
        g_filaSolicitacoes[i] = g_filaSolicitacoes[i + 1U];
    }
    g_filaSolicitacoes[MAX_SOLICITACOES - 1U].ativa = false;
}

/**
 * @brief Verifica se há ao menos uma chamada pendente testando o início da fila compactada.
 * @return @c true se existir solicitação ativa na fila; @c false caso contrário.
 */
static bool existeSolicitacao(void) {
    return g_filaSolicitacoes[0].ativa;
}

/**
 * @brief Valida e insere uma nova solicitação de viagem na primeira posição livre da fila.
 * @details Rejeita andares fora da faixa <tt>[0..TOTAL_ANDARES-1]</tt>, chamadas com origem igual ao
 *          destino ou fila cheia; sinaliza @c novaSolicitacao para reavaliação imediata.
 * @param origem Índice do andar de embarque (0..@c TOTAL_ANDARES - 1).
 * @param destino Índice do andar de desembarque (0..@c TOTAL_ANDARES - 1).
 * @return @c true se a solicitação foi validada e inserida na fila; @c false se inválida ou se a fila estiver cheia.
 */
bool CONTROLE_AdicionarSolicitacao(uint8_t origem, uint8_t destino) {
    if ((origem >= TOTAL_ANDARES) || (destino >= TOTAL_ANDARES) || (origem == destino)) {
        return false;                   /* Parametros invalidos ou viagem nula */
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
    return false;                       /* Capacidade maxima da fila atingida  */
}

/* ============================================================================
 * REGRAS DE PERCURSO E ESCALONAMENTO SCAN
 * ============================================================================ */

/**
 * @brief Verifica se @p andar está estritamente adiante da posição atual @c pos2 no sentido informado.
 * @details Utiliza a escala de meio-andares (<tt>a2 = andar << 1</tt>) para comparação.
 * @param andar Índice do andar a ser verificado.
 * @param sentido Sentido de deslocamento (@c SUBIR ou @c DESCER).
 * @return @c true se o andar estiver adiante no sentido informado; @c false caso contrário.
 */
static bool aFrente(uint8_t andar, uint8_t sentido) {
    uint8_t a2 = (uint8_t)(andar << 1);
    return (sentido == SUBIR) ? (a2 > pos2) : (a2 < pos2);
}

/**
 * @brief Percorre a fila ativa para determinar se existe qualquer ponto de embarque ou desembarque adiante da cabine.
 * @param sentido Sentido de deslocamento atual (@c SUBIR ou @c DESCER).
 * @return @c true se houver origem (não embarcada) ou destino (embarcado) à frente; @c false caso contrário.
 */
static bool trabalhoAFrente(uint8_t sentido) {
    for (uint8_t i = 0U; i < MAX_SOLICITACOES; i++) {
        if (g_filaSolicitacoes[i].ativa && aFrente(alvo(&g_filaSolicitacoes[i]), sentido)) {
            return true;
        }
    }
    return false;
}

/**
 * @brief Avalia se a cabine deve parar ao atingir o sensor de @p andar durante uma viagem.
 * @details Condições de parada:
 *          1. Chegada ao térreo em retorno ocioso;
 *          2. Limites físicos do poço (topo subindo ou térreo descendo);
 *          3. Desembarque de passageiro a bordo;
 *          4. Embarque de passageiro neste andar que siga no mesmo sentido ou no ponto
 *             de virada do algoritmo SCAN (quando não há mais trabalho à frente).
 * @param andar Índice do andar cujo sensor foi atingido.
 * @param sentido Sentido atual de deslocamento (@c SUBIR ou @c DESCER).
 * @return @c true se a cabine deve parar neste andar; @c false se deve passar direto.
 */
static bool deveParar(uint8_t andar, uint8_t sentido) {
    if (retornando && (andar == 0U)) {
        return true;                    /* Concluiu retorno ocioso ao andar 0 */
    }
    if (((sentido == SUBIR) && (andar == ANDAR_TOPO)) || ((sentido == DESCER) && (andar == 0U))) {
        return true;                    /* Limite fisico superior ou inferior  */
    }
    bool alem = trabalhoAFrente(sentido);
    for (uint8_t i = 0U; i < MAX_SOLICITACOES; i++) {
        const Solicitacao_t *s = &g_filaSolicitacoes[i];
        if (!s->ativa) {
            continue;
        }
        if (s->embarcado) {
            if (s->destino == andar) {
                return true;            /* Parada obrigatoria para desembarque */
            }
        } else if (s->origem == andar) {
            if ((sentidoPassageiro(s) == sentido) || !alem) {
                return true;            /* Embarque alinhado ou ponto de inversao */
            }
        }
    }
    return false;
}

/**
 * @brief Retorna o sentido de deslocamento dos passageiros atualmente embarcados.
 * @details Pela invariante do algoritmo SCAN, todos os ocupantes a bordo compartilham o
 *          mesmo sentido de viagem.
 * @return @c SUBIR ou @c DESCER conforme os passageiros a bordo, ou @c NENHUM caso a cabine esteja vazia.
 */
static uint8_t sentidoEmbarcados(void) {
    for (uint8_t i = 0U; i < MAX_SOLICITACOES; i++) {
        if (g_filaSolicitacoes[i].ativa && g_filaSolicitacoes[i].embarcado) {
            return sentidoPassageiro(&g_filaSolicitacoes[i]);
        }
    }
    return NENHUM;
}

/**
 * @brief Decide o próximo sentido de movimento a partir de @p andar segundo a lógica SCAN.
 * @details Ordem de prioridade:
 *          1. Sentido dos passageiros já embarcados;
 *          2. Manutenção do sentido atual se houver chamadas à frente ou passageiros
 *             esperando neste andar na mesma direção;
 *          3. Inversão para o sentido oposto se houver trabalho atrás;
 *          4. @c NENHUM caso não existam solicitações pendentes.
 * @param andar Índice do andar atual onde a decisão está sendo tomada.
 * @param sentido Sentido anterior ou de referência (@c SUBIR ou @c DESCER).
 * @return Próximo sentido escolhido (@c SUBIR, @c DESCER ou @c NENHUM).
 */
static uint8_t escolherSentido(uint8_t andar, uint8_t sentido) {
    uint8_t aBordo = sentidoEmbarcados();
    if (aBordo != NENHUM) {
        return aBordo;                  /* Passageiros a bordo ditam o sentido */
    }
    bool esperando[2] = {false, false}; /* Indexado por DESCER (0) e SUBIR (1) */
    for (uint8_t i = 0U; i < MAX_SOLICITACOES; i++) {
        const Solicitacao_t *s = &g_filaSolicitacoes[i];
        if (s->ativa && !s->embarcado && (s->origem == andar)) {
            esperando[sentidoPassageiro(s)] = true;
        }
    }
    if (trabalhoAFrente(sentido) || esperando[sentido]) {
        return sentido;                 /* Mantem sentido atual enquanto houver demanda */
    }
    uint8_t oposto = sentido ^ 1U;
    if (trabalhoAFrente(oposto) || esperando[oposto]) {
        return oposto;                  /* Inverte sentido para atender chamadas atras  */
    }
    return NENHUM;
}

/* ============================================================================
 * ACOES SOBRE O MOTOR E DECISAO NOS ANDARES
 * ============================================================================ */

/**
 * @brief Energiza o motor no sentido escolhido e atualiza a coordenada de meio-andares.
 * @details Se a cabine estava alinhada sobre um sensor (@c pos2 par), avança 1 unidade em
 *          @c pos2 para registrar que deixou o andar e entrou em trânsito.
 * @param sentido Sentido de movimento desejado (@c SUBIR ou @c DESCER).
 */
static void mover(uint8_t sentido) {
    if ((pos2 & 1U) == 0U) {
        pos2 = (sentido == SUBIR) ? (uint8_t)(pos2 + 1U) : (uint8_t)(pos2 - 1U);
    }
    g_elevador.direcaoAtual = sentido;
    g_elevador.estadoAtual = (sentido == SUBIR) ? ESTADO_SUBINDO : ESTADO_DESCENDO;
    paradaServico = false;
    MOTOR_Acionar(sentido == SUBIR, PWM_DUTY_PADRAO);
}

/**
 * @brief Interrompe o motor e inicia a temporização obrigatória de reversão (500 ms).
 * @details Protege a ponte H e o conjunto mecânico contra inversão brusca de polaridade,
 *          configurando o estado para @c ESTADO_REVERSAO.
 * @param sentido Novo sentido desejado após o término do tempo morto (@c SUBIR ou @c DESCER).
 */
static void inverter(uint8_t sentido) {
    MOTOR_Parar();
    sentidoReversao = sentido;
    iniciarEspera(TEMPO_REVERSAO_MS);
    g_elevador.estadoAtual = ESTADO_REVERSAO;
}

/**
 * @brief Inicia deslocamento verificando a necessidade de tempo morto de reversão.
 * @details Se houve mudança de sentido sem uma parada de serviço prévia (que já teria
 *          mantido o motor parado durante @c TEMPO_ESPERA_PORTA_MS), aciona inverter();
 *          caso contrário, chama mover() diretamente.
 * @param sentido Sentido de deslocamento desejado (@c SUBIR ou @c DESCER).
 */
static void partir(uint8_t sentido) {
    if ((sentido != g_elevador.direcaoAtual) && !paradaServico) {
        inverter(sentido);              /* Exige pausa de 500 ms antes de inverter */
    } else {
        mover(sentido);
    }
}

/**
 * @brief Executa toda a lógica de atendimento quando a cabine está parada em um andar.
 * @details Sequência de operação:
 *          1. Sincroniza @c pos2 para o valor par exato do andar;
 *          2. Remove todas as solicitações cujo destino é este andar (desembarque);
 *          3. Escolhe o próximo sentido via SCAN e marca como embarcados os passageiros
 *             deste andar que vão nessa direção;
 *          4. Se houve embarque ou desembarque, aguarda @c TEMPO_ESPERA_PORTA_MS (@c ESTADO_ESPERA_PORTA);
 *          5. Caso contrário, entra em repouso no térreo (andar 0) ou inicia retorno
 *             ocioso ao térreo se estiver em andar superior sem solicitações.
 * @param sentido Sentido de referência para a avaliação do algoritmo SCAN (@c SUBIR ou @c DESCER).
 */
static void decidirNoAndar(uint8_t sentido) {
    uint8_t andar = g_elevador.ultimoAndar;
    bool servico = false;
    pos2 = (uint8_t)(andar << 1);       /* Alinha coordenada exatamente no andar */

    uint8_t i = 0U;
    while (i < MAX_SOLICITACOES) {      /* Etapa 1: desembarque no andar atual   */
        Solicitacao_t *s = &g_filaSolicitacoes[i];
        if (s->ativa && s->embarcado && (s->destino == andar)) {
            removerSolicitacao(i);      /* Nao incrementa 'i': fila foi compactada */
            servico = true;
        } else {
            i++;
        }
    }

    uint8_t novo = escolherSentido(andar, sentido);
    for (i = 0U; i < MAX_SOLICITACOES; i++) {   /* Etapa 2: embarque no sentido escolhido */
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
            g_elevador.estadoAtual = ESTADO_PARADO;     /* Repouso no andar terreo */
            return;
        }
        retornando = true;
        novo = DESCER;                  /* Retorna ao terreo quando ocioso         */
    } else {
        retornando = false;
    }
    partir(novo);
}

/**
 * @brief Atualiza os indicadores globais de paradas pendentes e destino atual.
 * @details Recalcula @c g_elevador.mascaraParadas (para exibição na matriz de LEDs)
 *          e @c g_elevador.andarDestinoAtual (para o quadro de telemetria serial).
 */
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

/* ============================================================================
 * API PUBLICA E MAQUINA DE ESTADOS PRINCIPAL (controle.h)
 * ============================================================================ */

/**
 * @brief Inicializa a fila de solicitações, limpa flags internas de controle e coloca a máquina de estados em repouso.
 * @details Configura o estado inicial em @c ESTADO_PARADO no andar térreo (após calibração física),
 *          refletindo o sentido descendente final do *homing* em S1.
 */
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
    g_elevador.direcaoAtual = DESCER;   /* Reflete o sentido final do homing em S1 */
    g_elevador.ultimoAndar = 0U;
    atualizarIndicadores();
}

/**
 * @brief Executa um passo não-bloqueante da máquina de estados principal do elevador.
 * @details Trata eventos dos sensores Hall em trânsito (decidindo entre parar ou passar
 *          direto), reavalia chamadas recém-chegadas durante o movimento e gerencia o
 *          término das temporizações de porta aberta (@c ESTADO_ESPERA_PORTA) e reversão
 *          de sentido (@c ESTADO_REVERSAO).
 */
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
                /* Cabine cruzou um sensor de andar: avalia parada ou passagem direta */
                uint8_t andar = g_elevador.ultimoAndar;
                pos2 = (uint8_t)(andar << 1);
                if (deveParar(andar, sentido)) {
                    MOTOR_Parar();
                    decidirNoAndar(sentido);
                } else {
                    /* Segue viagem: avanca pos2 para meio-andar apos o sensor */
                    pos2 = (sentido == SUBIR) ? (uint8_t)(pos2 + 1U) : (uint8_t)(pos2 - 1U);
                }
            } else if (nova) {
                /* Nova chamada recebida em transito: cancela retorno ocioso ou inverte
                 * imediatamente caso todas as demandas tenham ficado para tras */
                if (retornando && existeSolicitacao()) {
                    retornando = false;
                }
                if (!retornando && !trabalhoAFrente(sentido)) {
                    inverter(sentido ^ 1U);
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
                paradaServico = true;   /* Tempo morto de 500 ms ja foi cumprido */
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
