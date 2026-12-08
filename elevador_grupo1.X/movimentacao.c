/**
 * @file movimentacao.c
 * @brief Implementação do controle da ponte H (TB6612FNG), leitura dos sensores Hall
 *        (A3144), contagem do encoder óptico (TMR0) e cálculo de posição e velocidade.
 * @details Decisões de arquitetura e implementação:
 *          - **Encoder em hardware:** o TMR0 conta bordas de descida em RA4 (T0CKI). O módulo
 *            acumula a diferença módulo 256 em @c s_pulsos conforme o sentido atual (Dir),
 *            sincronizando antes de qualquer mudança de direção ou leitura de odometria;
 *          - **ISRs enxutas:** interrupções executam apenas comparações, somas de 8/16 bits
 *            e escrita em registradores. Divisões de 16 bits para posição (mm) e velocidade
 *            (0,1 mm/s) ficam isoladas no loop principal em Movimentacao_Atualizar();
 *          - **Aritmética inteira:** dispensa ponto flutuante (@c float / @c double), economizando
 *            Flash, RAM e ciclos de CPU no PIC16F1827;
 *          - **Concorrência segura:** estados compartilhados com ISRs usam @c volatile e blocos
 *            multi-byte no loop principal são protegidos salvando e restaurando @c GIE;
 *          - **Frenagem e proteção:** PWM = 0 com Dir inalterado (IN1 != IN2) aplica freio
 *            curto (*short brake*) no TB6612FNG. Uma janela de inércia de 50 ms contabiliza
 *            o deslizamento após o corte e descarta vibrações posteriores;
 *          - **Referência dos comparadores:** FVR configurado em 2x (2,048 V) alimenta a
 *            entrada não-inversora de CMP1 (S3) e CMP2 (S4). Como o A3144 conduz abaixo
 *            de 0,4 V e sobe a ~5 V em repouso, pino < 2,048 V leva CxOUT = 1 (ativo).
 *
 * @note **Manutenção (MCC):** Os drivers CMP1 e CMP2 gerados pelo MCC não possuem hook nativo
 *       de callback. Este módulo utiliza @c CMP1_SetInterruptHandler() e @c CMP2_SetInterruptHandler(),
 *       adicionados via patch manual (<tt>[PATCH-MOVIMENTACAO]</tt>) em @c cmp1.c/h e @c cmp2.c/h.
 */

#include "movimentacao.h"
#include "mcc_generated_files/mcc.h"

/* ============================================================================
 * CONSTANTES PRIVADAS E MACROS DE HARDWARE
 * ============================================================================ */

#define MOV_VEL_PULSOS_BLOCO     4U     /**< Número mínimo de bordas para fechar um bloco de medição de velocidade. */
#define MOV_VEL_N_MAX            7U     /**< Teto de bordas por bloco (evita overflow de 16 bits no numerador: 7 * 8372 < 65535). */
#define MOV_VEL_K                ((uint16_t)((PERCURSO_TOTAL_MM * 10000UL) / PULSOS_PERCURSO_TOTAL)) /**< Fator de escala inteiro para cálculo de velocidade em 0,1 mm/s: (180 * 10 * 1000) / 215 = 8372. */

#define MOV_TIMEOUT_VEL_MS       400U   /**< Tempo limite (ms) sem pulsos com o motor ligado para zerar a velocidade. */
#define MOV_JANELA_INERCIA_MS    50U    /**< Janela de tempo (ms) após o corte do PWM para contabilizar pulsos por inércia. */
#define MOV_FVR_ESTABILIZACAO_US 100U   /**< Atraso (us) de assentamento da tensão FVR antes da leitura dos comparadores CMPx. */

#define DIR_SUBIR()              IO_RA7_SetHigh()   /**< Configura o pino Dir (RA7 = 1) da ponte H para o sentido ascendente. */
#define DIR_DESCER()             IO_RA7_SetLow()    /**< Configura o pino Dir (RA7 = 0) da ponte H para o sentido descendente. */

#define S1_ATIVO()               (IO_RB0_GetValue() == 0) /**< Leitura instantânea do sensor Hall S1 (térreo, RB0 com pull-up, ativo em nível baixo). */
#define S2_ATIVO()               (IO_RB3_GetValue() == 0) /**< Leitura instantânea do sensor Hall S2 (andar 1, RB3 com pull-up, ativo em nível baixo). */
#define S3_ATIVO()               (CMP1_GetOutputStatus()) /**< Leitura instantânea do sensor Hall S3 (andar 2, comparador CMP1 vs FVR 2,048 V, ativo em nível alto). */
#define S4_ATIVO()               (CMP2_GetOutputStatus()) /**< Leitura instantânea do sensor Hall S4 (topo, comparador CMP2 vs FVR 2,048 V, ativo em nível alto). */

#define MOV_ENTRAR_CRITICA(v)    do { (v) = (uint8_t)INTCONbits.GIE; INTCONbits.GIE = 0; } while (0) /**< Salva o estado atual de GIE em @p v e desabilita interrupções globais (seção crítica reentrante). */
#define MOV_SAIR_CRITICA(v)      do { if (v) { INTCONbits.GIE = 1; } } while (0) /**< Restaura o estado anterior de GIE salvo em @p v ao sair da seção crítica. */

/* ============================================================================
 * ESTADO PRIVADO (COMPARTILHADO COM ISRs => VOLATILE)
 * ============================================================================ */

static volatile uint8_t  s_tmr0Ant;         /**< Última leitura do TMR0 para cálculo de delta. */
static volatile uint16_t s_pulsos;          /**< Bordas acumuladas do encoder, saturadas em [0, 215]. */
static volatile bool     s_subindo;         /**< Espelho lógico do pino Dir (@c true = subindo, @c false = descendo). */
static volatile uint8_t  s_estadoMotor;     /**< Estado atual do motor para telemetria (0 = parado, 2 = descendo, 3 = subindo). */
static volatile uint8_t  s_ultimoAndar;     /**< Último andar detectado pelos sensores Hall (0..3). */
static volatile uint8_t  s_andarAlvo;       /**< Andar-alvo de uso único (@c ANDAR_INVALIDO = sem alvo). */
static volatile bool     s_chegouDestino;   /**< Flag de chegada levantada na ISR do sensor ou na definição de alvo já atingido. */
static volatile bool     s_paradaProtecao;  /**< Flag de corte do motor por proteção de fim de curso (S1 ou S4). */
static volatile bool     s_referenciado;    /**< Indica se S1 já calibrou o zero físico em 0 mm (@c true). */

static volatile uint16_t s_ms;                  /**< Relógio livre de 1 ms (wrap natural de 16 bits). */
static volatile uint16_t s_msParada;            /**< Instante (ms) do corte de PWM (início da janela de inércia). */
static volatile bool     s_janelaInercia;       /**< Indica se pulsos pós-parada ainda são aceitos (@c true). */
static volatile uint16_t s_msUltPulso;          /**< Instante (ms) do último pulso de encoder medido. */
static volatile uint16_t s_acumDtMs;            /**< Tempo acumulado (ms) do bloco de velocidade em formação. */
static volatile uint8_t  s_acumN;               /**< Pulsos acumulados do bloco de velocidade em formação. */
static volatile bool     s_aguardaPrimeiroPulso;/**< Descarta o intervalo morto mecânico inicial na partida do motor. */
static volatile uint8_t  s_blocoN;              /**< Total de pulsos do último bloco de velocidade fechado. */
static volatile uint16_t s_blocoDtMs;           /**< Duração (ms) do último bloco de velocidade fechado. */
static volatile bool     s_blocoNovo;           /**< Sinaliza bloco de velocidade pronto para cálculo no loop principal. */

static volatile uint8_t  s_posicaoMm;           /**< Altura convertida em milímetros (0..180). */
static volatile uint16_t s_velocidadeDeciMmS;   /**< Velocidade calculada em 0,1 mm/s (0..511). */

/* ============================================================================
 * FUNCOES PRIVADAS DE CONTROLE E ODOMETRIA
 * ============================================================================ */

/**
 * @brief Incorpora ao contador @c s_pulsos os pulsos acumulados no TMR0 desde a última leitura.
 * @details Alimenta também os acumuladores de tempo e pulsos para o cálculo de velocidade.
 *          Deve executar exclusivamente em contexto atômico (ISR ou com @c GIE = 0). A diferença
 *          em @c uint8_t trata o estouro de 8 bits do TMR0 automaticamente, e o deslocamento
 *          (<tt>delta << 1</tt>) converte pulsos de descida em bordas (215 bordas = percurso total).
 *          Com o motor parado, pulsos só são aceitos dentro dos 50 ms da janela de inércia.
 */
static void Mov_SincronizarEncoder(void)
{
    uint8_t  atual = TMR0_ReadTimer();
    uint8_t  delta = (uint8_t)(atual - s_tmr0Ant);
    uint16_t p;
    uint8_t  n;

    if (delta == 0U)
    {
        return;                                     /* Nenhum pulso novo desde a ultima leitura */
    }
    s_tmr0Ant = atual;

    /* O TMR0 conta apenas bordas de descida; multiplica por 2 para obter bordas totais */
    delta = (uint8_t)(delta << 1);

    /* Descarta pulsos causados por vibracao apos expirar a janela de inercia */
    if (s_estadoMotor == MOTOR_PARADO)
    {
        if ((!s_janelaInercia) || ((uint16_t)(s_ms - s_msParada) > MOV_JANELA_INERCIA_MS))
        {
            s_janelaInercia = false;
            return;
        }
    }

    /* Atualiza o contador de posicao com saturacao nos limites fisicos [0, 215] */
    p = s_pulsos;
    if (s_subindo)
    {
        p = (uint16_t)(p + delta);
        if (p > PULSOS_PERCURSO_TOTAL)
        {
            p = PULSOS_PERCURSO_TOTAL;
        }
    }
    else
    {
        p = (delta >= p) ? 0U : (uint16_t)(p - delta);
    }
    s_pulsos = p;

    /* Acumula amostras de velocidade apenas enquanto o motor estiver energizado */
    if (s_estadoMotor == MOTOR_PARADO)
    {
        return;
    }
    if (s_aguardaPrimeiroPulso)
    {
        s_aguardaPrimeiroPulso = false;             /* Primeiro pulso apenas marca t0 da partida */
        s_msUltPulso = s_ms;
        return;
    }

    n = (delta > MOV_VEL_N_MAX) ? (uint8_t)MOV_VEL_N_MAX : delta;
    s_acumDtMs = (uint16_t)(s_acumDtMs + (uint16_t)(s_ms - s_msUltPulso));
    s_msUltPulso = s_ms;
    s_acumN = (uint8_t)(s_acumN + n);

    /* Fecha um bloco de medicao ao atingir o minimo de bordas configurado */
    if (s_acumN >= MOV_VEL_PULSOS_BLOCO)
    {
        s_blocoN     = (s_acumN > MOV_VEL_N_MAX) ? (uint8_t)MOV_VEL_N_MAX : s_acumN;
        s_blocoDtMs  = s_acumDtMs;
        s_blocoNovo  = true;
        s_acumN      = 0U;
        s_acumDtMs   = 0U;
    }
}

/**
 * @brief Zera os acumuladores do bloco de velocidade na partida ou parada do motor.
 * @details Marca @c s_aguardaPrimeiroPulso para que o atraso mecânico inicial antes do
 *          primeiro pulso não distorça a primeira leitura de velocidade.
 * @pre Deve ser chamada dentro de seção crítica (@c GIE = 0).
 */
static void Mov_ReiniciarMedicaoVelocidade(void)
{
    s_aguardaPrimeiroPulso = true;
    s_acumN       = 0U;
    s_acumDtMs    = 0U;
    s_blocoNovo   = false;
    s_msUltPulso  = s_ms;
}

/**
 * @brief Zera o ciclo útil do PWM3 e coloca o motor em estado parado.
 * @details Como o pino Dir permanece inalterado (IN1 != IN2) enquanto PWM = 0, o driver
 *          TB6612FNG entra em freio curto (*short brake*). A janela de inércia de 50 ms só
 *          é aberta na transição ligado -> parado, evitando reaberturas em chamadas repetidas.
 */
static void Mov_CortarPWM(void)
{
    PWM3_LoadDutyValue(0U);
    if (s_estadoMotor != MOTOR_PARADO)
    {
        s_msParada = s_ms;
        s_janelaInercia = true;
    }
    s_estadoMotor = MOTOR_PARADO;
}

/**
 * @brief Núcleo comum de acionamento do motor com intertravamentos de segurança.
 * @details Dentro de seção crítica (@c GIE = 0), sincroniza o encoder no sentido anterior e
 *          aplica as regras: @p duty == 0 executa parada imediata; reversão direta com o motor
 *          girando ou partida contra fim de curso já ativo (S4 subindo / S1 descendo) são
 *          recusadas. Na partida a partir do repouso, garante PWM = 0 antes de comutar Dir.
 * @param subir Sentido de acionamento (@c true para subir, @c false para descer).
 * @param duty Ciclo útil de 10 bits a aplicar no PWM3 (0 para parar, ou saturado entre
 *             @c PWM_DUTY_MIN e @c PWM_DUTY_MAX).
 * @return @c true se o comando foi aceito e executado; @c false se bloqueado por intertravamento.
 */
static bool Mov_Acionar(bool subir, uint16_t duty)
{
    bool    aceito = false;
    uint8_t gie;

    MOV_ENTRAR_CRITICA(gie);

    if (duty == 0U)
    {
        Mov_SincronizarEncoder();
        Mov_CortarPWM();
        Mov_ReiniciarMedicaoVelocidade();
        aceito = true;
    }
    else
    {
        /* Satura o ciclo util dentro da faixa operacional segura da ponte H */
        if (duty < PWM_DUTY_MIN) { duty = PWM_DUTY_MIN; }
        if (duty > PWM_DUTY_MAX) { duty = PWM_DUTY_MAX; }

        Mov_SincronizarEncoder();                   /* Fecha contagem antes de eventual troca */

        if ((s_estadoMotor != MOTOR_PARADO) && (s_subindo != subir))
        {
            aceito = false;                         /* Recusa inversao sem parada previa     */
        }
        else if (subir && S4_ATIVO())
        {
            aceito = false;                         /* Bloqueia subida no fim de curso S4     */
        }
        else if ((!subir) && S1_ATIVO())
        {
            aceito = false;                         /* Bloqueia descida no fim de curso S1    */
        }
        else
        {
            if (s_estadoMotor == MOTOR_PARADO)
            {
                /* Zera PWM antes de alterar Dir para evitar transitorio de corrente */
                PWM3_LoadDutyValue(0U);
                if (subir) { DIR_SUBIR(); } else { DIR_DESCER(); }
                s_subindo = subir;
                g_elevador.direcaoAtual = subir ? 1U : 0U;
                s_paradaProtecao = false;
                Mov_ReiniciarMedicaoVelocidade();
            }
            PWM3_LoadDutyValue(duty);
            s_estadoMotor = subir ? (uint8_t)MOTOR_SUBINDO : (uint8_t)MOTOR_DESCENDO;
            aceito = true;
        }
    }

    MOV_SAIR_CRITICA(gie);
    return aceito;
}

/* ============================================================================
 * CALLBACKS DAS INTERRUPCOES DOS SENSORES HALL (CONTEXTO DE ISR)
 * ============================================================================ */

/**
 * @brief Callback da interrupção IOCBF0 (sensor Hall S1 / térreo em RB0).
 * @details Filtra a borda de ativação do sensor (aproximação do ímã) e delega o
 *          tratamento para SENSORES_NotificarAndarISR().
 */
static void Mov_ISR_S1(void)
{
    if (S1_ATIVO()) { SENSORES_NotificarAndarISR(0U); }
}

/**
 * @brief Callback da interrupção IOCBF3 (sensor Hall S2 / andar 1 em RB3).
 * @details Filtra a borda de ativação do sensor (aproximação do ímã) e delega o
 *          tratamento para SENSORES_NotificarAndarISR().
 */
static void Mov_ISR_S2(void)
{
    if (S2_ATIVO()) { SENSORES_NotificarAndarISR(1U); }
}

/**
 * @brief Callback da interrupção do comparador CMP1 (sensor Hall S3 / andar 2 em RA0).
 * @details Filtra a borda de ativação do comparador e delega o tratamento para
 *          SENSORES_NotificarAndarISR().
 */
static void Mov_ISR_S3(void)
{
    if (S3_ATIVO()) { SENSORES_NotificarAndarISR(2U); }
}

/**
 * @brief Callback da interrupção do comparador CMP2 (sensor Hall S4 / topo em RA1).
 * @details Filtra a borda de ativação do comparador e delega o tratamento para
 *          SENSORES_NotificarAndarISR().
 */
static void Mov_ISR_S4(void)
{
    if (S4_ATIVO()) { SENSORES_NotificarAndarISR(3U); }
}

/* ============================================================================
 * IMPLEMENTACAO DO CONTRATO COM projeto_config.h
 * ============================================================================ */

/**
 * @brief Rotina central de atendimento à detecção de andar.
 * @details Chamada pelas ISRs dos sensores ou pela rede de segurança por polling.
 *          Executa com @c GIE = 0 em ordem estrita de prioridade:
 *          1. Corta o PWM imediatamente se houver fim de curso ou chegada no alvo;
 *          2. Fecha a contagem do encoder;
 *          3. Recalibra o zero físico (*homing*) ao atingir S1;
 *          4. Atualiza flags de chegada, proteção e evento (@c g_eventoSensorAndar).
 * @param andarDetectado Índice do andar detectado (0..@c TOTAL_ANDARES - 1).
 */
void SENSORES_NotificarAndarISR(uint8_t andarDetectado)
{
    bool fimDeCurso = false;
    bool noAlvo     = false;

    if (andarDetectado >= TOTAL_ANDARES)
    {
        return;
    }

    if (s_estadoMotor != MOTOR_PARADO)
    {
        fimDeCurso = ((andarDetectado == ANDAR_TERREO) && (!s_subindo)) ||
        ((andarDetectado == ANDAR_TOPO)   && (s_subindo));
        noAlvo     = (andarDetectado == s_andarAlvo);
        if (fimDeCurso || noAlvo)
        {
            Mov_CortarPWM();                        /* Prioridade maxima: frenagem imediata */
            Mov_ReiniciarMedicaoVelocidade();
        }
    }

    Mov_SincronizarEncoder();                       /* Fecha pulsos antes de zerar em S1    */

    s_ultimoAndar = andarDetectado;
    g_elevador.ultimoAndar = andarDetectado;

    /* Homing automatico: ao tocar S1 (terreo), zera odometria e valida referencia */
    if (andarDetectado == ANDAR_TERREO)
    {
        s_pulsos = 0U;
        s_posicaoMm = 0U;
        s_referenciado = true;
        g_elevador.pulsosEncoder = 0U;
        g_elevador.posicaoMm = 0U;
    }

    if (noAlvo)
    {
        s_chegouDestino = true;
        s_andarAlvo = ANDAR_INVALIDO;               /* Consome o alvo (uso unico)           */
    }
    if (fimDeCurso)
    {
        s_paradaProtecao = true;
    }

    g_eventoSensorAndar = true;
}

/**
 * @brief Wrapper do contrato global para inicialização do hardware de movimentação.
 * @details Delega a inicialização para Movimentacao_Init().
 */
void HARDWARE_Inicializar(void)
{
    Movimentacao_Init();
}

/**
 * @brief Wrapper do contrato global para acionamento do motor.
 * @details Delega o acionamento para Mov_Acionar(), descartando o retorno booleano.
 * @param subir Sentido de acionamento (@c true para subir, @c false para descer).
 * @param duty10Bits Ciclo útil de 10 bits para o PWM3.
 */
void MOTOR_Acionar(bool subir, uint16_t duty10Bits)
{
    (void)Mov_Acionar(subir, duty10Bits);
}

/**
 * @brief Wrapper do contrato global para parada imediata do motor.
 * @details Delega a parada para Movimentacao_Parar().
 */
void MOTOR_Parar(void)
{
    Movimentacao_Parar();
}

/**
 * @brief Wrapper do contrato global para atualização periódica de posição e velocidade.
 * @details Delega o processamento periódico para Movimentacao_Atualizar().
 */
void SENSORES_AtualizarPosicaoVelocidade(void)
{
    Movimentacao_Atualizar();
}

/* ============================================================================
 * API PUBLICA DO MODULO (movimentacao.h)
 * ============================================================================ */

/**
 * @brief Inicializa o módulo de movimentação após SYSTEM_Initialize().
 * @details Aguarda o assentamento da referência interna FVR (~100 us) para garantir leitura
 *          estável nos comparadores CMP1/CMP2, coloca PWM3 e Dir em repouso, vincula os
 *          handlers de interrupção dos sensores, limpa flags pendentes geradas no boot e
 *          detecta se a cabine já inicia posicionada sobre algum andar.
 */
void Movimentacao_Init(void)
{
    uint8_t gie;
    uint8_t andar;
    uint8_t tentativas;

    /* Aguarda estabilizacao da FVR (2,048 V) que alimenta CMP1 e CMP2 */
    for (tentativas = 0U; (tentativas < 20U) && (!FVR_IsOutputReady()); tentativas++)
    {
        __delay_us(10);
    }
    __delay_us(MOV_FVR_ESTABILIZACAO_US);

    MOV_ENTRAR_CRITICA(gie);

    /* Coloca atuadores e variaveis internas em estado seguro de repouso */
    PWM3_LoadDutyValue(0U);
    DIR_DESCER();
    s_subindo        = false;
    s_estadoMotor    = MOTOR_PARADO;
    s_andarAlvo      = ANDAR_INVALIDO;
    s_chegouDestino  = false;
    s_paradaProtecao = false;
    s_referenciado   = false;
    s_pulsos         = 0U;
    s_posicaoMm      = 0U;
    s_velocidadeDeciMmS = 0U;
    s_ms             = 0U;
    s_msParada       = 0U;
    s_janelaInercia  = false;
    s_blocoN         = 0U;
    s_blocoDtMs      = 0U;
    Mov_ReiniciarMedicaoVelocidade();
    s_tmr0Ant        = TMR0_ReadTimer();
    g_elevador.direcaoAtual = 0U;

    /* Registra os callbacks das ISRs dos quatro sensores de andar */
    IOCBF0_SetInterruptHandler(Mov_ISR_S1);
    IOCBF3_SetInterruptHandler(Mov_ISR_S2);
    CMP1_SetInterruptHandler(Mov_ISR_S3);
    CMP2_SetInterruptHandler(Mov_ISR_S4);

    #if (MOV_REGISTRAR_TMR4_PROPRIO != 0U)
    TMR4_SetInterruptHandler(Movimentacao_Tick1ms);
    #endif

    /* Limpa flags residuais disparadas durante a configuracao dos perifericos */
    IOCBFbits.IOCBF0 = 0;
    IOCBFbits.IOCBF3 = 0;
    PIR2bits.C1IF = 0;
    PIR2bits.C2IF = 0;

    /* Leitura inicial dos sensores para identificar andar de partida */
    andar = Movimentacao_AndarPeloSensor();
    if (andar == ANDAR_TERREO)
    {
        s_ultimoAndar  = ANDAR_TERREO;              /* Em S1: zero calibrado com precisao   */
        s_pulsos       = 0U;
        s_referenciado = true;
    }
    else if (andar != ANDAR_INVALIDO)
    {
        /* Em andar intermediario/topo: estima pulsos nominais ate passar por S1 */
        s_ultimoAndar = andar;
        s_pulsos = (uint16_t)(((uint16_t)andar * PULSOS_PERCURSO_TOTAL) / (TOTAL_ANDARES - 1U));
    }
    else
    {
        s_ultimoAndar = ANDAR_TERREO;               /* Entre andares: aguarda homing em S1  */
    }

    g_elevador.ultimoAndar       = s_ultimoAndar;
    g_elevador.pulsosEncoder     = s_pulsos;
    g_elevador.posicaoMm         = 0U;
    g_elevador.velocidadeDeciMmS = 0U;

    MOV_SAIR_CRITICA(gie);
}

/**
 * @brief Gancho de 1 ms executado na ISR do TMR4.
 * @details Incrementa o contador de tempo interno (@c s_ms) e sincroniza o TMR0 periodicamente
 *          para impedir que o contador de 8 bits estoure antes de ser lido pelo loop principal.
 */
void Movimentacao_Tick1ms(void)
{
    s_ms++;
    Mov_SincronizarEncoder();
}

/**
 * @brief Tarefa periódica não-bloqueante do loop principal.
 * @details Estruturada em três fases:
 *          1. **Seção crítica curta:** executa rede de segurança por polling (caso uma borda
 *             de ISR tenha sido perdida por ruído) e captura retrato atômico dos contadores;
 *          2. **Cálculo livre (@c GIE ativo):** executa multiplicações e divisões de 16 bits
 *             para obter altura (mm) e velocidade (0,1 mm/s) sem bloquear interrupções;
 *          3. **Publicação atômica:** atualiza @c g_elevador, preservando eventual recalibração
 *             ocorrida em S1 durante a etapa 2.
 */
void Movimentacao_Atualizar(void)
{
    uint8_t  gie;
    uint16_t pulsos;
    uint16_t msAgora;
    uint16_t msUltimo;
    uint8_t  movendo;
    uint8_t  blocoN   = 0U;
    uint16_t blocoDt  = 0U;
    bool     temBloco = false;
    uint8_t  posMm;
    uint16_t vel;

    /* Fase 1: rede de seguranca por polling e captura atomica das variaveis da ISR */
    MOV_ENTRAR_CRITICA(gie);

    if (s_estadoMotor != MOTOR_PARADO)
    {
        if (s_subindo && S4_ATIVO())
        {
            SENSORES_NotificarAndarISR(ANDAR_TOPO);
        }
        else if ((!s_subindo) && S1_ATIVO())
        {
            SENSORES_NotificarAndarISR(ANDAR_TERREO);
        }
        else if ((s_andarAlvo < TOTAL_ANDARES) && Movimentacao_SensorAtivo(s_andarAlvo))
        {
            SENSORES_NotificarAndarISR(s_andarAlvo);
        }
        else
        {
            /* Nenhum fim de curso ou alvo atingido neste ciclo */
        }
    }

    Mov_SincronizarEncoder();
    pulsos   = s_pulsos;
    msAgora  = s_ms;
    msUltimo = s_msUltPulso;
    movendo  = s_estadoMotor;
    if (s_blocoNovo)
    {
        blocoN   = s_blocoN;
        blocoDt  = s_blocoDtMs;
        temBloco = true;
        s_blocoNovo = false;
    }

    MOV_SAIR_CRITICA(gie);

    /* Fase 2: conversoes matematicas fora da secao critica (GIE habilitado).
     * Altura arredondada: mm = (pulsos * 180 + 107) / 215 (max 38700 -> cabe em 16 bits) */
    posMm = (uint8_t)(((uint16_t)(pulsos * PERCURSO_TOTAL_MM) + (PULSOS_PERCURSO_TOTAL / 2U))
    / PULSOS_PERCURSO_TOTAL);
    if (posMm > PERCURSO_TOTAL_MM)
    {
        posMm = (uint8_t)PERCURSO_TOTAL_MM;
    }

    vel = s_velocidadeDeciMmS;
    if (movendo == MOTOR_PARADO)
    {
        vel = 0U;
    }
    else
    {
        if (temBloco && (blocoDt != 0U))
        {
            vel = (uint16_t)(((uint16_t)blocoN * MOV_VEL_K) / blocoDt);
            if (vel > VELOCIDADE_MAX_DECIMM_S)
            {
                vel = VELOCIDADE_MAX_DECIMM_S;
            }
        }
        if ((uint16_t)(msAgora - msUltimo) > MOV_TIMEOUT_VEL_MS)
        {
            vel = 0U;                               /* Timeout sem pulsos: eixo travado */
        }
    }

    /* Fase 3: publicacao atomica dos resultados no contrato global g_elevador */
    MOV_ENTRAR_CRITICA(gie);
    s_posicaoMm = posMm;
    s_velocidadeDeciMmS = vel;
    if (s_pulsos == pulsos)                         /* Evita sobrescrever homing recente em S1 */
    {
        g_elevador.pulsosEncoder = pulsos;
        g_elevador.posicaoMm     = posMm;
    }
    g_elevador.velocidadeDeciMmS = vel;
    g_elevador.ultimoAndar       = s_ultimoAndar;
    MOV_SAIR_CRITICA(gie);
}

/**
 * @brief Aciona o motor no sentido pedido com o ciclo útil padrão (@c PWM_DUTY_PADRAO).
 * @param subir Sentido de acionamento (@c true para subir, @c false para descer).
 * @return @c true se o acionamento foi aceito; @c false se bloqueado por intertravamento.
 */
bool Movimentacao_Mover(bool subir)
{
    return Mov_Acionar(subir, PWM_DUTY_PADRAO);
}

/**
 * @brief Interrompe o movimento aplicando freio curto (duty = 0).
 */
void Movimentacao_Parar(void)
{
    (void)Mov_Acionar(s_subindo, 0U);
}

/**
 * @brief Programa o andar-alvo para parada automática via interrupção do sensor Hall.
 * @details Limpa flags anteriores de chegada/proteção; se a cabine já estiver sobre o sensor
 *          do andar pedido, corta o motor imediatamente e retorna @c true sem iniciar viagem.
 * @param andar Índice do andar de destino (0..@c TOTAL_ANDARES - 1).
 * @return @c true se a cabine já estava posicionada sobre o sensor do andar pedido;
 *         @c false caso contrário.
 */
bool Movimentacao_DefinirAndarAlvo(uint8_t andar)
{
    bool    jaNoAndar = false;
    uint8_t gie;

    MOV_ENTRAR_CRITICA(gie);

    s_chegouDestino  = false;
    s_paradaProtecao = false;

    if (andar >= TOTAL_ANDARES)
    {
        s_andarAlvo = ANDAR_INVALIDO;
    }
    else
    {
        s_andarAlvo = andar;
        if (Movimentacao_SensorAtivo(andar))
        {
            if (s_estadoMotor != MOTOR_PARADO)
            {
                Mov_CortarPWM();
                Mov_ReiniciarMedicaoVelocidade();
            }
            s_chegouDestino = true;
            s_andarAlvo = ANDAR_INVALIDO;           /* Alvo consumido imediatamente         */
            jaNoAndar = true;
        }
    }

    MOV_SAIR_CRITICA(gie);
    return jaNoAndar;
}

/**
 * @brief Remove qualquer alvo pendente; o motor só para nos fins de curso ou por comando.
 */
void Movimentacao_LimparAndarAlvo(void)
{
    s_andarAlvo = ANDAR_INVALIDO;                   /* Escrita de 8 bits: atomica no PIC16  */
}

/**
 * @brief Retorna o andar-alvo ativo ou @c ANDAR_INVALIDO caso nenhum esteja configurado.
 * @return Índice do andar-alvo configurado (0..3) ou @c ANDAR_INVALIDO.
 */
uint8_t Movimentacao_GetAndarAlvo(void)
{
    return s_andarAlvo;
}

/**
 * @brief Lê e limpa atomicamente a flag de chegada ao destino (consumo único).
 * @return @c true se houve chegada confirmada desde a última leitura; @c false caso contrário.
 */
bool Movimentacao_ConsumirChegada(void)
{
    bool    r;
    uint8_t gie;

    MOV_ENTRAR_CRITICA(gie);
    r = s_chegouDestino;
    s_chegouDestino = false;
    MOV_SAIR_CRITICA(gie);
    return r;
}

/**
 * @brief Lê e limpa atomicamente a flag de parada por proteção de fim de curso.
 * @return @c true se houve parada por fim de curso desde a última leitura; @c false caso contrário.
 */
bool Movimentacao_ConsumirParadaProtecao(void)
{
    bool    r;
    uint8_t gie;

    MOV_ENTRAR_CRITICA(gie);
    r = s_paradaProtecao;
    s_paradaProtecao = false;
    MOV_SAIR_CRITICA(gie);
    return r;
}

/**
 * @brief Consulta o estado instantâneo do sensor Hall correspondente ao índice (0..3).
 * @param andar Índice do andar a ser consultado (0..3).
 * @return @c true se o sensor do andar estiver ativo; @c false caso contrário ou índice inválido.
 */
bool Movimentacao_SensorAtivo(uint8_t andar)
{
    bool ativo = false;

    switch (andar)
    {
        case 0U: ativo = S1_ATIVO(); break;
        case 1U: ativo = S2_ATIVO(); break;
        case 2U: ativo = S3_ATIVO(); break;
        case 3U: ativo = S4_ATIVO(); break;
        default: break;
    }
    return ativo;
}

/**
 * @brief Verifica diretamente se o sensor do térreo (S1) está ativo.
 * @return @c true se S1 estiver ativo; @c false caso contrário.
 */
bool Movimentacao_S1Ativo(void)
{
    return S1_ATIVO();
}

/**
 * @brief Varre os quatro sensores e retorna o andar ativo ou @c ANDAR_INVALIDO se entre andares.
 * @return Índice do andar detectado (0..3) ou @c ANDAR_INVALIDO.
 */
uint8_t Movimentacao_AndarPeloSensor(void)
{
    uint8_t a;

    for (a = 0U; a < TOTAL_ANDARES; a++)
    {
        if (Movimentacao_SensorAtivo(a))
        {
            return a;
        }
    }
    return ANDAR_INVALIDO;
}

/**
 * @brief Indica se o motor está energizado (subindo ou descendo).
 * @return @c true se o motor estiver em movimento; @c false caso contrário.
 */
bool Movimentacao_EmMovimento(void)
{
    return (s_estadoMotor != MOTOR_PARADO);
}

/**
 * @brief Indica se o zero físico de posição já foi calibrado por S1.
 * @return @c true se a posição de referência já foi calibrada; @c false caso contrário.
 */
bool Movimentacao_Referenciado(void)
{
    return s_referenciado;
}

/**
 * @brief Retorna o último andar detectado pelos sensores Hall (0..3).
 * @return Índice do último andar detectado (0..3).
 */
uint8_t Movimentacao_GetUltimoAndar(void)
{
    return s_ultimoAndar;
}

/**
 * @brief Retorna a altura calculada da cabine em milímetros (0..180).
 * @return Posição vertical atual em milímetros (0..180).
 */
uint8_t Movimentacao_GetPosicaoMm(void)
{
    return s_posicaoMm;
}

/**
 * @brief Retorna de forma atômica (16 bits) a velocidade atual em décimos de mm/s.
 * @return Velocidade atual em 0,1 mm/s (0..511).
 */
uint16_t Movimentacao_GetVelocidadeDeciMmS(void)
{
    uint16_t v;
    uint8_t  gie;

    MOV_ENTRAR_CRITICA(gie);
    v = s_velocidadeDeciMmS;
    MOV_SAIR_CRITICA(gie);
    return v;
}

/**
 * @brief Retorna de forma atômica (16 bits) a contagem de bordas do encoder (0..215).
 * @return Contagem acumulada de bordas do encoder (0..215).
 */
uint16_t Movimentacao_GetPulsos(void)
{
    uint16_t p;
    uint8_t  gie;

    MOV_ENTRAR_CRITICA(gie);
    p = s_pulsos;
    MOV_SAIR_CRITICA(gie);
    return p;
}

/**
 * @brief Retorna o estado atual do motor codificado para telemetria (0, 2 ou 3).
 * @return Estado do motor no tipo @ref EstadoMotorSerial_t.
 */
EstadoMotorSerial_t Movimentacao_GetEstadoMotorSerial(void)
{
    return (EstadoMotorSerial_t)s_estadoMotor;
}

/**
 * @brief Retorna o sentido do último comando de movimento.
 * @return @c true se o sentido configurado for subindo; @c false se descendo.
 */
bool Movimentacao_GetDirecaoSubindo(void)
{
    return s_subindo;
}

/**
 * @brief Preenche uma estrutura @ref MovimentacaoSnapshot_t com todos os dados de odometria e estado.
 * @details Executa a cópia dentro de uma única seção crítica, garantindo consistência temporal
 *          entre os campos durante a montagem dos pacotes de telemetria. Se @p destino for nulo,
 *          a função retorna sem realizar alterações.
 * @param[out] destino Ponteiro para a estrutura @ref MovimentacaoSnapshot_t de destino.
 */
void Movimentacao_GetSnapshot(MovimentacaoSnapshot_t *destino)
{
    uint8_t gie;

    if (destino == 0)
    {
        return;
    }
    MOV_ENTRAR_CRITICA(gie);
    destino->ultimoAndar       = s_ultimoAndar;
    destino->estadoMotor       = s_estadoMotor;
    destino->posicaoMm         = s_posicaoMm;
    destino->velocidadeDeciMmS = s_velocidadeDeciMmS;
    destino->pulsos            = s_pulsos;
    destino->referenciado      = s_referenciado;
    MOV_SAIR_CRITICA(gie);
}
