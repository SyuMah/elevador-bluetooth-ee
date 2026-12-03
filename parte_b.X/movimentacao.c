/**
 * @file movimentacao.c
 * @brief Módulo de Movimentação e Sensoriamento: ponte H, sensores Hall, encoder, posição e velocidade.
 *
 * @details
 * Decisões de projeto:
 *  - **Encoder**: o TMR0 conta em hardware as bordas de descida de RA4 (T0CKI). O módulo
 *    lê o TMR0 e acumula a diferença (uint8_t, com wrap natural) em @c s_pulsos, somando ou
 *    subtraindo conforme o sentido (Dir). A sincronização é feita sempre que o sentido pode
 *    mudar ou o valor é usado (comando de motor, ISR de sensor, tick de 1 ms, Atualizar),
 *    portanto nenhum pulso é contado no sentido errado.
 *  - **ISRs enxutas**: nas ISRs só há comparações, somas de 8/16 bits e acessos a registradores.
 *    A conversão pulsos->mm (divisão) e velocidade (divisão) ficam em Movimentacao_Atualizar().
 *  - **Velocidade**: média de blocos de 4 pulsos (tempo medido pelo tick de 1 ms):
 *    v[dmm/s] = N * 8372 / dt[ms], onde 8372 = 180 mm * 10 * 1000 / 215 pulsos.
 *  - **Concorrência**: variáveis compartilhadas são @c volatile; leituras/escritas multi-byte
 *    no loop principal ocorrem com GIE desabilitado (salva e restaura o estado anterior).
 *  - **Parada**: PWM = 0 com IN1 != IN2 coloca o TB6612FNG em freio curto (parada rápida).
 *    Nos fins de curso o hardware (D1/D2 + BC547) também força IN1 = IN2 = 0 (stop).
 *  - **Sem float/double**.
 *  - **Referência dos comparadores**: FVR (FVRCON: CDAFVR = 2x => 2,048 V) ligada à entrada
 *    positiva de CMP1/CMP2. O A3144 em condução fica abaixo de 0,4 V e solto vai a ~5 V, logo o
 *    limiar de 2,048 V fica longe dos dois níveis. A lógica não muda em relação ao DAC: pino abaixo
 *    do limiar => CxOUT = 1 => sensor ativo.
 *  - **Janela de inércia do encoder**: com o motor parado só são contados pulsos nos
 *    MOV_JANELA_INERCIA_MS ms seguintes ao corte (inércia da cabine). Depois disso o TMR0 continua
 *    sendo lido, mas os pulsos são descartados (ruído/vibração não alteram a posição).
 *
 * @note Os comparadores do MCC desta versão não têm hook de callback. Este módulo usa
 *       CMP1_SetInterruptHandler()/CMP2_SetInterruptHandler(), adicionadas por um patch mínimo
 *       (marcado com [PATCH-MOVIMENTACAO]) em cmp1.c/h e cmp2.c/h. Se o MCC for regenerado,
 *       o patch precisa ser reaplicado.
 */

#include "movimentacao.h"
#include "mcc_generated_files/mcc.h"

/* ============================================================================
 * CONSTANTES PRIVADAS
 * ============================================================================ */

/** @brief Pulsos por bloco de medição de velocidade. */
#define MOV_VEL_PULSOS_BLOCO    4U

/** @brief Máximo de pulsos por bloco (evita estouro de 16 bits em N * MOV_VEL_K: 7 * 8372 = 58604). */
#define MOV_VEL_N_MAX           7U

/** @brief Décimos de mm por pulso x 1000: (180 mm * 10 * 1000) / 215 = 8372. */
#define MOV_VEL_K               ((uint16_t)((PERCURSO_TOTAL_MM * 10000UL) / PULSOS_PERCURSO_TOTAL))

/** @brief Sem pulsos por este tempo com o motor ligado => velocidade indicada = 0. */
#define MOV_TIMEOUT_VEL_MS      400U

/** @brief Após o corte do PWM, pulsos do encoder ainda são aceitos por este tempo (inércia da cabine). */
#define MOV_JANELA_INERCIA_MS   50U

/** @brief Tempo de assentamento da FVR antes da primeira leitura dos comparadores (conservador). */
#define MOV_FVR_ESTABILIZACAO_US 100U

/* ----------------------------------------------------------------------------
 * Acesso aos pinos (nomes gerados pelo MCC em pin_manager.h)
 * ---------------------------------------------------------------------------- */

/** @brief Dir = 1 (sobe). */
#define DIR_SUBIR()             IO_RA7_SetHigh()
/** @brief Dir = 0 (desce). */
#define DIR_DESCER()            IO_RA7_SetLow()

/** @brief S1 (RB0): saída coletor aberto do A3144, ativo em nível baixo. */
#define S1_ATIVO()              (IO_RB0_GetValue() == 0)
/** @brief S2 (RB3): ativo em nível baixo. */
#define S2_ATIVO()              (IO_RB3_GetValue() == 0)
/** @brief S3 (RA0 em C1IN0-): FVR 2x (2,048 V) em C1VP; pino < 2,048 V => C1OUT = 1 => ativo. */
#define S3_ATIVO()              (CMP1_GetOutputStatus())
/** @brief S4 (RA1 em C2IN1-): FVR 2x (2,048 V) em C2VP; pino < 2,048 V => C2OUT = 1 => ativo. */
#define S4_ATIVO()              (CMP2_GetOutputStatus())

/* ----------------------------------------------------------------------------
 * Seção crítica (salva e restaura GIE: seguro mesmo se já estiver desabilitado)
 * ---------------------------------------------------------------------------- */

/** @brief Entra na seção crítica; @p v recebe o GIE anterior. */
#define MOV_ENTRAR_CRITICA(v)   do { (v) = (uint8_t)INTCONbits.GIE; INTCONbits.GIE = 0; } while (0)
/** @brief Sai da seção crítica restaurando o GIE salvo em @p v. */
#define MOV_SAIR_CRITICA(v)     do { if (v) { INTCONbits.GIE = 1; } } while (0)

/* ============================================================================
 * ESTADO PRIVADO (compartilhado com ISRs => volatile)
 * ============================================================================ */

/** @brief Último valor lido do TMR0 (referência para o cálculo do delta de pulsos). */
static volatile uint8_t  s_tmr0Ant;
/** @brief Contagem de pulsos do encoder, saturada em [0, PULSOS_PERCURSO_TOTAL]. */
static volatile uint16_t s_pulsos;
/** @brief Espelho do pino Dir: true = sobe. */
static volatile bool     s_subindo;
/** @brief Estado do motor para a telemetria: MOTOR_PARADO / MOTOR_DESCENDO / MOTOR_SUBINDO. */
static volatile uint8_t  s_estadoMotor;
/** @brief Último andar atingido (0..3). */
static volatile uint8_t  s_ultimoAndar;
/** @brief Andar-alvo definido pela Pessoa 2 (ANDAR_INVALIDO = sem alvo). */
static volatile uint8_t  s_andarAlvo;
/** @brief Flag chegou_destino (levantada na ISR, consumida por Movimentacao_ConsumirChegada()). */
static volatile bool     s_chegouDestino;
/** @brief Flag de parada por proteção de fim de curso. */
static volatile bool     s_paradaProtecao;
/** @brief true após S1 ter calibrado o zero. */
static volatile bool     s_referenciado;

/** @brief Contador de milissegundos (wrap em 65536; só diferenças são usadas). */
static volatile uint16_t s_ms;
/** @brief Instante (s_ms) em que o motor passou de ligado para parado (início da janela de inércia). */
static volatile uint16_t s_msParada;
/** @brief true enquanto a janela de inércia está aberta (evita reabertura por wrap de s_ms). */
static volatile bool     s_janelaInercia;
/** @brief Instante (s_ms) do último pulso contabilizado para a velocidade. */
static volatile uint16_t s_msUltPulso;
/** @brief Soma dos intervalos (ms) do bloco de velocidade em formação. */
static volatile uint16_t s_acumDtMs;
/** @brief Pulsos do bloco de velocidade em formação. */
static volatile uint8_t  s_acumN;
/** @brief true: o próximo pulso só marca o instante de referência (descarta a partida do motor). */
static volatile bool     s_aguardaPrimeiroPulso;
/** @brief Último bloco completo: pulsos. */
static volatile uint8_t  s_blocoN;
/** @brief Último bloco completo: duração em ms. */
static volatile uint16_t s_blocoDtMs;
/** @brief true quando há um bloco novo ainda não convertido em velocidade. */
static volatile bool     s_blocoNovo;

/* Estado atualizado apenas no loop principal (Movimentacao_Atualizar) */

/** @brief Posição em mm calculada na última atualização. */
static volatile uint8_t  s_posicaoMm;
/** @brief Velocidade em décimos de mm/s calculada na última atualização. */
static volatile uint16_t s_velocidadeDeciMmS;

/* ============================================================================
 * FUNÇÕES PRIVADAS
 * ============================================================================ */

/**
 * @brief Incorpora ao contador os pulsos acumulados no TMR0 desde a última chamada.
 * @details Deve ser chamada com GIE = 0 (ou de dentro de uma ISR). Custo: uma leitura do TMR0,
 *          uma subtração de 8 bits e, se houve pulso, uma soma/subtração de 16 bits.
 *          O delta é calculado em uint8_t, então o overflow do TMR0 (255 -> 0) é tratado
 *          naturalmente. O sentido usado é o do pino Dir, que só muda com o motor parado
 *          e após uma chamada desta função.
 */
static void Mov_SincronizarEncoder(void)
{
    uint8_t  atual = TMR0_ReadTimer();
    uint8_t  delta = (uint8_t)(atual - s_tmr0Ant);
    uint16_t p;
    uint8_t  n;

    if (delta == 0U)
    {
        return;
    }
    s_tmr0Ant = atual;

    /* Os 215 do roteiro são bordas; o TMR0 conta só a descida, então cada pulso vale 2. */
    delta = (uint8_t)(delta << 1);

    /* Motor parado fora da janela de inércia: descarta os pulsos (ruído/vibração). */
    if (s_estadoMotor == MOTOR_PARADO)
    {
        if ((!s_janelaInercia) || ((uint16_t)(s_ms - s_msParada) > MOV_JANELA_INERCIA_MS))
        {
            s_janelaInercia = false;
            return;
        }
    }

    /* --- contagem de pulsos com saturação em [0, 215] --- */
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

    /* --- base para a velocidade (só com o motor energizado) --- */
    if (s_estadoMotor == MOTOR_PARADO)
    {
        return;
    }
    if (s_aguardaPrimeiroPulso)
    {
        s_aguardaPrimeiroPulso = false;
        s_msUltPulso = s_ms;
        return;
    }
    n = (delta > MOV_VEL_N_MAX) ? (uint8_t)MOV_VEL_N_MAX : delta;
    s_acumDtMs = (uint16_t)(s_acumDtMs + (uint16_t)(s_ms - s_msUltPulso));
    s_msUltPulso = s_ms;
    s_acumN = (uint8_t)(s_acumN + n);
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
 * @brief Reinicia a medição de velocidade (partida/parada do motor).
 * @note Chamar com GIE = 0.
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
 * @brief Corta o PWM e marca o motor como parado.
 * @details Com Dir inalterado (IN1 != IN2) e PWM = 0 o TB6612FNG entra em freio curto.
 * @details O instante do corte só é registrado na transição ligado -> parado, para que chamadas
 *          repetidas de Parar() não reabram a janela de inércia.
 * @note Chamar com GIE = 0 ou de dentro de uma ISR.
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
 * @brief Implementação comum de acionamento (valida, aplica Dir e duty).
 * @param subir true = ascendente.
 * @param duty  Duty de 10 bits; 0 => parar; demais valores são limitados a [PWM_DUTY_MIN, PWM_DUTY_MAX].
 * @return true se aceito.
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
        if (duty < PWM_DUTY_MIN) { duty = PWM_DUTY_MIN; }
        if (duty > PWM_DUTY_MAX) { duty = PWM_DUTY_MAX; }

        Mov_SincronizarEncoder();   /* fecha a contagem no sentido anterior */

        if ((s_estadoMotor != MOTOR_PARADO) && (s_subindo != subir))
        {
            aceito = false;         /* reversão com o motor girando: recusada */
        }
        else if (subir && S4_ATIVO())
        {
            aceito = false;         /* já no fim de curso superior */
        }
        else if ((!subir) && S1_ATIVO())
        {
            aceito = false;         /* já no fim de curso inferior */
        }
        else
        {
            if (s_estadoMotor == MOTOR_PARADO)
            {
                /* partida: PWM em 0 enquanto troca Dir, evita pico/inversão com carga */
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

/* ----------------------------------------------------------------------------
 * Callbacks das interrupções dos sensores (contexto de ISR)
 * ---------------------------------------------------------------------------- */

/**
 * @brief Callback do IOCBF0 (S1, RB0). A IOC dispara nas duas bordas; só a ativação interessa.
 */
static void Mov_ISR_S1(void)
{
    if (S1_ATIVO()) { SENSORES_NotificarAndarISR(0U); }
}

/**
 * @brief Callback do IOCBF3 (S2, RB3).
 */
static void Mov_ISR_S2(void)
{
    if (S2_ATIVO()) { SENSORES_NotificarAndarISR(1U); }
}

/**
 * @brief Callback do CMP1 (S3, RA0). O comparador interrompe nas duas bordas.
 */
static void Mov_ISR_S3(void)
{
    if (S3_ATIVO()) { SENSORES_NotificarAndarISR(2U); }
}

/**
 * @brief Callback do CMP2 (S4, RA1).
 */
static void Mov_ISR_S4(void)
{
    if (S4_ATIVO()) { SENSORES_NotificarAndarISR(3U); }
}

/* ============================================================================
 * CONTRATO COM projeto_config.h
 * ============================================================================ */

/**
 * @brief Atendimento comum à ativação de um sensor de andar (ISR ou rede de segurança).
 * @details Ordem das ações (a parada vem antes de qualquer contabilidade):
 *  1. decide se deve parar (fim de curso ou andar-alvo) e corta o PWM;
 *  2. fecha a contagem de pulsos com o sentido corrente;
 *  3. atualiza o último andar; em S1 zera pulsos e posição (homing);
 *  4. levanta as flags de chegada / proteção e @c g_eventoSensorAndar.
 * @param andarDetectado Índice do andar (0 = S1 ... 3 = S4).
 * @note Executa com GIE = 0 (ISR ou seção crítica); não faz divisões nem laços.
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
            Mov_CortarPWM();                    /* parada imediata */
            Mov_ReiniciarMedicaoVelocidade();
        }
    }

    Mov_SincronizarEncoder();                   /* contagem fechada antes de recalibrar */

    s_ultimoAndar = andarDetectado;
    g_elevador.ultimoAndar = andarDetectado;

    if (andarDetectado == ANDAR_TERREO)         /* homing: zero em S1 */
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
        s_andarAlvo = ANDAR_INVALIDO;           /* alvo de uso único: não re-dispara */
    }
    if (fimDeCurso)  { s_paradaProtecao = true; }

    g_eventoSensorAndar = true;
}

/**
 * @brief Contrato projeto_config.h: inicializa o hardware (equivale a Movimentacao_Init()).
 */
void HARDWARE_Inicializar(void)
{
    Movimentacao_Init();
}

/**
 * @brief Contrato projeto_config.h: aciona o motor.
 * @param subir true = ascendente.
 * @param duty10Bits Duty de 10 bits (0 = parar; demais valores limitados a 40..50 %).
 * @note Comandos recusados por segurança (ver Movimentacao_Mover()) são ignorados aqui;
 *       use Movimentacao_Mover() se precisar do resultado.
 */
void MOTOR_Acionar(bool subir, uint16_t duty10Bits)
{
    (void)Mov_Acionar(subir, duty10Bits);
}

/**
 * @brief Contrato projeto_config.h: para o motor.
 */
void MOTOR_Parar(void)
{
    Movimentacao_Parar();
}

/**
 * @brief Contrato projeto_config.h: atualização periódica de posição e velocidade.
 */
void SENSORES_AtualizarPosicaoVelocidade(void)
{
    Movimentacao_Atualizar();
}

/* ============================================================================
 * API PÚBLICA (movimentacao.h)
 * ============================================================================ */

void Movimentacao_Init(void)
{
    uint8_t gie;
    uint8_t andar;
    uint8_t tentativas;

    /* A FVR é habilitada em SYSTEM_Initialize() e os comparadores dependem dela. No
       PIC16F1827 FVRRDY é sempre 1 (LDO), então o atraso fixo é a proteção real. */
    for (tentativas = 0U; (tentativas < 20U) && (!FVR_IsOutputReady()); tentativas++)
    {
        __delay_us(10);
    }
    __delay_us(MOV_FVR_ESTABILIZACAO_US);

    MOV_ENTRAR_CRITICA(gie);

    /* --- estado inicial: motor parado, Dir = 0, PWM = 0 --- */
    PWM3_LoadDutyValue(0U);
    DIR_DESCER();
    s_subindo       = false;
    s_estadoMotor   = MOTOR_PARADO;
    s_andarAlvo     = ANDAR_INVALIDO;
    s_chegouDestino = false;
    s_paradaProtecao = false;
    s_referenciado  = false;
    s_pulsos        = 0U;
    s_posicaoMm     = 0U;
    s_velocidadeDeciMmS = 0U;
    s_ms            = 0U;
    s_msParada      = 0U;
    s_janelaInercia = false;                /* nenhuma janela aberta */
    s_blocoN        = 0U;
    s_blocoDtMs     = 0U;
    Mov_ReiniciarMedicaoVelocidade();
    s_tmr0Ant       = TMR0_ReadTimer();
    g_elevador.direcaoAtual = 0U;

    /* --- callbacks dos sensores (MCC) --- */
    IOCBF0_SetInterruptHandler(Mov_ISR_S1);
    IOCBF3_SetInterruptHandler(Mov_ISR_S2);
    CMP1_SetInterruptHandler(Mov_ISR_S3);
    CMP2_SetInterruptHandler(Mov_ISR_S4);

#if (MOV_REGISTRAR_TMR4_PROPRIO != 0U)
    TMR4_SetInterruptHandler(Movimentacao_Tick1ms);
#endif

    /* --- descarta eventos gerados durante a inicialização dos periféricos --- */
    IOCBFbits.IOCBF0 = 0;
    IOCBFbits.IOCBF3 = 0;
    PIR2bits.C1IF = 0;
    PIR2bits.C2IF = 0;

    /* --- leitura inicial dos sensores --- */
    andar = Movimentacao_AndarPeloSensor();
    if (andar == ANDAR_TERREO)
    {
        s_ultimoAndar  = ANDAR_TERREO;       /* S1 ativo: zero calibrado */
        s_pulsos       = 0U;
        s_referenciado = true;
    }
    else if (andar != ANDAR_INVALIDO)
    {
        /* andar conhecido, posição só estimada (nominal) até passar por S1 */
        s_ultimoAndar = andar;
        s_pulsos = (uint16_t)(((uint16_t)andar * PULSOS_PERCURSO_TOTAL) / (TOTAL_ANDARES - 1U));
    }
    else
    {
        s_ultimoAndar = ANDAR_TERREO;        /* entre andares: desconhecido; ver Referenciado() */
    }
    g_elevador.ultimoAndar       = s_ultimoAndar;
    g_elevador.pulsosEncoder     = s_pulsos;
    g_elevador.posicaoMm         = 0U;
    g_elevador.velocidadeDeciMmS = 0U;

    MOV_SAIR_CRITICA(gie);
}

void Movimentacao_Tick1ms(void)
{
    s_ms++;
    Mov_SincronizarEncoder();
}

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

    /* --- 1) fotografia atômica do estado compartilhado + rede de segurança --- */
    MOV_ENTRAR_CRITICA(gie);

    if (s_estadoMotor != MOTOR_PARADO)
    {
        /* Polling dos fins de curso/alvo caso uma borda tenha sido perdida (ex.: sensor já
           ativo ao partir ou ruído). Reaproveita exatamente a mesma rotina da ISR. */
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
            /* nada a fazer */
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

    /* --- 2) contas pesadas fora da seção crítica (GIE ativo) --- */
    /* mm = round(pulsos * 180 / 215); pulsos <= 215 => produto <= 38700 cabe em 16 bits */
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
            vel = 0U;                       /* sem pulsos: parado/travado */
        }
    }

    /* --- 3) publica (espelho em g_elevador) --- */
    MOV_ENTRAR_CRITICA(gie);
    s_posicaoMm = posMm;
    s_velocidadeDeciMmS = vel;
    if (s_pulsos == pulsos)                 /* se uma ISR recalibrou no meio, publica no próximo ciclo */
    {
        g_elevador.pulsosEncoder = pulsos;
        g_elevador.posicaoMm     = posMm;
    }
    g_elevador.velocidadeDeciMmS = vel;
    g_elevador.ultimoAndar       = s_ultimoAndar;
    MOV_SAIR_CRITICA(gie);
}

bool Movimentacao_Mover(bool subir)
{
    return Mov_Acionar(subir, PWM_DUTY_PADRAO);
}

void Movimentacao_Parar(void)
{
    (void)Mov_Acionar(s_subindo, 0U);
}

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
            s_andarAlvo = ANDAR_INVALIDO;       /* alvo de uso único */
            jaNoAndar = true;
        }
    }

    MOV_SAIR_CRITICA(gie);
    return jaNoAndar;
}

void Movimentacao_LimparAndarAlvo(void)
{
    s_andarAlvo = ANDAR_INVALIDO;           /* escrita de 8 bits: atômica */
}

uint8_t Movimentacao_GetAndarAlvo(void)
{
    return s_andarAlvo;
}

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

bool Movimentacao_S1Ativo(void)
{
    return S1_ATIVO();
}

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

bool Movimentacao_EmMovimento(void)
{
    return (s_estadoMotor != MOTOR_PARADO);
}

bool Movimentacao_Referenciado(void)
{
    return s_referenciado;
}

uint8_t Movimentacao_GetUltimoAndar(void)
{
    return s_ultimoAndar;
}

uint8_t Movimentacao_GetPosicaoMm(void)
{
    return s_posicaoMm;
}

uint16_t Movimentacao_GetVelocidadeDeciMmS(void)
{
    uint16_t v;
    uint8_t  gie;

    MOV_ENTRAR_CRITICA(gie);
    v = s_velocidadeDeciMmS;
    MOV_SAIR_CRITICA(gie);
    return v;
}

uint16_t Movimentacao_GetPulsos(void)
{
    uint16_t p;
    uint8_t  gie;

    MOV_ENTRAR_CRITICA(gie);
    p = s_pulsos;
    MOV_SAIR_CRITICA(gie);
    return p;
}

EstadoMotorSerial_t Movimentacao_GetEstadoMotorSerial(void)
{
    return (EstadoMotorSerial_t)s_estadoMotor;
}

bool Movimentacao_GetDirecaoSubindo(void)
{
    return s_subindo;
}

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
