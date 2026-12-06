/**
 * @file movimentacao.c
 * @brief Modulo de Movimentação e Sensoriamento: ponte H, sensores Hall, encoder, posição e velocidade.
 *
 * @details
 * Decisoes de arquitetura e implementacao:
 *  - Encoder em hardware: o TMR0 conta bordas de descida em RA4 (T0CKI).
 *    O modulo acumula a diferenca modulo 256 em s_pulsos conforme o sentido atual (Dir),
 *    sincronizando antes de qualquer mudanca de direcao ou leitura de odometria;
 *  - ISRs enxutas: interrupcoes executam apenas comparacoes, somas de 8/16 bits
 *    e escrita em registradores. Divisoes de 16 bits para posicao (mm) e velocidade
 *    (0,1 mm/s) ficam isoladas no loop principal em Movimentacao_Atualizar();
 *  - Aritmetica inteira: dispensa ponto flutuante (float/double), economizando
 *    Flash, RAM e ciclos de CPU no PIC16F1827;    
 *  - Concorrencia segura: estados compartilhados com ISRs usam volatile e blocos
 *    multi-byte no loop principal sao protegidos salvando e restaurando GIE;
 *  - Frenagem e protecao: PWM = 0 com Dir inalterado (IN1 != IN2) aplica freio
 *    curto (short brake) no TB6612FNG. Uma janela de inercia de 50 ms contabiliza
 *    o deslizamento apos o corte e descarta vibracoes posteriores;
 *  - Referencia dos comparadores: FVR configurado em 2x (2,048 V) alimenta a
 *    entrada nao-inversora de CMP1 (S3) e CMP2 (S4). Como o A3144 conduz abaixo
 *    de 0,4 V e sobe a ~5 V em repouso, pino menor que 2,048 V leva CxOUT = 1 (ativo).
 * 
 * @note 
 *    Os drivers CMP1 e CMP2 gerados pelo MCC nao possuem hook nativo de callback.
 *    Este modulo utiliza CMP1_SetInterruptHandler() e CMP2_SetInterruptHandler(),
 *    adicionados via patch manual ([PATCH-MOVIMENTACAO]) em cmp1.c/h e cmp2.c/h.
 */

#include "movimentacao.h"
#include "mcc_generated_files/mcc.h"

/* Parametros de medicao de velocidade por blocos de pulsos.
 * A velocidade e calculada a cada 4 bordas acumuladas usando aritmetica inteira:
 * v [0,1 mm/s] = (N * MOV_VEL_K) / dt [ms], onde MOV_VEL_K = (180 * 10 * 1000) / 215 = 8372.
 * Limitar N a 7 evita estouro de 16 bits no numerador (7 * 8372 = 58604 < 65535)*/
#define MOV_VEL_PULSOS_BLOCO    4U  // Numero minimo de bordas para fechar um bloco
#define MOV_VEL_N_MAX           7U  // Teto de bordas por bloco (evita overflow 16 bits)
#define MOV_VEL_K               ((uint16_t)((PERCURSO_TOTAL_MM * 10000UL) / PULSOS_PERCURSO_TOTAL))

/* Temporizacoes internas de seguranca e filtragem do encoder */
#define MOV_TIMEOUT_VEL_MS      400U    // Tempo sem pulsos com motor ligado para zerar vel.
#define MOV_JANELA_INERCIA_MS   50U     // Janela apos corte do PWM para contar inercia
#define MOV_FVR_ESTABILIZACAO_US 100U   // Atraso de assentamento da FVR antes de ler CMPx

/* Acionamento da direcao da ponte H (pino RA7) */
#define DIR_SUBIR()             IO_RA7_SetHigh()    // Dir = 1: sentido ascendente
#define DIR_DESCER()            IO_RA7_SetLow()     // Dir = 0: sentido descendente

/* Leitura instantanea dos sensores Hall A3144 de cada andar.
 * S1 e S2 usam entradas digitais com pull-up;
 * S3 e S4 usam comparadores analogicos contra FVR = 2,048 V */
#define S1_ATIVO()              (IO_RB0_GetValue() == 0)
#define S2_ATIVO()              (IO_RB3_GetValue() == 0)
#define S3_ATIVO()              (CMP1_GetOutputStatus())
#define S4_ATIVO()              (CMP2_GetOutputStatus())

/* Controle de secao critica reentrante: salva o estado atual de GIE antes de
 * desabilitar interrupcoes e o restaura ao sair, evitando reativar GIE
 * indevidamente caso ja estivesse desabilitado por uma rotina chamadora */
#define MOV_ENTRAR_CRITICA(v)   do { (v) = (uint8_t)INTCONbits.GIE; INTCONbits.GIE = 0; } while (0)
#define MOV_SAIR_CRITICA(v)     do { if (v) { INTCONbits.GIE = 1; } } while (0)

/* Compartilhado com ISRs => volatile
 * Variaveis de odometria, estado do motor e eventos de andar */
static volatile uint8_t  s_tmr0Ant;     // Ultima leitura do TMR0 para calculo de delta
static volatile uint16_t s_pulsos;      // Bordas acumuladas, saturadas em [0, 215]
static volatile bool     s_subindo;     // Espelho logico do pino Dir (true = subindo)
static volatile uint8_t  s_estadoMotor; // Estado para telemetria (0 = parado, 2, 3)
static volatile uint8_t  s_ultimoAndar; // Ultimo andar detectado pelos sensores (0..3)
static volatile uint8_t  s_andarAlvo;   // Alvo de uso unico (ANDAR_INVALIDO = sem alvo)
static volatile bool     s_chegouDestino;   // Flag de chegada levantada na ISR do sensor
static volatile bool     s_paradaProtecao;  // Flag de corte por protecao de fim de curso
static volatile bool     s_referenciado;    // true apos S1 calibrar o zero fisico em 0 mm

/* Variaveis de base de tempo (1 ms) e acumuladores de velocidade */
static volatile uint16_t s_ms;  // Relogio livre de 1 ms (wrap natural 16 bits)
static volatile uint16_t s_msParada;    // Instante do corte de PWM (inicio da inercia)
static volatile bool     s_janelaInercia;   // true enquanto aceita pulsos pos-parada
static volatile uint16_t s_msUltPulso;  // Instante do ultimo pulso medido
static volatile uint16_t s_acumDtMs;    // Tempo acumulado (ms) do bloco em formacao
static volatile uint8_t  s_acumN;   // Pulsos acumulados do bloco em formacao
static volatile bool     s_aguardaPrimeiroPulso;    // Descarta intervalo morto na partida do motor
static volatile uint8_t  s_blocoN;      // Total de pulsos do ultimo bloco fechado
static volatile uint16_t s_blocoDtMs;   // Duracao (ms) do ultimo bloco fechado
static volatile bool     s_blocoNovo;   // Sinaliza bloco pronto para calculo no loop

/* Saidas processadas no loop principal (Movimentacao_Atualizar) */
static volatile uint8_t  s_posicaoMm;   // Altura convertida em milimetros (0..180)
static volatile uint16_t s_velocidadeDeciMmS;   // Velocidade filtrada em 0,1 mm/s (0..511)

/* Incorpora ao contador s_pulsos os pulsos acumulados no TMR0 desde a ultima leitura
 * e alimenta os acumuladores de tempo/pulsos para o calculo de velocidade.
 * Deve executar exclusivamente em contexto atomico (ISR ou com GIE = 0). A diferenca
 * em uint8_t trata o estouro de 8 bits do TMR0 automaticamente, e o deslocamento
 * (delta << 1) converte pulsos de descida em bordas (215 bordas = percurso total).
 * Com o motor parado, pulsos so sao aceitos dentro dos 50 ms da janela de inercia */
static void Mov_SincronizarEncoder(void)
{
    uint8_t  atual = TMR0_ReadTimer();
    uint8_t  delta = (uint8_t)(atual - s_tmr0Ant);
    uint16_t p;
    uint8_t  n;

    if (delta == 0U)
    {
        return;         // Nenhum pulso novo desde a ultima leitura
    }
    s_tmr0Ant = atual;

    /* O TMR0 conta apenas bordas de descida; multiplica por 2 para obter bordas totais */
    delta = (uint8_t)(delta << 1);

    /* Motor parado fora da janela de inercia: descarta os pulsos (ruído/vibração). */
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

    /* Base para a velocidade (so com o motor energizado) */
    if (s_estadoMotor == MOTOR_PARADO)
    {
        return;
    }
    if (s_aguardaPrimeiroPulso)
    {
        s_aguardaPrimeiroPulso = false;     // Primeiro pulso apenas marca t0 da partida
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

/* Zera os acumuladores do bloco de velocidade na partida ou parada do motor.
 * Marca s_aguardaPrimeiroPulso para que o atraso mecanico inicial antes do
 * primeiro pulso nao distorca a primeira leitura de velocidade. Chamar com GIE = 0 */
static void Mov_ReiniciarMedicaoVelocidade(void)
{
    s_aguardaPrimeiroPulso = true;
    s_acumN       = 0U;
    s_acumDtMs    = 0U;
    s_blocoNovo   = false;
    s_msUltPulso  = s_ms;
}

/* Zera o ciclo util do PWM3 e coloca o motor em estado parado.
 * Como o pino Dir permanece inalterado (IN1 != IN2) enquanto PWM = 0, o driver
 * TB6612FNG entra em short brake. A janela de inercia de 50 ms so
 * e aberta na transicao ligado -> parado, evitando reaberturas em chamadas repetidas */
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

/* Nucleo comum de acionamento do motor com intertravamentos de seguranca.
 * Dentro de secao critica (GIE = 0), sincroniza o encoder no sentido anterior e
 * aplica as regras: duty == 0 executa parada imediata; reversao direta com o motor
 * girando ou partida contra fim de curso ja ativo (S4 subindo / S1 descendo) sao
 * recusadas. Na partida a partir do repouso, garante PWM = 0 antes de comutar Dir */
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

        Mov_SincronizarEncoder();   // Fecha contagem antes de eventual troca de sentido

        if ((s_estadoMotor != MOTOR_PARADO) && (s_subindo != subir))
        {
            aceito = false;         // Recusa inversao sem parada previa
        }
        else if (subir && S4_ATIVO())
        {
            aceito = false;         // Bloqueia subida no fim de curso S4
        }
        else if ((!subir) && S1_ATIVO())
        {
            aceito = false;         // Bloqueia descida no fim de curso S1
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

/* Handlers registrados no MCC (IOC e Comparadores). Como tanto IOC quanto CMPx
 * interrompem nas duas bordas do sinal, cada callback filtra apenas a transicao
 * de ativacao (aproximacao do ima) antes de notificar o tratamento unificado */

/** Callback da interrupcao IOCBF0 (sensor S1 / terreo em RB0). */
static void Mov_ISR_S1(void)
{
    if (S1_ATIVO()) { SENSORES_NotificarAndarISR(0U); }
}

/** Callback da interrupcao IOCBF3 (sensor S2 / andar 1 em RB3). */
static void Mov_ISR_S2(void)
{
    if (S2_ATIVO()) { SENSORES_NotificarAndarISR(1U); }
}

/** Callback da interrupcao do comparador CMP1 (sensor S3 / andar 2 em RA0). */
static void Mov_ISR_S3(void)
{
    if (S3_ATIVO()) { SENSORES_NotificarAndarISR(2U); }
}

/** Callback da interrupcao do comparador CMP2 (sensor S4 / topo em RA1). */
static void Mov_ISR_S4(void)
{
    if (S4_ATIVO()) { SENSORES_NotificarAndarISR(3U); }
}

/* Rotina central de atendimento a deteccao de andar (chamada pelas ISRs dos
 * sensores ou pela rede de seguranca por polling). Executa com GIE = 0 em ordem
 * estrita de prioridade: (1) corta o PWM imediatamente se houver fim de curso ou
 * chegada no alvo; (2) fecha a contagem do encoder; (3) recalibra o zero fisico
 * (homing) ao atingir S1; (4) atualiza flags de chegada, protecao e evento */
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
            Mov_CortarPWM();                    // Prioridade maxima: frenagem imediata
            Mov_ReiniciarMedicaoVelocidade();
        }
    }

    Mov_SincronizarEncoder();                   // Fecha pulsos antes de zerar em S1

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
        s_andarAlvo = ANDAR_INVALIDO;           // Alvo de uso unico (nao re-dispara)
    }
    if (fimDeCurso)  { s_paradaProtecao = true; }

    g_eventoSensorAndar = true;
}

/** Contrato projeto_config.h: inicializa o hardware (equivale a Movimentacao_Init()) */
void HARDWARE_Inicializar(void)
{
    Movimentacao_Init();
}

/** Contrato projeto_config.h para acionamento do motor (ignora retorno booleano) */
void MOTOR_Acionar(bool subir, uint16_t duty10Bits)
{
    (void)Mov_Acionar(subir, duty10Bits);
}

/** Contrato projeto_config.h para parada imediata do motor */
void MOTOR_Parar(void)
{
    Movimentacao_Parar();
}

/** Contrato projeto_config.h para atualizacao periodica de posicao e velocidade */
void SENSORES_AtualizarPosicaoVelocidade(void)
{
    Movimentacao_Atualizar();
}

/* Inicializa o modulo de movimentacao apos SYSTEM_Initialize().
 * Aguarda o assentamento da referencia interna FVR para garantir leitura
 * estavel nos comparadores CMP1/CMP2, coloca PWM3 e Dir em repouso, vincula os
 * handlers de interrupcao dos sensores, limpa flags pendentes geradas no boot e
 * detecta se a cabine ja inicia posicionada sobre algum andar */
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
    s_janelaInercia = false;
    s_blocoN        = 0U;
    s_blocoDtMs     = 0U;
    Mov_ReiniciarMedicaoVelocidade();
    s_tmr0Ant       = TMR0_ReadTimer();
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
        s_ultimoAndar  = ANDAR_TERREO;       // Em S1: zero calibrado com precisao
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
        s_ultimoAndar = ANDAR_TERREO;        // Entre andares: aguarda homing em S1
    }
    g_elevador.ultimoAndar       = s_ultimoAndar;
    g_elevador.pulsosEncoder     = s_pulsos;
    g_elevador.posicaoMm         = 0U;
    g_elevador.velocidadeDeciMmS = 0U;

    MOV_SAIR_CRITICA(gie);
}

/* Gancho de 1 ms executado na ISR do TMR4.
 * Incrementa o contador de tempo interno e sincroniza o TMR0 periodicamente para
 * impedir que o contador de 8 bits estoure antes de ser lido pelo loop principal */
void Movimentacao_Tick1ms(void)
{
    s_ms++;
    Mov_SincronizarEncoder();
}

/* Tarefa periodica nao-bloqueante do loop principal, estruturada em tres fases:
 *  1. Secao critica curta: executa rede de seguranca por polling (caso uma borda
 *     de ISR tenha sido perdida por ruido) e captura dos contadores;
 *  2. Calculo livre (GIE ativo): executa multiplicacoes e divisoes de 16 bits
 *     para obter altura (mm) e velocidade (0,1 mm/s) sem bloquear interrupcoes;
 *  3. Publicacao: atualiza g_elevador, preservando eventual recalibracao
 *     ocorrida em S1 durante a etapa 2 */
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
            // Nenhum fim de curso ou alvo atingido neste ciclo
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
            vel = 0U;                       // Timeout sem pulsos: eixo travado
        }
    }

    /* Fase 3: publicacao dos resultados no projeto_config.h g_elevador */
    MOV_ENTRAR_CRITICA(gie);
    s_posicaoMm = posMm;
    s_velocidadeDeciMmS = vel;
    if (s_pulsos == pulsos)                 // Evita sobrescrever homing recente em S1
    {
        g_elevador.pulsosEncoder = pulsos;
        g_elevador.posicaoMm     = posMm;
    }
    g_elevador.velocidadeDeciMmS = vel;
    g_elevador.ultimoAndar       = s_ultimoAndar;
    MOV_SAIR_CRITICA(gie);
}

/** Aciona o motor no sentido pedido com o ciclo util padrao (PWM_DUTY_PADRAO). */
bool Movimentacao_Mover(bool subir)
{
    return Mov_Acionar(subir, PWM_DUTY_PADRAO);
}

/** Interrompe o movimento aplicando freio curto (duty = 0). */
void Movimentacao_Parar(void)
{
    (void)Mov_Acionar(s_subindo, 0U);
}

/* Programa o andar-alvo para parada automatica via interrupcao do sensor Hall.
 * Limpa flags anteriores de chegada/protecao; se a cabine ja estiver sobre o sensor
 * do andar pedido, corta o motor imediatamente e retorna true sem iniciar viagem */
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
            s_andarAlvo = ANDAR_INVALIDO;       // Alvo consumido imediatamente
            jaNoAndar = true;
        }
    }

    MOV_SAIR_CRITICA(gie);
    return jaNoAndar;
}

/** Remove qualquer alvo pendente; o motor so para nos fins de curso ou por comando. */
void Movimentacao_LimparAndarAlvo(void)
{
    s_andarAlvo = ANDAR_INVALIDO;           // Escrita de 8 bits: atomica no PIC16
}

/** Retorna o andar-alvo ativo ou ANDAR_INVALIDO caso nenhum esteja configurado. */
uint8_t Movimentacao_GetAndarAlvo(void)
{
    return s_andarAlvo;
}

/** Le e limpa atomicamente a flag de chegada ao destino (consumo unico). */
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

/** Le e limpa atomicamente a flag de parada por protecao de fim de curso. */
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

/** Consulta o estado instantaneo do sensor Hall correspondente ao indice (0..3). */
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

/** Verifica diretamente se o sensor do terreo (S1) esta ativo. */
bool Movimentacao_S1Ativo(void)
{
    return S1_ATIVO();
}

/** Varre os quatro sensores e retorna o andar ativo ou ANDAR_INVALIDO se entre andares. */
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

/** Retorna true se o motor estiver energizado (subindo ou descendo). */
bool Movimentacao_EmMovimento(void)
{
    return (s_estadoMotor != MOTOR_PARADO);
}

/** Retorna true se o zero fisico de posicao ja foi calibrado por S1. */
bool Movimentacao_Referenciado(void)
{
    return s_referenciado;
}

/** Retorna o ultimo andar detectado pelos sensores Hall (0..3). */
uint8_t Movimentacao_GetUltimoAndar(void)
{
    return s_ultimoAndar;
}

/** Retorna a altura calculada da cabine em milimetros (0..180). */
uint8_t Movimentacao_GetPosicaoMm(void)
{
    return s_posicaoMm;
}

/** Retorna de forma atomica (16 bits) a velocidade atual em decimos de mm/s. */
uint16_t Movimentacao_GetVelocidadeDeciMmS(void)
{
    uint16_t v;
    uint8_t  gie;

    MOV_ENTRAR_CRITICA(gie);
    v = s_velocidadeDeciMmS;
    MOV_SAIR_CRITICA(gie);
    return v;
}

/** Retorna (16 bits) a contagem de bordas do encoder (0..215). */
uint16_t Movimentacao_GetPulsos(void)
{
    uint16_t p;
    uint8_t  gie;

    MOV_ENTRAR_CRITICA(gie);
    p = s_pulsos;
    MOV_SAIR_CRITICA(gie);
    return p;
}

/** Retorna o estado atual do motor codificado para telemetria (0, 2 ou 3). */
EstadoMotorSerial_t Movimentacao_GetEstadoMotorSerial(void)
{
    return (EstadoMotorSerial_t)s_estadoMotor;
}

/** Retorna o sentido do ultimo comando de movimento (true = subindo). */
bool Movimentacao_GetDirecaoSubindo(void)
{
    return s_subindo;
}

/* Preenche uma estrutura MovimentacaoSnapshot_t com todos os dados de odometria
 * e estado dentro de uma unica secao critica, garantindo consistencia temporal
 * entre os campos durante a montagem dos pacotes de telemetria */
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
