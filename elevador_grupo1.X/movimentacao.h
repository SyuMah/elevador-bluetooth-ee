/**
 * @file movimentacao.h
 * @brief Interface pública do módulo de movimentação, sensoriamento e odometria do elevador (PIC16F1827).
 * @details Centraliza o controle de baixo nível da ponte H (TB6612FNG), a leitura dos
 *          sensores Hall de andar (A3144) e a contagem do encoder óptico em hardware.
 *
 *          **Ownership de periféricos (acesso exclusivo deste módulo):**
 *          - Ponte H: PWM3 em RA3 (velocidade) e IO_RA7 (sentido Dir);
 *          - Sensores Hall: S1/S2 por IOC (RB0/RB3) e S3/S4 por comparadores (CMP1/CMP2);
 *          - Encoder: pulso externo em RA4/T0CKI contado em hardware pelo TMR0 (8 bits).
 *
 *          **Regras de integração com os demais módulos:**
 *          - Nenhum outro módulo deve escrever diretamente em PWM3, RA7, TMR0, CMP1/CMP2
 *            ou nas interrupções IOC de RB0/RB3;
 *          - Variáveis de 16 bits devem ser lidas apenas pelos getters ou Movimentacao_GetSnapshot()
 *            para garantir leitura atômica contra preempção de ISR;
 *          - Os campos de @c g_elevador espelhados por Movimentacao_Atualizar() (@c ultimoAndar,
 *            @c pulsosEncoder, @c posicaoMm, @c velocidadeDeciMmS e @c direcaoAtual) são somente-leitura
 *            para o restante da aplicação;
 *          - Este módulo nunca altera @c estadoAtual, @c andarDestinoAtual, @c mascaraParadas
 *            nem @c temperaturaDeciC em @c g_elevador.
 *
 *          **Mapeamento elétrico (placa ElevadorPlaca.SchDoc):**
 *          - S1  | RB0 | IOC (IOCBF0), coletor aberto do A3144 ativo em nível baixo;
 *          - S2  | RB3 | IOC (IOCBF3), coletor aberto do A3144 ativo em nível baixo;
 *          - S3  | RA0 | CMP1 (C1IN0- vs FVR 2x = 2,048 V), ativo => MC1OUT = 1;
 *          - S4  | RA1 | CMP2 (C2IN1- vs FVR 2x = 2,048 V), ativo => MC2OUT = 1;
 *          - PWM | RA3 | CCP3/PWM3 (TMR2, PR2 = 255, Fosc = 8 MHz => 10 bits @ 7,81 kHz);
 *          - Dir | RA7 | 1 = sobe (estado 3), 0 = desce (estado 2);
 *          - Enc | RA4 | T0CKI, TMR0 em modo contador (borda de descida, 8 bits).
 */

#ifndef MOVIMENTACAO_H
#define MOVIMENTACAO_H

#include <stdint.h>
#include <stdbool.h>
#include "projeto_config.h"

/* ============================================================================
 * CONFIGURACAO EM TEMPO DE COMPILACAO
 * ============================================================================ */

/**
 * @def MOV_REGISTRAR_TMR4_PROPRIO
 * @brief Controla o registro automático da base de tempo de 1 ms no TMR4.
 * @details O driver do TMR4 gerado pelo MCC suporta apenas um ponteiro de callback;
 *          manter em @c 0U permite que o @c main.c encadeie Movimentacao_Tick1ms() junto
 *          com outras tarefas periódicas sem sobrescrever handlers.
 */
#ifndef MOV_REGISTRAR_TMR4_PROPRIO
#define MOV_REGISTRAR_TMR4_PROPRIO  0U  /**< 0 = chamado externamente; 1 = registra no Init. */
#endif

/* ============================================================================
 * TIPOS DE DADOS
 * ============================================================================ */

/**
 * @brief Estrutura de retrato instantâneo dos dados de movimentação.
 * @details Permite copiar todos os campos de estado, posição e velocidade dentro de uma
 *          única seção crítica (GIE = 0), evitando inconsistências entre bytes caso uma
 *          interrupção de sensor ou timer ocorra durante a montagem da telemetria.
 */
typedef struct {
    uint8_t  ultimoAndar;        /**< Último andar detectado (0..3) - campo A da telemetria. */
    uint8_t  estadoMotor;        /**< Estado do motor: 0 = parado, 2 = descendo, 3 = subindo - campo M. */
    uint8_t  posicaoMm;          /**< Altura estimada em mm (0..180) - campo HHH. */
    uint16_t velocidadeDeciMmS;  /**< Velocidade em 0,1 mm/s (0..511) - campo VV.V. */
    uint16_t pulsos;             /**< Contagem acumulada do encoder (0..215 bordas). */
    bool     referenciado;       /**< Indica se S1 calibrou o zero físico do percurso (true). */
} MovimentacaoSnapshot_t;

/* ============================================================================
 * CICLO DE VIDA E BASE DE TEMPO
 * ============================================================================ */

/**
 * @brief Inicializa o hardware de movimentação e vincula os eventos de sensor ao MCC.
 * @details Aguarda o assentamento da tensão de referência FVR (~100 us) antes de ler
 *          os comparadores, zera PWM3 e Dir, registra os callbacks das ISRs dos sensores
 *          (IOCBF0, IOCBF3, CMP1 e CMP2) e realiza uma leitura inicial de S1..S4 para
 *          verificar se a cabine já parte referenciada no térreo.
 */
void Movimentacao_Init(void);

/**
 * @brief Gancho de 1 ms executado em contexto de interrupção (TMR4).
 * @details Incrementa o relógio interno do módulo e sincroniza a diferença de contagem
 *          do TMR0 antes que ocorra overflow de 8 bits, mantendo ativa a janela de
 *          inércia após o corte do motor e a base de tempo do cálculo de velocidade.
 */
void Movimentacao_Tick1ms(void);

/**
 * @brief Tarefa periódica não-bloqueante chamada a cada iteração do loop principal.
 * @details Executa três etapas:
 *          1. Captura atômica dos contadores das ISRs e verificação redundante por polling dos fins de curso;
 *          2. Conversão inteira de pulsos para milímetros e velocidade (0,1 mm/s) fora da seção crítica;
 *          3. Publicação segura dos resultados na estrutura global @c g_elevador.
 */
void Movimentacao_Atualizar(void);

/* ============================================================================
 * COMANDOS DE ACIONAMENTO E ALVO
 * ============================================================================ */

/**
 * @brief Aciona o motor no sentido solicitado aplicando o ciclo útil PWM_DUTY_PADRAO.
 * @details Valida intertravamentos antes de energizar: recusa reversão direta com o motor
 *          em movimento e bloqueia partida contra fins de curso já ativos (S4 subindo ou
 *          S1 descendo). O tempo morto de 500 ms na inversão deve ser garantido antes.
 * @param subir Sentido de acionamento (@c true para subir, @c false para descer).
 * @return @c true se o acionamento foi aceito e iniciado; @c false se recusado por intertravamento.
 */
bool Movimentacao_Mover(bool subir);

/**
 * @brief Interrompe o movimento aplicando freio curto (short brake) na ponte H.
 * @details Carrega duty cycle 0 no PWM3 mantendo o pino Dir inalterado e abre a janela
 *          de inércia (50 ms) para contabilizar o deslizamento residual da cabine.
 */
void Movimentacao_Parar(void);

/**
 * @brief Define o andar de destino para parada imediata via interrupção de hardware.
 * @details Quando o sensor Hall correspondente disparar, a ISR corta o PWM antes mesmo
 *          de retornar ao loop principal. Se a cabine já estiver sobre o sensor, para
 *          imediatamente e sinaliza chegada; o alvo é limpo após o primeiro disparo.
 * @param andar Índice do andar de destino (0..3).
 * @return @c true se o andar-alvo for válido e configurado; @c false caso contrário.
 */
bool Movimentacao_DefinirAndarAlvo(uint8_t andar);

/**
 * @brief Desativa o alvo atual; a ISR passa a cortar o motor apenas nos fins de curso.
 */
void Movimentacao_LimparAndarAlvo(void);

/**
 * @brief Retorna o andar-alvo configurado atualmente.
 * @return Índice do andar-alvo (0..3) ou @c ANDAR_INVALIDO se não houver alvo.
 */
uint8_t Movimentacao_GetAndarAlvo(void);

/**
 * @brief Lê e limpa de forma atômica a flag de chegada ao andar-alvo.
 * @return @c true uma única vez após a ISR (ou Movimentacao_DefinirAndarAlvo()) confirmar parada; @c false caso contrário.
 */
bool Movimentacao_ConsumirChegada(void);

/**
 * @brief Lê e limpa de forma atômica a flag de parada por proteção de fim de curso.
 * @return @c true uma única vez se o motor foi cortado por atingir S1 descendo ou S4 subindo; @c false caso contrário.
 */
bool Movimentacao_ConsumirParadaProtecao(void);

/* ============================================================================
 * CONSULTAS DE SENSORES E ODOMETRIA (SEGURAS CONTRA ISR)
 * ============================================================================ */

/**
 * @brief Lê o estado lógico instantâneo do sensor Hall de um andar específico (0..3).
 * @details Consulta o nível digital de RB0/RB3 para S1/S2 e a saída dos comparadores
 *          CMP1/CMP2 para S3/S4.
 * @param andar Índice do andar a ser verificado (0..3).
 * @return @c true quando o ímã está sobre o sensor; @c false caso contrário.
 */
bool Movimentacao_SensorAtivo(uint8_t andar);

/**
 * @brief Verifica diretamente se o sensor do térreo (S1 em RB0) está ativo.
 * @return @c true se S1 estiver ativo; @c false caso contrário.
 */
bool Movimentacao_S1Ativo(void);

/**
 * @brief Varre os quatro sensores Hall e identifica o andar atual da cabine.
 * @return Índice do andar ativo (0..3) ou @c ANDAR_INVALIDO caso a cabine esteja em trânsito entre andares.
 */
uint8_t Movimentacao_AndarPeloSensor(void);

/**
 * @brief Indica se o motor está em movimento.
 * @return @c true enquanto o motor estiver energizado (subindo ou descendo); @c false caso contrário.
 */
bool Movimentacao_EmMovimento(void);

/**
 * @brief Indica se o zero de posição já foi calibrado pela passagem em S1.
 * @return @c true se a cabine já estiver referenciada; @c false caso contrário.
 */
bool Movimentacao_Referenciado(void);

/**
 * @brief Retorna o índice do último andar detectado pelos sensores Hall.
 * @return Índice do último andar detectado (0..3).
 */
uint8_t Movimentacao_GetUltimoAndar(void);

/**
 * @brief Retorna a altura calculada da cabine em milímetros.
 * @return Posição vertical estimada em milímetros (0..180).
 */
uint8_t Movimentacao_GetPosicaoMm(void);

/**
 * @brief Lê de forma atômica (16 bits) a velocidade atual da cabine.
 * @return Velocidade atual em décimos de mm/s (0..511).
 */
uint16_t Movimentacao_GetVelocidadeDeciMmS(void);

/**
 * @brief Lê de forma atômica (16 bits) a contagem acumulada do encoder.
 * @return Contagem acumulada de pulsos do encoder (0..215).
 */
uint16_t Movimentacao_GetPulsos(void);

/**
 * @brief Retorna o estado atual do motor codificado para a telemetria.
 * @return Estado do motor codificado (0, 2 ou 3).
 */
EstadoMotorSerial_t Movimentacao_GetEstadoMotorSerial(void);

/**
 * @brief Retorna o último sentido comandado ao motor.
 * @return @c true para subindo; @c false para descendo.
 */
bool Movimentacao_GetDirecaoSubindo(void);

/**
 * @brief Copia todos os dados de movimentação de uma única vez para a estrutura de destino.
 * @details Desabilita GIE brevemente para garantir coerência entre posição, velocidade e estado.
 * @param[out] destino Ponteiro para a estrutura @ref MovimentacaoSnapshot_t que receberá a cópia.
 */
void Movimentacao_GetSnapshot(MovimentacaoSnapshot_t *destino);

#endif /* MOVIMENTACAO_H */
