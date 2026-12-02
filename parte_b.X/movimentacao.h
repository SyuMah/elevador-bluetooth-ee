/**
 * @file movimentacao.h
 * @brief Interface pública do módulo de Movimentação e Sensoriamento do elevador.
 *
 * @details
 * Este módulo é dono de:
 *  - Ponte H TB6612FNG (PWM3 em RA3 + Dir em RA7);
 *  - Sensores Hall A3144 dos andares (S1/S2 por IOC, S3/S4 por comparadores);
 *  - Encoder óptico (RA4/T0CKI contado pelo TMR0), posição (mm) e velocidade (mm/s).
 *
 * Regras de uso para os demais módulos:
 *  - Nenhum outro módulo deve acessar PWM3, RA7 (Dir), TMR0, CMP1/CMP2 ou IOC de S1/S2.
 *  - Variáveis de 16 bits só devem ser lidas pelos getters (leitura atômica).
 *  - Os campos de g_elevador espelhados por este módulo (ultimoAndar, pulsosEncoder,
 *    posicaoMm, velocidadeDeciMmS, direcaoAtual) são atualizados por
 *    Movimentacao_Atualizar(); são somente-leitura para os outros módulos.
 *  - Este módulo NUNCA escreve em g_elevador.estadoAtual, andarDestinoAtual,
 *    mascaraParadas nem temperaturaDeciC.
 *
 * Mapeamento elétrico (placa ElevadorPlaca.SchDoc):
 *  | Sinal | Pino  | Observação                                              |
 *  |-------|-------|---------------------------------------------------------|
 *  | S1    | RB0   | IOC (IOCBF0), ativo em nível baixo                      |
 *  | S2    | RB3   | IOC (IOCBF3), ativo em nível baixo                      |
 *  | S3    | RA0   | CMP1 (C1IN0- contra FVR 2x = 2,048 V), ativo => C1OUT = 1 |
 *  | S4    | RA1   | CMP2 (C2IN1- contra FVR 2x = 2,048 V), ativo => C2OUT = 1 |
 *  | PWM   | RA3   | PWM3 (TMR2, PR2 = 255 => 10 bits @ 15,6 kHz)            |
 *  | Dir   | RA7   | 1 = sobe (estado 3), 0 = desce (estado 2)               |
 *  | Enc   | RA4   | T0CKI, TMR0 em modo contador (borda de descida, 8 bits) |
 */

#ifndef MOVIMENTACAO_H
#define MOVIMENTACAO_H

#include <stdint.h>
#include <stdbool.h>
#include "projeto_config.h"

/* ============================================================================
 * CONFIGURAÇÃO EM TEMPO DE COMPILAÇÃO
 * ============================================================================ */

/**
 * @brief Se 1, Movimentacao_Init() registra Movimentacao_Tick1ms() como handler do TMR4.
 * @details Deixe em 0 (padrão) quando outro módulo (Pessoa 2) já usa o TMR4 como base de
 *          tempo de 1 ms: nesse caso chame Movimentacao_Tick1ms() de dentro do handler dele.
 *          O TMR4 só admite UM handler; registrar dois faz o último sobrescrever o primeiro.
 */
#ifndef MOV_REGISTRAR_TMR4_PROPRIO
#define MOV_REGISTRAR_TMR4_PROPRIO  0U
#endif

/* ============================================================================
 * TIPOS
 * ============================================================================ */

/**
 * @brief Cópia consistente (tirada de forma atômica) dos dados de movimentação.
 * @details Use Movimentacao_GetSnapshot() para montar o quadro de telemetria sem que
 *          uma ISR altere os campos entre duas leituras.
 */
typedef struct {
    uint8_t  ultimoAndar;        /**< Último andar atingido (0..3) - campo A da Tabela 1 */
    uint8_t  estadoMotor;        /**< 0 = parado, 2 = descendo, 3 = subindo - campo M (EstadoMotorSerial_t) */
    uint8_t  posicaoMm;          /**< Altura em mm (0..180) - campo HHH */
    uint16_t velocidadeDeciMmS;  /**< Velocidade em décimos de mm/s (0..511) - campo VV.V */
    uint16_t pulsos;             /**< Contagem de pulsos do encoder (0..215) */
    bool     referenciado;       /**< true se S1 já foi detectado (zero de posição válido) */
} MovimentacaoSnapshot_t;

/* ============================================================================
 * CICLO DE VIDA
 * ============================================================================ */

/**
 * @brief Inicializa o módulo: Dir/PWM em repouso, registra os callbacks dos sensores
 *        (IOCBF0, IOCBF3, CMP1, CMP2) e faz a leitura inicial de S1..S4.
 * @pre SYSTEM_Initialize() já executado (inclui FVR_Initialize()) e interrupções globais ainda
 *      desabilitadas. A função aguarda ~100 us o assentamento da FVR antes de ler S3/S4.
 * @note Se S1 estiver ativo, o zero de posição é calibrado (referenciado = true).
 *       Caso contrário o elevador está em posição desconhecida: a Pessoa 2 deve
 *       descer até S1 (Movimentacao_Mover(false) com alvo ANDAR_TERREO).
 */
void Movimentacao_Init(void);

/**
 * @brief Gancho do tick de 1 ms (base de tempo da medição de velocidade).
 * @details Executa em contexto de ISR (TMR4). Custo: um incremento e a leitura do TMR0.
 *          Também mantém a contagem de pulsos fresca (<= 1 ms de atraso).
 * @note Sem este gancho a posição continua correta, mas a velocidade fica em 0 e a janela de
 *       inércia do encoder (pulsos após o corte do PWM) deixa de expirar.
 */
void Movimentacao_Tick1ms(void);

/**
 * @brief Rotina periódica não-bloqueante (chamar a cada volta do loop principal).
 * @details Fecha a contagem de pulsos, converte para mm (aritmética inteira), calcula
 *          a velocidade, espelha os campos em g_elevador e executa a rede de segurança
 *          por polling dos fins de curso. Não usa delays.
 */
void Movimentacao_Atualizar(void);

/* ============================================================================
 * COMANDOS (Pessoa 2)
 * ============================================================================ */

/**
 * @brief Liga o motor no sentido pedido com o ciclo útil padrão (PWM_DUTY_PADRAO).
 * @param subir true = ascendente (Dir = 1); false = descendente (Dir = 0).
 * @return true se o comando foi aceito; false se recusado por segurança:
 *         - motor girando no sentido contrário (pare, espere TEMPO_REVERSAO_MS e comande de novo);
 *         - já no fim de curso naquele sentido (S4 ativo subindo / S1 ativo descendo).
 * @note A espera de 500 ms na inversão de sentido é responsabilidade da Pessoa 2.
 * @warning Defina o alvo com Movimentacao_DefinirAndarAlvo() ANTES de mover; sem alvo o
 *          motor só para nos fins de curso.
 */
bool Movimentacao_Mover(bool subir);

/**
 * @brief Corta o PWM (freio curto da ponte H: IN1 != IN2 com PWM = 0).
 * @details Seguro chamar com o motor já parado.
 */
void Movimentacao_Parar(void);

/**
 * @brief Define o andar-alvo; a ISR do sensor correspondente para o motor ao ativá-lo.
 * @param andar Andar alvo (0..3). Valor fora da faixa remove o alvo.
 * @return true se o elevador JÁ está nesse andar (sensor ativo): o motor é parado,
 *         e a flag de chegada é levantada imediatamente (sem necessidade de mover).
 * @note Limpa a flag de chegada e a de parada por proteção. O alvo é de USO ÚNICO: ao ser
 *       atingido (pela ISR ou por este retorno true) ele volta a ANDAR_INVALIDO, de modo que
 *       um alvo antigo nunca interrompe a viagem seguinte.
 */
bool Movimentacao_DefinirAndarAlvo(uint8_t andar);

/**
 * @brief Remove o alvo (a ISR passa a parar o motor somente nos fins de curso).
 */
void Movimentacao_LimparAndarAlvo(void);

/**
 * @brief Lê o andar-alvo atual.
 * @return Andar (0..3) ou ANDAR_INVALIDO se não houver alvo ou se ele já foi atingido.
 */
uint8_t Movimentacao_GetAndarAlvo(void);

/**
 * @brief Consome (lê e limpa, de forma atômica) a flag chegou_destino.
 * @return true uma única vez após o motor ter sido parado pela ISR no andar-alvo.
 */
bool Movimentacao_ConsumirChegada(void);

/**
 * @brief Consome a flag de parada por proteção de fim de curso (S1 descendo / S4 subindo).
 * @return true se o motor foi cortado por proteção desde a última chamada.
 */
bool Movimentacao_ConsumirParadaProtecao(void);

/* ============================================================================
 * CONSULTAS (Pessoas 2 e 3) - todas seguras contra ISR
 * ============================================================================ */

/**
 * @brief Estado instantâneo (nível) do sensor de um andar.
 * @param andar 0..3 (S1..S4).
 * @return true se o ímã da cabine está sobre o sensor (saída do A3144 em nível baixo).
 */
bool Movimentacao_SensorAtivo(uint8_t andar);

/**
 * @brief Leitura direta de S1 (térreo) - para verificar o andar 0 na inicialização.
 * @return true se S1 está ativo.
 */
bool Movimentacao_S1Ativo(void);

/**
 * @brief Andar cujo sensor está ativo agora.
 * @return 0..3, ou ANDAR_INVALIDO se a cabine está entre andares.
 */
uint8_t Movimentacao_AndarPeloSensor(void);

/**
 * @brief Indica se o motor está energizado.
 * @return true se movendo (estado M = 2 ou 3).
 */
bool Movimentacao_EmMovimento(void);

/**
 * @brief Indica se o zero de posição já foi calibrado por S1.
 * @return true se referenciado.
 */
bool Movimentacao_Referenciado(void);

/**
 * @brief Último andar atingido.
 * @return 0..3.
 */
uint8_t Movimentacao_GetUltimoAndar(void);

/**
 * @brief Posição da cabine.
 * @return Altura em mm (0..180), calculada na última chamada de Movimentacao_Atualizar().
 */
uint8_t Movimentacao_GetPosicaoMm(void);

/**
 * @brief Velocidade da cabine (leitura atômica de 16 bits).
 * @return Décimos de mm/s (0..511). Ex.: 203 => "20.3".
 */
uint16_t Movimentacao_GetVelocidadeDeciMmS(void);

/**
 * @brief Contagem de pulsos do encoder (leitura atômica de 16 bits).
 * @return 0..215.
 */
uint16_t Movimentacao_GetPulsos(void);

/**
 * @brief Estado do motor para o campo M da telemetria.
 * @return MOTOR_PARADO (0), MOTOR_DESCENDO (2) ou MOTOR_SUBINDO (3).
 */
EstadoMotorSerial_t Movimentacao_GetEstadoMotorSerial(void);

/**
 * @brief Sentido do último comando.
 * @return true = subindo (Dir = 1); false = descendo (Dir = 0).
 */
bool Movimentacao_GetDirecaoSubindo(void);

/**
 * @brief Copia todos os dados de movimentação de uma só vez (atômico).
 * @param destino Ponteiro para a estrutura a preencher (não pode ser nulo).
 */
void Movimentacao_GetSnapshot(MovimentacaoSnapshot_t *destino);

#endif /* MOVIMENTACAO_H */
