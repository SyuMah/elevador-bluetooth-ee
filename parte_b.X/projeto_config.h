/**
 * @file projeto_config.h
 * @brief Definições globais, tipos de dados, variáveis compartilhadas e assinaturas de funções.
 * @details Contrato de integração entre os módulos do projeto Elevador Inteligente (PIC16F1827).
 */

#ifndef PROJETO_CONFIG_H
#define PROJETO_CONFIG_H

#include <stdint.h>
#include <stdbool.h>

/* ============================================================================
 * CONSTANTES DO SISTEMA
 * ============================================================================ */

#define MAX_SOLICITACOES        5U      /**< Número máximo de solicitações simultâneas */
#define TOTAL_ANDARES           4U      /**< Andares numerados de 0 a 3 */
#define ANDAR_TERREO            0U      /**< Andar 0 (sensor S1) */
#define ANDAR_TOPO              3U      /**< Andar 3 (sensor S4) */
#define ANDAR_INVALIDO          0xFFU   /**< Sem andar: entre andares ou sem alvo */
#define PERCURSO_TOTAL_MM       180U    /**< Percurso útil total em milímetros */
#define PULSOS_PERCURSO_TOTAL   215U    /**< Total de pulsos do encoder nos 180 mm */

#define TEMPO_TELEMETRIA_MS     300U    /**< Intervalo de envio serial em ms */
#define TEMPO_ESPERA_PORTA_MS   2000U   /**< Espera ao atingir o andar de destino em ms */
#define TEMPO_REVERSAO_MS       500U    /**< Espera antes de inverter sentido do motor em ms */

#define PWM_DUTY_PADRAO         450U    /**< Ciclo útil inicial (resolução 10 bits: ~44%) */
#define PWM_DUTY_MIN            410U    /**< Ciclo útil mínimo (~40%) */
#define PWM_DUTY_MAX            512U    /**< Ciclo útil máximo (~50%) */
#define VELOCIDADE_MAX_DECIMM_S 511U    /**< Limite da velocidade medida (51.1 mm/s) */

/* ============================================================================
 * TIPOS E ESTRUTURAS DE DADOS (TYPEDEFS)
 * ============================================================================ */

/**
 * @brief Estados principais da máquina de estados do elevador.
 */
typedef enum {
    ESTADO_PARADO = 0,       /**< Motor parado (repouso ou aguardando decisão) */
    ESTADO_SUBINDO,          /**< Movimento ascendente (Dir = 1) */
    ESTADO_DESCENDO,         /**< Movimento descendente (Dir = 0) */
    ESTADO_ESPERA_PORTA,     /**< Aguardando 2 s no andar atendido */
    ESTADO_REVERSAO          /**< Aguardando 500 ms antes de inverter o sentido */
} EstadoElevador_t;

/**
 * @brief Código do estado do motor enviado no quadro de telemetria (campo M).
 */
typedef enum {
    MOTOR_PARADO   = 0,      /**< Motor desligado */
    MOTOR_DESCENDO = 2,      /**< Motor em movimento descendente */
    MOTOR_SUBINDO  = 3       /**< Motor em movimento ascendente */
} EstadoMotorSerial_t;

/**
 * @brief Estrutura que representa uma solicitação de usuário ($OD).
 */
typedef struct {
    uint8_t origem;          /**< Andar de origem (0..3) */
    uint8_t destino;         /**< Andar de destino (0..3) */
    bool    ativa;           /**< Indica se o slot da fila está ocupado */
    bool    embarcado;       /**< Indica se o passageiro já foi recolhido na origem */
} Solicitacao_t;

/**
 * @brief Estrutura consolidada de estado e telemetria do elevador.
 */
typedef struct {
    EstadoElevador_t estadoAtual;       /**< Estado atual da máquina de estados */
    uint8_t          direcaoAtual;      /**< 1 = subindo, 0 = descendo */
    uint8_t          ultimoAndar;       /**< Último andar detectado pelos sensores Hall (0..3) */
    uint8_t          andarDestinoAtual; /**< Andar alvo imediato no percurso (0..3) */
    uint8_t          mascaraParadas;    /**< Bitmask (bits 0..3) dos andares pendentes no percurso */
    uint16_t         pulsosEncoder;     /**< Contagem acumulada de pulsos do encoder (0..215) */
    uint8_t          posicaoMm;         /**< Altura atual em mm (0..180) */
    uint16_t         velocidadeDeciMmS; /**< Velocidade em décimos de mm/s (ex.: 203 = 20.3 mm/s) */
    uint16_t         temperaturaDeciC;  /**< Temperatura da ponte H em décimos de °C (ex.: 351 = 35.1 °C) */
} DadosElevador_t;

/* ============================================================================
 * VARIÁVEIS GLOBAIS COMPARTILHADAS (DEFINIDAS NO main.c)
 * ============================================================================ */

extern volatile DadosElevador_t g_elevador;
extern Solicitacao_t            g_filaSolicitacoes[MAX_SOLICITACOES];

extern volatile bool            g_flagTelemetria300ms;
extern volatile uint16_t        g_contadorEsperaMs;
extern volatile bool            g_eventoSensorAndar;

/* ============================================================================
 * ASSINATURAS DE FUNÇÕES — MÓDULO 1: CONTROLE E ALGORITMO SCAN
 * ============================================================================ */

/**
 * @brief Inicializa a fila de solicitações e a máquina de estados em repouso no andar 0.
 */
void CONTROLE_Inicializar(void);

/**
 * @brief Adiciona uma nova solicitação ($OD) na fila de até 5 posições.
 * @param origem Andar de origem (0..3).
 * @param destino Andar de destino (0..3).
 * @return true se a solicitação foi inserida com sucesso; false se inválida ou fila cheia.
 */
bool CONTROLE_AdicionarSolicitacao(uint8_t origem, uint8_t destino);

/**
 * @brief Executa um ciclo da máquina de estados e do algoritmo SCAN de otimização de percurso.
 */
void CONTROLE_AtualizarMaquinaEstados(void);

/* ============================================================================
 * ASSINATURAS DE FUNÇÕES — MÓDULO 2: MOTOR, SENSORES, ENCODER E TEMPERATURA
 * ============================================================================ */

/**
 * @brief Inicializa periféricos de acionamento e realiza calibração inicial no sensor S1.
 */
void HARDWARE_Inicializar(void);

/**
 * @brief Aciona o motor na direção e ciclo útil especificados.
 * @param subir true para movimento ascendente (Dir = 1), false para descendente (Dir = 0).
 * @param duty10Bits Valor do PWM de 10 bits (0..1023).
 */
void MOTOR_Acionar(bool subir, uint16_t duty10Bits);

/**
 * @brief Interrompe imediatamente o acionamento do motor na ponte H.
 */
void MOTOR_Parar(void);

/**
 * @brief Atualiza a posição em mm e a velocidade em décimos de mm/s a partir do encoder óptico.
 */
void SENSORES_AtualizarPosicaoVelocidade(void);

/**
 * @brief Lê o canal ADC do sensor LM35 e atualiza a temperatura da ponte H em décimos de °C.
 */
void SENSORES_AtualizarTemperatura(void);

/**
 * @brief Callback chamado pelas ISRs dos sensores Hall S1..S4 (IOC e Comparadores).
 * @param andarDetectado Índice do andar detectado (0 para S1 até 3 para S4).
 */
void SENSORES_NotificarAndarISR(uint8_t andarDetectado);

/* ============================================================================
 * ASSINATURAS DE FUNÇÕES — MÓDULO 3: BLUETOOTH (UART) E MATRIZ DE LEDS (SPI)
 * ============================================================================ */

/**
 * @brief Inicializa a comunicação serial HC-06 e os registradores do controlador MAX7219.
 */
void INTERFACE_Inicializar(void);

/**
 * @brief Lê bytes disponíveis na UART e interpreta quadros no formato "$OD<cr>".
 */
void SERIAL_ProcessarRecepcao(void);

/**
 * @brief Formata e envia via UART o quadro de telemetria "$A,D,M,HHH,VV.V,TTT.T<cr>".
 */
void SERIAL_EnviarTelemetria(void);

/**
 * @brief Atualiza a matriz de LEDs 8x8 (último andar, seta de sentido e andares pendentes).
 */
void MATRIZ_AtualizarDisplay(void);

#endif /* PROJETO_CONFIG_H */
