/**
 * @file projeto_config.h
 * @brief Definições globais, constantes físicas, tipos de dados, variáveis compartilhadas
 *        e contrato de interfaces entre os módulos do sistema Elevador Inteligente
 *        (PIC16F1827).
 * @details Atua como espinha dorsal de integração entre as três camadas do firmware:
 *          - **Módulo 1 (Controle / @c controle.c):** máquina de estados principal, base de
 *            tempo de 1 ms e algoritmo SCAN de escalonamento de chamadas;
 *          - **Módulo 2 (Hardware e Odometria / @c movimentacao.c):** acionamento da ponte H
 *            (TB6612FNG), leitura dos sensores Hall (IOC e comparadores), contagem do
 *            encoder óptico (TMR0) e cálculo de posição/velocidade;
 *          - **Módulo 3 (Comunicação e IHM / @c comunicacao_interface.c):** recepção e
 *            telemetria Bluetooth via EUSART (HC-06), aquisição analógica do LM35
 *            (ADC) e exibição visual na matriz de LEDs 8x8 via SPI (MAX7219).
 *
 *          **Regras de concorrência e propriedade de dados (PIC16F1827 - arquitetura 8 bits):**
 *          - Variáveis globais compartilhadas com ISRs usam o qualificador @c volatile;
 *          - Leituras e escritas de campos multi-byte (16 bits) no loop principal
 *            devem ocorrer em seção crítica (@c GIE = 0) para evitar corrupção entre bytes;
 *          - Cada campo de @c g_elevador possui um único módulo escritor autorizado,
 *            evitando condições de corrida sem necessidade de travas complexas.
 */

#ifndef PROJETO_CONFIG_H
#define PROJETO_CONFIG_H

#include <stdint.h>
#include <stdbool.h>

/* ============================================================================
 * CONSTANTES DO SISTEMA (DIMENSOES FISICAS, TEMPOS E LIMITES DE PWM)
 * ============================================================================ */

#define MAX_SOLICITACOES        5U      /**< Capacidade máxima da fila de chamadas ($OD). */
#define TOTAL_ANDARES           4U      /**< Quantidade total de pavimentos (0 a 3). */
#define ANDAR_TERREO            0U      /**< Índice do pavimento inferior (sensor Hall S1). */
#define ANDAR_TOPO              3U      /**< Índice do pavimento superior (sensor Hall S4). */
#define ANDAR_INVALIDO          0xFFU   /**< Sentinela: cabine entre andares ou sem destino definido. */
#define PERCURSO_TOTAL_MM       180U    /**< Curso mecânico útil entre S1 e S4 (em mm). */
#define PULSOS_PERCURSO_TOTAL   215U    /**< Total de bordas do encoder óptico ao longo dos 180 mm (~0,837 mm por borda). */

#define TEMPO_TELEMETRIA_MS     300U    /**< Período (ms) não-bloqueante de envio do quadro serial de telemetria ($A,D,M,...). */
#define TEMPO_ESPERA_PORTA_MS   2000U   /**< Tempo (ms) não-bloqueante de embarque/desembarque no andar (2 s). */
#define TEMPO_REVERSAO_MS       500U    /**< Tempo morto (ms) não-bloqueante antes de inverter o sentido do motor. */

#define PWM_DUTY_PADRAO         450U    /**< Ciclo útil nominal de deslocamento em 10 bits (~44,0% de 0..1023). */
#define PWM_DUTY_MIN            410U    /**< Limite inferior de partida/operação em 10 bits (~40,1% para vencer o atrito estático). */
#define PWM_DUTY_MAX            512U    /**< Limite superior de segurança em 10 bits (~50,0% para evitar sobrecarga no motor DC). */
#define VELOCIDADE_MAX_DECIMM_S 511U    /**< Saturação da velocidade medida para telemetria em décimos de mm/s (51,1 mm/s). */

/* ============================================================================
 * TIPOS E ESTRUTURAS DE DADOS (TYPEDEFS)
 * ============================================================================ */

/**
 * @brief Estados da máquina de estados finitos (FSM) do módulo de controle.
 * @details Coordena o ciclo de atendimento das chamadas: partida, deslocamento, parada
 *          de serviço para embarque/desembarque e pausa de segurança na reversão.
 */
typedef enum {
    ESTADO_PARADO = 0,       /**< Cabine em repouso no térreo ou aguardando decisão. */
    ESTADO_SUBINDO,          /**< Motor energizado no sentido ascendente (Dir = 1). */
    ESTADO_DESCENDO,         /**< Motor energizado no sentido descendente (Dir = 0). */
    ESTADO_ESPERA_PORTA,     /**< Aguardando @c TEMPO_ESPERA_PORTA_MS após parar em andar. */
    ESTADO_REVERSAO          /**< Aguardando @c TEMPO_REVERSAO_MS antes de inverter sentido. */
} EstadoElevador_t;

/**
 * @brief Codificação do estado do motor transmitida no campo M da telemetria serial.
 * @details Segue o protocolo especificado: 0 = parado, 2 = descendo, 3 = subindo.
 */
typedef enum {
    MOTOR_PARADO   = 0,      /**< Ponte H com PWM = 0 (freio curto / motor desligado). */
    MOTOR_DESCENDO = 2,      /**< Motor tracionando no sentido descendente. */
    MOTOR_SUBINDO  = 3       /**< Motor tracionando no sentido ascendente. */
} EstadoMotorSerial_t;

/**
 * @brief Representa uma solicitação de viagem (@c "$OD") armazenada na fila do controle.
 * @details Cada pedido possui duas fases: enquanto @c embarcado == @c false, o alvo imediato é
 *          o andar de origem; após o embarque, o alvo passa a ser o andar de destino.
 */
typedef struct {
    uint8_t origem;          /**< Andar onde o passageiro aguarda embarque (0..3). */
    uint8_t destino;         /**< Andar de destino desejado pelo passageiro (0..3). */
    bool    ativa;           /**< Indica se este slot da fila está em uso (@c true). */
    bool    embarcado;       /**< Indica se o passageiro já foi recolhido na origem (@c true). */
} Solicitacao_t;

/**
 * @brief Estrutura central de estado compartilhado (*blackboard*) do elevador.
 * @details Consolida informações de controle, odometria e sensoriamento para consumo
 *          da telemetria serial e da matriz de LEDs. Campos de 16 bits devem ser
 *          acessados com interrupções globais (@c GIE) temporariamente desabilitadas.
 */
typedef struct {
    EstadoElevador_t estadoAtual;       /**< [Escrito por Controle] Estado atual da FSM. */
    uint8_t          direcaoAtual;      /**< [Escrito por Controle/Mov] Sentido atual: 1 = sobe, 0 = desce. */
    uint8_t          ultimoAndar;       /**< [Escrito por Movimentação] Último andar detectado pelo sensor Hall (0..3). */
    uint8_t          andarDestinoAtual; /**< [Escrito por Controle] Destino imediato (0..3). */
    uint8_t          mascaraParadas;    /**< [Escrito por Controle] Máscara de bits (0..3) de paradas pendentes. */
    uint16_t         pulsosEncoder;     /**< [Escrito por Movimentação] Contagem de bordas do encoder (0..215). */
    uint8_t          posicaoMm;         /**< [Escrito por Movimentação] Altura estimada (0..180 mm). */
    uint16_t         velocidadeDeciMmS; /**< [Escrito por Movimentação] Velocidade em 0,1 mm/s. */
    uint16_t         temperaturaDeciC;  /**< [Escrito por Interface] Temperatura do LM35 em 0,1 °C. */
} DadosElevador_t;

/* ============================================================================
 * VARIÁVEIS GLOBAIS COMPARTILHADAS (ALOCADAS NO main.c)
 * ============================================================================ */

extern volatile DadosElevador_t g_elevador; /**< Instância global compartilhada com o estado consolidado do elevador. */
extern Solicitacao_t            g_filaSolicitacoes[MAX_SOLICITACOES]; /**< Fila global compactada de solicitações de viagem. */

extern volatile bool            g_flagTelemetria300ms; /**< Flag levantada pela ISR de 1 ms a cada 300 ms para disparo da telemetria serial. */
extern volatile uint16_t        g_contadorEsperaMs; /**< Temporizador decrescente em milissegundos atualizado na ISR de 1 ms. */
extern volatile bool            g_eventoSensorAndar; /**< Flag levantada pelas ISRs dos sensores Hall (IOC/CMP) ao detectar um andar. */

/* ============================================================================
 * ASSINATURAS DE FUNÇÕES — MÓDULO 1: CONTROLE E ALGORITMO SCAN
 * ============================================================================ */

/**
 * @brief Inicializa a fila de solicitações, limpa indicadores e posiciona a máquina de estados em repouso.
 * @details Coloca a máquina de estados em repouso no andar térreo (andar 0).
 */
void CONTROLE_Inicializar(void);

/**
 * @brief Valida e insere uma nova chamada (@c "$OD") na fila compactada de solicitações.
 * @param origem Índice do andar de origem (0..@c TOTAL_ANDARES - 1).
 * @param destino Índice do andar de destino (0..@c TOTAL_ANDARES - 1).
 * @return @c true se a solicitação foi aceita; @c false caso os andares sejam inválidos,
 *         iguais ou a fila já tenha atingido @c MAX_SOLICITACOES.
 */
bool CONTROLE_AdicionarSolicitacao(uint8_t origem, uint8_t destino);

/**
 * @brief Executa um passo não-bloqueante da máquina de estados e do algoritmo SCAN.
 * @details Avalia eventos de sensores Hall, novas chamadas e fim de temporizações.
 */
void CONTROLE_AtualizarMaquinaEstados(void);

/* ============================================================================
 * ASSINATURAS DE FUNÇÕES — MÓDULO 2: MOTOR, SENSORES, ENCODER E TEMPERATURA
 * ============================================================================ */

/**
 * @brief Configura estado seguro inicial da ponte H (PWM = 0) e registra handlers das ISRs.
 * @details Vincula os handlers das ISRs dos sensores Hall S1..S4 e verifica se a cabine
 *          parte referenciada em S1.
 */
void HARDWARE_Inicializar(void);

/**
 * @brief Energiza o motor no sentido desejado aplicando o ciclo útil de 10 bits informado.
 * @details Respeita intertravamentos de fim de curso e bloqueio de reversão direta em movimento.
 * @param subir Sentido de acionamento (@c true = Dir 1 / subir, @c false = Dir 0 / descer).
 * @param duty10Bits Ciclo útil de 10 bits a aplicar no PWM.
 */
void MOTOR_Acionar(bool subir, uint16_t duty10Bits);

/**
 * @brief Corta imediatamente o PWM3 (duty = 0) parando o motor.
 * @details Coloca a ponte H TB6612FNG em freio curto (*short brake*) e inicia a janela
 *          de contagem de inércia.
 */
void MOTOR_Parar(void);

/**
 * @brief Rotina periódica não-bloqueante que sincroniza o encoder e atualiza odometria.
 * @details Converte pulsos em altura (mm) e velocidade (0,1 mm/s) usando aritmética
 *          inteira e publica os resultados em @c g_elevador.
 */
void SENSORES_AtualizarPosicaoVelocidade(void);

/**
 * @brief Realiza leitura ADC (10 bits) do sensor LM35 em RA2/AN2 e atualiza a temperatura.
 * @details Grava o resultado em @c g_elevador.temperaturaDeciC em décimos de grau Celsius.
 */
void SENSORES_AtualizarTemperatura(void);

/**
 * @brief Tratamento unificado da ativação dos sensores Hall S1..S4 (0..3).
 * @details Executado em contexto atômico (ISR ou seção crítica): corta o PWM se o andar
 *          for destino ou fim de curso, fecha contagem do encoder e recalibra zero em S1.
 * @param andarDetectado Índice do andar detectado pelo sensor Hall (0..3).
 */
void SENSORES_NotificarAndarISR(uint8_t andarDetectado);

/* ============================================================================
 * ASSINATURAS DE FUNÇÕES — MÓDULO 3: BLUETOOTH (UART) E MATRIZ DE LEDS (SPI)
 * ============================================================================ */

/**
 * @brief Inicializa o periférico SPI (MSSP1) e a interface com o controlador MAX7219.
 * @details Configura os registradores internos do controlador MAX7219, apaga a matriz 8x8
 *          e reinicia o parser de recepção UART.
 */
void INTERFACE_Inicializar(void);

/**
 * @brief Consome os bytes drenados da EUSART pela ISR de 1 ms e interpreta comandos.
 * @details Valida quadros no formato @c "$OD\r" e encaminha chamadas válidas para o
 *          módulo de controle.
 */
void SERIAL_ProcessarRecepcao(void);

/**
 * @brief Captura fotografia atômica de @c g_elevador e transmite telemetria serial.
 * @details Envia pela EUSART o pacote de telemetria @c "$A,D,M,HHH,VV.V,TTT.T\r" a cada 300 ms.
 */
void SERIAL_EnviarTelemetria(void);

/**
 * @brief Atualiza o conteúdo visual da matriz de LEDs 8x8 (MAX7219).
 * @details Exibe o último andar detectado, a seta de direção do movimento e os andares pendentes.
 */
void MATRIZ_AtualizarDisplay(void);

#endif /* PROJETO_CONFIG_H */
