/**
 * @file movimentacao.h
 * @brief Modulo de Movimentacao e Sensoriamento do elevador.
 *  - Ponte H TB6612FNG (PWM3 em RA3 + Dir em RA7);
 *  - Sensores Hall A3144 dos andares (S1/S2 por IOC, S3/S4 por comparadores);
 *  - Encoder optico (RA4/T0CKI contado pelo TMR0), posição (mm) e velocidade (mm/s).
 */

#ifndef MOVIMENTACAO_H
#define MOVIMENTACAO_H

#include <stdint.h>
#include <stdbool.h>
#include "projeto_config.h"

/* Controla o registro automatico da base de tempo de 1 ms no TMR4.
 * O driver do TMR4 gerado pelo MCC suporta apenas um ponteiro de callback;
 * manter em 0U permite que o main.c encadeie Movimentacao_Tick1ms() junto
 * com outras tarefas periodicas sem sobrescrever handlers */
#ifndef MOV_REGISTRAR_TMR4_PROPRIO
#define MOV_REGISTRAR_TMR4_PROPRIO  0U  /* 0 = chamado externamente; 1 = registra no Init */
#endif

/* Estrutura de retrato instantaneo dos dados de movimentacao.
 * Permite copiar todos os campos de estado, posicao e velocidade dentro de uma
 * unica secao critica (GIE = 0), evitando inconsistencias entre bytes caso uma
 * interrupcao de sensor ou timer ocorra durante a montagem da telemetria */
typedef struct {
    uint8_t  ultimoAndar;        /**< Ultimo andar atingido (0..3) - campo A da Tabela 1 */
    uint8_t  estadoMotor;        /**< 0 = parado, 2 = descendo, 3 = subindo - campo M (EstadoMotorSerial_t) */
    uint8_t  posicaoMm;          /**< Altura em mm (0..180) - campo HHH */
    uint16_t velocidadeDeciMmS;  /**< Velocidade em decimos de mm/s (0..511) - campo VV.V */
    uint16_t pulsos;             /**< Contagem de pulsos do encoder (0..215) */
    bool     referenciado;       /**< true se S1 já foi detectado (zero de posição válido) */
} MovimentacaoSnapshot_t;

/* ============================================================================
 * CICLO DE VIDA
 * ============================================================================ */

/* Inicializa o hardware de movimentacao e vincula os eventos de sensor ao MCC.
 * Aguarda o assentamento da tensao de referencia FVR (~100 us) antes de ler
 * os comparadores, zera PWM3 e Dir, registra os callbacks das ISRs dos sensores
 * (IOCBF0, IOCBF3, CMP1 e CMP2) e realiza uma leitura inicial de S1..S4 para
 * verificar se a cabine ja parte referenciada no terreo */
void Movimentacao_Init(void);

/* Gancho de 1 ms executado em contexto de interrupcao (TMR4).
 * Incrementa o relogio interno do modulo e sincroniza a diferenca de contagem
 * do TMR0 antes que ocorra overflow de 8 bits, mantendo ativa a janela de
 * inercia apos o corte do motor e a base de tempo do calculo de velocidade */
void Movimentacao_Tick1ms(void);

/* Tarefa periodica nao-bloqueante chamada a cada iteracao do loop principal.
 * Executa tres etapas: (1) captura dos contadores das ISRs e verificacao
 * redundante por polling dos fins de curso; (2) conversao inteira de pulsos
 * para milimetros e velocidade (0,1 mm/s) fora da secao critica; (3) publicacao
 * segura dos resultados na estrutura global g_elevador */
void Movimentacao_Atualizar(void);

/* Aciona o motor no sentido solicitado aplicando o ciclo util PWM_DUTY_PADRAO.
 * Valida intertravamentos antes de energizar: recusa reversao direta com o motor
 * em movimento e bloqueia partida contra fins de curso ja ativos (S4 subindo ou
 * S1 descendo). O tempo morto de 500 ms na inversao deve ser garantido antes */
bool Movimentacao_Mover(bool subir);

/* Interrompe o movimento aplicando short brake na ponte H.
 * Carrega duty cycle 0 no PWM3 mantendo o pino Dir inalterado e abre a janela
 * de inercia (50 ms) para contabilizar o deslizamento residual da cabine */
void Movimentacao_Parar(void);

/* Define o andar de destino para parada imediata via interrupcao de hardware.
 * Quando o sensor Hall correspondente disparar, a ISR corta o PWM antes mesmo
 * de retornar ao loop principal. Se a cabine ja estiver sobre o sensor, para
 * imediatamente e sinaliza chegada; o alvo e limpo apos o primeiro disparo */
bool Movimentacao_DefinirAndarAlvo(uint8_t andar);

/** Desativa o alvo atual; a ISR passa a cortar o motor apenas nos fins de curso. */
void Movimentacao_LimparAndarAlvo(void);

/** Retorna o andar-alvo configurado (0..3) ou ANDAR_INVALIDO se nao houver alvo. */
uint8_t Movimentacao_GetAndarAlvo(void);

/* Le e limpa de forma atomica a flag de chegada ao andar-alvo.
 * Retorna true uma unica vez apos a ISR (ou DefinirAndarAlvo) confirmar parada */
bool Movimentacao_ConsumirChegada(void);

/* Le e limpa a flag de parada por protecao de fim de curso.
 * Indica se o motor foi cortado por atingir S1 descendo ou S4 subindo */
bool Movimentacao_ConsumirParadaProtecao(void);

/* Le o estado logico instantaneo do sensor Hall de um andar especifico (0..3).
 * Consulta o nivel digital de RB0/RB3 para S1/S2 e a saida dos comparadores
 * CMP1/CMP2 para S3/S4, retornando true quando o ima esta sobre o sensor */
bool Movimentacao_SensorAtivo(uint8_t andar);

/** Verifica diretamente se o sensor do terreo (S1 em RB0) esta ativo. */
bool Movimentacao_S1Ativo(void);

/* Varre os quatro sensores Hall e retorna o indice do andar ativo (0..3),
 * ou ANDAR_INVALIDO caso a cabine esteja em transito entre andares */
uint8_t Movimentacao_AndarPeloSensor(void);

/** Retorna true enquanto o motor estiver energizado (subindo ou descendo). */
bool Movimentacao_EmMovimento(void);

/** Retorna true se o zero de posicao ja foi calibrado pela passagem em S1. */
bool Movimentacao_Referenciado(void);

/** Retorna o indice do ultimo andar detectado pelos sensores Hall (0..3). */
uint8_t Movimentacao_GetUltimoAndar(void);

/** Retorna a altura calculada da cabine em milimetros (0..180). */
uint8_t Movimentacao_GetPosicaoMm(void);

/** Le (16 bits) a velocidade atual em decimos de mm/s (0..511). */
uint16_t Movimentacao_GetVelocidadeDeciMmS(void);

/** Le (16 bits) a contagem acumulada do encoder (0..215). */
uint16_t Movimentacao_GetPulsos(void);

/** Retorna o estado atual do motor codificado para a telemetria (0, 2 ou 3). */
EstadoMotorSerial_t Movimentacao_GetEstadoMotorSerial(void);

/** Retorna o ultimo sentido comandado (true = subindo, false = descendo). */
bool Movimentacao_GetDirecaoSubindo(void);

/* Copia todos os dados de movimentacao de uma unica vez para a estrutura destino.
 * Desabilita GIE brevemente para garantir coerencia entre posicao, velocidade e estado */
void Movimentacao_GetSnapshot(MovimentacaoSnapshot_t *destino);

#endif /* MOVIMENTACAO_H */
