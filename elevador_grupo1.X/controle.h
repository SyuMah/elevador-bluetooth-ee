/**
 * @file controle.h
 * @brief Interface complementar de temporização e base de tempo do módulo de controle
 *        e escalonamento (algoritmo SCAN) do elevador para o PIC16F1827.
 * @details Expõe as rotinas de relógio interno e sincronização temporal de 1 ms do
 *          módulo @c controle.c, atuando em conjunto com as funções principais da máquina
 *          de estados declaradas em @c projeto_config.h (CONTROLE_Inicializar(),
 *          CONTROLE_AtualizarMaquinaEstados() e CONTROLE_AdicionarSolicitacao()):
 *          - **Base de tempo de 1 ms (TMR1):** alimenta o contador livre de milissegundos,
 *            controla as temporizações não-bloqueantes de porta aberta
 *            (@c TEMPO_ESPERA_PORTA_MS) e tempo morto de reversão do motor
 *            (@c TEMPO_REVERSAO_MS = 500 ms), além de gerar o disparo periódico de
 *            300 ms para envio da telemetria serial;
 *          - **Leitura atômica de tempo:** fornece acesso seguro a variáveis de 16 bits
 *            incrementadas em contexto de interrupção, evitando inconsistência entre
 *            bytes durante leituras no loop principal.
 */

#ifndef CONTROLE_H
#define CONTROLE_H

#include "projeto_config.h"

/* ============================================================================
 * BASE DE TEMPO E TEMPORIZACAO DO CONTROLE (TMR1 - 1 MS)
 * ============================================================================ */

/**
 * @brief Gancho de 1 ms executado em contexto de interrupção (registrado no TMR1).
 * @details Incrementa o contador livre de milissegundos (@c tickMs), decrementa o
 *          temporizador global @c g_contadorEsperaMs utilizado pelos estados de espera
 *          de porta e reversão de sentido, e levanta a flag @c g_flagTelemetria300ms a
 *          cada 300 ms (@c TEMPO_TELEMETRIA_MS) para sincronizar o envio serial.
 */
void CONTROLE_Tick1ms(void);

/**
 * @brief Lê e retorna o contador interno de milissegundos de forma atômica (16 bits).
 * @details Salva o estado de @c GIE, desabilita interrupções brevemente para ler os dois
 *          bytes de @c tickMs sem preempção pela ISR do TMR1 e restaura @c GIE ao sair.
 *          O contador opera em módulo 65536 (reinicia a cada 65,536 segundos).
 * @return Tempo atual decorrido em milissegundos (0..65535).
 */
uint16_t CONTROLE_TempoMs(void);

#endif /* CONTROLE_H */
