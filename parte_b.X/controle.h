/**
 * @file controle.h
 * @brief Parte B: lógica de atendimento das solicitações e base de tempo.
 * @details As funções públicas da máquina de estados estão em projeto_config.h.
 */

#ifndef CONTROLE_H
#define CONTROLE_H

#include "projeto_config.h"

/**
 * @brief Base de tempo de 1 ms, registrada como handler da interrupção do TMR1.
 * @details Conta o tempo livre, decrementa g_contadorEsperaMs e liga
 *          g_flagTelemetria300ms a cada 300 ms.
 */
void CONTROLE_Tick1ms(void);

/**
 * @brief Lê o contador de milissegundos de forma atômica.
 * @return Tempo em ms desde a inicialização (volta a zero a cada 65,5 s).
 */
uint16_t CONTROLE_TempoMs(void);

#endif /* CONTROLE_H */
