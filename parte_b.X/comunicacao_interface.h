/**
 * @file comunicacao_interface.h
 * @brief Declarações das funções de UART (HC-06), ADC (LM35) e Matriz de LEDs (MAX7219).
 */

#ifndef COMUNICACAO_INTERFACE_H
#define COMUNICACAO_INTERFACE_H

#include "projeto_config.h"
#include <xc.h>
#include <stdint.h>
#include <stdbool.h>

/**
 * @brief Inicializa os parâmetros internos e a matriz de LEDs MAX7219.
 */
void INTERFACE_Inicializar(void);

/**
 * @brief Guarda na fila os bytes que chegaram pela UART. Chamada a cada 1 ms pela interrupção do TMR1.
 */
void SERIAL_Tick1ms(void);

/**
 * @brief Processa bytes recebidos pela UART e trata comandos no formato "$OD<cr>".
 */
void SERIAL_ProcessarRecepcao(void);

/**
 * @brief Formata e envia via UART o quadro de telemetria "$A,D,M,HHH,VV.V,TTT.T<cr>".
 */
void SERIAL_EnviarTelemetria(void);

/**
 * @brief Lê o canal ADC do sensor LM35 (RA2/AN2) e atualiza g_elevador.temperaturaDeciC.
 */
void SENSORES_AtualizarTemperatura(void);

/**
 * @brief Atualiza a matriz de LEDs 8x8 (MAX7219) via SPI Modo 0 (1 MHz).
 */
void MATRIZ_AtualizarDisplay(void);

#endif /* COMUNICACAO_INTERFACE_H */