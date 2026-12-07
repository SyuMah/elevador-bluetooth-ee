/**
 * @file comunicacao_interface.h
 * @brief Interface pública do módulo de comunicação Bluetooth (EUSART / HC-06),
 *        aquisição de temperatura (ADC / LM35) e exibição visual na matriz de LEDs
 *        8x8 (SPI / MAX7219) para o PIC16F1827.
 * @details Reúne as rotinas de interface homem-máquina e telemetria do elevador:
 *          - **Comunicação Serial (EUSART @ 19.200 bps, 8N1):** recebe comandos remotos
 *            no formato @c "$OD\r" via buffer circular alimentado por interrupção de 1 ms
 *            e transmite pacotes de telemetria a cada 300 ms;
 *          - **Sensoriamento Analógico (ADC 10 bits, canal AN2 / RA2):** converte o sinal
 *            do sensor LM35 (10 mV/°C) em décimos de grau Celsius usando aritmética
 *            inteira;
 *          - **Display Matricial (MSSP1 / SPI Modo 0 @ 1 MHz, CS em RB1):** controla o
 *            driver MAX7219 para exibir o andar atual, a seta de direção e os andares
 *            com chamadas pendentes.
 *
 *          **Mapeamento elétrico dos periféricos deste módulo:**
 *          - RX   | RB2 | EUSART RX (remapeado via APFCON0) conectado ao TX do HC-06;
 *          - TX   | RB5 | EUSART TX (remapeado via APFCON0) conectado ao RX do HC-06;
 *          - LM35 | RA2 | Entrada analógica AN2 (Vref+ = VDD = 5,0 V);
 *          - SCK1 | RB4 | Clock SPI (1 MHz) para o controlador MAX7219;
 *          - SDO1 | RA6 | Saída de dados SPI (remapeada via APFCON0) -> DIN do MAX7219;
 *          - CS   | RB1 | Chip Select / LOAD (ativo em nível baixo) do MAX7219.
 */

#ifndef COMUNICACAO_INTERFACE_H
#define COMUNICACAO_INTERFACE_H

#include "projeto_config.h"
#include <xc.h>
#include <stdint.h>
#include <stdbool.h>

/* ============================================================================
 * INICIALIZACAO DA INTERFACE E PERIFERICOS EXTERNOS
 * ============================================================================ */

/**
 * @brief Inicializa a comunicação SPI com o controlador MAX7219 e limpa os buffers.
 * @details Coloca o pino CS (RB1) em repouso alto, habilita o barramento MSSP1 (@c SPI1_Open),
 *          configura os registradores internos do MAX7219 (sem decodificação BCD, varredura
 *          das 8 colunas, brilho médio e saída do modo shutdown), apaga todos os LEDs e
 *          reinicia o estado do parser de recepção serial.
 */
void INTERFACE_Inicializar(void);

/* ============================================================================
 * COMUNICACAO BLUETOOTH (EUSART / HC-06)
 * ============================================================================ */

/**
 * @brief Gancho de 1 ms executado dentro da ISR do TMR1 para drenar a recepção UART.
 * @details Como o registrador @c RCREG do PIC16F1827 armazena apenas 2 bytes, esta função
 *          transfere imediatamente os bytes recebidos para uma fila circular interna de
 *          32 posições, evitando perda de dados (*overrun*) durante operações no loop.
 */
void SERIAL_Tick1ms(void);

/**
 * @brief Consome os bytes acumulados na fila circular e interpreta quadros @c "$OD\r".
 * @details Sincroniza no delimitador inicial @c '$', valida se origem (@c 'O') e destino
 *          (@c 'D') estão na faixa @c '0'..'3' com origem != destino e, ao detectar @c '\r',
 *          insere a solicitação na fila do módulo de controle via CONTROLE_AdicionarSolicitacao().
 */
void SERIAL_ProcessarRecepcao(void);

/**
 * @brief Formata e transmite o pacote de telemetria @c "$A,D,M,HHH,VV.V,TTT.T\r" a cada 300 ms.
 * @details Verifica a flag @c g_flagTelemetria300ms sinalizada pelo TMR1, captura uma cópia
 *          atômica de @c g_elevador (desabilitando @c GIE brevemente) e envia os campos ASCII
 *          formatados em inteiros sem depender de @c sprintf(), economizando memória Flash.
 */
void SERIAL_EnviarTelemetria(void);

/* ============================================================================
 * SENSORIAMENTO DE TEMPERATURA E DISPLAY MATRICIAL
 * ============================================================================ */

/**
 * @brief Executa a conversão ADC do sensor LM35 (canal AN2 / RA2) e atualiza a temperatura.
 * @details Converte a leitura de 10 bits para décimos de grau Celsius através da aproximação
 *          inteira <tt>(ADC * 39) >> 3</tt> (erro < 0,2% para Vref = 5,0 V), satura em 999
 *          (99,9 °C) e grava @c g_elevador.temperaturaDeciC de forma atômica (@c GIE = 0).
 */
void SENSORES_AtualizarTemperatura(void);

/**
 * @brief Atualiza a matriz de LEDs 8x8 (MAX7219) com o estado atual do elevador.
 * @details Lê atomicamente @c ultimoAndar, @c estadoAtual e @c mascaraParadas de @c g_elevador,
 *          monta o bitmap das 8 colunas (algarismo do andar nas colunas 1..4, seta de sentido
 *          nas colunas 6..8 e bits de paradas pendentes na base da coluna 8) e transmite
 *          via SPI compensando o espelhamento horizontal da montagem física.
 */
void MATRIZ_AtualizarDisplay(void);

#endif /* COMUNICACAO_INTERFACE_H */
