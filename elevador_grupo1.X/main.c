/**
 * @file main.c
 * @brief Arquivo principal de inicialização, alocação de estado global e superloop cooperativo
 *        do sistema Elevador Inteligente no microcontrolador PIC16F1827.
 * @details Gerado originalmente pelo MPLAB Code Configurator (MCC v1.81.8, Driver v2.00) para o
 *          dispositivo PIC16F1827 e estruturado como ponto de entrada da aplicação:
 *          - Aloca as instâncias globais compartilhadas (@c g_elevador, @c g_filaSolicitacoes e
 *            flags de sincronização com ISRs) declaradas em @c projeto_config.h;
 *          - Multiplexa a base de tempo de 1 ms do TMR1 entre controle/temporização e drenagem
 *            da recepção serial EUSART;
 *          - Configura periféricos, pull-ups internos da PORTB, interrupções e módulos de software,
 *            executando em seguida o superloop cooperativo não-bloqueante.
 */

/*
 *  (c) 2018 Microchip Technology Inc. and its subsidiaries.
 *
 *  Subject to your compliance with these terms, you may use Microchip software and any
 *  derivatives exclusively with Microchip products. It is your responsibility to comply with third party
 *  license terms applicable to your use of third party software (including open source software) that
 *  may accompany Microchip software.
 *
 *  THIS SOFTWARE IS SUPPLIED BY MICROCHIP "AS IS". NO WARRANTIES, WHETHER
 *  EXPRESS, IMPLIED OR STATUTORY, APPLY TO THIS SOFTWARE, INCLUDING ANY
 *  IMPLIED WARRANTIES OF NON-INFRINGEMENT, MERCHANTABILITY, AND FITNESS
 *  FOR A PARTICULAR PURPOSE.
 *
 *  IN NO EVENT WILL MICROCHIP BE LIABLE FOR ANY INDIRECT, SPECIAL, PUNITIVE,
 *  INCIDENTAL OR CONSEQUENTIAL LOSS, DAMAGE, COST OR EXPENSE OF ANY KIND
 *  WHATSOEVER RELATED TO THE SOFTWARE, HOWEVER CAUSED, EVEN IF MICROCHIP
 *  HAS BEEN ADVISED OF THE POSSIBILITY OR THE DAMAGES ARE FORESEEABLE. TO
 *  THE FULLEST EXTENT ALLOWED BY LAW, MICROCHIP'S TOTAL LIABILITY ON ALL
 *  CLAIMS IN ANY WAY RELATED TO THIS SOFTWARE WILL NOT EXCEED THE AMOUNT
 *  OF FEES, IF ANY, THAT YOU HAVE PAID DIRECTLY TO MICROCHIP FOR THIS
 *  SOFTWARE.
 */

/* ============================================================================
 * INCLUSAO DE CABECALHOS E CONTRATOS DOS MODULOS
 * ============================================================================ */

#include "mcc_generated_files/mcc.h"
#include "projeto_config.h"
#include "controle.h"
#include "movimentacao.h"
#include "comunicacao_interface.h"

/* ============================================================================
 * VARIAVEIS GLOBAIS COMPARTILHADAS (ALOCACAO DO PROJETO)
 * ============================================================================ */

/**
 * @brief Instância única da estrutura de estado global (*blackboard*) declarada como @c extern
 *        em @c projeto_config.h.
 * @details Centraliza os dados de controle, odometria e temperatura trocados entre os módulos;
 *          campos de 16 bits e leituras compostas devem ser acessados em seção crítica (@c GIE = 0)
 *          por se tratar de uma arquitetura de 8 bits.
 */
volatile DadosElevador_t g_elevador = {
  .estadoAtual       = ESTADO_PARADO,
  .direcaoAtual      = 0U,
  .ultimoAndar       = 0U,
  .andarDestinoAtual = 0U,
  .mascaraParadas    = 0U,
  .pulsosEncoder     = 0U,
  .posicaoMm         = 0U,
  .velocidadeDeciMmS = 0U,
  .temperaturaDeciC  = 0U
};

Solicitacao_t g_filaSolicitacoes[MAX_SOLICITACOES]; /**< Fila compactada de solicitações de viagem ($OD) gerenciada pelo módulo de controle (acesso exclusivo no loop principal). */

volatile bool     g_flagTelemetria300ms = false; /**< Flag sinalizada pela ISR de 1 ms (TMR1) ao vencer o período de 300 ms da telemetria serial. */
volatile uint16_t g_contadorEsperaMs    = 0U;    /**< Temporizador decrescente em milissegundos (porta aberta e reversão), decrementado na ISR do TMR1. */
volatile bool     g_eventoSensorAndar   = false; /**< Flag levantada pelas ISRs dos sensores Hall (IOC / CMP1 / CMP2) ao detectar cruzamento de andar. */

/* ============================================================================
 * CALLBACKS DE INTERRUPCAO (BASE DE TEMPO DE 1 MS)
 * ============================================================================ */

/**
 * @brief Multiplexador da interrupção periódica de 1 ms do Timer 1 (TMR1).
 * @details Encadeia duas tarefas críticas de tempo em contexto de ISR:
 *          1. CONTROLE_Tick1ms(): atualiza o relógio livre, decrementa esperas de porta/reversão
 *             e dispara o gatilho de 300 ms da telemetria;
 *          2. SERIAL_Tick1ms(): drena continuamente o registrador @c RCREG da EUSART (FIFO de
 *             apenas 2 bytes) para o buffer circular em RAM, evitando perda por *overrun*.
 */
static void Tick1ms(void)
{
  CONTROLE_Tick1ms();
  SERIAL_Tick1ms();
}

/* ============================================================================
 * ROTINA PRINCIPAL E SUPERLOOP COOPERATIVO
 * ============================================================================ */

/**
 * @brief Ponto de entrada da aplicação no microcontrolador PIC16F1827.
 * @details Executa a configuração determinística de hardware e software antes de habilitar
 *          as interrupções globais:
 *          - Inicializa os periféricos configurados pelo MCC via @c SYSTEM_Initialize();
 *          - Habilita os pull-ups internos da PORTB (<tt>nWPUEN = 0</tt>) para os sensores
 *            Hall de coletor aberto (S1 em RB0 e S2 em RB3);
 *          - Vincula as bases de tempo de 1 ms (TMR1 para controle/UART e TMR4 para encoder/velocidade);
 *          - Inicializa os três módulos da aplicação (CONTROLE_Inicializar(), HARDWARE_Inicializar()
 *            e INTERFACE_Inicializar());
 *          - Habilita as interrupções de periféricos e globais, entrando em seguida em um
 *            superloop cooperativo totalmente não-bloqueante.
 */
void main(void)
{
  /* Inicializa oscilador (8 MHz), pinos, FVR, timers, PWM3, ADC, SPI, EUSART e CMPs */
  SYSTEM_Initialize();

  /* Habilita globalmente os resistores de pull-up internos da PORTB (nWPUEN = 0),
   * indispensaveis para polarizar as saidas em coletor aberto de S1 (RB0) e S2 (RB3) */
  OPTION_REGbits.nWPUEN = 0;

  /* Vincula as bases de tempo de 1 ms aos respectivos timers de hardware */
  TMR1_SetInterruptHandler(Tick1ms);              /* Base de tempo do controle + RX UART */
  TMR4_SetInterruptHandler(Movimentacao_Tick1ms); /* Sincronismo do encoder + velocidade */

  /* Inicializa os modulos de software com interrupcoes ainda desabilitadas */
  CONTROLE_Inicializar();
  HARDWARE_Inicializar();
  INTERFACE_Inicializar();

  /* Habilita interrupcoes de perifericos (TMR1, TMR4, CMP1, CMP2) e globais (GIE/IOC) */
  INTERRUPT_PeripheralInterruptEnable();
  INTERRUPT_GlobalInterruptEnable();

  /* Superloop cooperativo nao-bloqueante: cada tarefa executa um passo rapido */
  while (1)
  {
    SERIAL_ProcessarRecepcao();                 /* Interpreta comandos "$OD\r" da fila RX  */
    SENSORES_AtualizarPosicaoVelocidade();      /* Atualiza encoder, altura (mm) e vel.    */
    SENSORES_AtualizarTemperatura();            /* Converte canal AN2 do LM35 via ADC      */
    CONTROLE_AtualizarMaquinaEstados();         /* Executa passo da FSM e algoritmo SCAN   */
    SERIAL_EnviarTelemetria();                  /* Envia quadro serial a cada 300 ms       */
    MATRIZ_AtualizarDisplay();                  /* Atualiza andar, seta e fila no MAX7219  */
  }
}
/* End of File */
