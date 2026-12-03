/**
  Generated Main Source File

  Company:
    Microchip Technology Inc.

  File Name:
    main.c

  Summary:
    This is the main file generated using PIC10 / PIC12 / PIC16 / PIC18 MCUs

  Description:
    This header file provides implementations for driver APIs for all modules selected in the GUI.
    Generation Information :
        Product Revision  :  PIC10 / PIC12 / PIC16 / PIC18 MCUs - 1.81.8
        Device            :  PIC16F1827
        Driver Version    :  2.00
*/

/*
    (c) 2018 Microchip Technology Inc. and its subsidiaries. 
    
    Subject to your compliance with these terms, you may use Microchip software and any 
    derivatives exclusively with Microchip products. It is your responsibility to comply with third party 
    license terms applicable to your use of third party software (including open source software) that 
    may accompany Microchip software.
    
    THIS SOFTWARE IS SUPPLIED BY MICROCHIP "AS IS". NO WARRANTIES, WHETHER 
    EXPRESS, IMPLIED OR STATUTORY, APPLY TO THIS SOFTWARE, INCLUDING ANY 
    IMPLIED WARRANTIES OF NON-INFRINGEMENT, MERCHANTABILITY, AND FITNESS 
    FOR A PARTICULAR PURPOSE.
    
    IN NO EVENT WILL MICROCHIP BE LIABLE FOR ANY INDIRECT, SPECIAL, PUNITIVE, 
    INCIDENTAL OR CONSEQUENTIAL LOSS, DAMAGE, COST OR EXPENSE OF ANY KIND 
    WHATSOEVER RELATED TO THE SOFTWARE, HOWEVER CAUSED, EVEN IF MICROCHIP 
    HAS BEEN ADVISED OF THE POSSIBILITY OR THE DAMAGES ARE FORESEEABLE. TO 
    THE FULLEST EXTENT ALLOWED BY LAW, MICROCHIP'S TOTAL LIABILITY ON ALL 
    CLAIMS IN ANY WAY RELATED TO THIS SOFTWARE WILL NOT EXCEED THE AMOUNT 
    OF FEES, IF ANY, THAT YOU HAVE PAID DIRECTLY TO MICROCHIP FOR THIS 
    SOFTWARE.
*/

#include "mcc_generated_files/mcc.h"
#include "projeto_config.h"
#include "controle.h"
#include "movimentacao.h"
#include "comunicacao_interface.h"

// Variáveis globais do contrato (projeto_config.h)
volatile DadosElevador_t g_elevador = {
    .estadoAtual = ESTADO_PARADO,
    .direcaoAtual = 0U,
    .ultimoAndar = 0U,
    .andarDestinoAtual = 0U,
    .mascaraParadas = 0U,
    .pulsosEncoder = 0U,
    .posicaoMm = 0U,
    .velocidadeDeciMmS = 0U,
    .temperaturaDeciC = 0U
};

Solicitacao_t g_filaSolicitacoes[MAX_SOLICITACOES];

volatile bool g_flagTelemetria300ms = false;
volatile uint16_t g_contadorEsperaMs = 0U;
volatile bool g_eventoSensorAndar = false;

// Interrupção de 1 ms do TMR1: base de tempo da parte B e leitura da serial
static void Tick1ms(void)
{
    CONTROLE_Tick1ms();
    SERIAL_Tick1ms();
}

/*
                         Main application
 */
void main(void)
{
    // initialize the device
    SYSTEM_Initialize();
    OPTION_REGbits.nWPUEN = 0;                      // liga os pull-ups internos (S1 e S2 não têm resistor na placa)

    TMR1_SetInterruptHandler(Tick1ms);              // base de tempo e serial (1 ms)
    TMR4_SetInterruptHandler(Movimentacao_Tick1ms); // encoder e velocidade da parte A (1 ms)

    CONTROLE_Inicializar();
    HARDWARE_Inicializar();
    INTERFACE_Inicializar();

    INTERRUPT_PeripheralInterruptEnable();          // TMR1, TMR4 e comparadores são periféricos
    INTERRUPT_GlobalInterruptEnable();

    while (1)
    {
        SERIAL_ProcessarRecepcao();                 // pedidos $OD
        SENSORES_AtualizarPosicaoVelocidade();
        SENSORES_AtualizarTemperatura();
        CONTROLE_AtualizarMaquinaEstados();
        SERIAL_EnviarTelemetria();                  // só envia quando o TMR1 avisa (300 ms)
        MATRIZ_AtualizarDisplay();
    }
}
/**
 End of File
*/
