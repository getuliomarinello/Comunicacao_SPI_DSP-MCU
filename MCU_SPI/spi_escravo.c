/*
 * spi_escravo.c
 * Comunicacao SPI entre DSP e MCU - Microrrede (Unioeste, Iniciacao Cientifica)
 *
 * Escravo SPI (SSI2) por interrupcao. Ver spi_escravo.h.
 *
 * O CS do DSP chega so no PD2 (SSI2Fss). O fim do pacote e achado contando
 * palavras, aproveitando o jeito que o DSP manda (spi_mestre.c):
 *
 *   - 64 palavras em 4 blocos de 16, cada bloco seguido de uma pausa do
 *     clock (~72 us entre blocos, ~270 us entre pacotes)
 *   - a 1a palavra do pacote e o SOF (0xA5xx)
 *
 * SSI2_IRQHandler (FIFO RX meio cheia, timeout de RX ou FIFO TX meio vazia):
 *   - esvazia a FIFO RX e completa a FIFO TX
 *   - fim de bloco (contagem multipla de 16):
 *       bloco 0 sem SOF          -> fora de fase: descarta e realinha
 *       64 palavras              -> pacote completo: entrega ao main.c e ja
 *                                   carrega a resposta do proximo pacote
 *   - timeout com contagem que nao e multipla de 16 -> palavra perdida:
 *     realinha
 *
 * Realinhar = reiniciar o SSI (zera as FIFOs) e recomecar a contagem. Se o
 * MCU ligar no meio de um pacote, ele descarta os blocos ate achar o SOF e
 * fica alinhado em ~1 ms.
 *
 * A FIFO do SSI tem 8 posicoes; a 2 MHz chega uma palavra a cada 8 us, entao
 * a ISR tem ~32 us de folga. A ISR tem a prioridade mais alta do MCU.
 */

#include <stdbool.h>
#include <stdint.h>
#include "ti/devices/msp432e4/driverlib/driverlib.h"
#include "ti/devices/msp432e4/inc/msp.h"
#include "spi_protocolo.h"
#include "spi_escravo.h"

#define SPI_INT_PRIORITY    0x20        // maior prioridade que o SysTick (0x80)

volatile st_SPI_Diag g_spiDiag;

static uint32_t s_ui32SysClock;
static uint16_t s_rx[SPI_PKT_WORDS];
static uint16_t s_tx[SPI_PKT_WORDS];
static volatile uint16_t s_rxIdx = 0;
static volatile uint16_t s_txIdx = 0;
static volatile uint16_t s_rxVisto = 0;     // contagem do ultimo fim de bloco tratado

// -----------------------------------------------------------------------------
static void ssi_config(void)
{
    SSIDisable(SSI2_BASE);
    SSIConfigSetExpClk(SSI2_BASE, s_ui32SysClock, SSI_FRF_MOTO_MODE_1,   // = SPI_POL0_PHA1
                       SSI_MODE_SLAVE, SPI_BITRATE_MCU, 16);
    SSIEnable(SSI2_BASE);
}

static void drain_rx(void)
{
    uint32_t v;
    while (SSIDataGetNonBlocking(SSI2_BASE, &v))
    {
        if (s_rxIdx < SPI_PKT_WORDS) s_rx[s_rxIdx] = (uint16_t)v;
        s_rxIdx++;                                      // > 64 = pacote invalido
    }
}

static void fill_tx(void)
{
    while (s_txIdx < SPI_PKT_WORDS)
    {
        if (!SSIDataPutNonBlocking(SSI2_BASE, s_tx[s_txIdx])) break;   // FIFO cheia
        s_txIdx++;
    }
    if (s_txIdx >= SPI_PKT_WORDS) SSIIntDisable(SSI2_BASE, SSI_TXFF);
    else                           SSIIntEnable(SSI2_BASE, SSI_TXFF);
}

// Prepara a resposta do proximo pacote e pre-carrega a FIFO TX
static void arm_next(void)
{
    Mcu_spiMonta(s_tx);
    s_txIdx   = 0;
    s_rxIdx   = 0;
    s_rxVisto = 0;
    fill_tx();
}

static void ssi_ints(void)
{
    SSIIntClear(SSI2_BASE, SSI_RXOR | SSI_RXTO);
    SSIIntEnable(SSI2_BASE, SSI_RXFF | SSI_RXTO | SSI_RXOR);
}

// Reinicia o SSI (zera as FIFOs) e recomeca a contagem do pacote
static void realinha(void)
{
    MAP_SysCtlPeripheralReset(SYSCTL_PERIPH_SSI2);
    while (!MAP_SysCtlPeripheralReady(SYSCTL_PERIPH_SSI2)) {}
    ssi_config();
    ssi_ints();
    arm_next();
}

// -----------------------------------------------------------------------------
void SPI_Escravo_init(uint32_t ui32SysClock)
{
    s_ui32SysClock = ui32SysClock;

    // --- SSI2 em PD0..PD3 (PD2 = Fss = CS do DSP) ---
    MAP_SysCtlPeripheralEnable(SYSCTL_PERIPH_SSI2);
    MAP_SysCtlPeripheralEnable(SYSCTL_PERIPH_GPIOD);
    while (!MAP_SysCtlPeripheralReady(SYSCTL_PERIPH_SSI2)) {}

    MAP_GPIOPinConfigure(GPIO_PD3_SSI2CLK);
    MAP_GPIOPinConfigure(GPIO_PD2_SSI2FSS);
    MAP_GPIOPinConfigure(GPIO_PD1_SSI2XDAT0);
    MAP_GPIOPinConfigure(GPIO_PD0_SSI2XDAT1);
    MAP_GPIOPinTypeSSI(GPIO_PORTD_BASE, GPIO_PIN_0 | GPIO_PIN_1 | GPIO_PIN_2 | GPIO_PIN_3);
    // Pull-up no CS: com o fio solto o SSI fica desselecionado
    MAP_GPIOPadConfigSet(GPIO_PORTD_BASE, GPIO_PIN_2, GPIO_STRENGTH_2MA, GPIO_PIN_TYPE_STD_WPU);

    ssi_config();

    // Esvazia o que tiver entrado durante a configuracao
    {
        uint32_t lixo;
        while (SSIDataGetNonBlocking(SSI2_BASE, &lixo)) {}
    }

    arm_next();
    ssi_ints();

    MAP_IntPrioritySet(INT_SSI2, SPI_INT_PRIORITY);
    MAP_IntEnable(INT_SSI2);
}

// -----------------------------------------------------------------------------
// FIFO RX meio cheia / timeout de RX / FIFO TX meio vazia / overrun
// -----------------------------------------------------------------------------
void SSI2_IRQHandler(void)
{
    uint32_t st = SSIIntStatus(SSI2_BASE, true);
    SSIIntClear(SSI2_BASE, st);

    if (st & SSI_RXOR) g_spiDiag.rx_overrun++;

    drain_rx();

    if (s_rxIdx > SPI_PKT_WORDS)
    {
        // Mais de 64 palavras sem fechar pacote: fora de fase
        g_spiDiag.pkt_partial++;
        g_spiDiag.resync++;
        realinha();
        return;
    }

    if ((s_rxIdx != 0U) && ((s_rxIdx % SPI_BLOCO_WORDS) == 0U) && (s_rxIdx != s_rxVisto))
    {
        // Fim de bloco
        s_rxVisto = s_rxIdx;

        if ((s_rxIdx == SPI_BLOCO_WORDS) && ((s_rx[0] & SPI_SOF_MASK) != SPI_SOF))
        {
            // Bloco 0 sem SOF: o MCU entrou no meio de um pacote
            g_spiDiag.blk_sem_sof++;
            realinha();
            return;
        }

        if (s_rxIdx == SPI_PKT_WORDS)
        {
            if (SSI2->SR & SSI_SR_TFE)
            {
                g_spiDiag.pkt_complete++;
                Mcu_spiRecebeu(s_rx);
                arm_next();
            }
            else
            {
                // Sobrou palavra na FIFO TX: a resposta saiu desalinhada
                g_spiDiag.pkt_partial++;
                g_spiDiag.resync++;
                realinha();
            }
            return;
        }
    }
    else if ((st & SSI_RXTO) && ((s_rxIdx % SPI_BLOCO_WORDS) != 0U))
    {
        // Clock parou no meio de um bloco: palavra perdida ou DSP resetou
        g_spiDiag.pkt_partial++;
        g_spiDiag.resync++;
        realinha();
        return;
    }

    if (s_txIdx < SPI_PKT_WORDS) fill_tx();
}
