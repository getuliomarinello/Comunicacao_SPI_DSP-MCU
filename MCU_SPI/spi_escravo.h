/*
 * spi_escravo.h
 * Comunicacao SPI entre DSP e MCU - Microrrede (Unioeste, Iniciacao Cientifica)
 *
 * SSI2 do MSP432E401Y como escravo SPI do DSP, por interrupcao (sem RTOS,
 * sem driver TI-RTOS), pacotes fixos de 64 palavras de 16 bits (spi_protocolo.h).
 *
 *   PD3 SSI2Clk    <- DSP GPIO65 (SPICLKB)
 *   PD0 SSI2XDAT1  <- DSP GPIO63 (SPISIMOB)   (RX do escravo)
 *   PD1 SSI2XDAT0  -> DSP GPIO64 (SPISOMIB)   (TX do escravo)
 *   PD2 SSI2Fss    <- DSP GPIO66 (CS)
 *   GND            -- DSP GND
 *
 * Sem jumper: o fim do pacote e achado contando as palavras (ver spi_escravo.c).
 */

#ifndef SPI_ESCRAVO_H_
#define SPI_ESCRAVO_H_

#include <stdint.h>
#include <stdbool.h>

#define SPI_BITRATE_MCU     2000000UL   // 2 MHz, igual ao SPI_BITRATE do DSP

// Chamadas pelo modulo SPI (dentro da ISR do SSI2, prioridade alta).
// Implementadas em main.c.
extern void Mcu_spiRecebeu(const uint16_t *rx);         // pacote completo do DSP
extern void Mcu_spiMonta(uint16_t *tx);                 // proximo pacote para o DSP

typedef struct
{
    uint32_t pkt_complete;      // pacotes com exatamente 64 palavras
    uint32_t pkt_partial;       // pacote que nao fechou certo (palavra perdida, DSP resetou)
    uint32_t rx_overrun;        // FIFO RX estourou (ISR atrasada)
    uint32_t resync;            // reinicializacoes do SSI por pkt_partial
    uint32_t blk_sem_sof;       // blocos descartados ate achar o inicio do pacote
                                // (alguns ao ligar sao normais)
} st_SPI_Diag;

extern volatile st_SPI_Diag g_spiDiag;

void SPI_Escravo_init(uint32_t ui32SysClock);

#endif /* SPI_ESCRAVO_H_ */
