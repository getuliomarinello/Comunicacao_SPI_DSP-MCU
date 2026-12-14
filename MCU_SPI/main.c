//*****************************************************************************
//
// main.c  -  MCU (MSP-EXP432E401Y)
// Comunicacao SPI entre DSP e MCU - Microrrede (Unioeste, Iniciacao Cientifica)
//
// O MCU e o escravo do SPI. A cada 1 ms o DSP manda um pacote de 64 palavras
// e, ao mesmo tempo, recebe a resposta do MCU:
//
//   DSP --SPI--> mensagem do DSP --------------------------> MCU (guarda)
//   DSP <--SPI-- ECO (a ultima mensagem do DSP) + mensagem do MCU
//
// O ECO permite ao DSP conferir o caminho de ida e medir o tempo de ida e
// volta. A mensagem do MCU leva mcu_valor (edite na Watch), que aparece no
// DSP em valor_do_mcu.
//
// Quem roda onde:
//   - ISR do SSI2 (SPI), prioridade 0x20 (a mais alta): troca pacotes com o
//     DSP (spi_escravo.c chama Mcu_spiRecebeu e Mcu_spiMonta).
//   - SysTick, 1 kHz, prioridade 0x80: conta o tempo (g_ms), atualiza o
//     estado e publica a mensagem do MCU.
//   - main: so pisca os LEDs.
//
// JANELA WATCH (CCS): importe zzWatch_MCU_SPI.txt
//   mcu_valor (edite), valor_do_dsp, g_mcu, g_spiDiag
//
// LEDs da placa:
//   D1 (PN1): pisca devagar (1 Hz) = DSP conversando | rapido (5 Hz) = sem DSP
//   D2 (PN0): aceso = recebendo pacotes validos do DSP
//
//*****************************************************************************

#include <stdbool.h>
#include <stdint.h>
#include <string.h>
#include "ti/devices/msp432e4/driverlib/driverlib.h"
#include "ti/devices/msp432e4/inc/msp.h"
#include "spi_protocolo.h"
#include "spi_escravo.h"

//*****************************************************************************
// Configuracao
//*****************************************************************************
#define SYSTICKHZ               1000
#define SYSTICK_INT_PRIORITY    0x80
#define DSP_TIMEOUT_MS          20U     // DSP sem pacote SPI valido ha 20 ms -> dsp_ok = 0

uint16_t Spi_crcTabela[256];        // tabela do CRC (spi_protocolo.h)

//*****************************************************************************
// Mensagem (14 palavras, mesma ordem de spi_protocolo.h)
//*****************************************************************************
typedef struct
{
    uint16_t seq;
    uint16_t flags;
    uint16_t estado;
    uint16_t aux;
    float    f[SPI_N_FLOATS];
} st_Msg;

// A mensagem tem que ocupar exatamente SPI_MSG_WORDS palavras de 16 bits
typedef char msg_confere_tamanho[(sizeof(st_Msg) == 2U * SPI_MSG_WORDS) ? 1 : -1];

//*****************************************************************************
// Estado (Watch)
//*****************************************************************************
typedef struct
{
    uint8_t  dsp_ok;                // 1 = DSP mandando pacotes SPI validos
    uint32_t spi_ok;                // pacotes SPI validos (+1000 por segundo)
    uint32_t spi_err_sof;           // pacote sem marca de inicio
    uint32_t spi_err_crc;           // pacote com CRC errado (ruido no fio)
    uint32_t dsp_msgs;              // mensagens novas do DSP (seq mudou)
    uint32_t mcu_msgs;              // mensagens publicadas pelo MCU
} st_Mcu;

volatile st_Mcu g_mcu;
volatile float  mcu_valor    = 2.5f;    // <<< EDITE NA WATCH: vai para o DSP
volatile float  valor_do_dsp = 0.0f;    // meu_valor do DSP (chegou pelo SPI)

uint32_t g_ui32SysClock;
static volatile uint32_t g_ms = 0;              // relogio em ms (SysTick)

static uint16_t s_eco[SPI_MSG_WORDS];           // ultima mensagem do DSP (vai de volta no eco)
static uint16_t s_msgMcu[SPI_MSG_WORDS];        // mensagem do MCU
static st_Msg   s_mcu;                          // mensagem do MCU, montada no SysTick
static volatile uint32_t s_dspLastMs = 0;       // ultimo pacote valido do DSP
static uint8_t  s_spiSeq = 0;

#ifdef DEBUG
void __error__(char *pcFilename, uint32_t ui32Line) { }
#endif

// Secao critica curta: desliga as interrupcoes enquanto copia dados que a
// ISR do SPI tambem usa
static inline uint32_t crit_enter(void) { uint32_t p = __get_PRIMASK(); __disable_irq(); return p; }
static inline void     crit_exit(uint32_t p) { __set_PRIMASK(p); }

//*****************************************************************************
// SPI: pacote completo recebido do DSP (ISR do SSI2)
//*****************************************************************************
void Mcu_spiRecebeu(const uint16_t *rx)
{
    uint16_t r = Spi_confere(rx);
    uint8_t k;

    if (r == 1U) { g_mcu.spi_err_sof++; return; }
    if (r == 2U) { g_mcu.spi_err_crc++; return; }

    g_mcu.spi_ok++;
    s_dspLastMs = g_ms | 1U;            // |1: o valor 0 fica reservado para "nunca"

    if (rx[SPI_W_MSG + SPI_M_SEQ] != s_eco[SPI_M_SEQ]) g_mcu.dsp_msgs++;
    for (k = 0; k < SPI_MSG_WORDS; k++) s_eco[k] = rx[SPI_W_MSG + k];
}

//*****************************************************************************
// SPI: monta a resposta do proximo pacote (ISR do SSI2)
//*****************************************************************************
void Mcu_spiMonta(uint16_t *tx)
{
    uint8_t k;

    memset(tx, 0, SPI_PKT_WORDS * sizeof(uint16_t));

    s_spiSeq++;
    tx[SPI_W_HDR]  = SPI_SOF | s_spiSeq;
    tx[SPI_W_INFO] = g_mcu.dsp_ok ? SPI_F_DSP_OK : 0U;

    for (k = 0; k < SPI_MSG_WORDS; k++)
    {
        tx[SPI_W_ECO + k] = s_eco[k];       // eco da mensagem do DSP
        tx[SPI_W_MCU + k] = s_msgMcu[k];    // mensagem do MCU
    }

    tx[SPI_W_ERR_CRC] = (uint16_t)g_mcu.spi_err_crc;
    tx[SPI_W_ERR_SOF] = (uint16_t)g_mcu.spi_err_sof;
    tx[SPI_W_PKT_OK]  = (uint16_t)g_mcu.spi_ok;
    Spi_fecha(tx);                      // CRC na palavra 63
}

//*****************************************************************************
// SysTick 1 kHz: relogio, estado do DSP e mensagem do MCU
//*****************************************************************************
void SysTick_Handler(void)
{
    uint16_t eco[SPI_MSG_WORDS];
    uint32_t pm, now;
    float    f;

    now = ++g_ms;

    // DSP ativo = pacote SPI valido nos ultimos 20 ms.
    // A conta e COM SINAL (int32_t): a ISR do SPI tem prioridade maior e pode
    // gravar s_dspLastMs = now + 1 (por causa do |1) depois de "now" ter sido
    // lido. Sem sinal, now - (now + 1) daria ~4 bilhoes e dsp_ok cairia a 0.
    g_mcu.dsp_ok = (s_dspLastMs != 0U &&
                    (int32_t)(now - s_dspLastMs) < (int32_t)DSP_TIMEOUT_MS) ? 1U : 0U;

    // Publica a mensagem do MCU (seq novo a cada 1 ms)
    s_mcu.seq++;
    s_mcu.f[0] = mcu_valor;

    pm = crit_enter();                  // a ISR do SPI le s_msgMcu e grava s_eco
    memcpy(s_msgMcu, &s_mcu, sizeof(s_msgMcu));
    memcpy(eco, s_eco, sizeof(eco));
    crit_exit(pm);
    g_mcu.mcu_msgs++;

    // O numero que o DSP mandou (f[0] da mensagem do DSP)
    memcpy(&f, &eco[SPI_M_F0], sizeof(f));
    valor_do_dsp = f;
}

//*****************************************************************************
// main
//*****************************************************************************
int main(void)
{
    uint32_t t_led = 0;

    memset((void *)&g_mcu, 0, sizeof(g_mcu));
    memset(&s_mcu, 0, sizeof(s_mcu));
    Spi_crcInit();

    // Relogio: cristal de 25 MHz e PLL a 120 MHz
    SysCtlMOSCConfigSet(SYSCTL_MOSC_HIGHFREQ);
    g_ui32SysClock = MAP_SysCtlClockFreqSet((SYSCTL_XTAL_25MHZ | SYSCTL_OSC_MAIN |
                                             SYSCTL_USE_PLL | SYSCTL_CFG_VCO_480), 120000000);

    // LEDs D1 (PN1) e D2 (PN0)
    MAP_SysCtlPeripheralEnable(SYSCTL_PERIPH_GPION);
    while (!MAP_SysCtlPeripheralReady(SYSCTL_PERIPH_GPION)) {}
    MAP_GPIOPinTypeGPIOOutput(GPIO_PORTN_BASE, GPIO_PIN_0 | GPIO_PIN_1);
    MAP_GPIOPinWrite(GPIO_PORTN_BASE, GPIO_PIN_0 | GPIO_PIN_1, 0);

    MAP_IntPrioritySet(FAULT_SYSTICK, SYSTICK_INT_PRIORITY);

    SPI_Escravo_init(g_ui32SysClock);   // SSI2 escravo em PD0..PD3

    MAP_SysTickPeriodSet(g_ui32SysClock / SYSTICKHZ);
    MAP_SysTickEnable();
    MAP_SysTickIntEnable();
    MAP_IntMasterEnable();

    // Laco principal: so LEDs. Todo o trabalho e feito nas interrupcoes.
    while (1)
    {
        uint32_t now = g_ms;
        uint32_t meio_periodo = g_mcu.dsp_ok ? 500U : 100U;

        // D1: 1 Hz com DSP, 5 Hz sem DSP
        if ((now - t_led) >= meio_periodo)
        {
            t_led = now;
            MAP_GPIOPinWrite(GPIO_PORTN_BASE, GPIO_PIN_1,
                             MAP_GPIOPinRead(GPIO_PORTN_BASE, GPIO_PIN_1) ^ GPIO_PIN_1);
        }
        // D2: aceso com DSP
        MAP_GPIOPinWrite(GPIO_PORTN_BASE, GPIO_PIN_0, g_mcu.dsp_ok ? GPIO_PIN_0 : 0);
    }
}
