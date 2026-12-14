/*
 * main.c  -  DSP (LAUNCHXL-F28379D)
 * Comunicacao SPI entre DSP e MCU - Microrrede (Unioeste, Iniciacao Cientifica)
 *
 *   DSP --SPI-B (pacote de 64 palavras a cada 1 ms)--> MCU
 *   DSP <--SPI-B (eco + mensagem do MCU)-------------- MCU
 *
 * O QUE O DSP FAZ (a cada 1 ms):
 *
 *   1) MANDA um numero ao MCU:        meu_valor  (edite na Watch)
 *      O MCU devolve no eco:          meu_valor_voltou
 *      (se meu_valor_voltou == meu_valor, o caminho DSP -> MCU -> DSP esta ok)
 *
 *   2) RECEBE o numero do MCU:        valor_do_mcu  (mcu_valor, editavel
 *      na Watch do MCU)
 *
 *   3) MEDE O TEMPO DE IDA E VOLTA DSP -> MCU -> DSP ("ping"):
 *      - o DSP manda um numero de ping (campo aux) e anota a hora;
 *      - o MCU devolve a mensagem inteira no eco;
 *      - quando o ping volta, tempo_ida_volta_ms = agora - hora do envio.
 *      Um ping por vez, a cada PING_PERIODO_MS. Sem resposta em
 *      PING_TIMEOUT_MS -> conta como perdido e manda outro.
 *
 * Campos da mensagem do DSP (spi_protocolo.h):
 *   f[0] = meu_valor          aux = numero do ping
 *
 * LEDs da LAUNCHXL (acendem com 0):
 *   LED azul  (GPIO31, LD10): pisca (~2 Hz) enquanto chegam ecos novos do MCU
 *   LED vermelho (GPIO34, LD9): aceso = sem conversa com o MCU (SPI)
 *
 * JANELA WATCH: importe zzWatch_DSP_SPI.txt
 */

#include "driverlib.h"
#include "device.h"
#include "spi_mestre.h"

#define LED_AZUL        31U         // GPIO31 = LD10 (acende com 0)
#define LED_VERMELHO    34U         // GPIO34 = LD9  (acende com 0)
#define MSGS_POR_PISCADA 250U       // troca o LED a cada 250 ecos (~2 Hz a 1 kHz)

#define PING_PERIODO_MS 10U         // manda um ping novo a cada 10 ms (se o anterior voltou)
#define PING_TIMEOUT_MS 100U        // ping sem resposta em 100 ms = perdido
#define TICK_MS         (1000.0f / SPI_SERVICE_HZ)      // isr_comm a cada 0,2 ms

// -----------------------------------------------------------------------------
// Variaveis para a Watch
// -----------------------------------------------------------------------------
// Valores
volatile float    meu_valor        = 1.5f;  // <<< EDITE NA WATCH: vai para o MCU
volatile float    meu_valor_voltou = 0.0f;  // meu_valor que foi ao MCU e voltou (eco)
volatile float    valor_do_mcu     = 0.0f;  // o mcu_valor do MCU
volatile uint16_t mcu_ok           = 0U;    // 1 = MCU publicando (seq novo ha menos de 10 ms)
volatile uint32_t ecos_novos       = 0U;    // ecos novos recebidos

// Tempo de ida e volta (ping)
volatile float    tempo_ida_volta_ms = 0.0f;    // ultimo ping
volatile float    tempo_min_ms       = 0.0f;
volatile float    tempo_max_ms       = 0.0f;
volatile float    tempo_medio_ms     = 0.0f;
volatile uint32_t pings_enviados     = 0U;
volatile uint32_t pings_respondidos  = 0U;
volatile uint32_t pings_perdidos     = 0U;
volatile uint16_t zerar_tempos       = 0U;      // <<< escreva 1 na Watch para zerar min/max/media

// Internas do ping
static uint32_t tick          = 0U;     // conta chamadas da isr_comm (1 tick = 0,2 ms)
static uint16_t ping_numero   = 0U;     // numero do ping que esta no ar
static uint16_t ping_no_ar    = 0U;     // 1 = esperando a resposta
static uint32_t ping_tick     = 0U;     // tick em que o ping foi mandado
static float    soma_ms       = 0.0f;   // para a media

__interrupt void isr_comm(void);

// -----------------------------------------------------------------------------
// Ping: chegou a resposta?  (chamada 1 vez por ms, depois de receber o eco)
// -----------------------------------------------------------------------------
static void ping_confere_resposta(const st_Spi_Msg *eco)
{
    float t;

    if (!ping_no_ar || eco->aux != ping_numero) return;    // ainda nao voltou

    t = (float)(tick - ping_tick) * TICK_MS;
    ping_no_ar = 0U;
    pings_respondidos++;
    tempo_ida_volta_ms = t;

    if (pings_respondidos == 1U || t < tempo_min_ms) tempo_min_ms = t;
    if (pings_respondidos == 1U || t > tempo_max_ms) tempo_max_ms = t;
    soma_ms += t;
    tempo_medio_ms = soma_ms / (float)pings_respondidos;
}

// Ping: hora de mandar outro?  (chamada 1 vez por ms, antes de publicar)
static void ping_manda_se_preciso(void)
{
    uint32_t idade_ms = (uint32_t)((float)(tick - ping_tick) * TICK_MS);

    if (zerar_tempos)
    {
        zerar_tempos = 0U;
        pings_enviados = pings_respondidos = pings_perdidos = 0U;
        soma_ms = 0.0f;
        tempo_min_ms = tempo_max_ms = tempo_medio_ms = 0.0f;
    }

    if (ping_no_ar && idade_ms >= PING_TIMEOUT_MS)
    {
        ping_no_ar = 0U;                        // desiste: ping perdido
        pings_perdidos++;
    }

    if (!ping_no_ar && idade_ms >= PING_PERIODO_MS)
    {
        ping_numero++;
        if (ping_numero == 0U) ping_numero = 1U;    // 0 = "nenhum ping"
        ping_tick  = tick;
        ping_no_ar = 1U;
        pings_enviados++;
    }
}

// -----------------------------------------------------------------------------
// Interrupcao da comunicacao: Timer1 a 5 kHz (a cada 200 us)
// -----------------------------------------------------------------------------
__interrupt void isr_comm(void)
{
    const st_Spi_Msg *m;

    tick++;

    if (Spi_service())                  // cuida do SPI; da "true" 1 vez por ms
    {
        // 1) RECEBE o eco: o que o MCU recebeu do DSP e devolveu
        m = Spi_recebeEco();
        if (m != 0)
        {
            meu_valor_voltou = m->f[0];
            ping_confere_resposta(m);       // o ping voltou?
            ecos_novos++;
        }

        // 2) RECEBE a mensagem do MCU
        m = Spi_recebeMcu();
        if (m != 0) valor_do_mcu = m->f[0];
        mcu_ok = Spi_mcu.ok;

        // 3) MANDA: o que vai para o MCU no proximo pacote
        ping_manda_se_preciso();
        Spi_tx.f[0] = meu_valor;
        Spi_tx.aux  = ping_numero;
        Spi_publica();
    }
    // Timer1 usa a INT13 (fora do PIE): nao precisa de Interrupt_clearACKGroup
}

// -----------------------------------------------------------------------------
void main(void)
{
    uint32_t ultima_piscada = 0U;

    Device_init();                      // relogio de 200 MHz, desliga o watchdog
    Device_initGPIO();
    Interrupt_initModule();
    Interrupt_initVectorTable();

    // LEDs (comecam apagados)
    GPIO_setPinConfig(GPIO_31_GPIO31);
    GPIO_setDirectionMode(LED_AZUL, GPIO_DIR_MODE_OUT);
    GPIO_writePin(LED_AZUL, 1);
    GPIO_setPinConfig(GPIO_34_GPIO34);
    GPIO_setDirectionMode(LED_VERMELHO, GPIO_DIR_MODE_OUT);
    GPIO_writePin(LED_VERMELHO, 1);

    Spi_init();                         // SPI-B em GPIO63..66

    // Timer1 a 5 kHz -> isr_comm
    Interrupt_register(INT_TIMER1, &isr_comm);
    CPUTimer_setPeriod(CPUTIMER1_BASE, DEVICE_SYSCLK_FREQ / SPI_SERVICE_HZ);
    CPUTimer_setPreScaler(CPUTIMER1_BASE, 0);
    CPUTimer_stopTimer(CPUTIMER1_BASE);
    CPUTimer_reloadTimerCounter(CPUTIMER1_BASE);
    CPUTimer_setEmulationMode(CPUTIMER1_BASE, CPUTIMER_EMULATIONMODE_STOPAFTERNEXTDECREMENT);
    CPUTimer_enableInterrupt(CPUTIMER1_BASE);
    CPUTimer_startTimer(CPUTIMER1_BASE);
    Interrupt_enable(INT_TIMER1);

    EINT;                               // liga as interrupcoes
    ERTM;                               // deixa a Watch atualizar em tempo real

    // Laco principal: so os LEDs. A comunicacao roda toda na isr_comm.
    while (1)
    {
        if ((ecos_novos - ultima_piscada) >= MSGS_POR_PISCADA)
        {
            ultima_piscada = ecos_novos;
            GPIO_togglePin(LED_AZUL);
        }
        GPIO_writePin(LED_VERMELHO, Spi_diag.link_mcu ? 1 : 0);
    }
}
