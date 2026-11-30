/********************************************************************************************************
*   Filipe Ihancis Teixeira (filipeihancist@gmail.com)
*   @brief Header do Monitor/Gestor/Distribuidor de Energia
*   @warning espressif32 >= 6.x (mcpwm_prelude) e Arduino-ESP32 Core 3.x
*   COLTEC-UFMG - Laboratório de Informática, Telecomunicações e Eletrônica (204)
********************************************************************************************************/

#pragma once
#include <Arduino.h>
#include "driver/gpio.h"
#include "driver/rtc_io.h"
#include "driver/mcpwm_prelude.h"
#include "esp_sleep.h"

#define TIMEOUT_COUNTER_ACK     60000UL     // Timeout de ~1 minuto (ms)
#define SHUTDOWN_DELAY_MS       5000UL      // Atraso de 5s após validar ACK/NACK (ms)
#define PULSE_IDLE_WINDOW_MS    900UL       // 3x o período de 300 ms (evita cortar NACK no meio)
#define MIN_PULSE_LOW_US        80000UL     // Largura mínima em LOW p/ validar pulso (80 ms p/ pulso de 150 ms)
#define PULSE_DEBOUNCE_US       100000UL    // Espaçamento mínimo entre dois pulsos válidos (100 ms)
#define LORA_ACK                3           // Qtd de pulsos p ACK
#define LORA_NACK               5           // Qtd de pulsos NACK
#define NUM_CHANNELS            2           // Numero de canais


class MGE
{
public:

    // Canais (CH1 e CH2)
    enum class Channel : uint8_t { CH1 = 0, CH2 = 1 };

    // Estado dos canais:
    enum class State : uint8_t {
        IDLE,                       // IDLE: ocioso
        MONITORING_ACK,             // Monitorando ACK (verificação de pulsos ACK)
        WAIT_SHUTDOWN               // Aguardando Shutdown do canal
    };

    /**
     * @param ch1Pin        GPIO de acionamento do canal 1 (CH1)
     * @param ch2Pin        GPIO de acionamento do canal 2 (CH2)
     * @param ack1Pin       GPIO de leitura ACK do canal 1 (CH1)
     * @param ack2Pin       GPIO de leitura ACK do canal 2 (CH2)
     * @param activeHigh    true se o canal liga com nível HIGH, false se liga com LOW
     */
    MGE(gpio_num_t ch1Pin, gpio_num_t ch2Pin,
                  gpio_num_t ack1Pin, gpio_num_t ack2Pin,
                  bool activeHigh = true);
    
    // Destrutor da classe (caso necessario apenas)
    ~MGE();

    // Inicializa GPIOs (liberando travas de Deep Sleep) e configura MCPWM Cap.
    bool begin();

    // Liga o canal especificado e inicia a contagem paralela de pulsos ACK
    void activateChannel(Channel ch);

    // Desliga imediatamente o canal e encerra a contagem
    void deactivateChannel(Channel ch);

    // processamento de timeouts e validações (geralmente no loop princiapl)
    void update();

    // Retorna estado atual de um canal ou se algum canal ainda está em operação
    State getChannelState(Channel ch) const;
    uint32_t getPulseCount(Channel ch);
    bool isAnyChannelBusy() const;

    // Prepara para deep sleep travando os pinos de saída em estado (hold etc)
    void deepSleep(bool keepOutputsState = false);

private:

    struct ChannelCtx
    {
        gpio_num_t ctrlPin;     // pino de controle
        gpio_num_t ackPin;      // pino de ack (protocolo telegrafo)
        const char* name;       // nome de referencia

        // captura MCPWN
        mcpwm_cap_channel_handle_t capHandle = nullptr;
        bool capEnabled = false;

        // estado do canal (flags de estado)
        State state = State::IDLE;
        bool outputOn = false;

        // variáveis de tempo (captura de acks ou naks, etc)
        unsigned long stateStartMs = 0;
        unsigned long lastPulseMs = 0;
        uint32_t lastSeenPulses = 0;

        // variaveis para contagem dos pulsos e flags
        volatile uint32_t pulseCount = 0;
        volatile uint32_t lastCapTicks = 0;
        volatile uint32_t fallCapTicks = 0;
        volatile bool inLowPulse = false;
        volatile bool countingActive = false;

        uint32_t debounceTicks = 0;
        uint32_t minPulseLowTicks = 0;
        int lastPrintedLevel = -1;
        bool idleLogged = false;
        portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;
    };

    // há um contexto de canal para cada canal da placa (CH1 e CH2)
    ChannelCtx _channels[2];

    bool _activeHigh;
    mcpwm_cap_timer_handle_t _capTimer = nullptr;
    bool _initialized = false;

    void writeOutput(ChannelCtx& ctx, bool turnOn);
    void startCapture(ChannelCtx& ctx);
    void stopCapture(ChannelCtx& ctx);
    bool evaluatePulses(ChannelCtx& ctx, uint32_t nPulses, unsigned long now);

    static bool IRAM_ATTR onCaptureCallback(
        mcpwm_cap_channel_handle_t capChan,
        const mcpwm_capture_event_data_t* edata,
        void* userCtx
    );
};