/********************************************************************************************************
*   Filipe Ihancis Teixeira (filipeihancist@gmail.com)
*   @brief Código (.cpp) do Monitor/Gestor/Distribuidor de Energia
*   @warning Arduino-ESP32 Core 3.x
*   COLTEC-UFMG - Laboratório de Informática, Telecomunicações e Eletrônica (204)
********************************************************************************************************/


#include "MGE.h"


MGE::MGE(gpio_num_t ch1Pin, gpio_num_t ch2Pin, gpio_num_t ack1Pin, gpio_num_t ack2Pin, bool activeHigh) : _activeHigh(activeHigh)
{
    // configuração do CH1
    _channels[0].ctrlPin = ch1Pin;
    _channels[0].ackPin  = ack1Pin;
    _channels[0].name    = "CH1";

    // Configuracao do CH2
    _channels[1].ctrlPin = ch2Pin;
    _channels[1].ackPin  = ack2Pin;
    _channels[1].name    = "CH2";
}

MGE::~MGE()
{
    // destrutor da classe, finaliza as capturas etc
    if (!_initialized) return;

    for (auto& ctx : _channels) {
        stopCapture(ctx);
        if (ctx.capHandle) {
            mcpwm_del_capture_channel(ctx.capHandle);
            ctx.capHandle = nullptr;
        }
    }
    if (_capTimer) {
        mcpwm_capture_timer_stop(_capTimer);
        mcpwm_capture_timer_disable(_capTimer);
        mcpwm_del_capture_timer(_capTimer);
        _capTimer = nullptr;
    }
}

bool MGE::begin()
{
    gpio_deep_sleep_hold_dis();

    for (auto& ctx : _channels)
    {
        gpio_hold_dis(ctx.ctrlPin);

        if (rtc_gpio_is_valid_gpio(ctx.ctrlPin)) rtc_gpio_deinit(ctx.ctrlPin);
        if (rtc_gpio_is_valid_gpio(ctx.ackPin))  rtc_gpio_deinit(ctx.ackPin);

        gpio_set_level(ctx.ctrlPin, _activeHigh ? 0 : 1);

        gpio_config_t outConf = {};
        outConf.pin_bit_mask = (1ULL << ctx.ctrlPin);
        outConf.mode         = GPIO_MODE_OUTPUT;
        outConf.pull_up_en   = GPIO_PULLUP_DISABLE;
        outConf.pull_down_en = GPIO_PULLDOWN_DISABLE;
        outConf.intr_type    = GPIO_INTR_DISABLE;

        if (gpio_config(&outConf) != ESP_OK) return false;

        ctx.outputOn = false;
        ctx.state    = State::IDLE;
    }

    mcpwm_capture_timer_config_t capTimerConf = {};
    capTimerConf.clk_src  = MCPWM_CAPTURE_CLK_SRC_DEFAULT;
    capTimerConf.group_id = 0;

    if (mcpwm_new_capture_timer(&capTimerConf, &_capTimer) != ESP_OK) {
        Serial.println("[MGE] Erro ao criar MCPWM Capture Timer");
        return false;
    }

    uint32_t resHz = 0;
    mcpwm_capture_timer_get_resolution(_capTimer, &resHz);
    uint32_t debounceTicks    = static_cast<uint32_t>((static_cast<uint64_t>(resHz) * PULSE_DEBOUNCE_US) / 1000000ULL);
    uint32_t minPulseLowTicks = static_cast<uint32_t>((static_cast<uint64_t>(resHz) * MIN_PULSE_LOW_US) / 1000000ULL);

    for (auto& ctx : _channels)
    {
        ctx.debounceTicks    = debounceTicks;
        ctx.minPulseLowTicks = minPulseLowTicks;

        mcpwm_capture_channel_config_t capChConf = {};
        capChConf.gpio_num       = ctx.ackPin;
        capChConf.prescale       = 1;
        capChConf.flags.neg_edge = true;   // Início do pulso (1 -> 0)
        capChConf.flags.pos_edge = true;   // Fim do pulso (0 -> 1) p/ validar largura

        if (mcpwm_new_capture_channel(_capTimer, &capChConf, &ctx.capHandle) != ESP_OK) {
            Serial.printf("[MGE] ERRO ao criar canal mcpwm para %s\n", ctx.name);
            return false;
        }

        if (gpio_set_pull_mode(ctx.ackPin, GPIO_PULLUP_ONLY) != ESP_OK) {
            Serial.printf("[MGE] Erro ao configurar pull-up em %s\n", ctx.name);
            return false;
        }

        mcpwm_capture_event_callbacks_t cbs = {};
        cbs.on_cap = &MGE::onCaptureCallback;

        if (mcpwm_capture_channel_register_event_callbacks(ctx.capHandle, &cbs, &ctx) != ESP_OK) {
            Serial.printf("[MGE] Erro ao registrar callback-ISR para %s\n", ctx.name);
            return false;
        }
    }

    if (mcpwm_capture_timer_enable(_capTimer) != ESP_OK ||
        mcpwm_capture_timer_start(_capTimer) != ESP_OK) {
        Serial.println("[MGE] Erro ao iniciar MCPWM Capture Timer");
        return false;
    }

    _initialized = true;
    return true;
}

bool IRAM_ATTR MGE::onCaptureCallback( mcpwm_cap_channel_handle_t capChan, const mcpwm_capture_event_data_t* edata, void* userCtx)
{
    (void)capChan;
    auto* ctx = static_cast<ChannelCtx*>(userCtx);

    portENTER_CRITICAL_ISR(&ctx->mux);
    if (ctx->countingActive)
    {
        uint32_t nowTicks = edata->cap_value;

        if (edata->cap_edge == MCPWM_CAP_EDGE_NEG)
        {
            // Borda de descida (1 -> 0): inicia medição do tempo em LOW
            ctx->fallCapTicks = nowTicks;
            ctx->inLowPulse   = true;
        }
        else if (edata->cap_edge == MCPWM_CAP_EDGE_POS && ctx->inLowPulse)
        {
            // Borda de subida (0 -> 1): valida se permaneceu em LOW por >= MIN_PULSE_LOW_US
            uint32_t lowTicks = static_cast<uint32_t>(nowTicks - ctx->fallCapTicks);
            ctx->inLowPulse   = false;

            if (lowTicks >= ctx->minPulseLowTicks)
            {
                if (ctx->pulseCount == 0 ||
                    static_cast<uint32_t>(nowTicks - ctx->lastCapTicks) >= ctx->debounceTicks)
                {
                    ctx->lastCapTicks = nowTicks;
                    ctx->pulseCount   = ctx->pulseCount + 1;
                }
            }
        }
    }
    portEXIT_CRITICAL_ISR(&ctx->mux);
    return false;
}

void MGE::writeOutput(ChannelCtx& ctx, bool turnOn) {
    int level = turnOn ? (_activeHigh ? 1 : 0) : (_activeHigh ? 0 : 1);
    gpio_set_level(ctx.ctrlPin, level);
    ctx.outputOn = turnOn;
}

void MGE::startCapture(ChannelCtx& ctx)
{
    portENTER_CRITICAL(&ctx.mux);
    ctx.pulseCount     = 0;
    ctx.lastCapTicks   = 0;
    ctx.fallCapTicks   = 0;
    ctx.inLowPulse     = false;
    ctx.countingActive = true;
    portEXIT_CRITICAL(&ctx.mux);

    ctx.lastSeenPulses   = 0;
    ctx.lastPulseMs      = 0;
    ctx.lastPrintedLevel = -1;
    ctx.idleLogged       = false;

    if (!ctx.capEnabled && ctx.capHandle) {
        esp_err_t err = mcpwm_capture_channel_enable(ctx.capHandle);
        if (err != ESP_OK) {
            Serial.printf("[%s] ERRO mcpwm_capture_channel_enable: %s\n", ctx.name, esp_err_to_name(err));
        } else {
            ctx.capEnabled = true;
        }
    }
}

void MGE::stopCapture(ChannelCtx& ctx)
{
    // finaliza as capturas mcpwm
    portENTER_CRITICAL(&ctx.mux);
    ctx.countingActive = false;
    portEXIT_CRITICAL(&ctx.mux);

    if (ctx.capEnabled && ctx.capHandle) {
        mcpwm_capture_channel_disable(ctx.capHandle);
        ctx.capEnabled = false;
    }
}

void MGE::activateChannel(Channel ch)
{
    if (!_initialized) return;

    ChannelCtx& ctx = _channels[static_cast<uint8_t>(ch)];
    gpio_hold_dis(ctx.ctrlPin);

    startCapture(ctx);
    writeOutput(ctx, true);

    Serial.printf("[%s] Canal ATIVADO. Nivel inicial de ACK (GPIO %d): %d\n", ctx.name, (int)ctx.ackPin, gpio_get_level(ctx.ackPin));

    ctx.state        = State::MONITORING_ACK;
    ctx.stateStartMs = millis();

    Serial.printf("[%s] Canal ATIVADO. Aguardando pulsos ACK.\n", ctx.name);
}

void MGE::deactivateChannel(Channel ch)
{
    if (!_initialized) return;

    ChannelCtx& ctx = _channels[static_cast<uint8_t>(ch)];
    stopCapture(ctx);
    writeOutput(ctx, false);
    ctx.state = State::IDLE;

    Serial.printf("[%s] Canal DESLIGADO.\n", ctx.name);
}

bool MGE::evaluatePulses(ChannelCtx& ctx, uint32_t nPulses, unsigned long now)
{
    // Avalia se é um ACK
    if (nPulses == LORA_ACK) {
        Serial.printf("[%s] (%lu pulsos) ACK RECEBIDO (Tx com sucesso no Canal)\n", ctx.name, (unsigned long)nPulses);
        stopCapture(ctx);
        ctx.state        = State::WAIT_SHUTDOWN;
        ctx.stateStartMs = now;
        return true;
    }
    // Avalia se é um NACK
    if (nPulses == LORA_NACK) {
        Serial.printf("[%s] (%lu pulsos) NACK RECEBIDO (Tx falhou no Canal)\n", ctx.name, (unsigned long)nPulses);
        stopCapture(ctx);
        ctx.state        = State::WAIT_SHUTDOWN;
        ctx.stateStartMs = now;
        return true;
    }

    return false;
}

void MGE::update()
{
    if (!_initialized) return;
    unsigned long now = millis();

    for (uint8_t i = 0; i < NUM_CHANNELS; ++i)
    {
        ChannelCtx& ctx = _channels[i];
        Channel ch = static_cast<Channel>(i);

        if (ctx.state == State::MONITORING_ACK)
        {
            uint32_t nPulses = getPulseCount(ch);

            int curLevel = gpio_get_level(ctx.ackPin);
            if (curLevel != ctx.lastPrintedLevel) {
                ctx.lastPrintedLevel = curLevel;
                Serial.printf("[%s] Nivel fisico GPIO %d mudou para: %d\n", ctx.name, (int)ctx.ackPin, curLevel);
            }

            if (nPulses != ctx.lastSeenPulses) {
                ctx.lastSeenPulses = nPulses;
                ctx.lastPulseMs    = now;
                ctx.idleLogged     = false;
                Serial.printf("[%s] Pulso recebido! Contagem parcial: %lu\n", ctx.name, (unsigned long)nPulses);
            }

            if (nPulses > 0 && (now - ctx.lastPulseMs >= PULSE_IDLE_WINDOW_MS)) {
                if (evaluatePulses(ctx, nPulses, now)) {
                    continue;
                }
                if (!ctx.idleLogged) {
                    ctx.idleLogged = true;
                    Serial.printf("[%s] Rajada fechou com %lu pulsos (esperado ACK=%d ou NACK=%d). Aguardando timeout...\n",
                                  ctx.name, (unsigned long)nPulses, LORA_ACK, LORA_NACK);
                }
            }

            if (now - ctx.stateStartMs >= TIMEOUT_COUNTER_ACK) {
                if (!evaluatePulses(ctx, nPulses, now)) {
                    Serial.printf("[%s] (%lu pulsos) -> N.D.A\n", ctx.name, (unsigned long)nPulses);
                    deactivateChannel(ch);
                }
            }
        }
        else if (ctx.state == State::WAIT_SHUTDOWN)
        {
            // Aguarda 5 segundos após ACK ou NACK antes de cortar a energia
            if (now - ctx.stateStartMs >= SHUTDOWN_DELAY_MS) {
                deactivateChannel(ch);
            }
        }
    }
}

MGE::State MGE::getChannelState(Channel ch) const {
    // obtem estado atual do canal especificado
    return _channels[static_cast<uint8_t>(ch)].state;
}

uint32_t MGE::getPulseCount(Channel ch)
{
    // obtem contagem do canal pelo ctx
    ChannelCtx& ctx = _channels[static_cast<uint8_t>(ch)];
    portENTER_CRITICAL(&ctx.mux);
    uint32_t count = ctx.pulseCount;
    portEXIT_CRITICAL(&ctx.mux);
    return count;
}

bool MGE::isAnyChannelBusy() const {
    // obtem se algum dos canais está ocioso
    return (_channels[0].state != State::IDLE) || (_channels[1].state != State::IDLE);
}

void MGE::deepSleep(bool keepOutputsState)
{
    // responsavel por configurar antes de entrar em deep sleep

    if (!_initialized) return;

    for (uint8_t i = 0; i < NUM_CHANNELS; ++i)
    {
        ChannelCtx& ctx = _channels[i];
        stopCapture(ctx);                       // para captura mcpwm dos canais

        if (!keepOutputsState) {
            writeOutput(ctx, false);
            ctx.state = State::IDLE;
        }

        // trava pino de controle durante o deepsleep
        gpio_hold_en(ctx.ctrlPin);
    }
    // finaliza as capturas mcpwm
    if (_capTimer) {
        mcpwm_capture_timer_stop(_capTimer);
        mcpwm_capture_timer_disable(_capTimer);
    }

    // habilita hold gpios gpios/RTC durante deep sleep
    gpio_deep_sleep_hold_en();
}