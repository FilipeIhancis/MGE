/********************************************************************************************************
*   Filipe Ihancis Teixeira (filipeihancist@gmail.com)
*   @brief Código de implementação simples do Distribuidor com verificação de ACK
*   @warning Arduino-ESP32 Core 3.x C++20
*   COLTEC-UFMG - Laboratório de Informática, Telecomunicações e Eletrônica (204)
********************************************************************************************************/


// inclusao de bibliotecas
#include <Arduino.h>
#include "MGE.h"

// Mapeamento das GPIOs do Distribuidor
constexpr gpio_num_t PIN_CH1     = GPIO_NUM_4;
constexpr gpio_num_t PIN_CH2     = GPIO_NUM_16;
constexpr gpio_num_t PIN_ACK_CH1 = GPIO_NUM_2;
constexpr gpio_num_t PIN_ACK_CH2 = GPIO_NUM_18;

// instancia da biblioteca 
MGE mge(PIN_CH1, PIN_CH2, PIN_ACK_CH1, PIN_ACK_CH2, true);

bool ch2Triggered = false;
unsigned long bootMs = 0;


void setup()
{
    Serial.begin(115200);
    delay(200);

    if (!mge.begin()) {
        Serial.println("Falha ao inicializar MGE!");
        while (true) delay(1000);
    }

    bootMs = millis();

    // aciona CH1 imediatamente
    mge.activateChannel(MGE::Channel::CH1);
}


void loop()
{
    // Atualiza a máquina de estados dos dois canais em paralelo
    // o metodo update() é responsavel pelas leituras de ACK e NACK caso os canais estejam ativos
    mge.update();

    /*
    // aciona CH2 três segundos depois, enquanto CH1 ainda está contando pulsos
    if (!ch2Triggered && (millis() - bootMs >= 3000)) {
        ch2Triggered = true;
        mge.activateChannel(MGE::Channel::CH2);
    }

    // quando ambos os canais terminarem (IDLE/estado ocioso), entra em deep sleep com pinos travados
    if (ch2Triggered && !mge.isAnyChannelBusy())
    {
        Serial.println("Ciclos finalizados. Entrando em Deep Sleep por 30s...");
        Serial.flush();

        // false = garante ambos os canais desligados e travados em nível seguro
        mge.deepSleep(false);

        // deep sleep por 30 segundos
        esp_sleep_enable_timer_wakeup(30ULL * 1000000ULL);
        esp_deep_sleep_start();
    }
    */
    if (!mge.isAnyChannelBusy())
    {
        Serial.println("Ciclos finalizados. Entrando em Deep Sleep por 30s...");
        Serial.flush();

        // false = garante ambos os canais desligados e travados em nível seguro
        mge.deepSleep(false);

        // deep sleep por 30 segundos
        esp_sleep_enable_timer_wakeup(30ULL * 1000000ULL);
        esp_deep_sleep_start();
    }
}