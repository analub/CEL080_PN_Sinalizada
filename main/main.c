#include <stdio.h>
#include <string.h>
#include <math.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "freertos/event_groups.h"
#include "freertos/timers.h"

#include "driver/gpio.h"
#include "driver/ledc.h"
#include "esp_timer.h"
#include "esp_log.h"
#include "nvs_flash.h"
#include "rom/ets_sys.h"

#include "wifi.h"
#include "mqtt.h"

static const char *TAG = "SINALIZACAO_PN";

/* DADOS IP:
 - IPv4: 10.15.1.117
 - idf.py menuconig
/*

/* ===================== MAPEAMENTO DE PINOS =========================== */
#define PINO_TRIG 5
#define PINO_ECHO 18
#define PINO_SERVO 13
#define PINO_BUZZER 26

#define PINO_LED_VERDE 27
#define PINO_LED_AMARELO 14
#define PINO_LED_VERMELHO 12
#define PINO_LED_STATUS 25

#define PINO_BT1_EMERGENCIA 32
#define PINO_BT3_RESET 33

/* ===================== CONSTANTES DO SISTEMA ========================= */
#define DIST_LIMITE_ALERTA_CM 50.0
#define DIST_LIMITE_PERIGO_CM 20.0

/* =================== CONFIG PWM PARA SERVO MOTOR ===================== */
#define SERVO_LEDC_TIMER LEDC_TIMER_0
#define SERVO_LEDC_MODE LEDC_LOW_SPEED_MODE
#define SERVO_LEDC_CHANNEL LEDC_CHANNEL_0
#define SERVO_LEDC_DUTY_RES LEDC_TIMER_13_BIT
#define SERVO_MIN_PULSEWIDTH_US 500  // 0 graus
#define SERVO_MAX_PULSEWIDTH_US 2400 // 180 graus (ou 90 dependendo)
#define SERVO_MAX_DEGREE 180

typedef enum
{
    SINAL_VERDE = 0,
    SINAL_AMARELO = 1,
    SINAL_VERMELHO = 2
} EstadoSinal;

typedef enum
{
    LIVRE,
    APROXIMANDO,
    PASSANDO,
    ESPERA_LIBERACAO
} EstadoPassagem;

/* =================== MÁSCARAS DE BITS ===================== */
#define BIT_TREM_PROXIMO (1 << 0) // 1
#define BIT_MODO_MANUAL (1 << 1)  // 2
#define BIT_FALHA_SENSOR (1 << 2) // 4
#define BIT_EMERGENCIA (1 << 3)   // 8

/* ===================== ESTRUTURAS DE DADOS ============================ */
typedef struct
{
    float distanciaCm;
    uint8_t estadoSinal;
    bool modoEmergencia;
    EstadoPassagem estadoPassagem; // dado extra: fase da maquina de estados da PN
    bool cancelaFechada;           // true = cancela abaixada (lado pedestre)
    bool tremDetectado;
    uint32_t contadorReset;
    char evento[20]; // motivo publicacao (para o historico do dashboard)
} EstadoSistema;

typedef struct
{
    uint8_t estadoSinal;
    bool buzzerLigado;
    bool buzzerIntermitente;
    uint32_t anguloServo;
} ComandoAtuador;

/* ===================== OBJETOS GLOBAIS ===================== */
QueueHandle_t filaDistancia;
QueueHandle_t filaComandoAtuador;
QueueHandle_t filaMQTT;

SemaphoreHandle_t semBotaoReset;
SemaphoreHandle_t semBotaoEmergencia;
SemaphoreHandle_t mutexEstado;
SemaphoreHandle_t wificonnectedSemaphore;
SemaphoreHandle_t mqttconnectedSemaphore;

EventGroupHandle_t eventGroupSistema;
TimerHandle_t timerPiscaAmarelo;
TimerHandle_t timerPiscaEmergencia;
TimerHandle_t timerWatchdogSensor;

volatile bool ledAmareloAceso = false;
volatile bool ledEmergenciaAceso = false;

// Estado Padrão do sistema (inicialização)
EstadoSistema estadoGlobal = {999.0, false, SINAL_VERDE, false, false, LIVRE, false, false, 0, "BOOT"};

/* ===================== FUNÇÕES AUXILIARES ==================================== */

static uint32_t servo_calc_duty(uint32_t angulo) // cálculo D para o servo motor
{
    uint32_t pulse_width = SERVO_MIN_PULSEWIDTH_US + (((SERVO_MAX_PULSEWIDTH_US - SERVO_MIN_PULSEWIDTH_US) * angulo) / SERVO_MAX_DEGREE);
    uint32_t duty = (pulse_width * (1 << SERVO_LEDC_DUTY_RES)) / 20000; // 50Hz = 20000us periodo

    return duty;
}

/* ===================== ROTINAS DE INTERRUPÇÃO (ISR)========================== */
static void IRAM_ATTR isrBotaoEmergencia(void *arg)
{
    BaseType_t xHigherPriorityTaskWoken = pdFALSE;
    xSemaphoreGiveFromISR(semBotaoEmergencia, &xHigherPriorityTaskWoken);

    if (xHigherPriorityTaskWoken == pdTRUE)
    {
        portYIELD_FROM_ISR();
    }
}

static void IRAM_ATTR isrBotaoReset(void *arg)
{
    BaseType_t xHigherPriorityTaskWoken = pdFALSE;
    xSemaphoreGiveFromISR(semBotaoReset, &xHigherPriorityTaskWoken);

    if (xHigherPriorityTaskWoken)
    {
        portYIELD_FROM_ISR();
    }
}

/* ===================== CALLBACK DE TIMERS ================================== */
void callbackPiscaAmarelo(TimerHandle_t xTimer)
{
    ledAmareloAceso = !ledAmareloAceso;
    gpio_set_level(PINO_LED_AMARELO, ledAmareloAceso ? 1 : 0);
}

void callbackPiscaEmergencia(TimerHandle_t xTimer)
{
    ledEmergenciaAceso = !ledEmergenciaAceso;
    gpio_set_level(PINO_LED_VERMELHO, ledEmergenciaAceso);
}

void callbackWatchdogSensor(TimerHandle_t xTimer)
{
    xEventGroupSetBits(eventGroupSistema, BIT_FALHA_SENSOR);
    if (xSemaphoreTake(mutexEstado, pdMS_TO_TICKS(50)) == pdTRUE)
    {
        estadoGlobal.estadoSinal = SINAL_VERMELHO;
        xSemaphoreGive(mutexEstado);
    }
    ESP_LOGE(TAG, "[WATCHDOG] Falha no sensor - estado seguro (fail-safe) forcado");
}

/* ===================== TAREFAS DO FREERTOS ============================== */

static void publicarEstado(const char *evento)
{
    EstadoSistema copia;

    if (xSemaphoreTake(mutexEstado, pdMS_TO_TICKS(50)) != pdTRUE)
    {
        return;
    }

    copia = estadoGlobal;
    xSemaphoreGive(mutexEstado);

    strncpy(copia.evento, evento, sizeof(copia.evento) - 1);
    copia.evento[sizeof(copia.evento) - 1] = '\0';

    // fila pequena (5 estados): se estiver cheia, descarta o mais antigo dado prioridade ao dado novo
    if (xQueueSend(filaMQTT, &copia, 0) != pdTRUE)
    {
        EstadoSistema descarte;
        xQueueReceive(filaMQTT, &descarte, 0);
        xQueueSend(filaMQTT, &copia, 0);
    }
}

/* ===================== TASKS DO FREERTOS ============================== */

// 1) Conexão e Publicação MQTT
void taskComunicacaoBroker(void *params)
{
    ESP_LOGI(TAG, "Entrou na task MQTT");
    xSemaphoreTake(mqttconnectedSemaphore, portMAX_DELAY);
    ESP_LOGI(TAG, "MQTT conectado!");
    gpio_set_level(PINO_LED_STATUS, 1); // Acende LED de Status quando conecta ao Broker

    while (1)
    {
        EstadoSistema copiaEstado;

        if (xQueueReceive(filaMQTT, &copiaEstado, portMAX_DELAY))
        {
            const char *sinalTexto;
            switch (copiaEstado.estadoSinal)
            {
            case SINAL_VERDE:
                sinalTexto = "VERDE";
                break;
            case SINAL_AMARELO:
                sinalTexto = "AMARELO";
                break;
            case SINAL_VERMELHO:
                sinalTexto = "VERMELHO";
                break;
            default:
                sinalTexto = "DESCONHECIDO";
                break;
            }

            const char *passagemTexto;
            switch (copiaEstado.estadoPassagem)
            {
            case LIVRE:
                passagemTexto = "LIVRE";
                break;
            case APROXIMANDO:
                passagemTexto = "APROXIMANDO";
                break;
            case PASSANDO:
                passagemTexto = "PASSANDO";
                break;
            case ESPERA_LIBERACAO:
                passagemTexto = "ESPERA_LIBERACAO";
                break;
            default:
                passagemTexto = "DESCONHECIDO";
                break;
            }

            char msg[220];

            // Mensagem para publicação no tópico MQTT
            snprintf(msg, sizeof(msg),
                     "{"
                     "\"ts\":%lld,"
                     "\"evento\":\"%s\","
                     "\"estado_passagem\":\"%s\","
                     "\"sinal\":\"%s\","
                     "\"cancela\":\"%s\","
                     "\"distancia_cm\":%.1f,"
                     "\"trem_detectado\":%s,"
                     "\"emergencia\":%s,"
                     "\"reset_contador\":%lu"
                     "}",
                     (long long)(esp_timer_get_time() / 1000), copiaEstado.evento, passagemTexto, sinalTexto, copiaEstado.cancelaFechada ? "FECHADA" : "ABERTA", copiaEstado.distanciaCm, copiaEstado.tremDetectado ? "true" : "false", copiaEstado.modoEmergencia ? "true" : "false", (unsigned long)copiaEstado.contadorReset);

            ESP_LOGI(TAG, "Publicando: %s", msg);

            mqtt_publish("UFJF/PN/TRABALHO_SW/Status", msg);
        }
    }
}

// 2): Leitura Ultrassônico para Detecção de Trem
void taskUltrassonico(void *pvParametros)
{
    for (;;)
    {
        gpio_set_level(PINO_TRIG, 0);
        ets_delay_us(2);

        gpio_set_level(PINO_TRIG, 1);
        ets_delay_us(10);

        gpio_set_level(PINO_TRIG, 0);

        int64_t start_time = esp_timer_get_time();
        while (gpio_get_level(PINO_ECHO) == 0 && (esp_timer_get_time() - start_time) < 30000)
            ;

        start_time = esp_timer_get_time();
        while (gpio_get_level(PINO_ECHO) == 1 && (esp_timer_get_time() - start_time) < 30000)
            ;

        int64_t end_time = esp_timer_get_time();

        long duracao = (long)(end_time - start_time);
        float distanciaCm = (duracao > 0 && duracao < 30000) ? (duracao * 0.0343f / 2.0f) : 999.0f;
        // ESP_LOGI(TAG, "[ULTRASSÔNICO] Distancia: %.1f cm", distanciaCm);

        xTimerReset(timerWatchdogSensor, 0);
        xEventGroupClearBits(eventGroupSistema, BIT_FALHA_SENSOR);

        xQueueOverwrite(filaDistancia, &distanciaCm);

        bool tremProximo = (distanciaCm < DIST_LIMITE_ALERTA_CM);

        if (tremProximo)
        {
            xEventGroupSetBits(eventGroupSistema, BIT_TREM_PROXIMO);
        }
        else
        {
            xEventGroupClearBits(eventGroupSistema, BIT_TREM_PROXIMO);
        }

        static bool tremProximoAnterior = false;

        if (tremProximo != tremProximoAnterior)
        {
            if (xSemaphoreTake(mutexEstado, pdMS_TO_TICKS(20)) == pdTRUE)
            {
                estadoGlobal.tremDetectado = tremProximo;
                xSemaphoreGive(mutexEstado);
            }
            publicarEstado(tremProximo ? "TREM_DETECTADO" : "TREM_LIBEROU");
            tremProximoAnterior = tremProximo;
        }

        vTaskDelay(pdMS_TO_TICKS(100));
    }
}

// 3) Leitura de Botões (Emergência e Reset)
void taskBotoes(void *pvParametros)
{
    while (1)
    {
        // Botão emergência
        if (xSemaphoreTake(semBotaoEmergencia, 0) == pdTRUE)
        {
            ESP_LOGW(TAG, "[EMERGENCIA] Sistema parado!");

            if (xSemaphoreTake(mutexEstado, pdMS_TO_TICKS(50)))
            {
                estadoGlobal.modoEmergencia = true;
                xSemaphoreGive(mutexEstado);
            }

            xEventGroupSetBits(eventGroupSistema, BIT_EMERGENCIA);
            publicarEstado("EMERGENCIA_ATIVADA");
        }

        // Botão RESET
        if (xSemaphoreTake(semBotaoReset, 0) == pdTRUE)
        {

            ESP_LOGI(TAG, "[RESET] Restaurando sistema");

            if (xSemaphoreTake(mutexEstado, pdMS_TO_TICKS(50)))
            {

                estadoGlobal.modoEmergencia = false;

                estadoGlobal.estadoSinal = SINAL_VERDE;
                estadoGlobal.estadoPassagem = LIVRE;

                estadoGlobal.contadorReset++;
                xSemaphoreGive(mutexEstado);
            }

            xEventGroupClearBits(eventGroupSistema, BIT_EMERGENCIA);
            publicarEstado("RESET");
        }

        vTaskDelay(pdMS_TO_TICKS(50));
    }
}

// 4) TASK: Controle de Sinalização (LEDs, Buzzer, Servo)
void taskControleSinalizacao(void *pvParametros)
{
    // Estado inicial do sistema
    float distancia = 999.0; // dstancia padrão maxima
    ComandoAtuador comando;
    EstadoPassagem estado = LIVRE;
    TickType_t tempoEstado = 0;
    uint8_t contadorLiberacao = 0;
    static bool emergenciaAnterior = false;
    static uint32_t contadorCiclosPublicacao = 0;

    for (;;)
    {
        // 4.1.PRIORIDADE MÁXIMA: EMERGÊNCIA ===========================
        EventBits_t bits = xEventGroupGetBits(eventGroupSistema);

        bool emergencia = (bits & BIT_EMERGENCIA);

        if (emergencia)
        {
            if (!emergenciaAnterior)
            {
                ESP_LOGW(TAG, "[CONTROLE] Modo emergencia ativo");
                emergenciaAnterior = true;
            }

            comando.estadoSinal = SINAL_VERMELHO;

            // cancela sempre abaixada
            comando.anguloServo = 0;

            // buzzer piscando
            comando.buzzerLigado = true;
            comando.buzzerIntermitente = true;

            // inicia pisca vermelho
            if (!xTimerIsTimerActive(timerPiscaEmergencia))
            {
                xTimerStart(timerPiscaEmergencia, 0);
            }

            // garante que amarelo fique desligado
            xTimerStop(timerPiscaAmarelo, 0);
            gpio_set_level(PINO_LED_AMARELO, 0);

            if (xSemaphoreTake(mutexEstado, pdMS_TO_TICKS(20)))
            {
                estadoGlobal.estadoSinal = SINAL_VERMELHO;
                estadoGlobal.modoEmergencia = true;
                estadoGlobal.cancelaFechada = true;

                xSemaphoreGive(mutexEstado);
            }

            xQueueOverwrite(filaComandoAtuador, &comando);
            vTaskDelay(pdMS_TO_TICKS(100));

            continue;
        }
        else if (emergenciaAnterior)
        {
            // acabou de sair da emergencia (via botao de reset)
            emergenciaAnterior = false;
            publicarEstado("EMERGENCIA_DESATIVADA");
        }

        // 4.2. SISTEMA NORMAL ===========================
        // garante que o timer de emergência esteja parado
        if (xTimerIsTimerActive(timerPiscaEmergencia))
        {
            xTimerStop(timerPiscaEmergencia, 0);
            gpio_set_level(PINO_LED_VERMELHO, 0);
        }

        // recebe distância do sensor
        xQueuePeek(filaDistancia, &distancia, pdMS_TO_TICKS(100));

        if (xSemaphoreTake(mutexEstado, pdMS_TO_TICKS(20)))
        {
            estadoGlobal.distanciaCm = distancia;
            estadoGlobal.modoEmergencia = false;

            xSemaphoreGive(mutexEstado);
        }

        // 4.3.MÁQUINA DE ESTADOS DA CANCELA ===========================
        switch (estado)
        {

        // SE VIA LIVRE
        case LIVRE:

            comando.estadoSinal = SINAL_VERDE;
            comando.anguloServo = 90;
            comando.buzzerLigado = false;
            comando.buzzerIntermitente = false;

            xTimerStop(timerPiscaAmarelo, 0);
            gpio_set_level(PINO_LED_AMARELO, 0);

            if (distancia <= DIST_LIMITE_ALERTA_CM)
            {
                ESP_LOGI(TAG, "Trem detectado");

                estado = APROXIMANDO;
                tempoEstado = xTaskGetTickCount();

                publicarEstado("CANCELA_FECHANDO");
            }
            break;

        // SE APROXIMANDO
        case APROXIMANDO:

            comando.estadoSinal = SINAL_AMARELO;
            comando.anguloServo = 0;
            comando.buzzerLigado = true;
            comando.buzzerIntermitente = true;

            if (!xTimerIsTimerActive(timerPiscaAmarelo))
            {
                xTimerStart(timerPiscaAmarelo, 0);
            }

            if ((xTaskGetTickCount() - tempoEstado) >= pdMS_TO_TICKS(3000))
            {
                estado = PASSANDO;
                publicarEstado("TREM_PASSANDO");
            }

            break;

        // SE TREM PASSANDO
        case PASSANDO:

            comando.estadoSinal = SINAL_VERMELHO;
            comando.anguloServo = 0;
            comando.buzzerLigado = true;
            comando.buzzerIntermitente = false;

            xTimerStop(timerPiscaAmarelo, 0);
            gpio_set_level(PINO_LED_AMARELO, 0);

            if (distancia > DIST_LIMITE_ALERTA_CM)
            {
                contadorLiberacao++;
                ESP_LOGI(TAG, "Leitura %d/5 acima de 50 cm", contadorLiberacao);

                if (contadorLiberacao >= 5)
                {
                    ESP_LOGI(TAG, "Fim do trem confirmado");

                    contadorLiberacao = 0;
                    estado = ESPERA_LIBERACAO;
                    tempoEstado = xTaskGetTickCount();

                    publicarEstado("TREM_LIBEROU_VIA");
                }
            }
            else
            {
                // apareceu novamente algo abaixo de 50 cm
                // provavelmente ainda existem vagões
                contadorLiberacao = 0;
            }
            break;

        // ESPERA LIBERAÇÃO
        case ESPERA_LIBERACAO:

            comando.estadoSinal = SINAL_VERMELHO;
            comando.anguloServo = 0;
            comando.buzzerLigado = true;
            comando.buzzerIntermitente = false;

            if ((xTaskGetTickCount() - tempoEstado) >= pdMS_TO_TICKS(5000))
            {
                ESP_LOGI(TAG, "Liberando passagem");

                estado = LIVRE;
                publicarEstado("CANCELA_ABRINDO");
            }
            break;
        }

        // 4.4. ATUALIZA ESTADO GLOBAL ===========================
        if (xSemaphoreTake(mutexEstado, pdMS_TO_TICKS(20)))
        {
            estadoGlobal.estadoSinal = comando.estadoSinal;
            estadoGlobal.estadoPassagem = estado;

            // cancela fechada (lado do pedestre) sempre que nao estiver 100% aberta (90 graus)
            estadoGlobal.cancelaFechada = (comando.anguloServo != 90);

            xSemaphoreGive(mutexEstado);
        }

        // 4.4. ENVIA COMANDO PARA ATUADORES ===========================
        xQueueOverwrite(filaComandoAtuador, &comando);

        // Publicacao periodica a cada ~2s, para o dashboard
        // saber que o sistema segue online mesmo sem eventos discretos novos
        if (++contadorCiclosPublicacao >= 20)
        {
            contadorCiclosPublicacao = 0;
            publicarEstado("PERIODICO");
        }

        vTaskDelay(pdMS_TO_TICKS(100));
    }
}

// 5) TASK: Atuação Física (LEDs, Buzzer, Servo)
void taskAtuadores(void *pvParametros)
{
    ComandoAtuador comando;
    bool buzzerAceso = false;

    while (1)
    {
        if (xQueueReceive(filaComandoAtuador, &comando, pdMS_TO_TICKS(200)) == pdTRUE)
        {
            // 1.VERIFICA EMERGÊNCIA
            EventBits_t bits = xEventGroupGetBits(eventGroupSistema);

            bool emergencia = (bits & BIT_EMERGENCIA);

            if (emergencia)
            {
                // Cancela sempre fechada
                ledc_set_duty(SERVO_LEDC_MODE, SERVO_LEDC_CHANNEL, servo_calc_duty(0));
                ledc_update_duty(SERVO_LEDC_MODE, SERVO_LEDC_CHANNEL);

                // LED vermelho piscando (controle pelo timer)
                gpio_set_level(PINO_LED_VERDE, 0);
                gpio_set_level(PINO_LED_AMARELO, 0);
                gpio_set_level(PINO_LED_VERMELHO, ledEmergenciaAceso);

                // Buzzer intermitente sincronizado com LED
                buzzerAceso = ledEmergenciaAceso;
                gpio_set_level(PINO_BUZZER, buzzerAceso);

                continue;
            }

            // 2.FUNCIONAMENTO NORMAL

            // LEDS
            gpio_set_level(PINO_LED_VERDE, comando.estadoSinal == SINAL_VERDE);
            gpio_set_level(PINO_LED_VERMELHO, comando.estadoSinal == SINAL_VERMELHO);

            // Servo
            ledc_set_duty(SERVO_LEDC_MODE, SERVO_LEDC_CHANNEL, servo_calc_duty(comando.anguloServo));
            ledc_update_duty(SERVO_LEDC_MODE, SERVO_LEDC_CHANNEL);

            // Buzzer
            if (!comando.buzzerLigado)
            {
                gpio_set_level(PINO_BUZZER, 0);
            }

            else if (comando.buzzerIntermitente)
            {
                // Usa pisca amarelo para alerta normal
                buzzerAceso = ledAmareloAceso;
                gpio_set_level(PINO_BUZZER, buzzerAceso);
            }

            else
            {
                gpio_set_level(PINO_BUZZER, 1);
            }
        }
    }
}

// Monitoramento da conexão
void wifiConnected(void *params)
{
    while (1)
    {
        if (xSemaphoreTake(wificonnectedSemaphore, portMAX_DELAY))
        {
            mqtt_start();
            ESP_LOGI(TAG, "Conexao MQTT Iniciada!");
        }
    }
}

/* ========================================================================*/
void app_main(void)
{
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND)
    {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);

    ESP_LOGI(TAG, "Iniciando Sistema de Sinalizacao Ferroviaria (ESP-IDF)");

    //======================= Configuração de Pinos GPIO =======================
    gpio_config_t io_conf;

    // Outputs (LEDs, Buzzer, Trig)
    io_conf.intr_type = GPIO_INTR_DISABLE;
    io_conf.mode = GPIO_MODE_OUTPUT;
    io_conf.pin_bit_mask = ((1ULL << PINO_TRIG) | (1ULL << PINO_LED_VERDE) |
                            (1ULL << PINO_LED_AMARELO) | (1ULL << PINO_LED_VERMELHO) |
                            (1ULL << PINO_LED_STATUS) | (1ULL << PINO_BUZZER));
    io_conf.pull_down_en = 0;
    io_conf.pull_up_en = 0;
    gpio_config(&io_conf);

    // Inputs (Echo, Emergência e Reset)
    io_conf.intr_type = GPIO_INTR_DISABLE;
    io_conf.mode = GPIO_MODE_INPUT;

    io_conf.pin_bit_mask =
        ((1ULL << PINO_ECHO) |
         (1ULL << PINO_BT1_EMERGENCIA) |
         (1ULL << PINO_BT3_RESET));

    io_conf.pull_up_en = 1;
    io_conf.pull_down_en = 0;

    gpio_config(&io_conf);

    // Interrupção dos botões
    gpio_install_isr_service(0);
    gpio_set_intr_type(PINO_BT1_EMERGENCIA, GPIO_INTR_NEGEDGE);
    gpio_set_intr_type(PINO_BT3_RESET, GPIO_INTR_NEGEDGE);
    gpio_isr_handler_add(PINO_BT1_EMERGENCIA, isrBotaoEmergencia, (void *)PINO_BT1_EMERGENCIA);
    gpio_isr_handler_add(PINO_BT3_RESET, isrBotaoReset, (void *)PINO_BT3_RESET);

    // Configuração PWM Servo (LEDC) 
    ledc_timer_config_t ledc_timer = 
    {
        .speed_mode = SERVO_LEDC_MODE,
        .timer_num = SERVO_LEDC_TIMER,
        .duty_resolution = SERVO_LEDC_DUTY_RES,
        .freq_hz = 50,
        .clk_cfg = LEDC_AUTO_CLK
    };
    ledc_timer_config(&ledc_timer);

    ledc_channel_config_t ledc_channel = 
    {
        .speed_mode = SERVO_LEDC_MODE,
        .channel = SERVO_LEDC_CHANNEL,
        .timer_sel = SERVO_LEDC_TIMER,
        .intr_type = LEDC_INTR_DISABLE,
        .gpio_num = PINO_SERVO,
        .duty = 0,
        .hpoint = 0
    };
    ledc_channel_config(&ledc_channel);

    //======================= Objetos FreeRTOS =======================//
    wificonnectedSemaphore = xSemaphoreCreateBinary();
    mqttconnectedSemaphore = xSemaphoreCreateBinary();
    semBotaoEmergencia = xSemaphoreCreateBinary();
    semBotaoReset = xSemaphoreCreateBinary();
    mutexEstado = xSemaphoreCreateMutex();
    eventGroupSistema = xEventGroupCreate();

    filaDistancia = xQueueCreate(1, sizeof(float));
    filaComandoAtuador = xQueueCreate(1, sizeof(ComandoAtuador));
    filaMQTT = xQueueCreate(5, sizeof(EstadoSistema)); // adicionei

    timerPiscaAmarelo = xTimerCreate("PiscaAmarelo", pdMS_TO_TICKS(400), pdTRUE, NULL, callbackPiscaAmarelo);
    timerPiscaEmergencia = xTimerCreate("PiscaEmergencia", pdMS_TO_TICKS(300), pdTRUE, NULL, callbackPiscaEmergencia);
    timerWatchdogSensor = xTimerCreate("Watchdog", pdMS_TO_TICKS(1500), pdFALSE, NULL, callbackWatchdogSensor);

    //Inicializa Rede e Watchdog
    xTimerStart(timerWatchdogSensor, 0);
    wifi_start();

    // Criação de Tarefas
    xTaskCreatePinnedToCore(taskUltrassonico, "Ultrassonico", 3072, NULL, 3, NULL, 0);
    xTaskCreatePinnedToCore(taskBotoes, "Botoes", 2048, NULL, 5, NULL, 0);
    xTaskCreatePinnedToCore(taskControleSinalizacao, "Controle", 4096, NULL, 4, NULL, 1);
    xTaskCreatePinnedToCore(taskAtuadores, "Atuadores", 3072, NULL, 3, NULL, 1);
    xTaskCreate(wifiConnected, "Conexao MQTT", 4096, NULL, 2, NULL);
    xTaskCreate(taskComunicacaoBroker, "Com Broker", 4096, NULL, 2, NULL);
}