// ====================================================================================================================================
// FIRMWARE COMPLETO: CHRobo V01 - ESP32-C3 SUPER MINI   18/12/26 Placa ESP32C3 Dev Module
// Eixos: E1=GPIO4, E2=GPIO3, E3=GPIO2, E4=GPIO1, E5=GPIO0, E6=GPIO5 | Buzzer: GPIO21 | Botões: Menu=GPIO20, +=GPIO9, -=GPIO10 | LED: GPIO8
// ====================================================================================================================================

#include <WiFi.h>                                                                           // Biblioteca nativa do ESP32 para conexão de rede sem fio Wi-Fi
#include <PubSubClient.h>                                                                   // Biblioteca cliente para comunicação via protocolo MQTT
#include <ArduinoJson.h>                                                                    // Biblioteca para serialização e desserialização de mensagens JSON
#include <Wire.h>                                                                           // Biblioteca padrão para comunicação serial I2C (Display OLED)
#include <Adafruit_GFX.h>                                                                   // Biblioteca gráfica base da Adafruit para desenho de textos e formas
#include <Adafruit_SSD1306.h>                                                               // Biblioteca de controle específico do driver de display OLED SSD1306
#include <Preferences.h>                                                                    // Biblioteca nativa NVS (Flash) para salvar e restaurar a última posição
#include <driver/gpio.h>                                                                    // Driver oficial ESP-IDF (compatível com Core 3.x e 4.0.0)
#include <esp_rom_gpio.h>                                                                   // Roteamento oficial da matriz de sinais ROM do ESP32-C3
#include <soc/gpio_sig_map.h>                                                               // Mapeamento de sinais periféricos (U0RXD_IN_IDX)
#include <math.h>                                                                           // Biblioteca matemática padrão (sin, cos, acos, atan2, sqrt)

// ====================================================================================================================================
// [1] CAMPO DE CONFIGURAÇÃO DE ÂNGULO MÍNIMO E MÁXIMO DE GIRO DE CADA SERVO (ALTERE AQUI OS LIMITES MECÂNICOS)
// ====================================================================================================================================
float MIN_SERVO_1_BASE    = 0.0;                                                            // Eixo 01 (Base - GPIO 4)        -> Mínimo:   0.0 graus
float MAX_SERVO_1_BASE    = 180.0;                                                          // Eixo 01 (Base - GPIO 4)        -> Máximo: 180.0 graus

float MIN_SERVO_2_OMBRO   = 0.0;                                                            // Eixo 02 (Ombro - GPIO 3)       -> Mínimo:   0.0 graus
float MAX_SERVO_2_OMBRO   = 90.0;                                                           // Eixo 02 (Ombro - GPIO 3)       -> Máximo:  90.0 graus

float MIN_SERVO_3_COTOV   = 95.0;                                                           // Eixo 03 (Cotovelo - GPIO 2)    -> Mínimo:  95.0 graus
float MAX_SERVO_3_COTOV   = 170.0;                                                          // Eixo 03 (Cotovelo - GPIO 2)    -> Máximo: 170.0 graus

float MIN_SERVO_4_ROLL    = 0.0;                                                            // Eixo 04 (Punho Roll - GPIO 1)  -> Mínimo:   0.0 graus
float MAX_SERVO_4_ROLL    = 180.0;                                                          // Eixo 04 (Punho Roll - GPIO 1)  -> Máximo: 180.0 graus

float MIN_SERVO_5_PITCH   = 0.0;                                                            // Eixo 05 (Punho Pitch - GPIO 0) -> Mínimo:   0.0 graus
float MAX_SERVO_5_PITCH   = 90.0;                                                           // Eixo 05 (Punho Pitch - GPIO 0) -> Máximo:  90.0 graus

float MIN_SERVO_6_GARRA   = 0.0;                                                            // Eixo 06 (Garra - GPIO 5)       -> Mínimo:   0.0 graus
float MAX_SERVO_6_GARRA   = 85.0;                                                           // Eixo 06 (Garra - GPIO 5)       -> Máximo:  85.0 graus

// ====================================================================================================================================
// [2] CAMPO DE CONFIGURAÇÃO INDIVIDUAL DA POSIÇÃO HOME DE CADA SERVO (EM GRAUS)
// ====================================================================================================================================
float HOME_SERVO_1_BASE   = 90.0;                                                           // Ângulo Home do Eixo 01 (Base - GPIO 4)        -> 90.0 graus
float HOME_SERVO_2_OMBRO  = 0.0;                                                            // Ângulo Home do Eixo 02 (Ombro - GPIO 3)       ->  0.0 graus
float HOME_SERVO_3_COTOV  = 95.0;                                                           // Ângulo Home do Eixo 03 (Cotovelo - GPIO 2)    -> 95.0 graus
float HOME_SERVO_4_ROLL   = 90.0;                                                           // Ângulo Home do Eixo 04 (Punho Roll - GPIO 1)  -> 90.0 graus
float HOME_SERVO_5_PITCH  = 80.0;                                                           // Ângulo Home do Eixo 05 (Punho Pitch - GPIO 0) -> 80.0 graus
float HOME_SERVO_6_GARRA  = 80.0;                                                           // Ângulo Home do Eixo 06 (Garra - GPIO 5)       -> 80.0 graus
const float HOME_MIN_SPEED= 10.0;                                                           // Velocidade mínima obrigatória (10 °/s) para inicialização e Home

// ====================================================================================================================================
// [3] CAMPO DE CONFIGURAÇÃO DAS REDES WI-FI
// ====================================================================================================================================
struct WifiCredential {                                                                     // Estrutura que armazena par Nome (SSID) e Senha de cada rede
  const char* ssid;                                                                         // Nome da rede Wi-Fi
  const char* pass;                                                                         // Senha da rede Wi-Fi
};

WifiCredential WIFI_LIST[] = {                                                              // Lista de redes Wi-Fi conhecidas (tenta em ordem e alterna sozinho)
  { "Sueli",   "Su260269"  },                                                               // Rede 01: Sueli
  { "CHPhone", "@191297#"  }                                                                // Rede 02: CHPhone
};
const int WIFI_COUNT      = sizeof(WIFI_LIST) / sizeof(WIFI_LIST[0]);                       // Calcula automaticamente a quantidade de redes cadastradas (2)
int currentWifiIndex      = 0;                                                              // Índice da rede Wi-Fi em tentativa/conexão atual (0 = Rede 01)
unsigned long wifiAttemptMs = 0;                                                            // Timestamp do início da tentativa na rede atual (timeout 8 s)

// --- CONFIGURAÇÕES DO BROKER MQTT ---
const char* MQTT_BROKER   = "broker.hivemq.com";                                            // Endereço do broker MQTT público para troca de mensagens
const int   MQTT_PORT     = 1883;                                                           // Porta padrão TCP para conexão MQTT sem criptografia no ESP32
const char* MQTT_CLIENT   = "ESP32C3_SuperMini_Braco6DOF_01";                               // Identificador único deste microcontrolador no broker MQTT
const char* TOPIC_CMD     = "robo/6dof/comando";                                            // Tópico MQTT inscrito para receber comandos manuais, IK e receitas
const char* TOPIC_STATUS  = "robo/6dof/status";                                             // Tópico MQTT publicado para enviar telemetria, ângulos e alertas

// --- DEFINIÇÃO DE PINOS DE HARDWARE (ESP32-C3 SUPER MINI) ---
#define I2C_SDA_PIN       6                                                                 // Display OLED SDA -> GPIO 6
#define I2C_SCL_PIN       7                                                                 // Display OLED SCL -> GPIO 7
#define LED_WIFI_PIN      8                                                                 // LED azul onboard -> GPIO 8 (ativo em LOW: pisca = buscando, aceso = conectado)
#define BTN_MENU_PIN      20                                                                // Botão MENU -> GPIO 20 (navega entre os servos S1..S6)
#define BTN_PLUS_PIN      9                                                                 // Botão INCREMENTA (+) -> GPIO 9 (aumenta ângulo do servo)
#define BTN_MINUS_PIN     10                                                                // Botão DECREMENTA (-) -> GPIO 10 (diminui ângulo do servo)
#define BUZZER_PIN        21                                                                // Pino aviso sonoro (Buzzer) -> GPIO 21
#define SCREEN_WIDTH      128                                                               // Largura do display OLED 0.96" em pixels
#define SCREEN_HEIGHT     64                                                                // Altura do display OLED 0.96" em pixels
#define OLED_RESET        -1                                                                // Pino de reset do OLED (-1 indica compartilhamento com reset da placa)
#define OLED_ADDRESS      0x3C                                                              // Endereço I2C hexadecimal padrão do controlador SSD1306 0.96"

// --- MAPEAMENTO DOS 6 EIXOS (SERVOMOTORES) ---
// Eixo 01 = GPIO4 | Eixo 02 = GPIO3 | Eixo 03 = GPIO2 | Eixo 04 = GPIO1 | Eixo 05 = GPIO0 | Eixo 06 = GPIO5
const int SERVO_PINS[6]   = {4, 3, 2, 1, 0, 5};                                             // GPIOs exatos dos Eixos 01 a 06 no ESP32-C3 Super Mini
const int PWM_FREQ        = 50;                                                             // Frequência padrão de controle para servomotores (50 Hz = 20 ms)
const int PWM_RES         = 14;                                                             // Resolução de 14 bits (16384 níveis) nos 6 canais LEDC (0 a 5)
const int SERVO_MIN_US    = 500;                                                            // Largura de pulso mínima em microssegundos correspondente a 0 graus
const int SERVO_MAX_US    = 2500;                                                           // Largura de pulso máxima em microssegundos correspondente a 180 graus

// --- TRAVAS ANTI-COLISÃO E VETORES SINCRONIZADOS DE LIMITES E HOME ---
float MIN_ANGLE[6]        = {0.0, 0.0, 95.0, 0.0, 0.0, 0.0};                                // Vetor sincronizado com os limites mínimos individuais de cada servo
float MAX_ANGLE[6]        = {180.0, 90.0, 170.0, 180.0, 90.0, 85.0};                        // Vetor sincronizado com os limites máximos individuais de cada servo
float HOME_ANGLE[6]       = {90.0, 0.0, 95.0, 90.0, 80.0, 80.0};                            // Vetor sincronizado com os ângulos individuais da posição Home

// --- DIMENSÕES MECÂNICAS ATUALIZADAS DO BRAÇO ARTICULADO (L2 + L3 = 17.0 CM) ---
const float L1_BASE_H     = 13.0;                                                           // Altura vertical da base até o eixo de rotação do ombro (cm)
const float L2_SHOULDER   = 11.0;                                                           // Comprimento do segmento do braço (ombro ao cotovelo = 11.0 cm)
const float L3_ELBOW      = 6.0;                                                            // Comprimento do segmento do antebraço (cotovelo ao punho = 6.0 cm)
const float L4_WRIST      = 10.0;                                                           // Comprimento do punho até a ponta útil da garra fechada (cm)

// --- VARIÁVEIS DE CONTROLE DE MOVIMENTO CONTÍNUO, SEGURANÇA PWM E PERSISTÊNCIA ---
float currentAngles[6]    = {90.0, 0.0, 95.0, 90.0, 80.0, 80.0};                            // Posição angular inicial alinhada com a posição Home
float targetAngles[6]     = {90.0, 0.0, 95.0, 90.0, 80.0, 80.0};                            // Posição angular alvo inicial alinhada com a posição Home
bool servoAttached[6]     = {false, false, false, false, false, false};                     // Indica se o eixo já recebeu seu primeiro pulso PWM após ligar
bool anglesDirty          = false;                                                          // Flag indicando que houve alteração de ângulo pendente de gravação NVS
unsigned long lastSaveMs  = 0;                                                              // Temporizador para gravar na Flash NVS apenas após o movimento parar
float moveSpeedDegPerSec  = HOME_MIN_SPEED;                                                 // Inicia sempre na menor velocidade segura (10.0 °/s) sem disparo!
bool motionClockStarted   = false;                                                          // Garante que o primeiro ciclo do loop não acumule dt do boot
bool operationScreenReady = false;                                                          // True somente após encerrar tela inicial e entrar na tela operação
bool movingToHome         = false;                                                          // True SOMENTE quando Home for acionado por botões (+ e -) ou App
unsigned long homeStartMs = 0;                                                              // Timestamp de início da busca Home (garante janela mínima de bip)
unsigned long lastStepUs  = 0;                                                              // Timestamp em microssegundos da última atualização contínua PWM
unsigned long lastOledMs  = 0;                                                              // Timestamp da última atualização visual do display OLED
unsigned long lastMqttMs  = 0;                                                              // Timestamp da última tentativa de reconexão ao broker MQTT
unsigned long lastTeleMs  = 0;                                                              // Timestamp da última telemetria periódica enviada durante movimento

// --- VARIÁVEIS DO LED AZUL ONBOARD (GPIO 8 - STATUS WI-FI) ---
unsigned long lastWifiLedMs = 0;                                                            // Temporizador de piscagem do LED azul enquanto busca Wi-Fi
bool wifiLedBlinkState      = false;                                                        // Estado alternado do LED azul durante tentativa de conexão

// --- VARIÁVEIS DO GERADOR DE SOM PURO DO BUZZER (GPIO 21 DESVINCULADO DA UART) ---
unsigned long lastBeepMs  = 0;                                                              // Temporizador de cadência dos bipes (160 ms ligado / 160 ms pausa)
unsigned long lastToneUs  = 0;                                                              // Temporizador de meia-onda de 2200 Hz (227 us) para buzzer passivo
bool beepGateOpen         = false;                                                          // Indica se o ciclo atual do bipe está na fase audível
bool buzzerPinState       = false;                                                          // Estado lógico atual (HIGH/LOW) do pino GPIO 21
String currentMode        = "AGUARDANDO";                                                   // Modo inicial na tela de operação antes do primeiro comando

// --- CONTROLE DOS 3 BOTÕES DIGITAIS (GPIO 20 = MENU, GPIO 9 = INCREMENTA +, GPIO 10 = DECREMENTA -) ---
int selectedServoMenu     = -1;                                                             // -1 = Menu fechado (telemetria); 0..5 = Eixo S1..S6 selecionado
int menuIdleLevel         = 1;                                                              // Nível de repouso detectado automaticamente no GPIO 20 ao iniciar
int lastMenuLevel         = 1;                                                              // Leitura anterior do pino MENU (GPIO 20)
bool lastPlusState        = HIGH;                                                           // Leitura anterior do botão INCREMENTA + (GPIO 9)
bool lastMinusState       = HIGH;                                                           // Leitura anterior do botão DECREMENTA - (GPIO 10)
unsigned long menuPressMs = 0;                                                              // Temporizador independente de debounce do botão MENU (GPIO 20)
unsigned long btnPressMs  = 0;                                                              // Temporizador de debounce dos botões + e -
unsigned long lastRepeatMs= 0;                                                              // Timestamp para avanço contínuo ao segurar + ou -

// --- ESTRUTURA E VARIÁVEIS DA MÁQUINA DE ESTADOS DE RECEITAS ---
struct RecipeStep {                                                                         // Estrutura de dados que representa um único passo de automação
  float angles[6];                                                                          // Vetor com os 6 ângulos alvo gravados para este passo
  float speedDegPerSec;                                                                     // Velocidade angular individual (°/s) configurada para este passo
  unsigned long delayMs;                                                                    // Tempo de espera em milissegundos (0 = transição contínua sem parada)
};

const int MAX_STEPS       = 20;                                                             // Capacidade máxima de passos armazenados simultaneamente na memória
RecipeStep recipe[MAX_STEPS];                                                               // Vetor de armazenamento da sequência de movimentos da receita
int totalRecipeSteps      = 0;                                                              // Quantidade total de passos válidos carregados na receita atual
int currentStepIndex      = 0;                                                              // Índice do passo que está sendo executado no momento
enum RecipeState { REC_STOPPED, REC_MOVING, REC_WAITING, REC_PAUSED };                      // Estados possíveis da máquina de estados não-bloqueante
RecipeState recipeState   = REC_STOPPED;                                                    // Estado inicial da execução de receitas (parado)
bool recipeLoop           = false;                                                          // Flag que define se a receita reinicia automaticamente ao fim
unsigned long waitStartMs = 0;                                                              // Timestamp do início da contagem de espera (delayMs) de um passo

// --- INSTÂNCIAS DE OBJETOS GLOBAIS ---
WiFiClient espClient;                                                                       // Objeto cliente TCP subjacente para tráfego de rede Wi-Fi
PubSubClient mqttClient(espClient);                                                         // Instância do cliente MQTT utilizando a conexão Wi-Fi
Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, OLED_RESET);                   // Instância do controlador gráfico do display OLED I2C
Preferences prefs;                                                                          // Objeto NVS para persistir os últimos ângulos na memória Flash

// ====================================================================================================================================
// FUNÇÃO: readMenuPinRaw
// Lê diretamente o registrador físico de entrada do ESP32-C3 (GPIO_IN_REG) para o GPIO 20, ignorando caches da camada Arduino.
// ====================================================================================================================================
int readMenuPinRaw() {
  return (REG_READ(GPIO_IN_REG) >> BTN_MENU_PIN) & 0x1;                                     // Retorna 0 (LOW = 0V) ou 1 (HIGH = 3.3V) diretamente do silício
}

// ====================================================================================================================================
// FUNÇÃO: updateWifiLed
// Controla o LED azul onboard do ESP32-C3 Super Mini (GPIO 8, ativo em LOW):
// - Piscando (250 ms): tentando conectar ao Wi-Fi
// - Aceso direto (LOW contínuo): conectado ao Wi-Fi
// ====================================================================================================================================
void updateWifiLed() {
  if (WiFi.status() == WL_CONNECTED) {                                                      // Se estiver conectado à rede Wi-Fi
    digitalWrite(LED_WIFI_PIN, LOW);                                                        // Mantém o LED azul ACESO DIRETO (ativo em LOW no Super Mini)
  } else {                                                                                  // Enquanto estiver tentando conectar ao Wi-Fi
    unsigned long now = millis();                                                           // Captura tempo atual em milissegundos
    if (now - lastWifiLedMs >= 250) {                                                       // Alterna estado a cada 250 ms (piscagem visível)
      lastWifiLedMs = now;                                                                  // Atualiza temporizador do LED
      wifiLedBlinkState = !wifiLedBlinkState;                                               // Inverte estado (aceso <-> apagado)
      digitalWrite(LED_WIFI_PIN, wifiLedBlinkState ? LOW : HIGH);                           // LOW = acende LED azul, HIGH = apaga LED azul
    }
  }
}

// ====================================================================================================================================
// FUNÇÃO: forceDetachUartFromPins
// Encerra UART0, desacopla U0RXD/U0TXD na matriz ROM e habilita leitura digital pura no GPIO 20 (MENU) e saída 0V no GPIO 21 (Buzzer).
// ====================================================================================================================================
void forceDetachUartFromPins() {
  Serial.end();                                                                             // Encerra qualquer instância da UART0 nos pinos 20 e 21

  // 1. Libera GPIO 21 (Buzzer) como saída digital pura em 0 V (LOW)
  gpio_reset_pin((gpio_num_t)BUZZER_PIN);                                                   // Reseta IOMUX do GPIO 21 para função GPIO pura
  gpio_set_direction((gpio_num_t)BUZZER_PIN, GPIO_MODE_OUTPUT);                             // Define direção de saída digital nativa no driver ESP-IDF
  gpio_set_level((gpio_num_t)BUZZER_PIN, 0);                                                // Força nível lógico 0 (0 V) diretamente no registrador GPIO
  pinMode(BUZZER_PIN, OUTPUT);                                                              // Sincroniza estado com camada Arduino
  digitalWrite(BUZZER_PIN, LOW);                                                            // Garante 0 V contínuo no pino do buzzer (silêncio total)

  // 2. Desacopla o periférico UART0 RX do GPIO 20 e habilita buffer de entrada digital + pull-up interno
  esp_rom_gpio_connect_in_signal(GPIO_MATRIX_CONST_ONE_INPUT, U0RXD_IN_IDX, false);         // Desliga U0RXD do pino físico GPIO 20
  gpio_reset_pin((gpio_num_t)BTN_MENU_PIN);                                                 // Reseta IOMUX do GPIO 20 para função GPIO pura
  gpio_set_direction((gpio_num_t)BTN_MENU_PIN, GPIO_MODE_INPUT);                            // Habilita explicitamente o buffer de entrada digital (FUN_IE)
  gpio_input_enable((gpio_num_t)BTN_MENU_PIN);                                              // Força ativação do comparador de entrada no IO_MUX
  gpio_set_pull_mode((gpio_num_t)BTN_MENU_PIN, GPIO_PULLUP_ONLY);                           // Ativa resistor pull-up interno via driver ESP-IDF
  pinMode(BTN_MENU_PIN, INPUT_PULLUP);                                                      // Sincroniza camada Arduino
}

// ====================================================================================================================================
// FUNÇÃO: loadSavedAngles
// Restaura da memória Flash (NVS) a última posição em que o robô estava antes de ser desligado, respeitando limites mín/máx.
// ====================================================================================================================================
void loadSavedAngles() {
  prefs.begin("chrobo", true);                                                              // Abre namespace "chrobo" em modo somente leitura
  for (int i = 0; i < 6; i++) {                                                             // Percorre os 6 eixos
    char key[8];                                                                            // Chave individual ("s0".."s5")
    snprintf(key, sizeof(key), "s%d", i);                                                   // Formata nome da chave
    float saved = prefs.getFloat(key, HOME_ANGLE[i]);                                       // Lê último ângulo salvo (usa Home como padrão se nunca gravado)
    saved = constrain(saved, MIN_ANGLE[i], MAX_ANGLE[i]);                                   // Garante valor dentro dos limites mínimos e máximos (ex: S3 95..170)
    currentAngles[i] = saved;                                                               // Restaura posição atual rastreada sem mover o servo
    targetAngles[i]  = saved;                                                               // Mantém o alvo idêntico à posição em que o robô parou
  }
  prefs.end();                                                                              // Fecha acesso à Flash NVS
}

// ====================================================================================================================================
// FUNÇÃO: persistAnglesIfNeeded
// Salva os ângulos atuais na Flash NVS 600 ms após o término de qualquer movimento para manter a posição ao religar o sistema.
// ====================================================================================================================================
void persistAnglesIfNeeded(bool isMoving) {
  if (isMoving) {                                                                           // Enquanto algum servo ainda estiver se deslocando
    lastSaveMs = millis();                                                                  // Adia a gravação até o braço estabilizar na posição final
    return;
  }
  if (anglesDirty && (millis() - lastSaveMs >= 600)) {                                      // 600 ms após parar o movimento, grava a posição final na Flash
    prefs.begin("chrobo", false);                                                           // Abre namespace "chrobo" em modo leitura/escrita
    for (int i = 0; i < 6; i++) {                                                           // Salva os 6 ângulos estabilizados dentro dos limites
      char key[8];
      snprintf(key, sizeof(key), "s%d", i);
      prefs.putFloat(key, constrain(currentAngles[i], MIN_ANGLE[i], MAX_ANGLE[i]));
    }
    prefs.end();                                                                            // Fecha e efetiva gravação não-volátil
    anglesDirty = false;                                                                    // Limpa flag de pendência
  }
}

// ====================================================================================================================================
// FUNÇÃO: startWifiAttempt
// Inicia conexão assíncrona com a rede Wi-Fi correspondente ao índice 'index' da lista WIFI_LIST[].
// ====================================================================================================================================
void startWifiAttempt(int index) {
  currentWifiIndex = index % WIFI_COUNT;                                                    // Garante índice válido dentro do vetor de redes
  WiFi.disconnect(false);                                                                   // Encerra tentativa anterior mantendo interface STA ativa
  WiFi.begin(WIFI_LIST[currentWifiIndex].ssid, WIFI_LIST[currentWifiIndex].pass);           // Inicia conexão com SSID e senha cadastrados
  wifiAttemptMs = millis();                                                                 // Registra instante inicial desta tentativa
}

// ====================================================================================================================================
// FUNÇÃO: syncServoConfigs
// Sincroniza os vetores MIN_ANGLE[], MAX_ANGLE[] e HOME_ANGLE[] a partir das variáveis individuais definidas no topo do programa.
// ====================================================================================================================================
void syncServoConfigs() {
  MIN_ANGLE[0]  = constrain(MIN_SERVO_1_BASE,  0.0, 180.0);                                 // Eixo 01 (Base - GPIO 4)        -> Mínimo:   0°
  MAX_ANGLE[0]  = constrain(MAX_SERVO_1_BASE,  MIN_ANGLE[0], 180.0);                        // Eixo 01 (Base - GPIO 4)        -> Máximo: 180°

  MIN_ANGLE[1]  = constrain(MIN_SERVO_2_OMBRO, 0.0, 180.0);                                 // Eixo 02 (Ombro - GPIO 3)       -> Mínimo:   0°
  MAX_ANGLE[1]  = constrain(MAX_SERVO_2_OMBRO, MIN_ANGLE[1], 180.0);                        // Eixo 02 (Ombro - GPIO 3)       -> Máximo:  90°

  MIN_ANGLE[2]  = constrain(MIN_SERVO_3_COTOV, 0.0, 180.0);                                 // Eixo 03 (Cotovelo - GPIO 2)    -> Mínimo:  95°
  MAX_ANGLE[2]  = constrain(MAX_SERVO_3_COTOV, MIN_ANGLE[2], 180.0);                        // Eixo 03 (Cotovelo - GPIO 2)    -> Máximo: 170°

  MIN_ANGLE[3]  = constrain(MIN_SERVO_4_ROLL,  0.0, 180.0);                                 // Eixo 04 (Punho Roll - GPIO 1)  -> Mínimo:   0°
  MAX_ANGLE[3]  = constrain(MAX_SERVO_4_ROLL,  MIN_ANGLE[3], 180.0);                        // Eixo 04 (Punho Roll - GPIO 1)  -> Máximo: 180°

  MIN_ANGLE[4]  = constrain(MIN_SERVO_5_PITCH, 0.0, 180.0);                                 // Eixo 05 (Punho Pitch - GPIO 0) -> Mínimo:   0°
  MAX_ANGLE[4]  = constrain(MAX_SERVO_5_PITCH, MIN_ANGLE[4], 180.0);                        // Eixo 05 (Punho Pitch - GPIO 0) -> Máximo:  90°

  MIN_ANGLE[5]  = constrain(MIN_SERVO_6_GARRA, 0.0, 180.0);                                 // Eixo 06 (Garra - GPIO 5)       -> Mínimo:   0°
  MAX_ANGLE[5]  = constrain(MAX_SERVO_6_GARRA, MIN_ANGLE[5], 180.0);                        // Eixo 06 (Garra - GPIO 5)       -> Máximo:  85°

  HOME_ANGLE[0] = constrain(HOME_SERVO_1_BASE,  MIN_ANGLE[0], MAX_ANGLE[0]);                // Home Eixo 01 -> 90°
  HOME_ANGLE[1] = constrain(HOME_SERVO_2_OMBRO, MIN_ANGLE[1], MAX_ANGLE[1]);                // Home Eixo 02 ->  0°
  HOME_ANGLE[2] = constrain(HOME_SERVO_3_COTOV, MIN_ANGLE[2], MAX_ANGLE[2]);                // Home Eixo 03 -> 95°
  HOME_ANGLE[3] = constrain(HOME_SERVO_4_ROLL,  MIN_ANGLE[3], MAX_ANGLE[3]);                // Home Eixo 04 -> 90°
  HOME_ANGLE[4] = constrain(HOME_SERVO_5_PITCH, MIN_ANGLE[4], MAX_ANGLE[4]);                // Home Eixo 05 -> 80°
  HOME_ANGLE[5] = constrain(HOME_SERVO_6_GARRA, MIN_ANGLE[5], MAX_ANGLE[5]);                // Home Eixo 06 -> 80°
}

// ====================================================================================================================================
// FUNÇÃO: writeServoAngle
// Converte um ângulo em graus (MIN_ANGLE a MAX_ANGLE) para ciclo de trabalho PWM de 14 bits e escreve no hardware LEDC do pino.
// ====================================================================================================================================
void writeServoAngle(int jointIndex, float angle) {
  if (!operationScreenReady || !servoAttached[jointIndex]) return;                          // Impede qualquer pulso se o servo ainda não estiver habilitado
  float safeAngle = constrain(angle, MIN_ANGLE[jointIndex], MAX_ANGLE[jointIndex]);         // Trava rígida nos limites mín/máx do eixo
  float pulseUs = SERVO_MIN_US + (safeAngle / 180.0) * (SERVO_MAX_US - SERVO_MIN_US);       // Mapeia o ângulo linearmente para microssegundos
  uint32_t maxDuty = (1 << PWM_RES) - 1;                                                    // Calcula o valor inteiro máximo do timer de 14 bits (16383)
  uint32_t duty = (uint32_t)((pulseUs / 20000.0) * maxDuty);                                // Converte largura de pulso dentro do período de 20000 us em duty cycle
  ledcWrite(SERVO_PINS[jointIndex], duty);                                                  // Escreve o sinal PWM diretamente no periférico LEDC do pino
}

// ====================================================================================================================================
// FUNÇÃO: commandSingleJoint
// Move APENAS o eixo especificado partindo da última posição salva, bloqueando qualquer valor fora de [MIN_ANGLE, MAX_ANGLE].
// ====================================================================================================================================
void commandSingleJoint(int jointIndex, float newAngle) {
  if (!operationScreenReady || jointIndex < 0 || jointIndex > 5) return;                    // Valida estado operacional e índice da junta
  syncServoConfigs();                                                                       // Sincroniza limites mínimos e máximos de segurança
  float safeTarget = constrain(newAngle, MIN_ANGLE[jointIndex], MAX_ANGLE[jointIndex]);     // Impossibilita alvo fora do intervalo permitido

  if (!servoAttached[jointIndex]) {                                                         // Primeira energização deste eixo após ligar o ESP32-C3 Super Mini
    ledcAttachChannel(SERVO_PINS[jointIndex], PWM_FREQ, PWM_RES, jointIndex);               // Anexa somente este pino ao canal LEDC (0..5)
    servoAttached[jointIndex] = true;                                                       // Marca que este eixo agora possui pulso PWM ativo
    currentAngles[jointIndex] = constrain(currentAngles[jointIndex], MIN_ANGLE[jointIndex], MAX_ANGLE[jointIndex]);
    writeServoAngle(jointIndex, currentAngles[jointIndex]);                                 // Mantém inicialmente o ângulo exato restaurado da Flash NVS
    motionClockStarted = false;                                                             // Reinicia referência de tempo para evitar salto no primeiro passo
  }
  targetAngles[jointIndex] = safeTarget;                                                    // Caminha suavemente na velocidade configurada até o novo alvo
  anglesDirty = true;                                                                       // Agenda gravação da nova posição na memória Flash NVS
  lastSaveMs = millis();                                                                    // Reinicia temporizador de gravação
}

// ====================================================================================================================================
// FUNÇÃO: setTargetAngles
// Define novos ângulos alvo para todas as 6 juntas (usado em Home simultâneo, IK 3D, Receitas ou envio global).
// ====================================================================================================================================
void setTargetAngles(float a0, float a1, float a2, float a3, float a4, float a5) {
  float raw[6] = {a0, a1, a2, a3, a4, a5};                                                  // Agrupa os parâmetros recebidos em um vetor temporário
  for (int i = 0; i < 6; i++) {                                                             // Itera sobre cada uma das 6 juntas do manipulador
    commandSingleJoint(i, raw[i]);                                                          // Aplica limites individuais e caminha suavemente para o novo destino
  }
}

// ====================================================================================================================================
// FUNÇÃO: beepBlockingTest
// Emite um bip curto de confirmação (180 ms) no pino GPIO 21 e garante retorno imediato para 0 V (LOW).
// ====================================================================================================================================
void beepBlockingTest(unsigned long durationMs) {
  unsigned long start = millis();                                                           // Registra instante inicial do teste sonoro
  while (millis() - start < durationMs) {                                                   // Gera onda quadrada de ~2000 Hz (250 us HIGH / 250 us LOW)
    digitalWrite(BUZZER_PIN, HIGH);                                                         // Nível alto 3.3V na GPIO 21
    delayMicroseconds(250);                                                                 // Meio período (250 us)
    digitalWrite(BUZZER_PIN, LOW);                                                          // Nível baixo 0V na GPIO 21
    delayMicroseconds(250);                                                                 // Meio período (250 us)
  }
  digitalWrite(BUZZER_PIN, LOW);                                                            // Garante pino em 0V ao finalizar
}

// ====================================================================================================================================
// FUNÇÃO: updateHomeBuzzer
// Gera aviso sonoro audível na GPIO 21 enquanto os servos estiverem buscando a posição Home e mantém 0 V (LOW) fora dela.
// ====================================================================================================================================
void updateHomeBuzzer() {
  if (movingToHome) {                                                                       // Enquanto a rotina de busca da posição Home estiver em execução
    unsigned long nowMs = millis();                                                         // Captura tempo atual em milissegundos
    if (nowMs - lastBeepMs >= 160) {                                                        // Alterna entre bip (160 ms) e silêncio (160 ms)
      lastBeepMs = nowMs;                                                                   // Atualiza temporizador do bip
      beepGateOpen = !beepGateOpen;                                                         // Alterna fase audível / pausa
      if (!beepGateOpen) {                                                                  // Se entrou na pausa do bip
        buzzerPinState = false;                                                             // Garante nível baixo
        digitalWrite(BUZZER_PIN, LOW);                                                      // Silencia pino GPIO 21
      }
    }

    if (beepGateOpen) {                                                                     // Durante a fase audível do bip
      unsigned long nowUs = micros();                                                       // Captura tempo em microssegundos
      if (nowUs - lastToneUs >= 227) {                                                      // Alterna a cada 227 us -> onda quadrada de ~2200 Hz audível
        lastToneUs = nowUs;                                                                 // Atualiza referência de meia-onda
        buzzerPinState = !buzzerPinState;                                                   // Inverte nível lógico (HIGH <-> LOW)
        digitalWrite(BUZZER_PIN, buzzerPinState ? HIGH : LOW);                              // Aciona diretamente o pino GPIO 21 sem conflitar com LEDC
      }
    }
  } else {                                                                                  // Quando não está buscando a posição Home
    beepGateOpen = false;                                                                   // Mantém janela fechada
    buzzerPinState = false;                                                                 // Reseta estado lógico
    digitalWrite(BUZZER_PIN, LOW);                                                          // Reforça continuamente 0 V (LOW) no GPIO 21
  }
}

// ====================================================================================================================================
// FUNÇÃO: publishStatus
// Envia via MQTT um pacote JSON com modo, rede Wi-Fi, ângulos em tempo real (incluindo alterações pelos botões) e alertas.
// ====================================================================================================================================
void publishStatus(const char* alertMsg = "") {
  if (!mqttClient.connected()) return;                                                      // Aborta o envio caso o cliente MQTT esteja desconectado
  StaticJsonDocument<512> doc;                                                              // Aloca documento JSON estático de 512 bytes na memória stack
  doc["mode"] = currentMode;                                                                // Insere o modo de operação atual (AGUARDANDO, HOME, MENU LOC, etc.)
  doc["wifi"] = WIFI_LIST[currentWifiIndex].ssid;                                           // Informa ao aplicativo qual das redes Wi-Fi está conectada
  doc["source"] = (selectedServoMenu >= 0 || movingToHome) ? "hardware" : "system";         // Sinaliza origem física para sincronia imediata
  doc["state"] = (int)recipeState;                                                          // Insere o código numérico do estado da máquina de receitas
  doc["step"] = currentStepIndex;                                                           // Insere o índice do passo atual em execução
  doc["speed"] = moveSpeedDegPerSec;                                                        // Insere a velocidade angular ativa no momento (°/s)
  doc["alert"] = alertMsg;                                                                  // Insere mensagem de alerta (vazia se operação normal)

  JsonArray arr = doc.createNestedArray("angles");                                          // Cria array JSON com os ângulos atuais das 6 juntas
  JsonArray tgt = doc.createNestedArray("targets");                                         // Cria array JSON com os ângulos alvo (para atualização instantânea)
  for (int i = 0; i < 6; i++) {                                                             // Percorre todas as juntas
    float reportedAngle = (selectedServoMenu == i) ? targetAngles[i] : currentAngles[i];    // Reflete imediatamente o clique no botão físico
    arr.add(round(reportedAngle * 10.0) / 10.0);                                            // Adiciona ângulo atual/selecionado arredondado para 1 casa decimal
    tgt.add(round(targetAngles[i] * 10.0) / 10.0);                                          // Adiciona alvo exato de cada servo
  }

  char buffer[512];                                                                         // Buffer de caracteres para serialização da string JSON
  serializeJson(doc, buffer);                                                               // Converte a estrutura JSON em texto formatado
  mqttClient.publish(TOPIC_STATUS, buffer);                                                 // Publica a mensagem de telemetria no tópico de status MQTT
}

// ====================================================================================================================================
// FUNÇÃO: startSafeHomeSearch
// Faz TODOS os 6 servos buscarem a posição Home AO MESMO TEMPO na menor velocidade (10 °/s) quando acionado por + e - juntos ou App.
// ====================================================================================================================================
void startSafeHomeSearch(const char* msg) {
  if (!operationScreenReady) return;                                                        // Impede execução fora da tela de operação
  syncServoConfigs();                                                                       // Sincroniza ângulos Home e limites mínimos/máximos
  selectedServoMenu = -1;                                                                   // Fecha o menu local caso estivesse aberto
  recipeState = REC_STOPPED;                                                                // Interrompe qualquer receita em andamento
  currentMode = "HOME";                                                                     // Exibe modo HOME na tela de operação e no aplicativo
  moveSpeedDegPerSec = HOME_MIN_SPEED;                                                      // Trava na menor velocidade segura (10.0 °/s)
  movingToHome = true;                                                                      // Ativa aviso sonoro no Buzzer (GPIO 21) durante toda a busca
  homeStartMs = millis();                                                                   // Marca início da busca Home (garante janela mínima de bip)
  beepGateOpen = true;                                                                      // Inicia primeiro bip imediatamente ao acionar Home
  lastBeepMs = homeStartMs;                                                                 // Sincroniza temporizador do bip

  setTargetAngles(HOME_ANGLE[0], HOME_ANGLE[1], HOME_ANGLE[2],                              // Caminha suavemente até Home (90, 0, 95, 90, 80, 80) a 10 °/s
                  HOME_ANGLE[3], HOME_ANGLE[4], HOME_ANGLE[5]);
  publishStatus(msg);                                                                       // Publica início da busca simultânea do Home
}

// ====================================================================================================================================
// FUNÇÃO: applyRecipeStep
// Carrega os 6 ângulos e a velocidade angular individual (°/s) de um passo específico da receita para execução imediata.
// ====================================================================================================================================
void applyRecipeStep(int stepIdx) {
  if (stepIdx < 0 || stepIdx >= totalRecipeSteps) return;                                   // Protege contra acesso fora dos limites do vetor de passos
  movingToHome = false;                                                                     // Garante buzzer desligado durante receitas
  moveSpeedDegPerSec = constrain(recipe[stepIdx].speedDegPerSec, 10.0, 180.0);              // Aplica a velocidade específica gravada neste passo
  setTargetAngles(recipe[stepIdx].angles[0], recipe[stepIdx].angles[1],                     // Carrega os 6 ângulos alvo gravados neste passo
                  recipe[stepIdx].angles[2], recipe[stepIdx].angles[3],
                  recipe[stepIdx].angles[4], recipe[stepIdx].angles[5]);
}

// ====================================================================================================================================
// FUNÇÃO: advanceMenuAxis
// Avança de forma cíclica pelos 6 servos: Tela Normal (-1) -> S1 (0) -> S2 (1) -> S3 (2) -> S4 (3) -> S5 (4) -> S6 (5) -> Tela Normal (-1).
// ====================================================================================================================================
void advanceMenuAxis() {
  selectedServoMenu++;                                                                      // Avança para o próximo eixo
  if (selectedServoMenu > 5) {                                                              // Após o Eixo 06 (Garra)
    selectedServoMenu = -1;                                                                 // Retorna à tela de operação normal
    currentMode = "MANUAL";                                                                 // Restaura modo padrão
  } else {                                                                                  // Eixos S1 (0) a S6 (5)
    currentMode = "MENU LOC";                                                               // Ativa modo de ajuste local
  }
  lastOledMs = 0;                                                                           // Atualiza o display OLED imediatamente
  publishStatus("");                                                                        // Sincroniza aplicativo
}

// ====================================================================================================================================
// FUNÇÃO: initButtonsAndLed
// Configura o LED azul onboard (GPIO 8) e os 3 botões digitais: MENU (GPIO 20), INCREMENTA + (GPIO 9) e DECREMENTA - (GPIO 10).
// ====================================================================================================================================
void initButtonsAndLed() {
  gpio_reset_pin((gpio_num_t)LED_WIFI_PIN);                                                 // Configura GPIO 8 como saída para o LED azul onboard
  pinMode(LED_WIFI_PIN, OUTPUT);                                                            // Define modo saída
  digitalWrite(LED_WIFI_PIN, HIGH);                                                         // Inicia apagado (HIGH) antes de começar a piscar buscando Wi-Fi

  // Reforça configuração de entrada digital pura no GPIO 20 (MENU)
  esp_rom_gpio_connect_in_signal(GPIO_MATRIX_CONST_ONE_INPUT, U0RXD_IN_IDX, false);
  gpio_reset_pin((gpio_num_t)BTN_MENU_PIN);
  gpio_set_direction((gpio_num_t)BTN_MENU_PIN, GPIO_MODE_INPUT);
  gpio_input_enable((gpio_num_t)BTN_MENU_PIN);
  gpio_set_pull_mode((gpio_num_t)BTN_MENU_PIN, GPIO_PULLUP_ONLY);
  pinMode(BTN_MENU_PIN, INPUT_PULLUP);

  gpio_reset_pin((gpio_num_t)BTN_PLUS_PIN);                                                 // Libera GPIO 9 de funções alternativas
  gpio_set_direction((gpio_num_t)BTN_PLUS_PIN, GPIO_MODE_INPUT);
  gpio_set_pull_mode((gpio_num_t)BTN_PLUS_PIN, GPIO_PULLUP_ONLY);
  pinMode(BTN_PLUS_PIN, INPUT_PULLUP);

  gpio_reset_pin((gpio_num_t)BTN_MINUS_PIN);                                                // Libera GPIO 10 de funções alternativas
  gpio_set_direction((gpio_num_t)BTN_MINUS_PIN, GPIO_MODE_INPUT);
  gpio_set_pull_mode((gpio_num_t)BTN_MINUS_PIN, GPIO_PULLUP_ONLY);
  pinMode(BTN_MINUS_PIN, INPUT_PULLUP);
}

// ====================================================================================================================================
// FUNÇÃO: adjustSelectedServo
// Incrementa (+deltaDeg) ou decrementa (-deltaDeg) o ângulo APENAS do servo selecionado, travando estritamente entre MIN_ANGLE e MAX_ANGLE.
// ====================================================================================================================================
void adjustSelectedServo(float deltaDeg) {
  if (!operationScreenReady) return;                                                        // Ignora se ainda estiver na tela inicial
  if (selectedServoMenu < 0 || selectedServoMenu > 5) {                                     // Se o usuário apertar + ou - antes de abrir o MENU
    selectedServoMenu = 0;                                                                  // Seleciona o primeiro servo (S1)
  }
  syncServoConfigs();                                                                       // Garante limites atualizados (ex: S3 entre 95° e 170°)
  movingToHome = false;                                                                     // Desativa busca Home ao assumir ajuste manual local
  recipeState = REC_STOPPED;                                                                // Interrompe receita ativa
  currentMode = "MENU LOC";                                                                 // Atualiza modo exibido no display e no aplicativo
  int idx = selectedServoMenu;                                                              // Obtém índice da junta selecionada (0 a 5)

  // Impossibilita ajustar ou ultrapassar os limites mínimo e máximo configurados para este eixo
  float currentTarget = constrain(targetAngles[idx], MIN_ANGLE[idx], MAX_ANGLE[idx]);
  float nextVal = constrain(currentTarget + deltaDeg, MIN_ANGLE[idx], MAX_ANGLE[idx]);
  targetAngles[idx] = nextVal;                                                              // Atualiza imediatamente o valor limitado no display OLED

  commandSingleJoint(idx, nextVal);                                                         // Aciona APENAS este eixo selecionado (os demais ficam parados)
  lastOledMs = 0;                                                                           // Atualiza imediatamente o display OLED
  lastTeleMs = millis();                                                                    // Atualiza timestamp de telemetria
  publishStatus("");                                                                        // Envia instantaneamente o novo ângulo para o aplicativo Web
}

// ====================================================================================================================================
// FUNÇÃO: handleButtonsMenu
// Gerencia os botões MENU (GPIO 20), INCREMENTA + (GPIO 9), DECREMENTA - (GPIO 10) e atalho HOME (+ e - juntos na menor velocidade).
// ====================================================================================================================================
void handleButtonsMenu() {
  if (!operationScreenReady) return;                                                        // Só opera quando a tela de operação estiver ativa

  int menuNow   = readMenuPinRaw();                                                         // Lê diretamente o registrador GPIO_IN_REG do GPIO 20
  bool plusNow  = (gpio_get_level((gpio_num_t)BTN_PLUS_PIN) == 1);                          // Lê diretamente registrador físico GPIO 9  (LOW = pressionado)
  bool minusNow = (gpio_get_level((gpio_num_t)BTN_MINUS_PIN) == 1);                         // Lê diretamente registrador físico GPIO 10 (LOW = pressionado)
  unsigned long now = millis();                                                             // Captura timestamp atual em milissegundos

  // 1. INCREMENTA (GPIO 9) + DECREMENTA (GPIO 10) pressionados juntos -> Todos os servos vão para HOME na menor velocidade (10 °/s)
  if (plusNow == LOW && minusNow == LOW && (now - btnPressMs > 300)) {
    btnPressMs = now;                                                                       // Registra instante do comando
    startSafeHomeSearch("Todos os servos buscando HOME (10/s)...");                         // Inicia busca simultânea do Home (10 °/s) + Buzzer GPIO 21
    lastPlusState  = plusNow;                                                               // Atualiza estados anteriores dos botões
    lastMinusState = minusNow;                                                              // Evita disparo duplicado ao soltar
    return;                                                                                 // Encerra ciclo de leitura atual
  }

  // 2. Botão MENU (GPIO 20) -> Detecta transição para nível oposto ao repouso e navega S1 -> S2 -> S3 -> S4 -> S5 -> S6 -> Normal
  int activeMenuLevel = (menuIdleLevel == 1) ? 0 : 1;                                       // Nível ativo oposto ao nível de repouso medido no boot
  if (menuNow == activeMenuLevel && lastMenuLevel != activeMenuLevel && (now - menuPressMs > 160)) {
    menuPressMs = now;                                                                      // Registra timestamp exclusivo do botão MENU
    advanceMenuAxis();                                                                      // Transita: Tela Normal -> S1 -> S2 -> S3 -> S4 -> S5 -> S6 -> Normal
  }

  // 3. Botão INCREMENTA (GPIO 9) -> Aumenta o valor do ângulo do servo selecionado (+1° toque / +5° contínuo) até MAX_ANGLE
  if (plusNow == LOW && minusNow == HIGH) {
    if (lastPlusState == HIGH && (now - btnPressMs > 80)) {                                 // Primeiro toque curto (debounce 80 ms)
      btnPressMs = now;                                                                     // Marca início do toque
      lastRepeatMs = now;                                                                   // Marca início da contagem de repetição
      adjustSelectedServo(+1.0);                                                            // Aumenta +1 grau (travado em MAX_ANGLE)
    } else if ((now - btnPressMs > 450) && (now - lastRepeatMs > 100)) {                    // Se mantido pressionado por mais de 450 ms
      lastRepeatMs = now;                                                                   // Atualiza temporizador de repetição (10 Hz)
      adjustSelectedServo(+5.0);                                                            // Aumenta continuamente de +5 em +5 graus (travado em MAX_ANGLE)
    }
  }

  // 4. Botão DECREMENTA (GPIO 10) -> Diminui o valor do ângulo do servo selecionado (-1° toque / -5° contínuo) até MIN_ANGLE
  if (minusNow == LOW && plusNow == HIGH) {
    if (lastMinusState == HIGH && (now - btnPressMs > 80)) {                                // Primeiro toque curto (debounce 80 ms)
      btnPressMs = now;                                                                     // Marca início do toque
      lastRepeatMs = now;                                                                   // Marca início da contagem de repetição
      adjustSelectedServo(-1.0);                                                            // Diminui -1 grau (travado em MIN_ANGLE, ex: 95° em S3)
    } else if ((now - btnPressMs > 450) && (now - lastRepeatMs > 100)) {                    // Se mantido pressionado por mais de 450 ms
      lastRepeatMs = now;                                                                   // Atualiza temporizador de repetição (10 Hz)
      adjustSelectedServo(-5.0);                                                            // Diminui continuamente de -5 em -5 graus (travado em MIN_ANGLE)
    }
  }

  lastMenuLevel  = menuNow;                                                                 // Salva leitura atual do GPIO 20 para o próximo ciclo
  lastPlusState  = plusNow;                                                                 // Salva estado atual do botão + para o próximo ciclo
  lastMinusState = minusNow;                                                                // Salva estado atual do botão - para o próximo ciclo
}

// ====================================================================================================================================
// FUNÇÃO: showSplashScreen
// Exibe a tela inicial "CHRobo V02" e "By Design CH.Santos" no display OLED por 3 segundos enquanto mantém o LED azul piscando.
// ====================================================================================================================================
void showSplashScreen() {
  display.clearDisplay();                                                                   // Limpa completamente o buffer gráfico do display OLED
  display.setTextColor(SSD1306_WHITE);                                                      // Define cor monocromática ativa (branco/azul)
  display.setTextSize(2);                                                                   // Define fonte ampliada para destaque do título
  display.setCursor(4, 16);                                                                 // Posiciona centralizado na área superior
  display.print("CHRobo V02");                                                              // Exibe o nome do sistema atualizado
  display.drawLine(10, 38, 118, 38, SSD1306_WHITE);                                         // Desenha linha decorativa separadora
  display.setTextSize(1);                                                                   // Define fonte menor padrão (6x8 pixels)
  display.setCursor(7, 54);                                                                 // Posiciona na última linha da tela
  display.print("By Design CH.Santos");                                                     // Exibe assinatura do autor
  display.display();                                                                        // Transfere imagem para o display OLED físico

  unsigned long splashStart = millis();                                                     // Aguarda 3 segundos sem bloquear a piscagem do LED azul Wi-Fi
  while (millis() - splashStart < 3000) {
    updateWifiLed();                                                                        // Mantém LED azul (GPIO 8) piscando ou aceso direto se já conectou
    delay(10);                                                                              // Pequeno intervalo cooperativo sem PWM nos servos
  }
}

// ====================================================================================================================================
// FUNÇÃO: calculateInverseKinematics
// Cinemática Inversa 3D atualizada: L1 = 13.0 cm, L2 = 11.0 cm, L3 = 6.0 cm, L4 = 10.0 cm (alcance dos elos = 17.0 cm).
// ====================================================================================================================================
bool calculateInverseKinematics(float x, float y, float z, float pitchDeg, float rollDeg, float gripDeg) {
  syncServoConfigs();                                                                       // Sincroniza os limites mínimos e máximos antes da validação IK
  float baseRad = atan2(y, x);                                                              // Calcula o ângulo azimutal da base no plano horizontal XY (radianos)
  float baseDeg = degrees(baseRad) + 90.0;                                                  // Converte para graus e centraliza o eixo frontal em 90 graus
  float rTotal = sqrt(x * x + y * y);                                                       // Calcula a distância radial horizontal da origem até a ponta da garra
  float pitchRad = radians(pitchDeg);                                                       // Converte o ângulo de inclinação desejado da garra para radianos
  float rWrist = rTotal - L4_WRIST * cos(pitchRad);                                         // Subtrai a projeção horizontal do punho (10.0 cm) para achar o pulso
  float zWrist = (z - L1_BASE_H) - L4_WRIST * sin(pitchRad);                                // Subtrai altura da base (13.0 cm) e projeção vertical do punho
  float dSq = rWrist * rWrist + zWrist * zWrist;                                            // Calcula o quadrado da distância direta entre o ombro e o pulso
  float d = sqrt(dSq);                                                                      // Calcula a distância euclidiana direta entre ombro e pulso (cm)
  float maxReach = L2_SHOULDER + L3_ELBOW;                                                  // Alcance máximo estendido dos elos principais = 17,0 cm (11 + 6 cm)
  float minReach = fabs(L2_SHOULDER - L3_ELBOW) + 1.0;                                      // Raio mínimo de operação = 6,0 cm (|11 - 6| + 1 cm)

  if (d > maxReach || d < minReach || rWrist < 0.0) {                                       // Verifica se o ponto solicitado está dentro dos 17 cm alcançáveis
    publishStatus("ERRO: Coordenada fora do alcance (17 cm)!");                             // Dispara alerta imediato para a interface web via MQTT
    return false;                                                                           // Retorna falso abortando qualquer movimentação insegura
  }

  float cosElbow = constrain((dSq - L2_SHOULDER * L2_SHOULDER - L3_ELBOW * L3_ELBOW) / (2.0 * L2_SHOULDER * L3_ELBOW), -1.0, 1.0);    // Lei dos Cossenos
  float elbowRad = acos(cosElbow);                                                          // Calcula o ângulo interno do cotovelo em radianos
  float alpha = atan2(zWrist, rWrist);                                                      // Calcula o ângulo de elevação da linha direta ombro-pulso
  float cosBeta = constrain((dSq + L2_SHOULDER * L2_SHOULDER - L3_ELBOW * L3_ELBOW) / (2.0 * L2_SHOULDER * d), -1.0, 1.0);    // Lei dos Cossenos ombro
  float beta = acos(cosBeta);                                                               // Calcula o ângulo interno entre o elo do ombro e a linha ombro-pulso
  float shoulderRad = alpha + beta;                                                         // Soma os ângulos para obter a elevação absoluta do ombro

  float shoulderDeg = degrees(shoulderRad);                                                 // Converte o ângulo calculado do ombro de radianos para graus
  float elbowDeg = 180.0 - degrees(elbowRad);                                               // Mapeia o ângulo interno do cotovelo para a geometria mecânica do servo
  float wristPitchDeg = 90.0 + pitchDeg - (shoulderDeg - 90.0) + (90.0 - elbowDeg);         // Compensa automaticamente a inclinação do punho

  if (baseDeg < MIN_ANGLE[0] || baseDeg > MAX_ANGLE[0] ||                                   // Verifica se o ângulo da base excede os limites de segurança
      shoulderDeg < MIN_ANGLE[1] || shoulderDeg > MAX_ANGLE[1] ||                           // Verifica se o ângulo do ombro excede os limites de segurança (0..90°)
      elbowDeg < MIN_ANGLE[2] || elbowDeg > MAX_ANGLE[2] ||                                 // Verifica se o ângulo do cotovelo excede os limites (95..170°)
      rollDeg < MIN_ANGLE[3] || rollDeg > MAX_ANGLE[3] ||                                   // Verifica se o ângulo de roll excede os limites de segurança (0..180°)
      wristPitchDeg < MIN_ANGLE[4] || wristPitchDeg > MAX_ANGLE[4] ||                       // Verifica se a compensação do punho excede os limites (0..90°)
      gripDeg < MIN_ANGLE[5] || gripDeg > MAX_ANGLE[5]) {                                   // Verifica se a garra excede os limites (0..85°)
    publishStatus("ALERTA: Limite articular atingido no calculo IK!");                      // Notifica o usuário que o movimento ultrapassaria o limite mecânico
    return false;                                                                           // Cancela a atualização de trajetória protegendo os servomotores
  }

  movingToHome = false;                                                                     // Garante buzzer desligado em movimentos IK 3D
  setTargetAngles(baseDeg, shoulderDeg, elbowDeg, rollDeg, wristPitchDeg, gripDeg);         // Aplica todos os 6 ângulos calculados aos alvos
  publishStatus("");                                                                        // Limpa mensagens de alerta anteriores confirmando cálculo válido
  return true;                                                                              // Retorna verdadeiro indicando sucesso na cinemática inversa
}

// ====================================================================================================================================
// FUNÇÃO: mqttCallback
// Processa mensagens JSON recebidas do aplicativo somente após a tela de operação estar ativa.
// ====================================================================================================================================
void mqttCallback(char* topic, byte* payload, unsigned int length) {
  if (!operationScreenReady) return;                                                        // Ignora comandos enquanto estiver na tela de apresentação
  StaticJsonDocument<4096> doc;                                                             // Aloca buffer JSON de 4 KB capaz de comportar receitas de até 20 passos
  if (deserializeJson(doc, payload, length)) return;                                        // Faz parsing do JSON e ignora pacotes malformados

  const char* cmd = doc["cmd"];                                                             // Extrai o campo identificador do tipo de comando recebido
  if (!cmd) return;                                                                         // Encerra se o campo obrigatório "cmd" estiver ausente

  if (strcmp(cmd, "home") == 0) {                                                           // Comando remoto explícito do App para buscar posição Home
    startSafeHomeSearch("Todos os servos buscando HOME (10/s)...");                         // Inicia busca simultânea do Home (10 °/s) + Buzzer GPIO 21
    return;                                                                                 // Encerra processamento (mantém velocidade mínima travada)
  }

  if (doc.containsKey("speed")) {                                                           // Para demais comandos, aplica velocidade solicitada
    moveSpeedDegPerSec = constrain((float)doc["speed"], 10.0, 180.0);                       // Limita velocidade entre 10 e 180 graus/segundo
  }

  if (strcmp(cmd, "manual") == 0) {                                                         // Comando de controle direto junta a junta (Aba 1 do App)
    selectedServoMenu = -1;                                                                 // Fecha menu local se aberto
    movingToHome = false;                                                                   // Garante buzzer desligado
    currentMode = "MANUAL";                                                                 // Atualiza indicador de modo para exibição no display OLED
    recipeState = REC_STOPPED;                                                              // Interrompe qualquer receita em andamento por segurança
    JsonArray a = doc["angles"];                                                            // Extrai o vetor com os 6 ângulos enviados pelos sliders
    int singleJoint = doc["joint"] | -1;                                                    // Índice do eixo mexido no slider (-1 se botão "Enviar Todos")
    if (a.size() == 6) {                                                                    // Valida se exatamente 6 valores foram recebidos
      if (singleJoint >= 0 && singleJoint <= 5) {                                           // Se mexeu em UM slider específico, aciona APENAS aquele eixo!
        commandSingleJoint(singleJoint, (float)a[singleJoint]);                             // Não energiza nem desloca os outros 5 eixos (travado em MIN/MAX)
      } else {                                                                              // Se clicou em "Enviar Todos os 6 Eixos"
        setTargetAngles(a[0], a[1], a[2], a[3], a[4], a[5]);                                // Aplica os 6 eixos (cada um travado em seu MIN/MAX)
      }
    }
  }
  else if (strcmp(cmd, "ik") == 0) {                                                        // Comando de posicionamento cartesiano via Cinemática Inversa
    selectedServoMenu = -1;                                                                 // Fecha menu local se aberto
    currentMode = "IK 3D";                                                                  // Atualiza indicador de modo para Cinemática Inversa
    recipeState = REC_STOPPED;                                                              // Interrompe receitas ativas
    calculateInverseKinematics(doc["x"] | 12.0, doc["y"] | 0.0, doc["z"] | 18.0,            // Executa solver analítico 3D (L1=13, L2=11, L3=6, L4=10)
                               doc["pitch"] | 0.0, doc["roll"] | 90.0, doc["grip"] | 80.0);
  }
  else if (strcmp(cmd, "recipe_load") == 0) {                                               // Comando para carregar passos com ângulos, velocidade e espera
    syncServoConfigs();                                                                     // Garante limites atualizados ao carregar passos da receita
    JsonArray steps = doc["steps"];                                                         // Extrai o array JSON contendo os passos programados
    totalRecipeSteps = min((int)steps.size(), MAX_STEPS);                                   // Limita a quantidade de passos ao máximo permitido (20 passos)
    for (int i = 0; i < totalRecipeSteps; i++) {                                            // Itera sobre cada passo recebido no JSON
      JsonArray a = steps[i]["angles"];                                                     // Extrai os 6 ângulos gravados para o passo i
      for (int j = 0; j < 6; j++) {                                                         // Copia e valida cada um dos 6 eixos dentro de [MIN_ANGLE, MAX_ANGLE]
        recipe[i].angles[j] = constrain((float)a[j], MIN_ANGLE[j], MAX_ANGLE[j]);
      }
      float stepSpd = steps[i]["speed"] | moveSpeedDegPerSec;                               // Extrai velocidade individual do passo (ou usa padrão atual)
      recipe[i].speedDegPerSec = constrain(stepSpd, 10.0, 180.0);                           // Valida e armazena velocidade específica deste movimento (°/s)
      recipe[i].delayMs = steps[i]["delay"] | 0;                                            // Armazena tempo de espera em ms (0 = fluxo contínuo sem pausa)
    }
    recipeLoop = doc["loop"] | false;                                                       // Define se a receita deve rodar em ciclo contínuo
    currentStepIndex = 0;                                                                   // Reinicia o ponteiro para o primeiro passo da sequência
    currentMode = "RECEITA";                                                                // Atualiza modo no OLED
    if ((doc["autostart"] | false) && totalRecipeSteps > 0) {                               // Verifica se o usuário solicitou início imediato (Play)
      selectedServoMenu = -1;                                                               // Fecha menu local se aberto
      recipeState = REC_MOVING;                                                             // Inicia a máquina de estados no estado de movimentação
      applyRecipeStep(0);                                                                   // Carrega ângulos e velocidade do primeiro passo (índice 0)
    }
    publishStatus("Receita carregada com sucesso.");                                        // Confirma recebimento da receita para o aplicativo web
  }
  else if (strcmp(cmd, "recipe_ctrl") == 0) {                                               // Comando de controle de reprodução (Play, Pause, Stop, Loop)
    const char* action = doc["action"];                                                     // Extrai a ação solicitada ("play", "pause", "stop", "loop")
    if (!action) return;                                                                    // Ignora se ação não especificada
    if (doc.containsKey("loop")) recipeLoop = doc["loop"];                                  // Atualiza configuração de repetição contínua em tempo real
    if (strcmp(action, "play") == 0 && totalRecipeSteps > 0) {                              // Se comando for PLAY e houver passos na memória
      selectedServoMenu = -1;                                                               // Fecha menu local se aberto
      currentMode = "RECEITA";                                                              // Garante modo RECEITA ativo
      if (recipeState == REC_STOPPED) currentStepIndex = 0;                                 // Se estava parado, reinicia do passo zero
      recipeState = REC_MOVING;                                                             // Coloca a máquina de estados em movimento
      applyRecipeStep(currentStepIndex);                                                    // Aplica ângulos e velocidade individual do passo corrente
    }
    else if (strcmp(action, "pause") == 0) {                                                // Se comando for PAUSE
      if (recipeState == REC_MOVING || recipeState == REC_WAITING) {                        // Verifica se a receita estava em andamento
        recipeState = REC_PAUSED;                                                           // Congela a máquina de estados preservando o passo atual
      }
    }
    else if (strcmp(action, "stop") == 0) {                                                 // Se comando for STOP
      recipeState = REC_STOPPED;                                                            // Interrompe a execução da receita
      currentStepIndex = 0;                                                                 // Reseta o índice de passos para zero
      for (int i = 0; i < 6; i++) targetAngles[i] = currentAngles[i];                       // Trava os alvos na posição exata onde o braço parou
    }
    publishStatus("");                                                                      // Envia atualização imediata de estado ao aplicativo
  }
}

// ====================================================================================================================================
// FUNÇÃO: updateContinuousMotion
// Executa interpolação linear contínua (100 Hz / 10 ms) sem saltos ou disparos de velocidade na inicialização.
// ====================================================================================================================================
bool updateContinuousMotion() {
  if (!operationScreenReady) return false;                                                  // Bloqueia qualquer movimento fora da tela de operação

  unsigned long nowUs = micros();                                                           // Captura tempo atual em microssegundos para precisão contínua
  if (!motionClockStarted) {                                                                // No primeiro ciclo após o boot ou após anexar um eixo
    lastStepUs = nowUs;                                                                     // Sincroniza relógio sem acumular o tempo de inicialização
    motionClockStarted = true;                                                              // Marca relógio sincronizado
    return false;                                                                           // Aguarda próximo intervalo limpo de 10 ms
  }

  unsigned long elapsedUs = nowUs - lastStepUs;                                             // Calcula microssegundos exatos decorridos desde o último ciclo
  if (elapsedUs < 10000) {                                                                  // Mantém cadência contínua fixa de 100 Hz (a cada 10 ms = 10000 us)
    for (int i = 0; i < 6; i++) {                                                           // Verifica se alguma junta ainda está caminhando rumo ao alvo
      if (servoAttached[i] && fabs(targetAngles[i] - currentAngles[i]) > 0.05) return true;
    }
    if (movingToHome && (millis() - homeStartMs < 1200)) return true;                       // Garante janela mínima de 1,2s de aviso sonoro ao acionar Home
    return false;                                                                           // Retorna falso somente quando todos os eixos atingiram o alvo
  }
  lastStepUs = nowUs;                                                                       // Atualiza referência temporal exata

  float dt = elapsedUs / 1000000.0;                                                         // Converte intervalo real decorrido para segundos
  if (dt > 0.02) dt = 0.02;                                                                 // Limita dt máximo a 20 ms evitando qualquer disparo de velocidade

  float maxStep = moveSpeedDegPerSec * dt;                                                  // Calcula deslocamento angular contínuo proporcional ao tempo real
  bool isMoving = false;                                                                    // Flag indicadora de movimento em andamento
  bool justFinished = false;                                                                // Flag para enviar telemetria final exata ao concluir trajeto

  for (int i = 0; i < 6; i++) {                                                             // Percorre todas as 6 juntas simultaneamente
    if (!servoAttached[i]) continue;                                                        // Ignora servos que ainda não foram acionados
    targetAngles[i] = constrain(targetAngles[i], MIN_ANGLE[i], MAX_ANGLE[i]);               // Garante alvo sempre dentro dos limites mín/máx
    float diff = targetAngles[i] - currentAngles[i];                                        // Calcula distância angular restante até o alvo preestabelecido
    if (fabs(diff) > 0.05) {                                                                // Enquanto não atingir o ângulo exato
      isMoving = true;                                                                      // Mantém sinalização de movimento contínuo
      if (fabs(diff) <= maxStep) {                                                          // No último incremento, crava exatamente no ângulo alvo
        currentAngles[i] = targetAngles[i];                                                 // Alcança o destino sem ultrapassar (zero overshoot)
        justFinished = true;                                                                // Marca chegada ao ângulo exato
      } else {                                                                              // Durante todo o trajeto, avança em rampa linear contínua
        currentAngles[i] += (diff > 0.0 ? maxStep : -maxStep);                              // Soma incremento contínuo na direção do alvo
      }
      currentAngles[i] = constrain(currentAngles[i], MIN_ANGLE[i], MAX_ANGLE[i]);           // Bloqueio rígido antes de enviar ao PWM
      writeServoAngle(i, currentAngles[i]);                                                 // Atualiza imediatamente o sinal PWM do servomotor
    }
  }

  // Finaliza estado de busca Home assim que todos os 6 servos chegarem ao alvo (e após mínimo de 1,2s de bipe)
  if (movingToHome && !isMoving && (millis() - homeStartMs >= 1200)) {
    movingToHome = false;                                                                   // Desativa flag de busca Home (silencia Buzzer GPIO 21)
    digitalWrite(BUZZER_PIN, LOW);                                                          // Garante nível baixo imediato no GPIO 21
    publishStatus("Posicao Home atingida nos 6 servos.");                                   // Notifica aplicativo móvel
  } else if ((isMoving || justFinished) && (millis() - lastTeleMs >= 100)) {                // Envia telemetria fluida (10 Hz) para o App acompanhar em tempo real
    lastTeleMs = millis();                                                                  // Atualiza timestamp da telemetria
    publishStatus("");                                                                      // Mantém sliders e cartões S1..S6 do aplicativo sincronizados
  }

  return isMoving;                                                                          // Retorna verdadeiro até que todos os eixos cheguem ao alvo
}

// ====================================================================================================================================
// FUNÇÃO: updateRecipeEngine
// Gerencia transição contínua entre TODOS os passos da receita: avança passo a passo automaticamente até concluir ou repetir em Loop.
// ====================================================================================================================================
void updateRecipeEngine(bool isMoving) {
  if (recipeState == REC_MOVING) {                                                          // Estado 1: Braço deslocando-se continuamente para o passo atual
    if (!isMoving) {                                                                        // Quando todos os 6 eixos atingirem o ângulo do passo atual
      if (recipe[currentStepIndex].delayMs == 0) {                                          // Se o tempo de espera for zero, encadeia próximo passo SEM PAUSA
        currentStepIndex++;                                                                 // Avança imediatamente para o passo seguinte
        if (currentStepIndex >= totalRecipeSteps) {                                         // Verifica se concluiu todos os passos da sequência
          if (recipeLoop) {                                                                 // Se Loop contínuo estiver ativo
            currentStepIndex = 0;                                                           // Reinicia do passo zero sem interromper a fluidez
          } else {                                                                          // Se execução única terminou
            recipeState = REC_STOPPED;                                                      // Finaliza receita
            currentStepIndex = 0;                                                           // Reseta índice
            publishStatus("Receita concluida.");                                            // Notifica aplicativo
            return;                                                                         // Encerra função
          }
        }
        applyRecipeStep(currentStepIndex);                                                  // Carrega ângulos e velocidade do próximo passo imediatamente
        publishStatus("");                                                                  // Atualiza passo ativo na interface
      } else {                                                                              // Caso o passo possua tempo de permanência programado (> 0 ms)
        waitStartMs = millis();                                                             // Inicia cronômetro de espera no ponto
        recipeState = REC_WAITING;                                                          // Transita para estado de espera temporizada
      }
    }
  }
  else if (recipeState == REC_WAITING) {                                                    // Estado 2: Aguardando tempo programado (delayMs > 0) no ponto
    if (millis() - waitStartMs >= recipe[currentStepIndex].delayMs) {                       // Quando o tempo programado se esgotar
      currentStepIndex++;                                                                   // Avança para o próximo passo
      if (currentStepIndex >= totalRecipeSteps) {                                           // Verifica fim da sequência
        if (recipeLoop) {                                                                   // Se Loop contínuo ativo
          currentStepIndex = 0;                                                             // Retorna ao primeiro passo
        } else {                                                                            // Caso contrário
          recipeState = REC_STOPPED;                                                        // Encerra receita
          currentStepIndex = 0;                                                             // Reseta índice
          publishStatus("Receita concluida.");                                              // Notifica conclusão
          return;                                                                           // Sai da função
        }
      }
      applyRecipeStep(currentStepIndex);                                                    // Carrega ângulos e velocidade individual do próximo passo
      recipeState = REC_MOVING;                                                             // Retoma movimento contínuo
      publishStatus("");                                                                    // Atualiza interface web
    }
  }
}

// ====================================================================================================================================
// FUNÇÃO: updateOledDisplay
// Atualiza a tela de operação do OLED 0.96" a 400 kHz I2C mostrando rede Wi-Fi, ângulos dos 6 servos e status.
// ====================================================================================================================================
void updateOledDisplay() {
  if (millis() - lastOledMs < 200) return;                                                  // Atualiza display a 5 FPS (200 ms) para resposta imediata ao botão
  lastOledMs = millis();                                                                    // Atualiza timestamp da última renderização

  display.clearDisplay();                                                                   // Limpa o buffer gráfico interno do display OLED
  display.setTextSize(1);                                                                   // Define tamanho de fonte padrão (6x8 pixels por caractere)
  display.setTextColor(SSD1306_WHITE);                                                      // Define cor de desenho monocromática ativa (branco/azul)

  display.setCursor(0, 0);                                                                  // Posiciona cursor na linha superior (cabeçalho Wi-Fi + Pino MENU)
  if (WiFi.status() == WL_CONNECTED) {                                                      // Se estiver conectado a uma das redes cadastradas
    display.printf("WiFi:%s M:%d", WIFI_LIST[currentWifiIndex].ssid, readMenuPinRaw());
  } else {                                                                                  // Enquanto procura entre as redes cadastradas
    display.printf("Rede:%s M:%d", WIFI_LIST[currentWifiIndex].ssid, readMenuPinRaw());
  }
  display.drawLine(0, 10, 128, 10, SSD1306_WHITE);                                          // Desenha linha horizontal separadora abaixo do cabeçalho

  const char* names[6] = {"S1", "S2", "S3", "S4", "S5", "S6"};                              // Rótulos curtos para os 6 servomotores
  for (int i = 0; i < 6; i++) {                                                             // Percorre todos os 6 eixos
    int col = (i < 3) ? 0 : 65;                                                             // Coluna esquerda (S1..S3) e coluna direita (S4..S6)
    int row = 14 + (i % 3) * 12;                                                            // Calcula coordenada vertical Y de cada linha
    display.setCursor(col, row);                                                            // Posiciona cursor na célula correspondente
    char marker = (selectedServoMenu == i) ? '>' : ' ';                                     // Destaca eixo selecionado pelo botão MENU (GPIO 20)
    float shownAngle = (selectedServoMenu == i) ? targetAngles[i] : currentAngles[i];       // Exibe alvo no menu ou posição atual
    shownAngle = constrain(shownAngle, MIN_ANGLE[i], MAX_ANGLE[i]);                         // Garante exibição estritamente dentro dos limites
    display.printf("%c%s:%3.0f", marker, names[i], shownAngle);                             // Imprime rótulo e ângulo arredondado
  }

  display.drawLine(0, 50, 128, 50, SSD1306_WHITE);                                          // Desenha linha horizontal separadora do rodapé
  display.setCursor(0, 54);                                                                 // Posiciona cursor no rodapé do display
  if (selectedServoMenu >= 0) {                                                             // Se o menu local estiver ativo
    display.printf("S%d:%.0f..%.0f [+/-]", selectedServoMenu + 1, MIN_ANGLE[selectedServoMenu], MAX_ANGLE[selectedServoMenu]);
  } else if (movingToHome) {                                                                // Enquanto os 6 servos estiverem buscando a posição Home
    display.print("BUSCANDO HOME (6 EIXOS)");                                               // Exibe busca simultânea nos 6 servos
  } else if (recipeState == REC_MOVING || recipeState == REC_WAITING) {                     // Se uma receita estiver em execução
    display.printf("P%d/%d V:%.0f/s", currentStepIndex + 1, totalRecipeSteps, moveSpeedDegPerSec);    // Mostra passo e velocidade atual
  } else {                                                                                  // Na tela de operação aguardando comando
    display.print("MQTT:");                                                                 // Rótulo de status do broker MQTT
    display.print(mqttClient.connected() ? "OK " : "OFF ");                                 // Exibe estado da conexão MQTT
    display.print(currentMode);                                                             // Exibe o modo ativo (AGUARDANDO, HOME, MANUAL, IK 3D)
  }

  display.display();                                                                        // Transfere buffer gráfico via I2C Fast Mode (400 kHz)
}

// ====================================================================================================================================
// FUNÇÃO: checkConnections
// Alterna automaticamente entre as redes Wi-Fi cadastradas (Sueli / CHPhone) se uma não responder e mantém o MQTT conectado.
// ====================================================================================================================================
void checkConnections() {
  if (WiFi.status() != WL_CONNECTED) {                                                      // Se não estiver conectado à rede Wi-Fi atual
    if (millis() - wifiAttemptMs > 8000) {                                                  // Após 8 segundos sem resposta, alterna para a próxima rede da lista
      startWifiAttempt(currentWifiIndex + 1);                                               // Tenta automaticamente a próxima rede (Sueli <-> CHPhone)
    }
    return;                                                                                 // Aguarda conclusão da conexão Wi-Fi antes de tentar MQTT
  }

  if (!mqttClient.connected()) {                                                            // Verifica se a sessão MQTT caiu ou ainda não foi estabelecida
    if (millis() - lastMqttMs > 3000) {                                                     // Tenta reconectar a cada 3 segundos sem travar os servomotores
      lastMqttMs = millis();                                                                // Atualiza timestamp da tentativa de reconexão
      if (mqttClient.connect(MQTT_CLIENT)) {                                                // Tenta conectar ao broker MQTT com o ID do robô
        mqttClient.subscribe(TOPIC_CMD);                                                    // Inscreve-se novamente no tópico de comandos após conectar
        publishStatus("CHRobo V02 SuperMini Conectado.");                                   // Sincroniza o App com a última posição salva do robô
      }
    }
  }
}

// ====================================================================================================================================
// FUNÇÃO: setup
// Inicializa LED azul Wi-Fi (GPIO 8), desvincula UART0 de GPIO 20/21, restaura última posição da NVS e inicia OLED, Wi-Fi e MQTT.
// ====================================================================================================================================
void setup() {
  forceDetachUartFromPins();                                                                // Libera GPIO 21 (Buzzer = 0 V) e GPIO 20 (Botão MENU)

  for (int i = 0; i < 6; i++) {                                                             // Reseta e mantém os 6 pinos de servo sem PWM (alta impedância)
    gpio_reset_pin((gpio_num_t)SERVO_PINS[i]);                                              // Limpa funções secundárias (ADC/JTAG/Strapping) nos GPIOs 0..5
    pinMode(SERVO_PINS[i], INPUT);                                                          // Mantém os servos imóveis em alta impedância ao ligar
    servoAttached[i] = false;                                                               // Marca todos os servos como desenergizados (sem pulso PWM)
  }

  syncServoConfigs();                                                                       // Carrega limites mín/máx (S3: 95..170°) e Home (90, 0, 95, 90, 80, 80)
  loadSavedAngles();                                                                        // Restaura da memória Flash NVS a última posição dentro dos limites
  moveSpeedDegPerSec = HOME_MIN_SPEED;                                                      // Garante velocidade inicial lenta e segura (10 °/s)
  initButtonsAndLed();                                                                      // Configura LED azul Wi-Fi (GPIO 8) e botões MENU (20), + (9), - (10)

  Wire.begin(I2C_SDA_PIN, I2C_SCL_PIN);                                                     // Inicializa barramento I2C nos pinos SDA=GPIO6 e SCL=GPIO7
  Wire.setClock(400000);                                                                    // Eleva clock I2C para 400 kHz eliminando latência de tela nos servos

  WiFi.mode(WIFI_STA);                                                                      // Configura o rádio Wi-Fi do ESP32-C3 Super Mini em modo Estação
  startWifiAttempt(0);                                                                      // Inicia conexão pela Rede 01 ("Sueli") e alterna para "CHPhone" se falhar

  mqttClient.setServer(MQTT_BROKER, MQTT_PORT);                                             // Configura o endereço e porta do broker MQTT
  mqttClient.setBufferSize(4096);                                                           // Amplia o buffer interno do PubSubClient para suportar receitas longas
  mqttClient.setCallback(mqttCallback);                                                     // Registra a função de callback para mensagens recebidas

  if (display.begin(SSD1306_SWITCHCAPVCC, OLED_ADDRESS)) {                                  // Inicializa o controlador do display OLED SSD1306
    showSplashScreen();                                                                     // Exibe "CHRobo V02" e "By Design CH.Santos" com LED azul piscando
  } else {                                                                                  // Caso o display não responda no boot
    unsigned long waitStart = millis();
    while (millis() - waitStart < 3000) {
      updateWifiLed();
      delay(10);
    }
  }

  forceDetachUartFromPins();                                                                // Reafirma GPIO 21 em 0 V e GPIO 20 como entrada digital pura
  menuIdleLevel = readMenuPinRaw();                                                         // Captura nível elétrico real de repouso do GPIO 20 ao entrar na operação
  lastMenuLevel = menuIdleLevel;                                                            // Sincroniza estado anterior com o nível de repouso

  motionClockStarted = false;                                                               // Sincronizará o relógio apenas no primeiro ciclo limpo do loop
  operationScreenReady = true;                                                              // Entra na tela de operação sem enviar pulsos bruscos aos servos
  beepBlockingTest(180);                                                                    // Emite 1 bip curto de confirmação (180 ms) e volta para 0 V
}

// ====================================================================================================================================
// FUNÇÃO: loop
// Laço principal de execução contínua em tempo real (não-bloqueante).
// ====================================================================================================================================
void loop() {
  updateWifiLed();                                                                          // Atualiza LED azul (GPIO 8): piscando = buscando Wi-Fi, aceso = conectado
  handleButtonsMenu();                                                                      // Monitora botões GPIO 20 (MENU), GPIO 9 (+) e GPIO 10 (-) e atalho HOME
  checkConnections();                                                                       // Gerencia troca automática entre redes Wi-Fi e mantém MQTT ativo
  mqttClient.loop();                                                                        // Processa pacotes recebidos e mantém keep-alive do protocolo MQTT
  bool isMoving = updateContinuousMotion();                                                 // Executa movimento contínuo suave sem disparo na inicialização
  persistAnglesIfNeeded(isMoving);                                                          // Grava na memória Flash NVS a posição final 600 ms após parar
  updateHomeBuzzer();                                                                       // Gera onda sonora na GPIO 21 somente quando Home for comandado
  updateRecipeEngine(isMoving);                                                             // Avança corretamente por TODOS os passos da receita
  updateOledDisplay();                                                                      // Atualiza tela de operação no display OLED
}

