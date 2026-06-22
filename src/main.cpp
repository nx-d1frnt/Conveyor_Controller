/**
 * Програмне забезпечення системи автоматизованого сортування на базі мікроконтролера ESP32.
 * * Даний модуль реалізує керування конвеєрною стрічкою, зчитування даних з оптичного 
 * та індукційного датчиків, математичний розрахунок затримок спрацьовування соленоїдів, 
 * організацію черг подій FIFO, а також бездротову телеметрію через Wi-Fi (WebSockets) та BLE.
 */

#include <Arduino.h>
#include <Wire.h>
#include <LiquidCrystal_I2C.h>
#include <WiFi.h>
#include <ESPAsyncWebServer.h>
#include <Preferences.h>
#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLEUtils.h>
#include <BLE2902.h>

// ============================================================================
// НАЛАШТУВАННЯ ТА ІНІЦІАЛІЗАЦІЯ ПЕРИФЕРІЙНИХ ПРИСТРОЇВ
// ============================================================================

// Ініціалізація символьного РК-дисплея 1602 через інтерфейс I2C (адреса 0x27)
LiquidCrystal_I2C lcd(0x27, 16, 2);

// Параметри бездротової точки доступу ESP32 (режим Access Point)
const char* apSSID = "Conveyor_AP";
const char* apPassword = "12345678";

// Створення об'єктів для роботи з вебсервером, WebSockets та енергонезалежною пам'яттю
AsyncWebServer server(80);
AsyncWebSocket ws("/ws");
Preferences prefs;

// Унікальні ідентифікатори (UUID) для бездротового протоколу Bluetooth Low Energy (BLE)
#define SERVICE_UUID        "4fafc201-1fb5-459e-8fcc-c5c9c331914b"
#define CHARACTERISTIC_UUID "beb5483e-36e1-4688-b7f5-ea07361b26a8"
BLEServer* pServer = nullptr;
BLECharacteristic* pCharacteristic = nullptr;
bool deviceConnected = false;

// Призначення виводів (пінів) мікроконтролера для виконавчих механізмів
const int MOSFET_PIN = 19;       // ШИМ-керування швидкістю двигуна конвеєра
const int SOLENOID_1_PIN = 27;   // Електромагнітний штовхач металевих об'єктів
const int SOLENOID_2_PIN = 26;   // Електромагнітний штовхач пластикових об'єктів

// Призначення виводів для первинних перетворювачів (датчиків) та органів керування
const int SENSOR_1_PIN = 4;          // Оптичний датчик виявлення об'єкта (D4)
const int SENSOR_2_PIN = 18;         // Індукційний датчик детектування металу (D18)
const int BTN_START_STOP_PIN = 25;   // Фізична кнопка "Старт / Пауза"
const int BTN_TEST_PIN = 33;         // Кнопка тестового циклу виконавчих пристроїв

// Параметри генератора ШИМ для регулювання швидкості двигуна конвеєра
const int pwmFreq = 5000;       // Частота ШИМ (Гц)
const int pwmResolution = 8;    // Розрядність ШИМ (8 біт, діапазон 0-255)
const int pwmChannel = 0;       // Апаратний канал таймера ESP32

// ============================================================================
// ГЛОБАЛЬНІ ЗМІННІ СТАНУ СИСТЕМИ
// ============================================================================

int motorSpeed = 0;                  // Швидкість двигуна (значення заповнення ШИМ)
bool solenoid1State = false;         // Поточний логічний стан соленоїда №1
bool solenoid2State = false;         // Поточний логічний стан соленоїда №2
bool sensor1State = false;           // Логічний стан оптичного датчика
bool sensor2State = false;           // Логічний стан індукційного датчика
const char* lastDetectedType = "WAIT"; // Тип останнього ідентифікованого об'єкта

// Прапорці та таймери для динамічного оновлення LCD-дисплея
bool lcdNeedsUpdate = true;
unsigned long lastLcdUpdate = 0;

// Змінні розрахованих часових затримок (залежать від швидкості руху стрічки)
unsigned long delayToSol1 = 0;       // Час руху від оптики до соленоїда 1 (мс)
unsigned long delayToSol2 = 0;       // Час руху від оптики до соленоїда 2 (мс)
unsigned long solenoidImpulse = 300; // Тривалість імпульсу активації соленоїда (мс)
unsigned long metalAnalysisTimeout = 0; 

// Параметри для забезпечення захисного інтервалу (cooldown) соленоїдів
unsigned long sol1CooldownTime = 0;  // Час дозволу наступного спрацьовування соленоїда 1
unsigned long sol2CooldownTime = 0;  // Час дозволу наступного спрацьовування соленоїда 2

// Організація кільцевих черг FIFO для синхронізації сортування декількох об'єктів
const int QUEUE_SIZE = 20; 

unsigned long sol1Queue[QUEUE_SIZE]; // Черга запусків соленоїда 1 (абсолютний час в мс)
int sol1WriteIdx = 0;
int sol1ReadIdx = 0;
unsigned long sol1TurnOffTime = 0;   // Час планового вимкнення соленоїда 1
bool sol1ImpulseActive = false;      // Прапорець активної фази удару соленоїда 1

unsigned long sol2Queue[QUEUE_SIZE]; // Черга запусків соленоїда 2 (абсолютний час в мс)
int sol2WriteIdx = 0;
int sol2ReadIdx = 0;
unsigned long sol2TurnOffTime = 0;   // Час планового вимкнення соленоїда 2
bool sol2ImpulseActive = false;      // Прапорець активної фази удару соленоїда 2

// Прапорці проходження об'єктом вимірювальної зони
bool objectDetectedOnThisPass = false;
bool isMetallic = false;

// ============================================================================
// МАТЕМАТИЧНИЙ АПАРАТ ТА ОБЧИСЛЕННЯ ЗАТРИМОК
// ============================================================================

/**
 * Математичний перерахунок динамічних затримок на основі лінійної інтерполяції.
 * speedVal Поточне значення ШИМ керування швидкістю стрічки (132-255).
 */
void recalculateDelays(int speedVal) {
    if (speedVal < 132) {
        delayToSol1 = 0;
        delayToSol2 = 0;
        return;
    }
    int deltaPWM = speedVal - 132;
    
    // Емпірично отримані формули лінійної залежності швидкості транспортування
    float y1 = 459.0f + (5.30f * deltaPWM);
    delayToSol1 = (unsigned long)(1000000.0f / y1);
    
    float y2 = 230.0f + (2.96f * deltaPWM);
    delayToSol2 = (unsigned long)(1000000.0f / y2);
}

// ============================================================================
// ШАБЛОН ДИНАМІЧНОЇ ВЕБ-СТОРІНКИ (УКРАЇНСЬКИЙ ІНТЕРФЕЙС)
// ============================================================================

const char HTML_INDEX[] PROGMEM = R"=====(
<!DOCTYPE html>
<html lang="uk">
<head>
    <meta charset="UTF-8">
    <meta name="viewport" content="width=device-width, initial-scale=1.0">
    <title>Панель Керування Конвеєром</title>
    <style>
        :root {
            --bg-color: #0f0f12;
            --card-bg: #181820;
            --accent: #00adb5;
            --accent-glow: rgba(0, 173, 181, 0.3);
            --text: #eeeeee;
            --text-muted: #95a5a6;
            --border: #2c2c35;
            --danger: #ff5722;
        }
        body { 
            font-family: 'Segoe UI', system-ui, sans-serif; 
            background-color: var(--bg-color); 
            color: var(--text); 
            text-align: center; 
            padding: 20px; 
            margin: 0; 
        }
        .container { 
            max-width: 480px; 
            margin: 30px auto; 
            background: var(--card-bg); 
            padding: 35px; 
            border-radius: 20px; 
            box-shadow: 0 12px 40px rgba(0,0,0,0.7); 
            border: 1px solid var(--border); 
        }
        h1 { 
            color: var(--accent); 
            font-size: 24px; 
            font-weight: 600; 
            margin-bottom: 30px; 
            text-transform: uppercase; 
            letter-spacing: 1.5px; 
            text-shadow: 0 0 10px var(--accent-glow); 
        }
        .section { 
            margin-bottom: 35px; 
            padding-bottom: 25px; 
            border-bottom: 1px solid var(--border); 
            text-align: left; 
        }
        .section:last-child { 
            border-bottom: none; 
            margin-bottom: 0; 
            padding-bottom: 0; 
        }
        .title { 
            font-size: 15px; 
            margin-bottom: 15px; 
            color: var(--text); 
            font-weight: 600; 
            text-transform: uppercase; 
            letter-spacing: 0.5px; 
        }
        .slider-wrapper { 
            display: flex; 
            align-items: center; 
            gap: 20px; 
            margin: 15px 0; 
        }
        .slider { 
            -webkit-appearance: none; 
            flex-grow: 1; 
            height: 10px; 
            border-radius: 5px; 
            background: #2c2c35; 
            outline: none; 
        }
        .slider::-webkit-slider-thumb { 
            -webkit-appearance: none; 
            appearance: none; 
            width: 22px; 
            height: 22px; 
            border-radius: 50%; 
            background: var(--accent); 
            cursor: pointer; 
            transition: 0.2s ease; 
            box-shadow: 0 0 8px var(--accent); 
        }
        .slider::-webkit-slider-thumb:hover { 
            background: #00f5ff; 
            transform: scale(1.1); 
        }
        .value-display { 
            font-size: 38px; 
            font-weight: 700; 
            color: var(--accent); 
            font-family: 'Courier New', monospace; 
            min-width: 70px; 
            text-align: right; 
        }
        .grid { 
            display: grid; 
            grid-template-columns: 1fr 1fr; 
            gap: 15px; 
        }
        .btn { 
            padding: 16px; 
            font-size: 14px; 
            font-weight: 700; 
            border: none; 
            border-radius: 12px; 
            color: #fff; 
            cursor: pointer; 
            transition: all 0.25s ease; 
            text-transform: uppercase; 
            letter-spacing: 0.5px; 
            border: 1px solid transparent; 
        }
        .btn-off { 
            background: #252530; 
            border-color: var(--border); 
            color: var(--text-muted); 
        }
        .btn-off:hover { 
            background: #2d2d3a; 
            color: #fff; 
        }
        .btn-on { 
            background: var(--danger); 
            box-shadow: 0 0 20px rgba(255, 87, 34, 0.4); 
        }
        .sensor-badge { 
            padding: 14px; 
            font-size: 13px; 
            font-weight: 600; 
            border-radius: 12px; 
            text-transform: uppercase; 
            border: 1px solid var(--border); 
            background: #13131a; 
            text-align: center; 
            color: var(--text-muted); 
        }
        .active-sensor { 
            background: var(--accent); 
            color: #0f0f12; 
            box-shadow: 0 0 15px var(--accent-glow); 
            border-color: #00f5ff; 
        }
        .input-field { 
            width: 100%; 
            padding: 14px; 
            margin: 8px 0; 
            box-sizing: border-box; 
            background: #13131a; 
            border: 1px solid var(--border); 
            border-radius: 10px; 
            color: #fff; 
            font-size: 14px; 
            outline: none; 
        }
        .input-field:focus { 
            border-color: var(--accent); 
        }
        .btn-save { 
            background: var(--accent); 
            color: #0f0f12; 
            width: 100%; 
            padding: 14px; 
            font-weight: 700; 
            border-radius: 10px; 
            border: none; 
            cursor: pointer; 
            text-transform: uppercase; 
            margin-top: 10px; 
            letter-spacing: 1px; 
        }
        .btn-save:hover { 
            background: #00f5ff; 
        }
        .timing-grid { 
            display: grid; 
            grid-template-columns: 2fr 1fr; 
            gap: 10px; 
            align-items: center; 
            margin-bottom: 8px; 
        }
        .timing-label { 
            font-size: 13px; 
            color: var(--text-muted); 
        }
    </style>
</head>
<body>
    <div class="container">
        <h1>Автоматика Конвеєра</h1>
        
        <div class="section">
            <div class="title">Швидкість руху стрічки</div>
            <div class="slider-wrapper">
                <input type="range" min="0" max="255" value="0" class="slider" id="speedSlider" oninput="updateSpeed(this.value)">
                <div class="value-display"><span id="speedValue">0</span></div>
            </div>
        </div>

        <div class="section">
            <div class="title">Конфігурація затримок (мс)</div>
            <div class="timing-grid">
                <div class="timing-label">До соленоїда 1 (Метал):</div>
                <input type="number" id="t_sol1" class="input-field" placeholder="1200">
            </div>
            <div class="timing-grid">
                <div class="timing-label">До соленоїда 2 (Пластик):</div>
                <input type="number" id="t_sol2" class="input-field" placeholder="2500">
            </div>
            <div class="timing-grid">
                <div class="timing-label">Тривалість удару:</div>
                <input type="number" id="t_imp" class="input-field" placeholder="300">
            </div>
            <button class="btn-save" onclick="saveTimings()">Застосувати затримки</button>
        </div>
        
        <div class="section">
            <div class="title">Ручне керування соленоїдами</div>
            <div class="grid">
                <button id="btn1" class="btn btn-off" onclick="toggleSolenoid(1)">Соленоїд 1</button>
                <button id="btn2" class="btn btn-off" onclick="toggleSolenoid(2)">Соленоїд 2</button>
            </div>
        </div>
        
        <div class="section">
            <div class="title">Статус датчиків контролю</div>
            <div class="grid">
                <div id="sens1" class="sensor-badge">Датчик D4 (Оптика)</div>
                <div id="sens2" class="sensor-badge">Датчик D18 (Метал)</div>
            </div>
        </div>
    </div>
    <script>
        let sol1 = false; 
        let sol2 = false;
        let gateway = `ws://${window.location.hostname}/ws`;
        let websocket;

        function initWebSocket() {
            websocket = new WebSocket(gateway);
            websocket.onclose = function(event) { setTimeout(initWebSocket, 2000); };
            websocket.onmessage = function(event) {
                let data = JSON.parse(event.data);
                document.getElementById("sens1").className = data.s1 ? "sensor-badge active-sensor" : "sensor-badge";
                document.getElementById("sens2").className = data.s2 ? "sensor-badge active-sensor" : "sensor-badge";
            };
        }
        function updateSpeed(val) {
            document.getElementById("speedValue").innerText = val;
            fetch("/setSpeed?value=" + val);
        }
        function toggleSolenoid(id) {
            let state = 0;
            if (id === 1) { 
                sol1 = !sol1; 
                state = sol1 ? 1 : 0; 
                updateButtonVisual("btn1", sol1); 
            } else if (id === 2) { 
                sol2 = !sol2; 
                state = sol2 ? 1 : 0; 
                updateButtonVisual("btn2", sol2); 
            }
            fetch(`/setSolenoid?id=${id}&state=${state}`);
        }
        function updateButtonVisual(btnId, state) {
            document.getElementById(btnId).className = state ? "btn btn-on" : "btn btn-off";
        }
        function saveTimings() {
            let s1 = document.getElementById("t_sol1").value;
            let s2 = document.getElementById("t_sol2").value;
            let imp = document.getElementById("t_imp").value;
            fetch(`/setTimings?s1=${s1}&s2=${s2}&imp=${imp}`)
                .then(res => res.text())
                .then(text => { if(text === "OK") alert("Затримки успішно оновлені!"); });
        }
        
        window.addEventListener('load', function() {
            initWebSocket();
            fetch('/getSpeed').then(res => res.text()).then(speed => {
                document.getElementById("speedSlider").value = speed; 
                document.getElementById("speedValue").innerText = speed;
            });
            fetch('/getTimings').then(res => res.json()).then(t => {
                document.getElementById("t_sol1").value = t.s1;
                document.getElementById("t_sol2").value = t.s2;
                document.getElementById("t_imp").value = t.imp;
            });
        });
    </script>
</body>
</html>
)=====";

// ============================================================================
// ЗВОРОТНІ ВИКЛИКИ СИСТЕМИ BLE (BLUETOOTH LOW ENERGY)
// ============================================================================

/**
 * Клас обробки подій запису даних через інтерфейс BLE від клієнта.
 */
class MyBLECallbacks : public BLECharacteristicCallbacks {
    void onWrite(BLECharacteristic *pCharacteristic) {
        String value = String(pCharacteristic->getValue().c_str());
        if (value.length() > 0) {
            // Зміна швидкості конвеєра: формат "M:<значення ШИМ>"
            if (value.startsWith("M:")) {
                motorSpeed = value.substring(2).toInt();
                if (motorSpeed < 132) { 
                    motorSpeed = 0; 
                    ledcWrite(pwmChannel, 0); 
                    delayToSol1 = 0; 
                    delayToSol2 = 0;
                } else { 
                    ledcAttachPin(MOSFET_PIN, pwmChannel); 
                    ledcWrite(pwmChannel, motorSpeed); 
                    recalculateDelays(motorSpeed);
                }
                prefs.putInt("speed", motorSpeed);
                lcdNeedsUpdate = true;
            }
            // Пряме керування соленоїдами: формат "S:<id>:<стан>"
            else if (value.startsWith("S:")) {
                int firstColon = value.indexOf(':', 2);
                int id = value.substring(2, firstColon).toInt();
                int state = value.substring(firstColon + 1).toInt();
                bool pinState = (state == 1);
                if (id == 1) { 
                    solenoid1State = pinState; 
                    digitalWrite(SOLENOID_1_PIN, pinState ? HIGH : LOW); 
                } else if (id == 2) { 
                    solenoid2State = pinState; 
                    digitalWrite(SOLENOID_2_PIN, pinState ? HIGH : LOW); 
                }
                lcdNeedsUpdate = true;
            }
            // Налаштування параметрів затримок: формат "D:<id>:<значення_мс>"
            else if (value.startsWith("D:")) {
                int secondColon = value.indexOf(':', 2);
                String target = value.substring(2, secondColon);
                unsigned long tVal = value.substring(secondColon + 1).toInt();
                if (target == "1") { 
                    delayToSol1 = tVal; 
                    prefs.putUInt("d_s1", delayToSol1); 
                } else if (target == "2") { 
                    delayToSol2 = tVal; 
                    prefs.putUInt("d_s2", delayToSol2); 
                } else if (target == "I") { 
                    solenoidImpulse = tVal; 
                    prefs.putUInt("d_imp", solenoidImpulse); 
                }
            }
        }
    }
};

/**
 * Клас обробки подій підключення та відключення BLE-клієнтів.
 */
class MyServerCallbacks : public BLEServerCallbacks {
    void onConnect(BLEServer* pServer) { 
        deviceConnected = true; 
    };
    void onDisconnect(BLEServer* pServer) { 
        deviceConnected = false; 
        delay(300); 
        pServer->startAdvertising(); // Перезапуск розсилки пакетів виявлення
    }
};

// ============================================================================
// ДОПОМІЖНІ СИСТЕМНІ ФУНКЦІЇ
// ============================================================================

/**
 * Отримання поточної кількості елементів у черзі сортування FIFO.
 */
int getQueueCount(unsigned long* queue) {
    int count = 0; 
    for (int i = 0; i < QUEUE_SIZE; i++) { 
        if (queue[i] != 0) count++; 
    } 
    return count;
}

/**
 * Оновлення візуальної інформації на символьному рідкокристалічному індикаторі.
 */
void updateLCD() {
    lcd.home(); 
    delayMicroseconds(500);
    int q1Count = getQueueCount(sol1Queue); 
    int q2Count = getQueueCount(sol2Queue);
    
    lcd.setCursor(0, 0); 
    char line1[17];
    snprintf(line1, sizeof(line1), "Q1:%d Q2:%d  %-4s", q1Count, q2Count, lastDetectedType);
    lcd.print(line1);
    delayMicroseconds(500);
    
    lcd.setCursor(0, 1); 
    char line2[17];
    snprintf(line2, sizeof(line2), "M:%-3d S1:%d S2:%d", motorSpeed, solenoid1State ? 1 : 0, solenoid2State ? 1 : 0);
    lcd.print(line2);
}

/**
 *   Передача поточних параметрів телеметрії через WebSockets та BLE.
 */
void sendTelemetry() {
    if (ws.count() > 0) {
        char json[64]; 
        snprintf(json, sizeof(json), "{\"s1\":%d,\"s2\":%d}", sensor1State ? 1 : 0, sensor2State ? 1 : 0);
        ws.textAll(json);
    }
    if (deviceConnected && pCharacteristic != nullptr) {
        char bleData[64];
        snprintf(bleData, sizeof(bleData), "T:%d:%d:%d:%s", sensor1State ? 1 : 0, sensor2State ? 1 : 0, motorSpeed, lastDetectedType);
        pCharacteristic->setValue(bleData); 
        pCharacteristic->notify();
    }
}

/**
 *  Обробник підключення до WebSocket-сервера.
 */
void onWsEvent(AsyncWebSocket *server, AsyncWebSocketClient *client, AwsEventType type, void *arg, uint8_t *data, size_t len) {
    if (type == WS_EVT_CONNECT) {
        char json[64]; 
        snprintf(json, sizeof(json), "{\"s1\":%d,\"s2\":%d}", sensor1State ? 1 : 0, sensor2State ? 1 : 0);
        client->text(json);
    }
}

// ============================================================================
// ПЕРВИННА ІНІЦІАЛІЗАЦІЯ СИСТЕМИ (SETUP)
// ============================================================================

void setup() {
    Serial.begin(115200); 
    delay(1000); 

    // Конфігурація виводів виконавчих пристроїв
    pinMode(SOLENOID_1_PIN, OUTPUT); 
    pinMode(SOLENOID_2_PIN, OUTPUT);
    digitalWrite(SOLENOID_1_PIN, LOW); 
    digitalWrite(SOLENOID_2_PIN, LOW);
    
    // Встановлення режимів роботи виводів вхідних сенсорів із підтяжкою до живлення
    pinMode(SENSOR_1_PIN, INPUT_PULLUP); 
    pinMode(SENSOR_2_PIN, INPUT_PULLUP);
    pinMode(BTN_START_STOP_PIN, INPUT_PULLUP);
    pinMode(BTN_TEST_PIN, INPUT_PULLUP);      

    // Очищення масивів черг FIFO
    for(int i = 0; i < QUEUE_SIZE; i++) { 
        sol1Queue[i] = 0; 
        sol2Queue[i] = 0; 
    }

    // Запуск I2C шини та налаштування РК-дисплея
    Wire.begin(21, 22); 
    Wire.setClock(50000); 
    lcd.init(); 
    lcd.backlight(); 
    lcd.print("System Booting...");

    // Читання попередньо збережених конфігурацій з енергонезалежної флеш-пам'яті (NVS)
    prefs.begin("conveyor", false); 
    motorSpeed = prefs.getInt("speed", 0); 
    if (motorSpeed >= 132) {
        recalculateDelays(motorSpeed);
    }

    // Запуск та конфігурування бездротового інтерфейсу BLE
    BLEDevice::init("Conveyor_Controller");
    pServer = BLEDevice::createServer(); 
    pServer->setCallbacks(new MyServerCallbacks());
    BLEService *pService = pServer->createService(SERVICE_UUID);
    pCharacteristic = pService->createCharacteristic(
        CHARACTERISTIC_UUID, 
        BLECharacteristic::PROPERTY_READ | 
        BLECharacteristic::PROPERTY_WRITE | 
        BLECharacteristic::PROPERTY_NOTIFY | 
        BLECharacteristic::PROPERTY_INDICATE
    );
    pCharacteristic->addDescriptor(new BLE2902()); 
    pCharacteristic->setCallbacks(new MyBLECallbacks());
    pService->start();
    
    BLEAdvertising *pAdvertising = BLEDevice::getAdvertising(); 
    pAdvertising->addServiceUUID(SERVICE_UUID);
    pAdvertising->setScanResponse(true); 
    BLEDevice::startAdvertising();

    // Запуск мікроконтролера в режимі власної Wi-Fi точки доступу
    WiFi.mode(WIFI_AP); 
    WiFi.softAP(apSSID, apPassword); 
    delay(200);
    
    lcd.clear(); 
    lcd.print("AP: Conveyor_AP");
    lcd.setCursor(0, 1); 
    lcd.print(WiFi.softAPIP().toString());
    delay(1500);

    // Ініціалізація та налаштування генератора апаратного ШИМ
    ledcSetup(pwmChannel, pwmFreq, pwmResolution); 
    ledcAttachPin(MOSFET_PIN, pwmChannel); 
    ledcWrite(pwmChannel, motorSpeed);

    // Реєстрація точок доступу та маршрутизаторів асинхронного вебсервера
    ws.onEvent(onWsEvent); 
    server.addHandler(&ws);
    
    server.on("/", HTTP_GET, [](AsyncWebServerRequest *request){ 
        request->send_P(200, "text/html", HTML_INDEX); 
    });
    
    server.on("/getSpeed", HTTP_GET, [](AsyncWebServerRequest *request){ 
        request->send(200, "text/plain", String(motorSpeed)); 
    });

    server.on("/getTimings", HTTP_GET, [](AsyncWebServerRequest *request){
        char json[64]; 
        snprintf(json, sizeof(json), "{\"s1\":%ld,\"s2\":%ld,\"imp\":%ld}", delayToSol1, delayToSol2, solenoidImpulse);
        request->send(200, "application/json", json);
    });

    server.on("/setTimings", HTTP_GET, [](AsyncWebServerRequest *request){
        if (request->hasArg("s1") && request->hasArg("s2") && request->hasArg("imp")) {
            delayToSol1 = request->arg("s1").toInt(); 
            delayToSol2 = request->arg("s2").toInt(); 
            solenoidImpulse = request->arg("imp").toInt();
            prefs.putUInt("d_s1", delayToSol1); 
            prefs.putUInt("d_s2", delayToSol2); 
            prefs.putUInt("d_imp", solenoidImpulse);
            request->send(200, "text/plain", "OK");
        } else { 
            request->send(400, "text/plain", "Bad Request"); 
        }
    });

    server.on("/setSpeed", HTTP_GET, [](AsyncWebServerRequest *request){
        if (request->hasArg("value")) {
            motorSpeed = request->arg("value").toInt();
            if (motorSpeed == 0) { 
                ledcWrite(pwmChannel, 0); 
            } else { 
                ledcAttachPin(MOSFET_PIN, pwmChannel); 
                ledcWrite(pwmChannel, motorSpeed); 
            }
            prefs.putInt("speed", motorSpeed); 
            lcdNeedsUpdate = true; 
            request->send(200, "text/plain", "OK");
        } else { 
            request->send(400, "text/plain", "Bad Request"); 
        }
    });

    server.on("/setSolenoid", HTTP_GET, [](AsyncWebServerRequest *request){
        if (request->hasArg("id") && request->hasArg("state")) {
            int id = request->arg("id").toInt(); 
            int state = request->arg("state").toInt(); 
            bool pinState = (state == 1);
            if (id == 1) { 
                solenoid1State = pinState; 
                digitalWrite(SOLENOID_1_PIN, pinState ? HIGH : LOW); 
            } else if (id == 2) { 
                solenoid2State = pinState; 
                digitalWrite(SOLENOID_2_PIN, pinState ? HIGH : LOW); 
            }
            lcdNeedsUpdate = true; 
            request->send(200, "text/plain", "OK");
        } else { 
            request->send(400, "text/plain", "Bad Request"); 
        }
    });

    server.begin(); 
    lcdNeedsUpdate = true;
}

// ============================================================================
// ГОЛОВНИЙ ЦИКЛ ПРОГРАМИ (LOOP)
// ============================================================================

void loop() {
    // Регулярне очищення невикористовуваних підключень WebSockets
    static unsigned long lastWsCleanup = 0; 
    if (millis() - lastWsCleanup >= 1000) { 
        lastWsCleanup = millis(); 
        ws.cleanupClients(); 
    }
    
    // Циклічне опитування фізичних входів датчиків
    bool currentS1 = (digitalRead(SENSOR_1_PIN) == LOW); 
    bool currentS2 = (digitalRead(SENSOR_2_PIN) == LOW); 

    // Фіксація зміни стану датчиків із відправленням телеметрії
    if (currentS1 != sensor1State || currentS2 != sensor2State) { 
        sensor1State = currentS1; 
        sensor2State = currentS2; 
        sendTelemetry(); 
        lcdNeedsUpdate = true; 
    }

    // Обробка натискання кнопки "Старт / Стоп"
    static unsigned long lastStartBtnTime = 0;
    bool startPressed = (digitalRead(BTN_START_STOP_PIN) == LOW);

    if (startPressed && (millis() - lastStartBtnTime > 400)) {
        lastStartBtnTime = millis();
        
        if (motorSpeed > 0) {
            motorSpeed = 0; 
            ledcWrite(pwmChannel, 0);
        } else {
            motorSpeed = prefs.getInt("speed", 132); 
            if (motorSpeed < 132) motorSpeed = 132;
            ledcAttachPin(MOSFET_PIN, pwmChannel); 
            ledcWrite(pwmChannel, motorSpeed);
            recalculateDelays(motorSpeed);
        }
        lcdNeedsUpdate = true;
    }

    // Контроль та обробка кнопки апаратної перевірки соленоїдів
    static unsigned long lastTestBtnTime = 0;
    bool testPressed = (digitalRead(BTN_TEST_PIN) == LOW);
    bool startReleased = (digitalRead(BTN_START_STOP_PIN) == HIGH);

    if (testPressed && startReleased && (millis() - lastTestBtnTime > 800) && (motorSpeed == 0)) {
        // Додаткова перевірка затримки перехідного процесу після зупинки стрічки
        if (millis() - lastStartBtnTime > 200) {
            lastTestBtnTime = millis();
            Serial.println("Testing Solenoids hardware...");
            
            sol1Queue[sol1WriteIdx] = millis() + 50; 
            sol1WriteIdx = (sol1WriteIdx + 1) % QUEUE_SIZE;
            
            sol2Queue[sol2WriteIdx] = millis() + 150; 
            sol2WriteIdx = (sol2WriteIdx + 1) % QUEUE_SIZE;
            
            lastDetectedType = "TEST"; 
            lcdNeedsUpdate = true;
        }
    }

    // АЛГОРИТМ АВТОМАТИЧНОГО СОРТУВАННЯ ОБ'ЄКТІВ
    static unsigned long timeOfEntry = 0;
    
    if (motorSpeed > 0) {
        // Фаза 1: Фіксація первинної появи об'єкта під датчиком
        if (currentS1 && !objectDetectedOnThisPass) {
            objectDetectedOnThisPass = true; 
            isMetallic = false; 
            timeOfEntry = millis(); 
        }
        
        // Фаза 2: Сканування на наявність металевих включень під час руху об'єкта повз датчик
        if (currentS1 && objectDetectedOnThisPass) {
            if (currentS2) {
                isMetallic = true; // Стан "Метал" фіксується принаймні при одному спрацьовуванні
            }
        }
        
        // Фаза 3: Вихід об'єкта із зони виявлення та занесення події до FIFO черги
        if (!currentS1 && objectDetectedOnThisPass) {
            objectDetectedOnThisPass = false; 
            
            // Програмне придушення імпульсних завад (ігнорування завад тривалістю менше 50 мс)
            if (millis() - timeOfEntry > 50) {
                if (isMetallic) {
                    unsigned long targetTime = timeOfEntry + delayToSol1;
                    if (targetTime <= millis()) targetTime = millis() + 50; 
                    
                    int nextWrite = (sol1WriteIdx + 1) % QUEUE_SIZE;
                    if (nextWrite != sol1ReadIdx) {
                        sol1Queue[sol1WriteIdx] = targetTime; 
                        sol1WriteIdx = nextWrite; 
                        lastDetectedType = "METL";
                    } else {
                        Serial.println("!!! ERROR: FIFO Queue 1 Overflow !!!");
                    }
                } else {
                    unsigned long targetTime = timeOfEntry + delayToSol2;
                    if (targetTime <= millis()) targetTime = millis() + 50;
                    
                    int nextWrite = (sol2WriteIdx + 1) % QUEUE_SIZE;
                    if (nextWrite != sol2ReadIdx) {
                        sol2Queue[sol2WriteIdx] = targetTime; 
                        sol2WriteIdx = nextWrite; 
                        lastDetectedType = "PLST";
                    } else {
                        Serial.println("!!! ERROR: FIFO Queue 2 Overflow !!!");
                    }
                }
            }
        }
    }

    // ========================================================================
    // КЕРУВАННЯ ЦИКЛАМИ РОБОТИ ТА ОХОЛОДЖЕННЯ СОЛЕНОЇДІВ
    // ========================================================================

    // Перевірка та обробка черги для першого електромагнітного штовхача (Метал)
    if (sol1Queue[sol1ReadIdx] != 0 && millis() >= sol1Queue[sol1ReadIdx]) {
        // Захист: активація соленоїда лише після завершення періоду релаксації пружини (cooldown)
        if (!sol1ImpulseActive && millis() >= sol1CooldownTime) {
            sol1Queue[sol1ReadIdx] = 0; 
            sol1ReadIdx = (sol1ReadIdx + 1) % QUEUE_SIZE; 
            
            sol1ImpulseActive = true; 
            sol1TurnOffTime = millis() + solenoidImpulse;
            
            // Розрахунок часу повного завершення зворотного ходу рухомого осердя соленоїда (+150 мс)
            sol1CooldownTime = sol1TurnOffTime + 150; 
            
            solenoid1State = true; 
            digitalWrite(SOLENOID_1_PIN, HIGH); 
            lcdNeedsUpdate = true;
        }
        // Захисна функція скидання заблокованих записів у черзі
        else if (millis() - sol1Queue[sol1ReadIdx] > 3000) {
            sol1Queue[sol1ReadIdx] = 0;
            sol1ReadIdx = (sol1ReadIdx + 1) % QUEUE_SIZE;
            Serial.println("Dropped dead cube from Q1");
        }
    }
    
    // Автоматичне вимкнення імпульсу соленоїда 1 за таймером
    if (sol1ImpulseActive && millis() >= sol1TurnOffTime) { 
        sol1ImpulseActive = false; 
        solenoid1State = false; 
        digitalWrite(SOLENOID_1_PIN, LOW); 
        lcdNeedsUpdate = true; 
    }

    // Перевірка та обробка черги для другого електромагнітного штовхача (Пластик)
    if (sol2Queue[sol2ReadIdx] != 0 && millis() >= sol2Queue[sol2ReadIdx]) {
        if (!sol2ImpulseActive && millis() >= sol2CooldownTime) {
            sol2Queue[sol2ReadIdx] = 0; 
            sol2ReadIdx = (sol2ReadIdx + 1) % QUEUE_SIZE; 
            
            sol2ImpulseActive = true; 
            sol2TurnOffTime = millis() + solenoidImpulse;
            sol2CooldownTime = sol2TurnOffTime + 150; 
            
            solenoid2State = true; 
            digitalWrite(SOLENOID_2_PIN, HIGH); 
            lcdNeedsUpdate = true;
        }
        else if (millis() - sol2Queue[sol2ReadIdx] > 3000) {
            sol2Queue[sol2ReadIdx] = 0;
            sol2ReadIdx = (sol2ReadIdx + 1) % QUEUE_SIZE;
            Serial.println("Dropped dead cube from Q2");
        }
    }
    
    // Автоматичне вимкнення імпульсу соленоїда 2 за таймером
    if (sol2ImpulseActive && millis() >= sol2TurnOffTime) { 
        sol2ImpulseActive = false; 
        solenoid2State = false; 
        digitalWrite(SOLENOID_2_PIN, LOW); 
        lcdNeedsUpdate = true; 
    }
    
    // Регулярне неблокуюче оновлення дисплея та передача телеметрії
    if (millis() - lastLcdUpdate >= 250) { 
        lastLcdUpdate = millis(); 
        static int forceRefreshCounter = 0; 
        forceRefreshCounter++;
        
        if (lcdNeedsUpdate || forceRefreshCounter >= 8) { 
            updateLCD(); 
            lcdNeedsUpdate = false; 
            if (forceRefreshCounter >= 8) forceRefreshCounter = 0; 
        }
        sendTelemetry(); 
    }
}