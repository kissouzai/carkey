#include <WiFi.h>
#include <WebServer.h>
#include <NimBLEDevice.h>
#include <NimBLEServer.h>
#include <NimBLEHIDDevice.h>
#include <NimBLEScan.h>
#include <Preferences.h>
#include <Arduino.h>

// ===================== 硬件与时序配置 =====================
#define UNLOCK_PIN          23    // 解锁三极管基极(NPN高电平导通)
#define LOCK_WINDOW_PIN     22    // 锁车+升窗三极管
#define RADAR_PIN           21    // RCWL-0516人体雷达
#define LOCK_PULSE_MS       900
#define WINDOW_HOLD_MS      10000
#define STRANGER_TIMEOUT    10000
#define RADAR_DEBOUNCE_MS   200
#define BLE_CONNECT_DELAY   500
#define UNLOCK_COOLDOWN_MS  30000

// 休眠广播优化，防止手机蓝牙休眠断连
#define BLE_ADV_INTERVAL_SLEEP_MS 12000
#define GLOBAL_SLEEP_DELAY_MS     60000
#define BAT_LOW_VOLTAGE           12.2

// ===================== WiFi AP参数 =====================
const char AP_SSID[] = "闽C833YU";
const char AP_PWD[]  = "chengovo";
const IPAddress AP_LOCAL_IP(192,168,4,1);
const IPAddress AP_NETMASK(255,255,255,0);
WebServer webServer(80);

// ===================== 手机BLE配对配置 =====================
#define DEV_NAME "闽C833YU"
#define PIN_CODE 121315
#define PHONE_ADV_FAST 800    // 离线快速广播，加速重连
#define PHONE_ADV_SLOW 3200   // 在线省电慢速广播

static uint8_t hidReportMap[] = {
    0x05, 0x01,0x09, 0x06,0xA1, 0x01,0x05, 0x07,0x19, 0xE0,0x29, 0xE7,
    0x15, 0x00,0x25, 0x01,0x75, 0x01,0x95, 0x08,0x81, 0x02,0x95, 0x01,
    0x75, 0x08,0x81, 0x01,0x95, 0x06,0x75, 0x08,0x15, 0x00,0x25, 0x65,
    0x05, 0x07,0x19, 0x00,0x29, 0x65,0x81, 0x00,0xC0
};

// 门锁脉冲状态
bool pulseUnlockRun = false;
uint32_t pulseUnlockTick = 0;
bool lockPulseRun = false;
uint32_t lockPulseTick = 0;
bool windowHoldRun = false;
uint32_t windowHoldTick = 0;

// 蓝牙连接、雷达、解锁冷却
uint16_t disconnectHandle = 0;
uint32_t disconnectStartTick = 0;
bool waitDisconnect = false;
bool bleAuthorizedOnline = false;
bool radarHuman = false;
uint32_t radarLastChange = 0;
bool currentClientBonded = false;
bool unlockOnceFlag = false;
uint32_t bleConnectCompleteTick = 0;
uint32_t unlockCoolDownTick = 0;

// 休眠控制
bool systemSleepMode = false;
uint32_t sleepStartTick = 0;
uint32_t lastWebAccessTick = 0;

// 车主绑定开关存储
bool hasOwner = false;
bool allowNewBind = false;
bool autoSenseEnable = true;

NimBLEServer* bleServer;
NimBLEHIDDevice* hidKeyboard;
NimBLECharacteristic* hidInputReport;
Preferences flashStorage;

// ===================== NVS读写绑定配置 =====================
void loadAuthCfg() {
    flashStorage.begin("ble_auth_cfg", true);
    hasOwner = flashStorage.getBool("has_owner", false);
    allowNewBind = flashStorage.getBool("allow_new", false);
    autoSenseEnable = flashStorage.getBool("auto_sense", true);
    flashStorage.end();
}
void saveAuthCfg() {
    flashStorage.begin("ble_auth_cfg", false);
    flashStorage.putBool("has_owner", hasOwner);
    flashStorage.putBool("allow_new", allowNewBind);
    flashStorage.putBool("auto_sense", autoSenseEnable);
    flashStorage.end();
}
void clearAllBond() {
    flashStorage.begin("ble_auth_cfg", false);
    flashStorage.clear();
    flashStorage.end();
    hasOwner = false;
    allowNewBind = false;
    autoSenseEnable = true;
    NimBLEDevice::deleteAllBonds();
    bleAuthorizedOnline = false;
    currentClientBonded = false;
    unlockOnceFlag = false;
    unlockCoolDownTick = 0;
    systemSleepMode = false;
}

// ===================== 门锁输出驱动 =====================
void triggerUnlock() {
    if(millis() - pulseUnlockTick > 2000) {
        pulseUnlockRun = false;
        digitalWrite(UNLOCK_PIN, LOW);
    }
    if(pulseUnlockRun) return;
    pulseUnlockRun = true;
    pulseUnlockTick = millis();
    unlockCoolDownTick = millis();
    digitalWrite(UNLOCK_PIN, HIGH);
    Serial.println("输出解锁脉冲 23脚高电平");
}
void triggerLockAndWindow() {
    if(lockPulseRun) return;
    lockPulseRun = true;
    lockPulseTick = millis();
    digitalWrite(LOCK_WINDOW_PIN, HIGH);
    Serial.println("输出落锁升窗脉冲 22脚高电平");
    unlockOnceFlag = false;
}
void outputTimingTask() {
    if(pulseUnlockRun && millis() - pulseUnlockTick >= LOCK_PULSE_MS) {
        digitalWrite(UNLOCK_PIN, LOW);
        pulseUnlockRun = false;
    }
    if(lockPulseRun && millis() - lockPulseTick >= LOCK_PULSE_MS) {
        lockPulseRun = false;
        windowHoldRun = true;
        windowHoldTick = millis();
    }
    if(windowHoldRun && millis() - windowHoldTick >= WINDOW_HOLD_MS) {
        digitalWrite(LOCK_WINDOW_PIN, LOW);
        windowHoldRun = false;
    }
}

// ===================== 蓝牙配对鉴权回调 =====================
class BleSecurityCallback : public NimBLEServerCallbacks {
    uint32_t onPassKeyRequest() { return PIN_CODE; }
    void onConfirmPassKey(NimBLEConnInfo& connInfo, uint32_t inputPin) {}
    void onAuthenticationComplete(NimBLEConnInfo& connInfo) {
        bleAuthorizedOnline = true;
        currentClientBonded = true;
        bleConnectCompleteTick = millis();
        unlockOnceFlag = false;
        systemSleepMode = false;
        NimBLEAdvertising* adv = bleServer->getAdvertising();
        adv->setMinInterval(PHONE_ADV_SLOW);
        adv->setMaxInterval(PHONE_ADV_SLOW);
        if(!adv->isAdvertising()) adv->start();
        // 首次配对成功，自动关闭新设备绑定
        if(!hasOwner){
            hasOwner = true;
            allowNewBind = false;
            saveAuthCfg();
        }
    }
    void onConnect(NimBLEServer* server, NimBLEConnInfo& connInfo) {
        currentClientBonded = connInfo.isBonded();
        unlockOnceFlag = false;
        // 已有车主且禁止新绑定：陌生设备10秒自动断开
        if(!currentClientBonded){
            if(hasOwner && !allowNewBind){
                waitDisconnect = true;
                disconnectHandle = connInfo.getConnHandle();
                disconnectStartTick = millis();
                Serial.println("陌生未绑定手机接入，10秒后自动断开");
            }
        }else{
            bleAuthorizedOnline = true;
            bleConnectCompleteTick = millis();
            systemSleepMode = false;
            NimBLEAdvertising* adv = bleServer->getAdvertising();
            adv->setMinInterval(PHONE_ADV_SLOW);
            adv->setMaxInterval(PHONE_ADV_SLOW);
            if(!adv->isAdvertising()) adv->start();
        }
    }
    void onDisconnect(NimBLEServer* server, NimBLEConnInfo& connInfo, int reason) {
        waitDisconnect = false;
        disconnectHandle = 0;
        bleAuthorizedOnline = false;
        currentClientBonded = false;
        unlockOnceFlag = false;
        sleepStartTick = millis();
        triggerLockAndWindow();
        // 断开立刻切换快速广播，加速手机重连
        NimBLEAdvertising* adv = bleServer->getAdvertising();
        adv->setMinInterval(PHONE_ADV_FAST);
        adv->setMaxInterval(PHONE_ADV_FAST);
        adv->start();
        Serial.println("手机蓝牙断开，切换快速广播等待重连");
    }
};

// ===================== 网页权限校验 =====================
bool isWebLocalAuth(){
    IPAddress clientIp = webServer.client().remoteIP();
    if((clientIp & AP_NETMASK) == (AP_LOCAL_IP & AP_NETMASK)) return true;
    return currentClientBonded;
}

// ===================== 休眠逻辑 =====================
void enterSystemSleep() {
    if(systemSleepMode) return;
    systemSleepMode = true;
    WiFi.softAPdisconnect(true);
    NimBLEAdvertising* adv = bleServer->getAdvertising();
    adv->stop();
    adv->setMinInterval(BLE_ADV_INTERVAL_SLEEP_MS / 10);
    adv->setMaxInterval(BLE_ADV_INTERVAL_SLEEP_MS / 10);
    adv->start();
    Serial.println("进入低功耗休眠模式");
}
void exitSystemSleep() {
    if(!systemSleepMode) return;
    systemSleepMode = false;
    WiFi.softAPConfig(AP_LOCAL_IP, IPAddress(0,0,0,0), AP_NETMASK);
    WiFi.softAP(AP_SSID, AP_PWD);
    NimBLEAdvertising* adv = bleServer->getAdvertising();
    adv->stop();
    if(bleAuthorizedOnline){
        adv->setMinInterval(PHONE_ADV_SLOW);
        adv->setMaxInterval(PHONE_ADV_SLOW);
    }else{
        adv->setMinInterval(PHONE_ADV_FAST);
        adv->setMaxInterval(PHONE_ADV_FAST);
    }
    adv->start();
}
void sleepTickTask() {
    if(bleAuthorizedOnline || (millis() - lastWebAccessTick < 5000)){
        if(systemSleepMode) exitSystemSleep();
        sleepStartTick = millis();
        return;
    }
    if(!systemSleepMode && millis() - sleepStartTick >= GLOBAL_SLEEP_DELAY_MS) enterSystemSleep();
}

// ===================== 网页控制面板 =====================
void webRoot() {
    lastWebAccessTick = millis();
    bool webAuth = isWebLocalAuth();
    String strOwner = hasOwner ? "<span class='val-green'>已有车主绑定</span>" : "<span class='val-yellow'>暂无车主</span>";
    String strBind = allowNewBind ? "<span class='val-green'>允许新设备配对</span>" : "<span class='val-red'>禁止新设备配对</span>";
    String strSense = autoSenseEnable ? "<span class='val-green'>雷达自动解锁开启</span>" : "<span class='val-red'>雷达自动解锁关闭</span>";
    String strBtPhone = bleAuthorizedOnline ? "<span class='val-green'>车主手机已连接</span>" : "<span class='val-red'>手机离线</span>";
    String strRadar = radarHuman ? "<span class='val-green'>雷达检测到人</span>" : "<span class='val-red'>车内无人</span>";
    String strSleep = systemSleepMode ? "<span class='val-red'>休眠模式</span>" : "<span class='val-green'>正常活跃</span>";

    String html = R"HTML(
<!DOCTYPE html>
<html lang="zh-CN">
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width, initial-scale=1.0">
<title>车辆蓝牙控制系统</title>
<style>
*{margin:0;padding:0;box-sizing:border-box;font-family:system-ui}
body{background:#080c18;color:#e6f0ff;padding:16px}
.container{max-width:800px;margin:0 auto;display:flex;flex-direction:column;gap:20px}
.card{background:#0f172a;border:1px solid #2563eb40;border-radius:14px;padding:20px}
h2{color:#38bdf8;margin-bottom:16px;border-left:4px solid #38bdf8;padding-left:10px;font-size:19px}
.state-item{display:flex;justify-content:space-between;padding:10px 0;border-bottom:1px solid #1e293b}
.state-label{color:#94a3b8}
.val-green{color:#4ade80;font-weight:bold}
.val-red{color:#f87171;font-weight:bold}
.val-yellow{color:#facc15;font-weight:bold}
.btn-list{display:flex;flex-direction:column;gap:12px;margin-top:8px}
.btn{border:none;border-radius:10px;padding:14px 8px;font-size:16px;font-weight:bold;cursor:pointer;width:100%}
.btn-safe{background:#16a34a;color:#fff}
.btn-danger{background:#dc2626;color:#fff}
.btn-auth{background:#0ea5e9;color:#fff}
.btn-sleep{background:#6c2bd9;color:#fff}
.btn-warning{background:#eab308;color:#000}
.tip-unauth{color:#f87171;text-align:center;padding:12px;background:#1f1010;border-radius:8px;margin-top:10px}
</style>
</head>
<script>
async function send(url){
    let res = await fetch(url,{cache:"no-cache"});
    let txt = await res.text();
    alert("操作反馈：\n"+txt);
    location.reload();
}
</script>
<body>
<div class="container">
<div class="card">
<h2>系统运行状态</h2>
<div class="state-item"><span>车主绑定状态：</span>{{strOwner}}</div>
<div class="state-item"><span>新设备配对权限：</span>{{strBind}}</div>
<div class="state-item"><span>雷达自动解锁：</span>{{strSense}}</div>
<div class="state-item"><span>车主蓝牙连接：</span>{{strBtPhone}}</div>
<div class="state-item"><span>雷达人体检测：</span>{{strRadar}}</div>
<div class="state-item"><span>系统工作模式：</span>{{strSleep}}</div>
</div>
{{panel}}
</div>
</body></html>
)HTML";
    html.replace("{{strOwner}}", strOwner);
    html.replace("{{strBind}}", strBind);
    html.replace("{{strSense}}", strSense);
    html.replace("{{strBtPhone}}", strBtPhone);
    html.replace("{{strRadar}}", strRadar);
    html.replace("{{strSleep}}", strSleep);

    String panel = "";
    if(webAuth){
        panel += R"HTML(
<div class="card"><h2>门锁控制</h2>
<div class="btn-list">
<button class="btn btn-safe" onclick="send('/unlock')">手动解锁车辆</button>
<button class="btn btn-danger" onclick="send('/lock')">落锁+自动升窗</button>
</div></div>

<div class="card"><h2>雷达自动解锁开关</h2>
<div class="btn-list">
<button class="btn btn-safe" onclick="send('/senseon')">开启雷达靠近解锁</button>
<button class="btn btn-danger" onclick="send('/senseoff')">关闭雷达自动解锁</button>
</div></div>

<div class="card"><h2>新手机配对管理</h2>
<div class="btn-list">
<button class="btn btn-auth" onclick="send('/openauth')">允许新蓝牙设备配对绑定</button>
<button class="btn btn-warning" onclick="send('/closeauth')">禁止陌生设备配对</button>
</div></div>

<div class="card"><h2>低功耗休眠控制</h2>
<div class="btn-list">
<button class="btn btn-sleep" onclick="send('/forcesleep')">一键进入休眠省电</button>
</div></div>

<div class="card"><h2>系统重置维护</h2>
<div class="btn-list">
<button class="btn btn-danger" onclick="send('/clearall')">清空全部蓝牙绑定重置系统</button>
</div></div>
)HTML";
    }else{
        panel = "<div class='tip-unauth'>未通过内网/车主蓝牙授权，仅查看状态，无法操作功能</div>";
    }
    html.replace("{{panel}}", panel);
    webServer.send(200, "text/html; charset=utf-8", html);
}

// ===================== 网页全部接口 =====================
void webOpenAuth() {
    if(!isWebLocalAuth()){
        webServer.send(200,"text/plain;charset=utf-8","权限不足，仅授权用户可操作配对开关");
        return;
    }
    allowNewBind = true;
    saveAuthCfg();
    webServer.send(200,"text/plain;charset=utf-8","已开启新设备配对权限，新手机可搜索配对");
}
void webCloseAuth() {
    if(!isWebLocalAuth()){
        webServer.send(200,"text/plain;charset=utf-8","权限不足，仅授权用户可操作配对开关");
        return;
    }
    allowNewBind = false;
    saveAuthCfg();
    webServer.send(200,"text/plain;charset=utf-8","已关闭陌生设备配对，未绑定手机10秒自动断开");
}
void webForceSleep() {
    if(isWebLocalAuth()){
        enterSystemSleep();
        webServer.send(200,"text/plain;charset=utf-8","系统已进入低功耗休眠");
    }else{
        webServer.send(200,"text/plain;charset=utf-8","权限不足");
    }
}
void webSenseOn() {
    if(isWebLocalAuth()){
        autoSenseEnable=true; saveAuthCfg();
        webServer.send(200,"text/plain;charset=utf-8","雷达自动解锁已开启");
    }
}
void webSenseOff() {
    if(isWebLocalAuth()){
        autoSenseEnable=false; saveAuthCfg();
        webServer.send(200,"text/plain;charset=utf-8","雷达自动解锁已关闭");
    }
}
void webClearAll() {
    if(isWebLocalAuth()){
        clearAllBond();
        webServer.send(200,"text/plain;charset=utf-8","所有蓝牙绑定、车主信息已清空，重启可重新配对");
    }
}
void webManualUnlock() {
    if(isWebLocalAuth()){ triggerUnlock(); webServer.send(200,"text/plain;charset=utf-8","解锁脉冲已输出"); }
}
void webManualLock() {
    if(isWebLocalAuth()){ triggerLockAndWindow(); webServer.send(200,"text/plain;charset=utf-8","落锁升窗脉冲已输出"); }
}

// ===================== WiFi热点与网页服务初始化 =====================
void initWeb() {
    WiFi.softAPConfig(AP_LOCAL_IP, IPAddress(0,0,0,0), AP_NETMASK);
    WiFi.softAP(AP_SSID, AP_PWD);
    webServer.on("/", webRoot);
    webServer.on("/openauth", webOpenAuth);
    webServer.on("/closeauth", webCloseAuth);
    webServer.on("/forcesleep", webForceSleep);
    webServer.on("/senseon", webSenseOn);
    webServer.on("/senseoff", webSenseOff);
    webServer.on("/clearall", webClearAll);
    webServer.on("/unlock", webManualUnlock);
    webServer.on("/lock", webManualLock);
    webServer.begin();
    Serial.print("WiFi热点IP："); Serial.println(WiFi.softAPIP().toString());
}

// 雷达防抖检测
void radarScan() {
    bool rawRead = (digitalRead(RADAR_PIN) == HIGH);
    uint32_t now = millis();
    if(rawRead != radarHuman){
        if(now - radarLastChange >= RADAR_DEBOUNCE_MS){
            radarHuman = rawRead;
            radarLastChange = now;
            if(!radarHuman){ unlockOnceFlag = false; unlockCoolDownTick = 0; }
        }
    }
}

// 雷达靠近自动解锁逻辑
void autoUnlockControl() {
    if(millis() - unlockCoolDownTick < UNLOCK_COOLDOWN_MS) return;
    if(autoSenseEnable && bleAuthorizedOnline && radarHuman && !pulseUnlockRun && !unlockOnceFlag && (millis() - bleConnectCompleteTick >= BLE_CONNECT_DELAY)){
        triggerUnlock();
        unlockOnceFlag = true;
    }
}

void setup() {
    Serial.begin(115200);
    delay(2000);
    loadAuthCfg();

    pinMode(UNLOCK_PIN, OUTPUT);
    pinMode(LOCK_WINDOW_PIN, OUTPUT);
    pinMode(RADAR_PIN, INPUT);
    digitalWrite(UNLOCK_PIN, LOW);
    digitalWrite(LOCK_WINDOW_PIN, LOW);

    initWeb();
    sleepStartTick = millis();

    NimBLEDevice::init(DEV_NAME);
    NimBLEScan* pBLEScan = NimBLEDevice::getScan();
    pBLEScan->setActiveScan(true);
    NimBLEDevice::setPower(ESP_PWR_LVL_P7);
    NimBLEDevice::setSecurityIOCap(BLE_HS_IO_DISPLAY_ONLY);
    NimBLEDevice::setSecurityAuth(true, true, true);
    NimBLEDevice::setSecurityPasskey(PIN_CODE);

    bleServer = NimBLEDevice::createServer();
    bleServer->setCallbacks(new BleSecurityCallback());
    NimBLEService* devInfoSvc = bleServer->createService(NimBLEUUID((uint16_t)0x180A));
    devInfoSvc->createCharacteristic(NimBLEUUID((uint16_t)0x2A29), NIMBLE_PROPERTY::READ)->setValue("chengovo");
    devInfoSvc->createCharacteristic(NimBLEUUID((uint16_t)0x2A24), NIMBLE_PROPERTY::READ)->setValue(DEV_NAME);
    devInfoSvc->createCharacteristic(NimBLEUUID((uint16_t)0x2A26), NIMBLE_PROPERTY::READ)->setValue("1.0.0");
    devInfoSvc->createCharacteristic(NimBLEUUID((uint16_t)0x2A27), NIMBLE_PROPERTY::READ)->setValue("ESP32");
    devInfoSvc->start();

    hidKeyboard = new NimBLEHIDDevice(bleServer);
    hidKeyboard->setReportMap(hidReportMap, sizeof(hidReportMap));
    hidKeyboard->setManufacturer("chengovo");
    hidKeyboard->setHidInfo(0x01, 0x01);
    hidKeyboard->startServices();
    hidInputReport = hidKeyboard->getInputReport(0);

    NimBLEAdvertising* adv = NimBLEDevice::getAdvertising();
    NimBLEAdvertisementData advData;
    advData.setFlags(0x06);
    advData.setName(DEV_NAME);
    advData.addServiceUUID(NimBLEUUID((uint16_t)0x1812));
    advData.addServiceUUID(NimBLEUUID((uint16_t)0x180A));
    adv->setAdvertisementData(advData);
    adv->setMinInterval(PHONE_ADV_FAST);
    adv->setMaxInterval(PHONE_ADV_FAST);
    adv->start();

    Serial.println("系统启动完成｜已移除全部OBD蓝牙｜网页支持开启/关闭新设备配对");
}

void loop() {
    webServer.handleClient();
    radarScan();
    autoUnlockControl();
    outputTimingTask();
    sleepTickTask();

    NimBLEAdvertising* adv = NimBLEDevice::getAdvertising();
    if(!adv->isAdvertising()) adv->start();

    if(waitDisconnect && millis() - disconnectStartTick >= STRANGER_TIMEOUT){
        bleServer->disconnect(disconnectHandle);
        waitDisconnect = false;
        disconnectHandle = 0;
        Serial.println("陌生设备超时，已自动断开蓝牙");
    }
    delay(80);
}