#include "lab_tools.h"

#include "application.h"
#include "assets/lang_config.h"
#include "board.h"
#include "display.h"
#include "mcp_server.h"

#include <cJSON.h>
#include <driver/uart.h>
#include <dirent.h>
#include <driver/gpio.h>
#include <driver/i2c_master.h>
#include <driver/ledc.h>
#include <driver/rmt_encoder.h>
#include <driver/rmt_rx.h>
#include <driver/rmt_tx.h>
#include <driver/sdspi_host.h>
#include <driver/spi_common.h>
#include <driver/temperature_sensor.h>
#include <esp_app_desc.h>
#include <esp_chip_info.h>
#include <esp_flash.h>
#include <esp_heap_caps.h>
#include <esp_idf_version.h>
#include <esp_log.h>
#include <esp_mac.h>
#include <esp_netif.h>
#include <esp_ota_ops.h>
#include <esp_partition.h>
#include <esp_system.h>
#include <esp_timer.h>
#include <esp_vfs_fat.h>
#include <esp_wifi.h>
#include <fcntl.h>
#include <lwip/sockets.h>
#include <ping/ping_sock.h>
#include <ctime>
#include <memory>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <lwip/netdb.h>
#include <sdmmc_cmd.h>
#include <sys/stat.h>
#include <unistd.h>

#include <atomic>
#include <functional>
#include <optional>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <deque>
#include <map>
#include <mutex>
#include <string>
#include <vector>

#define TAG "LabTools"

namespace lab_tools {
namespace {

// Grove port A of the Cardputer: G2 is SDA, G1 is SCL.
constexpr gpio_num_t kGroveSda = GPIO_NUM_2;
constexpr gpio_num_t kGroveScl = GPIO_NUM_1;

// microSD slot, on its own SPI bus (the display uses SPI3).
constexpr spi_host_device_t kSdHost = SPI2_HOST;
constexpr gpio_num_t kSdSck = GPIO_NUM_40;
constexpr gpio_num_t kSdMiso = GPIO_NUM_39;
constexpr gpio_num_t kSdMosi = GPIO_NUM_14;
constexpr gpio_num_t kSdCs = GPIO_NUM_12;
constexpr const char* kSdMount = "/sdcard";
constexpr const char* kBaseDir = "/sdcard/xiaozhi";
constexpr const char* kScriptDir = "/sdcard/xiaozhi/scripts";
constexpr const char* kLogDir = "/sdcard/xiaozhi/logs";

constexpr ledc_timer_t kPwmTimer = LEDC_TIMER_2;      // timer 0 drives the backlight
constexpr ledc_channel_t kPwmChannel = LEDC_CHANNEL_2;
constexpr int kMaxScriptBytes = 4096;
constexpr int kMaxSyncRunMs = 20000;

// Guards the Grove pins, the I2C bus and the SD card: tools and the background script share them.
std::recursive_mutex g_hw;
i2c_master_bus_handle_t g_bus = nullptr;
int g_pwm_pin = -1;
// Who drives the Grove pins now, for the dashboard and selftest. Atomic: read without taking g_hw.
enum GroveMode : int { kGroveFree, kGroveI2c, kGrovePwm, kGroveIr, kGroveInput, kGroveUart };
std::atomic<int> g_grove_mode{kGroveFree};
std::atomic<int> g_grove_pin{-1};

void SetGrove(GroveMode mode, int pin = -1) {
    g_grove_mode = mode;
    g_grove_pin = pin;
}

// The UART reader keeps its pin until stopped; everything else must leave the port alone meanwhile.
bool GroveHeldByUart() { return g_grove_mode == kGroveUart; }
constexpr const char* kGroveBusyText = "The Grove port is in use by the UART console reader: stop it first";

std::string GroveOwnerText() {
    static const char* const kNames[] = {"free", "I2C", "PWM", "IR", "input", "UART"};
    int mode = g_grove_mode;
    std::string text = kNames[mode];
    int pin = g_grove_pin;
    if (pin == GPIO_NUM_1) text += " G1";
    if (pin == GPIO_NUM_2) text += " G2";
    return text;
}
sdmmc_card_t* g_card = nullptr;
temperature_sensor_handle_t g_tsens = nullptr;

using Result = std::expected<cJSON*, std::string>;

esp_err_t EnsureSd();
std::string RunningScriptName();
void ApplyPassport(cJSON* reading);
Result IrSend(const std::string& name, int repeats);
bool IrCodeIsToggle(const std::string& name);
Result LanAction(const std::string& action, const std::string& name, const std::string& host, int port);
Result UartMatch(const std::string& pattern);
std::string NowText();
bool WriteJsonFile(const std::string& path, const cJSON* json);
bool DecodeIr(const std::vector<int>& us, std::string& protocol, int& bits, uint32_t& data);

// ---------------------------------------------------------------- physical confirmation
// Actions that drive outputs, rewrite data or leave this firmware never run on the model's word:
// the firmware shows them on screen and runs them only after Enter is pressed on the keyboard.

constexpr int64_t kConfirmWindowUs = 30 * 1000 * 1000;

struct PendingAction {
    std::string summary;
    std::function<std::string()> run;  // returns the text shown when it completes
    int64_t deadline_us = 0;
    McpServer::DeferredReply reply;    // set when a voice tool waits for the outcome
    uint32_t id = 0;
};

// A voice tool keeps its call open until the key is pressed, so the assistant learns the real outcome.
// The window is shorter than the screen prompt's so the cloud does not give up on the call first.
constexpr int64_t kDeferredWindowUs = 20 * 1000 * 1000;
uint32_t g_pending_seq = 0;
esp_timer_handle_t g_pending_timer = nullptr;

std::mutex g_pending_mutex;
std::optional<PendingAction> g_pending;

void Notify(const std::string& text, int ms, bool beep) {
    auto& app = Application::GetInstance();
    app.Schedule([text, ms, beep, &app]() {
        if (auto display = Board::GetInstance().GetDisplay()) display->ShowNotification(text, ms);
        if (beep) app.PlaySound(Lang::Sounds::OGG_EXCLAMATION);
    });
}

void SendDeferred(McpServer::DeferredReply reply, const std::string& text) {
    if (!reply) return;
    Application::GetInstance().Schedule([reply, text]() { reply(text); });
}

void PendingTimeout(void* arg) {
    uint32_t id = static_cast<uint32_t>(reinterpret_cast<uintptr_t>(arg));
    McpServer::DeferredReply reply;
    std::string summary;
    {
        std::lock_guard<std::mutex> lock(g_pending_mutex);
        if (!g_pending || g_pending->id != id) return;
        reply = g_pending->reply;
        summary = g_pending->summary;
        g_pending.reset();
    }
    Notify("Conferma scaduta: " + summary, 3000, false);
    SendDeferred(reply, "Not done: the user did not press Enter within 20 s (" + summary + ").");
}

Result RequestConfirmation(const std::string& summary, std::function<std::string()> run) {
    {
        std::lock_guard<std::mutex> lock(g_pending_mutex);
        // Never replace a request the user may be reading: the key would confirm something else.
        if (g_pending && esp_timer_get_time() < g_pending->deadline_us) {
            return std::unexpected("Another action is waiting for Enter on the device (" + g_pending->summary +
                                   "). Ask the user to confirm or cancel it first.");
        }
        auto reply = McpServer::GetInstance().DeferReply();
        int64_t window = reply ? kDeferredWindowUs : kConfirmWindowUs;
        g_pending = PendingAction{summary, std::move(run), esp_timer_get_time() + window, reply, ++g_pending_seq};
        if (reply) {
            if (g_pending_timer) {
                esp_timer_stop(g_pending_timer);
                esp_timer_delete(g_pending_timer);
                g_pending_timer = nullptr;
            }
            esp_timer_create_args_t args = {};
            args.callback = PendingTimeout;
            args.arg = reinterpret_cast<void*>(static_cast<uintptr_t>(g_pending->id));
            args.name = "lab_confirm";
            if (esp_timer_create(&args, &g_pending_timer) == ESP_OK) esp_timer_start_once(g_pending_timer, window);
        }
    }
    Notify("CONFERMA: " + summary + "\n[Invio] si  [Esc] no", 30000, true);
    cJSON* out = cJSON_CreateObject();
    cJSON_AddStringToObject(out, "status", "waiting_for_key");
    cJSON_AddStringToObject(out, "action", summary.c_str());
    cJSON_AddStringToObject(out, "note", "Not done yet. Tell the user to check the screen and press Enter on the "
                                         "Cardputer within 30 s to confirm (Esc cancels). The result appears on screen.");
    // Voice calls never see this object: their answer arrives after the key press (see DeferReply).
    return out;
}

// Drops the result object of an action and keeps only a one-line outcome for the screen.
std::string Outcome(Result r, const std::string& done) {
    if (!r) return "Errore: " + r.error();
    cJSON_Delete(*r);
    return done;
}

}  // namespace

bool ResolveConfirmation(bool accept) {
    PendingAction action;
    {
        std::lock_guard<std::mutex> lock(g_pending_mutex);
        if (!g_pending) return false;
        action = std::move(*g_pending);
        g_pending.reset();
    }
    if (esp_timer_get_time() > action.deadline_us) {
        Notify("Conferma scaduta: " + action.summary, 3000, false);
        SendDeferred(action.reply, "Not done: the user did not press Enter in time (" + action.summary + ").");
        return false;  // let the key do its normal job
    }
    if (!accept) {
        Notify("Annullato: " + action.summary, 3000, false);
        SendDeferred(action.reply, "Cancelled: the user pressed Esc (" + action.summary + ").");
        return true;
    }
    auto run = std::move(action.run);
    auto reply = action.reply;
    Application::GetInstance().Schedule([run, reply]() {
        std::string outcome = run();
        Notify(outcome, 6000, true);
        if (reply) reply("Confirmed with Enter and executed on the device. Outcome: " + outcome);
    });
    return true;
}

namespace {

std::string Hex(int value) {
    char buf[8];
    snprintf(buf, sizeof(buf), "0x%02X", value);
    return buf;
}

bool ParseInt(const std::string& text, int& out) {
    if (text.empty()) return false;
    char* end = nullptr;
    long value = strtol(text.c_str(), &end, 0);
    if (end == text.c_str() || *end != '\0') return false;
    out = static_cast<int>(value);
    return true;
}

// Accepts "G1", "G2", "1" or "2": only the Grove pins are offered, every other pin is in use.
bool ParseGrovePin(const std::string& text, gpio_num_t& pin) {
    std::string t = text;
    if (!t.empty() && (t[0] == 'G' || t[0] == 'g')) t = t.substr(1);
    if (t == "1") { pin = kGroveScl; return true; }
    if (t == "2") { pin = kGroveSda; return true; }
    return false;
}

// Reads an address or number given as JSON number or as string ("0x76", "118").
bool JsonInt(const cJSON* item, int& out) {
    if (cJSON_IsNumber(item)) { out = item->valueint; return true; }
    if (cJSON_IsString(item)) return ParseInt(item->valuestring, out);
    return false;
}

// ---------------------------------------------------------------- Grove pins

void StopPwm() {
    if (g_pwm_pin < 0) return;
    ledc_stop(LEDC_LOW_SPEED_MODE, kPwmChannel, 0);
    gpio_reset_pin(static_cast<gpio_num_t>(g_pwm_pin));
    g_pwm_pin = -1;
    SetGrove(kGroveFree);
}

void ReleaseI2c() {
    if (g_bus == nullptr) return;
    i2c_del_master_bus(g_bus);
    g_bus = nullptr;
    SetGrove(kGroveFree);
}

esp_err_t EnsureI2c() {
    if (g_bus != nullptr) return ESP_OK;
    if (GroveHeldByUart()) return ESP_ERR_INVALID_STATE;
    StopPwm();
    i2c_master_bus_config_t cfg = {};
    cfg.i2c_port = -1;
    cfg.sda_io_num = kGroveSda;
    cfg.scl_io_num = kGroveScl;
    cfg.clk_source = I2C_CLK_SRC_DEFAULT;
    cfg.glitch_ignore_cnt = 7;
    cfg.flags.enable_internal_pullup = true;
    esp_err_t err = i2c_new_master_bus(&cfg, &g_bus);
    if (err == ESP_OK) SetGrove(kGroveI2c);
    return err;
}

esp_err_t I2cTransfer(int addr, const uint8_t* tx, size_t tx_len, uint8_t* rx, size_t rx_len, int wait_ms = 0) {
    esp_err_t err = EnsureI2c();
    if (err != ESP_OK) return err;
    i2c_device_config_t dev_cfg = {};
    dev_cfg.dev_addr_length = I2C_ADDR_BIT_LEN_7;
    dev_cfg.device_address = static_cast<uint16_t>(addr);
    dev_cfg.scl_speed_hz = 100000;
    i2c_master_dev_handle_t dev = nullptr;
    err = i2c_master_bus_add_device(g_bus, &dev_cfg, &dev);
    if (err != ESP_OK) return err;
    if (tx_len > 0 && rx_len > 0 && wait_ms == 0) {
        err = i2c_master_transmit_receive(dev, tx, tx_len, rx, rx_len, 100);
    } else {
        if (tx_len > 0) err = i2c_master_transmit(dev, tx, tx_len, 100);
        if (err == ESP_OK && wait_ms > 0) vTaskDelay(pdMS_TO_TICKS(wait_ms));
        if (err == ESP_OK && rx_len > 0) err = i2c_master_receive(dev, rx, rx_len, 100);
    }
    i2c_master_bus_rm_device(dev);
    return err;
}

bool I2cPresent(int addr) {
    return EnsureI2c() == ESP_OK && i2c_master_probe(g_bus, static_cast<uint16_t>(addr), 50) == ESP_OK;
}

const char* KnownDevice(int addr) {
    switch (addr) {
        case 0x1E: return "HMC5883L magnetometer";
        case 0x23: return "BH1750 light sensor";
        case 0x29: return "VL53L0X/VL53L1X ToF or TCS34725 colour";
        case 0x38: return "AHT10/AHT20 temperature/humidity";
        case 0x3C: case 0x3D: return "SSD1306/SH1106 OLED";
        case 0x40: return "INA219/INA226 power monitor or HDC1080";
        case 0x44: case 0x45: return "SHT3x/SHT4x temperature/humidity";
        case 0x48: case 0x49: return "ADS1115 ADC or TMP102";
        case 0x5A: return "MLX90614 IR thermometer or CCS811";
        case 0x5C: return "BH1750 (alt) or AM2320";
        case 0x62: return "SCD4x CO2";
        case 0x68: case 0x69: return "MPU6050/MPU9250 IMU or DS3231 RTC";
        case 0x70: return "TCA9548A I2C mux";
        case 0x76: case 0x77: return "BME280/BMP280/BMP180 pressure";
        default: return nullptr;
    }
}

// ---------------------------------------------------------------- sensors

uint8_t Crc8(const uint8_t* data, int len) {
    uint8_t crc = 0xFF;
    for (int i = 0; i < len; ++i) {
        crc ^= data[i];
        for (int b = 0; b < 8; ++b) crc = (crc & 0x80) ? (crc << 1) ^ 0x31 : (crc << 1);
    }
    return crc;
}

bool ReadSht(int addr, cJSON* out) {
    uint8_t d[6];
    uint8_t sht4 = 0xFD;
    if (I2cTransfer(addr, &sht4, 1, d, 6, 10) == ESP_OK && Crc8(d, 2) == d[2] && Crc8(d + 3, 2) == d[5]) {
        cJSON_AddStringToObject(out, "sensor", "SHT4x");
        cJSON_AddNumberToObject(out, "temperature_c", std::round((-45 + 175.0 * ((d[0] << 8) | d[1]) / 65535) * 100) / 100);
        cJSON_AddNumberToObject(out, "humidity_pct", std::round((-6 + 125.0 * ((d[3] << 8) | d[4]) / 65535) * 10) / 10);
        uint8_t serial_cmd = 0x89, sn[6];
        if (I2cTransfer(addr, &serial_cmd, 1, sn, 6, 2) == ESP_OK && Crc8(sn, 2) == sn[2] && Crc8(sn + 3, 2) == sn[5]) {
            char text[12];
            snprintf(text, sizeof(text), "%02X%02X%02X%02X", sn[0], sn[1], sn[3], sn[4]);
            cJSON_AddStringToObject(out, "serial", text);
        }
        return true;
    }
    uint8_t sht3[2] = {0x24, 0x00};
    if (I2cTransfer(addr, sht3, 2, d, 6, 20) == ESP_OK && Crc8(d, 2) == d[2] && Crc8(d + 3, 2) == d[5]) {
        cJSON_AddStringToObject(out, "sensor", "SHT3x");
        cJSON_AddNumberToObject(out, "temperature_c", std::round((-45 + 175.0 * ((d[0] << 8) | d[1]) / 65535) * 100) / 100);
        cJSON_AddNumberToObject(out, "humidity_pct", std::round((100.0 * ((d[3] << 8) | d[4]) / 65535) * 10) / 10);
        uint8_t serial_cmd[2] = {0x37, 0x80}, sn[6];
        if (I2cTransfer(addr, serial_cmd, 2, sn, 6, 2) == ESP_OK && Crc8(sn, 2) == sn[2] && Crc8(sn + 3, 2) == sn[5]) {
            char text[12];
            snprintf(text, sizeof(text), "%02X%02X%02X%02X", sn[0], sn[1], sn[3], sn[4]);
            cJSON_AddStringToObject(out, "serial", text);
        }
        return true;
    }
    return false;
}

bool ReadAht(int addr, cJSON* out) {
    uint8_t status = 0;
    if (I2cTransfer(addr, nullptr, 0, &status, 1) != ESP_OK) return false;
    if (!(status & 0x08)) {
        uint8_t init[3] = {0xBE, 0x08, 0x00};
        I2cTransfer(addr, init, 3, nullptr, 0, 10);
    }
    uint8_t trigger[3] = {0xAC, 0x33, 0x00};
    uint8_t d[7];
    if (I2cTransfer(addr, trigger, 3, d, 7, 85) != ESP_OK || (d[0] & 0x80)) return false;
    uint32_t hum = (static_cast<uint32_t>(d[1]) << 12) | (d[2] << 4) | (d[3] >> 4);
    uint32_t temp = (static_cast<uint32_t>(d[3] & 0x0F) << 16) | (d[4] << 8) | d[5];
    cJSON_AddStringToObject(out, "sensor", "AHT1x/AHT2x");
    cJSON_AddNumberToObject(out, "temperature_c", std::round((temp * 200.0 / 1048576 - 50) * 100) / 100);
    cJSON_AddNumberToObject(out, "humidity_pct", std::round((hum * 100.0 / 1048576) * 10) / 10);
    return true;
}

bool ReadBmx280(int addr, cJSON* out) {
    uint8_t reg = 0xD0, id = 0;
    if (I2cTransfer(addr, &reg, 1, &id, 1) != ESP_OK || (id != 0x58 && id != 0x60)) return false;
    bool bme = id == 0x60;
    uint8_t c[24];
    reg = 0x88;
    if (I2cTransfer(addr, &reg, 1, c, 24) != ESP_OK) return false;
    auto u16 = [&](int i) { return static_cast<uint16_t>(c[i] | (c[i + 1] << 8)); };
    auto s16 = [&](int i) { return static_cast<int16_t>(u16(i)); };
    double t1 = u16(0), t2 = s16(2), t3 = s16(4);
    double p1 = u16(6), p2 = s16(8), p3 = s16(10), p4 = s16(12), p5 = s16(14), p6 = s16(16), p7 = s16(18),
           p8 = s16(20), p9 = s16(22);
    uint8_t h[8] = {};
    if (bme) {
        reg = 0xA1;
        I2cTransfer(addr, &reg, 1, h, 1);
        reg = 0xE1;
        I2cTransfer(addr, &reg, 1, h + 1, 7);
        uint8_t hum_ctrl[2] = {0xF2, 0x01};
        I2cTransfer(addr, hum_ctrl, 2, nullptr, 0);
    }
    uint8_t meas[2] = {0xF4, 0x25};  // temperature x1, pressure x1, forced mode
    I2cTransfer(addr, meas, 2, nullptr, 0, 15);
    uint8_t d[8];
    reg = 0xF7;
    if (I2cTransfer(addr, &reg, 1, d, bme ? 8 : 6) != ESP_OK) return false;
    int32_t adc_p = (d[0] << 12) | (d[1] << 4) | (d[2] >> 4);
    int32_t adc_t = (d[3] << 12) | (d[4] << 4) | (d[5] >> 4);

    double v1 = (adc_t / 16384.0 - t1 / 1024.0) * t2;
    double v2 = (adc_t / 131072.0 - t1 / 8192.0) * (adc_t / 131072.0 - t1 / 8192.0) * t3;
    double t_fine = v1 + v2;
    double temperature = t_fine / 5120.0;

    v1 = t_fine / 2.0 - 64000.0;
    v2 = v1 * v1 * p6 / 32768.0 + v1 * p5 * 2.0;
    v2 = v2 / 4.0 + p4 * 65536.0;
    v1 = (p3 * v1 * v1 / 524288.0 + p2 * v1) / 524288.0;
    v1 = (1.0 + v1 / 32768.0) * p1;
    double pressure = 0;
    if (v1 != 0) {
        pressure = 1048576.0 - adc_p;
        pressure = (pressure - v2 / 4096.0) * 6250.0 / v1;
        v1 = p9 * pressure * pressure / 2147483648.0;
        v2 = pressure * p8 / 32768.0;
        pressure = pressure + (v1 + v2 + p7) / 16.0;
    }
    cJSON_AddStringToObject(out, "sensor", bme ? "BME280" : "BMP280");
    cJSON_AddNumberToObject(out, "temperature_c", std::round(temperature * 100) / 100);
    cJSON_AddNumberToObject(out, "pressure_hpa", std::round(pressure) / 100);
    if (bme) {
        int32_t adc_h = (d[6] << 8) | d[7];
        double h1 = h[0], h2 = static_cast<int16_t>(h[1] | (h[2] << 8)), h3 = h[3];
        double h4 = static_cast<int16_t>((static_cast<int8_t>(h[4]) * 16) | (h[5] & 0x0F));
        double h5 = static_cast<int16_t>((static_cast<int8_t>(h[6]) * 16) | (h[5] >> 4));
        double h6 = static_cast<int8_t>(h[7]);
        double hum = t_fine - 76800.0;
        hum = (adc_h - (h4 * 64.0 + h5 / 16384.0 * hum)) *
              (h2 / 65536.0 * (1.0 + h6 / 67108864.0 * hum * (1.0 + h3 / 67108864.0 * hum)));
        hum = hum * (1.0 - h1 * hum / 524288.0);
        hum = std::fmin(100.0, std::fmax(0.0, hum));
        cJSON_AddNumberToObject(out, "humidity_pct", std::round(hum * 10) / 10);
    }
    return true;
}

// addr < 0 means "the first supported sensor found on the bus". Raw values, no calibration.
Result ReadSensorRaw(int addr) {
    std::lock_guard<std::recursive_mutex> lock(g_hw);
    if (EnsureI2c() != ESP_OK) return std::unexpected("Cannot start I2C on the Grove port");
    std::vector<int> candidates;
    if (addr >= 0) candidates.push_back(addr);
    else candidates = {0x44, 0x45, 0x38, 0x76, 0x77};
    for (int a : candidates) {
        if (!I2cPresent(a)) continue;
        cJSON* out = cJSON_CreateObject();
        cJSON_AddStringToObject(out, "addr", Hex(a).c_str());
        bool ok = false;
        if (a == 0x44 || a == 0x45) ok = ReadSht(a, out);
        else if (a == 0x38) ok = ReadAht(a, out);
        else if (a == 0x76 || a == 0x77) ok = ReadBmx280(a, out);
        if (ok) return out;
        cJSON_Delete(out);
        if (addr >= 0) return std::unexpected("Device at " + Hex(a) + " answers but is not a supported sensor (SHT3x/SHT4x, AHT1x/2x, BMP280/BME280). Use i2c read.");
    }
    return std::unexpected(addr >= 0 ? "No device answers at " + Hex(addr)
                                     : std::string("No supported sensor found on the Grove port"));
}

// Calibrated reading: applies the sensor passport offsets and updates the passport on the SD card.
Result ReadSensor(int addr) {
    std::lock_guard<std::recursive_mutex> lock(g_hw);
    Result r = ReadSensorRaw(addr);
    if (!r) return r;
    ApplyPassport(*r);
    // Derived values from calibrated temperature and humidity (Magnus formula): condensation forms on
    // surfaces colder than the dew point; absolute humidity tells whether airing adds or removes moisture.
    const cJSON* t = cJSON_GetObjectItem(*r, "temperature_c");
    const cJSON* rh = cJSON_GetObjectItem(*r, "humidity_pct");
    if (cJSON_IsNumber(t) && cJSON_IsNumber(rh) && rh->valuedouble > 0) {
        double tc = t->valuedouble, h = rh->valuedouble;
        double g = std::log(h / 100.0) + 17.62 * tc / (243.12 + tc);
        double dew = 243.12 * g / (17.62 - g);
        double absolute = 216.7 * (h / 100.0 * 6.112 * std::exp(17.62 * tc / (243.12 + tc))) / (273.15 + tc);
        cJSON_AddNumberToObject(*r, "dew_point_c", std::round(dew * 10) / 10);
        cJSON_AddNumberToObject(*r, "abs_humidity_gm3", std::round(absolute * 10) / 10);
    }
    return r;
}

// ---------------------------------------------------------------- I2C and pin actions

Result I2cScan() {
    std::lock_guard<std::recursive_mutex> lock(g_hw);
    if (EnsureI2c() != ESP_OK) return std::unexpected("Cannot start I2C on the Grove port");
    cJSON* out = cJSON_CreateObject();
    cJSON* devices = cJSON_AddArrayToObject(out, "devices");
    for (int a = 0x08; a < 0x78; ++a) {
        if (!I2cPresent(a)) continue;
        cJSON* d = cJSON_CreateObject();
        cJSON_AddStringToObject(d, "addr", Hex(a).c_str());
        const char* name = KnownDevice(a);
        cJSON_AddStringToObject(d, "likely", name ? name : "unknown");
        cJSON_AddItemToArray(devices, d);
    }
    cJSON_AddStringToObject(out, "pins", "SDA=G2 SCL=G1, 100 kHz, internal pull-ups");
    return out;
}

Result I2cRead(int addr, int reg, int len) {
    if (addr < 0x08 || addr > 0x77 || len < 1 || len > 32) return std::unexpected("addr must be 0x08-0x77 and len 1-32");
    std::lock_guard<std::recursive_mutex> lock(g_hw);
    uint8_t buf[32];
    uint8_t r = static_cast<uint8_t>(reg);
    esp_err_t err = reg >= 0 ? I2cTransfer(addr, &r, 1, buf, len) : I2cTransfer(addr, nullptr, 0, buf, len);
    if (err != ESP_OK) return std::unexpected("I2C read failed: " + std::string(esp_err_to_name(err)));
    cJSON* out = cJSON_CreateObject();
    cJSON* bytes = cJSON_AddArrayToObject(out, "bytes");
    for (int i = 0; i < len; ++i) cJSON_AddItemToArray(bytes, cJSON_CreateString(Hex(buf[i]).c_str()));
    cJSON_AddNumberToObject(out, "value", len >= 2 ? (buf[0] << 8) | buf[1] : buf[0]);
    return out;
}

Result I2cWrite(int addr, int reg, const std::vector<uint8_t>& data) {
    if (addr < 0x08 || addr > 0x77 || data.size() > 31) return std::unexpected("addr must be 0x08-0x77, at most 31 data bytes");
    std::lock_guard<std::recursive_mutex> lock(g_hw);
    std::vector<uint8_t> tx;
    if (reg >= 0) tx.push_back(static_cast<uint8_t>(reg));
    tx.insert(tx.end(), data.begin(), data.end());
    esp_err_t err = I2cTransfer(addr, tx.data(), tx.size(), nullptr, 0);
    if (err != ESP_OK) return std::unexpected("I2C write failed: " + std::string(esp_err_to_name(err)));
    cJSON* out = cJSON_CreateObject();
    cJSON_AddNumberToObject(out, "written", tx.size());
    return out;
}

Result StartPwm(gpio_num_t pin, int freq, int duty) {
    if (freq < 1 || freq > 40000 || duty < 0 || duty > 100) return std::unexpected("freq 1-40000 Hz, duty 0-100 %");
    std::lock_guard<std::recursive_mutex> lock(g_hw);
    if (GroveHeldByUart()) return std::unexpected(kGroveBusyText);
    ReleaseI2c();
    StopPwm();
    ledc_timer_config_t timer = {};
    timer.speed_mode = LEDC_LOW_SPEED_MODE;
    timer.duty_resolution = LEDC_TIMER_10_BIT;
    timer.timer_num = kPwmTimer;
    timer.freq_hz = static_cast<uint32_t>(freq);
    timer.clk_cfg = LEDC_AUTO_CLK;
    esp_err_t err = ledc_timer_config(&timer);
    if (err != ESP_OK) return std::unexpected("PWM timer failed: " + std::string(esp_err_to_name(err)));
    ledc_channel_config_t channel = {};
    channel.gpio_num = pin;
    channel.speed_mode = LEDC_LOW_SPEED_MODE;
    channel.channel = kPwmChannel;
    channel.timer_sel = kPwmTimer;
    channel.duty = static_cast<uint32_t>(duty * 1023 / 100);
    err = ledc_channel_config(&channel);
    if (err != ESP_OK) return std::unexpected("PWM channel failed: " + std::string(esp_err_to_name(err)));
    g_pwm_pin = pin;
    SetGrove(kGrovePwm, pin);
    cJSON* out = cJSON_CreateObject();
    cJSON_AddStringToObject(out, "pin", pin == kGroveScl ? "G1" : "G2");
    cJSON_AddNumberToObject(out, "freq_hz", ledc_get_freq(LEDC_LOW_SPEED_MODE, kPwmTimer));
    cJSON_AddNumberToObject(out, "duty_pct", duty);
    cJSON_AddStringToObject(out, "level", "3.3 V logic");
    return out;
}

Result GroveOff() {
    std::lock_guard<std::recursive_mutex> lock(g_hw);
    StopPwm();
    ReleaseI2c();
    cJSON* out = cJSON_CreateObject();
    cJSON_AddStringToObject(out, "grove", "released, pins floating");
    return out;
}

Result ReadPin(gpio_num_t pin) {
    std::lock_guard<std::recursive_mutex> lock(g_hw);
    if (GroveHeldByUart()) return std::unexpected(kGroveBusyText);
    ReleaseI2c();
    StopPwm();
    gpio_reset_pin(pin);
    gpio_set_direction(pin, GPIO_MODE_INPUT);
    gpio_set_pull_mode(pin, GPIO_FLOATING);
    SetGrove(kGroveInput, pin);
    cJSON* out = cJSON_CreateObject();
    cJSON_AddStringToObject(out, "pin", pin == kGroveScl ? "G1" : "G2");
    cJSON_AddNumberToObject(out, "level", gpio_get_level(pin));
    return out;
}

// ---------------------------------------------------------------- diagnostics

const char* ResetReason(esp_reset_reason_t r) {
    switch (r) {
        case ESP_RST_POWERON: return "power on";
        case ESP_RST_EXT: return "external pin";
        case ESP_RST_SW: return "software restart";
        case ESP_RST_PANIC: return "crash (panic)";
        case ESP_RST_INT_WDT: return "interrupt watchdog";
        case ESP_RST_TASK_WDT: return "task watchdog";
        case ESP_RST_WDT: return "other watchdog";
        case ESP_RST_DEEPSLEEP: return "wake from deep sleep";
        case ESP_RST_BROWNOUT: return "brownout (low voltage)";
        case ESP_RST_USB: return "USB reset";
        case ESP_RST_JTAG: return "JTAG reset";
        default: return "unknown";
    }
}

Result DeviceInfo() {
    cJSON* out = cJSON_CreateObject();
    esp_chip_info_t chip;
    esp_chip_info(&chip);
    char text[64];
    snprintf(text, sizeof(text), "ESP32-S3 rev v%d.%d, %d cores", chip.revision / 100, chip.revision % 100, chip.cores);
    cJSON_AddStringToObject(out, "chip", text);
    uint8_t mac[6];
    esp_read_mac(mac, ESP_MAC_WIFI_STA);
    snprintf(text, sizeof(text), "%02x:%02x:%02x:%02x:%02x:%02x", mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
    cJSON_AddStringToObject(out, "mac", text);
    uint32_t flash = 0;
    esp_flash_get_size(nullptr, &flash);
    cJSON_AddNumberToObject(out, "flash_mb", flash / (1024 * 1024));
    cJSON_AddStringToObject(out, "psram", "none");
    cJSON_AddNumberToObject(out, "ram_free_kb", heap_caps_get_free_size(MALLOC_CAP_INTERNAL) / 1024);
    cJSON_AddNumberToObject(out, "ram_min_free_kb", heap_caps_get_minimum_free_size(MALLOC_CAP_INTERNAL) / 1024);
    cJSON_AddNumberToObject(out, "ram_largest_block_kb", heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL) / 1024);
    cJSON_AddNumberToObject(out, "uptime_s", esp_timer_get_time() / 1000000);
    cJSON_AddStringToObject(out, "last_reset", ResetReason(esp_reset_reason()));
    cJSON_AddNumberToObject(out, "tasks", uxTaskGetNumberOfTasks());

    if (g_tsens == nullptr) {
        temperature_sensor_config_t cfg = TEMPERATURE_SENSOR_CONFIG_DEFAULT(-10, 80);
        if (temperature_sensor_install(&cfg, &g_tsens) == ESP_OK) temperature_sensor_enable(g_tsens);
        else g_tsens = nullptr;
    }
    float celsius = 0;
    if (g_tsens && temperature_sensor_get_celsius(g_tsens, &celsius) == ESP_OK) {
        cJSON_AddNumberToObject(out, "chip_temp_c", std::round(celsius * 10) / 10);
    }

    int level = 0;
    bool charging = false, discharging = false;
    if (Board::GetInstance().GetBatteryLevel(level, charging, discharging)) {
        cJSON_AddNumberToObject(out, "battery_pct", level);
        cJSON_AddBoolToObject(out, "charging", charging);
    }

    const esp_app_desc_t* app = esp_app_get_description();
    cJSON_AddStringToObject(out, "firmware", app->version);
    cJSON_AddStringToObject(out, "esp_idf", esp_get_idf_version());
    const esp_partition_t* running = esp_ota_get_running_partition();
    if (running) cJSON_AddStringToObject(out, "running_slot", running->label);
    cJSON_AddStringToObject(out, "firmware_ota", "disabled in this build");
    {
        std::lock_guard<std::recursive_mutex> lock(g_hw);
        cJSON_AddStringToObject(out, "sd_card", EnsureSd() == ESP_OK ? "mounted" : "missing or unreadable");
    }
    cJSON_AddStringToObject(out, "script", RunningScriptName().c_str());
    cJSON_AddStringToObject(out, "note", "chip_temp_c is the chip, not the room; battery_pct is estimated from voltage");
    return out;
}

Result PinMap() {
    static const char* const kMap[][2] = {
        {"G0", "BOOT button (BtnG0), strapping pin"},
        {"G1", "Grove SCL / free (lab tools)"},
        {"G2", "Grove SDA / free (lab tools)"},
        {"G3 G4 G5 G6 G7 G13 G15", "keyboard columns (inputs)"},
        {"G8 G9 G11", "keyboard row select (74HC138 A0-A2)"},
        {"G10", "battery voltage ADC (1:2 divider)"},
        {"G12 G14 G39 G40", "microSD CS, MOSI, MISO, SCK (SPI2)"},
        {"G33 G34 G35 G36 G37 G38", "display RST, DC, MOSI, SCK, CS, backlight (SPI3)"},
        {"G41 G42", "speaker I2S BCLK, DATA (NS4168)"},
        {"G43", "shared: mic PDM CLK and speaker LRCK (half duplex)"},
        {"G46", "mic PDM DATA (SPM1423)"},
        {"G19 G20", "USB D-/D+ (serial and JTAG)"},
        {"G44", "IR LED"},
    };
    cJSON* out = cJSON_CreateObject();
    for (const auto& row : kMap) cJSON_AddStringToObject(out, row[0], row[1]);
    cJSON_AddStringToObject(out, "grove_state", GroveOwnerText().c_str());
    cJSON_AddStringToObject(out, "logic_level", "3.3 V, never apply 5 V to GPIO");
    return out;
}

Result WifiDiag() {
    cJSON* out = cJSON_CreateObject();
    wifi_ap_record_t ap = {};
    if (esp_wifi_sta_get_ap_info(&ap) != ESP_OK) {
        cJSON_AddStringToObject(out, "wifi", "not connected");
        return out;
    }
    cJSON_AddStringToObject(out, "ssid", reinterpret_cast<const char*>(ap.ssid));
    cJSON_AddNumberToObject(out, "rssi_dbm", ap.rssi);
    cJSON_AddStringToObject(out, "signal", ap.rssi > -55 ? "excellent" : ap.rssi > -67 ? "good" : ap.rssi > -75 ? "fair" : "poor");
    cJSON_AddNumberToObject(out, "channel", ap.primary);
    char text[40];
    snprintf(text, sizeof(text), "%02x:%02x:%02x:%02x:%02x:%02x", ap.bssid[0], ap.bssid[1], ap.bssid[2], ap.bssid[3], ap.bssid[4], ap.bssid[5]);
    cJSON_AddStringToObject(out, "bssid", text);
    esp_netif_t* netif = esp_netif_get_handle_from_ifkey("WIFI_STA_DEF");
    esp_netif_ip_info_t ip = {};
    if (netif && esp_netif_get_ip_info(netif, &ip) == ESP_OK) {
        snprintf(text, sizeof(text), IPSTR, IP2STR(&ip.ip));
        cJSON_AddStringToObject(out, "ip", text);
        snprintf(text, sizeof(text), IPSTR, IP2STR(&ip.gw));
        cJSON_AddStringToObject(out, "gateway", text);
    }
    esp_netif_dns_info_t dns = {};
    if (netif && esp_netif_get_dns_info(netif, ESP_NETIF_DNS_MAIN, &dns) == ESP_OK) {
        snprintf(text, sizeof(text), IPSTR, IP2STR(&dns.ip.u_addr.ip4));
        cJSON_AddStringToObject(out, "dns", text);
    }
    addrinfo hints = {};
    hints.ai_family = AF_INET;
    addrinfo* res = nullptr;
    int64_t start = esp_timer_get_time();
    int rc = getaddrinfo("api.tenclass.net", nullptr, &hints, &res);
    int64_t ms = (esp_timer_get_time() - start) / 1000;
    if (res) freeaddrinfo(res);
    cJSON_AddStringToObject(out, "dns_test", rc == 0 ? "ok" : "failed");
    cJSON_AddNumberToObject(out, "dns_test_ms", ms);
    return out;
}

// ---------------------------------------------------------------- Launcher apps

Result AppsList() {
    cJSON* out = cJSON_CreateObject();
    cJSON* apps = cJSON_AddArrayToObject(out, "apps");
    const esp_partition_t* running = esp_ota_get_running_partition();
    esp_partition_iterator_t it = esp_partition_find(ESP_PARTITION_TYPE_APP, ESP_PARTITION_SUBTYPE_ANY, nullptr);
    for (; it != nullptr; it = esp_partition_next(it)) {
        const esp_partition_t* p = esp_partition_get(it);
        cJSON* a = cJSON_CreateObject();
        cJSON_AddStringToObject(a, "slot", p->label);
        esp_app_desc_t desc;
        if (p->subtype == ESP_PARTITION_SUBTYPE_APP_TEST) {
            cJSON_AddStringToObject(a, "app", "Launcher (reach it by power-cycling with Enter held)");
        } else if (esp_ota_get_partition_description(p, &desc) == ESP_OK) {
            cJSON_AddStringToObject(a, "app", desc.project_name);
            cJSON_AddStringToObject(a, "version", desc.version);
        }
        cJSON_AddNumberToObject(a, "size_kb", p->size / 1024);
        cJSON_AddBoolToObject(a, "running", running && p->address == running->address);
        cJSON_AddItemToArray(apps, a);
    }
    esp_partition_iterator_release(it);
    return out;
}

Result AppBoot(const std::string& name) {
    const esp_partition_t* target = nullptr;
    esp_partition_iterator_t it = esp_partition_find(ESP_PARTITION_TYPE_APP, ESP_PARTITION_SUBTYPE_ANY, nullptr);
    for (; it != nullptr; it = esp_partition_next(it)) {
        const esp_partition_t* p = esp_partition_get(it);
        esp_app_desc_t desc;
        bool match = strcasecmp(p->label, name.c_str()) == 0;
        if (!match && esp_ota_get_partition_description(p, &desc) == ESP_OK) {
            match = strcasecmp(desc.project_name, name.c_str()) == 0;
        }
        if (match) { target = p; break; }
    }
    esp_partition_iterator_release(it);
    if (target == nullptr) return std::unexpected("No installed app called '" + name + "'. Use action list.");
    if (target->subtype == ESP_PARTITION_SUBTYPE_APP_TEST) {
        return std::unexpected("Launcher cannot be started from here: power-cycle the Cardputer with Enter held.");
    }
    const esp_partition_t* running = esp_ota_get_running_partition();
    if (running && running->address == target->address) return std::unexpected("That app is already running.");
    std::string label = target->label;
    return RequestConfirmation("avvia app " + label + " e riavvia", [target, label]() -> std::string {
        esp_err_t err = esp_ota_set_boot_partition(target);  // verifies the image before switching
        if (err != ESP_OK) return "Errore: app non avviabile (" + std::string(esp_err_to_name(err)) + ")";
        auto& app = Application::GetInstance();
        app.Schedule([&app]() {
            vTaskDelay(pdMS_TO_TICKS(1500));
            app.Reboot();
        });
        return "Avvio " + label + "...";
    });
}

// ---------------------------------------------------------------- SD scripts

int64_t g_sd_retry_after_us = 0;  // after a failed mount, wait before probing the slot again

esp_err_t EnsureSd() {
    if (g_card != nullptr) return ESP_OK;
    if (esp_timer_get_time() < g_sd_retry_after_us) return ESP_ERR_TIMEOUT;
    spi_bus_config_t bus = {};
    bus.mosi_io_num = kSdMosi;
    bus.miso_io_num = kSdMiso;
    bus.sclk_io_num = kSdSck;
    bus.quadwp_io_num = GPIO_NUM_NC;
    bus.quadhd_io_num = GPIO_NUM_NC;
    bus.max_transfer_sz = 4096;
    esp_err_t err = spi_bus_initialize(kSdHost, &bus, SPI_DMA_CH_AUTO);
    if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) return err;
    sdmmc_host_t host = SDSPI_HOST_DEFAULT();
    host.slot = kSdHost;
    sdspi_device_config_t slot = SDSPI_DEVICE_CONFIG_DEFAULT();
    slot.gpio_cs = kSdCs;
    slot.host_id = kSdHost;
    esp_vfs_fat_sdmmc_mount_config_t mount = {};
    mount.format_if_mount_failed = false;  // never format the user's card
    mount.max_files = 3;
    mount.allocation_unit_size = 16 * 1024;
    err = esp_vfs_fat_sdspi_mount(kSdMount, &host, &slot, &mount, &g_card);
    if (err != ESP_OK) {
        g_card = nullptr;
        g_sd_retry_after_us = esp_timer_get_time() + 30LL * 1000 * 1000;
        return err;
    }
    ESP_LOGI(TAG, "SD card mounted: %s, %llu MB", g_card->cid.name,
             static_cast<unsigned long long>(g_card->csd.capacity) * g_card->csd.sector_size / (1024 * 1024));
    mkdir(kBaseDir, 0775);
    mkdir(kScriptDir, 0775);
    mkdir(kLogDir, 0775);
    return ESP_OK;
}

bool ValidName(const std::string& name) {
    if (name.empty() || name.size() > 24) return false;
    for (char c : name) {
        if (!(isalnum(static_cast<unsigned char>(c)) || c == '_' || c == '-')) return false;
    }
    return true;
}

std::string ScriptPath(const std::string& name) { return std::string(kScriptDir) + "/" + name + ".json"; }

std::expected<cJSON*, std::string> LoadScript(const std::string& name) {
    std::lock_guard<std::recursive_mutex> lock(g_hw);
    if (EnsureSd() != ESP_OK) return std::unexpected("No SD card (or not FAT formatted)");
    FILE* f = fopen(ScriptPath(name).c_str(), "r");
    if (!f) return std::unexpected("Script '" + name + "' not found");
    std::string text(kMaxScriptBytes, '\0');
    size_t n = fread(text.data(), 1, text.size(), f);
    fclose(f);
    text.resize(n);
    cJSON* root = cJSON_Parse(text.c_str());
    if (!root) return std::unexpected("Script '" + name + "' is not valid JSON");
    return root;
}

// Runs one step. Returns the step output; fills alert when a threshold is crossed.
// allow_outputs: false unless the user confirmed this run on the device. latched: alert state of this
// step across passes (nullptr = no memory, every crossing alerts).
// State of one run across its passes.
struct RunContext {
    bool allow_outputs = false;
    std::map<std::string, bool> latched;  // step path + direction -> alert latched (map: stable pointers)
    std::vector<std::string> pass_labels;  // alert labels raised in the current pass
    std::map<std::string, std::deque<std::pair<int64_t, double>>> history;  // step path -> recent values
    std::map<std::string, int> streak;  // step path + direction -> consecutive readings past the threshold

    bool* Latch(const std::string& key) { return &latched[key]; }
};

// Last scripted send of each IR code, so a lost or repeated alert cannot spam an appliance.
std::map<std::string, int64_t> g_ir_last_us;

// label receives the step's alert label when it alerts ("alert", "alert_above" or "alert_below").
Result RunStep(const cJSON* step, std::string& alert, std::string& label, RunContext& ctx, const std::string& key) {
    bool allow_outputs = ctx.allow_outputs;
    bool* latch_up = ctx.Latch(key + "^");
    bool* latch_down = ctx.Latch(key + "v");
    const cJSON* op = cJSON_GetObjectItem(step, "op");
    if (!cJSON_IsString(op)) return std::unexpected("each step needs an \"op\"");
    std::string kind = op->valuestring;
    int addr = -1, reg = -1, len = 1;
    JsonInt(cJSON_GetObjectItem(step, "addr"), addr);
    JsonInt(cJSON_GetObjectItem(step, "reg"), reg);
    JsonInt(cJSON_GetObjectItem(step, "len"), len);
    gpio_num_t pin = GPIO_NUM_NC;
    const cJSON* pin_item = cJSON_GetObjectItem(step, "pin");
    if (cJSON_IsString(pin_item)) ParseGrovePin(pin_item->valuestring, pin);

    if ((kind == "i2c_write" || kind == "pwm" || kind == "ir_send") && !allow_outputs) {
        // Only reachable if a called script changed after validation: skip the step, keep the run going.
        ESP_LOGW(TAG, "output step '%s' skipped: run not armed with Enter", kind.c_str());
        cJSON* skipped = cJSON_CreateObject();
        cJSON_AddStringToObject(skipped, "output_skipped", kind.c_str());
        cJSON_AddStringToObject(skipped, "reason", "run not armed with Enter");
        return skipped;
    }
    Result result = std::unexpected("unknown op '" + kind + "'");
    const char* default_field = "value";
    if (kind == "sensor") {
        result = ReadSensor(addr);
        default_field = "temperature_c";
    } else if (kind == "i2c_read") {
        result = I2cRead(addr, reg, len);
    } else if (kind == "i2c_write") {
        std::vector<uint8_t> data;
        const cJSON* d = cJSON_GetObjectItem(step, "data");
        const cJSON* b;
        cJSON_ArrayForEach(b, d) {
            int v;
            if (JsonInt(b, v)) data.push_back(static_cast<uint8_t>(v));
        }
        result = I2cWrite(addr, reg, data);
    } else if (kind == "gpio_read") {
        if (pin == GPIO_NUM_NC) return std::unexpected("pin must be G1 or G2");
        result = ReadPin(pin);
        default_field = "level";
    } else if (kind == "pwm") {
        if (pin == GPIO_NUM_NC) return std::unexpected("pin must be G1 or G2");
        int freq = 1000, duty = 50;
        JsonInt(cJSON_GetObjectItem(step, "freq"), freq);
        JsonInt(cJSON_GetObjectItem(step, "duty"), duty);
        result = StartPwm(pin, freq, duty);
    } else if (kind == "grove_off") {
        result = GroveOff();
    } else if (kind == "wait") {
        int ms = 0;
        JsonInt(cJSON_GetObjectItem(step, "ms"), ms);
        vTaskDelay(pdMS_TO_TICKS(std::min(std::max(ms, 0), 10000)));
        return cJSON_CreateObject();
    } else if (kind == "uart_match") {
        const cJSON* pattern = cJSON_GetObjectItem(step, "pattern");
        if (!cJSON_IsString(pattern) || !*pattern->valuestring) return std::unexpected("uart_match needs a pattern");
        result = UartMatch(pattern->valuestring);
        if (result) {
            const cJSON* line = cJSON_GetObjectItem(*result, "line");
            if (cJSON_IsString(line)) {
                alert = std::string("UART: ") + line->valuestring;
                const cJSON* l = cJSON_GetObjectItem(step, "alert");
                if (cJSON_IsString(l)) label = l->valuestring;
            }
        }
        return result;  // alerts on every new match, no thresholds
    } else if (kind == "lan_check") {
        const cJSON* host = cJSON_GetObjectItem(step, "host");
        if (!cJSON_IsString(host)) return std::unexpected("lan_check needs the name of a host saved with lan add");
        Result r = LanAction("check", host->valuestring, "", 0);
        if (!r) return r;
        cJSON* first = cJSON_DetachItemFromArray(cJSON_GetObjectItem(*r, "hosts"), 0);
        cJSON_Delete(*r);
        if (!first) return std::unexpected(std::string("No host called '") + host->valuestring + "'");
        const cJSON* state = cJSON_GetObjectItem(first, "state");
        cJSON_AddNumberToObject(first, "value", cJSON_IsString(state) && strcmp(state->valuestring, "up") == 0 ? 1 : 0);
        result = first;
    } else if (kind == "ir_send") {
        const cJSON* code = cJSON_GetObjectItem(step, "name");
        if (!cJSON_IsString(code)) return std::unexpected("ir_send needs the name of a learned code");
        int min_interval_s = 300;
        JsonInt(cJSON_GetObjectItem(step, "min_interval_s"), min_interval_s);
        int64_t now = esp_timer_get_time();
        int64_t wait_us = 0;
        {
            std::lock_guard<std::recursive_mutex> lock(g_hw);
            auto last = g_ir_last_us.find(code->valuestring);
            if (last != g_ir_last_us.end()) wait_us = last->second + min_interval_s * 1000000LL - now;
        }
        if (wait_us > 0) {
            cJSON* skipped = cJSON_CreateObject();
            cJSON_AddStringToObject(skipped, "ir_skipped", code->valuestring);
            cJSON_AddNumberToObject(skipped, "seconds_left", static_cast<int>(wait_us / 1000000));
            return skipped;
        }
        result = IrSend(code->valuestring, 1);
        if (result) {
            std::lock_guard<std::recursive_mutex> lock(g_hw);
            g_ir_last_us[code->valuestring] = now;
        }
    } else if (kind == "notify") {
        const cJSON* text = cJSON_GetObjectItem(step, "text");
        alert = cJSON_IsString(text) ? text->valuestring : "";
        return cJSON_CreateObject();
    }
    if (!result) return result;

    // Optional threshold on a numeric field of the output.
    const cJSON* field_item = cJSON_GetObjectItem(step, "field");
    std::string field = cJSON_IsString(field_item) ? field_item->valuestring : default_field;
    const cJSON* value = cJSON_GetObjectItem(*result, field.c_str());
    const cJSON* above = cJSON_GetObjectItem(step, "above");
    const cJSON* below = cJSON_GetObjectItem(step, "below");
    const cJSON* hysteresis_item = cJSON_GetObjectItem(step, "hysteresis");
    double hysteresis = cJSON_IsNumber(hysteresis_item) ? std::fabs(hysteresis_item->valuedouble) : 0.5;
    if (cJSON_IsNumber(value)) {
        double v = value->valuedouble;
        // Each direction alerts once, then re-arms only when the value is back past the threshold by the
        // hysteresis margin, so a value hovering at the limit does not fire again and again.
        auto check = [&](const cJSON* limit, bool is_over, bool* latch, const char* label_key) {
            if (!cJSON_IsNumber(limit)) return;
            double t = limit->valuedouble;
            bool crossed = is_over ? v > t : v < t;
            bool rearmed = is_over ? v <= t - hysteresis : v >= t + hysteresis;
            // "consecutive": readings past the threshold needed before alerting (a lost ping, a glitch).
            int consecutive = 1;
            JsonInt(cJSON_GetObjectItem(step, "consecutive"), consecutive);
            int& streak = ctx.streak[key + (is_over ? "^" : "v")];
            if (latch && *latch) {
                if (rearmed) *latch = false;
                streak = 0;
                return;
            }
            streak = crossed ? streak + 1 : 0;
            if (!crossed || streak < consecutive || !alert.empty()) return;
            char text[96];
            snprintf(text, sizeof(text), "%s %.2f %s %.2f", field.c_str(), v, is_over ? "above" : "below", t);
            alert = text;
            const cJSON* l = cJSON_GetObjectItem(step, label_key);
            if (!cJSON_IsString(l)) l = cJSON_GetObjectItem(step, "alert");
            if (cJSON_IsString(l)) label = l->valuestring;
            if (latch) *latch = true;
        };
        check(above, true, latch_up, "alert_above");
        check(below, false, latch_down, "alert_below");

        // "rise"/"fall": change within "within_s" seconds (default 300), e.g. humidity +10 in 5 min.
        const cJSON* rise = cJSON_GetObjectItem(step, "rise");
        const cJSON* fall = cJSON_GetObjectItem(step, "fall");
        if (cJSON_IsNumber(rise) || cJSON_IsNumber(fall)) {
            int within_s = 300;
            JsonInt(cJSON_GetObjectItem(step, "within_s"), within_s);
            int64_t now = esp_timer_get_time();
            auto& hist = ctx.history[key];
            hist.push_back({now, v});
            while (!hist.empty() && (now - hist.front().first > within_s * 1000000LL || hist.size() > 120)) hist.pop_front();
            double base_min = v, base_max = v;
            for (const auto& h : hist) {
                base_min = std::min(base_min, h.second);
                base_max = std::max(base_max, h.second);
            }
            auto delta_check = [&](const cJSON* limit, bool up, const char* suffix, const char* label_key) {
                if (!cJSON_IsNumber(limit)) return;
                double change = up ? v - base_min : base_max - v;
                bool* latch = ctx.Latch(key + suffix);
                if (*latch) {
                    if (change < limit->valuedouble / 2) *latch = false;  // re-arm once it settles
                    return;
                }
                if (change < limit->valuedouble || !alert.empty()) return;
                char text[96];
                snprintf(text, sizeof(text), "%s %s %.2f in %d s", field.c_str(), up ? "rose" : "fell", change, within_s);
                alert = text;
                const cJSON* l = cJSON_GetObjectItem(step, label_key);
                if (!cJSON_IsString(l)) l = cJSON_GetObjectItem(step, "alert");
                if (cJSON_IsString(l)) label = l->valuestring;
                *latch = true;
            };
            delta_check(rise, true, "r", "alert_rise");
            delta_check(fall, false, "f", "alert_fall");
        }
    }
    return result;
}

void RaiseAlert(const std::string& text) {
    auto& app = Application::GetInstance();
    app.Schedule([text, &app]() {
        if (auto display = Board::GetInstance().GetDisplay()) display->ShowNotification(text, 6000);
        app.PlaySound(Lang::Sounds::OGG_EXCLAMATION);
    });
}

// Runs every step once. outputs receives one entry per step.
// "only_if_alert": true skips a step unless an earlier step of this pass raised an alert;
// {"op":"call","name":"x"} runs the steps of script x here (at most two levels deep).

std::string RunPass(const cJSON* steps, cJSON* outputs, std::vector<std::string>& alerts, RunContext& ctx,
                    int depth = 0, const std::string& scope = "") {
    size_t alerts_before = alerts.size();
    if (depth == 0) ctx.pass_labels.clear();
    int index = -1;
    const cJSON* step;
    cJSON_ArrayForEach(step, steps) {
        ++index;
        if (cJSON_IsTrue(cJSON_GetObjectItem(step, "only_if_alert")) && alerts.size() == alerts_before) continue;
        const cJSON* only_if = cJSON_GetObjectItem(step, "only_if");
        if (cJSON_IsString(only_if) && std::find(ctx.pass_labels.begin(), ctx.pass_labels.end(),
                                                 only_if->valuestring) == ctx.pass_labels.end()) {
            continue;
        }
        const cJSON* op = cJSON_GetObjectItem(step, "op");
        if (cJSON_IsString(op) && strcmp(op->valuestring, "call") == 0) {
            const cJSON* callee = cJSON_GetObjectItem(step, "name");
            if (!cJSON_IsString(callee) || depth >= 2) return "call needs a name (max 2 levels)";
            auto root = LoadScript(callee->valuestring);
            if (!root) return root.error();
            std::string error = RunPass(cJSON_GetObjectItem(*root, "steps"), outputs, alerts, ctx, depth + 1,
                                        scope + "/" + callee->valuestring);
            cJSON_Delete(*root);
            if (!error.empty()) return error;
            continue;
        }
        std::string alert, label;
        std::string key = scope + "#" + std::to_string(index);
        Result r = RunStep(step, alert, label, ctx, key);
        if (!r) return r.error();
        cJSON_AddItemToArray(outputs, *r);
        if (!label.empty()) ctx.pass_labels.push_back(label);
        if (!alert.empty()) {
            alerts.push_back(alert);
            RaiseAlert(alert);
        }
    }
    return "";
}

// Background run: one at a time, logs every pass as a CSV line on the SD card.
struct Background {
    std::atomic<bool> running{false};
    std::atomic<bool> stop{false};
    std::string name;
    std::string log_path;
    std::atomic<int> passes{0};
    std::string last_error;
    std::string last_alert;
    std::string last_values;  // short summary of the last pass, for the dashboard
    std::atomic<bool> allow_outputs{false};  // set only for runs confirmed with Enter
} g_bg;
std::mutex g_bg_text;  // guards the strings of g_bg written by the background task

// "T 22.4C UR 45% P 1013hPa": numeric fields of a pass, short enough for the screen.
std::string Summarize(const cJSON* outputs) {
    std::string text;
    const cJSON* out;
    cJSON_ArrayForEach(out, outputs) {
        const cJSON* field;
        cJSON_ArrayForEach(field, out) {
            if (!cJSON_IsNumber(field) || field->string == nullptr) continue;
            std::string key = field->string, unit;
            if (key == "temperature_c") { key = "T"; unit = "C"; }
            else if (key == "humidity_pct") { key = "UR"; unit = "%"; }
            else if (key == "pressure_hpa") { key = "P"; unit = "hPa"; }
            char value[24];
            snprintf(value, sizeof(value), "%g", std::round(field->valuedouble * 10) / 10);
            if (!text.empty()) text += " ";
            text += key + " " + value + unit;
        }
    }
    return text.empty() ? "ok" : text;
}

std::string RunningScriptName() { return g_bg.running ? g_bg.name : std::string("none running"); }

void AppendCsv(FILE* f, int64_t ms, const cJSON* outputs, bool header) {
    std::string line = header ? "time_s,heap_min_kb" : std::to_string(ms / 1000.0) + "," +
        std::to_string(heap_caps_get_minimum_free_size(MALLOC_CAP_INTERNAL) / 1024);  // leaks show in long runs
    int index = 0;
    const cJSON* out;
    cJSON_ArrayForEach(out, outputs) {
        const cJSON* field;
        cJSON_ArrayForEach(field, out) {
            if (!cJSON_IsNumber(field)) continue;
            line += ",";
            line += header ? "s" + std::to_string(index) + "_" + field->string : std::to_string(field->valuedouble);
        }
        ++index;
    }
    fprintf(f, "%s\n", line.c_str());
}

// Logs are capped at 1 MB: the old part moves to <name>.1.<ext> (one generation kept), which keeps files
// small enough to read and limits the damage of a power cut during a write.
constexpr long kMaxLogBytes = 1024 * 1024;

void RotateLog(const std::string& file) {
    struct stat st;
    if (stat(file.c_str(), &st) != 0 || st.st_size < kMaxLogBytes) return;
    size_t dot = file.rfind('.');
    std::string old = file.substr(0, dot) + ".1" + file.substr(dot);
    unlink(old.c_str());
    rename(file.c_str(), old.c_str());
}

// A continuous read-only logger leaves this marker while it runs; after a reboot it is restarted.
constexpr const char* kResumeFile = "/sdcard/xiaozhi/resume.json";

void BackgroundTask(void* arg) {
    cJSON* root = static_cast<cJSON*>(arg);
    const cJSON* steps = cJSON_GetObjectItem(root, "steps");
    int repeat = 0, interval = 1000;
    JsonInt(cJSON_GetObjectItem(root, "repeat"), repeat);
    JsonInt(cJSON_GetObjectItem(root, "interval_ms"), interval);
    interval = std::max(interval, 200);
    int64_t start = esp_timer_get_time();
    RunContext ctx;
    ctx.allow_outputs = g_bg.allow_outputs;
    // Armed scripts disarm by themselves after max_armed_minutes (default 12 h), so a forgotten
    // automation does not drive an appliance forever.
    int max_armed_minutes = 720;
    JsonInt(cJSON_GetObjectItem(root, "max_armed_minutes"), max_armed_minutes);
    int max_failures = 3;
    JsonInt(cJSON_GetObjectItem(root, "max_failures"), max_failures);
    int failures = 0;
    auto wait_interval = [interval]() {
        for (int waited = 0; waited < interval && !g_bg.stop; waited += 100) vTaskDelay(pdMS_TO_TICKS(100));
    };
    for (int pass = 0; !g_bg.stop && (repeat <= 0 || pass < repeat); ++pass) {
        if (ctx.allow_outputs && esp_timer_get_time() - start > max_armed_minutes * 60000000LL) {
            RaiseAlert(g_bg.name + ": disarmato dopo " + std::to_string(max_armed_minutes) + " min");
            break;
        }
        cJSON* outputs = cJSON_CreateArray();
        std::vector<std::string> alerts;
        std::string error = RunPass(steps, outputs, alerts, ctx);
        if (!error.empty()) {
            // A failed reading (sensor unplugged, NACK) ends this pass only: the rest of the pass, outputs
            // included, is skipped, the script keeps running and the user hears about repeated failures.
            {
                std::lock_guard<std::mutex> text_lock(g_bg_text);
                g_bg.last_error = error;
            }
            cJSON_Delete(outputs);
            if (++failures == max_failures) RaiseAlert(g_bg.name + ": " + std::to_string(failures) + " errori di fila: " + error);
            g_bg.passes = pass + 1;
            wait_interval();
            continue;
        }
        failures = 0;
        {
            std::lock_guard<std::mutex> text_lock(g_bg_text);
            if (!alerts.empty()) g_bg.last_alert = alerts.back();
            g_bg.last_values = Summarize(outputs);
        }
        {
            std::lock_guard<std::recursive_mutex> lock(g_hw);
            RotateLog(g_bg.log_path);
            struct stat st;
            bool fresh = stat(g_bg.log_path.c_str(), &st) != 0 || st.st_size == 0;
            FILE* f = fopen(g_bg.log_path.c_str(), "a");
            if (f) {
                if (fresh) AppendCsv(f, 0, outputs, true);
                AppendCsv(f, (esp_timer_get_time() - start) / 1000, outputs, false);
                fclose(f);
            }
        }
        cJSON_Delete(outputs);
        g_bg.passes = pass + 1;
        wait_interval();
    }
    cJSON_Delete(root);
    {
        std::lock_guard<std::recursive_mutex> lock(g_hw);
        unlink(kResumeFile);  // ended or stopped on purpose: nothing to resume
    }
    g_bg.running = false;
    vTaskDelete(nullptr);
}

// Checks a script before it is saved: known ops only, bounded numbers.
bool ParseClock(const cJSON* item, int& minute_of_day) {
    int h, m;
    if (!cJSON_IsString(item) || sscanf(item->valuestring, "%d:%d", &h, &m) != 2 || h < 0 || h > 23 || m < 0 || m > 59) return false;
    minute_of_day = h * 60 + m;
    return true;
}

// Facts collected across a script and the scripts it calls, for checks that need the whole chain.
struct ScriptFacts {
    std::vector<std::string> labels;  // alert labels any step can raise
    bool toggle_ir = false;           // sends an IR code marked "toggle"
};

std::string ValidateScript(const cJSON* root, bool& drives_outputs, int depth = 0, ScriptFacts* facts = nullptr) {
    drives_outputs = false;
    ScriptFacts local_facts;
    if (facts == nullptr) facts = &local_facts;
    const cJSON* steps = cJSON_GetObjectItem(root, "steps");
    if (!cJSON_IsArray(steps) || cJSON_GetArraySize(steps) == 0) return "body must be JSON with a non-empty \"steps\" array";
    if (cJSON_GetArraySize(steps) > 16) return "at most 16 steps";
    int interval = 1000;
    if (JsonInt(cJSON_GetObjectItem(root, "interval_ms"), interval) && interval < 200) return "interval_ms must be at least 200";
    static const char* const kOps[] = {"sensor", "i2c_read", "i2c_write", "gpio_read", "pwm",
                                       "grove_off", "wait", "notify", "call", "ir_send", "uart_match",
                                       "lan_check"};
    const cJSON* step;
    cJSON_ArrayForEach(step, steps) {
        const cJSON* op = cJSON_GetObjectItem(step, "op");
        if (!cJSON_IsString(op)) return "each step needs an \"op\"";
        bool known = false;
        for (const char* k : kOps) known = known || strcmp(k, op->valuestring) == 0;
        if (!known) return std::string("unknown op '") + op->valuestring + "'";
        for (const char* key : {"alert", "alert_above", "alert_below", "alert_rise", "alert_fall"}) {
            const cJSON* label = cJSON_GetObjectItem(step, key);
            if (cJSON_IsString(label)) facts->labels.push_back(label->valuestring);
        }
        const cJSON* above = cJSON_GetObjectItem(step, "above");
        const cJSON* below = cJSON_GetObjectItem(step, "below");
        if (cJSON_IsNumber(above) && cJSON_IsNumber(below) && below->valuedouble >= above->valuedouble) {
            return "\"below\" must be lower than \"above\" in the same step";
        }
        if (strcmp(op->valuestring, "ir_send") == 0) {
            const cJSON* code = cJSON_GetObjectItem(step, "name");
            if (cJSON_IsString(code) && IrCodeIsToggle(code->valuestring)) facts->toggle_ir = true;
        }
        if (strcmp(op->valuestring, "i2c_write") == 0 || strcmp(op->valuestring, "pwm") == 0 ||
            strcmp(op->valuestring, "ir_send") == 0) {
            drives_outputs = true;
        }
        if (strcmp(op->valuestring, "call") == 0) {
            const cJSON* callee = cJSON_GetObjectItem(step, "name");
            if (!cJSON_IsString(callee) || depth >= 2) return "call needs the name of a saved script (max 2 levels)";
            auto sub = LoadScript(callee->valuestring);
            if (!sub) return "called script: " + sub.error();
            bool sub_outputs = false;
            std::string problem = ValidateScript(*sub, sub_outputs, depth + 1, facts);
            cJSON_Delete(*sub);
            if (!problem.empty()) return std::string(callee->valuestring) + ": " + problem;
            drives_outputs = drives_outputs || sub_outputs;
        }
    }
    if (depth == 0) {
        cJSON_ArrayForEach(step, steps) {
            const cJSON* only_if = cJSON_GetObjectItem(step, "only_if");
            if (cJSON_IsString(only_if) &&
                std::find(facts->labels.begin(), facts->labels.end(), only_if->valuestring) == facts->labels.end()) {
                return std::string("only_if \"") + only_if->valuestring + "\" matches no alert label of this script";
            }
        }
        int repeat = 1;
        JsonInt(cJSON_GetObjectItem(root, "repeat"), repeat);
        if (facts->toggle_ir && (repeat != 1 || cJSON_GetObjectItem(root, "schedule"))) {
            return "an IR code marked toggle cannot be automated: a missed or repeated press inverts the appliance. "
                   "Learn separate on and off codes (type discrete) instead";
        }
    }
    const cJSON* schedule = cJSON_GetObjectItem(root, "schedule");
    if (schedule) {
        int minute;
        if (!ParseClock(cJSON_GetObjectItem(schedule, "at"), minute)) return "schedule.at must be \"HH:MM\"";
        if (drives_outputs) return "a scheduled script cannot drive outputs (nobody is there to confirm)";
        int minutes = 0;
        const cJSON* duration = cJSON_GetObjectItem(schedule, "duration_minutes");
        if (duration && (!JsonInt(duration, minutes) || minutes < 1 || minutes > 1440)) {
            return "schedule.duration_minutes must be 1-1440";
        }
    }
    return "";
}

Result StartBackground(const std::string& name, bool allow_outputs);

Result ScriptAction(const std::string& action, const std::string& name, const std::string& body) {
    if (action == "status") {
        std::lock_guard<std::mutex> text_lock(g_bg_text);
        cJSON* out = cJSON_CreateObject();
        cJSON_AddBoolToObject(out, "running", g_bg.running);
        cJSON_AddStringToObject(out, "script", g_bg.name.c_str());
        cJSON_AddNumberToObject(out, "passes", g_bg.passes);
        cJSON_AddStringToObject(out, "log", g_bg.log_path.c_str());
        if (!g_bg.last_alert.empty()) cJSON_AddStringToObject(out, "last_alert", g_bg.last_alert.c_str());
        if (!g_bg.last_error.empty()) cJSON_AddStringToObject(out, "last_error", g_bg.last_error.c_str());
        if (!g_bg.last_values.empty()) cJSON_AddStringToObject(out, "last_values", g_bg.last_values.c_str());
        return out;
    }
    if (action == "stop") {
        g_bg.stop = true;
        cJSON* out = cJSON_CreateObject();
        cJSON_AddBoolToObject(out, "was_running", g_bg.running);
        return out;
    }
    if (action == "list") {
        std::lock_guard<std::recursive_mutex> lock(g_hw);
        if (EnsureSd() != ESP_OK) return std::unexpected("No SD card (or not FAT formatted)");
        cJSON* out = cJSON_CreateObject();
        cJSON* scripts = cJSON_AddArrayToObject(out, "scripts");
        if (DIR* dir = opendir(kScriptDir)) {
            while (dirent* e = readdir(dir)) {
                std::string file = e->d_name;
                if (file.size() > 5 && file.substr(file.size() - 5) == ".json") {
                    cJSON_AddItemToArray(scripts, cJSON_CreateString(file.substr(0, file.size() - 5).c_str()));
                }
            }
            closedir(dir);
        }
        cJSON_AddStringToObject(out, "folder", "SD:/xiaozhi/scripts");
        return out;
    }
    if (!ValidName(name)) return std::unexpected("name: 1-24 letters, digits, _ or -");

    if (action == "get") {
        auto root = LoadScript(name);
        if (!root) return std::unexpected(root.error());
        return *root;
    }
    if ((action == "save" || action == "delete") && g_bg.running && g_bg.name == name) {
        return std::unexpected("'" + name + "' is running: stop it before changing or deleting it");
    }
    if (action == "save") {
        if (body.size() > kMaxScriptBytes) return std::unexpected("script too long (max 4 KB)");
        cJSON* root = cJSON_Parse(body.c_str());
        if (!root) return std::unexpected("body is not valid JSON");
        bool outputs = false;
        std::string problem = ValidateScript(root, outputs);
        cJSON_Delete(root);
        if (!problem.empty()) return std::unexpected(problem);
        std::lock_guard<std::recursive_mutex> lock(g_hw);
        if (EnsureSd() != ESP_OK) return std::unexpected("No SD card (or not FAT formatted)");
        std::string path = ScriptPath(name);
        auto write = [path, body]() -> std::string {
            std::lock_guard<std::recursive_mutex> lock(g_hw);
            FILE* f = fopen(path.c_str(), "w");
            if (!f) return "Errore: SD non scrivibile";
            fwrite(body.data(), 1, body.size(), f);
            fclose(f);
            return "Script salvato";
        };
        struct stat st;
        if (stat(path.c_str(), &st) == 0) return RequestConfirmation("sovrascrivi script " + name, write);
        std::string done = write();
        if (done != "Script salvato") return std::unexpected(done);
        cJSON* out = cJSON_CreateObject();
        cJSON_AddStringToObject(out, "saved", name.c_str());
        cJSON_AddBoolToObject(out, "drives_outputs", outputs);
        return out;
    }
    if (action == "delete") {
        std::string path = ScriptPath(name);
        return RequestConfirmation("cancella script " + name, [path]() -> std::string {
            std::lock_guard<std::recursive_mutex> lock(g_hw);
            if (EnsureSd() != ESP_OK) return "Errore: SD assente";
            return unlink(path.c_str()) == 0 ? "Script cancellato" : "Errore: script non trovato";
        });
    }
    if (action == "run" || action == "dry_run") {
        // dry_run: also for scripts with outputs; every output step is skipped and listed instead.
        auto root = LoadScript(name);
        if (!root) return std::unexpected(root.error());
        bool outputs = false;
        std::string problem = ValidateScript(*root, outputs);
        if (!problem.empty() || (outputs && action == "run")) {
            cJSON_Delete(*root);
            return std::unexpected(!problem.empty() ? problem
                                                    : std::string("This script drives outputs: use action start, which asks for confirmation on the device."));
        }
        const cJSON* steps = cJSON_GetObjectItem(*root, "steps");
        int repeat = 1, interval = 0;
        JsonInt(cJSON_GetObjectItem(*root, "repeat"), repeat);
        JsonInt(cJSON_GetObjectItem(*root, "interval_ms"), interval);
        repeat = std::max(repeat, 1);
        if (repeat * std::max(interval, 0) > kMaxSyncRunMs || repeat > 20) {
            cJSON_Delete(*root);
            return std::unexpected("Too long to run while talking (max 20 passes / 20 s): use action start.");
        }
        cJSON* out = cJSON_CreateObject();
        cJSON* passes = cJSON_AddArrayToObject(out, "passes");
        std::vector<std::string> alerts;
        std::string error;
        RunContext ctx;  // never confirmed: read-only
        for (int i = 0; i < repeat && error.empty(); ++i) {
            if (i > 0) vTaskDelay(pdMS_TO_TICKS(interval));
            cJSON* outputs = cJSON_CreateArray();
            error = RunPass(steps, outputs, alerts, ctx);
            if (cJSON_GetArraySize(passes) >= 5) cJSON_DeleteItemFromArray(passes, 0);  // keep the last 5
            cJSON_AddItemToArray(passes, outputs);
        }
        cJSON_Delete(*root);
        if (!error.empty()) cJSON_AddStringToObject(out, "error", error.c_str());
        if (action == "dry_run") {
            cJSON_AddStringToObject(out, "dry_run", "outputs were not driven: see output_skipped entries");
        }
        cJSON* alert_list = cJSON_AddArrayToObject(out, "alerts");
        for (const auto& a : alerts) cJSON_AddItemToArray(alert_list, cJSON_CreateString(a.c_str()));
        return out;
    }
    if (action == "start") {
        if (g_bg.running) return std::unexpected("Script '" + g_bg.name + "' is already running: stop it first.");
        auto root = LoadScript(name);
        if (!root) return std::unexpected(root.error());
        bool outputs = false;
        std::string problem = ValidateScript(*root, outputs);
        if (!problem.empty()) {
            cJSON_Delete(*root);
            return std::unexpected(problem);
        }
        if (outputs) {
            cJSON_Delete(*root);
            return RequestConfirmation("avvia script " + name + " (pilota uscite)", [name]() {
                return Outcome(StartBackground(name, true), "Script avviato: " + name);
            });
        }
        cJSON_Delete(*root);
        return StartBackground(name, false);
    }
    return std::unexpected("unknown action '" + action + "'");
}

// Takes ownership of root. allow_outputs only for runs the user confirmed with Enter.
Result StartBackgroundRoot(const std::string& name, cJSON* root, bool allow_outputs) {
    {
        if (g_bg.running) {
            cJSON_Delete(root);
            return std::unexpected("Script '" + g_bg.name + "' is already running: stop it first.");
        }
        {
            std::lock_guard<std::mutex> text_lock(g_bg_text);
            g_bg.name = name;
            g_bg.log_path = std::string(kLogDir) + "/" + name + ".csv";
            g_bg.last_error.clear();
            g_bg.last_alert.clear();
            g_bg.last_values.clear();
        }
        g_bg.passes = 0;
        g_bg.stop = false;
        g_bg.allow_outputs = allow_outputs;
        g_bg.running = true;
        if (xTaskCreate(BackgroundTask, "lab_script", 6144, root, 2, nullptr) != pdPASS) {
            g_bg.running = false;
            cJSON_Delete(root);
            return std::unexpected("Not enough memory to start the script");
        }
        int repeat = 0;
        JsonInt(cJSON_GetObjectItem(root, "repeat"), repeat);
        if (!allow_outputs && repeat <= 0) {
            std::lock_guard<std::recursive_mutex> lock(g_hw);
            cJSON* marker = cJSON_CreateObject();
            cJSON_AddStringToObject(marker, "name", name.c_str());
            cJSON_AddStringToObject(marker, "since", NowText().c_str());
            WriteJsonFile(kResumeFile, marker);
            cJSON_Delete(marker);
        }
        cJSON* out = cJSON_CreateObject();
        cJSON_AddStringToObject(out, "started", name.c_str());
        cJSON_AddStringToObject(out, "log", ("SD:/xiaozhi/logs/" + name + ".csv").c_str());
        return out;
    }
}

Result StartBackground(const std::string& name, bool allow_outputs) {
    auto root = LoadScript(name);
    if (!root) return std::unexpected(root.error());
    return StartBackgroundRoot(name, *root, allow_outputs);
}


// ---------------------------------------------------------------- shared helpers

bool ClockValid() { return time(nullptr) > 1700000000; }

std::string NowText() {
    if (!ClockValid()) return "uptime " + std::to_string(esp_timer_get_time() / 1000000) + " s";
    time_t now = time(nullptr);
    tm local;
    localtime_r(&now, &local);
    char text[20];
    strftime(text, sizeof(text), "%Y-%m-%d %H:%M", &local);
    return text;
}

// Small JSON files on the SD card. Callers hold g_hw.
cJSON* ReadJsonFile(const std::string& path) {
    if (EnsureSd() != ESP_OK) return nullptr;
    FILE* f = fopen(path.c_str(), "r");
    if (!f) return nullptr;
    std::string text(8192, '\0');
    size_t n = fread(text.data(), 1, text.size(), f);
    fclose(f);
    text.resize(n);
    return cJSON_Parse(text.c_str());
}

bool WriteJsonFile(const std::string& path, const cJSON* json) {
    if (EnsureSd() != ESP_OK) return false;
    char* text = cJSON_PrintUnformatted(json);
    if (!text) return false;
    FILE* f = fopen(path.c_str(), "w");
    bool ok = f != nullptr && fputs(text, f) >= 0;
    if (f) fclose(f);
    cJSON_free(text);
    return ok;
}

std::vector<std::string> ListJsonNames(const char* dir_path) {
    std::vector<std::string> names;
    if (DIR* dir = opendir(dir_path)) {
        while (dirent* e = readdir(dir)) {
            std::string file = e->d_name;
            if (file.size() > 5 && file.substr(file.size() - 5) == ".json") names.push_back(file.substr(0, file.size() - 5));
        }
        closedir(dir);
    }
    return names;
}

// ---------------------------------------------------------------- sensor passport and calibration

constexpr const char* kSensorDir = "/sdcard/xiaozhi/sensors";
constexpr int64_t kPassportWriteUs = 60LL * 1000 * 1000;

struct PassportCache {
    std::string id;
    cJSON* offsets = nullptr;  // owned
    int pending_reads = 0;
    int64_t last_write_us = 0;
};
std::vector<PassportCache> g_passports;

std::string SensorId(const cJSON* reading) {
    const cJSON* model = cJSON_GetObjectItem(reading, "sensor");
    const cJSON* addr = cJSON_GetObjectItem(reading, "addr");
    const cJSON* serial = cJSON_GetObjectItem(reading, "serial");
    std::string id = cJSON_IsString(model) ? model->valuestring : "sensor";
    for (char& c : id) {
        if (!isalnum(static_cast<unsigned char>(c))) c = '-';
    }
    if (cJSON_IsString(addr) && strlen(addr->valuestring) > 2) id += std::string("_") + (addr->valuestring + 2);
    if (cJSON_IsString(serial)) id += std::string("_") + serial->valuestring;
    return id;
}

std::string PassportPath(const std::string& id) { return std::string(kSensorDir) + "/" + id + ".json"; }

cJSON* NewPassport(const std::string& id, const cJSON* reading) {
    cJSON* p = cJSON_CreateObject();
    cJSON_AddStringToObject(p, "id", id.c_str());
    for (const char* key : {"sensor", "addr", "serial"}) {
        const cJSON* v = cJSON_GetObjectItem(reading, key);
        if (cJSON_IsString(v)) cJSON_AddStringToObject(p, key, v->valuestring);
    }
    cJSON_AddStringToObject(p, "first_seen", NowText().c_str());
    cJSON_AddNumberToObject(p, "reads", 0);
    cJSON_AddObjectToObject(p, "offsets");
    cJSON_AddArrayToObject(p, "notes");
    return p;
}

PassportCache* FindPassport(const std::string& id) {
    for (auto& entry : g_passports) {
        if (entry.id == id) return &entry;
    }
    return nullptr;
}

// Applies stored offsets to a raw reading and keeps the passport file up to date.
void ApplyPassport(cJSON* reading) {
    std::lock_guard<std::recursive_mutex> lock(g_hw);
    if (EnsureSd() != ESP_OK) return;
    mkdir(kSensorDir, 0775);
    std::string id = SensorId(reading);
    PassportCache* cache = FindPassport(id);
    bool first_time = cache == nullptr;
    if (first_time) {
        cJSON* file = ReadJsonFile(PassportPath(id));
        if (!file) {
            file = NewPassport(id, reading);
            WriteJsonFile(PassportPath(id), file);
        }
        g_passports.push_back({id, cJSON_Duplicate(cJSON_GetObjectItem(file, "offsets"), true), 0, 0});
        cJSON_Delete(file);
        cache = &g_passports.back();
    }
    cJSON_AddStringToObject(reading, "passport", id.c_str());
    if (cache->offsets && cJSON_GetArraySize(cache->offsets) > 0) {
        cJSON* raw = cJSON_AddObjectToObject(reading, "raw");
        const cJSON* off;
        cJSON_ArrayForEach(off, cache->offsets) {
            cJSON* value = cJSON_GetObjectItem(reading, off->string);
            if (!cJSON_IsNumber(value) || !cJSON_IsNumber(off)) continue;
            cJSON_AddNumberToObject(raw, off->string, value->valuedouble);
            double corrected = value->valuedouble + off->valuedouble;
            if (strcmp(off->string, "humidity_pct") == 0) corrected = std::fmin(100.0, std::fmax(0.0, corrected));
            cJSON_SetNumberValue(value, std::round(corrected * 100) / 100);
        }
        cJSON_AddBoolToObject(reading, "calibrated", true);
    }
    cache->pending_reads++;
    int64_t now = esp_timer_get_time();
    if (!first_time && now - cache->last_write_us < kPassportWriteUs) return;  // spare the card
    cJSON* file = ReadJsonFile(PassportPath(id));
    if (!file) return;
    cJSON* reads = cJSON_GetObjectItem(file, "reads");
    if (cJSON_IsNumber(reads)) cJSON_SetNumberValue(reads, reads->valuedouble + cache->pending_reads);
    cJSON_DeleteItemFromObject(file, "last_seen");
    cJSON_AddStringToObject(file, "last_seen", NowText().c_str());
    cJSON* last = cJSON_CreateObject();
    const cJSON* field;
    cJSON_ArrayForEach(field, reading) {
        if (cJSON_IsNumber(field)) cJSON_AddNumberToObject(last, field->string, field->valuedouble);
    }
    cJSON_DeleteItemFromObject(file, "last");
    cJSON_AddItemToObject(file, "last", last);
    if (WriteJsonFile(PassportPath(id), file)) {
        cache->pending_reads = 0;
        cache->last_write_us = now;
    }
    cJSON_Delete(file);
}

Result PassportAction(const std::string& action, const std::string& addr_text, const std::string& field,
                      double reference, const std::string& text) {
    std::lock_guard<std::recursive_mutex> lock(g_hw);
    if (EnsureSd() != ESP_OK) return std::unexpected("No SD card (or not FAT formatted)");
    mkdir(kSensorDir, 0775);
    if (action == "list") {
        cJSON* out = cJSON_CreateObject();
        cJSON* list = cJSON_AddArrayToObject(out, "sensors");
        for (const auto& name : ListJsonNames(kSensorDir)) cJSON_AddItemToArray(list, cJSON_CreateString(name.c_str()));
        return out;
    }
    int addr = -1;
    ParseInt(addr_text, addr);
    Result raw = ReadSensorRaw(addr);  // identifies the sensor connected now
    if (!raw) return std::unexpected(raw.error());
    std::string id = SensorId(*raw);
    cJSON* file = ReadJsonFile(PassportPath(id));
    if (!file) file = NewPassport(id, *raw);

    if (action == "get") {
        cJSON_Delete(*raw);
        return file;
    }
    if (action == "note") {
        if (text.empty()) {
            cJSON_Delete(*raw);
            cJSON_Delete(file);
            return std::unexpected("text is empty");
        }
        cJSON* notes = cJSON_GetObjectItem(file, "notes");
        if (!cJSON_IsArray(notes)) notes = cJSON_AddArrayToObject(file, "notes");
        while (cJSON_GetArraySize(notes) >= 20) cJSON_DeleteItemFromArray(notes, 0);
        cJSON* note = cJSON_CreateObject();
        cJSON_AddStringToObject(note, "time", NowText().c_str());
        cJSON_AddStringToObject(note, "text", text.c_str());
        cJSON_AddItemToArray(notes, note);
    } else if (action == "calibrate" || action == "reset_calibration") {
        cJSON* offsets = cJSON_GetObjectItem(file, "offsets");
        if (!cJSON_IsObject(offsets)) offsets = cJSON_AddObjectToObject(file, "offsets");
        if (action == "calibrate") {
            const cJSON* measured = cJSON_GetObjectItem(*raw, field.c_str());
            if (!cJSON_IsNumber(measured)) {
                cJSON_Delete(*raw);
                cJSON_Delete(file);
                return std::unexpected("field must be one of the sensor's values, e.g. temperature_c or humidity_pct");
            }
            double raw_value = measured->valuedouble;
            double offset = std::round((reference - raw_value) * 1000) / 1000;
            // A misheard number (215 instead of 21.5) must not skew every future reading.
            double limit = field == "temperature_c" ? 5 : field == "humidity_pct" ? 15 : field == "pressure_hpa" ? 20
                                                                                  : std::fmax(1.0, std::fabs(raw_value) * 0.1);
            cJSON_Delete(*raw);
            cJSON_Delete(file);
            if (std::fabs(offset) > limit) {
                char msg[160];
                snprintf(msg, sizeof(msg), "Implausible: measured %.2f, reference %.2f (offset %.2f, max %.1f). "
                         "Ask the user to repeat the reference value.", raw_value, reference, offset, limit);
                return std::unexpected(msg);
            }
            char summary[96];
            snprintf(summary, sizeof(summary), "taratura %s: letto %.2f, vero %.2f (%+.2f)", field.c_str(), raw_value,
                     reference, offset);
            std::string note = text;
            return RequestConfirmation(summary, [id, field, offset, raw_value, reference, note]() -> std::string {
                std::lock_guard<std::recursive_mutex> lock(g_hw);
                cJSON* passport = ReadJsonFile(PassportPath(id));
                if (!passport) return "Errore: passaporto non trovato";
                cJSON* offs = cJSON_GetObjectItem(passport, "offsets");
                if (!cJSON_IsObject(offs)) offs = cJSON_AddObjectToObject(passport, "offsets");
                cJSON_DeleteItemFromObject(offs, field.c_str());
                cJSON_AddNumberToObject(offs, field.c_str(), offset);
                cJSON* history = cJSON_GetObjectItem(passport, "calibrations");
                if (!cJSON_IsArray(history)) history = cJSON_AddArrayToObject(passport, "calibrations");
                while (cJSON_GetArraySize(history) >= 10) cJSON_DeleteItemFromArray(history, 0);
                cJSON* entry = cJSON_CreateObject();
                cJSON_AddStringToObject(entry, "time", NowText().c_str());
                cJSON_AddStringToObject(entry, "field", field.c_str());
                cJSON_AddNumberToObject(entry, "raw", raw_value);
                cJSON_AddNumberToObject(entry, "reference", reference);
                cJSON_AddNumberToObject(entry, "offset", offset);
                if (!note.empty()) cJSON_AddStringToObject(entry, "note", note.c_str());
                cJSON_AddItemToArray(history, entry);
                if (PassportCache* cache = FindPassport(id)) {
                    cJSON_Delete(cache->offsets);
                    cache->offsets = cJSON_Duplicate(offs, true);
                }
                bool ok = WriteJsonFile(PassportPath(id), passport);
                cJSON_Delete(passport);
                return ok ? "Taratura salvata" : "Errore: SD non scrivibile";
            });
        } else if (field.empty()) {
            cJSON_DeleteItemFromObject(file, "offsets");
            offsets = cJSON_AddObjectToObject(file, "offsets");
        } else {
            cJSON_DeleteItemFromObject(offsets, field.c_str());
        }
        if (PassportCache* cache = FindPassport(id)) {
            cJSON_Delete(cache->offsets);
            cache->offsets = cJSON_Duplicate(offsets, true);
        }
    } else {
        cJSON_Delete(*raw);
        cJSON_Delete(file);
        return std::unexpected("action must be list, get, note, calibrate or reset_calibration");
    }
    bool ok = WriteJsonFile(PassportPath(id), file);
    cJSON_Delete(*raw);
    if (!ok) {
        cJSON_Delete(file);
        return std::unexpected("Cannot write to the SD card");
    }
    return file;
}

// ---------------------------------------------------------------- infrared

constexpr gpio_num_t kIrLed = GPIO_NUM_44;
constexpr const char* kIrDir = "/sdcard/xiaozhi/ir";
std::atomic<bool> g_ir_learning{false};

std::string IrPath(const std::string& name) { return std::string(kIrDir) + "/" + name + ".json"; }

bool IrRxDone(rmt_channel_handle_t, const rmt_rx_done_event_data_t* data, void* ctx) {
    BaseType_t woken = pdFALSE;
    xQueueSendFromISR(static_cast<QueueHandle_t>(ctx), data, &woken);
    return woken == pdTRUE;
}

// Listens on a Grove pin wired to a 38 kHz IR receiver module (output low while it sees the carrier).
// type: "discrete" (the code sets a state, e.g. AC cool 24) or "toggle" (one button for on and off).
std::string IrCapture(const std::string& name, gpio_num_t pin, const std::string& type, const std::string& note) {
    std::lock_guard<std::recursive_mutex> lock(g_hw);
    if (EnsureSd() != ESP_OK) return "Errore: serve la SD per salvare il codice";
    if (GroveHeldByUart()) return "Errore: la Grove e' usata dal lettore UART, fermalo prima";
    ReleaseI2c();
    StopPwm();
    SetGrove(kGroveIr, pin);
    rmt_rx_channel_config_t cfg = {};
    cfg.gpio_num = pin;
    cfg.clk_src = RMT_CLK_SRC_DEFAULT;
    cfg.resolution_hz = 250000;  // 4 us per tick
    cfg.mem_block_symbols = 1024;
    cfg.flags.with_dma = true;
    rmt_channel_handle_t ch = nullptr;
    if (rmt_new_rx_channel(&cfg, &ch) != ESP_OK) {
        cfg.flags.with_dma = false;
        cfg.mem_block_symbols = 192;
        if (rmt_new_rx_channel(&cfg, &ch) != ESP_OK) {
            SetGrove(kGroveFree);
            return "Errore: ricevitore RMT non disponibile";
        }
    }
    size_t symbols = cfg.mem_block_symbols;
    QueueHandle_t queue = xQueueCreate(1, sizeof(rmt_rx_done_event_data_t));
    rmt_rx_event_callbacks_t cbs = {};
    cbs.on_recv_done = IrRxDone;
    rmt_rx_register_event_callbacks(ch, &cbs, queue);
    rmt_enable(ch);
    auto* buf = static_cast<rmt_symbol_word_t*>(
        heap_caps_malloc(symbols * sizeof(rmt_symbol_word_t), MALLOC_CAP_INTERNAL | MALLOC_CAP_DMA));
    rmt_receive_config_t rc = {};
    rc.signal_range_min_ns = 1000;
    rc.signal_range_max_ns = 60000000;
    std::string result = "Nessun segnale IR in 10 s";
    rmt_rx_done_event_data_t ev = {};
    if (buf && rmt_receive(ch, buf, symbols * sizeof(rmt_symbol_word_t), &rc) == ESP_OK &&
        xQueueReceive(queue, &ev, pdMS_TO_TICKS(10000)) == pdTRUE) {
        std::vector<int> us;  // mark, space, mark, ...
        auto push = [&us](int level, int duration) {
            if (duration <= 0) return;
            bool mark = level == 0;
            if (us.empty() && !mark) return;
            if (!us.empty() && ((us.size() % 2 == 1) == mark)) {
                us.back() += duration;
            } else {
                us.push_back(duration);
            }
        };
        for (size_t i = 0; i < ev.num_symbols; ++i) {
            push(ev.received_symbols[i].level0, ev.received_symbols[i].duration0 * 4);
            push(ev.received_symbols[i].level1, ev.received_symbols[i].duration1 * 4);
        }
        if (!us.empty() && us.size() % 2 == 0) us.pop_back();
        if (us.size() < 7) {
            result = "Segnale troppo corto (rumore?): riprova";
        } else if (us.size() > 1200) {  // keeps the file under the 8 KB JSON read limit
            result = "Segnale troppo lungo (luce LED o neon vicino?): riprova lontano dalle lampade";
        } else {
            mkdir(kIrDir, 0775);
            cJSON* code = cJSON_CreateObject();
            std::string protocol;
            int bits = 0;
            uint32_t data = 0;
            bool decoded = DecodeIr(us, protocol, bits, data);
            cJSON_AddNumberToObject(code, "carrier_hz", protocol == "Sony" ? 40000 : 38000);
            cJSON_AddStringToObject(code, "learned", NowText().c_str());
            cJSON_AddStringToObject(code, "type", type.c_str());
            if (!note.empty()) cJSON_AddStringToObject(code, "note", note.c_str());
            std::string what;
            if (decoded) {
                char hex[12];
                snprintf(hex, sizeof(hex), "0x%0*lX", (bits + 3) / 4, static_cast<unsigned long>(data));
                cJSON_AddStringToObject(code, "protocol", protocol.c_str());
                cJSON_AddNumberToObject(code, "bits", bits);
                cJSON_AddStringToObject(code, "data", hex);
                what = protocol + " " + std::to_string(bits) + " bit " + hex;
            } else {
                cJSON* list = cJSON_AddArrayToObject(code, "us");
                for (int d : us) cJSON_AddItemToArray(list, cJSON_CreateNumber(d));
                what = "grezzo, " + std::to_string(us.size()) + " impulsi";
            }
            result = WriteJsonFile(IrPath(name), code) ? "IR imparato: " + name + " (" + what + ")"
                                                       : std::string("Errore: SD non scrivibile");
            cJSON_Delete(code);
        }
    }
    rmt_disable(ch);
    rmt_del_channel(ch);
    vQueueDelete(queue);
    heap_caps_free(buf);
    gpio_reset_pin(pin);
    SetGrove(kGroveFree);
    return result;
}

// Standard IR protocols are stored as protocol + bits + data (a few bytes); anything else stays raw.
// Pulse-distance family (NEC, LG, Samsung): header, then 560 us marks with short (0) or long (1) spaces.
// Sony SIRC: 2400 us header, then 600 us spaces with short (0) or long (1) marks, 40 kHz carrier.
struct IrProtocol {
    const char* name;
    int header_mark, header_space;
};
constexpr IrProtocol kNec = {"NEC", 9000, 4500};
constexpr IrProtocol kSamsung = {"Samsung", 4500, 4500};

bool Near(int value, int target) { return value > target * 7 / 10 && value < target * 13 / 10; }

bool DecodeIr(const std::vector<int>& us, std::string& protocol, int& bits, uint32_t& data) {
    if (us.size() < 2) return false;
    data = 0;
    bits = 0;
    if (Near(us[0], 2400) && Near(us[1], 600)) {  // Sony: bits in the marks
        for (size_t i = 2; i < us.size(); i += 2) {
            if (!Near(us[i], 600) && !Near(us[i], 1200)) return false;
            data = (data << 1) | (Near(us[i], 1200) ? 1 : 0);
            ++bits;
            if (i + 1 >= us.size() || us[i + 1] > 2000) break;  // end of the first frame
        }
        if (bits != 12 && bits != 15 && bits != 20) return false;
        protocol = "Sony";
        return true;
    }
    bool nec = Near(us[0], kNec.header_mark) && Near(us[1], kNec.header_space);
    bool samsung = Near(us[0], kSamsung.header_mark) && Near(us[1], kSamsung.header_space);
    if (!nec && !samsung) return false;
    size_t i = 2;
    for (; i + 1 < us.size() && bits < 32; i += 2) {
        if (!Near(us[i], 560)) return false;
        if (Near(us[i + 1], 560)) {
            data <<= 1;
        } else if (Near(us[i + 1], 1690)) {
            data = (data << 1) | 1;
        } else {
            break;  // end of frame
        }
        ++bits;
    }
    if (bits == 32) {
        protocol = samsung ? "Samsung" : "NEC";
    } else if (bits == 28 && nec) {
        protocol = "LG";
    } else {
        return false;
    }
    return true;
}

// Rebuilds the mark/space list of one frame from a decoded code.
std::vector<int> EncodeIr(const std::string& protocol, int bits, uint32_t data) {
    std::vector<int> us;
    if (protocol == "Sony") {
        us.push_back(2400);
        for (int b = bits - 1; b >= 0; --b) {
            us.push_back(600);
            us.push_back((data >> b) & 1 ? 1200 : 600);
        }
        return us;
    }
    const IrProtocol& p = protocol == "Samsung" ? kSamsung : kNec;
    us.push_back(p.header_mark);
    us.push_back(p.header_space);
    for (int b = bits - 1; b >= 0; --b) {
        us.push_back(560);
        us.push_back((data >> b) & 1 ? 1690 : 560);
    }
    us.push_back(560);
    return us;
}

struct IrLearnArgs {
    std::string name;
    gpio_num_t pin;
    std::string type;
    std::string note;
};

bool IrCodeIsToggle(const std::string& name) {
    std::lock_guard<std::recursive_mutex> lock(g_hw);
    cJSON* code = ReadJsonFile(IrPath(name));
    const cJSON* type = cJSON_GetObjectItem(code, "type");
    bool toggle = cJSON_IsString(type) && strcmp(type->valuestring, "toggle") == 0;
    cJSON_Delete(code);
    return toggle;
}

void IrLearnTask(void* arg) {
    std::unique_ptr<IrLearnArgs> args(static_cast<IrLearnArgs*>(arg));
    Notify(IrCapture(args->name, args->pin, args->type, args->note), 6000, true);
    g_ir_learning = false;
    vTaskDelete(nullptr);
}

Result IrSend(const std::string& name, int repeats) {
    cJSON* code;
    {
        std::lock_guard<std::recursive_mutex> lock(g_hw);
        code = ReadJsonFile(IrPath(name));
    }
    if (!code) return std::unexpected("No learned IR code called '" + name + "'");
    int carrier = 38000;
    JsonInt(cJSON_GetObjectItem(code, "carrier_hz"), carrier);
    std::vector<int> us;
    const cJSON* protocol = cJSON_GetObjectItem(code, "protocol");
    if (cJSON_IsString(protocol)) {
        int bits = 0;
        JsonInt(cJSON_GetObjectItem(code, "bits"), bits);
        const cJSON* data = cJSON_GetObjectItem(code, "data");
        uint32_t value = cJSON_IsString(data) ? strtoul(data->valuestring, nullptr, 0) : 0;
        us = EncodeIr(protocol->valuestring, bits, value);
        if (strcmp(protocol->valuestring, "Sony") == 0) repeats = std::max(repeats, 3);  // Sony needs 3 frames
    } else {
        const cJSON* d;
        cJSON_ArrayForEach(d, cJSON_GetObjectItem(code, "us")) us.push_back(d->valueint);
    }
    cJSON_Delete(code);
    std::vector<std::pair<int, int>> halves;  // level, duration
    for (size_t index = 0; index < us.size(); ++index) {
        int level = index % 2 == 0 ? 1 : 0;
        for (int left = us[index]; left > 0; left -= 32767) halves.push_back({level, std::min(left, 32767)});
    }
    if (halves.empty()) return std::unexpected("The code file is empty");
    std::vector<rmt_symbol_word_t> symbols;
    for (size_t i = 0; i < halves.size(); i += 2) {
        rmt_symbol_word_t sym = {};
        sym.level0 = halves[i].first;
        sym.duration0 = halves[i].second;
        if (i + 1 < halves.size()) {
            sym.level1 = halves[i + 1].first;
            sym.duration1 = halves[i + 1].second;
        }
        symbols.push_back(sym);
    }
    rmt_tx_channel_config_t tx = {};
    tx.gpio_num = kIrLed;
    tx.clk_src = RMT_CLK_SRC_DEFAULT;
    tx.resolution_hz = 1000000;
    tx.mem_block_symbols = 48;
    tx.trans_queue_depth = 1;
    rmt_channel_handle_t ch = nullptr;
    if (rmt_new_tx_channel(&tx, &ch) != ESP_OK) return std::unexpected("IR transmitter not available");
    rmt_carrier_config_t carrier_cfg = {};
    carrier_cfg.frequency_hz = static_cast<uint32_t>(carrier);
    carrier_cfg.duty_cycle = 0.33f;
    rmt_apply_carrier(ch, &carrier_cfg);
    rmt_copy_encoder_config_t enc_cfg = {};
    rmt_encoder_handle_t encoder = nullptr;
    rmt_new_copy_encoder(&enc_cfg, &encoder);
    rmt_enable(ch);
    rmt_transmit_config_t tx_cfg = {};
    esp_err_t err = ESP_OK;
    for (int i = 0; i < std::max(1, std::min(repeats, 5)) && err == ESP_OK; ++i) {
        err = rmt_transmit(ch, encoder, symbols.data(), symbols.size() * sizeof(rmt_symbol_word_t), &tx_cfg);
        if (err == ESP_OK) err = rmt_tx_wait_all_done(ch, 2000);
        vTaskDelay(pdMS_TO_TICKS(40));
    }
    rmt_disable(ch);
    rmt_del_encoder(encoder);
    rmt_del_channel(ch);
    if (err != ESP_OK) return std::unexpected("IR send failed: " + std::string(esp_err_to_name(err)));
    cJSON* out = cJSON_CreateObject();
    cJSON_AddStringToObject(out, "sent", name.c_str());
    return out;
}

Result IrAction(const std::string& action, const std::string& name, const std::string& pin_text, int repeats,
                const std::string& type, const std::string& note) {
    if (action == "list") {
        std::lock_guard<std::recursive_mutex> lock(g_hw);
        if (EnsureSd() != ESP_OK) return std::unexpected("No SD card (or not FAT formatted)");
        cJSON* out = cJSON_CreateObject();
        cJSON* list = cJSON_AddArrayToObject(out, "codes");
        for (const auto& n : ListJsonNames(kIrDir)) cJSON_AddItemToArray(list, cJSON_CreateString(n.c_str()));
        return out;
    }
    if (!ValidName(name)) return std::unexpected("name: 1-24 letters, digits, _ or -");
    if (action == "send") {
        // Sending acts on an appliance: like every other output, it needs Enter on the device.
        return RequestConfirmation("invia IR " + name, [name, repeats]() {
            return Outcome(IrSend(name, repeats), "IR inviato: " + name);
        });
    }
    if (action == "learn") {
        gpio_num_t pin;
        if (!ParseGrovePin(pin_text, pin)) return std::unexpected("pin must be G1 or G2 (IR receiver output)");
        if (g_ir_learning.exchange(true)) return std::unexpected("Already listening for an IR code");
        if (type != "discrete" && type != "toggle") return std::unexpected("type must be discrete or toggle");
        auto* args = new IrLearnArgs{name, pin, type, note.substr(0, 80)};
        if (xTaskCreate(IrLearnTask, "lab_ir", 4096, args, 3, nullptr) != pdPASS) {
            delete args;
            g_ir_learning = false;
            return std::unexpected("Not enough memory");
        }
        cJSON* out = cJSON_CreateObject();
        cJSON_AddStringToObject(out, "status", "listening for 10 s");
        cJSON_AddStringToObject(out, "note", "Tell the user to point the remote at the receiver and press the button "
                                             "once. The result appears on screen.");
        return out;
    }
    if (action == "delete") {
        std::string path = IrPath(name);
        return RequestConfirmation("cancella codice IR " + name, [path]() -> std::string {
            std::lock_guard<std::recursive_mutex> lock(g_hw);
            return unlink(path.c_str()) == 0 ? "Codice IR cancellato" : "Errore: codice non trovato";
        });
    }
    return std::unexpected("action must be learn, send, list or delete");
}

// ---------------------------------------------------------------- keyboard shortcuts (Alt+1..9)

std::atomic<bool> g_shortcut_busy{false};

void ShortcutTask(void* arg) {
    int n = static_cast<int>(reinterpret_cast<intptr_t>(arg));
    std::string name = "alt" + std::to_string(n);
    auto root = LoadScript(name);
    if (!root) {
        Notify("Alt+" + std::to_string(n) + ": nessuno script \"" + name + "\". Chiedi a Cardo di crearlo.", 4000, false);
    } else {
        bool outputs = false;
        std::string problem = ValidateScript(*root, outputs);
        int repeat = 1;
        JsonInt(cJSON_GetObjectItem(*root, "repeat"), repeat);
        if (!problem.empty()) {
            cJSON_Delete(*root);
            Notify(name + ": " + problem, 5000, false);
        } else if (outputs) {
            cJSON_Delete(*root);
            Result r = RequestConfirmation("avvia script " + name + " (pilota uscite)", [name]() {
                return Outcome(StartBackground(name, true), "Script avviato: " + name);
            });
            if (r) cJSON_Delete(*r);
        } else if (repeat != 1) {
            Result r = StartBackgroundRoot(name, *root, false);
            Notify(r ? "Avviato " + name : name + ": " + r.error(), 4000, false);
            if (r) cJSON_Delete(*r);
        } else {
            cJSON* outputs_json = cJSON_CreateArray();
            std::vector<std::string> alerts;
            RunContext ctx;  // shortcuts never drive outputs without the Enter confirmation above
            std::string error = RunPass(cJSON_GetObjectItem(*root, "steps"), outputs_json, alerts, ctx);
            Notify(name + ": " + (error.empty() ? Summarize(outputs_json) : error), 6000, false);
            cJSON_Delete(outputs_json);
            cJSON_Delete(*root);
        }
    }
    g_shortcut_busy = false;
    vTaskDelete(nullptr);
}

// ---------------------------------------------------------------- dashboard (Tab)

std::atomic<bool> g_dash_on{false};
esp_timer_handle_t g_dash_timer = nullptr;

std::string DashboardText() {
    std::string text;
    if (ClockValid()) {
        time_t now = time(nullptr);
        tm local;
        localtime_r(&now, &local);
        char clock[8];
        strftime(clock, sizeof(clock), "%H:%M", &local);
        text += clock;
        text += "  ";
    }
    int level = 0;
    bool charging = false, discharging = false;
    if (Board::GetInstance().GetBatteryLevel(level, charging, discharging)) {
        text += "Batt " + std::to_string(level) + "%" + (charging ? "+" : "") + "  ";
    }
    text += "RAM " + std::to_string(heap_caps_get_free_size(MALLOC_CAP_INTERNAL) / 1024) + "K";
    // Board state at a glance; only cached values, never a blocking read.
    text += std::string("\nNTP:") + (ClockValid() ? "ok" : "--") + " SD:" + (g_card ? "ok" : "--") +
            " Grove:" + GroveOwnerText();
    {
        std::lock_guard<std::mutex> pending_lock(g_pending_mutex);
        if (g_pending) text += " CONFERMA?";
    }
    std::lock_guard<std::mutex> text_lock(g_bg_text);
    if (g_bg.running) {
        text += "\n" + g_bg.name + (g_bg.allow_outputs ? " ARMATO" : "") + " #" + std::to_string(g_bg.passes.load()) + ": " +
                (g_bg.last_values.empty() ? std::string("...") : g_bg.last_values);
    } else if (!g_bg.last_values.empty()) {
        text += "\nultimo " + g_bg.name + ": " + g_bg.last_values;
    }
    if (!g_bg.last_alert.empty()) text += "\n! " + g_bg.last_alert;
    return text;
}

void DashboardTick(void*) {
    Application::GetInstance().Schedule([]() {
        if (!g_dash_on) return;
        if (Application::GetInstance().GetDeviceState() != kDeviceStateIdle) return;
        if (auto display = Board::GetInstance().GetDisplay()) display->SetChatMessage("system", DashboardText().c_str());
    });
}

// ---------------------------------------------------------------- scheduler

void SchedulerTask(void*) {
    int last_minute = -1, day = -1;
    std::vector<std::string> ran_today;
    size_t low_logged = SIZE_MAX;
    while (true) {
        vTaskDelay(pdMS_TO_TICKS(20000));
        // Long runs are where leaks show up: log every new low below 30 KB.
        size_t free_now = heap_caps_get_free_size(MALLOC_CAP_INTERNAL);
        if (free_now < 30 * 1024 && free_now < low_logged) {
            low_logged = free_now;
            ESP_LOGW(TAG, "low internal RAM: %u free, largest block %u", static_cast<unsigned>(free_now),
                     static_cast<unsigned>(heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL)));
        }
        if (!ClockValid() || g_bg.running) continue;
        time_t now = time(nullptr);
        tm local;
        localtime_r(&now, &local);
        int minute = local.tm_hour * 60 + local.tm_min;
        if (minute == last_minute) continue;
        last_minute = minute;
        if (local.tm_yday != day) {
            day = local.tm_yday;
            ran_today.clear();
        }
        std::vector<std::string> names;
        {
            std::lock_guard<std::recursive_mutex> lock(g_hw);
            if (EnsureSd() != ESP_OK) continue;
            names = ListJsonNames(kScriptDir);
        }
        for (const auto& name : names) {
            if (std::find(ran_today.begin(), ran_today.end(), name) != ran_today.end()) continue;
            auto root = LoadScript(name);
            if (!root) continue;
            const cJSON* schedule = cJSON_GetObjectItem(*root, "schedule");
            int at = -1;
            bool outputs = false;
            if (!schedule || !ParseClock(cJSON_GetObjectItem(schedule, "at"), at) || at != minute ||
                !ValidateScript(*root, outputs).empty() || outputs) {
                cJSON_Delete(*root);
                continue;
            }
            int minutes = 0, interval = 1000;
            JsonInt(cJSON_GetObjectItem(schedule, "duration_minutes"), minutes);
            JsonInt(cJSON_GetObjectItem(*root, "interval_ms"), interval);
            if (minutes > 0) {
                cJSON_DeleteItemFromObject(*root, "repeat");
                cJSON_AddNumberToObject(*root, "repeat", std::max(1, minutes * 60000 / std::max(interval, 200)));
            }
            ran_today.push_back(name);
            Result r = StartBackgroundRoot(name, *root, false);
            Notify(r ? "Avvio programmato: " + name : name + ": " + r.error(), 5000, false);
            if (r) cJSON_Delete(*r);
            break;  // one background script at a time
        }
    }
}

// ---------------------------------------------------------------- home LAN inventory

// Host lists and Wi-Fi maps are kept per network, so home, a relative's house and the office never mix.
std::string CurrentSsid() {
    wifi_ap_record_t ap = {};
    if (esp_wifi_sta_get_ap_info(&ap) != ESP_OK) return "";
    return reinterpret_cast<const char*>(ap.ssid);
}

std::string NetworkTag() {
    std::string tag;
    for (char c : CurrentSsid()) {
        if (tag.size() >= 24) break;
        tag += isalnum(static_cast<unsigned char>(c)) || c == '-' ? c : '_';
    }
    if (tag.empty()) return "offline";
    uint32_t hash = 2166136261u;  // FNV-1a: "Casa 5G" and "Casa/5G" get different files
    for (char c : CurrentSsid()) hash = (hash ^ static_cast<uint8_t>(c)) * 16777619u;
    char suffix[6];
    snprintf(suffix, sizeof(suffix), "_%04x", static_cast<unsigned>(hash & 0xFFFF));
    return tag + suffix;
}

std::string HostsFile() { return "/sdcard/xiaozhi/hosts_" + NetworkTag() + ".json"; }

bool PrivateIpv4(uint32_t addr_host_order) {
    uint8_t a = addr_host_order >> 24, b = (addr_host_order >> 16) & 0xFF;
    // RFC 1918 only: loopback, link-local, multicast, broadcast and public addresses are refused.
    return a == 10 || (a == 172 && b >= 16 && b <= 31) || (a == 192 && b == 168);
}

// Resolves host and accepts it only on a private network: the inventory is for the user's own LAN.
bool ResolvePrivate(const std::string& host, in_addr& out) {
    addrinfo hints = {};
    hints.ai_family = AF_INET;
    addrinfo* res = nullptr;
    if (getaddrinfo(host.c_str(), nullptr, &hints, &res) != 0 || res == nullptr) return false;
    out = reinterpret_cast<sockaddr_in*>(res->ai_addr)->sin_addr;
    freeaddrinfo(res);
    return PrivateIpv4(ntohl(out.s_addr));
}

int TcpCheckMs(const in_addr& ip, int port) {
    int sock = socket(AF_INET, SOCK_STREAM, 0);
    if (sock < 0) return -1;
    fcntl(sock, F_SETFL, fcntl(sock, F_GETFL, 0) | O_NONBLOCK);
    sockaddr_in sa = {};
    sa.sin_family = AF_INET;
    sa.sin_port = htons(port);
    sa.sin_addr = ip;
    int64_t start = esp_timer_get_time();
    int rc = connect(sock, reinterpret_cast<sockaddr*>(&sa), sizeof(sa));
    int result = -1;
    if (rc == 0) {
        result = 0;
    } else if (errno == EINPROGRESS) {
        fd_set wfds;
        FD_ZERO(&wfds);
        FD_SET(sock, &wfds);
        timeval tv = {1, 500000};
        if (select(sock + 1, nullptr, &wfds, nullptr, &tv) > 0) {
            int err = 0;
            socklen_t len = sizeof(err);
            getsockopt(sock, SOL_SOCKET, SO_ERROR, &err, &len);
            if (err == 0) result = static_cast<int>((esp_timer_get_time() - start) / 1000);
        }
    }
    close(sock);
    return result;
}

struct PingResult {
    SemaphoreHandle_t done;
    int received = 0;
    uint32_t total_ms = 0;
};

int PingMs(const in_addr& ip) {
    PingResult result;
    result.done = xSemaphoreCreateBinary();
    esp_ping_config_t cfg = ESP_PING_DEFAULT_CONFIG();
    ip_addr_t target = {};
    target.type = IPADDR_TYPE_V4;
    target.u_addr.ip4.addr = ip.s_addr;
    cfg.target_addr = target;
    cfg.count = 2;
    cfg.interval_ms = 300;
    cfg.timeout_ms = 1000;
    cfg.task_stack_size = 3072;
    esp_ping_callbacks_t cbs = {};
    cbs.cb_args = &result;
    cbs.on_ping_success = [](esp_ping_handle_t h, void* arg) {
        auto* r = static_cast<PingResult*>(arg);
        uint32_t ms = 0;
        esp_ping_get_profile(h, ESP_PING_PROF_TIMEGAP, &ms, sizeof(ms));
        r->received++;
        r->total_ms += ms;
    };
    cbs.on_ping_end = [](esp_ping_handle_t, void* arg) { xSemaphoreGive(static_cast<PingResult*>(arg)->done); };
    esp_ping_handle_t handle = nullptr;
    int ms = -1;
    if (esp_ping_new_session(&cfg, &cbs, &handle) == ESP_OK) {
        esp_ping_start(handle);
        xSemaphoreTake(result.done, pdMS_TO_TICKS(6000));
        esp_ping_stop(handle);
        esp_ping_delete_session(handle);
        if (result.received > 0) ms = result.total_ms / result.received;
    }
    vSemaphoreDelete(result.done);
    return ms;
}

Result LanAction(const std::string& action, const std::string& name, const std::string& host, int port) {
    std::unique_lock<std::recursive_mutex> lock(g_hw);
    if (EnsureSd() != ESP_OK) return std::unexpected("No SD card (or not FAT formatted)");
    const std::string hosts_file = HostsFile();
    cJSON* hosts = ReadJsonFile(hosts_file);
    if (!cJSON_IsArray(hosts)) {
        cJSON_Delete(hosts);
        hosts = cJSON_CreateArray();
    }
    auto find = [&hosts](const std::string& n) -> int {
        int i = 0;
        const cJSON* h;
        cJSON_ArrayForEach(h, hosts) {
            const cJSON* hn = cJSON_GetObjectItem(h, "name");
            if (cJSON_IsString(hn) && strcasecmp(hn->valuestring, n.c_str()) == 0) return i;
            ++i;
        }
        return -1;
    };
    if (action == "list") return hosts;
    if (action == "add") {
        in_addr ip;
        if (!ValidName(name)) {
            cJSON_Delete(hosts);
            return std::unexpected("name: 1-24 letters, digits, _ or -");
        }
        if (!ResolvePrivate(host, ip)) {
            cJSON_Delete(hosts);
            return std::unexpected("Only hosts on the home network (10.x, 172.16-31.x, 192.168.x) can be added");
        }
        int index = find(name);
        if (index >= 0) cJSON_DeleteItemFromArray(hosts, index);
        if (cJSON_GetArraySize(hosts) >= 20) {
            cJSON_Delete(hosts);
            return std::unexpected("At most 20 hosts");
        }
        cJSON* h = cJSON_CreateObject();
        cJSON_AddStringToObject(h, "name", name.c_str());
        cJSON_AddStringToObject(h, "host", host.c_str());
        cJSON_AddNumberToObject(h, "port", port);
        cJSON_AddItemToArray(hosts, h);
    } else if (action == "remove") {
        int index = find(name);
        if (index < 0) {
            cJSON_Delete(hosts);
            return std::unexpected("No host called '" + name + "'");
        }
        cJSON_DeleteItemFromArray(hosts, index);
    } else if (action == "check") {
        lock.unlock();  // network checks take seconds: do not hold the Grove/SD lock meanwhile
        constexpr int kMaxChecks = 5;  // keeps one call short while the assistant is talking
        int checked = 0, skipped = 0;
        cJSON* out = cJSON_CreateObject();
        cJSON* results = cJSON_AddArrayToObject(out, "hosts");
        const cJSON* h;
        cJSON_ArrayForEach(h, hosts) {
            const cJSON* hn = cJSON_GetObjectItem(h, "name");
            const cJSON* hh = cJSON_GetObjectItem(h, "host");
            if (!name.empty() && cJSON_IsString(hn) && strcasecmp(hn->valuestring, name.c_str()) != 0) continue;
            if (checked >= kMaxChecks) {
                ++skipped;
                continue;
            }
            ++checked;
            int p = 0;
            JsonInt(cJSON_GetObjectItem(h, "port"), p);
            cJSON* r = cJSON_CreateObject();
            cJSON_AddStringToObject(r, "name", cJSON_IsString(hn) ? hn->valuestring : "?");
            in_addr ip;
            if (!cJSON_IsString(hh) || !ResolvePrivate(hh->valuestring, ip)) {
                cJSON_AddStringToObject(r, "state", "not resolvable on the home network");
            } else {
                int ms = p > 0 ? TcpCheckMs(ip, p) : PingMs(ip);
                cJSON_AddStringToObject(r, "state", ms >= 0 ? "up" : "no answer");
                if (ms >= 0) cJSON_AddNumberToObject(r, "ms", ms);
                cJSON_AddStringToObject(r, "method", p > 0 ? ("tcp " + std::to_string(p)).c_str() : "ping");
            }
            cJSON_AddItemToArray(results, r);
        }
        if (skipped > 0) {
            cJSON_AddStringToObject(out, "more", (std::to_string(skipped) + " more hosts not checked: ask by name").c_str());
        }
        cJSON_Delete(hosts);
        return out;
    } else {
        cJSON_Delete(hosts);
        return std::unexpected("action must be list, add, remove or check");
    }
    if (!WriteJsonFile(hosts_file, hosts)) {
        cJSON_Delete(hosts);
        return std::unexpected("Cannot write to the SD card");
    }
    return hosts;
}

// ---------------------------------------------------------------- Wi-Fi signal map

std::string WifiMapFile() { return "/sdcard/xiaozhi/wifi_map_" + NetworkTag() + ".json"; }

Result WifiMapAction(const std::string& action, const std::string& room) {
    const std::string map_file = WifiMapFile();
    if (action == "clear") {
        return RequestConfirmation("cancella mappa WiFi di questa rete", [map_file]() -> std::string {
            std::lock_guard<std::recursive_mutex> lock(g_hw);
            return unlink(map_file.c_str()) == 0 ? "Mappa WiFi cancellata" : "Mappa gia vuota";
        });
    }
    std::lock_guard<std::recursive_mutex> lock(g_hw);
    if (EnsureSd() != ESP_OK) return std::unexpected("No SD card (or not FAT formatted)");
    cJSON* map = ReadJsonFile(map_file);
    if (!cJSON_IsObject(map)) {
        cJSON_Delete(map);
        map = cJSON_CreateObject();
    }
    if (action == "mark") {
        if (room.empty() || room.size() > 24) {
            cJSON_Delete(map);
            return std::unexpected("room: name of the room, max 24 chars");
        }
        std::vector<int> samples;
        int channel = 0;
        char bssid[18] = "";
        for (int i = 0; i < 9; ++i) {
            wifi_ap_record_t ap = {};
            if (esp_wifi_sta_get_ap_info(&ap) == ESP_OK) {
                samples.push_back(ap.rssi);
                channel = ap.primary;
                snprintf(bssid, sizeof(bssid), "%02x:%02x:%02x:%02x:%02x:%02x", ap.bssid[0], ap.bssid[1],
                         ap.bssid[2], ap.bssid[3], ap.bssid[4], ap.bssid[5]);
            }
            vTaskDelay(pdMS_TO_TICKS(250));
        }
        if (samples.empty()) {
            cJSON_Delete(map);
            return std::unexpected("Wi-Fi not connected");
        }
        std::sort(samples.begin(), samples.end());
        cJSON_DeleteItemFromObject(map, room.c_str());
        cJSON* entry = cJSON_AddObjectToObject(map, room.c_str());
        cJSON_AddNumberToObject(entry, "rssi_dbm", samples[samples.size() / 2]);  // median
        cJSON_AddNumberToObject(entry, "min_dbm", samples.front());
        cJSON_AddNumberToObject(entry, "max_dbm", samples.back());
        cJSON_AddNumberToObject(entry, "channel", channel);
        cJSON_AddStringToObject(entry, "bssid", bssid);
        cJSON_AddStringToObject(entry, "time", NowText().c_str());
        if (!WriteJsonFile(map_file, map)) {
            cJSON_Delete(map);
            return std::unexpected("Cannot write to the SD card");
        }
    } else if (action != "report") {
        cJSON_Delete(map);
        return std::unexpected("action must be mark, report or clear");
    }
    // Report: rooms from best to worst, with a plain verdict.
    std::vector<std::pair<int, std::string>> rooms;
    const cJSON* entry;
    cJSON_ArrayForEach(entry, map) {
        const cJSON* rssi = cJSON_GetObjectItem(entry, "rssi_dbm");
        if (cJSON_IsNumber(rssi)) rooms.push_back({rssi->valueint, entry->string});
    }
    cJSON_Delete(map);
    std::sort(rooms.begin(), rooms.end(), [](const auto& a, const auto& b) { return a.first > b.first; });
    cJSON* out = cJSON_CreateObject();
    cJSON* list = cJSON_AddArrayToObject(out, "rooms");
    for (const auto& r : rooms) {
        cJSON* item = cJSON_CreateObject();
        cJSON_AddStringToObject(item, "room", r.second.c_str());
        cJSON_AddNumberToObject(item, "rssi_dbm", r.first);
        cJSON_AddStringToObject(item, "signal",
                                r.first > -55 ? "excellent" : r.first > -67 ? "good" : r.first > -75 ? "fair" : "poor");
        cJSON_AddItemToArray(list, item);
    }
    if (rooms.size() >= 2 && rooms.back().first <= -75) {
        cJSON_AddStringToObject(out, "advice", ("Weak in " + rooms.back().second + ". Put a repeater where the "
                                                "signal is still good (better than -65 dBm), between the router and " +
                                                rooms.back().second + "; never in the weak room itself.")
                                                   .c_str());
    }
    cJSON_AddStringToObject(out, "note", "Each value is the median of 9 readings at that moment; hands, body, doors and "
                                         "people change it. Readings on another BSSID come from a different access point.");
    return out;
}

// One call that checks the installation: the first step after every flash and of every debug.
Result SelfTest() {
    cJSON* out = cJSON_CreateObject();
    int warnings = 0;
    auto item = [&](const char* name, const std::string& value, bool ok) {
        cJSON_AddStringToObject(out, name, ((ok ? "OK: " : "WARN: ") + value).c_str());
        if (!ok) ++warnings;
    };
    {
        std::lock_guard<std::recursive_mutex> lock(g_hw);
        esp_err_t sd = EnsureSd();
        item("sd", sd == ESP_OK ? "mounted" : std::string("not available (") + esp_err_to_name(sd) + ")", sd == ESP_OK);
        if (g_grove_mode == kGroveFree || g_grove_mode == kGroveI2c) {
            std::string found;
            int count = 0;
            if (EnsureI2c() == ESP_OK) {
                for (int a = 0x08; a < 0x78; ++a) {
                    if (!I2cPresent(a)) continue;
                    found += (count++ ? " " : "") + Hex(a);
                }
            }
            item("grove_i2c", count ? std::to_string(count) + " device(s): " + found : "no device", true);
        } else {
            item("grove_i2c", "skipped, Grove in use as " + GroveOwnerText(), true);
        }
    }
    size_t free_kb = heap_caps_get_free_size(MALLOC_CAP_INTERNAL) / 1024;
    size_t min_kb = heap_caps_get_minimum_free_size(MALLOC_CAP_INTERNAL) / 1024;
    size_t block_kb = heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL) / 1024;
    item("heap", "free " + std::to_string(free_kb) + " KB, minimum " + std::to_string(min_kb) +
                     " KB, largest block " + std::to_string(block_kb) + " KB",
         min_kb >= 30 && block_kb >= 16);
    item("clock", ClockValid() ? "synchronized, " + NowText() : std::string("not synchronized yet"), ClockValid());
    esp_reset_reason_t reason = esp_reset_reason();
    bool reset_ok = reason == ESP_RST_POWERON || reason == ESP_RST_SW || reason == ESP_RST_USB || reason == ESP_RST_EXT;
    item("last_reset", ResetReason(reason), reset_ok);
    wifi_ap_record_t ap = {};
    bool wifi = esp_wifi_sta_get_ap_info(&ap) == ESP_OK;
    item("wifi", wifi ? "connected, " + std::to_string(ap.rssi) + " dBm" : std::string("not connected"), wifi && ap.rssi > -75);
    item("grove", GroveOwnerText(), true);
    item("script", RunningScriptName(), true);
    item("firmware_ota", "disabled in this build", true);
    cJSON_AddStringToObject(out, "summary", warnings == 0 ? "all OK" : (std::to_string(warnings) + " warning(s)").c_str());
    return out;
}


// ---------------------------------------------------------------- UART console reader (receive only)

constexpr uart_port_t kUartPort = UART_NUM_1;  // unused elsewhere on the Cardputer
constexpr size_t kUartTailBytes = 8192;
constexpr size_t kUartMaxCrashes = 20;

struct UartReader {
    std::atomic<bool> running{false};
    std::atomic<bool> stop{false};
    int pin = -1;
    int baud = 115200;
    std::string tail;                  // last bytes, printable text only
    std::string line;                  // line being received
    std::vector<std::string> events;   // crashes and reboots: "time  kind: line"
    size_t bytes = 0;
    int lines = 0;
    int crashes = 0;
    int reboots = 0;
    int64_t started_us = 0;
    std::string log_path;
    int silence_s = 0;                 // alarm when nothing arrives for this long (0 = off)
    int64_t last_rx_us = 0;
    bool silence_alerted = false;
    std::deque<std::pair<uint64_t, std::string>> recent;  // last lines with a sequence number
    uint64_t seq = 0;
} g_uart;

// Last sequence number seen by each uart_match pattern.
std::map<std::string, uint64_t> g_uart_seen;
std::mutex g_uart_mutex;

// Returns "crash", "reboot" or "" for one console line.
const char* ClassifyConsoleLine(const std::string& line) {
    static const char* const kCrash[] = {"Guru Meditation", "panic", "abort()", "Backtrace", "assert failed",
                                         "Stack smashing", "stack overflow", "Task watchdog", "Brownout", "brownout",
                                         "LoadProhibited", "StoreProhibited", "IllegalInstruction"};
    for (const char* marker : kCrash) {
        if (line.find(marker) != std::string::npos) return "crash";
    }
    if (line.rfind("rst:", 0) == 0 || line.find("ESP-ROM:") != std::string::npos) return "reboot";
    return "";
}

void UartTask(void*) {
    FILE* log = nullptr;
    {
        std::lock_guard<std::recursive_mutex> lock(g_hw);
        if (EnsureSd() == ESP_OK) {
            mkdir(kLogDir, 0775);
            log = fopen(g_uart.log_path.c_str(), "a");
        }
    }
    uint8_t buf[256];
    int64_t last_flush = esp_timer_get_time(), last_alert = 0;
    while (!g_uart.stop) {
        int n = uart_read_bytes(kUartPort, buf, sizeof(buf), pdMS_TO_TICKS(200));
        int64_t now = esp_timer_get_time();
        // Dead-man switch: the worst bugs freeze a board without printing anything.
        if (n <= 0 && g_uart.silence_s > 0 && !g_uart.silence_alerted &&
            now - g_uart.last_rx_us > g_uart.silence_s * 1000000LL) {
            std::string event;
            {
                std::lock_guard<std::mutex> lock(g_uart_mutex);
                g_uart.silence_alerted = true;
                event = NowText() + "  silence: nothing for " + std::to_string(g_uart.silence_s) + " s";
                if (g_uart.events.size() >= kUartMaxCrashes) g_uart.events.erase(g_uart.events.begin());
                g_uart.events.push_back(event);
            }
            RaiseAlert("UART muta da " + std::to_string(g_uart.silence_s) + " s");
        }
        if (n > 0) {
            g_uart.last_rx_us = now;
            g_uart.silence_alerted = false;
            if (log) fwrite(buf, 1, n, log);
            std::string alert;
            {
                std::lock_guard<std::mutex> lock(g_uart_mutex);
                g_uart.bytes += n;
                for (int i = 0; i < n; ++i) {
                    char c = static_cast<char>(buf[i]);
                    if (c == '\r') continue;
                    if (c != '\n' && c != '\t' && (c < 32 || c > 126)) continue;  // drop colour codes, garbage
                    g_uart.tail += c;
                    if (c != '\n') {
                        if (g_uart.line.size() < 240) g_uart.line += c;
                        continue;
                    }
                    g_uart.lines++;
                    g_uart.recent.push_back({++g_uart.seq, g_uart.line});
                    if (g_uart.recent.size() > 64) g_uart.recent.pop_front();
                    const char* kind = ClassifyConsoleLine(g_uart.line);
                    if (*kind) {
                        (strcmp(kind, "crash") == 0 ? g_uart.crashes : g_uart.reboots)++;
                        if (g_uart.events.size() >= kUartMaxCrashes) g_uart.events.erase(g_uart.events.begin());
                        g_uart.events.push_back(NowText() + "  " + kind + ": " + g_uart.line);
                        if (strcmp(kind, "crash") == 0) alert = "UART crash: " + g_uart.line.substr(0, 60);
                    }
                    g_uart.line.clear();
                }
                if (g_uart.tail.size() > kUartTailBytes) g_uart.tail.erase(0, g_uart.tail.size() - kUartTailBytes);
            }
            if (!alert.empty() && now - last_alert > 10LL * 1000 * 1000) {  // a boot loop must not beep nonstop
                last_alert = now;
                RaiseAlert(alert);
            }
        }
        if (log && now - last_flush > 2LL * 1000 * 1000) {
            fflush(log);
            fsync(fileno(log));
            last_flush = now;
            if (ftell(log) >= kMaxLogBytes) {
                fclose(log);
                std::lock_guard<std::recursive_mutex> lock(g_hw);
                RotateLog(g_uart.log_path);
                log = fopen(g_uart.log_path.c_str(), "a");
            }
        }
    }
    if (log) fclose(log);
    {
        std::lock_guard<std::recursive_mutex> lock(g_hw);
        uart_driver_delete(kUartPort);
        gpio_reset_pin(static_cast<gpio_num_t>(g_uart.pin));
        SetGrove(kGroveFree);
    }
    g_uart.running = false;
    vTaskDelete(nullptr);
}

std::string LastLines(const std::string& text, int count) {
    size_t pos = text.size();
    if (pos > 0 && text[pos - 1] == '\n') --pos;
    for (int found = 0; pos > 0; --pos) {
        if (text[pos - 1] == '\n' && ++found == count) break;
    }
    return text.substr(pos);
}

// New lines containing pattern since the previous call with the same pattern.
Result UartMatch(const std::string& pattern) {
    if (!g_uart.running) return std::unexpected("uart_match needs the UART reader running (self.lab.uart start)");
    std::lock_guard<std::mutex> lock(g_uart_mutex);
    uint64_t& seen = g_uart_seen[pattern];
    int count = 0;
    std::string last;
    for (const auto& entry : g_uart.recent) {
        if (entry.first <= seen) continue;
        if (entry.second.find(pattern) != std::string::npos) {
            ++count;
            last = entry.second;
        }
    }
    seen = g_uart.seq;
    cJSON* out = cJSON_CreateObject();
    cJSON_AddNumberToObject(out, "value", count);
    if (count > 0) cJSON_AddStringToObject(out, "line", last.substr(0, 80).c_str());
    return out;
}

Result UartAction(const std::string& action, const std::string& pin_text, int baud, int lines, int silence_s) {
    if (action == "start") {
        gpio_num_t pin;
        if (!ParseGrovePin(pin_text, pin)) return std::unexpected("pin must be G1 or G2 (the target's TX)");
        if (g_uart.running) return std::unexpected("The UART reader is already running");
        std::lock_guard<std::recursive_mutex> lock(g_hw);
        if (g_ir_learning) return std::unexpected("Wait: the Grove port is listening for an IR code");
        ReleaseI2c();
        StopPwm();
        gpio_reset_pin(pin);
        uart_config_t cfg = {};
        cfg.baud_rate = baud;
        cfg.data_bits = UART_DATA_8_BITS;
        cfg.parity = UART_PARITY_DISABLE;
        cfg.stop_bits = UART_STOP_BITS_1;
        cfg.flow_ctrl = UART_HW_FLOWCTRL_DISABLE;
        cfg.source_clk = UART_SCLK_DEFAULT;
        esp_err_t err = uart_driver_install(kUartPort, 4096, 0, 0, nullptr, 0);
        if (err == ESP_OK) err = uart_param_config(kUartPort, &cfg);
        // Receive only: TX is never routed to a pin, so nothing is ever sent to the target.
        if (err == ESP_OK) err = uart_set_pin(kUartPort, UART_PIN_NO_CHANGE, pin, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);
        if (err != ESP_OK) {
            uart_driver_delete(kUartPort);
            return std::unexpected(std::string("UART setup failed: ") + esp_err_to_name(err));
        }
        gpio_pullup_en(pin);  // idle line stays high when the target is unplugged
        {
            std::lock_guard<std::mutex> text_lock(g_uart_mutex);
            g_uart.pin = pin;
            g_uart.baud = baud;
            g_uart.tail.clear();
            g_uart.line.clear();
            g_uart.events.clear();
            g_uart.bytes = 0;
            g_uart.lines = g_uart.crashes = g_uart.reboots = 0;
            g_uart.started_us = esp_timer_get_time();
            g_uart.last_rx_us = g_uart.started_us;
            g_uart.silence_s = silence_s;
            g_uart.silence_alerted = false;
            g_uart.recent.clear();
            g_uart_seen.clear();
            char stamp[20];
            time_t now = time(nullptr);
            tm local;
            localtime_r(&now, &local);
            if (ClockValid()) {
                strftime(stamp, sizeof(stamp), "%Y%m%d_%H%M", &local);
            } else {
                snprintf(stamp, sizeof(stamp), "up%lld", static_cast<long long>(esp_timer_get_time() / 1000000));
            }
            g_uart.log_path = std::string(kLogDir) + "/uart_" + stamp + ".txt";
        }
        SetGrove(kGroveUart, pin);
        g_uart.stop = false;
        g_uart.running = true;
        if (xTaskCreate(UartTask, "lab_uart", 4096, nullptr, 4, nullptr) != pdPASS) {
            g_uart.running = false;
            uart_driver_delete(kUartPort);
            SetGrove(kGroveFree);
            return std::unexpected("Not enough memory");
        }
        cJSON* out = cJSON_CreateObject();
        cJSON_AddStringToObject(out, "listening", (std::string(pin_text) + " at " + std::to_string(baud) + " baud").c_str());
        cJSON_AddStringToObject(out, "log", g_card ? g_uart.log_path.c_str() : "no SD: only the last 8 KB in RAM");
        return out;
    }
    if (action == "stop") {
        if (!g_uart.running) return std::unexpected("The UART reader is not running");
        g_uart.stop = true;
        for (int i = 0; i < 20 && g_uart.running; ++i) vTaskDelay(pdMS_TO_TICKS(50));
        cJSON* out = cJSON_CreateObject();
        cJSON_AddStringToObject(out, "stopped", "Grove port released");
        return out;
    }
    std::lock_guard<std::mutex> text_lock(g_uart_mutex);
    cJSON* out = cJSON_CreateObject();
    if (action == "status" || action == "crashes") {
        cJSON_AddBoolToObject(out, "running", g_uart.running);
        cJSON_AddNumberToObject(out, "baud", g_uart.baud);
        cJSON_AddNumberToObject(out, "bytes", g_uart.bytes);
        cJSON_AddNumberToObject(out, "lines", g_uart.lines);
        cJSON_AddNumberToObject(out, "crashes", g_uart.crashes);
        cJSON_AddNumberToObject(out, "reboots", g_uart.reboots);
        if (g_uart.started_us) {
            cJSON_AddNumberToObject(out, "listening_s", (esp_timer_get_time() - g_uart.started_us) / 1000000);
        }
        if (g_uart.bytes > 64 && g_uart.lines == 0) {
            cJSON_AddStringToObject(out, "hint", "Bytes but no lines: wrong baud rate, or TX/GND not connected");
        }
        cJSON* events = cJSON_AddArrayToObject(out, "events");
        for (const auto& e : g_uart.events) cJSON_AddItemToArray(events, cJSON_CreateString(e.c_str()));
        return out;
    }
    if (action == "tail") {
        cJSON_AddStringToObject(out, "text", LastLines(g_uart.tail, std::max(1, std::min(lines, 60))).c_str());
        return out;
    }
    cJSON_Delete(out);
    return std::unexpected("action must be start, stop, status, crashes or tail");
}


// ---------------------------------------------------------------- lab notes

Result NoteAction(const std::string& project_in, const std::string& text) {
    if (text.empty()) return std::unexpected("text is empty");
    std::string project;
    for (char c : project_in.empty() ? std::string("banco") : project_in) {
        if (project.size() >= 24) break;
        project += isalnum(static_cast<unsigned char>(c)) || c == '-' || c == '_' ? c : '_';
    }
    // Snapshot of the bench at the moment of the note.
    std::string md = "\n## " + NowText() + "\n\n" + text + "\n\n";
    md += "- uptime: " + std::to_string(esp_timer_get_time() / 1000000) + " s, RAM " +
          std::to_string(heap_caps_get_free_size(MALLOC_CAP_INTERNAL) / 1024) + " KB\n";
    wifi_ap_record_t ap = {};
    if (esp_wifi_sta_get_ap_info(&ap) == ESP_OK) md += "- WiFi: " + std::to_string(ap.rssi) + " dBm\n";
    md += "- Grove: " + GroveOwnerText() + "\n";
    {
        std::lock_guard<std::mutex> text_lock(g_bg_text);
        if (g_bg.running) md += "- script " + g_bg.name + ": " + g_bg.last_values + "\n";
    }
    {
        std::lock_guard<std::mutex> lock(g_uart_mutex);
        if (g_uart.running && !g_uart.recent.empty()) md += "- ultima riga UART: `" + g_uart.recent.back().second + "`\n";
    }
    std::lock_guard<std::recursive_mutex> lock(g_hw);
    if (EnsureSd() != ESP_OK) return std::unexpected("No SD card (or not FAT formatted)");
    mkdir("/sdcard/xiaozhi/notes", 0775);
    std::string file = "/sdcard/xiaozhi/notes/" + project + ".md";
    FILE* f = fopen(file.c_str(), "a");
    if (!f) return std::unexpected("Cannot write to the SD card");
    fputs(md.c_str(), f);
    fclose(f);
    cJSON* out = cJSON_CreateObject();
    cJSON_AddStringToObject(out, "saved", file.substr(8).c_str());
    return out;
}

// ---------------------------------------------------------------- I2C bus doctor

// Repeated probes find bad Grove cables, cold joints and weak pull-ups that a single scan misses.
Result BusDoctor(int addr, int count) {
    std::lock_guard<std::recursive_mutex> lock(g_hw);
    if (GroveHeldByUart()) return std::unexpected(kGroveBusyText);
    cJSON* out = cJSON_CreateObject();
    // Idle lines must read high with only the pull-ups: low means a short, or a device holding the bus.
    ReleaseI2c();
    StopPwm();
    for (gpio_num_t pin : {kGroveScl, kGroveSda}) {
        gpio_reset_pin(pin);
        gpio_set_direction(pin, GPIO_MODE_INPUT);
        gpio_set_pull_mode(pin, GPIO_PULLUP_ONLY);
    }
    vTaskDelay(pdMS_TO_TICKS(2));
    bool scl_low = gpio_get_level(kGroveScl) == 0, sda_low = gpio_get_level(kGroveSda) == 0;
    cJSON_AddStringToObject(out, "idle_lines", scl_low || sda_low
        ? (std::string(scl_low ? "SCL " : "") + (sda_low ? "SDA " : "") + "stuck low: short or device holding the bus").c_str()
        : "both high (OK)");
    if (scl_low || sda_low) return out;
    if (EnsureI2c() != ESP_OK) {
        cJSON_Delete(out);
        return std::unexpected("Cannot start I2C");
    }
    if (addr < 0) {
        for (int a = 0x08; a < 0x78 && addr < 0; ++a) {
            if (I2cPresent(a)) addr = a;
        }
        if (addr < 0) {
            cJSON_AddStringToObject(out, "result", "no device answers");
            return out;
        }
    }
    cJSON_AddStringToObject(out, "addr", Hex(addr).c_str());
    int nack = 0;
    int64_t total_us = 0, worst_us = 0;
    for (int i = 0; i < count; ++i) {
        int64_t t0 = esp_timer_get_time();
        if (!I2cPresent(addr)) ++nack;
        int64_t dt = esp_timer_get_time() - t0;
        total_us += dt;
        worst_us = std::max(worst_us, dt);
    }
    cJSON_AddNumberToObject(out, "probes", count);
    cJSON_AddNumberToObject(out, "nack", nack);
    cJSON_AddNumberToObject(out, "avg_us", static_cast<int>(total_us / count));
    cJSON_AddNumberToObject(out, "worst_us", static_cast<int>(worst_us));
    // Supported sensors also get full reads, which check the data CRC.
    int reads = 0, failed = 0;
    for (int i = 0; i < 20; ++i) {
        Result r = ReadSensorRaw(addr);
        if (!r && i == 0 && r.error().find("not a supported") != std::string::npos) break;  // not a known sensor
        ++reads;
        if (r) {
            cJSON_Delete(*r);
        } else {
            ++failed;
        }
    }
    if (reads > 0) {
        cJSON_AddNumberToObject(out, "sensor_reads", reads);
        cJSON_AddNumberToObject(out, "sensor_read_errors", failed);
    }
    std::string verdict = nack == 0 && failed == 0 ? "bus healthy"
                          : nack * 10 > count       ? "unreliable: check the cable, the connector and the pull-ups"
                                                    : "occasional errors: try a shorter cable or stronger pull-ups";
    cJSON_AddStringToObject(out, "verdict", verdict.c_str());
    return out;
}

// ---------------------------------------------------------------- resume after reboot

void ResumeTask(void*) {
    // Wait for the clock (up to 60 s) so the log shows real times.
    for (int i = 0; i < 12 && !ClockValid(); ++i) vTaskDelay(pdMS_TO_TICKS(5000));
    std::string name, since;
    {
        std::lock_guard<std::recursive_mutex> lock(g_hw);
        cJSON* marker = ReadJsonFile(kResumeFile);
        const cJSON* n = cJSON_GetObjectItem(marker, "name");
        const cJSON* s = cJSON_GetObjectItem(marker, "since");
        if (cJSON_IsString(n)) name = n->valuestring;
        if (cJSON_IsString(s)) since = s->valuestring;
        cJSON_Delete(marker);
    }
    if (!name.empty() && !g_bg.running) {
        auto root = LoadScript(name);
        bool outputs = false;
        if (root && ValidateScript(*root, outputs).empty() && !outputs) {
            std::string log;
            {
                std::lock_guard<std::recursive_mutex> lock(g_hw);
                log = std::string(kLogDir) + "/" + name + ".csv";
                if (FILE* f = fopen(log.c_str(), "a")) {
                    fprintf(f, "# resumed after a reboot at %s (running since %s)\n", NowText().c_str(), since.c_str());
                    fclose(f);
                }
            }
            Result r = StartBackgroundRoot(name, *root, false);
            Notify(r ? "Ripreso dopo il riavvio: " + name : name + ": " + r.error(), 5000, false);
            if (r) cJSON_Delete(*r);
        } else if (root) {
            cJSON_Delete(*root);
        }
    }
    vTaskDelete(nullptr);
}

// ---------------------------------------------------------------- survey report

void AppendJsonMarkdown(std::string& md, const cJSON* json) {
    const cJSON* item;
    cJSON_ArrayForEach(item, json) {
        md += "- ";
        if (item->string) md += std::string(item->string) + ": ";
        if (cJSON_IsString(item)) {
            md += item->valuestring;
        } else {
            char* text = cJSON_PrintUnformatted(item);
            if (text) md += text;
            cJSON_free(text);
        }
        md += "\n";
    }
}

std::atomic<bool> g_report_busy{false};

void ReportTask(void* arg) {
    std::unique_ptr<std::string> title(static_cast<std::string*>(arg));
    std::string ssid = CurrentSsid();
    std::string md = "# Report " + (title->empty() ? std::string("sopralluogo rete") : *title) + "\n\n";
    md += "- data: " + NowText() + "\n- rete: " + (ssid.empty() ? std::string("non connesso") : ssid) + "\n";
    md += "- metodo: solo host e porte elencati a mano, indirizzi privati, nessuna scansione\n";
    auto section = [&md](const char* heading, Result r) {
        md += std::string("\n## ") + heading + "\n\n";
        if (r) {
            AppendJsonMarkdown(md, *r);
            cJSON_Delete(*r);
        } else {
            md += "- non disponibile: " + r.error() + "\n";
        }
    };
    section("Controllo sistema", SelfTest());
    section("WiFi", WifiDiag());
    section("Copertura per stanza", WifiMapAction("report", ""));
    section("Host e porte attesi", LanAction("check", "", "", 0));
    std::string result;
    {
        std::lock_guard<std::recursive_mutex> lock(g_hw);
        if (EnsureSd() != ESP_OK) {
            result = "Report: serve la SD";
        } else {
            std::string dir = "/sdcard/xiaozhi/reports";
            mkdir(dir.c_str(), 0775);
            char stamp[20];
            time_t now = time(nullptr);
            tm local;
            localtime_r(&now, &local);
            if (ClockValid()) {
                strftime(stamp, sizeof(stamp), "%Y%m%d_%H%M", &local);
            } else {
                snprintf(stamp, sizeof(stamp), "up%lld", static_cast<long long>(esp_timer_get_time() / 1000000));
            }
            std::string file = dir + "/" + stamp + "_" + NetworkTag() + ".md";
            FILE* f = fopen(file.c_str(), "w");
            bool ok = f && fputs(md.c_str(), f) >= 0;
            if (f) fclose(f);
            result = ok ? "Report salvato: " + file.substr(8) : std::string("Report: SD non scrivibile");
        }
    }
    Notify(result, 6000, true);
    g_report_busy = false;
    vTaskDelete(nullptr);
}

Result ReportAction(const std::string& title) {
    if (g_report_busy.exchange(true)) return std::unexpected("A report is already being written");
    auto* arg = new std::string(title.substr(0, 40));
    if (xTaskCreate(ReportTask, "lab_report", 8192, arg, 2, nullptr) != pdPASS) {
        delete arg;
        g_report_busy = false;
        return std::unexpected("Not enough memory");
    }
    cJSON* out = cJSON_CreateObject();
    cJSON_AddStringToObject(out, "status", "writing the report (about 20 s); the file name appears on screen");
    return out;
}

std::vector<uint8_t> ParseBytes(const std::string& text) {
    std::vector<uint8_t> bytes;
    size_t pos = 0;
    while (pos < text.size()) {
        size_t end = text.find_first_of(" ,;", pos);
        std::string token = text.substr(pos, end == std::string::npos ? std::string::npos : end - pos);
        int value;
        if (!token.empty() && ParseInt(token, value)) bytes.push_back(static_cast<uint8_t>(value));
        if (end == std::string::npos) break;
        pos = end + 1;
    }
    return bytes;
}

}  // namespace

bool StopFromKey() {
    if (g_bg.running) {
        g_bg.stop = true;
        Notify("Script fermato (Esc): " + g_bg.name, 3000, false);
        return true;
    }
    if (g_uart.running) {
        g_uart.stop = true;
        Notify("Lettore UART fermato (Esc)", 3000, false);
        return true;
    }
    return false;
}

void RunShortcut(int number) {
    if (number < 1 || number > 9 || g_shortcut_busy.exchange(true)) return;
    if (xTaskCreate(ShortcutTask, "lab_key", 6144, reinterpret_cast<void*>(static_cast<intptr_t>(number)), 2,
                    nullptr) != pdPASS) {
        g_shortcut_busy = false;
    }
}

void ToggleDashboard() {
    if (g_dash_timer == nullptr) {
        esp_timer_create_args_t args = {};
        args.callback = DashboardTick;
        args.dispatch_method = ESP_TIMER_TASK;
        args.name = "lab_dash";
        if (esp_timer_create(&args, &g_dash_timer) != ESP_OK) return;
    }
    bool on = !g_dash_on;
    g_dash_on = on;
    if (on) {
        esp_timer_start_periodic(g_dash_timer, 5 * 1000 * 1000);
        DashboardTick(nullptr);
    } else {
        esp_timer_stop(g_dash_timer);
        Application::GetInstance().Schedule([]() {
            if (auto display = Board::GetInstance().GetDisplay()) display->SetChatMessage("system", "");
        });
    }
    Notify(on ? "Cruscotto attivo (Tab per chiudere)" : "Cruscotto chiuso", 2000, false);
}

void Register() {
    auto& mcp = McpServer::GetInstance();

    mcp.AddTool("self.lab.device_info",
                "Diagnostics of this Cardputer (ESP32-S3): chip, MAC, flash, free RAM, uptime, why it last "
                "reset, chip temperature, battery, firmware version and running slot.",
                PropertyList(), [](const PropertyList&) -> ToolResult {
                    auto r = DeviceInfo();
                    if (!r) return std::unexpected(r.error());
                    return *r;
                });

    mcp.AddTool("self.lab.selftest",
                "System check: SD card, devices on the Grove I2C port, free memory, clock sync, last reset, Wi-Fi, "
                "Grove pin owner and running script. Use it for \"fai il controllo di sistema\", after an update "
                "and as the first step of any troubleshooting.",
                PropertyList(), [](const PropertyList&) -> ToolResult {
                    auto r = SelfTest();
                    if (!r) return std::unexpected(r.error());
                    return *r;
                });

    mcp.AddTool("self.lab.pin_map",
                "Map of every ESP32-S3 pin on this Cardputer and what it is used for; which pins are free "
                "(only Grove G1/G2) and the current Grove port state.",
                PropertyList(), [](const PropertyList&) -> ToolResult {
                    auto r = PinMap();
                    if (!r) return std::unexpected(r.error());
                    return *r;
                });

    mcp.AddTool("self.lab.wifi_diag",
                "Wi-Fi diagnostics: SSID, signal (RSSI), channel, BSSID, IP, gateway, DNS and a DNS lookup "
                "time test. Use it when the user asks why the network is slow or unstable.",
                PropertyList(), [](const PropertyList&) -> ToolResult {
                    auto r = WifiDiag();
                    if (!r) return std::unexpected(r.error());
                    return *r;
                });

    mcp.AddTool("self.lab.i2c",
                "I2C on the Grove port (SDA=G2, SCL=G1, 3.3 V). action=scan lists devices with a likely name; "
                "action=doctor probes one device 100 times (count) and reports NACKs, timing, stuck lines and "
                "sensor read errors, to find bad cables or weak pull-ups; "
                "action=read reads len bytes from reg (reg=-1 reads without a register); action=write writes "
                "data bytes (\"0x01 0x02\") to reg. A write only runs after the user presses Enter on the "
                "Cardputer: tell them what will be written and that the screen asks to confirm. "
                "An address alone does not prove the model: say 'likely' unless a sensor driver confirmed it.",
                PropertyList({Property("action", kPropertyTypeString),
                              Property("addr", kPropertyTypeString, std::string("")),
                              Property("reg", kPropertyTypeInteger, -1, -1, 255),
                              Property("len", kPropertyTypeInteger, 1, 1, 32),
                              Property("data", kPropertyTypeString, std::string("")),
                              Property("count", kPropertyTypeInteger, 100, 10, 1000)}),
                [](const PropertyList& p) -> ToolResult {
                    auto action = p["action"].value<std::string>();
                    Result r = std::unexpected("action must be scan, doctor, read or write");
                    int addr = -1;
                    ParseInt(p["addr"].value<std::string>(), addr);
                    if (action == "scan") {
                        r = I2cScan();
                    } else if (action == "doctor") {
                        r = BusDoctor(addr, p["count"].value<int>());
                    } else if (action == "read") {
                        r = I2cRead(addr, p["reg"].value<int>(), p["len"].value<int>());
                    } else if (action == "write") {
                        int reg = p["reg"].value<int>();
                        auto bytes = ParseBytes(p["data"].value<std::string>());
                        std::string summary = "I2C scrivi " + Hex(addr) + " reg " + (reg >= 0 ? Hex(reg) : std::string("-")) + ":";
                        for (uint8_t b : bytes) summary += " " + Hex(b);
                        r = RequestConfirmation(summary, [addr, reg, bytes]() {
                            return Outcome(I2cWrite(addr, reg, bytes), "I2C scritto");
                        });
                    }
                    if (!r) return std::unexpected(r.error());
                    return *r;
                });

    mcp.AddTool("self.lab.sensor_read",
                "Read a sensor on the Grove I2C port and return calibrated values. Supports SHT3x/SHT4x, "
                "AHT10/AHT20 (temperature, humidity) and BMP280/BME280 (temperature, pressure, humidity). "
                "With temperature and humidity it adds dew_point_c (condensation on colder surfaces: mould risk) "
                "and abs_humidity_gm3 (compare indoor and outdoor to know if airing dries the room). "
                "addr empty = first supported sensor found.",
                PropertyList({Property("addr", kPropertyTypeString, std::string(""))}),
                [](const PropertyList& p) -> ToolResult {
                    int addr = -1;
                    ParseInt(p["addr"].value<std::string>(), addr);
                    auto r = ReadSensor(addr);
                    if (!r) return std::unexpected(r.error());
                    return *r;
                });

    mcp.AddTool("self.lab.grove_pin",
                "Use a Grove pin (G1 or G2) as a probe. action=read returns the logic level; action=pwm outputs "
                "a square wave (freq Hz, duty %) at 3.3 V; action=off releases both pins. PWM drives the pin and "
                "only starts after the user presses Enter on the Cardputer. Using a pin stops I2C on the port.",
                PropertyList({Property("action", kPropertyTypeString),
                              Property("pin", kPropertyTypeString, std::string("G2")),
                              Property("freq", kPropertyTypeInteger, 1000, 1, 40000),
                              Property("duty", kPropertyTypeInteger, 50, 0, 100)}),
                [](const PropertyList& p) -> ToolResult {
                    auto action = p["action"].value<std::string>();
                    if (action == "off") {
                        auto r = GroveOff();
                        if (!r) return std::unexpected(r.error());
                        return *r;
                    }
                    gpio_num_t pin;
                    if (!ParseGrovePin(p["pin"].value<std::string>(), pin)) return std::unexpected("pin must be G1 or G2");
                    Result r = std::unexpected("action must be read, pwm or off");
                    if (action == "read") {
                        r = ReadPin(pin);
                    } else if (action == "pwm") {
                        int freq = p["freq"].value<int>(), duty = p["duty"].value<int>();
                        std::string summary = std::string("PWM ") + (pin == kGroveScl ? "G1 " : "G2 ") +
                                              std::to_string(freq) + " Hz " + std::to_string(duty) + "% 3.3V";
                        r = RequestConfirmation(summary, [pin, freq, duty]() {
                            return Outcome(StartPwm(pin, freq, duty), "PWM attivo");
                        });
                    }
                    if (!r) return std::unexpected(r.error());
                    return *r;
                });

    mcp.AddTool("self.lab.apps",
                "Apps installed with Launcher on this Cardputer. action=list shows them; action=boot restarts "
                "into another app (name = slot or app name). Booting leaves this assistant and only happens after "
                "the user presses Enter on the Cardputer. Tell them how to come back: power-cycle with Enter "
                "held, then pick xiaozhi in Launcher.",
                PropertyList({Property("action", kPropertyTypeString),
                              Property("name", kPropertyTypeString, std::string(""))}),
                [](const PropertyList& p) -> ToolResult {
                    auto action = p["action"].value<std::string>();
                    Result r = std::unexpected("action must be list or boot");
                    if (action == "list") r = AppsList();
                    else if (action == "boot") r = AppBoot(p["name"].value<std::string>());
                    if (!r) return std::unexpected(r.error());
                    return *r;
                });

    mcp.AddTool("self.lab.script",
                "Small automation scripts stored on the SD card (SD:/xiaozhi/scripts). Lets the user create new "
                "lab routines by voice without new firmware.\n"
                "actions: list | get | save (body = script JSON) | delete | run (now, max 20 passes / 20 s, "
                "returns values) | dry_run (like run, also for scripts with outputs, which are only simulated: "
                "use it before arming a new script) | start (background, logs CSV to SD:/xiaozhi/logs/<name>.csv) | stop | status.\n"
                "Script JSON: {\"repeat\": N (0 = until stopped, start only), \"interval_ms\": M, \"steps\": [...]}.\n"
                "Step ops: {\"op\":\"sensor\",\"addr\":\"0x44\"}, {\"op\":\"i2c_read\",\"addr\":\"0x48\",\"reg\":0,"
                "\"len\":2}, {\"op\":\"i2c_write\",\"addr\":..,\"reg\":..,\"data\":[1,2]}, {\"op\":\"gpio_read\","
                "\"pin\":\"G1\"}, {\"op\":\"pwm\",\"pin\":\"G2\",\"freq\":1000,\"duty\":50}, {\"op\":\"grove_off\"}, "
                "{\"op\":\"wait\",\"ms\":500}, {\"op\":\"notify\",\"text\":\"...\"}, "
                "{\"op\":\"ir_send\",\"name\":\"tv_on\"}, {\"op\":\"call\",\"name\":\"other_script\"}.\n"
                "Any step may add \"only_if_alert\": true to run only when an earlier step of the same pass raised "
                "an alert (e.g. call a fan script when temperature is above 30).\n"
                "Optional \"schedule\": {\"at\": \"08:00\", \"duration_minutes\": 60} starts the script every day "
                "at that local time (time zone from the server) and runs it for that long. Read-only scripts only; "
                "a run missed while the device was off is not recovered.\n"
                "Thresholds re-arm only after the value is back past them by \"hysteresis\" (default 0.5), so a "
                "value hovering at the limit alerts once. \"consecutive\": N needs N readings in a row past the "
                "threshold (use 2 for lan_check). A failed reading skips the rest of that pass; after "
                "\"max_failures\" (default 3) failures in a row the device beeps. Armed scripts stop by themselves "
                "after \"max_armed_minutes\" (default 720). A running script cannot be changed or deleted.\n"
                "Name alerts with \"alert_above\": \"hot\" / \"alert_below\": \"cool\" (or \"alert\" for both) and "
                "run a step only on that alert with \"only_if\": \"hot\". This makes IR appliances thermostatic: "
                "e.g. sensor above 26 alert_above hot, below 24 alert_below cool, ir_send ac_on only_if hot, "
                "ir_send ac_off only_if cool. \"rise\"/\"fall\" with \"within_s\" (default 300) alert on fast "
                "changes (humidity rise 10 in 300 s = shower or cooking; temperature fall 2 in 180 s = window open), "
                "labels alert_rise/alert_fall. {\"op\":\"lan_check\",\"host\":\"tv\"} gives value 1 (up) or 0: "
                "after ir_send tv_on, wait 15000 then lan_check with below 1 to tell the user the command was "
                "probably lost. {\"op\":\"uart_match\",\"pattern\":\"...\"} alerts on new matching console lines. "
                "A continuous (repeat 0) read-only script restarts by itself after a reboot. ir_send in a script waits \"min_interval_s\" (default 300) before "
                "sending the same code again. IR is blind (no feedback) and needs line of sight: comfort only, never "
                "heaters or anything unsafe left unattended. Air conditioner remotes send the whole state: learn one "
                "code per setting (e.g. ac_cool24, ac_off).\n"
                "Scripts named alt1 ... alt9 run with Alt+1 ... Alt+9 on the keyboard.\n"
                "Any reading step may add \"field\" (default temperature_c for sensor, value otherwise) with "
                "\"above\"/\"below\": crossing it shows a notification and beeps.\n"
                "You may design scripts yourself from what the user asks; read the script back before saving. "
                "Overwrite, delete and starting a script that writes I2C, outputs PWM or sends IR only happen after the "
                "user presses Enter on the Cardputer.",
                PropertyList({Property("action", kPropertyTypeString),
                              Property("name", kPropertyTypeString, std::string("")),
                              Property("body", kPropertyTypeString, std::string(""))}),
                [](const PropertyList& p) -> ToolResult {
                    auto r = ScriptAction(p["action"].value<std::string>(), p["name"].value<std::string>(),
                                          p["body"].value<std::string>());
                    if (!r) return std::unexpected(r.error());
                    return *r;
                });


    mcp.AddTool("self.lab.ir",
                "Infrared remote. action=learn records a code from a 38 kHz IR receiver module wired to Grove pin "
                "(G1 default) for 10 s. NEC, LG, Samsung and Sony codes are decoded and stored compactly; other "
                "remotes (many air conditioners) are stored raw. Give type=discrete when the code sets a state (AC cool 24, fan on) or "
                "type=toggle when the same button switches on and off (toggle codes cannot be automated). "
                "action=send needs Enter on the device. The Grove port supplies 5 V and the pins are NOT 5 V tolerant: the receiver "
                "output must stay at 3.3 V (3.3 V module or a divider). action=send replays it from the built-in IR LED (repeats 1-5); action=list; "
                "action=delete (needs Enter on the device). Use it only for the user's own appliances.",
                PropertyList({Property("action", kPropertyTypeString),
                              Property("name", kPropertyTypeString, std::string("")),
                              Property("pin", kPropertyTypeString, std::string("G1")),
                              Property("repeats", kPropertyTypeInteger, 1, 1, 5),
                              Property("type", kPropertyTypeString, std::string("discrete")),
                              Property("note", kPropertyTypeString, std::string(""))}),
                [](const PropertyList& p) -> ToolResult {
                    auto r = IrAction(p["action"].value<std::string>(), p["name"].value<std::string>(),
                                      p["pin"].value<std::string>(), p["repeats"].value<int>(),
                                      p["type"].value<std::string>(), p["note"].value<std::string>());
                    if (!r) return std::unexpected(r.error());
                    return *r;
                });

    mcp.AddTool("self.lab.sensor_passport",
                "Passport of the sensor connected to the Grove port, kept on the SD card: first/last seen, number of "
                "reads, last values, notes and calibration offsets (applied automatically to every sensor_read). "
                "actions: list | get | note (text) | calibrate (field e.g. temperature_c, reference = true value "
                "from a trusted instrument) | reset_calibration (field, empty = all). addr empty = first sensor found.",
                PropertyList({Property("action", kPropertyTypeString),
                              Property("addr", kPropertyTypeString, std::string("")),
                              Property("field", kPropertyTypeString, std::string("")),
                              Property("reference", kPropertyTypeNumber, 0.0),
                              Property("text", kPropertyTypeString, std::string(""))}),
                [](const PropertyList& p) -> ToolResult {
                    auto r = PassportAction(p["action"].value<std::string>(), p["addr"].value<std::string>(),
                                            p["field"].value<std::string>(), p["reference"].value<double>(),
                                            p["text"].value<std::string>());
                    if (!r) return std::unexpected(r.error());
                    return *r;
                });

    mcp.AddTool("self.lab.lan",
                "Inventory of the user's own devices on the current network (private addresses only, one list per "
                "Wi-Fi network). "
                "actions: list | add (name, host = IP or hostname, port 0 = ping, else TCP port) | remove (name) | "
                "check (all, or one by name): answers up/no answer with time in ms.",
                PropertyList({Property("action", kPropertyTypeString),
                              Property("name", kPropertyTypeString, std::string("")),
                              Property("host", kPropertyTypeString, std::string("")),
                              Property("port", kPropertyTypeInteger, 0, 0, 65535)}),
                [](const PropertyList& p) -> ToolResult {
                    auto r = LanAction(p["action"].value<std::string>(), p["name"].value<std::string>(),
                                       p["host"].value<std::string>(), p["port"].value<int>());
                    if (!r) return std::unexpected(r.error());
                    return *r;
                });

    mcp.AddTool("self.lab.wifi_map",
                "Wi-Fi coverage map of the current network (one map per network). action=mark (room) averages the signal where the user is now; "
                "action=report lists rooms best to worst with advice; action=clear (needs Enter on the device).",
                PropertyList({Property("action", kPropertyTypeString),
                              Property("room", kPropertyTypeString, std::string(""))}),
                [](const PropertyList& p) -> ToolResult {
                    auto r = WifiMapAction(p["action"].value<std::string>(), p["room"].value<std::string>());
                    if (!r) return std::unexpected(r.error());
                    return *r;
                });


    mcp.AddTool("self.lab.uart",
                "Read-only serial console of another board (a prototype) on a Grove pin. Wiring: target TX to G1 "
                "(or G2), GND to GND; 3.3 V logic only, a 5 V UART needs a divider. Nothing is ever transmitted. "
                "actions: start (pin, baud) | stop | status / crashes (counts and timestamped crash/reboot lines: "
                "Guru Meditation, panic, abort, watchdog, brownout, rst:; old ESP8266/ESP32 boot ROM logs use "
                "74880 baud) | tail (last lines, to summarize the log). "
                "silence_s > 0 on start alarms when the target prints nothing for that long (a frozen board). "
                "Scripts can react to console lines with {\"op\":\"uart_match\",\"pattern\":\"panic\",\"alert\":\"crash\"}. "
                "Full log on SD:/xiaozhi/logs/uart_*.txt. While it runs the Grove port cannot be used for I2C.",
                PropertyList({Property("action", kPropertyTypeString),
                              Property("pin", kPropertyTypeString, std::string("G1")),
                              Property("baud", kPropertyTypeInteger, 115200, 300, 2000000),
                              Property("lines", kPropertyTypeInteger, 30, 1, 60),
                              Property("silence_s", kPropertyTypeInteger, 0, 0, 86400)}),
                [](const PropertyList& p) -> ToolResult {
                    auto r = UartAction(p["action"].value<std::string>(), p["pin"].value<std::string>(),
                                        p["baud"].value<int>(), p["lines"].value<int>(), p["silence_s"].value<int>());
                    if (!r) return std::unexpected(r.error());
                    return *r;
                });

    mcp.AddTool("self.lab.note",
                "Lab or survey diary: appends a note with a snapshot of the bench (time, RAM, Wi-Fi signal, Grove "
                "use, running script values, last UART line) to SD:/xiaozhi/notes/<project>.md. "
                "Use it for \"segna nota: ...\".",
                PropertyList({Property("text", kPropertyTypeString),
                              Property("project", kPropertyTypeString, std::string("banco"))}),
                [](const PropertyList& p) -> ToolResult {
                    auto r = NoteAction(p["project"].value<std::string>(), p["text"].value<std::string>());
                    if (!r) return std::unexpected(r.error());
                    return *r;
                });

    mcp.AddTool("self.lab.report",
                "Writes a network survey report to SD:/xiaozhi/reports: system check, Wi-Fi diagnostics, room "
                "coverage map and the check of the expected hosts and ports of the current network. Use it at the "
                "end of a visit (the user's home, or a network they are allowed to check).",
                PropertyList({Property("title", kPropertyTypeString, std::string(""))}),
                [](const PropertyList& p) -> ToolResult {
                    auto r = ReportAction(p["title"].value<std::string>());
                    if (!r) return std::unexpected(r.error());
                    return *r;
                });

    xTaskCreate(SchedulerTask, "lab_sched", 4096, nullptr, 1, nullptr);
    xTaskCreate(ResumeTask, "lab_resume", 4096, nullptr, 1, nullptr);
    ESP_LOGI(TAG, "Lab tools registered");
}

}  // namespace lab_tools
