#include "board/sgm38121.h"
#include "esp_log.h"

namespace {
constexpr const char* TAG = "sgm38121";
constexpr uint8_t kRegChipId   = 0x00;
constexpr uint8_t kRegEnable   = 0x0E;  // Bit0=DVDD1, Bit1=DVDD2, Bit2=AVDD1, Bit3=AVDD2
}  // namespace

Sgm38121::~Sgm38121() {
    if (dev_) {
        i2c_master_bus_rm_device(dev_);
        dev_ = nullptr;
    }
}

esp_err_t Sgm38121::init_and_disable_all(i2c_master_bus_handle_t bus, uint8_t addr) {
    if (dev_) return ESP_OK;

    esp_err_t err = i2c_master_probe(bus, addr, 50);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "SGM38121 not detected at 0x%02X (%s)", addr, esp_err_to_name(err));
        return err;
    }

    i2c_device_config_t cfg = {};
    cfg.dev_addr_length = I2C_ADDR_BIT_LEN_7;
    cfg.device_address = addr;
    cfg.scl_speed_hz = 100000;
    err = i2c_master_bus_add_device(bus, &cfg, &dev_);
    if (err != ESP_OK) return err;

    uint8_t id = 0;
    i2c_master_transmit_receive(dev_, &kRegChipId, 1, &id, 1, 50);

    // Disable all 4 LDO outputs (DVDD1/DVDD2/AVDD1/AVDD2 = 0)
    uint8_t disable_cmd[2] = {kRegEnable, 0x00};
    err = i2c_master_transmit(dev_, disable_cmd, sizeof(disable_cmd), 50);
    if (err == ESP_OK) {
        ESP_LOGI(TAG, "SGM38121 (id=0x%02X): all camera LDO rails forced OFF", id);
    }
    return err;
}
